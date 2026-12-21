"""Simulation only. Run with MUJOCO_GL=egl and roborun-station on PYTHONPATH."""

import argparse
import base64
import hashlib
from concurrent.futures import ThreadPoolExecutor
import io
import math
from pathlib import Path
import re
import threading
import time
import uuid
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
from PIL import Image
from roborun_station.simulation import serve
from roborun_sdk.dashboard_agent import CAMERA_STALE_AFTER_S, compatible_models
from roborun_sdk.vlm import _validate

ARM = dict(
    lift_left=dict(frame="vertical", parameters=dict(mm=["mm", -95, 95])),
    reach=dict(frame="radial", parameters=dict(mm=["mm", -120, 120])),
    rotate=dict(frame="base", parameters=dict(degrees=["deg", -60, 60])),
    grip=dict(frame="jaw", parameters=dict(opening_mm=["mm", 20, 100])),
)
ROVER = dict(
    forward=dict(frame="base +x", parameters=dict(cm=["cm", 1, 50])),
    turn=dict(frame="counterclockwise", parameters=dict(degrees=["deg", -90, 90])),
)
WHEEL_RADIUS_M = 0.08
HALF_TRACK_M = 0.17


def rover(args):
    root = ET.parse(Path(__file__).with_name("my_rover.xml")).getroot()
    ET.SubElement(root, "option", timestep=".002", integrator="implicitfast")
    world = root.find("worldbody")
    ET.SubElement(world, "light", pos="1 0 3")
    ET.SubElement(world, "geom", name="floor", type="plane", size="5 5 .1", rgba=".64 .65 .68 1")
    for name, xy, size, color in [
        ("goal", args.goal, ".15 .15 .15", ".05 .85 .18 1"),
        ("obstacle", args.obstacle, ".12 .12 .22", ".95 .4 .02 1"),
    ]:
        ET.SubElement(
            world,
            "geom",
            name=name,
            type="box",
            size=size,
            rgba=color,
            pos=f"{xy[0]} {xy[1]} {size.split()[-1]}",
        )
    base = world.find("body")
    base.remove(base.find("freejoint"))
    for name, axis in zip(("x", "y", "z", "yaw"), ("1 0 0", "0 1 0", "0 0 1", "0 0 1")):
        ET.SubElement(
            base,
            "joint",
            name=name,
            type="hinge" if name == "yaw" else "slide",
            axis=axis,
        )
    base.find("geom[@name='caster']").set("priority", "1")
    base.find("geom[@name='caster']").set("friction", ".001 .001 .001")
    base.find(".//camera").attrib.update(name="front", fovy="68")
    motors = ET.SubElement(root, "actuator")
    for name in ("wheel_left", "wheel_right"):
        wheel = base.find(f"geom[@name='{name}']")
        base.remove(wheel)
        hub = ET.SubElement(base, "body", pos=wheel.attrib.pop("pos"))
        ET.SubElement(hub, "joint", name=name, axis="0 1 0")
        hub.append(wheel)
        ET.SubElement(motors, "velocity", joint=name, kv="3")
    return mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


class World:
    camera_stale_after_s = CAMERA_STALE_AFTER_S

    def __init__(
        self,
        args,
        *,
        cameras=None,
        actions=None,
        profile=None,
        sensors=None,
        camera_info=None,
        workspace_bounds_m=None,
    ):
        self.profile = profile or "mujoco_" + args.kind
        self.sensors = (
            ["joint_tracking", "tactile"] if args.kind == "arm" else ["odometry"]
        )
        self.camera_info = camera_info or {}
        if sensors is not None:
            self.sensors = list(sensors)
        self.actions = (
            actions
            if actions is not None
            else {k: k for k in (ARM if args.kind == "arm" else ROVER)}
        )
        self.kind = args.kind
        self.arm = args.kind == "arm"
        self.tools = {
            k: (ARM if self.arm else ROVER)[v] for k, v in self.actions.items()
        }
        self.instance = "sim-" + uuid.uuid4().hex
        self.lock = threading.RLock()
        self.latest = None
        self.pending = None
        self.epoch = 0
        self.records = {}
        if self.arm:
            xml = Path(__file__).with_name("sim_arm.xml").read_bytes()
            self.m = m = mj.MjModel.from_xml_string(xml.decode("utf-8"))
        else:
            self.m = m = rover(args)
        # Calibration belongs to a specific scene and camera. Changing the
        # stock XML requires a new review before extending the fit to it.
        self._fit_camera = None
        if (self.arm and self.profile == "mujoco_arm" and hashlib.sha256(xml).hexdigest()
                == "f0743c4f97da5f3d043ef33a5552c8b39ef16319bbe09f0a88b494bcb96aece8"):
            self._fit_camera = self._front_geometry()
        self.d = d = mj.MjData(m)
        if self.arm:
            # The polar arm's unnamed carriage is the body moved by the reach slide.
            self.carriage = m.jnt_bodyid[m.joint("reach").id]
            d.qpos[5:7] = args.object
        mj.mj_forward(m, d)
        mj.mj_step(m, d, nstep=500)
        mj.mj_forward(m, d)
        self.workspace_bounds_m = workspace_bounds_m
        self.workspace_source = "configured"
        if not self.arm and workspace_bounds_m is None:
            # The contact plane extends infinitely. Its configured render
            # footprint is a display extent only, never a travel limit.
            floor = m.geom("floor")
            x, y = floor.pos[:2]
            a, b = floor.size[:2]
            self.workspace_bounds_m = dict(base=dict(polygon=[
                [x-a, y-b], [x+a, y-b], [x+a, y+b], [x-a, y+b],
            ]))
            self.workspace_source = "render_footprint"
        if self.arm and workspace_bounds_m is None:
            self.workspace_source = "joint_envelope"
            # Polar slide arm in world coordinates. Bounds enclose its swept
            # sector, not a claim that every point in the box is reachable.
            yaw, reach, lift = m.jnt_range[:3]
            origin = d.body("tower").xpos
            tcp = d.site("tcp").xpos
            radii = reach + (np.linalg.norm(tcp[:2] - origin[:2]) - d.qpos[1])
            self.workspace_bounds_m = dict(left=[
                (origin[0] + radii[0]*math.cos(max(abs(yaw))), origin[0] + radii[1]),
                (origin[1] + radii[1]*np.sin(yaw)).tolist(),
                (tcp[2] - d.qpos[2] + lift).tolist(),
            ])
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.recorder = self.worker.submit(mj.Renderer, m, 360, 480).result()
        self.camera_worker = ThreadPoolExecutor(max_workers=1)
        self.renderer = self.camera_worker.submit(mj.Renderer, m, 360, 480).result()
        self.names = [m.cam(i).name for i in range(m.ncam)]
        self.cameras = cameras or {n: n for n in self.names}
        self.names = list(self.cameras)
        self.last_capture_ns = {}
        self.record_camera = self.names[0]
        self.frame(self.names[0])

    def _front_geometry(self):
        index = self.m.cam("front").id
        fields = ("pos", "quat", "fovy", "mode", "bodyid", "targetbodyid",
                  "projection", "intrinsic", "sensorsize", "resolution")
        return tuple(getattr(self.m, "cam_" + field)[index].tobytes()
                     for field in fields if hasattr(self.m, "cam_" + field))

    @property
    def stock_arm_view(self):
        return self._fit_camera is not None and self._fit_camera == self._front_geometry()

    def frame(self, name, renderer=None):
        if renderer is None:
            return self.camera_worker.submit(self.frame, name, self.renderer).result()
        # Only generated geometry enters these cameras. No external textures or passthrough.
        with self.lock:
            stamp = time.monotonic_ns()
            renderer = renderer or self.renderer
            renderer.update_scene(self.d, camera=self.cameras[name])
            rgb = renderer.render()
        out = io.BytesIO()
        Image.fromarray(rgb).save(out, "JPEG", quality=92, comment=b"simulated=true physical_accuracy_eligible=false")
        # Render on demand. Track completed images per camera, never the
        # browser poll time, a physics sample or a different camera's frame.
        if renderer is self.renderer:
            with self.lock:
                self.last_capture_ns[name] = max(stamp, self.last_capture_ns.get(name, 0))
        return out.getvalue(), stamp

    def sample(self):
        m, d = self.m, self.d
        row = dict(
            simulated=True,
            physical_accuracy_eligible=False,
            sim_time_s=d.time,
            capture_monotonic_ns=time.monotonic_ns(),
            qpos=d.qpos.tolist(),
            qvel=d.qvel.tolist(),
            ctrl=d.ctrl.tolist(),
        )
        if self.arm:
            forces = {"pad_a": 0.0, "pad_b": 0.0}
            for i, c in enumerate(d.contact):
                f = np.zeros(6)
                mj.mj_contactForce(m, d, i, f)
                for g in c.geom:
                    name = m.geom(g).name
                    if name in forces:
                        forces[name] += float(f[0])
            # All four landmarks use the same world-frame FK snapshot. The rail
            # starts on the yaw axis at carriage height, above the tower origin.
            carriage = d.xpos[self.carriage].tolist()
            tower = d.body("tower").xpos
            shoulder = [float(tower[0]), float(tower[1]), carriage[2]]
            tool = d.site("tcp").xpos.tolist()
            row.update(
                link_points_m={"left": [shoulder, carriage, d.body("hand").xpos.tolist(), tool.copy()]},
                tool_pos_m=tool,
                object_pos_m=d.body("object").xpos.tolist(),
                tracking_error=(d.ctrl - d.qpos[:5]).tolist(),
                force_n=forces,
                opening_m=float(0.1 - d.qpos[3] - d.qpos[4]),
            )
        else:
            row.update(
                base=dict(zip(("x", "y", "z", "yaw"), row["qpos"][:4])),
                wheel_rad=row["qpos"][4:],
            )
        return row

    def running(self):
        return bool(self.latest and self.latest["status"] == "running")

    def get(self, path):
        match = re.fullmatch(r"/v1/cameras/(\w+)\.jpg", path)
        if match and match[1] in self.names:
            return self.frame(match[1])
        with self.lock:
            if path == "/v1/cameras":
                return dict(
                    cameras=[
                        dict(id=n, width=480, height=360, simulated=True)
                        for n in self.names
                    ]
                )
            if path == "/v1/capabilities":
                agent = getattr(self, "review_agent", None)
                models, tag = agent.catalog.summary() if agent else (compatible_models(self), None)
                return dict(
                    plans=True,
                    body_move=not self.arm,
                    tools=self.tools,
                    cameras=self.names,
                    camera_stale_after_s=self.camera_stale_after_s,
                    compatible_models=models,
                    catalog_etag=tag,
                )
            if path == "/v1/stop/status":
                return dict(
                    state="running" if self.running() else "stopped",
                    confirmed=not self.running(),
                )
            if path.startswith("/v1/sim/replay/"):
                record = self.records[path.split("/")[-1]]
                return dict(record, rows=list(record["rows"]))
            if path.startswith("/v1/body/moves/"):
                record = self.records[path.split("/")[-1]]
                return dict(record, rows=list(record["rows"]))["task"]
            row = self.sample()
            if path == "/v1/tactile" and self.arm:
                return dict(
                    ok=True,
                    age_s=(time.monotonic_ns() - row["capture_monotonic_ns"]) / 1e9,
                    pads={
                        k: dict(
                            simulated=True,
                            physical_accuracy_eligible=False,
                            force_n=v,
                            contact=v > 0,
                        )
                        for k, v in row["force_n"].items()
                    },
                )
            if path in ("/v1/status", "/v1/robot", "/v1/health"):
                side = "left" if self.arm else "base"
                row["joints"] = {side: [
                    dict(name=self.m.joint(i).name, q=float(self.d.qpos[self.m.jnt_qposadr[i]]),
                         role=("gripper" if self.arm and self.m.joint(i).name in ("a", "b")
                               else "arm" if self.arm else "base"),
                         unit="m" if kind == int(mj.mjtJoint.mjJNT_SLIDE) else "rad",
                         q_min=float(self.m.jnt_range[i, 0]) if self.m.jnt_limited[i] else None,
                         q_max=float(self.m.jnt_range[i, 1]) if self.m.jnt_limited[i] else None)
                    for i, kind in enumerate(self.m.jnt_type)
                    if kind in (int(mj.mjtJoint.mjJNT_SLIDE), int(mj.mjtJoint.mjJNT_HINGE))
                ]}
                if self.workspace_bounds_m:
                    row["workspace_bounds_m"] = self.workspace_bounds_m
                    row["workspace_source"] = self.workspace_source
                return dict(
                    ok=True,
                    profile=self.profile,
                    instance=self.instance,
                    moving=self.running(),
                    ready=not self.running(),
                    stop_epoch=self.epoch,
                    camera_stale_after_s=self.camera_stale_after_s,
                    cameras={n: dict(state="streaming", age_s=(
                        (time.monotonic_ns() - self.last_capture_ns[n]) / 1e9
                        if n in self.last_capture_ns else None)) for n in self.names},
                    latest=self.latest,
                    telemetry=row,
                    base=row.get("base"),
                    feedback_age_s=(time.monotonic_ns() - row["capture_monotonic_ns"])
                    / 1e9,
                )
            raise ValueError

    def target(self, action, seconds):
        _validate(self.tools, action)
        tool = self.actions[action["tool"]]
        value = next(iter(action["arguments"].values()))
        if self.arm:
            target = self.d.ctrl.copy()
            if tool == "grip":
                target[3:] = (0.1 - value / 1000) / 2
            else:
                j = {"rotate": 0, "reach": 1, "lift_left": 2}[tool]
                target[j] += math.radians(value) if j == 0 else value / 1000
            if np.any(target < self.m.jnt_range[:5, 0]) or np.any(
                target > self.m.jnt_range[:5, 1]
            ):
                raise ValueError
            if self.workspace_source == "configured":
                point = self._target_point(target)
                axes = self.workspace_bounds_m["left"]
                if len(axes) != 3 or not all(lo <= x <= hi for (lo, hi), x in zip(axes, point)):
                    raise ValueError("Outside configured workspace")
            return target
        distance = value / 100 if tool == "forward" else 0
        arc = HALF_TRACK_M * math.radians(value) if tool == "turn" else 0
        return np.array([distance - arc, distance + arc]) / (WHEEL_RADIUS_M * seconds)

    def _target_point(self, target):
        copy = mj.MjData(self.m)
        copy.qpos[:] = self.d.qpos
        copy.qpos[:5] = target
        mj.mj_forward(self.m, copy)
        return copy.site("tcp").xpos.copy()

    def preview(self, action):
        target = self.target(action, 1)
        if self.arm:
            points = [p.round(4).tolist() for p in (self.d.site("tcp").xpos, self._target_point(target))]
            return dict(points=points, unit="m", summary="Tool FK · target within joint bounds")
        return dict(points=[self.d.ctrl.tolist(), target.round(4).tolist()],
                    unit="rad/s", summary="Left and right wheel targets")

    def run_operation(self, operation, run, body, **flags):
        from .sim_review import operation as dispatch

        return dispatch(self, operation, run, body, **flags)

    def measure(self, run):
        """Classify the primitive only. Contact cannot prove object retention."""
        before, after = run["before"], run["measured"]
        action = run["proposal"]
        op = self.actions[action["tool"]]
        requested = next(iter(action["arguments"].values()))
        if op == "grip" and requested < before["opening_m"] * 1000:
            contacts = sum(f > 0 for f in after["force_n"].values())
            return dict(
                outcome="unknown" if contacts else "miss",
                feedback=f"{contacts} pads in contact after closing",
            )
        if self.arm:
            error = max(map(abs, after["tracking_error"]))
            return dict(
                outcome="success" if error < 0.005 else "miss",
                feedback=f"Peak final joint error {error:.4f} (m or rad)",
            )
        a, b = before["base"], after["base"]
        if op == "turn":
            actual = math.degrees(b["yaw"] - a["yaw"])
            unit = "deg"
        else:
            actual = 100 * (
                (b["x"] - a["x"]) * math.cos(a["yaw"])
                + (b["y"] - a["y"]) * math.sin(a["yaw"])
            )
            unit = "cm"
        return dict(
            outcome="success"
            if abs(actual - requested) <= max(0.5, abs(requested) * 0.1)
            else "miss",
            feedback=f"Odometry {actual:.2f} {unit}",
        )

    def post(self, path, b, client):
        with self.lock:
            if path == "/v1/stop":
                self.pending = None
                self.epoch += 1
                # Solver tolerances can leave a resting jaw slightly beyond its
                # limit. Bound only the STOP hold setpoint, never measured pose.
                if self.arm:
                    lo, hi = self.m.jnt_range[:5].T
                    self.d.ctrl[:] = np.clip(self.d.qpos[:5], lo, hi)
                else:
                    self.d.ctrl[:] = 0
                self.d.qvel[:] = 0
                mj.mj_forward(self.m, self.d)
                if self.running():
                    self.latest.update(status="stopped", after=self.sample())
                return self.get("/v1/stop/status")
            if self.running():
                raise ValueError
            seconds = 1
            if path == "/v1/body/move" and not self.arm:
                match = re.fullmatch(
                    r"Drive forward (\d+(?:\.\d+)?) cm then stop", b["prompt"]
                )
                seconds = b["duration_s"]
                if not match or type(seconds) != int or not 1 <= seconds <= 10:
                    raise ValueError
                action = dict(tool="forward", arguments=dict(cm=float(match[1])))
            elif path == "/v1/plans" and client:
                if (
                    b["provider"] != "direct"
                    or b["execute"] is not False
                    or len(b["steps"]) != 1
                ):
                    raise ValueError
                self.target(b["steps"][0], seconds)
                plan = dict(
                    id=uuid.uuid4().hex,
                    steps=b["steps"],
                    provider="direct",
                    executable=True,
                    missing_views=[],
                    constraints=self.tools,
                    expires_at=time.time() + 30,
                    simulated=True,
                    physical_accuracy_eligible=False,
                )
                self.pending = (client, plan)
                return dict(plan=plan)
            elif self.pending and client == self.pending[0]:
                plan = self.pending[1]
                if (
                    path != f"/v1/plans/{plan['id']}/execute"
                    or b.get("approve") is not True
                    or time.time() > plan["expires_at"]
                ):
                    raise ValueError
                action = plan["steps"][0]
            else:
                raise ValueError
            target = self.target(action, seconds)
            self.pending = None
            self.epoch += 1
            self.latest = task = dict(
                id=uuid.uuid4().hex,
                status="running",
                simulated=True,
                physical_accuracy_eligible=False,
                action=action,
            )
            rows = []
            self.records[task["id"]] = dict(
                simulated=True,
                physical_accuracy_eligible=False,
                task=task,
                rows=rows,
                instance=self.instance,
            )
            if len(self.records) > 16:
                self.records.pop(next(iter(self.records)))
            self.worker.submit(self.run, task, target, seconds, rows)
            return dict(task=task) if path != "/v1/body/move" else task

    def run(self, task, target, seconds, rows):
        try:
            self.integrate(task, target, seconds, rows)
        except Exception:
            with self.lock:
                if task["status"] == "running":
                    self.post("/v1/stop", {}, None)
                    task["status"] = "failed"
            import traceback

            traceback.print_exc()

    def integrate(self, task, target, seconds, rows):
        start = time.monotonic()
        initial = self.d.ctrl.copy()
        drive_ticks = seconds * 100
        action = task["action"]
        turning = not self.arm and self.actions[action["tool"]] == "turn"
        if turning:
            # The yaw hinge is continuous. Allow up to 0.5 s extra for slip,
            # then retain the normal 0.5 s zero-command settling interval.
            goal = self.d.qpos[3] + math.radians(action["arguments"]["degrees"])
            speed_limit = abs(target[1])
            drive_ticks += 50
        for i in range(drive_ticks + (1 if self.arm else 51)):
            time.sleep(max(0, start + i * 0.01 - time.monotonic()))
            with self.lock:
                if task["status"] != "running":
                    return
                if i:
                    mj.mj_step(self.m, self.d, nstep=5)
                    mj.mj_forward(self.m, self.d)
                if self.arm:
                    self.d.ctrl[:] = initial + (target - initial) * min(1, (i + 1) / 75)
                elif turning and i < drive_ticks:
                    # Close the loop on chassis yaw at 100 Hz. Keep wheel
                    # speeds within the previewed limits even if obstructed.
                    yaw_rate = 14.0 * (goal - self.d.qpos[3])
                    speed = np.clip(yaw_rate * HALF_TRACK_M / WHEEL_RADIUS_M, -speed_limit, speed_limit)
                    self.d.ctrl[:] = (-speed, speed)
                else:
                    self.d.ctrl[:] = target if i < drive_ticks else 0
                if i % 5 == 0:
                    row = self.sample()
                    jpeg, stamp = self.frame(
                        getattr(self, "record_camera", self.names[0]), self.recorder
                    )
                    row.update(
                        front_jpeg=base64.b64encode(jpeg).decode(),
                        frame_monotonic_ns=stamp,
                    )
                    rows.append(row)
        with self.lock:
            if task["status"] == "running":
                task.update(status="done", after=self.sample())


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("kind", choices=["arm", "rover"])
    for key, xy in dict(
        object=(0.35, 0), goal=(1.6, 0.42), obstacle=(1, -0.32)
    ).items():
        p.add_argument("--" + key, type=float, nargs=2, default=xy, metavar=("X", "Y"))
    p.add_argument("--port", type=int)
    p.add_argument("--runs-dir")
    p.add_argument("--dashboard-port", type=int, default=18130)
    args = p.parse_args(argv)
    if not all(
        math.isfinite(v) for xy in (args.object, args.goal, args.obstacle) for v in xy
    ):
        p.error("expected finite coordinates in metres")
    serve(
        World(args),
        port=args.port,
        runs_dir=args.runs_dir,
        dashboard_port=args.dashboard_port,
    )


if __name__ == "__main__":
    main()
