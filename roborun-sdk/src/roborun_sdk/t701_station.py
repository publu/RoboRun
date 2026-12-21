"""Local T701 review station. The controller transport has no write method."""
import base64
from http.client import HTTPConnection, HTTPException
import io
import math
import os
import sys
import json
from pathlib import Path
import socket
import threading
import time
import uuid

from .t701_diagnostics import diagnose, RECOVERY
from .dashboard_agent import schema, validate

WORKSPACE = ((-.05, .62), (-.55, .55), (-.05, .85))
REVIEW_ONLY = "Review only. Motion requires commissioned controls and on-site approval."
STOP = "Local review aborted. No motor stop sent or confirmed. Use the physical emergency stop for hardware."


def read_station(resource):
    if resource not in ("status", "cameras", "capabilities"):
        raise ValueError
    conn = HTTPConnection("127.0.0.1", 8120, timeout=2)
    try:
        conn.request("GET", "/v1/" + resource)
        response = conn.getresponse()
        if response.status != 200:
            raise RuntimeError
        return json.loads(response.read(2_000_000))
    except HTTPException as exc:
        raise RuntimeError from exc
    finally:
        conn.close()


def camera_health(sample):
    """Expose only bounded vocabulary and numeric measurements from the broker."""
    sample = sample if isinstance(sample, dict) else {}
    state = sample.get("state")
    if state not in ("streaming", "failed", "offline", "starting", "stale", "retrying"):
        state = "unknown"

    def measurement(name):
        value = sample.get(name)
        if type(value) in (float, int) and 0 <= value < math.inf:
            return value
        return None

    return dict(state=state, age_s=measurement("age_s"), fps=measurement("fps"))


def gate(status, cameras):
    arms = status["arms"]
    diagnostics = diagnose(arms, status.get("manipulator"))
    blockers = []
    transport = {}
    for side, report in diagnostics.items():
        arm = arms.get(side, {})
        motors = arm.get("motors") or []
        transport[side] = dict(can=(arm.get("can") or {}).get("state") or "Unknown",
                               total=len(motors), expected=8,
                               fresh=sum(m.get("fresh") is True for m in motors),
                               fault_zero=sum(m.get("fault") == 0 for m in motors))
        geometry = report["geometry"]
        if geometry["state"] != "measured":
            blockers.append(side + ": " + geometry["detail"])
        if report["last_error"]:
            blockers.append(side + ": " + report["last_error"].removeprefix(side + ": "))
        if (not arm.get("ok") or arm.get("can", {}).get("state") != "OK"
                or len(arm.get("motors", [])) != 8
                or any(not m.get("fresh") or m.get("fault") != 0 for m in arm.get("motors", []))):
            blockers.append(side + ": check motor feedback")
        if len(report["checks"]) != 7 or not all(j["command_ok"] for j in report["checks"]):
            blockers.append(side + ": joint readiness unverified")
    tactile = status.get("tactile") or {}
    if not tactile.get("ok"):
        blockers.append(tactile.get("error") or "Tactile unavailable")
    if not status.get("calibrated"):
        blockers.append("Table calibration unverified")
    if status.get("moving") or any((status.get("holding") or {}).values()):
        blockers.append("Controller active")
    blockers.append(REVIEW_ONLY)
    return dict(motion_enabled=False, on_site_approval_required=True, interlocks=blockers,
                transport=transport, joint_diagnostics=diagnostics, cameras=cameras, recovery=RECOVERY)


class Station:
    profile = "t701_ht"
    kind = "arm"
    flags = dict(simulated=False, physical_accuracy_eligible=False)
    sensors = ["encoders"]
    names = ["top", "front", "right"]
    tools = {}
    for side in ("right", "left"):
        tools[side + "_move_cartesian"] = dict(
            description=f"{side} tool XYZ delta in base frame, keep orientation",
            parameters={k: dict(type="number", min=-.5, max=.5, unit="m", default=0, step=.001)
                        for k in ("dx", "dy", "dz")})
        tools[side + "_gripper"] = dict(
            description=f"{side} gripper absolute motor angle, 0 closed, 2.1 open",
            parameters=dict(pos=dict(type="number", min=0, max=2.1, unit="rad", default=0, step=.001)))

    def __init__(self, camera_socket):
        self.lock = threading.RLock()
        self.frame_lock = threading.Lock()
        self.socket = str(Path(camera_socket).expanduser())
        if sys.platform.startswith("linux") and len(os.fsencode(self.socket)) >= 108:
            raise ValueError("Camera broker socket path exceeds the Linux AF_UNIX limit "
                             "(107 path bytes plus terminator). Use --camera-socket with a shorter path.")
        self.filters = {}
        self.instance = uuid.uuid4().hex
        self.epoch = 0
        self.camera_info = {}

    def frame(self, name):
        from . import cameras, camera_privacy
        import numpy as np
        import cv2
        if name not in self.names:
            raise ValueError
        with self.frame_lock:
            with socket.socket(socket.AF_UNIX) as conn:
                conn.settimeout(2)
                conn.connect(self.socket)
                cameras.send(conn, json.dumps(dict(operation="frame", role=name)).encode())
                packet = cameras.receive(conn, 32 << 20)
            with np.load(io.BytesIO(packet), allow_pickle=False) as data:
                meta = json.loads(data["metadata"].tobytes())
                rgb = data["rgb"]
            if meta["role"] != name or meta["acquisition_timestamp_verified"] is not True:
                raise RuntimeError
            stamp = int(meta["acquired_at_s"] * 1e9)
            try:
                if name not in self.filters:
                    self.filters[name] = camera_privacy.FaceBlur()
                rgb, _ = self.filters[name].apply(rgb)
                ok, jpg = cv2.imencode(".jpg", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
            except (camera_privacy.BlurUnavailable, cv2.error) as exc:
                raise RuntimeError from exc
            if not ok or not 0 <= time.monotonic_ns() - stamp < 2_000_000_000:
                raise RuntimeError
            return jpg.tobytes(), stamp

    def running(self):
        return bool(self.status["moving"])

    def sample(self):
        # Bind both arms, including grippers and the geometry used in the preview.
        pose = []
        for side in ("left", "right"):
            arm = self.status["arms"].get(side, {})
            pose.append([[m.get("id"), m.get("encoder_rad")] for m in arm.get("motors", [])])
            pose.append([arm.get(k) for k in ("joints_rad", "gripper_rad", "tool_pos_m",
                                              "low_z_mm", "table_z_mm")])
        return dict(qpos=[self.status.get("instance"), self.status["moving"], pose,
                          self.motion_gate["interlocks"], self.status.get("stop_epoch")])

    read_station = staticmethod(read_station)

    def get(self, path):
        if path == "/v1/stop/status":
            return dict(confirmed=False, local_only=True, message=STOP)
        if path == "/v1/cameras":
            with self.lock:
                self.get("/v1/status")
                return dict(cameras=[dict(id=k, **v) for k, v in self.camera_info.items()])
        if path != "/v1/status":
            raise ValueError
        s = self.read_station("status")
        if s.get("profile") != self.profile or s.get("simulated") is not False:
            raise RuntimeError
        if not self.camera_info or not hasattr(self, "status") or self.status.get("instance") != s.get("instance"):
            cards = {c["id"]: c for c in self.read_station("cameras")["cameras"]}
            self.camera_info = {
                n: dict(label=cards[n]["label"], optics=cards[n]["optics"]["delivered"],
                        calibration=cards[n].get("calibration") or "unverified",
                        pose_verified=bool((cards[n].get("pose") or {}).get("T")))
                for n in self.names}
        samples = s.get("cameras") or {}
        self.camera_info = {
            name: dict(card, **camera_health(samples.get(name)))
            for name, card in self.camera_info.items()
        }
        self.status = s
        self.motion_gate = gate(s, self.camera_info)
        for side, report in self.motion_gate["joint_diagnostics"].items():
            for key in report["geometry"]["invalid_fields"]:
                if side in s["arms"]:
                    s["arms"][side][key] = None
        connected = bool(s.get("controller") and s.get("instance") and
                         type(s.get("feedback_age_s")) in (int, float) and
                         0 <= s["feedback_age_s"] < .18)
        ok = connected and bool(s.get("monitor_ready"))
        # Review can use its independently timestamped camera broker while the
        # controller's aggregate workspace-camera monitor is waiting for a frame.
        review = {} if getattr(self, "commissioned", False) else {"review_connected": connected}
        return dict(ok=ok, ready=ok and not s["moving"], instance=self.instance, **review,
                    moving=s["moving"], motion_gate=self.motion_gate, agent_review=True,
                    telemetry={side: {k: arm.get(k) for k in
                              ("joints_rad", "gripper_rad", "tool_pos_m", "low_z_mm", "table_z_mm")}
                              for side, arm in s["arms"].items()}, **self.flags)

    def post(self, path, body, client):
        if path != "/v1/stop":
            raise ValueError
        self.epoch += 1
        return dict(self.get("/v1/stop/status"), local_aborted=True)

    def target(self, action, seconds):
        validate(schema(self), action)
        side, tool = action["tool"].split("_", 1)
        args = action["arguments"]
        if tool == "gripper":
            return dict(action=tool, side=side, pos=args["pos"])
        return dict(action=tool, side=side, delta_m=[args[k] for k in ("dx", "dy", "dz")],
                    orientation="keep", clamp_table=False)

    def preview(self, action):
        step = self.target(action, 1)
        side = step["side"]
        arm = self.status["arms"][side]
        start = arm["tool_pos_m"]
        delta = step.get("delta_m", [0, 0, 0])
        end = [round(x + d, 6) for x, d in zip(start, delta)]
        inside = all(lo <= x <= hi for x, (lo, hi) in zip(end, WORKSPACE))
        geometry = self.motion_gate["joint_diagnostics"][side]["geometry"]
        clearance = geometry["clearance_mm"]
        height = geometry["detail"]
        if clearance is not None:
            clearance += delta[2] * 1000
            height = f"table Z {arm['table_z_mm']:.2f} mm · projected model clearance {clearance:.2f} mm"
        summary = (f"BLOCKED · {side} · workspace {'inside' if inside else 'outside'} · "
                   f"{height}. "
                   "Constant orientation estimate only. IK, swept path and collisions unverified.")
        if "pos" in step:
            summary += f" Gripper Δ {step['pos']-arm['gripper_rad']:+.4f} rad."
        checks = self.motion_gate["joint_diagnostics"][side]["checks"]
        summary += (" Current joints within command limits." if len(checks) == 7
                    and all(c["command_ok"] for c in checks) else " Joint checks incomplete or blocked.")
        if clearance is not None and clearance < 0:
            summary += " Projected below table."
        return dict(points=[start, end], unit="m", step=step, workspace_m=WORKSPACE,
                    allowed=False, summary=summary, gate=self.motion_gate)

    def run_operation(self, op, run, body, **flags):
        if op == "correction":
            return self.review_agent.correct(run, body)
        if op != "replay":
            raise ValueError
        rows = []
        for name, frame in run["frames"].items():
            data, stamp = self.review_agent.read(frame["url"])
            rows.append(dict(front_jpeg=base64.b64encode(data).decode(),
                             capture_monotonic_ns=stamp, label=name))
        return dict(rows=rows, **self.flags)
