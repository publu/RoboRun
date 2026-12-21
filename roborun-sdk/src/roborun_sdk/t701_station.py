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
from .t701_links import envelope, landmarks, load_model
from .dashboard_agent import CAMERA_STALE_AFTER_S, schema, validate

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


WORKSPACE_MAX_AGE_S = CAMERA_STALE_AFTER_S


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


WAITING = "Waiting for fresh station readiness"


def connected(status):
    age = status.get("feedback_age_s")
    return bool(status.get("controller") is True and status.get("instance")
                and type(age) in (int, float) and 0 <= age < .18)


def readiness_reason(status):
    """Explain the native workspace check without granting readiness locally."""
    if not connected(status):
        age = status.get("feedback_age_s")
        if type(age) not in (int, float) or not 0 <= age < .14:
            return "feedback_stale"
        return "controller_unavailable"
    if not status.get("monitor_ready"):
        arms = status.get("arms") or {}
        # Prefer an explicit sensor veto over an absent peer report.
        for side in ("left", "right"):
            if isinstance(arms.get(side), dict) and arms[side].get("ok") is False:
                return "arm_unready:" + side
        for side in ("left", "right"):
            if not isinstance(arms.get(side), dict):
                return "arm_unready:" + side
        # Only top and front qualify. Native monitor accepts an unspecified
        # age on a streaming camera. Do not infer staleness from missing data.
        cameras = status.get("cameras") or {}
        stale = []
        for name in ("top", "front"):
            camera = cameras.get(name) or {}
            if camera.get("state") == "stale":
                stale.append(name)
            elif camera.get("state") == "streaming":
                age = camera.get("age_s")
                if type(age) in (float, int) and not 0 <= age < WORKSPACE_MAX_AGE_S:
                    stale.append(name)
                else:
                    return "monitor_unready"
        if stale:
            return "camera_stale:" + stale[0]
        return "workspace_camera_unavailable" if cameras else "monitor_unready"
    return "moving" if status.get("moving") else None


def tactile_ready(status):
    tactile = status.get("tactile") or {}
    return (tactile.get("ok") is True and tactile.get("status") == "fresh"
            and not tactile.get("stale") and not tactile.get("error"))


def scoped_interlocks(gate, side=None):
    """Only the validated target can narrow the arm checks. Always retain owner vetoes."""
    sides = (side,) if side in ("left", "right") else ("left", "right")
    return [*gate["global_interlocks"],
            *(reason for name in sides for reason in gate["arm_interlocks"][name])]


def gate(status, cameras, *, commissioned=False):
    arms = status["arms"]
    diagnostics = diagnose(arms, status.get("manipulator"))
    global_interlocks = [] if commissioned else [REVIEW_ONLY]
    arm_interlocks = {"left": [], "right": []}
    advisories = []
    transport = {}
    for side, report in diagnostics.items():
        blockers = arm_interlocks[side]
        arm = arms.get(side) or {}
        motors = arm.get("motors") or []
        transport[side] = dict(can=(arm.get("can") or {}).get("state") or "Unknown",
                               total=len(motors), expected=8,
                               fresh=sum(m.get("fresh") is True for m in motors),
                               fault_zero=sum(type(m.get("fault")) is int and m["fault"] == 0 for m in motors))
        geometry = report["geometry"]
        if geometry["state"] != "measured":
            blockers.append(side + ": " + geometry["detail"])
        for error in (report["last_error"], arm.get("last_error")):
            if error:
                reason = side + ": " + str(error).removeprefix(side + ": ")
                if reason not in blockers:
                    blockers.append(reason)
        summary = transport[side]
        if (arm.get("ok") is not True or summary["can"] != "OK"
                or not summary["total"] == summary["fresh"] == summary["fault_zero"] == 8):
            blockers.append(side + ": check motor feedback")
        if len(report["checks"]) != 7 or not all(j["command_ok"] for j in report["checks"]):
            blockers.append(side + ": joint readiness unverified")
    tactile = status.get("tactile") or {}
    fresh = tactile_ready(status)
    if not fresh:
        unplugged = tactile.get("status") == "unplugged" or tactile.get("error") == "PaXini adapter not found"
        label = "unplugged" if unplugged else "unavailable"
        advisories.append(f"PaXini {label} · tactile tasks unavailable")
    for name, card in cameras.items():
        if card.get("state") in ("failed", "offline", "retrying", "stale"):
            advisories.append(f"{name.capitalize()} camera {card['state']}")
    if not connected(status):
        global_interlocks.append("Controller feedback missing or stale")
    if status.get("ready") is not True or status.get("monitor_ready") is not True:
        global_interlocks.append(WAITING)
    if status.get("calibrated") is not True:
        global_interlocks.append("Table calibration unverified")
    if (status.get("moving") is not False or status.get("motion_enabled") or status.get("task")
            or any((status.get("holding") or {}).values())):
        global_interlocks.append("Controller active or idle state unknown")
    result = dict(mode="commissioned" if commissioned else "review_only",
                  motion_enabled=False, on_site_approval_required=True,
                  global_interlocks=global_interlocks, arm_interlocks=arm_interlocks,
                  advisories=advisories, tactile=tactile.get("status"), tactile_ready=fresh,
                  calibrated=status.get("calibrated") is True, transport=transport,
                  joint_diagnostics=diagnostics, cameras=cameras, recovery=RECOVERY)
    result["interlocks"] = scoped_interlocks(result)
    return result


class Station:
    camera_stale_after_s = WORKSPACE_MAX_AGE_S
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
        self.frame_locks = {name: threading.Lock() for name in self.names}
        self.socket = str(Path(camera_socket).expanduser())
        if sys.platform.startswith("linux") and len(os.fsencode(self.socket)) >= 108:
            raise ValueError("Camera broker socket path exceeds the Linux AF_UNIX limit "
                             "(107 path bytes plus terminator). Use --camera-socket with a shorter path.")
        self.filters = {}
        self.instance = uuid.uuid4().hex
        self.epoch = 0
        self.camera_info = {}
        self.link_model = load_model(os.environ.get("ROBORUN_T701_SDK_DIR"))

    def frame(self, name):
        if name not in self.names:
            raise ValueError
        if self.camera_info.get(name, {}).get("state") in ("failed", "offline", "retrying"):
            raise RuntimeError("Camera unavailable")
        # A secondary camera must never hold another camera's broker or privacy filter lock.
        lock = self.frame_locks[name]
        if not lock.acquire(timeout=.75):
            raise RuntimeError("Camera busy")
        try:
            return self._capture(name)
        except (OSError, EOFError, KeyError, TypeError, ValueError) as exc:
            raise RuntimeError("Camera unavailable") from exc
        finally:
            lock.release()

    def _capture(self, name):
        from . import cameras, camera_privacy
        import numpy as np
        import cv2
        with socket.socket(socket.AF_UNIX) as conn:
            conn.settimeout(.75)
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
        reasons = self.motion_gate["interlocks"]
        if self.motion_gate["mode"] == "review_only":
            # Agent.station_status invalidates tasks on a monitor gap. Scene
            # descriptions must survive that gap when pose and contact are stable.
            reasons = [reason for reason in reasons if reason != WAITING]
        return dict(qpos=[self.status.get("instance"), self.status["moving"], pose,
                          reasons, self.status.get("stop_epoch")])

    read_station = staticmethod(read_station)
    build_gate = staticmethod(gate)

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
        self.motion_gate = self.build_gate(s, self.camera_info)
        for side, report in self.motion_gate["joint_diagnostics"].items():
            for key in report["geometry"]["invalid_fields"]:
                if side in s["arms"]:
                    s["arms"][side][key] = None
        contact = connected(s)
        ok = contact and bool(s.get("monitor_ready"))
        # Review can use its independently timestamped camera broker while the
        # controller's aggregate workspace-camera monitor is waiting for a frame.
        review = {} if getattr(self, "commissioned", False) else {"review_connected": contact}
        telemetry = {
            side: {k: arm.get(k) for k in
                   ("joints_rad", "gripper_rad", "tool_pos_m", "low_z_mm", "table_z_mm")}
            for side, arm in s["arms"].items()
        }
        if contact:
            telemetry["gripper_rad"] = {
                side: value for side, arm in telemetry.items()
                if type(value := arm.get("gripper_rad")) in (int, float) and math.isfinite(value)
            }
        if contact and self.link_model:
            points = {side: landmarks(chain, s["arms"].get(side) or {})
                      for side, chain in self.link_model.items()}
            if all(points.values()):
                telemetry["link_points_m"] = points
                if all(len(getattr(chain, "limits", ())) == 7 for chain in self.link_model.values()):
                    telemetry["joints"] = {
                        side: [dict(name=name, q=q, q_min=lo, q_max=hi, unit="rad")
                               for q, (name, lo, hi) in zip(telemetry[side]["joints_rad"], chain.limits)]
                        for side, chain in self.link_model.items()
                    }
                    boxes = {side: envelope(chain, WORKSPACE) for side, chain in self.link_model.items()}
                    if all(lo < hi for box in boxes.values() for lo, hi in box):
                        telemetry["workspace_bounds_m"] = boxes
                        telemetry["workspace_source"] = "urdf_and_planner"
        return dict(ok=ok, ready=ok and not s["moving"], instance=self.instance, **review,
                    camera_stale_after_s=self.camera_stale_after_s,
                    readiness_reason=readiness_reason(s),
                    moving=s["moving"], motion_gate=self.motion_gate, agent_review=True,
                    telemetry=telemetry, **self.flags)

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
                    clearance_mm=clearance, projection_ok=inside and clearance is not None and clearance >= 0,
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
