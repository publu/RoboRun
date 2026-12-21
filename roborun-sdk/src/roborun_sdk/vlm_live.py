"""One-shot live station port. Only the operator owns the Robot and approval path."""
import hashlib
import json
import sys
import time

from .attempts import fresh
from .client import SIM_APIS
from .vlm import CameraFrame, Snapshot, _validate


class LivePort:
    def __init__(self, robot, embodiment, camera):
        self._api = robot.api
        self.simulated = robot.api in SIM_APIS
        if self.simulated and SIM_APIS[robot.api] != embodiment:
            raise ValueError("Wrong simulation endpoint")
        wrist = self.simulated and embodiment == "arm" and camera == "wrist"
        if embodiment not in ("arm", "rover") or (camera not in ("top", "front", "left", "right") and not wrist):
            raise ValueError("Expected arm or rover and a supported station camera")
        self.robot, self.kind, self.camera = robot, embodiment, camera
        self.instance = self.pending = None

    def _check_endpoint(self):
        if self.robot.api != self._api:
            raise RuntimeError("Station endpoint changed")

    def _state(self):
        self._check_endpoint()
        state = self.robot.state()
        profile = state.get("profile")
        valid = profile == "t701_ht" if self.kind == "arm" else (
            profile in ("rover", "my_rover") or state.get("kind") in ("rover", "wheeled"))
        if self.simulated:
            valid = profile == "mujoco_" + self.kind and state.get("measurement_source") == "simulated"
        if (not valid or state.get("simulated") is not self.simulated or state.get("simulation")
                or not state.get("instance") or self.instance not in (None, state["instance"])):
            raise RuntimeError(f"Missing or changed {self.kind} station")
        self.instance = state["instance"]
        sensor = state.get("cameras", {}).get(self.camera, {})
        if sensor.get("state") != "streaming":
            raise RuntimeError("Selected live camera missing or offline")
        return state

    def snapshot(self):
        self._check_endpoint()
        caps = self.robot.capabilities()
        inventory = self.robot.cameras()
        cards = inventory["cameras"]
        state = self._state()
        card = next((c for c in cards if c["id"] == self.camera), None)
        if not card:
            raise RuntimeError("Camera missing from station inventory")
        ready = (state.get("ready") is True and state.get("moving") is False
                 and not state.get("task") and not state.get("fault")
                 and fresh(state.get("feedback_age_s"), .14))
        if self.simulated:
            data = dict(state["telemetry"])
            if any(obj.get("simulated") is not True for obj in (data, caps, inventory, card)):
                raise RuntimeError("Missing simulation provenance")
            tools = caps["tools"]
            if isinstance(tools, list):
                tools = {t["name"]: dict(frame=t["description"], parameters={
                    k: [v["unit"], v["min"], v["max"]] for k, v in t["parameters"].items()
                }) for t in tools}
            ready = ready and caps.get("plans") is True
            stable = {k: v for k, v in data.items() if k != "capture_monotonic_ns"}
            revision = hashlib.sha256(json.dumps([self.instance, card, stable, state["stop_epoch"], tools],
                                                  sort_keys=True).encode()).hexdigest()
            return Snapshot(self.instance, revision, {self.camera: dict(requires_frame_attestation=True)},
                            tools if ready else {}, data, ready)
        if self.kind == "arm":
            pad = self.robot.tactile()
            data = dict(contact=pad.get("contact"), tactile_status=pad.get("status"))
            ready = (ready and caps.get("plans") is True and state.get("controller") is True
                     and state.get("motion_enabled") is False and not state.get("episode_id"))
            for side in ("left", "right"):
                arm = state["arms"][side]
                manip = state["manipulator"][side]
                motors = arm["motors"]
                ready = (ready and arm.get("ok") is True and arm["can"]["state"] == "OK"
                         and not manip.get("last_error") and not manip.get("fault_active")
                         and len(motors) == caps.get("motors_per_arm") == 8
                         and all(m.get("fresh") is True and m.get("fault") == 0 for m in motors))
                data[side] = dict(joints_rad=arm["joints_rad"], tool_pos_m=arm["tool_pos_m"],
                                  gripper_rad=arm["gripper_rad"])
            tools = {"lift_left": dict(frame="arm base +z", parameters={"mm": ["mm", 1, 10]})}
        else:
            base = state.get("base", {})
            if not all(type(base.get(k)) in (int, float) for k in ("x", "y", "yaw")):
                raise RuntimeError("Missing measured rover odometry")
            data = dict(odom_x_m=base["x"], odom_y_m=base["y"], odom_yaw_rad=base["yaw"])
            ready = ready and caps.get("body_move") is True and state.get("motion_enabled") is True
            tools = {"forward": dict(frame="base +x", parameters={"cm": ["cm", 1, 5]})}
        revision = hashlib.sha256(json.dumps([card, data, state.get("stop_epoch")], sort_keys=True).encode()).hexdigest()
        return Snapshot(hashlib.sha256(self.instance.encode()).hexdigest(), revision,
                        {self.camera: dict(requires_frame_attestation=True)}, tools if ready else {}, data, ready)

    def blurred_jpeg(self, camera):
        if camera != self.camera:
            raise ValueError("Wrong camera")
        self._state()
        jpeg, captured = self.robot.attested_frame(camera)
        self._state()
        if not fresh(time.monotonic() - captured, .5):
            raise ValueError("Image withheld: stale JPEG capture timestamp")
        return CameraFrame(camera, jpeg, captured, redacted=True)

    def review(self, preview, *, simulation_approval=None):
        """Bind one Agent preview to the exact station request shown before approval."""
        self.pending = None
        action = preview["action"]
        current = self.snapshot()
        if not current.ready or current.revision != preview["revision"]:
            raise RuntimeError("Robot changed before review")
        _validate(current.tools, action)
        args = action["arguments"]
        if self.simulated:
            step = action
        elif self.kind == "arm":
            step = dict(action="move_cartesian", side="left", orientation="keep",
                        delta_m=[0., 0., args["mm"] / 1000], clamp_table=False)
        if self.simulated or self.kind == "arm":
            plan = self.robot.plan("", provider="direct", steps=[step], execute=False)["plan"]
            if (plan.get("executable") is not True or plan.get("provider") != "direct"
                    or plan.get("steps") != [step] or not plan.get("id")):
                raise RuntimeError("Station refused or changed the direct preview")
            if self.simulated and plan.get("simulated") is not True:
                raise RuntimeError("Missing simulation plan tag")
            request = {k: plan[k] for k in ("id", "steps", "missing_views", "constraints", "expires_at")}
        else:
            request = dict(prompt=f"Drive forward {args['cm']} cm then stop", duration_s=1)
        if self.simulated:
            request["simulated"] = True
        print("Station request", json.dumps(request))
        phrase = "approve " + preview["approval_id"][:8]
        if self.simulated and simulation_approval is not None:
            if not preview["approval_id"] or simulation_approval != preview["approval_id"]:
                raise PermissionError("Simulation approval mismatch")
        else:
            label = "simulation" if self.simulated else "physical"
            if not sys.stdin.isatty() or not sys.stdout.isatty():
                raise PermissionError("Approval requires an interactive terminal")
            if input(f"Approve this {label} action once? Type '{phrase}' > ") != phrase:
                raise PermissionError("Action declined")
        self.pending = (json.dumps(action, sort_keys=True), preview["revision"], request,
                        time.monotonic())

    def execute(self, proposal, expected, stopped):
        self._check_endpoint()
        pending, self.pending = self.pending, None
        if (not pending or pending[:2] != (json.dumps(proposal, sort_keys=True), expected.revision)
                or time.monotonic() - pending[3] > 5 or stopped.is_set()):
            raise RuntimeError("No matching reviewed request")
        request = pending[2]
        if self.simulated or self.kind == "arm":
            job = self.robot.execute_plan(request["id"])["task"]
        else:
            job = self.robot.body_move(**request)
        if self.simulated:
            if job.get("simulated") is not True:
                raise RuntimeError("Missing simulation task tag")
            self.task_id = job["id"]
        started = time.monotonic()
        deadline = started + 30
        while time.monotonic() < deadline and not stopped.is_set():
            state = self._state()
            latest = state.get("latest") or {}
            if latest.get("id") == job["id"]:
                job = latest
            if job["status"] in ("failed", "stopped", "cancelled"):
                raise RuntimeError("Station did not complete the action")
            if (job["status"] == "done" and state.get("moving") is False
                    and fresh(state.get("feedback_age_s"), .14)
                    and state["feedback_age_s"] < time.monotonic() - started):
                return
            time.sleep(.1)
        raise RuntimeError("Completion unconfirmed")

    def stop(self):
        self._check_endpoint()
        self.pending = None
        self.robot.stop()
        return self.robot.stop_status()
