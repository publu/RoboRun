"""Save a simulation Agent turn, measured replay and synchronized LeRobot episode locally."""

import base64
import json
from pathlib import Path

from roborun_sdk import dataset
from roborun_sdk.sim_video import tag_videos
from roborun_sdk.client import SIM_APIS


def save(port, agent, out):
    robot = port.robot
    if not port.simulated or SIM_APIS.get(robot.api) != port.kind:
        raise ValueError("Simulation endpoint required")
    replay = robot.call("GET", "/v1/sim/replay/" + port.task_id)
    history = agent.replay()
    result = history[-1]
    task = replay["task"]
    rows = replay["rows"]
    if (
        not rows
        or task["status"] != "done"
        or task["id"] != port.task_id
        or result.get("stopped") is not False
        or task["action"] != result["executed"]
        or replay["instance"] != result["before"]["instance"]
        or task["after"]["qpos"] != result["after"]["telemetry"]["qpos"]
        or any(r.get("simulated") is not True for r in [replay, task, *rows, *history])
    ):
        raise ValueError("Incomplete or mismatched simulation rollout")
    root = Path(out)
    root.mkdir(parents=True, exist_ok=False)
    (root / "simulated-replay.json").write_text(
        json.dumps(dict(replay, history=history, physical_accuracy_eligible=False), allow_nan=False)
    )
    arm = port.kind == "arm"
    controls = (
        ["yaw_rad", "reach_m", "lift_m", "jaw_a_m", "jaw_b_m"]
        if arm
        else ["left_rad_s", "right_rad_s"]
    )
    state = (
        controls + ["object_" + k for k in ("x", "y", "z", "qw", "qx", "qy", "qz")]
        if arm
        else ["x_m", "y_m", "z_m", "yaw_rad", "left_rad", "right_rad"]
    )
    features = {
        "observation.state": dict(names=state),
        "action": dict(names=controls),
        "physical_accuracy_eligible": dict(names=["physical_accuracy_eligible"], dtype="bool"),
        "simulated": dict(names=["simulated"], dtype="bool"),
        "expert": dict(names=["expert"], dtype="bool"),
    }
    columns = {
        "observation.state": [r["qpos"] for r in rows],
        "action": [r["ctrl"] for r in rows],
        "physical_accuracy_eligible": [False] * len(rows),
        "simulated": [True] * len(rows),
        "expert": [result["expert"]] * len(rows),
    }
    if arm:
        features["observation.force"] = dict(names=["pad_a", "pad_b"], units="N")
        columns["observation.force"] = [
            [r["force_n"][n] for n in ("pad_a", "pad_b")] for r in rows
        ]
    cameras = {
        "observation.images.front": [
            (i, base64.b64decode(r["front_jpeg"], validate=True))
            for i, r in enumerate(rows)
        ]
    }
    dataset.append_episode(
        root / "simulated-lerobot",
        robot_type="mujoco_" + port.kind,
        robot=port.instance,
        profile="simulated",
        fps=20,
        features=features,
        rows=columns,
        cameras=cameras,
        prompt="simulated=true " + history[-2]["question"],
        extras=dict(
            simulated=True,
            physical_accuracy_eligible=False,
            measurement_source="simulated",
            expert=result["expert"],
            proposed=result["proposed"],
            executed=result["executed"],
            task_id=task["id"],
        ),
    )
    tag_videos(root / "simulated-lerobot")
    info_path = root / "simulated-lerobot/meta/info.json"
    info = json.loads(info_path.read_text())
    info.update(simulated=True, physical_accuracy_eligible=False, measurement_source="simulated")
    info_path.write_text(json.dumps(info, indent=4))
