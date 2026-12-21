"""Opt-in real SDK over loopback with MuJoCo and EGL. Run inside unshare -Urn."""
import math
import os
from pathlib import Path
import subprocess
import sys
import time

import pytest

from roborun_sdk import Robot, RobotError
from roborun_sdk.vlm_live import LivePort


def check_landmarks(row, kind):
    if kind == "rover":
        assert "link_points_m" not in row
        return
    assert list(row["link_points_m"]) == ["left"]
    points = row["link_points_m"]["left"]
    assert len(points) == 4 and points[-1] == row["tool_pos_m"]
    assert all(len(p) == 3 and all(math.isfinite(v) for v in p) for p in points)
    yaw, reach, lift = row["qpos"][:3]
    x = (.35 + reach) * math.cos(yaw)
    y = (.35 + reach) * math.sin(yaw)
    expected = [[0, 0, .4], [x, y, .4], [x, y, .21 + lift], [x, y, .137 + lift]]
    for point, target in zip(points, expected):
        assert point == pytest.approx(target, abs=1e-9)


@pytest.mark.parametrize("kind,port", [("arm", 18120), ("rover", 18121)])
def test_station(kind, port):
    if os.getenv("ROBORUN_TEST_MUJOCO_STATION") != "1":
        pytest.skip("requires dedicated simulation ports and EGL")
    root = Path(__file__).resolve().parents[1]
    env = dict(os.environ, MUJOCO_GL="egl",
               PYTHONPATH=os.pathsep.join([str(root / "src"), str(root.parent / "roborun-station/src")]))
    variation = ["--object", ".38", ".06"] if kind == "arm" else ["--goal", "2", "-.4", "--obstacle", "1", ".3"]
    process = subprocess.Popen([sys.executable, str(root / "examples/sim_station.py"), kind, *variation], env=env)
    robot = Robot(f"http://127.0.0.1:{port}")
    try:
        for _ in range(150):
            assert process.poll() is None
            try:
                assert robot.health()["simulated"] is True
                break
            except RobotError:
                time.sleep(.05)
        else:
            pytest.fail("Simulation did not start")
        assert process.poll() is None
        assert robot._policy() is None
        caps = robot.capabilities()
        assert caps["compatible_models"][0]["family"] == "codex"
        for model in caps["compatible_models"]:
            assert model["cameras"] == [c["id"] for c in caps["cameras"]]
            assert model["actions"] == [t["name"] for t in caps["tools"]]
        check_landmarks(robot.state()["telemetry"], kind)
        for card in robot.cameras()["cameras"]:
            port_api = LivePort(robot, kind, card["id"])
            assert port_api.snapshot().ready
            first = port_api.blurred_jpeg(card["id"])
            assert b"simulated=true" in first.jpeg
            assert port_api.blurred_jpeg(card["id"]).captured_at > first.captured_at
        if kind == "arm":
            assert robot.state()["telemetry"]["object_pos_m"][:2] == pytest.approx([.38, .06])
            action = dict(tool="lift_left", arguments=dict(mm=70))
            plan = robot.plan("", provider="direct", steps=[action])["plan"]
            with pytest.raises(RobotError):
                Robot(robot.api).execute_plan(plan["id"])
            job = robot.execute_plan(plan["id"])["task"]
        else:
            job = robot.body_move("Drive forward 20 cm then stop", duration_s=2)
        time.sleep(.3)
        state = robot.state()
        check_landmarks(state["telemetry"], kind)
        assert state["moving"] and max(map(abs, state["telemetry"]["qvel"])) > .001
        assert robot.stop()["confirmed"]
        stopped = robot.state()["telemetry"]
        check_landmarks(stopped, kind)
        assert not any(stopped["qvel"])
        time.sleep(.1)
        assert robot.state()["telemetry"]["qpos"] == stopped["qpos"]
        replay = robot.call("GET", "/v1/sim/replay/" + job["id"])
        assert replay["simulated"] and replay["task"]["status"] == "stopped"
        assert len(replay["rows"]) > 1 and all(row["simulated"] for row in replay["rows"])
        for row in replay["rows"]:
            check_landmarks(row, kind)
    finally:
        process.terminate()
        process.wait(timeout=10)
