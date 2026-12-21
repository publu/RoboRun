import io
import json
from pathlib import Path
import subprocess
import sys
from unittest.mock import Mock

import pytest
from roborun_sdk import cli
from roborun_sdk.client import Robot, RobotError

CONSENT = dict(image_transfer=True, paid=True, max_cost_usd=0.5)
JOB = dict(id="job_1", status="queued", stage="goal", request_id="one")
PLAN = json.loads((Path(__file__).parent / "data/vector_plan_v1.json").read_text())


def response(data, status=200, size="320x240"):
    result = io.BytesIO(json.dumps(data).encode())
    result.status = status
    result.headers = {"X-RoboRun-Source-Size": size}
    return result


def test_calls():
    robot = Robot()
    robot._open = Mock(
        side_effect=[
            response(JOB, 202),
            response(JOB),
            response(dict(verified=True, vector_plan=PLAN)),
            response(dict(JOB, status="cancelled"), 202),
        ]
    )
    assert robot.imagine("lift", side="right", consent=CONSENT, request_id="one") == JOB
    assert robot.imagination_job("job_1") == JOB
    assert robot.vector_plan("job_1")["vector_plan"] == PLAN
    assert robot.cancel_imagination("job_1")["status"] == "cancelled"
    base = "/v1/imagination/jobs"
    assert [c.args[:2] for c in robot._open.call_args_list] == [
        ("POST", base),
        ("GET", base + "/job_1"),
        ("GET", base + "/job_1/result"),
        ("POST", base + "/job_1/cancel"),
    ]
    assert robot._open.call_args_list[0].args[3] == {"Idempotency-Key": "one"}


@pytest.mark.parametrize("size,verified", [("", True), ("200x240", True), ("320x240", False)])
def test_unverified(size, verified):
    robot = Robot()
    robot._open = Mock(return_value=response(dict(verified=verified, vector_plan=PLAN), size=size))
    with pytest.raises(RobotError):
        robot.vector_plan("job_1")


@pytest.mark.parametrize("size", ["4097x240", "320x4097", "3_20x240", "+320x240", "320x0"])
def test_invalid_source_size(size):
    robot = Robot()
    robot._open = Mock(return_value=response(dict(verified=True, vector_plan=PLAN), size=size))
    with pytest.raises(RobotError, match="invalid_response"):
        robot.vector_plan("job_1")


def test_guards():
    robot = Robot()
    robot._open = Mock(side_effect=RobotError(404, "absent", "old"))
    with pytest.raises(RobotError):
        robot.imagination_job("../stop")
    with pytest.raises(RobotError):
        robot.imagine("lift", side="right", consent=dict(CONSENT, paid=False), request_id="one")
    robot._open.assert_not_called()
    with pytest.raises(RobotError, match="unsupported"):
        robot.imagine("lift", side="right", consent=CONSENT, request_id="one")
    robot._open.assert_called_once()


def test_cli(monkeypatch, capsys):
    send = Mock(
        side_effect=[
            response(JOB, 202),
            response(JOB),
            response(dict(verified=True, vector_plan=PLAN)),
            response(dict(JOB, status="cancelled"), 202),
        ]
    )
    monkeypatch.setattr(Robot, "_open", send)
    args = ["imagine", "submit", "lift", "--side", "right", "--max-cost-usd", "0.5", "--request-id", "one"]
    assert cli.main(args) == 0
    assert json.loads(capsys.readouterr().out)["preview"]
    send.assert_not_called()
    assert cli.main(args + ["--confirm"]) == 0
    for op in ("status", "result", "cancel"):
        assert cli.main(["imagine", op, "job_1"]) == 0
    assert send.call_count == 4


def test_clean_import():
    src = str(Path(__file__).resolve().parents[1] / "src")
    subprocess.run(
        [
            sys.executable,
            "-IS",
            "-c",
            "import sys; sys.path.insert(0,sys.argv[1]); from roborun_sdk.client import Robot; assert Robot.imagine",
            src,
        ],
        check=True,
    )


def test_example_stops_on_cancellation(monkeypatch):
    import runpy
    import time

    example = Path(__file__).resolve().parents[1] / "examples/imagine.py"
    send = Mock(side_effect=[response(JOB, 202), response(dict(JOB, status="cancelling"))])
    close = Mock()
    monkeypatch.setattr(Robot, "_open", send)
    monkeypatch.setattr(Robot, "close", close)
    monkeypatch.setattr(time, "sleep", lambda _: None)
    monkeypatch.setattr(sys, "argv", [str(example), "lift", "--side", "right", "--max-cost-usd",
                                      "0.5", "--request-id", "one", "--confirm"])
    runpy.run_path(str(example), run_name="__main__")
    assert send.call_count == 2
    close.assert_called_once()
