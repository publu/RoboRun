import io
import json
from unittest.mock import Mock

import pytest
from roborun_sdk import cli
from roborun_sdk.client import Robot, RobotError

JID = "a" * 32
DATASET = "b" * 64
JOB = {"id": JID, "request_id": "c" * 32, "status": "queued", "stage": "queued"}
BODY = {
    "dataset_id": DATASET,
    "manifest_digest": DATASET,
    "round_id": "r1",
    "base_policy": "hold-v1",
    "seed": 7,
    "request_id": "one",
    "consent": {"upload": True, "paid": True, "max_cost_usd": 1},
}


def response(data, status=202):
    stream = io.BytesIO(json.dumps(data).encode())
    stream.status = status
    return stream


def test_methods():
    robot = Robot()
    robot._open = Mock(
        side_effect=[
            response(JOB),
            response(
                dict(
                    JOB, dataset_id=DATASET, candidate_id=None, metrics=None, cost=0.5
                ),
                200,
            ),
            response(JOB),
        ]
    )
    assert robot.finetune(**BODY) == JOB
    assert robot.finetune_job(JID)["cost"] == 0.5
    assert robot.cancel_finetune(JID) == JOB
    submit, status, cancel = [c.args for c in robot._open.call_args_list]
    assert submit[3] == {"Idempotency-Key": "one"}
    assert status[:2] == ("GET", "/v1/finetunes/" + JID)
    assert cancel[:3] == ("POST", status[1] + "/cancel", {})


@pytest.mark.parametrize(
    "change",
    [{"paid": 1}, {"upload": False}, {"extra": True}, {"max_cost_usd": float("nan")}],
)
def test_consent(change):
    robot = Robot()
    robot._open = Mock()
    with pytest.raises((PermissionError, ValueError)):
        robot.finetune(**dict(BODY, consent={**BODY["consent"], **change}))
    robot._open.assert_not_called()


def test_closed():
    robot = Robot()
    robot._open = Mock(return_value=response(dict(JOB, extra="hidden")))
    with pytest.raises(RobotError):
        robot.finetune(**BODY)
    with pytest.raises(ValueError):
        robot.cancel_finetune("../job")
    assert robot._open.call_count == 1


def test_local_only():
    robot = Robot()
    robot.api = "https://example.invalid"
    with pytest.raises(RobotError) as exc:
        robot.finetune(**BODY)
    assert exc.value.status == 403


def test_cli(monkeypatch, capsys):
    robot = Mock()
    for method in (robot.finetune, robot.finetune_job, robot.cancel_finetune):
        method.return_value = JOB
    monkeypatch.setattr("roborun_sdk.client.Robot", lambda: robot)
    cli.main(
        [
            "finetune",
            "submit",
            "--dataset-id",
            DATASET,
            "--manifest-digest",
            DATASET,
            "--round-id",
            "r1",
            "--base-policy",
            "hold-v1",
            "--request-id",
            "one",
            "--seed",
            "7",
            "--max-cost-usd",
            "1",
            "--paid",
            "--upload",
        ]
    )
    cli.main(["finetune", "status", JID])
    cli.main(["finetune", "cancel", JID])
    assert robot.finetune.call_args.kwargs["consent"] == BODY["consent"]
    robot.finetune_job.assert_called_once_with(JID)
    robot.cancel_finetune.assert_called_once_with(JID)
    assert capsys.readouterr().out.count(JID) == 3


@pytest.mark.parametrize("case", ["oversize", "truncated", "upstream", "missing", "premature"])
def test_bad_status_response(case):
    robot = Robot()
    detail = dict(JOB, dataset_id=DATASET, candidate_id=JID, metrics=None, cost=1)
    if case == "missing":
        detail.update(status="succeeded", stage="succeeded")
    robot._open = Mock(return_value=response(detail, 200))
    if case == "oversize":
        robot._open.return_value = response("x" * 16385, 200)
    elif case == "truncated":
        robot._open.side_effect = OSError("sensitive diagnostic")
    elif case == "upstream":
        robot._open.side_effect = RobotError(403, "secret", "sensitive diagnostic")
    with pytest.raises(RobotError) as exc:
        robot.finetune_job(JID)
    assert "sensitive" not in str(exc.value)
    assert exc.value.body is None


def test_duplicate_status():
    robot = Robot()
    stream = io.BytesIO(b'{"status":"failed",' + json.dumps(JOB).encode()[1:])
    stream.status = 202
    robot._open = Mock(return_value=stream)
    with pytest.raises(RobotError):
        robot.finetune(**BODY)
