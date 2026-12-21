import io
import json
import runpy
from pathlib import Path
from unittest.mock import patch

import pytest
from roborun_sdk import Robot

EXAMPLES = Path(__file__).parents[1] / "examples"


def test_offline(capsys):
    with patch("sys.argv", ["example"]), patch.object(Robot, "_open", side_effect=AssertionError):
        runpy.run_path(str(EXAMPLES / "agentic_workflow.py"), run_name="__main__")
    row = json.loads(capsys.readouterr().out)
    assert row["approved"] is False
    assert row["approval_recorded"] is False
    assert row["approval_reason"] == "missing_receipt" and row["station_authenticated"] is False
    assert row["pads"][1][1:] == ["stale", None]
    assert row["physical_accuracy"] is None and row["label"] == "miss"


def test_review(capsys):
    report = dict(outcome="aborted", measurement_source="fixture", executed=[], issues=["stale"], next_steps=[])
    with patch("sys.argv", ["review", "a"*32]), patch.object(Robot, "diagnose_rollout", return_value=report):
        runpy.run_path(str(EXAMPLES / "supervised_round.py"), run_name="__main__")
    assert "stale" in capsys.readouterr().out


def test_view():
    robot = Robot()
    with patch.object(robot, "_open", return_value=io.BytesIO(b"video")) as get:
        assert robot.rollout_view("a"*32, "top") == b"video"
        with pytest.raises(ValueError):
            robot.rollout_view("a"*32, "../unknown")
        get.assert_called_once_with("GET", "/v1/rollouts/"+"a"*32+"/views/top")


def test_shadow(capsys):
    from unittest.mock import Mock
    example = runpy.run_path(str(EXAMPLES / "agentic_workflow.py"))
    robot = Mock(spec=Robot)
    robot.dagger_transition.side_effect = [
        dict(episode_id="e"), dict(decision_id="d", observation=dict(q_rad=[0]*7, gripper=.4)),
        dict(rollout_id="r"), {}, {}, dict(rollout_id="c"), {}, {}]
    robot.diagnose_rollout.return_value = {"issues": ["unmeasured"]}
    with patch("select.select", side_effect=[([], [], []), ([1], [], [])]), patch("sys.stdin.isatty", return_value=True), patch("builtins.input", side_effect=[
            "record", "takeover", "[0,0,0,0,0,0,0,0.5]"]):
        example["shadow"](robot, {"ready": True})
    robot.execute_plan.assert_not_called()
    assert robot.dagger_transition.call_args_list[0].kwargs["round_id"] in capsys.readouterr().out
    assert [c.args[0] for c in robot.dagger_transition.call_args_list] == [
        "start", "proposal", "submit", "takeover", "heartbeat", "label", "release", "finish"]


def test_low_coverage(capsys):
    report = dict(outcome="verified", measurement_source="simulated", executed=[{}], issues=[], next_steps=[],
                  metrics=dict(actual=dict(joint_rad=dict(coverage=.9, gaps_s=[]))), measured=[{}])
    with patch("sys.argv", ["review", "a"*32]), patch.object(Robot, "diagnose_rollout", return_value=report):
        runpy.run_path(str(EXAMPLES / "supervised_round.py"), run_name="__main__")
    assert "Hold for investigation" in capsys.readouterr().out


@pytest.mark.parametrize("result,message", [(True, "Stop confirmed"), (False, "STOP UNCONFIRMED"),
                                            (RuntimeError("sensitive"), "STOP UNCONFIRMED")])
def test_interrupt(result, message):
    state = dict(ready=True, measurement_source="simulated", blockers=[], faults={})
    with patch("roborun_sdk.Robot") as factory, patch("sys.argv", ["example", "--station", "--shadow"]), \
            patch("sys.stdin.isatty", return_value=True), patch("builtins.input", return_value="record"):
        robot = factory.return_value
        robot.observe.return_value = state
        robot.dagger_transition.side_effect = [dict(episode_id="e"), KeyboardInterrupt()]
        robot.stop.side_effect = [result if isinstance(result, Exception) else dict(confirmed=result)]
        with pytest.raises(SystemExit, match=message) as exc:
            runpy.run_path(str(EXAMPLES / "agentic_workflow.py"), run_name="__main__")
        robot.stop.assert_called_once_with()
        assert "sensitive" not in str(exc.value)
        if result is not True:
            assert "on-site" in str(exc.value)


@pytest.mark.parametrize("rid,hint", [("ROLLOUT_ID", "32 lowercase"), ("b"*32, "roborun observe")])
def test_review_failure(rid, hint):
    with patch("sys.argv", ["review", rid]), patch.object(Robot, "diagnose_rollout", side_effect=ValueError("sensitive")):
        with pytest.raises(SystemExit, match=hint) as exc:
            runpy.run_path(str(EXAMPLES / "supervised_round.py"), run_name="__main__")
        assert "sensitive" not in str(exc.value)


def test_offline_pair(capsys, monkeypatch):
    monkeypatch.syspath_prepend(str(EXAMPLES))
    with patch("sys.argv", ["review", "--demo"]), patch.object(Robot, "_open", side_effect=AssertionError):
        runpy.run_path(str(EXAMPLES / "supervised_round.py"), run_name="__main__")
    out = capsys.readouterr().out
    assert "simulated" in out and "stale" in out
    with patch("sys.argv", ["example", "--pad", "Index-Middle", "--pad", "B"]):
        runpy.run_path(str(EXAMPLES / "agentic_workflow.py"), run_name="__main__")
    assert json.loads(capsys.readouterr().out)["pads"][0][1:] == ["missing", None]


def test_lost_lease_stops_before_label():
    from unittest.mock import Mock
    shadow = runpy.run_path(str(EXAMPLES / "agentic_workflow.py"))["shadow"]
    robot = Mock(spec=Robot)
    robot.dagger_transition.side_effect = [
        dict(episode_id="e"), dict(decision_id="d", observation=dict(q_rad=[0]*7, gripper=.4)),
        dict(rollout_id="r"), {}, TimeoutError()]
    robot.stop.return_value = dict(confirmed=True)
    with patch("sys.stdin.isatty", return_value=True), patch("select.select", return_value=([], [], [])), \
            patch("builtins.input", side_effect=["record", "takeover"]), pytest.raises(SystemExit, match="lease"):
        shadow(robot, {"ready": True})
    robot.stop.assert_called_once_with()
    assert [c.args[0] for c in robot.dagger_transition.call_args_list] == [
        "start", "proposal", "submit", "takeover", "heartbeat"]


def test_simulated_local_match_is_never_approved():
    example = runpy.run_path(str(EXAMPLES / "agentic_workflow.py"))
    binding = dict(rollout_id="a"*32, plan_id="b"*32, task_id="c"*32, trajectory_digest="d"*64)
    data = dict(example["fixture"](), **binding, approval=dict(binding, approved=True, verified=True))
    report = example["replay"](data)
    assert report["source"] == "simulated" and report["approval_recorded"] is True
    assert report["station_authenticated"] is report["approved"] is False
    assert report["approval_reason"] == "unauthenticated_local_record"
