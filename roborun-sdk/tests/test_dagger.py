import threading
from unittest.mock import Mock, patch
import pytest
from roborun_sdk.client import Robot
from roborun_sdk.policy.runner import PolicyRunner
from roborun_sdk.policy.provider import Chunk, Observation, plain_needs
from roborun_sdk.policy.supervised import Supervised


def state(stage="proposal", rev=2):
    return dict(
        state=stage,
        revision=rev,
        session_id="a" * 32,
        episode_id="b" * 32,
        mode="shadow",
        owner={"proposal": "policy", "expert": "expert"}.get(stage),
        decision_id=None if stage == "observing" else "c" * 32,
        policy_paused=stage not in ("proposal", "observing"),
        **(dict(observation=dict(t=1, side="right", q_rad=[0] * 7, gripper=0.5)) if stage=="proposal" else {}),
    )


def test_revision():
    robot = Robot()
    robot.call = Mock(side_effect=[state(), state("expert", 4)])
    robot.dagger_transition("takeover")
    assert robot.call.call_args.args[2] == dict(
        action="takeover",
        expected_revision=2,
        session_id="a" * 32,
        decision_id="c" * 32,
    )


def test_stale():
    robot = Robot()
    robot.call = Mock(return_value=state("expert", 3))
    with pytest.raises(ValueError):
        robot.dagger_transition("submit", expected_revision=2)
    assert robot.call.call_count == 1


@pytest.mark.parametrize("kind", ["submit", "drop", "timeout", "takeover"])
def test_backend(kind, tmp_path):
    robot = Robot()
    robot.call = Mock(
        side_effect=[
            state("observing", 1),
            state(),
            state("expert", 3) if kind == "takeover" else state(),
            state("review", 3),
        ]
    )
    provider = Mock(name="local")
    provider.needs.return_value = plain_needs(("right",))
    gate = threading.Event()

    def act(obs):
        assert isinstance(obs, Observation)
        if kind == "timeout":
            gate.wait(2)
        return None if kind == "drop" else Chunk({"right": [[0] * 7 + [0.5]]}, 1)

    provider.act.side_effect = act
    runner = PolicyRunner(
        provider,
        prompt="test",
        supervised=Supervised(robot, 0.05),
        config={},
        runtime=tmp_path,
    )
    if kind == "takeover":
        with pytest.raises(ValueError):
            runner.run()
        assert robot.call.call_count == 3
    else:
        runner.run()
        assert robot.call.call_args.args[2]["action"] == kind
    gate.set()
    assert provider.act.call_count == 1
    assert all("/dagger/" in c.args[1] for c in robot.call.call_args_list)


def test_cli(capsys):
    from roborun_sdk import cli

    with patch.object(Robot, "dagger_status", return_value=state()):
        assert cli.main(["dagger", "status"]) == 0
    assert "observation" not in capsys.readouterr().out


def test_default_shadow():
    robot = Robot()
    robot.call = Mock(return_value=state("observing", 1))
    robot.dagger_transition(
        "start", side="left", recording_consent=True, policy_version="one", round_id="r"
    )
    assert robot.call.call_args.args[2]["mode"] == "shadow"


def test_mismatched_ack():
    robot = Robot()
    robot.call = Mock(
        side_effect=[state(), dict(state("expert", 3), decision_id="f" * 32)]
    )
    with pytest.raises(ValueError):
        robot.dagger_transition("takeover")

@pytest.mark.parametrize("bad", [
    {}, {"state": "proposal"}, dict(state(), revision=True),
    dict(state(), counters={"drops": "invalid"}), dict(state(), observation={}),
    dict(state(), owner="expert"), dict(state(), mode="other"),
])
def test_bad_status(bad):
    robot = Robot()
    robot.call = Mock(return_value=bad)
    with pytest.raises(ValueError):
        robot.dagger_status()


def test_oversized_and_duplicate():
    from io import BytesIO
    from roborun_sdk.client import RobotError
    for raw in (b" " * 65536 + b"{}", b'{"state":"idle","state":"idle","policy_paused":true}'):
        robot = Robot()
        robot._open = Mock(return_value=BytesIO(raw))
        with pytest.raises(RobotError):
            robot.dagger_status()


def test_shadow_ack_mismatch():
    robot = Robot()
    robot.call = Mock(return_value=dict(state("observing", 1), mode="supervised"))
    with pytest.raises(ValueError):
        robot.dagger_transition("start", round_id="r", recording_consent=True)


def test_cli_malformed(capsys):
    from roborun_sdk import cli
    with patch.object(Robot, "call", return_value={"unexpected": "sentinel"}):
        assert cli.main(["dagger", "status"]) == 1
    out = capsys.readouterr()
    assert not out.out and out.err.strip() == "Teaching request failed"


@pytest.mark.parametrize("remote", [True, None, 0])
def test_local_only(remote, tmp_path):
    from roborun_sdk.policy.provider import PolicyRefused
    robot = Robot()
    robot.call = Mock(side_effect=[state("observing", 1), state(), state(), state("review", 3)])
    provider = Mock()
    provider.needs.return_value = plain_needs(("right",), remote=remote)
    with patch("roborun_sdk.policy.runner.Station") as station:
        runner = PolicyRunner(provider, prompt="test", supervised=Supervised(robot),
                              config={}, runtime=tmp_path)
        with pytest.raises(PolicyRefused):
            runner.check()
        runner.run()
        station.assert_not_called()
    provider.start.assert_not_called()
    provider.act.assert_not_called()
    assert robot.call.call_args.args[2]["action"] == "drop"


@pytest.mark.parametrize("bad", ["x"*16384, float("inf"), float("nan")])
def test_request_bounds_before_transport(bad):
    robot = Robot()
    robot._session = Mock(side_effect=AssertionError)
    with pytest.raises(ValueError, match="Invalid or oversized teaching request"):
        robot.dagger_transition("start", round_id=bad)
    robot._session.assert_not_called()
