import io
import json
from unittest.mock import Mock, patch

import pytest
from roborun_sdk import Robot, RobotError, cli
from roborun_sdk.attempts import tactile_state, timeline

ID = "b" * 32
DIGEST = "a" * 64
PAD = dict(fx=.2, fy=.3, fz=1, points_fz=[.4, .6], contact=True)
TOUCH = dict(ok=True, age_s=.01, pads={"Index-Middle": PAD})


def replay(source="fixture"):
    row = dict(source_s=1, valid=True, q_rad=[.1], gripper_rad=.4, tactile=TOUCH,
               cameras=dict(top=dict(age_s=.01)), sample_seq=1, reference_index=0,
               executed_action=dict(q_rad=[.11]))
    return dict(schema="roborun.diff/1", rollout_id=ID, plan_id=ID, task_id=ID, trajectory_digest=DIGEST,
                outcome="aborted", reason="feedback", measurement_source=source, samples=[row],
                references=[dict(t_s=0)], metrics=dict(trace=[dict(t_s=0, actual=[2, 3])]))


@pytest.mark.parametrize("label", ["success", "miss", "slip", "abort"])
def test_timeline(label):
    trial = timeline(replay(), label=label, prediction=label)
    assert trial["label"] == label and trial["physical_accuracy"] is None
    row = trial["samples"][0]
    assert row["camera_track"]["actual"] == [2, 3]
    assert row["tactile"]["pads"]["Index-Middle"] == PAD
    assert row["tactile"]["contact"] and row["gripper_rad"] == .4


@pytest.mark.parametrize("source", ["simulated", "fixture", "synthetic", "unknown"])
def test_no_synthetic_score(source):
    assert timeline(replay(source), label="miss", prediction="miss")["physical_accuracy"] is None


def test_scoring():
    data = replay("physical_measured")
    assert timeline(data, prediction="miss")["physical_accuracy"] is None
    assert timeline(data, label="miss", prediction="miss")["physical_accuracy"] == 1
    assert timeline(data, label="slip", prediction="miss")["physical_accuracy"] == 0
    data["samples"][0]["simulated"] = True
    assert timeline(data, label="miss", prediction="miss")["physical_accuracy"] is None


@pytest.mark.parametrize("raw, status", [
    (dict(TOUCH, age_s=.18), "stale"), (dict(TOUCH, pads={}), "missing"),
    (dict(TOUCH, pads={"a": dict(PAD, connected=False)}), "unplugged"),
    (dict(TOUCH, pads={"a": dict(PAD, age_s=.5)}), "stale")])
def test_contact_unknown(raw, status):
    state = tactile_state(dict(raw, contact=True))
    assert state["contact"] is None and not state["ok"] and state["status"] == status


def test_missing_pad_and_gap():
    data = replay()
    row = data["samples"][0]
    data["samples"].append(dict(row, sample_seq=3, source_s=2, tactile=None))
    result = timeline(data)
    assert result["samples"][1]["tactile"]["pad_status"]["Index-Middle"] == "missing"
    assert "sample sequence gap" in result["issues"]


def test_diagnose():
    data = replay()
    data["approval"] = dict(approved=True, verified=True, rollout_id=ID, task_id=ID, plan_id=ID, trajectory_digest=DIGEST)
    data["metrics"]["actual"] = dict(joint_rad=dict(gaps_s=[.2]))
    robot = Robot()
    robot.call = Mock(return_value=data)
    result = robot.diagnose_rollout(ID)
    robot.call.assert_called_once_with("GET", "/v1/rollouts/" + ID + "/diff")
    assert result["approval_recorded"] is True and result["executed"][0]["sample_seq"] == 1
    assert result["gaps_s"]["joint_rad"] == [.2] and result["next_steps"]
    assert result["proposed"]["references"] and result["measured"]


def test_observe():
    robot = Robot()
    state = dict(simulated=True, controller=True, ready=True, feedback_age_s=.01,
                 arms=dict(left=dict(ok=True, motors=[dict(fresh=True)])),
                 cameras=dict(top=dict(age_s=.51, state="streaming")),
                 manipulator=dict(left=dict(last_error="old", fault_active=False),
                                  right=dict(last_error="new", fault_active=True)))
    robot.call = Mock(side_effect=[{"features": {}}, {"tools": []}, TOUCH, state])
    obs = robot.observe()
    assert obs["measurement_source"] == "simulated" and not obs["ready"]
    assert obs["arms"]["left"]["fresh"] and not obs["cameras"]["top"]["fresh"]
    assert obs["faults"]["historical"][0]["side"] == "left"
    assert obs["faults"]["current"][0]["side"] == "right"
    assert obs["tactile"]["contact"] is True


def test_lifecycle():
    robot = Robot()
    robot._session = Mock(return_value="fixture")
    answers = [dict(candidate_id="hold-v1", evaluation_digest=DIGEST),
               dict(active=ID, previous="hold-v1"), dict(active="hold-v1", previous=ID),
               dict(id=ID, expires_at=0)]
    with patch("urllib.request.OpenerDirector.open", side_effect=[
            io.BytesIO(json.dumps(x).encode()) for x in answers]) as http:
        assert robot.policy_evaluation("hold-v1") == answers[0]
        robot.promote_policy(ID, expected_parent="hold-v1", evaluation_digest=DIGEST, approve=True)
        robot.rollback_policy("hold-v1", expected_parent=ID, evaluation_digest=DIGEST, approve=True)
        robot.share_rollout(ID, ttl_s=0)
    requests = [call.args[0] for call in http.call_args_list]
    assert all(r.get_header("X-roborun-session") for r in requests)
    assert requests[2].selector == "/v1/policies/hold-v1/promote"
    assert json.loads(requests[2].data)["expected_parent"] == ID
    assert json.loads(requests[3].data) == {"ttl_s": 0}


def test_refuse():
    robot = Robot()
    robot.call = Mock(return_value={})
    with pytest.raises(ValueError):
        robot.promote_policy(ID, expected_parent="hold-v1", evaluation_digest=DIGEST, approve=False)
    with pytest.raises(ValueError):
        robot.share_rollout(ID, ttl_s=True)
    with pytest.raises(ValueError):
        robot.policy_evaluation("../x")
    robot.call.assert_not_called()
    with pytest.raises(RobotError):
        robot.policy_evaluation(ID)


CHANGE = " --expected-parent hold-v1 --evaluation-digest " + DIGEST + " --approve"


@pytest.mark.parametrize("command, method", [
    ("observe", "observe"), ("tactile", "tactile"), ("rollout inspect " + ID, "diagnose_rollout"),
    ("rollout share " + ID + " --ttl-s 30", "share_rollout"), ("policy evaluation " + ID, "policy_evaluation"),
    ("policy promote " + ID + CHANGE, "promote_policy"), ("policy rollback " + ID + CHANGE, "rollback_policy")])
def test_cli(command, method, capsys):
    with patch.object(Robot, method, return_value={"measurement_source": "fixture"}) as call:
        assert cli.main(command.split()) == 0
        call.assert_called_once()
        assert json.loads(capsys.readouterr().out)["measurement_source"] == "fixture"


def test_failed_render():
    robot = Robot()
    robot.call = Mock(side_effect=[RobotError(409, "pending", "Pending"),
                                   dict(id=ID, status="failed", stage="render")])
    result = robot.diagnose_rollout(ID)
    assert result["stage"] == "render" and result["next_steps"]
    assert not result["executed"] and result["approved"] is False
    assert result["approval_recorded"] is result["station_authenticated"] is False


def test_evaluation_digest():
    from roborun_sdk.dagger_export import digest
    robot = Robot()
    counters = dict.fromkeys("count total_ms peak_ms last_ms latency_ms timeouts drops fallbacks".split(), 0)
    scores = dict(mae=[0] * 16, violations=0, shadow=dict(frames=1, violations=0))
    report = dict(candidate_id=ID, dataset_id=DIGEST, model_digest=DIGEST, parent="hold-v1",
                  round_id="first", metrics=dict(candidate=scores, parent=scores, counters=counters))
    report["evaluation_digest"] = digest(report)
    robot.call = Mock(return_value=report)
    assert robot.policy_evaluation(ID) == report
    report["round_id"] = "second"
    with pytest.raises(RobotError):
        robot.policy_evaluation(ID)


def test_mixed_trials():
    from roborun_sdk.attempts import physical_accuracy
    simulated = timeline(replay(), label="miss", prediction="miss")
    raw = replay("physical_measured")
    unlabeled = timeline(raw, prediction="miss")
    bad = timeline(raw, label="miss", prediction="slip")
    good = timeline(raw, label="miss", prediction="miss")
    assert physical_accuracy([simulated, unlabeled]) is None
    assert physical_accuracy([simulated, unlabeled, bad, good]) == .5
    good["samples"][0]["q_rad"] = [None]
    assert physical_accuracy([good]) is None


@pytest.mark.parametrize("delta", [
    dict(connected=False), dict(status="stale"), dict(status="missing"), dict(status="unplugged"),
    dict(fresh=False), dict(disconnected=True), dict(missing=True), dict(error="stale")])
@pytest.mark.parametrize("level", ["sensor", "pad"])
def test_conflicting_touch(delta, level):
    raw = dict(TOUCH, contact=True)
    if level == "sensor":
        raw.update(delta)
    else:
        raw["pads"] = {"A": dict(PAD, **delta)}
    state = tactile_state(raw)
    assert not state["ok"] and state["contact"] is None
    assert tactile_state(state)["contact"] is None


@pytest.mark.parametrize("delta", [dict(mode="fixture"), dict(surface="test_station"),
                                   dict(synthetic=True), dict(fixture=True), dict(simulated=True)])
@pytest.mark.parametrize("level", ["header", "sample", "sensor", "pad"])
def test_conflicting_origin(delta, level):
    from roborun_sdk.attempts import physical_accuracy
    data = json.loads(json.dumps(replay("physical_measured")))
    sample = data["samples"][0]
    sensor = sample["tactile"]
    dict(header=data, sample=sample, sensor=sensor, pad=sensor["pads"]["Index-Middle"])[level].update(delta)
    trial = timeline(data, label="success", prediction="success")
    assert trial["measurement_source"] in ("fixture", "simulated")
    assert trial["physical_accuracy"] is None
    assert physical_accuracy([dict(data, label="success", prediction="success"), trial]) is None


def test_approval_requires_bound_receipt():
    from roborun_sdk.attempts import diagnose
    data = replay()
    assert diagnose(data)["approved"] is False
    data["approval"] = dict(approved=True, verified=True, rollout_id=ID, plan_id=ID, task_id=ID, trajectory_digest="0"*64)
    assert diagnose(data)["approved"] is False


def test_reported_pad_status():
    assert tactile_state(dict(TOUCH, pad_status={"Index-Middle": "stale"}))["contact"] is None


@pytest.mark.parametrize("extra", [
    {"tracking": {"right": {"measurement_source": "simulated"}}},
    {"tracking": {"right": {"motors": [{"synthetic": True}]}}},
    {"camera_track": {"surface": "test_station"}},
    {"cameras": {"top": {"age_s": .01, "provenance": {"fixture": True}}}},
    {"tactile": {"pads": {"A": {"metadata": {"simulation": True}}}}},
])
def test_nested_provenance(extra):
    from roborun_sdk.attempts import physical_accuracy
    data = replay("physical_measured")
    data["samples"][0].update(extra)
    trial = timeline(data, label="miss", prediction="miss")
    assert trial["measurement_source"] in ("simulated", "fixture")
    assert trial["physical_accuracy"] is None
    assert physical_accuracy([dict(data, label="miss", prediction="miss"), trial]) is None


def test_track_provenance_after_replay():
    from roborun_sdk.attempts import physical_accuracy
    data = replay("physical_measured")
    trial = timeline(data, label="miss", prediction="miss")
    assert physical_accuracy([trial]) == 1
    trial["camera_tracks"][0]["synthetic"] = True
    assert physical_accuracy([trial]) is None
    data["metrics"]["trace"][0]["mode"] = "fixture"
    assert timeline(data, label="miss", prediction="miss")["physical_accuracy"] is None


@pytest.mark.parametrize("delta,reason", [
    ({}, "unverified"), (dict(verified=False), "unverified"), (dict(verified="true"), "unverified"),
    (dict(verified=True, expired=True), "expired"), (dict(verified=True, expires=1), "expired"),
    (dict(verified=True, expires_at=float("nan")), "invalid_expiry"), (dict(verified=True, revoked=True), "revoked"),
    (dict(verified=True, approved=False), "denied"), (dict(verified=True, task_id="e"*32), "mismatch"),
])
def test_invalid_receipt(delta, reason):
    from roborun_sdk.attempts import diagnose
    receipt = dict(approved=True, plan_id=ID, task_id=ID, rollout_id=ID, trajectory_digest=DIGEST)
    receipt.update(delta)
    report = diagnose(dict(replay(), approval=receipt))
    assert report["approved"] is False and report["approval_reason"] == reason
    assert report["approval_recorded"] is False
    assert report["station_authenticated"] is False


def test_local_receipt_never_authenticates_station():
    from roborun_sdk.attempts import diagnose
    receipt = dict(approved=True, verified=True, plan_id=ID, task_id=ID, rollout_id=ID, trajectory_digest=DIGEST)
    report = diagnose(dict(replay(), approval=receipt, station_authenticated=True))
    assert report["approval_recorded"] is True
    assert report["approved"] is report["station_authenticated"] is False
    assert report["approval_reason"] == "unauthenticated_local_record"


def recorded_trial(origin="fixture"):
    data = json.loads(json.dumps(replay(origin)))
    data.update(instance="capture", task_id="c"*32)
    row = data["samples"][0]
    row.update(instance="capture", measurement_source=origin)
    data["samples"].append(dict(row, sample_seq=2, source_s=1.1, tactile=dict(row["tactile"], age_s=.3)))
    return data


@pytest.mark.parametrize("origin", ["simulated", "fixture", "synthetic", "test_station"])
def test_bound_replay_never_scores_synthetic(origin):
    from roborun_sdk.attempts import trial_label, replay_trial, physical_accuracy
    from roborun_sdk.dagger_export import digest
    data = recorded_trial(origin)
    label = trial_label(data, "miss", pad="Index-Middle")
    result = replay_trial(data, label, expected_checksum=digest(label), current_rollout_id="f"*32)
    assert result["label"] == "miss" and result["samples"][1]["tactile"]["contact"] is None
    predicted = timeline(data, label=result["label"], prediction="miss")
    assert result["physical_accuracy"] is predicted["physical_accuracy"] is None
    assert physical_accuracy([dict(result, prediction="miss"), predicted]) is None


@pytest.mark.parametrize("delta", [
    dict(trial_id="d"*32), dict(rollout_id="e"*32), dict(trajectory_digest="0"*64),
    dict(instance_digest="1"*64), dict(first_s=1.01), dict(last_s=2),
    dict(timeline_digest="4"*64), dict(trial_digest="5"*64), dict(measurement_source="physical_measured")])
def test_reject_misaligned_label_even_with_matching_checksum(delta):
    from roborun_sdk.attempts import trial_label, replay_trial
    from roborun_sdk.dagger_export import digest
    data = recorded_trial()
    label = dict(trial_label(data, "miss", pad="Index-Middle"), **delta)
    with pytest.raises(ValueError):
        replay_trial(data, label, expected_checksum=digest(label), current_rollout_id="f"*32)


def test_independent_pin_and_historical_identity():
    from roborun_sdk.attempts import trial_label, replay_trial
    from roborun_sdk.dagger_export import digest
    data = recorded_trial()
    label = trial_label(data, "miss", pad="Index-Middle")
    pin = digest(label)
    for supplied, checksum, current in [(None, pin, "f"*32), (label, pin, ID),
                                       (label, "0"*64, "f"*32), (dict(label, outcome="success"), pin, "f"*32)]:
        with pytest.raises(ValueError):
            replay_trial(data, supplied, expected_checksum=checksum, current_rollout_id=current)
    for delta in [dict(instance="other"), dict(source_s=1.2), dict(tactile=TOUCH)]:
        changed = recorded_trial()
        changed["samples"][1].update(delta)
        with pytest.raises(ValueError):
            replay_trial(changed, label, expected_checksum=pin, current_rollout_id="f"*32)


@pytest.mark.parametrize("raw", [dict(TOUCH, age_s=.3), dict(TOUCH, pads={}), dict(TOUCH, connected=False)])
def test_unknown_contact_has_no_outcome(raw):
    data = recorded_trial()
    data["samples"][0]["tactile"] = raw
    attempt = timeline(data, expected_pads=["Index-Middle"])
    assert attempt["label"] is None and attempt["samples"][0]["tactile"]["contact"] is None


@pytest.mark.parametrize("marker", [
    {"surface": "test_station"}, {"surface": "fixture"}, {"surface": "simulated"},
    {"measurement_source": "unknown"}, {"surface": "unknown"}, {"synthetic": True},
    {"metadata": [{"origin": {"measurement_source": "unknown"}}]},
    {"metrics": {"sensor": {"surface": "test_station"}}},
])
def test_exclusion_survives_header_override_and_json(marker):
    from roborun_sdk.attempts import physical_accuracy
    physical = recorded_trial("physical_measured")
    for sample in physical["samples"]:
        sample["tactile"]["measurement_source"] = "physical_measured"
    control = timeline(physical, label="miss", prediction="success")
    trial = timeline(dict(physical, **marker), label="miss", prediction="miss")
    assert trial["physical_accuracy"] is None
    for _ in range(2):
        altered = json.loads(json.dumps(trial))
        altered.update(measurement_source="physical_measured", surface="production")
        trial = timeline(altered, label="miss", prediction="miss")
        assert trial["physical_accuracy"] is None
        assert physical_accuracy([altered]) is None
        assert physical_accuracy([control, altered]) == 0


@pytest.mark.parametrize("flags", [dict(connected=False), dict(unplugged=True),
                                  dict(pad_status={"Index-Middle": "missing"})])
def test_cached_stale_and_absent(flags):
    data = recorded_trial()
    data["samples"][1]["tactile"].update(flags)
    attempt = timeline(data)
    touch = attempt["samples"][1]["tactile"]
    assert touch["contact"] is None and attempt["label"] is None
    assert touch["pad_status"]["Index-Middle"] in ("missing", "unplugged")
