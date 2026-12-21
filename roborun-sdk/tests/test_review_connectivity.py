"""Review readiness must never grant authority to propose or execute."""
import json

import pytest

from roborun_sdk.dashboard_agent import Agent, ready_for_request
from roborun_sdk.t701_station import Station, camera_health


@pytest.fixture
def review(tmp_path):
    w = Station("unused")
    sample = dict(profile=w.profile, simulated=False, moving=False, instance="station",
                  controller=True, feedback_age_s=.01, monitor_ready=True,
                  arms={"left": {}, "right": {}},
                  cameras={"front": dict(state="failed", age_s=123, serial="private"),
                           "top": dict(state="streaming", age_s=.09, fps=6)})
    cards = dict(cameras=[dict(id=n, label=n, optics={"delivered": {}}) for n in w.names])
    w.read_station = {"status": sample, "cameras": cards}.__getitem__
    agent = Agent(w, tmp_path)
    agent.route("/v1/agent/session", {}, None)
    agent.consent = ["top"]
    agent.model = dict(protocol="codex", model="gpt-6.3-astra", endpoint="")
    agent.status = "ready"
    return agent, sample


@pytest.mark.parametrize("change", [
    dict(controller=False), dict(instance=""),
    *[dict(feedback_age_s=v) for v in (False, True, None, -.01, .18, 1, "0", float("nan"))]
])
def test_contact_required(review, change):
    agent, sample = review
    sample.update(change)
    status = agent.read("/v1/status")
    assert not status["connected"] and not status["review_connected"] and not status["ok"]
    assert agent.session is None and not agent.consent


def test_unreachable(review):
    agent, _ = review

    def offline(resource):
        raise ConnectionError

    agent.w.read_station = offline
    with pytest.raises(ConnectionError):
        agent.read("/v1/status")
    assert agent.session is None and not agent.consent


def test_commissioned_still_requires_monitor(review):
    agent, sample = review
    agent.w.commissioned = True
    for ready in (True, False):
        sample.update(monitor_ready=ready)
        status = agent.read("/v1/capabilities")
        assert "review_connected" not in status
        assert status["connected"] == ready_for_request(status, "describe") == ready
        assert ready_for_request(status, "task") == ready


def test_gap_preserves_scene_only(review):
    agent, sample = review
    session, cancel = agent.session, agent.cancel
    sample.update(monitor_ready=False)
    status = agent.read("/v1/status")
    assert status["connected"] and not status["ok"]
    assert ready_for_request(status, "describe")
    assert not ready_for_request(dict(status, moving=True), "describe")
    assert not ready_for_request(status, "task")
    assert not ready_for_request(dict(status, ready=True), "task")
    assert not ready_for_request(dict(status, ok=True), "task")
    with pytest.raises(ValueError):
        agent.route("/v1/agent/ask", dict(camera="top", mode="task", instruction="lift"), session)
    assert not cancel.is_set()
    assert agent.consent == ["top"] and agent.session == session and agent.status == "ready"
    cameras = status["motion_gate"]["cameras"]
    assert cameras["top"]["fps"] == 6 and cameras["front"]["state"] == "failed"
    assert "private" not in json.dumps(status)
    assert camera_health(dict(state="private", age_s=False, fps=float("inf"))) == dict(
        state="unknown", age_s=None, fps=None)
    sample.update(monitor_ready=True)
    assert ready_for_request(agent.read("/v1/status"), "task")


@pytest.mark.parametrize("pending", [True, False])
def test_gap_invalidates_tasks(review, pending):
    agent, sample = review
    agent.read("/v1/status")
    session, cancel = agent.session, agent.cancel
    agent.task_token = agent.token
    if pending:
        folder = agent.root / "task"
        folder.mkdir()
        agent.stage(dict(id="task", proposal_id="one", revision=agent.revision()))
    sample.update(monitor_ready=False)
    assert agent.read("/v1/status")["pending_proposal_id"] is None
    assert cancel.is_set() and agent.task_token is None
    assert agent.session == session and agent.consent == ["top"]
    if pending:
        assert json.loads((folder / "run.json").read_text())["state"] == "expired"


def test_review_camera_and_disconnect_copy():
    import shutil
    import subprocess
    from pathlib import Path

    if not shutil.which("node"):
        pytest.skip("requires Node")
    js = Path(__file__).parents[1] / "src/roborun_sdk/viewer/dashboard/dashboard.js"
    program = js.read_text().split("function preferredReviewCamera(")[1].split("function disconnect(")[0]
    subprocess.run(["node", "-e", "function preferredReviewCamera(" + program + """
const assert=require('node:assert/strict');
const front={id:'front',state:'failed'}, top={id:'top',state:'streaming'}, right={id:'right',state:'streaming'};
assert.equal(preferredReviewCamera([front,right,top]), 'top');
assert.equal(preferredReviewCamera([front,right]), 'right');
assert.equal(preferredReviewCamera([front]), undefined);
const url='http://127.0.0.1:18130';
assert.equal(connectionMessage(url+'/private',true),
             'Reached '+url+'. Waiting for fresh robot feedback. Choose Retry when the station is ready.');
assert.equal(connectionMessage(url,false),
             'Connection lost · '+url+'. Check the station address and connection, then choose Retry.');
"""], check=True)


def test_model_metadata_cannot_change_review_authority(review):
    agent, sample = review
    session = agent.session
    caps = agent.read("/v1/capabilities")
    assert "link_points_m" not in caps["telemetry"]
    for model in caps["compatible_models"]:
        assert model["cameras"] == ["top"]
        assert model["actions"] == [t["name"] for t in caps["tools"]]
    assert caps["compatible_models"][0]["default_model"] == "gpt-6.3-astra"
    assert agent.session == session and agent.consent == ["top"] and not agent.pending
    assert not caps["motion_gate"]["motion_enabled"]
    sample["controller"] = False
    assert agent.read("/v1/status")["compatible_models"] == []


@pytest.mark.parametrize("top,front,expected", [
    (dict(state="streaming", age_s=.5), dict(state="failed"), "camera_stale:top"),
    (dict(state="failed"), dict(state="streaming", age_s=.501), "camera_stale:front"),
    (dict(state="failed"), dict(state="offline"), "workspace_camera_unavailable"),
    (dict(state="streaming", age_s=.4999), dict(state="failed"), "monitor_unready"),
    (dict(state="streaming"), dict(state="failed"), "monitor_unready"),
])
def test_workspace_camera_reason(review, top, front, expected):
    agent, status = review
    status.update(monitor_ready=False, cameras=dict(
        top=top, front=front, right=dict(state="streaming", age_s=0)))
    assert agent.read("/v1/status")["readiness_reason"] == expected
    status.update(monitor_ready=True)
    assert agent.read("/v1/status")["readiness_reason"] is None


@pytest.mark.parametrize("change,reason", [
    (dict(feedback_age_s=.18), "feedback_stale"),
    (dict(controller=False), "controller_unavailable"),
    (dict(moving=True), "moving"),
    (dict(arms={"right": dict(ok=False)}, monitor_ready=False), "arm_unready:right"),
])
def test_readiness_cause(review, change, reason):
    agent, status = review
    status.update(change)
    assert agent.read("/v1/status")["readiness_reason"] == reason


def test_revision_binds_encoder_and_geometry_but_not_camera_age(review):
    agent, status = review
    arm = status["arms"]["right"]
    arm.update(motors=[dict(id=1, encoder_rad=.125)], table_z_mm=0., low_z_mm=3.)
    agent.read("/v1/status")
    initial = agent.revision()
    status["cameras"]["top"].update(age_s=.36, fps=9)
    status.update(feedback_age_s=.04)
    agent.read("/v1/status")
    assert agent.revision() == initial
    for entry, key in [(arm["motors"][0], "encoder_rad"), (arm, "low_z_mm")]:
        entry[key] += .000001
        agent.read("/v1/status")
        assert agent.revision() != initial
        initial = agent.revision()
    status["manipulator"] = {"right": {"last_error": "joint out of limits"}}
    agent.read("/v1/status")
    assert agent.revision() != initial


def test_readiness_reason_tracks_camera_arm_and_controller_independently(review):
    agent, sample = review
    sample.update(monitor_ready=False, arms={"left": dict(ok=True), "right": dict(ok=True)})
    sample["cameras"]["top"].update(state="streaming", age_s=.502)
    assert agent.read("/v1/status")["readiness_reason"] == "camera_stale:top"
    sample["cameras"]["top"].update(state="stale")
    assert agent.read("/v1/status")["readiness_reason"] == "camera_stale:top"
    sample["cameras"]["top"].update(state="streaming", age_s=.09)
    del sample["arms"]["left"]
    assert agent.read("/v1/status")["readiness_reason"] == "arm_unready:left"
    sample.update(controller=False, feedback_age_s=.14)
    assert agent.read("/v1/status")["readiness_reason"] == "feedback_stale"
