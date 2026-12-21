"""Offline HTTP contract tests. No physical controller or model service is contacted."""
from concurrent.futures import ThreadPoolExecutor
from http.client import HTTPConnection
from http.server import ThreadingHTTPServer
import json
import threading

import pytest

from roborun_sdk.dashboard_agent import Agent, DATA
from roborun_sdk.t701_station import Station
from roborun_station.simulation import dashboard_handler


@pytest.fixture
def review_api(tmp_path, monkeypatch):
    world = Station(tmp_path / "unused")
    state = dict(profile=world.profile, simulated=False, instance="fixture", controller=True,
                 monitor_ready=True, moving=False, feedback_age_s=.01,
                 arms={"left": {}, "right": dict(motors=[dict(id=1, encoder_rad=.125)])},
                 cameras=dict(top=dict(state="streaming", age_s=.1), front=dict(state="failed")))
    cards = dict(cameras=[dict(id=k, label=k, optics={"delivered": {}}) for k in world.names])
    world.read_station = {"status": state, "cameras": cards}.__getitem__

    def frame(name):
        if state["cameras"][name]["state"] == "failed":
            raise RuntimeError("private")
        return b"offline", 1

    world.frame = frame

    class Peer:
        model = "test"
        response = ""
        entered = threading.Event()
        release = threading.Event()

        def check(self, cancel):
            return dict(selected_model=self.model)

        def raw(self, context, jpeg, cancel):
            self.entered.set()
            assert self.release.wait(4)
            if cancel.is_set():
                raise InterruptedError
            if isinstance(self.response, Exception):
                raise self.response
            return self.response

    peer = Peer()
    peer.release.set()
    monkeypatch.setattr(Agent, "endpoint", lambda *_: peer)
    with ThreadingHTTPServer(("127.0.0.1", 0), None) as server:
        port = server.server_port
        server.RequestHandlerClass = dashboard_handler(world, port, tmp_path)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        headers = {"Content-Type": "application/json", "Origin": f"http://127.0.0.1:{port}"}

        def request(route, body=None):
            conn = HTTPConnection("127.0.0.1", port, timeout=6)
            try:
                conn.request("POST" if body is not None else "GET", "/v1/" + route,
                             None if body is None else json.dumps(body), headers)
                response = conn.getresponse()
                return response.status, json.load(response)
            finally:
                conn.close()

        try:
            headers["X-RoboRun-Session"] = request("agent/session", {})[1]["session"]
            model = dict(protocol="codex", model=peer.model)
            assert request("agent/model", model)[0] == 200
            assert request("agent/model/check", {})[1]["status"] == "ready"
            assert request("agent/consent", dict(cameras=["top"], data=DATA,
                                                 simulated=False, model=model))[0] == 200
            yield request, peer, state
        finally:
            peer.release.set()
            server.shutdown()
            thread.join()


ASK = dict(camera="top", instruction="Lift one centimetre", mode="task")


@pytest.mark.parametrize("reply,diagnostic", [
    ("private invalid text", "Expected a scene answer"),
    ('{"answer":"private","proposal":{"tool":"right_move_cartesian","arguments":{"dz":0.01}}}',
     "right_move_cartesian: missing required arguments: dx, dy (required: dx, dy, dz)"),
    ('{"answer":"private","proposal":{"tool":"right_move_cartesian","arguments":{"dx":0,"dy":0,"dz":"private"}}}',
     "right_move_cartesian.dz: expected number in m"),
    ('{"answer":"private","proposal":{"tool":"right_move_cartesian","arguments":{"dx":0,"dy":0,"dz":0,"private":2}}}',
     "unexpected arguments: 1 unadvertised field"),
])
def test_invalid_proposal_evidence(review_api, tmp_path, reply, diagnostic):
    request, peer, _ = review_api
    peer.response = reply
    code, result = request("agent/ask", ASK)
    assert code == 200 and result["state"] == "invalid"
    rid = result["id"]
    for record in (result, json.loads((tmp_path / rid / "run.json").read_text()),
                   request("runs/" + rid)[1], request("runs")[1]["runs"][0]):
        assert record["error_code"] == "invalid_proposal" and record["raw_omitted"] is True
        assert diagnostic in record["validation_error"]
        assert "raw" not in record and "parsed" not in record and "private" not in json.dumps(record)
        assert record.get("answer") is record.get("proposal") is None


@pytest.mark.parametrize("cause", ["readiness_dropped", "revision_changed", "consent_missing", "request_cancelled"])
def test_turn_failure_survives_recovery(review_api, cause):
    request, peer, state = review_api
    peer.response = '{"answer":"private","proposal":null}'
    peer.release.clear()
    with ThreadPoolExecutor() as pool:
        pending = pool.submit(request, "agent/ask", ASK)
        assert peer.entered.wait(2)
        if cause == "readiness_dropped":
            state.update(monitor_ready=False)
            state["cameras"]["top"]["age_s"] = .51
            assert request("status")[1]["readiness_reason"] == "camera_stale:top"
            state.update(monitor_ready=True)
            state["cameras"]["top"]["age_s"] = .1
            assert request("status")[1]["ready"]
        elif cause == "revision_changed":
            state["arms"]["right"]["motors"][0]["encoder_rad"] += .000001
        elif cause == "consent_missing":
            assert request("agent/consent", dict(cameras=[]))[0] == 200
        else:
            assert request("stop", {})[1]["local_aborted"]
        peer.release.set()
        code, result = pending.result()
    assert code == 400 and result["error_code"] == cause
    assert "private" not in json.dumps(result)
    if cause in ("readiness_dropped", "revision_changed"):
        assert "model" not in result["error"].lower()
    if cause == "readiness_dropped":
        assert result["readiness_reason"] == "camera_stale:top" and "Top camera" in result["error"]
    assert request("agent/model")[1]["status"] == "ready"
    assert not request("runs")[1]["runs"] and not request("status")[1]["pending_proposal_id"]


def test_distinct_request_errors(review_api):
    request, peer, state = review_api
    for body, cause in [({}, "invalid_request"), (dict(ASK, camera="front"), "consent_missing"),
                        (dict(ASK, mode="private"), "invalid_request")]:
        code, result = request("agent/ask", body)
        assert code == 400 and result["error_code"] == cause and "private" not in result["error"]
    state["cameras"]["top"]["state"] = "failed"
    code, result = request("agent/ask", ASK)
    assert code == 400 and result["error_code"] == "camera_unavailable"
    assert "private" not in json.dumps(result)
    state["cameras"]["top"]["state"] = "streaming"
    peer.response = RuntimeError("private")
    code, result = request("agent/ask", ASK)
    assert code == 400 and result["error_code"] == "model_unavailable"
    assert "private" not in json.dumps(result)
    request("agent/disconnect", {})
    assert request("agent/ask", ASK)[1]["error_code"] == "session_expired"


@pytest.mark.parametrize("reason", ["readiness_dropped", "revision_changed"])
def test_pending_decision_is_invalidated_and_saved(review_api, reason):
    request, peer, state = review_api
    arm = state["arms"]["right"]
    arm.update(tool_pos_m=[.2, .2, .2], table_z_mm=0, low_z_mm=5)
    peer.response = json.dumps(dict(answer="Lift", predicted_effect="Up",
                                    proposal=dict(tool="right_move_cartesian",
                                                  arguments=dict(dx=0, dy=0, dz=.01))))
    code, proposal = request("agent/ask", ASK)
    assert code == 200 and proposal["state"] == "proposed"
    if reason == "readiness_dropped":
        state["monitor_ready"] = False
        state["cameras"]["top"]["age_s"] = .51
    else:
        arm["motors"][0]["encoder_rad"] += .000001
    body = {k: proposal[k] for k in ("proposal_id", "revision")}
    code, result = request("agent/approve", body)
    assert code == 400 and result["error_code"] == reason
    saved = request("runs/" + proposal["id"])[1]
    assert saved["state"] == "expired" and saved["error_code"] == reason
    assert not request("status")[1]["pending_proposal_id"]
    assert request("agent/approve", body)[1]["error_code"] == "proposal_expired"
