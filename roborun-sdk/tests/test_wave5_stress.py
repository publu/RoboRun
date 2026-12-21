"""Run under isolated loopback with EGL and ROBORUN_TEST_MUJOCO_STATION=1."""

from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
from http.client import HTTPConnection
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
import sys
import threading
import time
from types import SimpleNamespace

import pytest

from roborun_sdk import dashboard_agent as agent_module, dashboard_local_models as local
from roborun_sdk.dashboard_agent import DATA
from roborun_sdk.dashboard_skills import Skills
from roborun_sdk.t701_station import Station
from test_dashboard_platform import action, answer, decision, platform
from test_review_connectivity import review
from test_codex_app_server import peer


SKILL = dict(name="Check", description="Look first", kind="describe", instruction="Inspect the work surface.")


def delete(api, skill, code=200, **headers):
    conn = HTTPConnection("127.0.0.1", api.port, timeout=3)
    try:
        conn.request("DELETE", "/v1/agent/skills/" + skill, headers=dict(api.headers, **headers))
        response = conn.getresponse()
        assert response.status == code
        return json.loads(response.read())
    finally:
        conn.close()


def consent(api, camera=None):
    api("agent/consent", dict(cameras=[camera or api.camera], data=DATA, simulated=True, model=api.specs[0]))


def test_skills_and_authority(platform, tmp_path, monkeypatch):
    api = platform
    store = api.world.review_agent.skills
    monkeypatch.setenv("HOME", str(tmp_path))
    store.file = Skills(api.world.profile).file
    initial = api("agent/skills")
    inspect = initial["builtins"][0]
    assert inspect["kind"] == "describe" and not initial["custom"]
    assert {s["id"] for s in initial["builtins"][1:]} == {"tool-"+t for t in api.world.tools}
    delete(api, inspect["id"], 400)
    api("agent/skills", dict(SKILL, id=inspect["id"]), 400)
    saved = api("agent/skills", SKILL)["skill"]
    assert store.file.stat().st_mode & 0o777 == 0o600
    assert Skills(api.world.profile).read() == [saved] and not Skills("other/profile").read()
    delete(api, saved["id"], 403, Origin="https://invalid.example")
    delete(api, saved["id"], 400, **{"X-RoboRun-Session": "old"})
    api("agent/skills/"+saved["id"], {}, 400)
    assert api("agent/skills")["custom"] == [saved]
    task = api("agent/skills", dict(saved, kind="task", instruction="Lift 10 mm"))["skill"]
    assert api("agent/skills")["custom"] == [task]
    api.configure(1)
    body = dict(mode=task["kind"], camera=api.camera, instruction=task["instruction"])
    assert api("agent/ask", body, 400)["error_code"] == "consent_missing"
    assert not api.peer.frames
    consent(api)
    assert api("agent/ask", dict(body, mode="describe", instruction=inspect["instruction"]))["proposal"] is None
    api.peer.responses["first"] = answer(action(mm=9999))
    invalid = api("agent/ask", body)
    assert invalid["raw_omitted"] and invalid["error_code"] == "invalid_proposal"
    api.peer.responses["first"] = answer(action())
    proposed = api("agent/ask", body)
    assert proposed["state"] == "proposed" and api.world.latest is None
    assert delete(api, task["id"])["custom"] == []
    assert api("agent/reject", decision(proposed))["state"] == "rejected"
    assert api.world.latest is None


@pytest.mark.parametrize("bad", [
    {"name": " "}, {"id": "../"}, {"instruction": ""}, {"instruction": "x"*2049},
    {"description": "x"*321}, {"name": "x"*81}, {"name": "<img>"}, {"name": "a\u202eb"},
    {"kind": "approve"}, {"description": None}, {"execute": True}, {"instruction": "x\x00"},
])
def test_skill_validation(tmp_path, monkeypatch, bad):
    monkeypatch.setenv("HOME", str(tmp_path))
    store = Skills("arm")
    with pytest.raises(ValueError):
        store.change(body=dict(SKILL, **bad))
    assert store.read() == []


def test_concurrent_skill_limit(tmp_path, monkeypatch):
    monkeypatch.setenv("HOME", str(tmp_path))
    store = Skills("arm")
    with ThreadPoolExecutor(8) as pool:
        ids = list(pool.map(lambda i: store.change(body=dict(SKILL, name=str(i)))["skill"]["id"], range(50)))
    assert len(set(ids)) == len(store.read()) == 50
    with pytest.raises(ValueError):
        store.change(body=SKILL)
    store.change(body=dict(SKILL, id=ids[0], name="Edited"))
    assert len(store.read()) == 50


def test_candidate_preserves_selection_consent_and_pending(platform):
    api = platform
    api.configure(1)
    current = api("agent/model")
    proposal = api.ask(action())
    config = api.world.review_agent.config
    saved = config.read_bytes()
    spec = dict(current["checked_models"][0], model="second")
    assert api("agent/model/check", dict(spec, model="absent"))["status"] == "unavailable"
    assert api("agent/model") == current
    assert api("agent/model/check", spec)["selected_model"] == "second"
    assert api("agent/model") == dict(current, checked_models=[api.specs[0], spec])
    assert config.read_bytes() == saved and len(api.peer.frames) == 1
    for bad in (dict(spec, extra=True), dict(spec, endpoint="http://external.invalid/model"),
                dict(spec, protocol="invalid"), dict(spec, model="")):
        api("agent/model/check", bad, 400)
    assert api("agent/reject", decision(proposal))["state"] == "rejected"
    assert api("agent/ask", dict(mode="describe", camera=api.camera, instruction="Look"))["state"] == "answered"
    api.specs.append(spec)
    api.consent()
    assert api.compare()["agreement"]["same_action"]


def test_catalog_loopback_only(platform, monkeypatch):
    api = platform
    monkeypatch.setenv("HTTP_PROXY", "http://invalid.example")
    observed = []
    expected = {11434: "/api/tags", 8000: "/v1/models", 1234: "/v1/models"}
    assert set(local._PORTS) == set(expected)

    class Catalog(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            port = self.server.server_port
            observed.append((self.headers["Host"], port, self.path, self.headers.get("Authorization")))
            self.send_response(200)
            self.end_headers()
            items = [{"name": "one:1", "id": "two"}, {"id": "<bad>"}, None]
            self.wfile.write(json.dumps(dict(models=items, data=items)).encode())

    with ExitStack() as stack:
        for port in expected:
            http = stack.enter_context(ThreadingHTTPServer(("127.0.0.1", port), Catalog))
            threading.Thread(target=http.serve_forever, args=(.01,), daemon=True).start()
            stack.callback(http.shutdown)
        with ThreadPoolExecutor(6) as pool:
            results = list(pool.map(lambda _: api("agent/local-models?host=external.invalid&port=9"), range(12)))
        assert all(r == results[0] for r in results)
        assert sorted(observed) == sorted((f"127.0.0.1:{p}", p, path, None) for p, path in expected.items())
        for row in results[0]["servers"]:
            assert row["protocol"] == "openai" and row["reachable"]
            assert row["models"] == (["one:1"] if row["port"] == 11434 else ["two"])
            assert row["endpoint"] == f'http://127.0.0.1:{row["port"]}/v1/chat/completions'
    api.world.review_agent.local_models.expires = 0
    assert all(not s["reachable"] and not s["models"] for s in api("agent/local-models")["servers"])


def test_no_redirect_and_bounded_hang(platform):
    class BadPeer(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            if self.server.server_port == 8000:
                time.sleep(2)
                return
            self.send_response(302)
            self.send_header("Location", "https://external.invalid/v1/models")
            self.end_headers()

    with ExitStack() as stack:
        for port in (8000, 1234):
            http = stack.enter_context(ThreadingHTTPServer(("127.0.0.1", port), BadPeer))
            threading.Thread(target=http.serve_forever, args=(.01,), daemon=True).start()
            stack.callback(http.shutdown)
        started = time.monotonic()
        assert all(not row["reachable"] for row in platform("agent/local-models")["servers"])
        assert time.monotonic() - started < 1


def test_stop_wins_pre_dispatch_race(platform, monkeypatch):
    api = platform
    api.configure(1)
    real = api.world.post
    entered = threading.Event()
    calls = []

    def paused(path, body, client):
        calls.append(path)
        result = real(path, body, client)
        if path == "/v1/plans":
            entered.set()
            assert api.world.review_agent.cancel.wait(3)
        return result

    monkeypatch.setattr(api.world, "post", paused)
    with ThreadPoolExecutor(2) as pool:
        for _ in range(5):
            entered.clear()
            r = api.ask(action())
            approval = pool.submit(api, "agent/approve", decision(r), 400)
            assert entered.wait(3)
            assert api("stop", {})["confirmed"]
            assert approval.result()["error_code"] == "request_cancelled"
            assert api("runs/"+r["id"])["state"] == "aborted"
    assert not any(p.endswith("/execute") for p in calls)
    assert api.world.latest is None and api.world.pending is None


def test_reconnect_mid_execution(platform):
    api = platform
    api.configure(1)
    r = api.ask(action(mm=50))
    api("agent/approve", decision(r))
    api.new_session()
    assert api("status")["moving"]
    assert api("stop", {})["confirmed"]
    api.world.worker.submit(lambda: None).result(timeout=5)
    assert api("runs/"+r["id"])["state"] == "stopped"
    assert api("agent/approve", decision(r), 400)["error_code"] == "proposal_expired"


@pytest.mark.parametrize("elapsed,code", [(26.499, 200), (26.5, 400), (26.501, 400)])
def test_expiry_boundary(platform, monkeypatch, elapsed, code):
    api = platform
    api.configure(1)
    clock = SimpleNamespace(now=time.monotonic(), time=time.time, monotonic=lambda: clock.now)
    monkeypatch.setattr(agent_module, "time", clock)
    proposal = api.ask(action())
    assert api.world.review_agent.pending[1] == clock.now+26.5
    clock.now += elapsed
    result = api("agent/approve", decision(proposal), code)
    if code == 200:
        assert result["state"] == "executing"
        api("stop", {})
    else:
        assert result["error_code"] == "proposal_expired" and api.world.latest is None


def test_one_microradian(platform):
    api = platform
    api.configure(1)
    proposal = api.ask(action())
    with api.world.lock:
        api.world.d.qpos[0] += 1e-6
    assert api("agent/approve", decision(proposal), 400)["error_code"] == "revision_changed"
    assert api.world.latest is None


def test_polling_and_station_session_switch(platform):
    api = platform
    api.configure(1)
    paths = ["status", "capabilities", "agent/model", "agent/skills", "agent/evals", "runs"]
    with ThreadPoolExecutor(6) as pool:
        for _ in range(3):
            consent(api)
            api.peer.delay = .2
            api.peer.barrier = threading.Barrier(2)
            request = pool.submit(api, "agent/ask", dict(camera=api.camera, instruction="Lift"), 400)
            api.peer.barrier.wait(timeout=3)
            polls = [pool.submit(api, path) for path in paths * 3]
            api.new_session()
            for result in polls:
                result.result()
            assert request.result()["error_code"] == "request_cancelled"
            assert not api.world.review_agent.consent and not api.world.review_agent.pending


def test_camera_failure_and_recovery(platform, monkeypatch):
    api = platform
    api.configure(1)
    original = api.world.frame
    failed = {"front"}

    def capture(name, *args):
        if name in failed:
            raise RuntimeError
        return original(name, *args)

    monkeypatch.setattr(api.world, "frame", capture)
    for name in ["top", "front", "wrist", "front", "top"]:
        consent(api, name)
        args = dict(mode="describe", camera=name, instruction="Inspect")
        result = api("agent/ask", args, 400 if name in failed else 200)
        if name in failed:
            assert result["error_code"] == "camera_unavailable"
            failed.clear()
        else:
            assert result["state"] == "answered" and result["proposal"] is None
    assert len(api.peer.frames) == 4


def test_stubborn_codex_child(platform, monkeypatch, tmp_path):
    api = platform
    api.configure(1)
    consent(api)
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setenv("PATH", str(tmp_path))
    script = tmp_path / "codex"
    script.write_text("#!" + sys.executable + "\n" + """
import signal, os, time
from pathlib import Path
signal.signal(signal.SIGTERM, signal.SIG_IGN)
Path.home().joinpath("pid").write_text(str(os.getpid()))
time.sleep(60)
""")
    script.chmod(0o700)
    with ThreadPoolExecutor(1) as pool:
        check = pool.submit(api, "agent/model/check", dict(protocol="codex", model="example"), 400)
        limit = time.monotonic()+4
        pid = tmp_path / "pid"
        while not pid.exists() or not pid.read_text():
            assert time.monotonic() < limit
            time.sleep(.01)
        api("stop", {})
        assert check.result(timeout=4)["error_code"] == "request_cancelled"
        with pytest.raises(ProcessLookupError):
            os.kill(int(pid.read_text()), 0)
        with pytest.raises(ChildProcessError):
            os.waitpid(int(pid.read_text()), os.WNOHANG)


@pytest.mark.skipif(sys.platform != "linux", reason="Linux sun_path limit")
def test_long_home(tmp_path, monkeypatch):
    monkeypatch.setenv("HOME", str(tmp_path / ("x"*120)))
    with pytest.raises(ValueError, match="107 path bytes"):
        Station("~/camera.sock")
    assert Station("/tmp/short.sock").socket == "/tmp/short.sock"


def test_freshness_boundary(review):
    agent, sample = review
    for age, fresh in ((.499999, True), (.5, False), (.500001, False)):
        sample["monitor_ready"] = fresh
        sample["cameras"]["top"]["age_s"] = age
        state = agent.read("/v1/status")
        assert state["ready"] == fresh
        assert state["readiness_reason"] == (None if fresh else "camera_stale:top")


def test_metadata_separates_gripper(platform):
    joints = platform("status")["telemetry"]["joints"]["left"]
    assert [j["role"] for j in joints] == ["arm"]*3 + ["gripper"]*2
    assert all(j["unit"] == "m" and j["q"] == j["q_min"] for j in joints[-2:])


def test_candidate_codex_identity_and_switch(platform, peer):
    api = platform
    api.configure(1)
    consent(api)
    cfg = dict(protocol="codex", model="gpt-6.3-astra")
    current = api("agent/model")
    for failure in ("omitted", "redirect", "numeric", "wrong", "out"):
        (peer / "mode").write_text(failure)
        result = api("agent/model/check", cfg)
        assert result["status"] == "unavailable" and "modelProvider" not in result
        assert api("agent/model") == current
        assert api.world.review_agent.consent == [api.camera]
    (peer / "mode").unlink()
    verified = api("agent/model/check", cfg)
    assert verified["modelProvider"] == "openai" and verified["endpoint"] == ""
    assert api("agent/model")["model"] == "first" and api.world.review_agent.consent == [api.camera]
    assert not (peer / "turn").exists()
    switched = api("agent/model", cfg)
    assert switched["status"] == "ready" and switched["modelProvider"] == "openai"
    assert not api.world.review_agent.consent
    api.new_session()
    assert api("agent/model", api.specs[0])["status"] == "unchecked"


def test_rapid_station_switch(platform, tmp_path):
    from roborun_sdk.t701_station import Station
    from roborun_station.simulation import dashboard_handler
    from test_dashboard_platform import server
    # Separate HTTP servers with different profiles. No broker or upstream calls.
    api = platform
    other = Station("unused")
    other.read_station = lambda _: pytest.fail("Skill storage must not call the robot")
    with server(lambda port: dashboard_handler(other, port, tmp_path / "second")) as port:
        for _ in range(8):
            api.new_session()
            conn = HTTPConnection("127.0.0.1", port, timeout=3)
            headers = {"Origin": f"http://127.0.0.1:{port}", "Content-Type": "application/json"}
            conn.request("POST", "/v1/agent/session", "{}", headers)
            data = json.loads(conn.getresponse().read())
            other_session = data["session"]
            conn.request("POST", "/v1/agent/skills", json.dumps(SKILL),
                         dict(headers, **{"X-RoboRun-Session": api.headers["X-RoboRun-Session"]}))
            response = conn.getresponse()
            assert response.status == 400 and json.loads(response.read())["error_code"] == "session_expired"
            conn.request("GET", "/v1/agent/skills", headers=headers)
            assert any(row["id"] == "tool-right_move_cartesian" for row in json.loads(conn.getresponse().read())["builtins"])
            conn.close()
            assert not any(s["id"].startswith("tool-right") for s in api("agent/skills")["builtins"])
            api.headers["X-RoboRun-Session"] = other_session
            assert api("agent/skills", SKILL, 400)["error_code"] == "session_expired"


def test_revoke_camera_during_inference(platform):
    api = platform
    api.configure(1)
    api.peer.delay = .15
    with ThreadPoolExecutor(1) as pool:
        for old, new in [("top", "front"), ("front", "wrist"), ("wrist", "top")]:
            consent(api, old)
            api.peer.barrier = threading.Barrier(2)
            ask = pool.submit(api, "agent/ask", dict(instruction="Lift", camera=old, mode="task"), 400)
            api.peer.barrier.wait(timeout=3)
            consent(api, new)
            assert ask.result()["error_code"] == "consent_missing"
            assert api.world.review_agent.consent == [new] and not api.world.review_agent.pending


@pytest.mark.parametrize("first", ["ask", "status", "capabilities", "approve", "reject", "runs", "decide"])
def test_expired_proposal_revokes_sharing_without_browser(platform, monkeypatch, first):
    api = platform
    api.configure(1)
    api.camera = "top"
    clock = SimpleNamespace(now=time.monotonic(), time=time.time, monotonic=lambda: clock.now)
    monkeypatch.setattr(agent_module, "time", clock)
    proposal = api.ask(action(mm=10))
    assert len(api.peer.frames) == 1
    session = api.headers["X-RoboRun-Session"]
    clock.now += 27.12
    if first in ("approve", "reject"):
        assert api("agent/"+first, decision(proposal), 400)["error_code"] == "proposal_expired"
    elif first == "decide":
        api("agent/decide", dict(camera="top", queries=[dict(type="bool", id="ready", question="ready")]))
    elif first != "ask":
        api(first)
    body = dict(camera="top", mode="describe", instruction="Describe the work surface.")
    before = dict(api.world.last_capture_ns)
    assert api("agent/ask", body, 400)["error_code"] == "consent_missing"
    assert api.world.last_capture_ns == before and len(api.peer.frames) == 1
    agent = api.world.review_agent
    assert agent.session == session and not agent.pending and not agent.consent
    assert not agent.decision_endpoint and not agent.batch_consent
    assert api("runs/"+proposal["id"])["error_code"] == "proposal_expired"
    consent(api)
    assert api("agent/ask", body)["state"] == "answered"
    assert len(api.peer.frames) == 2 and api.world.latest is None


def test_expired_selected_comparison_revokes_batch(platform, monkeypatch):
    from test_dashboard_platform import selection
    api = platform
    api.configure()
    api.consent()
    selected = api("agent/select", selection(api.compare()))
    agent = api.world.review_agent
    assert agent.batch_consent and agent.consent
    deadline = agent.pending[1]
    monkeypatch.setattr(agent_module, "time", SimpleNamespace(monotonic=lambda: deadline))
    assert api("agent/reject", decision(selected), 400)["error_code"] == "proposal_expired"
    assert not agent.batch_consent and not agent.consent and len(api.peer.frames) == 2


def test_consent_expires_during_status_read(platform, monkeypatch):
    api = platform
    api.configure(1)
    api.ask(action())
    agent = api.world.review_agent
    deadline = agent.pending[1]
    clock = SimpleNamespace(now=deadline-.01, monotonic=lambda: clock.now)
    monkeypatch.setattr(agent_module, "time", clock)
    get = api.world.get

    def delayed(path):
        clock.now = deadline
        return get(path)

    monkeypatch.setattr(api.world, "get", delayed)
    body = dict(camera=api.camera, instruction="Describe", mode="describe")
    assert api("agent/ask", body, 400)["error_code"] == "consent_missing"
    assert not agent.consent and not agent.pending and len(api.peer.frames) == 1
