"""Run with isolated loopback and EGL. Real HTTP, MuJoCo, and deterministic planner peers."""
import base64
from contextlib import contextmanager
import hashlib
from http.client import HTTPConnection
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
import threading
import time
from types import SimpleNamespace

import pytest

from roborun_sdk.dashboard_agent import DATA
from roborun_station.simulation import dashboard_handler


def action(tool="lift_left", **values):
    return dict(tool=tool, arguments=values or dict(mm=10))


def answer(move):
    return dict(answer="Preview", proposal=move, predicted_effect="Test delta")


@contextmanager
def server(handler):
    with ThreadingHTTPServer(("127.0.0.1", 0), None) as http:
        http.RequestHandlerClass = handler(http.server_port)
        thread = threading.Thread(target=http.serve_forever, args=(.02,))
        thread.start()
        try:
            yield http.server_port
        finally:
            http.shutdown()
            thread.join()


class API:
    def __init__(self, port, peer, world):
        self.port, self.peer, self.world = port, peer, world
        self.headers = {"Content-Type": "application/json", "Origin": f"http://127.0.0.1:{port}"}
        self.new_session()
        self.camera = world.names[0]
        self.specs = []

    def new_session(self):
        self.headers["X-RoboRun-Session"] = self("agent/session", {})["session"]

    def __call__(self, path, body=None, code=200):
        conn = HTTPConnection("127.0.0.1", self.port, timeout=12)
        try:
            conn.request("GET" if body is None else "POST", "/v1/"+path,
                         None if body is None else json.dumps(body), self.headers)
            response = conn.getresponse()
            raw = response.read()
            expected = code if isinstance(code, tuple) else (code,)
            assert response.status in expected, (path, response.status, raw[:180])
            if response.status == 204:
                assert not raw
            elif ".jpg" in path and response.status == 200:
                assert raw
            if ".jpg" in path:
                return response.headers, raw
            result = json.loads(raw)
            assert result["simulated"] and not result["physical_accuracy_eligible"]
            return result
        finally:
            conn.close()

    def configure(self, n=2):
        for model in ("first", "second", "third")[:n]:
            protocol = "anthropic" if model == "second" else "openai"
            path = "messages" if protocol == "anthropic" else "chat/completions"
            spec = dict(protocol=protocol, model=model, endpoint=f"http://127.0.0.1:{self.peer.port}/v1/{path}")
            self("agent/model", spec)
            self.specs.append(spec)
            check = self("agent/model/check", {})
            assert check["status"] == "ready" and check["checked_models"] == self.specs

    def consent(self, **overrides):
        return self("agent/consent", dict(dict(data=DATA, cameras=[self.camera],
                    simulated=True, models=self.specs), **overrides))

    def compare(self, code=200, **overrides):
        body = dict(models=self.specs, instruction="Move", camera=self.camera, mode="task")
        return self("agent/compare", dict(body, **overrides), code)

    def ask(self, move):
        self.peer.responses["first"] = answer(move)
        self("agent/consent", dict(data=DATA, cameras=[self.camera], simulated=True, model=self.specs[0]))
        r = self("agent/ask", dict(camera=self.camera, instruction="Move", mode="task"))
        assert r["state"] == "proposed" and r["preview"]["points"]
        return r

    def execute(self, proposal, stop=False):
        r = self("agent/approve", decision(proposal))
        assert r["state"] == "executing"
        if stop:
            limit = time.monotonic()+4
            while len(self.world.get("/v1/sim/replay/"+r["task_id"])["rows"]) < 5:
                assert time.monotonic() < limit
                time.sleep(.01)
            assert self("stop", {})["confirmed"]
        self.world.worker.submit(lambda: None).result(timeout=10)
        path = "runs/"+r["id"]
        result = self(path)
        assert result["state"] == ("stopped" if stop else "done")
        assert result["frames"].keys() >= {"before", "after"}
        rows = self(path+"/replay", {})["rows"]
        assert len(rows) >= 5
        print(self.world.profile, result["state"], result.get("feedback"), len(rows), "frames")
        return result


def decision(run):
    return {k: run[k] for k in ("proposal_id", "revision")}


@pytest.fixture
def platform(request, tmp_path):
    if os.getenv("ROBORUN_TEST_MUJOCO_STATION") != "1":
        pytest.skip("requires isolated loopback and EGL")
    from roborun_sdk.sim_station import World
    kind = getattr(request, "param", "arm")
    config = {}
    if kind == "custom":
        config = dict(profile="lab_slide", cameras={"inspection": "top"}, actions={"raise_slide": "lift_left"},
                      workspace_bounds_m={"left": [[.2, .5], [-.1, .1], [.06, .18]]})
        kind = "arm"
    world = World(SimpleNamespace(kind=kind, object=(.35, .1), goal=(1.6, .42), obstacle=(1, -.32)), **config)
    peer = SimpleNamespace(responses={name: answer(action()) for name in ("first", "second", "third")},
                           frames=[], barrier=None, delay=0)

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def respond(self, payload):
            self.send_response(200)
            self.end_headers()
            try:
                self.wfile.write(json.dumps(payload).encode())
            except BrokenPipeError:
                if not peer.delay:
                    raise

        def do_GET(self):
            self.respond(dict(data=[dict(id=m) for m in peer.responses]))

        def do_POST(self):
            data = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            item = data["messages"][0]["content"][1]
            encoded = item["source"]["data"] if "source" in item else item["image_url"]["url"].split(",")[1]
            peer.frames.append(base64.b64decode(encoded))
            if peer.barrier:
                peer.barrier.wait(timeout=3)
            time.sleep(peer.delay)
            raw = json.dumps(peer.responses[data["model"]])
            self.respond(dict(content=[dict(text=raw)], choices=[dict(message=dict(content=raw))]))

    try:
        with server(lambda _: Handler) as peer.port, server(lambda p: dashboard_handler(world, p, tmp_path)) as port:
            yield API(port, peer, world)
    finally:
        for pool, renderer in ((world.worker, world.recorder), (world.camera_worker, world.renderer)):
            pool.submit(renderer.close).result()
            pool.shutdown()


def selection(batch, index=0):
    return dict(frame_id=batch["frame_id"], pose_revision=batch["pose_revision"],
                result_id=batch["results"][index]["id"])


def test_frozen_parallel_compare_select_once(platform, tmp_path):
    api = platform
    api.configure(3)
    api.consent()
    api.peer.barrier = threading.Barrier(3)
    api.peer.responses["third"] = dict(answer(action("shell", mm=2)), answer="PRIVATE_NO_ECHO")
    b = api.compare()
    assert len(api.peer.frames) == 3 and len(set(api.peer.frames)) == 1
    assert api(b["frame_url"][4:])[1] == api.peer.frames[0]
    assert hashlib.sha256(api.peer.frames[0]).hexdigest() == b["frame_sha256"]
    assert not b["agreement"]["same_action"]
    assert [r["valid"] for r in b["results"]] == [True, True, False]
    bad = b["results"][2]
    assert bad["raw_omitted"] and bad["error_code"] == "invalid_proposal"
    assert "Unknown tool" in bad["validation_error"] and not bad["summary"]
    assert "PRIVATE_NO_ECHO" not in json.dumps(b)
    assert not api("runs")["runs"] and api.world.latest is None
    api("agent/select", selection(b, 2), 400)
    api("agent/select", dict(selection(b), action=action(mm=50)), 400)
    r = api("agent/select", selection(b))
    assert r["state"] == "proposed" and r["frames"]["before"]["sha256"] == b["frame_sha256"]
    assert api.world.latest is None and r["selected_model"] == "first"
    api("agent/select", selection(b), 400)
    api("agent/reject", decision(r))
    scores = api("agent/evals")["models"]
    assert sum(x["requests"] for x in scores) == 3
    assert sum(x["valid_proposals"] for x in scores) == 2
    assert sum(x["rejected"] for x in scores) == 1
    assert not any("PRIVATE_NO_ECHO" in f.read_text() for f in tmp_path.rglob("*.json"))


def test_compare_consent_drift_and_stop(platform):
    api = platform
    api.configure()
    assert api.compare(400)["error_code"] == "consent_missing"
    api.consent()
    for override in (dict(camera="top"), dict(models=api.specs*2), dict(models=api.specs[:1]),
                     dict(models=[api.specs[0], api.specs[0]]),
                     dict(models=[api.specs[0], dict(api.specs[1], endpoint="https://example.org")])):
        api.compare(400, **override)
    assert api.peer.frames == []
    batch = api.compare()
    assert batch["agreement"]["same_action"]
    api.compare(400)
    api("agent/ask", dict(camera=api.camera, instruction="Move"), 400)
    api.world.d.qpos[0] += 1e-7
    assert api("agent/select", selection(batch), 400)["error_code"] == "revision_changed"
    api.consent()
    batch = api.compare()
    api("stop", {})
    api("agent/select", selection(batch), 400)
    api.compare(400)
    api.new_session()
    api("agent/consent", dict(data=DATA, cameras=[api.camera], simulated=True, models=api.specs), 400)
    assert api.world.latest is None


def test_pip_backoff_is_separate(platform):
    api = platform
    path = "cameras/top.jpg"
    slow = path+"?pip=1&rtt_ms=1400"
    h, data = api(slow)
    assert data and h["X-RoboRun-Pip-Interval-Ms"] == "8000"
    assert not api(slow, code=204)[1]
    assert api(path)[1] and api(path)[1] and api("status")["ready"]
    assert api("cameras/front.jpg?pip=1&rtt_ms=20")[0]["X-RoboRun-Pip-Interval-Ms"] == "250"


@pytest.mark.parametrize("platform", ["arm", "custom"], indirect=True)
def test_arm_replay_correction_export_eval(platform):
    api = platform
    api.configure(1)
    status = api("status")
    t = status["telemetry"]
    assert len(t["joints"]["left"]) == 5
    for i, joint in enumerate(t["joints"]["left"]):
        assert joint["q"] == t["qpos"][i]
        assert [joint["q_min"], joint["q_max"]] == api.world.m.jnt_range[i].tolist()
    assert all(lo <= x <= hi for x, (lo, hi) in zip(t["tool_pos_m"], t["workspace_bounds_m"]["left"]))
    tool = status["tools"][0]["name"]
    if status["profile"] == "lab_slide":
        assert api.camera == "inspection" and tool == "raise_slide" and t["workspace_source"] == "configured"
        api("agent/consent", dict(data=DATA, cameras=[api.camera], simulated=True))
        api.peer.responses["first"] = answer(action(tool, mm=60))
        assert api("agent/ask", dict(instruction="Raise"))["error_code"] == "invalid_proposal"
    r = api.execute(api.ask(action(tool, mm=15)))
    assert api("stop", {})["confirmed"]
    correction = api("runs/"+r["id"]+"/correction", dict(action=action(tool, mm=-8),
                                                         revision=api("status")["revision"]))
    c = api.execute(correction)
    path = "runs/"+c["id"]+"/"
    api(path+"export", {})
    train = api(path+"train", {})
    candidate, = api("agent/evals")["policies"]
    assert candidate["status"] == "candidate" and candidate["mse"] is None
    scores = api(path+"eval", {})
    report = api("agent/evals")
    baseline, result = report["policies"]
    assert baseline["id"] == "hold-v1" and baseline["trained_at"] is None
    assert baseline["mse"] == scores["baseline_mse"] and result["mse"] == scores["mse"]
    assert result["frame_count"] == scores["frames"] and result["id"] == train["digest"]
    assert result["status"] == "not_activated" and result["source"] == "simulated"
    assert report["models"][0]["corrected"] == 1


@pytest.mark.parametrize("platform", ["rover"], indirect=True)
def test_rover_measured_stop_replay(platform):
    api = platform
    api.configure(1)
    t = api("status")["telemetry"]
    assert len(t["joints"]["base"]) == 6 and t["workspace_source"] == "render_footprint"
    assert all(j["q_min"] is j["q_max"] is None for j in t["joints"]["base"])
    assert api.execute(api.ask(action("forward", cm=20)))["outcome"] == "success"
    turn = api.execute(api.ask(action("turn", degrees=45)))
    assert math.degrees(turn["measured"]["base"]["yaw"] - turn["before"]["base"]["yaw"]) == pytest.approx(45, abs=2)
    partial = api.execute(api.ask(action("turn", degrees=90)), stop=True)
    assert 0 < math.degrees(partial["measured"]["base"]["yaw"] - partial["before"]["base"]["yaw"]) < 87


def test_compare_timeout_and_replaced_snapshot(platform, monkeypatch):
    from concurrent.futures import ThreadPoolExecutor
    from roborun_sdk import dashboard_compare

    api = platform
    api.configure()
    api.consent()
    api.peer.delay = .25
    with ThreadPoolExecutor(1) as pool:
        request = pool.submit(api.compare, 400)
        deadline = time.monotonic() + 3
        while len(api.peer.frames) != 2:
            assert time.monotonic() < deadline
            time.sleep(.005)
        with api.world.lock:
            api.world.d.qpos[0] += .001
        api("status")
        with api.world.lock:
            api.world.d.qpos[0] -= .001
        assert request.result()["error_code"] == "revision_changed"
    time.sleep(.3)
    api.consent()
    monkeypatch.setattr(dashboard_compare, "TIMEOUT", .1)
    result = api.compare(400)
    assert result["error_code"] == "model_unavailable"
    assert not api("runs")["runs"] and api.world.latest is None


def test_compare_interlock_and_invalid_prose(platform):
    api = platform
    api.configure()
    assert not api("agent/evals")["models"]
    api.peer.responses["first"] = dict(answer="private words", proposal=action(mm=300), predicted_effect="secret")
    api.peer.responses["second"] = dict(answer="private words", proposal=None)
    api.consent()
    batch = api.compare()
    assert all(not r["valid"] and r["error_code"] == "invalid_proposal" and r["raw_omitted"]
               and r["action"] is None for r in batch["results"])
    assert "private words" not in json.dumps(batch)
    api.consent()
    api.world.latest = dict(status="running")
    assert api.compare(400)["error_code"] == "readiness_dropped"
    scores = api("agent/evals")["models"]
    assert len(scores) == 2
    for row in scores:
        assert (row["requests"], row["readiness_drops"], row["eligible_requests"]) == (2, 1, 1)
        assert not row["valid_proposals"]


def test_evals_split_by_evidence_and_reject_unlinked_holdout(tmp_path):
    from roborun_sdk.dashboard_evals import leaderboard
    from roborun_sdk.dashboard_agent import save

    assert leaderboard(tmp_path, "mixed") == dict(models=[], policies=[])
    for i, simulated in enumerate((True, False)):
        provenance = dict(simulated=simulated, physical_accuracy_eligible=not simulated)
        run = dict(id=str(i), profile="mixed", mode="task", state="rejected",
                   model=dict(protocol="codex", model="shared"), proposal=action(),
                   latency_s=1+i, **provenance)
        root = tmp_path / run["id"]
        root.mkdir()
        save(root / "run.json", run)
        folder = tmp_path / ("child"+str(i))
        folder.mkdir()
        save(folder / "run.json", dict(run, id=folder.name, parent_id=run["id"], state="done", approval=True))
        common = dict(recipe="candidate", parent="control", digest=str(i), dataset_digest="dataset", **provenance)
        save(folder / "export.json", dict(digest="dataset", **provenance))
        save(folder / "train.json", dict(**common, mse=99))
        save(folder / "eval.json", dict(**common, frames=5, baseline_mse=2, mse=i))
    report = leaderboard(tmp_path, "mixed")
    assert [r["source"] for r in report["models"]] == ["physical", "simulated"]
    assert [r["median_latency_s"] for r in report["models"]] == [2, 1]
    assert [p["source"] for p in report["policies"]] == ["physical"]*2 + ["simulated"]*2
    assert [p["ratio_vs_baseline"] for p in report["policies"]] == [1, .5, 1, 0]
    save(folder / "eval.json", dict(common, frames=5, baseline_mse=2, mse=0, dataset_digest="other"))
    policy = leaderboard(tmp_path, "mixed")["policies"][0]
    assert policy["status"] == "candidate" and policy["mse"] is None


def test_compare_codex_rechecks_provider_before_image(platform, tmp_path, monkeypatch):
    from roborun_sdk.codex_app_server import DEFAULT_MODEL
    import sys
    # A deterministic stdio peer changes identity between model check and compare.
    binary = tmp_path / "codex"
    binary.write_text("#!" + sys.executable + "\n" + """
import json, sys
from pathlib import Path
home = Path.home()
for line in sys.stdin:
    msg = json.loads(line)
    op = msg["method"]
    if op == "initialized":
        continue
    if op == "turn/start":
        (home / "sent").touch()
        break
    if op == "account/read":
        result = dict(account=dict(type="chatgpt"))
    elif op == "thread/start":
        result = dict(thread=dict(id="t"), model=msg["params"]["model"])
        if not (home / "omit").exists():
            result["modelProvider"] = "openai"
    else:
        result = {}
    print(json.dumps(dict(id=msg["id"], result=result)), flush=True)
""")
    binary.chmod(0o700)
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setenv("PATH", str(tmp_path))
    api = platform
    api.configure(1)
    spec = dict(protocol="codex", model=DEFAULT_MODEL)
    api("agent/model", spec)
    assert api("agent/model/check", {})["selected_model"] == DEFAULT_MODEL
    api.specs.append(spec)
    api.consent()
    (tmp_path / "omit").touch()
    first, second = api.compare()["results"]
    assert first["valid"] and second["error_code"] == "model_unavailable"
    assert not (tmp_path / "sent").exists() and len(api.peer.frames) == 1


def test_stop_bounds_hold_without_rewriting_measured_jaws(platform):
    world = platform.world
    # A soft joint limit can leave a jaw just below zero after stepping.
    with world.lock:
        world.d.qpos[4] = -1e-23
        before = world.d.qpos.copy()
    assert platform("stop", {})["confirmed"]
    assert (world.d.qpos == before).all()
    assert world.d.ctrl[4] == world.m.jnt_range[4, 0] == 0
    platform.configure(1)
    proposal = platform.ask(action())
    assert platform("agent/reject", decision(proposal))["state"] == "rejected"
    held = world.d.ctrl.copy()
    with pytest.raises(ValueError):
        world.target(action(mm=999), 1)
    assert (world.d.ctrl == held).all()
