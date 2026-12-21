"""Exercise the station HTTP boundary with isolated telemetry and planner peers."""
import base64
from dataclasses import asdict
import io
from concurrent.futures import ThreadPoolExecutor
from http.client import HTTPConnection
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import sys
import threading
import time
from types import SimpleNamespace

import pytest

from roborun_sdk import dashboard_decide as adapter
from roborun_sdk.dashboard_agent import DATA
from roborun_station.simulation import dashboard_handler
from test_dashboard_platform import server, platform

READY = dict(type="bool", id="ready", question="ready")
BODY = dict(queries=[READY])
STRICT = "application/vnd.roborun.decision+json"


class Fixture:
    profile = "mujoco_arm"
    stock_arm_view = True
    cameras = {"front": "front", "top": "top", "right": "right"}
    kind = "arm"
    names = ["top", "right", "front"]
    source = "fixture"
    tools = {"lift_left": {"parameters": {"mm": ["mm", -95, 95]}}}

    def __init__(self):
        self.lock = threading.RLock()
        self.frames = []
        self.calls = []
        self.status = dict(ok=True, ready=True, moving=False,
                           cameras={"top": dict(state="streaming", age_s=.1),
                                    "front": dict(state="streaming", age_s=.1)},
                           telemetry=dict(clearance_mm=20, charge_pct=96))
        self.age = 0

    def get(self, path):
        assert path == "/v1/status"
        return self.status

    def frame(self, name):
        self.frames.append(name)
        return b"\xff\xd8fixture", time.monotonic_ns()-self.age

    def post(self, path, body, client):
        self.calls.append(path)
        assert path == "/v1/stop"
        return {"confirmed": True}


def post(port, path, body, headers, code=200):
    conn = HTTPConnection("127.0.0.1", port, timeout=5)
    try:
        conn.request("POST", "/v1/"+path, json.dumps(body), headers)
        r = conn.getresponse()
        raw = r.read()
        data = json.loads(raw)
        if r.status == 200 and headers.get("Accept") == STRICT:
            assert r.headers["Content-Type"] == STRICT
            assert raw == json.dumps(data, allow_nan=False).encode()
        assert r.status == code, data
        return data, r.headers
    finally:
        conn.close()


@pytest.fixture
def station(tmp_path):
    world = Fixture()
    with server(lambda port: dashboard_handler(world, port, tmp_path)) as port:
        headers = {"Origin": f"http://127.0.0.1:{port}", "Content-Type": "application/json"}
        headers["X-RoboRun-Session"] = post(port, "agent/session", {}, headers)[0]["session"]

        def request(body, code=200, path="agent/decide", **kwargs):
            return post(port, path, body, dict(headers, **kwargs), code)

        yield SimpleNamespace(world=world, request=request, agent=world.review_agent)
        assert not world.review_agent.pending
        assert not list(tmp_path.glob("*/run.json"))
        assert all(path == "/v1/stop" for path in world.calls)


def consent(station, backend="clip"):
    station.request(dict(cameras=["front"], simulated=True, decision_backend=backend,
                         data=["jpeg", "instruction", "queries"]), path="agent/consent")


def test_default_no_camera_no_model(station, monkeypatch):
    modules = set(sys.modules)
    for name in ("clip", "vlm"):
        monkeypatch.setitem(adapter._VISUAL, name, lambda **_: pytest.fail("Unexpected model load"))
    query = dict(camera="top", queries=[READY, dict(type="bool", id="safe", question="clearance_mm >= 15"),
                 dict(type="bool", id="fresh", question="camera_fresh"),
                 dict(type="choice", id="stage", question="stage", options=["idle", "working"]),
                 dict(type="score", id="charge", question="charge_pct", low_anchor="0", high_anchor="100")])
    result, _ = station.request(query)
    assert result.keys() == {"backend", "review_only", "results", "motor_access", "latency_ms", "simulated",
                             "physical_accuracy_eligible", "measurement_source"}
    assert result["latency_ms"] >= 0 and result["simulated"] is True
    assert result["motor_access"] is result["physical_accuracy_eligible"] is False
    assert result["measurement_source"] == "fixture"
    for key in ("safe", "fresh", "ready"):
        assert result["results"][key] == dict(confidence=1., value=True, probability=1., reason=None,
                                              abstain=False, escalate_to=None)
    assert result["results"]["charge"]["score"] == pytest.approx(.96)
    assert result["results"]["stage"]["choice"] == "idle"
    assert station.request(dict(query, backend="telemetry"))[0]["results"] == result["results"]
    strict, headers = station.request(dict(query, backend="predicate"), Accept=STRICT)
    assert strict == dict(backend="predicate", review_only=True, results=result["results"])
    assert headers["X-RoboRun-Motor-Access"] == "false" and headers["X-RoboRun-Simulated"] == "true"
    assert headers["X-RoboRun-Measurement-Source"] == "fixture"
    assert float(headers["X-RoboRun-Decision-Latency-Ms"]) >= 0
    assert not station.world.frames and not station.world.calls and not station.agent.decision_models
    assert not ({"torch", "transformers"} & (set(sys.modules)-modules))


@pytest.mark.parametrize("state", [
    dict(ready=False), dict(moving=True), dict(stale=True), dict(fault=True), dict(feedback_age_s=.18), dict(monitor_ready=False),
    dict(telemetry=dict(clearance_mm=9, min_clearance_mm=10)),
    dict(telemetry={"ready": False}), dict(telemetry={"stale": True}, stale=False),
    dict(motion_gate=dict(operator_guards=["owner veto"])),
    dict(motion_gate=dict(arm_interlocks={"left": ["limits"]})),
    dict(motion_gate=dict(global_interlocks=["controller"])),
    dict(cameras={"top": dict(state="streaming", age_s=.5)}),
    dict(cameras={"top": dict(state="failed")}),
])
def test_station_veto_cannot_be_overridden(station, state):
    station.world.status.update(state)
    for body in (BODY, dict(BODY, telemetry=dict(ready=True, stale=False, blocked=False))):
        r = station.request(dict(body, camera="top"))[0]["results"]["ready"]
        assert r["abstain"] and r["value"] is None and r["escalate_to"] == "system2"
    assert not station.world.frames


def test_replay_and_low_confidence(station):
    q = dict(type="score", id="score", question="charge_pct", low_anchor="0", high_anchor="100")
    result = station.request(dict(backend="predicate", queries=[q], telemetry={"charge_pct": 52}))[0]
    assert result["measurement_source"] == "replay"
    score = result["results"]["score"]
    assert score["abstain"] and score["escalate_to"] == "system2" and score["reason"] == "low_confidence"
    assert not station.world.frames


@pytest.mark.parametrize("body", [
    {}, dict(queries=[]), dict(queries=[READY]*2), dict(queries=[READY]*33),
    dict(queries=[dict(READY, threshold=True)]), dict(queries=[dict(READY, execute=True)]),
    dict(queries=[dict(READY, type="choice", options=["a", "a"])]),
    dict(queries=[dict(READY, type="score", low_anchor="1", high_anchor="1")]),
    dict(BODY, camera="outside"), dict(BODY, mode="execute"), dict(BODY, temperature=0),
    dict(BODY, backend="qwen"), dict(BODY, telemetry={"ready":1}), dict(BODY, jpeg_base64="!!!"),
    dict(BODY, jpeg_base64=base64.b64encode(b"not jpeg").decode()),
    dict(BODY, route={"robot":"arm","tools":["lift_up"],"goal":"lift"}),
    dict(route={"robot":"arm","tools":["enable"],"goal":"lift"}),
    dict(route={"robot":"rover","tools":["forward"],"goal":"advance"}),
])
def test_bad_request(station, body):
    assert station.request(body, 400)[0]["error_code"] == "invalid_request"
    assert not station.world.frames and not station.world.calls


def test_authority(station):
    station.request(BODY, 403, Origin="https://other.invalid")
    station.request(BODY, 421, Host="other.invalid")
    for b in (BODY, dict(BODY, backend="clip", camera="top")):
        assert station.request(b, 400, **{"X-RoboRun-Session": ""})[0]["error_code"] == "session_expired"
    route = dict(robot="arm", tools=["lift_up"], goal="lift")
    candidate = station.request(dict(route=route))[0]["candidate"]
    assert candidate["choice"] is None and candidate["abstain"] and candidate["escalate_to"] == "system2"
    for backend in ("clip", "vlm", "local_logprobs"):
        result = station.request(dict(BODY, backend=backend, camera="top"), 400)[0]
        assert result["error_code"] == "consent_missing"
    consent(station)
    station.request(dict(BODY, backend="clip", camera="right"), 400)
    station.request(dict(BODY, backend="vlm", camera="top"), 400)
    assert not station.agent.consent and not station.world.frames


@pytest.mark.parametrize("host", ["127.0.0.1:8080", "127.0.0.1:8120", "127.0.0.1:18135",
                                  "example.invalid:8000", "127.0.0.1:1234@other.invalid:8000"])
def test_reject_logprob_destinations(station, monkeypatch, host):
    def no_transport(*a, **kw):
        pytest.fail("Model transport must not be instantiated")

    monkeypatch.setattr(adapter.de, "LocalLogprobsBackend", no_transport)
    endpoint = "http://"+host+"/v1/chat/completions"
    request = dict(BODY, camera="top", backend="local_logprobs")
    for field in ("endpoint", "base_url"):
        station.request(dict(request, **{field:endpoint}), 400)
    agent = station.agent
    agent.model = dict(protocol="openai", model="peer", endpoint=endpoint)
    agent.status, agent.selected_model, agent.consent = "ready", "peer", ["top"]
    agent.checked_models = [agent.model]
    agent.decision_endpoint = agent.model.copy()
    station.request(request, 400)
    assert not station.world.frames


def test_unavailable_optional_backend(station, monkeypatch):
    def absent(**options):
        assert options == {"local_files_only": True, "preset": adapter.de.VLM_ROBOT_PRESET}
        raise ImportError
    monkeypatch.setitem(adapter._VISUAL, "vlm", absent)
    consent(station, "vlm")
    result = station.request(dict(BODY, camera="front", backend="vlm"))[0]
    assert result["backend"] == "predicate" and result["results"]["ready"]["value"]
    assert "calibrated" not in result and "preset_name" not in result
    assert not station.world.frames


def test_routing_intersection_and_pre_post_gates(station):
    class Peer:
        requires_image = True
        def logits(self, batch):
            assert batch.queries[0].options == ["lift_up", "escalate"]
            if self.block:
                station.world.status["ready"] = False
            return [[0, -10]]

    consent(station)
    peer = station.agent.decision_models["clip"] = Peer()
    peer.block = False
    request = dict(camera="front", backend="clip", route=dict(
        robot="arm", tools=["lift_up","open_gripper"], goal="lift"))
    candidate = station.request(request, Accept=STRICT)[0]["candidate"]
    assert candidate["choice"] == "lift_up" and not candidate["abstain"]
    peer.block = True
    assert station.request(request)[0]["candidate"]["abstain"]
    assert station.request(request)[0]["candidate"]["abstain"]
    assert station.world.frames == ["front","front"] and not station.world.calls
    station.world.status["ready"] = True
    station.world.age = 500_000_001
    assert station.request(request)[0]["candidate"]["reason"] == "stale"


def test_stop_during_inference(station):
    entered, leave = threading.Event(), threading.Event()
    class Peer:
        requires_image = True
        def logits(self, batch):
            entered.set()
            assert leave.wait(3)
            return [[0, -10]]

    consent(station)
    station.agent.decision_models["clip"] = Peer()
    request = dict(camera="front", backend="clip", queries=[READY])
    with ThreadPoolExecutor(1) as pool:
        pending = pool.submit(station.request, request)
        assert entered.wait(2)
        try:
            station.request({}, path="stop")
        finally:
            leave.set()
        assert pending.result()[0]["results"]["ready"]["abstain"]
    station.request(request, 400)
    assert station.world.calls == ["/v1/stop"]


def test_logprob_http_uses_only_verified_endpoint(platform):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            assert self.path == "/v1/models"
            self.send_response(200)
            self.end_headers()
            self.wfile.write(b'{"data":[{"id":"peer"}]}')

        def do_POST(self):
            assert self.path == "/v1/chat/completions"
            b = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            assert b["model"] == "peer" and b["max_tokens"] == 1
            assert b["messages"][0]["content"][1]["image_url"]["url"].startswith("data:image/jpeg;base64,")
            self.server.images += 1
            self.send_response(200)
            self.end_headers()
            top = [dict(token="A",logprob=-12),dict(token="B",logprob=0)]
            self.wfile.write(json.dumps(dict(choices=[dict(logprobs=dict(content=[dict(top_logprobs=top)]))])).encode())

    api = platform
    with ThreadingHTTPServer(("127.0.0.1", 1234), Handler) as http:
        http.images = 0
        threading.Thread(target=http.serve_forever, args=(.02,), daemon=True).start()
        try:
            spec = dict(protocol="openai", endpoint="http://127.0.0.1:1234/v1/chat/completions", model="peer")
            api("agent/model", spec)
            api("agent/model/check", {})
            req = dict(BODY, camera=api.camera, backend="local_logprobs")
            api("agent/decide", req, 400)
            api("agent/consent", dict(data=DATA, cameras=[api.camera], simulated=True))
            api("agent/decide", req, 400)
            assert http.images == 0
            api("agent/consent", dict(model=spec, data=DATA, cameras=[api.camera], simulated=True))
            result = api("agent/decide", req)
            assert result["results"]["ready"]["value"] and http.images == 1
            assert not api.world.latest and not api.world.pending
        finally:
            http.shutdown()


FRESH = dict(type="bool", id="fresh", question="camera_fresh")
CLEAR = dict(type="bool", id="clear", question="clearance_mm >= 15")


def test_predicate_measured_age_per_sim_camera(platform):
    api = platform
    req = dict(camera="top", queries=[READY, FRESH, CLEAR])
    result = api("agent/decide", req)["results"]
    assert result["fresh"]["reason"] == "camera_age_missing"
    assert result["clear"]["reason"] == "clearance_unavailable"
    assert "top" not in api.world.last_capture_ns
    headers, _ = api("cameras/top.jpg")
    stamp = int(headers["X-RoboRun-Capture-Monotonic-Ns"])
    status = api("status")
    top = next(c for c in status["cameras"] if c["id"] == "top")
    assert 0 <= top["age_s"] <= (time.monotonic_ns()-stamp)/1e9
    result = api("agent/decide", req)["results"]
    assert result["fresh"]["value"] is True and not result["fresh"]["abstain"]
    assert stamp == api.world.last_capture_ns["top"]
    api.world.last_capture_ns["top"] -= 500_000_000
    api("cameras/front.jpg")
    stale = api("agent/decide", req)["results"]["fresh"]
    assert stale["reason"] == "camera_stale" and stale["escalate_to"] == "system2"
    assert api("agent/decide", dict(req, camera="front"))["results"]["fresh"]["value"] is True


@pytest.mark.parametrize("state,reason", [
    (dict(ready=False), "readiness_false"),
    (dict(ready=False, readiness_reason="camera_stale:top"), "camera_stale:top"),
    (dict(ready=False, readiness_reason="private"), "readiness_false"),
    (dict(motion_gate=dict(global_interlocks=["private"])), "blocked"),
    (dict(cameras=[dict(id="top", state="streaming", age_s=.5)]), "camera_stale"),
    (dict(cameras=None, motion_gate=dict(cameras={"top": dict(state="failed")})), "camera_stale"),
])
def test_predicate_veto_reason(station, state, reason):
    station.world.status.update(state)
    results = station.request(dict(camera="top", queries=[READY, FRESH, CLEAR]))[0]["results"]
    assert all(r["abstain"] and r["reason"] == reason and r["escalate_to"] == "system2"
               for r in results.values())
    assert not station.world.frames


def test_predicate_does_not_borrow_other_camera_age(station):
    station.world.status.update(camera="top", camera_age_ms=5, camera_fresh=True)
    req = dict(camera="right", queries=[FRESH])
    result = station.request(req)[0]["results"]["fresh"]
    assert result["abstain"] and result["reason"] == "camera_age_missing"
    station.world.status["cameras"]["right"] = dict(state="streaming", age_ms=200)
    req["queries"].append(dict(type="bool", id="age", question="camera_age_ms == 200"))
    results = station.request(req)[0]["results"]
    assert results["fresh"]["value"] and results["age"]["value"]
    station.world.status["cameras"]["right"]["age_ms"] = True
    assert station.request(req)[0]["results"]["fresh"]["reason"] == "camera_stale"
    assert not station.world.frames


def _review_request(name):
    de = adapter.de
    return dict(backend=name, camera="front", queries=[
        dict(type="choice" if isinstance(q, de.ChoiceQuery) else "bool", **asdict(q))
        for q in de.robot_review_queries("arm")])


@pytest.mark.parametrize("name,effective", [
    ("clip", "CLIP_ROBOT_PRESET"), ("vlm", "VLM_ROBOT_PRESET"), ("vlm", "VLM_CPU_ROBOT_PRESET")])
def test_calibrated_visual_contract(station, monkeypatch, name, effective):
    de = adapter.de
    loads, forwards = [], []

    def logits(batch):
        forwards.append(batch.camera)
        return [[0, 10], [0, 10], [0, 0, 10], [0, 10]]

    def load(**kwargs):
        loads.append(kwargs)
        return SimpleNamespace(requires_image=True, preset=getattr(de, effective), logits=logits)

    monkeypatch.setitem(adapter._VISUAL, name, load)
    body = _review_request(name)
    station.request(body, 400)
    consent(station, name)
    station.request(dict(body, temperature=.01), 400)
    assert not loads and not station.world.frames
    normal, _ = station.request(body)
    assert normal["calibrated"] and normal["preset_name"] == effective
    assert normal["review_only"] and not normal["motor_access"]
    strict, headers = station.request(body, Accept=STRICT)
    assert list(strict) == ["backend", "review_only", "results"]
    assert strict == {k: normal[k] for k in strict}
    assert headers["X-RoboRun-Motor-Access"] == "false"
    assert headers["X-RoboRun-Measurement-Source"] == "fixture"
    assert float(headers["X-RoboRun-Decision-Latency-Ms"]) >= 0
    assert loads == [dict(local_files_only=True, preset=getattr(de, name.upper()+"_ROBOT_PRESET"))]
    assert forwards == ["front", "front"]
    if name == "vlm":
        assert not normal["results"]["obstacle"]["abstain"]
    changed = station.request(dict(body, queries=body["queries"][::-1]))[0]
    assert all(row["abstain"] and row["reason"] == "outside_calibration"
               for row in changed["results"].values())
    assert len(forwards) == 2


@pytest.mark.parametrize("name", ["clip", "vlm"])
def test_calibrated_cover_rejected_before_encoding(station, monkeypatch, name):
    image = pytest.importorskip("PIL.Image")
    buf = io.BytesIO()
    image.new("RGB", (640, 480), "black").save(buf, "JPEG")
    de = adapter.de

    def load(*, preset, local_files_only):
        def logits(batch):
            de._vision_image(batch, preset)
            pytest.fail("covered camera reached encoder")
        return SimpleNamespace(requires_image=True, preset=preset, logits=logits)

    monkeypatch.setitem(adapter._VISUAL, name, load)
    consent(station, name)
    body = dict(_review_request(name), jpeg_base64=base64.b64encode(buf.getvalue()).decode())
    result, headers = station.request(body, Accept=STRICT)
    assert headers["X-RoboRun-Measurement-Source"] == "replay"
    assert not station.world.frames
    for row in result["results"].values():
        assert row["reason"] == "outside_calibration" and row["abstain"]
        assert row["escalate_to"] == "system2"


def test_simulator_calibration_never_authenticates_physical_view(station, monkeypatch):
    monkeypatch.setitem(station.agent.flags, "simulated", False)
    station.world.status["motion_gate"] = {"calibrated": True}
    station.request(dict(cameras=["front"], simulated=False, decision_backend="clip",
                         data=["jpeg", "instruction", "queries"]), path="agent/consent")
    result = station.request(_review_request("clip"))[0]
    assert "calibrated" not in result and not station.world.frames
    assert all(r["abstain"] and r["reason"] == "outside_calibration" for r in result["results"].values())


@pytest.mark.parametrize("profile,kind,source", [
    ("mujoco_rover", "rover", "front"), ("lab_slide", "arm", "front"),
    ("rail", "arm", "front"), ("mujoco_arm", "arm", "wrist")])
@pytest.mark.parametrize("backend", ["clip", "vlm"])
def test_off_domain_never_loads_or_captures(station, monkeypatch, profile, kind, source, backend):
    station.world.profile, station.world.kind = profile, kind
    station.world.cameras = {"front": source}
    monkeypatch.setitem(adapter._VISUAL, backend, lambda **kw: pytest.fail("unexpected model load"))
    consent(station, backend)
    result = station.request(_review_request(backend))[0]
    assert all(r["abstain"] and r["reason"] == "outside_calibration" for r in result["results"].values())
    assert not station.world.frames and not station.world.calls
    assert station.request(BODY)[0]["results"]["ready"]["value"] is True
