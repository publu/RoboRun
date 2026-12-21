"""Catalog HTTP contract and isolation. No external service, weights or hardware needed."""

from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack, contextmanager
from datetime import datetime
import hashlib
from http.client import HTTPConnection
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
import re
import socket
import statistics
import threading
import time
from types import SimpleNamespace
from urllib.parse import urlsplit

import pytest

from roborun_sdk import dashboard_catalog as catalog
from roborun_sdk import dashboard_local_models as local
from roborun_sdk.dashboard_agent import DATA
from roborun_station.simulation import dashboard_handler
from test_dashboard_platform import action, platform, server
from test_review_connectivity import review

CAT = "/v1/agent/catalog"
MODEL = "/v1/agent/model"
SIGNED = "planner:signed-in:gpt-6.3-astra"
CUSTOM = "planner:custom"
QWEN = "local:builtin:qwen3-vl-2b"
SPEC = dict(preset="custom", protocol="openai", model="test-vision",
            endpoint="https://gpu.example.test/v1/chat/completions", key_env="GPU_API_KEY")
CATEGORIES = {"planner", "local", "fast_check", "policy"}
STATES = {"in_use", "verified", "not_checked", "key_not_set", "not_detected", "not_installed",
          "needs_consent", "not_activated", "train_from_runs", "connect_endpoint",
          "connected_not_activated", "unavailable"}
BANNED = re.compile(r"\b(?:f-?al|mini-?max|dream-?labs?|s-?ol|h-?3|agent-?ic)\b", re.I)
FORBIDDEN = re.compile(r"(?i)\b(?:sk-[\w-]+|bearer\s|authorization|api_key|secret|token)\b")
AGE_QUERY = dict(camera="front", queries=[dict(id="fresh", type="bool", question="camera_fresh")])


class World:
    stock_arm_view = True
    kind = "arm"
    profile = "mujoco_arm"
    sensors = ["odometry"]
    instance, epoch = "test", 7
    tools = {"lift": dict(parameters=dict(mm=("mm", -20, 20)))}

    def __init__(self):
        self.lock = threading.RLock()
        self.names = ["front", "top", "side"]
        self.frames = []
        self.cameras = {c: c for c in self.names}
        self.camera_info = {c: dict(state="streaming", age_s=.01) for c in self.names}
        self.camera_info["side"]["state"] = "failed"
        self.flags = dict(simulated=True, physical_accuracy_eligible=False)
        self.ready = True

    def sample(self):
        return dict(qpos=[.1])

    def get(self, path):
        if path == "/v1/stop/status":
            return dict(state="stopped", confirmed=True)
        assert path == "/v1/status"
        return dict(ok=self.ready, ready=self.ready, moving=False, cameras=self.camera_info,
                    telemetry=self.sample())

    def frame(self, camera):
        self.frames.append(camera)
        return b"\xff\xd8test\xff\xd9", time.monotonic_ns()

    def running(self):
        return False

    def target(self, move, seconds):
        assert move["tool"] == "lift"
        return move["arguments"]["mm"]

    def post(self, *args):
        pytest.fail("Catalog and planner review do not issue commands")


def contract(rows):
    assert len(rows) == len({r["id"] for r in rows})
    for r in rows:
        assert r["category"] in CATEGORIES
        assert r["state"] in STATES
        assert r["runs"] in {"cloud", "this_computer", "station", "robot"}
        assert isinstance(r["active"], bool)
        assert r["scope"]["motor_access"] is False
        assert r["latency"]["source"] in ("none", "measured")
        assert r["requests"] >= 0
        if r["latency"]["source"] == "none":
            assert r["latency"]["n"] == 0 and r["latency"]["last_ms"] is None
        else:
            assert r["latency"]["n"] > 0
            assert min(r["latency"][field] for field in ("last_ms", "median_ms")) >= 0
        if r["state"] == "verified":
            assert datetime.fromisoformat(r["checked_at"].replace("Z", "+00:00")).tzinfo
        if r["category"] in ("local", "planner"):
            assert r["scope"]["proposals_only"] is True
        if r["category"] == "fast_check":
            assert r["scope"]["review_only"] is True and r["budget_ms"] == 500
            if r["backend"] == "predicate":
                assert "calibration" not in r
            else:
                assert r["calibration"]["domain"] == "simulated arm"
                assert r["calibration"]["view"] == "front"
        if r.get("kind") == "family":
            assert r["category"] == "policy"
            assert r["state"] in ("train_from_runs", "connect_endpoint")
            assert not r["active"] and r["checkpoint"] is None and r["execution"] == "none"
            assert not {"use", "activate", "approve", "run"}.intersection(r["actions"])
            assert r["required_runs"] == 20
            assert r["trainable" if r["state"] == "train_from_runs" else "endpoint_supported"]
        for key in ("display_name", "provider", "image_destination", "reason"):
            assert not BANNED.search(r[key] or "")
        assert not FORBIDDEN.search(json.dumps(r))


class Client:
    def __init__(self, port, world):
        self.port, self.world = port, world
        self.origin = f"http://127.0.0.1:{port}"
        self.headers = {"Content-Type": "application/json", "Origin": self.origin}
        self.login()

    def login(self):
        self.headers["X-RoboRun-Session"] = self.call("/v1/agent/session", {})["session"]

    def http(self, path, body=None, code=200, method=None, **headers):
        conn = HTTPConnection("127.0.0.1", self.port, timeout=6)
        try:
            data = body if isinstance(body, bytes) or body is None else json.dumps(body)
            conn.request(method or ("GET" if body is None else "POST"), path, data,
                         dict(self.headers, **headers))
            response = conn.getresponse()
            raw = response.read()
            assert response.status == code, (path, response.status, code)
            if code == 304:
                assert raw == b""
            return (json.loads(raw) if raw else None), response.headers
        finally:
            conn.close()

    def call(self, *args, **kwargs):
        return self.http(*args, **kwargs)[0]

    def entries(self, query=""):
        result = self.call(CAT + query)
        contract(result["entries"])
        return {e["id"]: e for e in result["entries"]}

    def check(self, identifier):
        return self.call(CAT + "/check", {"id": identifier})

    def consent(self, spec):
        return self.call("/v1/agent/consent", {"cameras": ["front"], "data": DATA,
                         "simulated": True, "model": spec})


@contextmanager
def station(path, world=None):
    world = world or World()
    with server(lambda port: dashboard_handler(world, port, path)) as port:
        yield Client(port, world)


def offline(port):
    kind, label, _ = local._PORTS[port]
    return dict(port=port, kind=kind, label=label, protocol="openai", models=[],
                endpoint=f"http://127.0.0.1:{port}/v1/chat/completions", reachable=False)


@pytest.fixture
def isolated(monkeypatch):
    for name in ("OPENAI_API_KEY", "OPENROUTER_API_KEY", "ANTHROPIC_API_KEY", "GPU_API_KEY",
                 "GPU_API_KEY_ENDPOINT", "ROBORUN_MODEL_KEY", "ROBORUN_MODEL_ENDPOINT"):
        monkeypatch.delenv(name, raising=False)
    monkeypatch.setattr(local, "_probe", offline)
    monkeypatch.setattr(catalog, "_installation",
                        lambda: dict(codex=True, qwen=False, clip=False, vlm=False))


@pytest.fixture
def client(isolated, tmp_path):
    with station(tmp_path) as c:
        yield c


def test_catalog_schema_warm_etag_and_summary(client):
    first = client.call("/v1/capabilities")
    payload, headers = client.http(CAT)
    contract(payload["entries"])
    assert payload["schema"] == "roborun.catalog/1"
    assert payload["robot"] == dict(name="MuJoCo arm", profile="mujoco_arm", simulated=True,
                                    review_only=False, cameras=["front", "top"])
    assert datetime.fromisoformat(payload["generated_at"].replace("Z", "+00:00")).tzinfo
    assert "hidden_entries" not in payload
    entries = {row["id"]: row for row in payload["entries"]}
    assert list(entries)[0] == SIGNED and entries[SIGNED]["display_name"] == "GPT-6.3 Astra"
    assert entries[SIGNED]["protocol"] == "signed_in"
    assert entries[SIGNED]["state"] == "not_checked" and not entries[SIGNED]["active"]
    assert entries[QWEN]["state"] == "not_installed"
    assert entries[CUSTOM]["actions"] == ["set_up"]
    assert {r["category"] for r in entries.values()} == CATEGORIES
    assert {r["family"] for r in entries.values() if r.get("kind") == "family"} == {"act", "pi0", "smolvla"}
    assert [row["port"] for row in entries.values() if row["state"] == "not_detected"] == [11434, 8000, 1234]
    etag = headers["ETag"]
    assert first["catalog_etag"] == etag and headers["Cache-Control"] == "no-cache"
    assert "ETag" in headers["Access-Control-Expose-Headers"]
    for tag in (etag, etag[2:], '*', '"other", ' + etag):
        body, returned = client.http(CAT, code=304, **{"If-None-Match": tag})
        assert body is None and returned["ETag"] == etag and returned["Cache-Control"] == "no-cache"
    for status in (first, client.call("/v1/status")):
        assert status["catalog_etag"] == etag
        assert {r["id"] for r in status["compatible_models"]} == {SIGNED, QWEN, CUSTOM}
        for compact in status["compatible_models"]:
            assert compact["actions"] == ["lift"] and compact["proposal_only"] is True
            assert all(compact[k] == entries[compact["id"]][k] for k in ("display_name", "state", "cameras"))
    times = []
    for i in range(30):
        start = time.perf_counter_ns()
        assert client.call(CAT, **{"If-None-Match": '"old"'}) == payload
        times.append((time.perf_counter_ns()-start)/1e6)
    print("Warm HTTP GET ms", "median", statistics.median(times), "p95", sorted(times)[28], "max", max(times))
    assert sorted(times)[28] < 50
    assert not client.world.frames


def test_visible_and_hidden_are_disjoint(client):
    for v in client.world.camera_info.values():
        v["state"] = "failed"
    client.world.kind = "rover"
    client.call("/v1/status")
    public, hdr = client.http(CAT)
    complete, hh = client.http(CAT + "?include=hidden")
    assert public["entries"] == complete["entries"]
    assert all(r["id"] == "checker:telemetry" for r in public["entries"])
    assert hdr["ETag"] != hh["ETag"]
    assert len(complete["hidden_entries"]) == public["hidden_incompatible"] > 0
    for row in complete["hidden_entries"]:
        assert set(row) == {"id", "category", "reason"}
        assert row["reason"] and not BANNED.search(row["reason"])
    client.call(CAT + "?include=unknown", code=400)
    client.call(CAT + "?camera=absent", code=400)
    client.call(CAT + "?camera=top&camera=front", code=400)


def test_route_guards_and_preflight(client):
    client.call(CAT, code=403, Origin="https://other.example")
    client.call(CAT, code=421, Host="unrelated.example")
    _, headers = client.http(CAT, method="OPTIONS", Origin="https://app.roborun.app")
    assert "If-None-Match" in headers["Access-Control-Allow-Headers"]
    assert "ETag" in headers["Access-Control-Expose-Headers"]
    for path, body in ((CAT + "/endpoint", SPEC), (CAT + "/check", {"id": SIGNED}),
                       (CAT + "/rescan", {}), (MODEL, {"id": SIGNED})):
        assert client.call(path, body, 400, **{"X-RoboRun-Session": "not-a-session"})["error_code"] == "session_expired"
        client.call(path, body, 403, Origin="https://other.example")
    assert not client.world.frames


@pytest.mark.parametrize("name", ["openai", "anthropic", "openrouter"])
def test_preset_key_presence_reload_and_authority(isolated, tmp_path, monkeypatch, name):
    label, protocol, endpoint, env, default = catalog.PRESETS[name]
    identifier = "planner:preset:" + name
    with station(tmp_path) as client:
        entry = client.entries()[identifier]
        assert entry["requires"]["key_env"] == env and entry["requires"]["key_present"] is False
        assert entry["state"] == "key_not_set"
        assert entry["endpoint"] == endpoint and entry["provider"] == label
        client.call(CAT + "/check", dict(id=identifier), 400)
        client.call(CAT + "/endpoint", dict(preset=name, key_env=env, endpoint=SPEC["endpoint"]), 400)
        client.call(CAT + "/endpoint", dict(SPEC, key_env=env), 400)
    marker = "credential-placeholder-for-test"
    monkeypatch.setenv(env, marker)
    with station(tmp_path) as client:
        entry = client.entries()[identifier]
        assert entry["requires"]["key_present"] is True and entry["state"] == "not_checked"
        assert entry["model"] == default
        tag = client.call("/v1/status")["catalog_etag"]
        def probe(transport, context, image, *, check):
            assert check and image is None and not context
            return transport._key == marker and transport.protocol == protocol
        monkeypatch.setattr(catalog.ChatEndpoint, "raw", probe)
        result = client.check(identifier)
        assert result["state"] == "verified" and result["checked_at"]
        assert result["latency"]["source"] == "measured"
        assert client.call("/v1/status")["catalog_etag"] != tag
        assert marker not in json.dumps(client.call(CAT))
        monkeypatch.delenv(env)
        assert client.entries()[identifier]["state"] == "key_not_set"
    with station(tmp_path) as client:
        assert client.entries()[identifier]["requires"]["key_present"] is False
    assert all(marker not in p.read_text() for p in tmp_path.glob("*.json"))


@pytest.mark.parametrize("attack", [
    {"api_key": "redacted"}, {"API-Key": "redacted"}, {"key": None}, {"token": "redacted"},
    {"secret": "redacted"}, {"Authorization": "redacted"}, {"extra": [{"apiKey": "redacted"}]},
    {"model": "sk-test-input"}, {"key_env": "Bearer test-input"},
    {"endpoint": urlsplit(SPEC["endpoint"])._replace(netloc="redacted@invalid.test").geturl()},
    {"endpoint": "https://gpu.example.test/v1/chat/completions?api_key=redacted"},
])
def test_key_input_rejected_without_echo_or_persistence(client, attack):
    for op in (CAT + "/endpoint", MODEL, MODEL + "/check"):
        result = client.call(op, dict(SPEC, **attack), code=400)
        assert result["error_code"] == "key_in_request"
        assert not any(x in json.dumps(result) for x in ("redacted", "test-input"))
    assert not client.world.review_agent.catalog.path.exists()


@pytest.mark.parametrize("patch", [
    {"protocol": "invalid"}, {"key_env": "not a name"}, {"key_env": "2GPU"},
    {"key_env": "ENV;echo"}, {"key_env": 3}, {"key_env": "A"*130},
    {"endpoint": "http://gpu.example.test/v1/chat/completions"},
    {"endpoint": "https://gpu.example.test/v1/a?q=x"},
    {"endpoint": "https://gpu.example.test/v1/a#x"},
    {"endpoint": "https://gpu.example.test/v1/../v1/chat/completions"},
    {"endpoint": "https://127.0.0.2:8000/v1/chat/completions"},
    {"endpoint": "http://localhost:8080/v1/chat/completions"},
    {"endpoint": "http://127.0.0.1:8120/v1/chat/completions"},
    {"endpoint": "https://127.0.0.1:18139/v1/chat/completions"},
    {"endpoint": "http://localhost:9000/v1/chat/completions"},
    {"model": "<unsafe>"}, {"model": ""}, {"preset": "unconfigured"}, {"execute": True},
])
def test_endpoint_validation(client, patch):
    client.call(CAT + "/endpoint", dict(SPEC, **patch), 400)
    assert not client.world.review_agent.catalog.path.exists()


def test_reject_duplicate_secret_without_reflecting_it(client, capsys):
    for request in (b'{"model":"sk-reject-me","model":"ok"}', b'"Bearer reject-me"',
                    b'{"headers":{"authorization":"reject-me"},"headers":{}}'):
        response = client.call(CAT+"/endpoint", request, 400)
        assert response["error_code"] == "key_in_request" and "reject-me" not in json.dumps(response)
    client.call(CAT+"?unexpected=reject-me", code=400)
    assert "reject-me" not in capsys.readouterr().err


def test_custom_configuration_binding_and_recheck(tmp_path, isolated, monkeypatch):
    marker = "opaque-placeholder-only"
    monkeypatch.setenv("GPU_API_KEY", marker)
    # A legacy model endpoint binding cannot authorize a different key.
    monkeypatch.setenv("ROBORUN_MODEL_ENDPOINT", SPEC["endpoint"])
    calls = []

    def verify(peer, context, image, *, check=False):
        assert check and image is None and not context
        calls.append(peer._key == marker)
        return True

    monkeypatch.setattr(catalog.ChatEndpoint, "raw", verify)
    with station(tmp_path) as c:
        assert c.call(CAT+"/endpoint", dict(SPEC, model=marker), 400)["error_code"] == "key_in_request"
        row = c.call(CAT+"/endpoint", SPEC)
        assert row["id"] == CUSTOM and row["state"] == "unavailable"
        assert row["error_code"] == "endpoint_not_bound"
        assert row["provider"] == row["image_destination"] == "gpu.example.test"
        assert marker not in json.dumps(row)
        c.call(CAT+"/check", {"id": CUSTOM}, 400)
        c.call(MODEL, {"id": CUSTOM}, 400)
        assert not calls
        path = c.world.review_agent.catalog.path
        assert path.stat().st_mode & 0o777 == 0o600
        assert marker not in path.read_text()
    monkeypatch.setenv("GPU_API_KEY_ENDPOINT", SPEC["endpoint"])
    with station(tmp_path) as c:
        row = c.entries()[CUSTOM]
        assert row["state"] == "not_checked" and row["endpoint"] == SPEC["endpoint"]
        assert row["requires"]["key_present"]
        assert c.check(CUSTOM)["state"] == "verified"
        assert calls == [True] and not c.world.frames
        assert c.call(MODEL, {"id": CUSTOM})["status"] == "ready"
        c.consent({k: SPEC[k] for k in ("model", "protocol", "endpoint")})
        assert c.entries()[CUSTOM]["state"] == "in_use"
        c.call(CAT+"/endpoint", dict(SPEC, key_env="OTHER_GPU_KEY"))
        assert c.call(MODEL)["status"] == "unchecked"
        assert not c.world.review_agent.consent
        assert not c.call(MODEL)["checked_models"]
        assert marker not in json.dumps(c.call(CAT))
        assert all(marker not in p.read_text() for p in tmp_path.glob("*.json"))


def test_check_select_consent_and_measured_latency(client, monkeypatch):
    seen = []
    available = [True]

    def check(transport, cancel):
        assert not cancel.is_set()
        seen.append("check")
        return {"selected_model": transport.model if available[0] else "different"}

    def describe(transport, context, jpeg, *, cancel):
        assert not cancel.is_set() and jpeg and context["camera"] == "front"
        seen.append("describe")
        return json.dumps({"answer": "View", "proposal": None})

    from roborun_sdk.codex_app_server import CodexAppServer
    monkeypatch.setattr(CodexAppServer, "check", check)
    monkeypatch.setattr(CodexAppServer, "raw", describe)
    entry = client.check(SIGNED)
    assert entry["state"] == "verified" and not entry["active"]
    assert entry["checked_at"] and entry["latency"]["operation"] == "check"
    assert entry["requests"] == 0 and not client.world.frames
    assert client.call(MODEL)["status"] == "unconfigured"
    spec = dict(protocol="codex", model=entry["model"], endpoint="")
    selected = client.call(MODEL, {"id": SIGNED})
    assert selected["status"] == "ready" and selected["modelProvider"] == "openai"
    assert selected["selected_model"] == entry["model"]
    ask = {"camera": "front", "mode": "describe", "instruction": "Describe this view."}
    client.consent(spec)
    for _ in range(2):
        assert client.call("/v1/agent/ask", ask)["answer"] == "View"
    row = client.entries()[SIGNED]
    assert row["active"] and row["state"] == "in_use"
    assert row["requests"] == row["latency"]["n"] == 2
    assert row["latency"]["operation"] == "request" and row["latency"]["source"] == "measured"
    assert seen == ["check", "describe", "describe"]
    assert client.call(MODEL, {"id": SIGNED})["status"] == "ready"
    assert client.call("/v1/agent/ask", ask, 400)["error_code"] == "consent_missing"
    assert client.world.frames == ["front", "front"] and client.entries()[SIGNED]["requests"] == 2
    client.consent(spec)
    available[0] = False
    failed = client.check(SIGNED)
    assert failed["state"] == "unavailable" and not failed["active"] and failed["checked_at"]
    assert failed["error_code"] == "model_unavailable"
    assert not client.world.review_agent.consent
    assert client.call("/v1/agent/ask", ask, 400)["error_code"] == "consent_missing"
    available[0] = True
    assert client.check(SIGNED)["state"] == "verified"
    client.login()
    assert client.call(MODEL, {"id": SIGNED})["status"] == "unchecked"
    assert len(client.world.frames) == 2


def test_configured_signed_in_identity_and_session_proof(client, monkeypatch):
    from roborun_sdk.codex_app_server import CodexAppServer
    monkeypatch.setattr(CodexAppServer, "check", lambda transport, cancel: dict(selected_model=transport.model))
    model = "vision-review"
    client.call(MODEL, dict(protocol="codex", model=model))
    assert client.call(MODEL + "/check", {})["status"] == "ready"
    rows = client.entries()
    current = next(iter(rows.values()))
    assert current["active"] and current["model"] == current["display_name"] == model
    assert current["provider"] == "OpenAI" and not rows[SIGNED]["active"]
    assert client.call("/v1/status")["compatible_models"][0]["id"] == current["id"]
    client.consent(dict(protocol="codex", endpoint="", model=model))
    assert client.check(SIGNED)["state"] == "verified"
    assert client.world.review_agent.consent == ["front"]
    assert client.call(MODEL, dict(id=SIGNED))["status"] == "ready"
    assert not client.world.review_agent.consent
    assert not client.world.frames


@pytest.mark.parametrize("identifier", ["checker:telemetry", "checker:vlm", "policy:family:act",
                                        "policy:ckpt:unknown", "local:server:1234", "unknown", None])
def test_checks_and_model_use_are_planner_only(client, identifier):
    for route in (CAT + "/check", MODEL):
        client.call(route, dict(id=identifier), 400)
        client.call(route, dict(id=identifier, endpoint=SPEC["endpoint"]), 400)
    assert not client.world.frames
    assert client.call(MODEL)["status"] == "unconfigured"


def test_local_install_metadata_only(monkeypatch, tmp_path):
    import sys
    runtime = {k: sys.modules.get(k) for k in ("torch", "transformers", "PIL")}
    monkeypatch.setenv("HF_HUB_CACHE", str(tmp_path))
    monkeypatch.setattr(catalog, "find_spec", lambda name: True)
    root = tmp_path / ("models--"+catalog.QWEN.replace("/", "--"))
    snapshot = root / "snapshots" / ("a"*40)
    snapshot.mkdir(parents=True)
    (root/"refs").mkdir()
    (root/"refs/main").write_text("a"*40)
    for name in ("config.json", "preprocessor_config.json"):
        (snapshot/name).write_text("{}")
    assert not catalog._installed(catalog.QWEN)
    (snapshot/"model.safetensors.index.json").write_text(json.dumps({"weight_map": {"one": "one.bin"}}))
    assert not catalog._installed(catalog.QWEN)
    (snapshot/"one.bin").write_bytes(b"metadata check only")
    assert catalog._installed(catalog.QWEN)
    assert runtime == {k: sys.modules.get(k) for k in runtime}


def test_rescan_strict_ports_and_filtered_model_names(client, monkeypatch):
    seen = []

    # Reject both hyphenated and compact spellings of reserved model labels.
    variants = ["S-ol", "mini-max", "f-al", "dream-labs", "H-3", "Agent-ic"]
    disallowed = variants + [word.replace("-", "") for word in variants]

    def discover(port):
        assert port in {11434, 8000, 1234}
        seen.append(port)
        return dict(offline(port), reachable=port != 1234, models={
            11434: ["local-vlm:7b", "sk-hidden", *disallowed],
            8000: [catalog.QWEN],
            1234: [],
        }[port])
    monkeypatch.setattr(local, "_probe", discover)
    client.call(CAT+"/rescan", {"port": 8080}, 400)
    client.call(CAT+"/rescan", {"url": "http://127.0.0.1:8120"}, 400)
    assert not seen
    before = client.call("/v1/status")["catalog_etag"]
    result = client.call(CAT+"/rescan", {})
    contract(result["entries"])
    assert sorted(seen) == [1234, 8000, 11434]
    assert {r["id"] for r in result["entries"]} == {QWEN, "local:11434:local-vlm:7b", "local:server:1234"}
    assert "sk-hidden" not in json.dumps(result)
    assert client.entries()[QWEN]["state"] == "not_checked"
    assert len(seen) == 3
    assert client.call("/v1/status")["catalog_etag"] != before
    client.call(CAT+"/rescan", {})
    assert len(seen) == 6


def test_discovery_never_holds_control_lock(client, monkeypatch):
    cached = client.call(CAT)
    started, release = threading.Event(), threading.Event()

    def slow(port):
        started.set()
        assert release.wait(4)
        return offline(port)
    monkeypatch.setattr(local, "_probe", slow)
    with ThreadPoolExecutor() as workers:
        pending = workers.submit(client.call, CAT + "/rescan", {}, 400)
        try:
            assert started.wait(1)
            assert client.call("/v1/status")["ok"]
            assert workers.submit(client.call, CAT).result(timeout=1) == cached
            client.login()
        finally:
            release.set()
        assert pending.result()["error_code"] == "session_expired"


@pytest.mark.parametrize("profile,kind,simulated,source,domain,expected", [
    ("mujoco_arm", "arm", True, "front", "simulated", True),
    ("mujoco_rover", "rover", True, "front", "simulated", False),
    ("rail", "arm", True, "front", "simulated", False),
    ("mujoco_arm", "arm", True, None, "simulated", False),
    ("mujoco_arm", "arm", False, "front", "simulated", False),
    ("t701_ht", "arm", False, "front", "physical", False),
    ("mujoco_arm", "arm", True, "front", "physical", False),
    ("mujoco_arm", "arm", True, "top", "simulated", False),
    ("lab_slide", "arm", True, "front", "simulated", False),
    ("mujoco_arm", "rover", True, "front", "simulated", False),
])
def test_calibration_domain_and_actual_preset(client, profile, kind, simulated, source, domain, expected):
    from roborun_sdk import decision_engine as de

    world = client.world
    world.profile, world.kind = profile, kind
    world.flags["simulated"] = simulated
    world.cameras["front"] = source
    world.camera_info["front"]["domain"] = domain
    agent = world.review_agent
    agent.catalog.installed.update(clip=True, vlm=True)
    fit = client.entries("?camera=front")
    for checker, preset in (("checker:clip", "CLIP_ROBOT_PRESET"), ("checker:vlm", "VLM_CPU_ROBOT_PRESET")):
        row = fit[checker]
        assert row["calibration"] == dict(calibrated=True, preset_name=preset,
                                          domain="simulated arm", view="front", applies_to_this_view=expected)
        assert row["state"] == ("needs_consent" if expected else "unavailable")
        assert row["actions"] == (["use_for_fast_check"] if expected else [])
        assert row["requires"]["consent"] == "per_camera"
        assert not client.entries("?camera=top")[checker]["calibration"]["applies_to_this_view"]
        assert not client.entries("?camera=side")[checker]["calibration"]["applies_to_this_view"]
    client.call("/v1/agent/consent", dict(cameras=["front"], decision_backend="clip",
                                        simulated=simulated, data=["jpeg", "instruction", "queries"]))
    assert client.entries()["checker:clip"]["state"] == ("not_checked" if expected else "unavailable")
    if expected:
        assert client.entries()["checker:vlm"]["state"] == "needs_consent"
    agent.decision_models["vlm"] = SimpleNamespace(preset=de.VLM_ROBOT_PRESET)
    assert client.entries()["checker:vlm"]["calibration"]["preset_name"] == "VLM_ROBOT_PRESET"
    agent.decision_models["clip"] = SimpleNamespace(preset=None)
    assert not client.entries()["checker:clip"]["calibration"]["applies_to_this_view"]
    assert not world.frames and not agent.consent


@pytest.mark.parametrize("threshold,expected", [(.5, .5), (.23, .23), (True, .5), (2, .5)])
def test_status_and_fast_check_share_the_strict_camera_limit(client, threshold, expected):
    client.world.camera_stale_after_s = threshold
    assert client.call("/v1/status")["camera_stale_after_s"] == expected
    assert client.call("/v1/capabilities")["camera_stale_after_s"] == expected
    assert client.entries()["checker:telemetry"]["latency"]["source"] == "none"
    tag = client.call("/v1/status")["catalog_etag"]
    for i in range(3):
        client.world.camera_info["front"]["age_s"] = expected-.0001
        report = client.call("/v1/agent/decide", dict(AGE_QUERY, backend="telemetry"))
        assert report["results"]["fresh"]["value"] is True
    assert tag != client.call("/v1/status")["catalog_etag"]
    rows = client.entries()
    row = rows["checker:telemetry"]
    assert row["requests"] == row["latency"]["n"] == 3
    assert row["latency"]["source"] == "measured" and row["latency"]["last_ms"] >= 0
    assert row["latency"]["last_ms"] == report["latency_ms"]
    assert rows["checker:clip"]["requests"] == rows["checker:vlm"]["requests"] == 0
    client.call("/v1/agent/decide", dict(AGE_QUERY, telemetry={"ready": True}))
    client.world.camera_info["front"]["age_s"] = expected
    result = client.call("/v1/agent/decide", AGE_QUERY)["results"]["fresh"]
    assert result["abstain"] and result["reason"] == "camera_stale"
    assert client.entries()["checker:telemetry"]["requests"] == 3
    assert not client.world.frames


def test_view_proof_required_and_rechecked(client):
    world = client.world
    current = lambda: client.entries("?camera=front")["checker:clip"]["calibration"]["applies_to_this_view"]
    assert current()
    world.stock_arm_view = False
    assert not current()
    world.stock_arm_view = True
    assert current()
    del world.cameras["front"]
    assert not current()


def test_review_station_threshold_and_catalog_no_controller_operations(isolated, review):
    from roborun_sdk.t701_station import WORKSPACE_MAX_AGE_S

    agent, sample = review
    sample.update(monitor_ready=False)
    sample["cameras"]["top"]["age_s"] = WORKSPACE_MAX_AGE_S
    status = agent.read("/v1/status")
    assert status["camera_stale_after_s"] == WORKSPACE_MAX_AGE_S == .5
    assert status["readiness_reason"] == "camera_stale:top"
    agent.w.read_station = lambda resource: pytest.fail("Catalog cannot contact a controller")
    payload, etag = agent.catalog.read()
    assert status["catalog_etag"] == etag
    assert payload["robot"]["review_only"] is True and not payload["robot"]["simulated"]
    assert "front" not in payload["robot"]["cameras"]
    assert "private" not in json.dumps(payload)
    contract(payload["entries"])
    assert all(not row["calibration"]["applies_to_this_view"]
               for row in payload["entries"] if row.get("calibration"))


@pytest.fixture
def loopback_peers():
    if (os.getenv("ROBORUN_TEST_MUJOCO_STATION") != "1" or not hasattr(socket, "if_nameindex")
            or {name for _, name in socket.if_nameindex()} != {"lo"}):
        pytest.skip("fixed-port HTTP peers need a private loopback namespace")
    ids = {11434: ["local-vision:v1"], 8000: [catalog.QWEN], 1234: ["first", "second"]}
    calls = []

    class Peer(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def send(self, data):
            self.send_response(200)
            self.end_headers()
            self.wfile.write(json.dumps(data).encode())

        def do_GET(self):
            port = self.server.server_port
            calls.append(("GET", port, self.path))
            if self.path == "/api/tags" and port == 11434:
                self.send(dict(models=[dict(name=m) for m in ids[port]]))
            elif self.path == "/v1/models":
                self.send(dict(data=[dict(id=m) for m in ids[port]]))
            else:
                self.send_error(404)

        def do_POST(self):
            assert self.path == "/v1/chat/completions" and self.server.server_port == 1234
            data = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            assert data["messages"][0]["content"][1]["type"] == "image_url"
            calls.append(("POST", 1234, data["model"]))
            if data.get("logprobs"):
                top = [dict(token="A", logprob=-.1), dict(token="B", logprob=-5)]
                return self.send(dict(choices=[dict(logprobs=dict(content=[dict(top_logprobs=top)]))]))
            context = json.loads(data["messages"][0]["content"][0]["text"])
            tool = context["tools"][0]["name"]
            answer = json.dumps(dict(answer="Preview", proposal=action(tool, mm=15),
                                     predicted_effect="Raise tool by 15 mm"))
            self.send(dict(choices=[dict(message=dict(content=answer))]))

    with ExitStack() as stack:
        for port in ids:
            http = stack.enter_context(ThreadingHTTPServer(("127.0.0.1", port), Peer))
            worker = threading.Thread(target=http.serve_forever, args=(.01,))
            worker.start()
            stack.callback(worker.join)
            stack.callback(http.shutdown)
        yield calls


def test_real_discovery_check_selection_and_compare(tmp_path, loopback_peers):
    with station(tmp_path) as client:
        assert not loopback_peers
        client.call("/v1/capabilities")
        client.call("/v1/status")
        assert not loopback_peers
        rows = client.entries()
        probes = sorted([("GET", 11434, "/api/tags"), ("GET", 8000, "/v1/models"), ("GET", 1234, "/v1/models")])
        assert sorted(loopback_peers) == probes
        assert rows[QWEN]["endpoint"] == "http://127.0.0.1:8000/v1/chat/completions"
        assert rows["local:11434:local-vision:v1"]["provider"] == "Ollama"
        client.call(CAT + "/rescan", {})
        assert sorted(loopback_peers) == sorted(probes * 2)
        ids = ["local:1234:first", "local:1234:second"]
        specs = [{k: rows[name][k] for k in ("endpoint", "protocol", "model")} for name in ids]
        for name in ids:
            assert client.check(name)["state"] == "verified"
        assert client.call(MODEL, {"id": ids[0]})["status"] == "ready"
        assert all(method == "GET" for method, _, _ in loopback_peers)
        assert not client.world.frames
        client.call("/v1/agent/consent", dict(models=specs, cameras=["front"], simulated=True, data=DATA))
        result = client.call("/v1/agent/compare", dict(models=specs, camera="front", instruction="Lift"))
        assert len(result["results"]) == 2 and all(row["valid"] for row in result["results"])
        assert client.world.frames == ["front"]
        for name in ids:
            row = client.entries()[name]
            assert row["requests"] == row["latency"]["n"] == 1
            assert row["latency"]["operation"] == "request"
        assert client.call(MODEL, {"id": ids[1]})["status"] == "ready"
        assert not client.world.review_agent.batch_consent and not client.world.review_agent.consent
        assert sorted(c for c in loopback_peers if c[0] == "POST") == [
            ("POST", 1234, "first"), ("POST", 1234, "second")]
        query = dict(AGE_QUERY, backend="local_logprobs")
        client.call("/v1/agent/decide", query, 400)
        assert len(client.world.frames) == 1
        client.consent(specs[1])
        result = client.call("/v1/agent/decide", query)
        assert result["backend"] == "local_logprobs" and not result["motor_access"]
        selected = client.entries()[ids[1]]
        assert selected["fast_check"]["latency"]["last_ms"] == result["latency_ms"]
        assert selected["fast_check"]["requests"] == 1
        assert selected["requests"] == 1 and len(client.world.frames) == 2


def test_checkpoint_names_follow_linked_corrections(isolated, tmp_path, monkeypatch):
    # Exercise the same on-disk receipts and HTTP catalog as a station restart.
    from roborun_sdk.training import RECIPE

    monkeypatch.setenv("OPENAI_API_KEY", "private-test-marker")
    monkeypatch.setenv("GPU_API_KEY", "config-test-marker")
    cases = [
        (dict(proposal=action(mm=9), original=action(mm=12)), "Lift left 9 mm"),
        (dict(correction_action=action(mm=7), proposal=action(mm=11)), "Lift left 7 mm"),
        (dict(proposal=action("turn", degrees=45)), "Turn 45°"),
        (dict(proposal=action("forward", cm=20)), "Forward 20 cm"),
        (dict(proposal=action("slide", distance=.012),
              tools=[dict(name="slide", parameters=dict(distance=dict(unit="m")))]), "Slide 12 mm"),
        (dict(proposal=action("right_move_cartesian", dx=0, dy=-.002, dz=.009)), "Right tool −2 mm Y · +9 mm Z"),
        (dict(proposal=action("left_gripper", pos=1)), "Left gripper → 57.3°"),
        (dict(title="  Align   the tray  "), "Align the tray"),
        (dict(label="Candidate · Place cup"), "Place cup"),
        (dict(correction_label="Return to mark"), "Return to mark"),
        (dict(label="private-test-marker"), None),
        (dict(label="Move config-test-marker"), None),
        (dict(label="password: hidden value"), None),
        (dict(title="12345678abcdefab"), None),
        (dict(title="<b>Untrusted</b>", label="Safe caption"), "Safe caption"),
        (dict(proposal=action(mm=10**350), correction_title="Alternate caption"), "Alternate caption"),
        (dict(proposal=dict(tool="lift_left", arguments={"mm": "unverified"})), None),
        ({}, None),
    ]
    expected = {}
    for i, (fields, title) in enumerate(cases):
        folder = tmp_path / f"run-{i}"
        folder.mkdir()
        flags = dict(simulated=True, physical_accuracy_eligible=False)
        run = dict(flags, profile="mujoco_arm", id=folder.name, parent_id="source", approval=True,
                   state="done", instruction="Private original instruction", **fields)
        weights = json.dumps({"index": i}).encode()
        digest = hashlib.sha256(weights).hexdigest()
        (folder/"weights.json").write_bytes(weights)
        (folder/"run.json").write_text(json.dumps(run))
        (folder/"export.json").write_text(json.dumps(dict(flags, frames=5, digest="a"*64)))
        train = dict(flags, recipe=RECIPE, parent="hold-v1", dataset_digest="a"*64, digest=digest)
        (folder/"train.json").write_text(json.dumps(train))
        expected[digest] = "Candidate · " + (title or digest[:8])

    with station(tmp_path) as client:
        client.call(CAT+"/endpoint", SPEC)
        payload, headers = client.http(CAT)
        contract(payload["entries"])
        rows = [row for row in payload["entries"] if row.get("kind") == "checkpoint"]
        assert len(rows) == len(cases)
        assert {row["checkpoint"]["id"]: row["display_name"] for row in rows} == expected
        assert all(row["execution"] == "none" and not row["active"] for row in rows)
        assert all(value not in json.dumps(payload) for value in
                   ("Private original", "private-test-marker", "config-test-marker", "hidden value", "unverified"))
        client.http(CAT, code=304, **{"If-None-Match": headers["ETag"]})
        # A corrected label must invalidate the catalog even if the checkpoint is unchanged.
        (folder/"run.json").write_text(json.dumps(dict(run, title="Second pass")))
        client.world.review_agent.catalog.history_until = 0
        updated, changed = client.http(CAT, **{"If-None-Match": headers["ETag"]})
        assert changed["ETag"] != headers["ETag"]
        row = next(r for r in updated["entries"] if r["id"] == "policy:ckpt:" + digest)
        assert row["display_name"] == "Candidate · Second pass"
        assert row["checkpoint"]["id"] == digest
        # Redact a newly configured credential even before the next history refresh.
        monkeypatch.setenv("OTHER_GPU_KEY", "Second pass")
        client.call(CAT+"/endpoint", dict(SPEC, key_env="OTHER_GPU_KEY"))
        cached = client.entries()[row["id"]]
        assert cached["display_name"] == "Candidate · " + digest[:8]


@pytest.mark.parametrize("platform", ["arm"], indirect=True)
def test_real_station_correction_training_and_policy_catalog(platform, loopback_peers):
    api = platform

    def policies():
        rows = api("agent/catalog")["entries"]
        contract(rows)
        return [r for r in rows if r["category"] == "policy"]

    assert all(r["kind"] == "family" and r["eligible_runs"] == 0 for r in policies())
    assert api("agent/catalog/check", {"id": "local:1234:first"})["state"] == "verified"
    selected = api("agent/model", {"id": "local:1234:first"})
    assert selected["status"] == "ready"
    api.specs = [{k: selected[k] for k in ("endpoint", "protocol", "model")}]
    original = api.execute(api.ask(action(mm=15)))
    assert api("stop", {})["confirmed"]
    correction = api("runs/"+original["id"]+"/correction",
                     dict(action=action(mm=-8), revision=api("status")["revision"]))
    run = api.execute(correction)
    assert all(r["eligible_runs"] == 1 for r in policies())
    path = "runs/"+run["id"]+"/"
    api(path+"export", {})
    before = api("status")["catalog_etag"]
    train = api(path+"train", {})
    assert api("status")["catalog_etag"] != before
    candidate = policies()[0]
    assert candidate["checkpoint"]["id"] == train["digest"]
    assert candidate["display_name"] == "Candidate · Lift left -8 mm"
    assert candidate["checkpoint"]["heldout_mse"] is None
    assert candidate["checkpoint"]["trust"] == "not_evaluated"
    assert not candidate["active"] and candidate["execution"] == "none"
    evals = api(path+"eval", {})
    base, candidate, *families = policies()
    assert base["id"] == "policy:ckpt:hold-v1" and base["active"]
    assert base["display_name"] == "Baseline"
    assert candidate["display_name"] == "Candidate · Lift left -8 mm"
    assert candidate["id"] == "policy:ckpt:" + train["digest"]
    assert candidate["checkpoint"]["id"] == train["digest"]
    assert candidate["checkpoint"]["run_id"] == run["id"]
    assert base["checkpoint"]["trained_at"] is None
    assert candidate["state"] == "not_activated" and candidate["checkpoint"]["source"] == "simulated"
    assert candidate["checkpoint"]["heldout_mse"] == evals["mse"]
    assert candidate["checkpoint"]["frames"] == evals["frames"]
    assert base["checkpoint"]["heldout_mse"] == evals["baseline_mse"]
    assert all(r["kind"] == "family" and r["eligible_runs"] == 1 for r in families)
    assert api("agent/model")["selected_model"] == "first"
    assert api.world.get("/v1/capabilities")["catalog_etag"] == api("status")["catalog_etag"]
    # Checkpoint storage belongs to this isolated test. A changed file cannot
    # serve as evidence even if all of the score receipts are still present.
    agent = api.world.review_agent
    (agent.root/run["id"]/"weights.json").write_text("{}")
    agent.catalog.history_until = 0
    assert all(p["kind"] == "family" for p in policies())


def test_changed_endpoint_cannot_inherit_inflight_check(client, monkeypatch):
    started, release = threading.Event(), threading.Event()

    def verify(peer, context, image, *, check):
        assert check and image is None
        started.set()
        assert release.wait(4)
        return True
    monkeypatch.setattr(catalog.ChatEndpoint, "raw", verify)
    client.call(CAT+"/endpoint", dict(SPEC, key_env=None))
    with ThreadPoolExecutor() as workers:
        pending = workers.submit(client.call, CAT+"/check", {"id": CUSTOM}, 400)
        try:
            assert started.wait(1)
            new = client.call(CAT+"/endpoint", dict(SPEC, key_env=None, model="new-vision"))
            assert new["state"] == "not_checked" and new["model"] == "new-vision"
        finally:
            release.set()
        assert pending.result()["error_code"] == "request_cancelled"
    assert client.entries()[CUSTOM]["checked_at"] is None
    assert not client.world.frames and not client.call(MODEL)["checked_models"]


def test_saving_a_preset_does_not_reselect_or_reuse_consent(client, monkeypatch):
    monkeypatch.setenv("OPENROUTER_API_KEY", "temporary-station-value")
    monkeypatch.setattr(catalog.ChatEndpoint, "raw", lambda transport, context, image, check: check and image is None)
    original = client.call(CAT + "/endpoint", {"preset": "openrouter", "model": "host/original"})
    client.check(original["id"])
    client.call(MODEL, dict(id=original["id"]))
    client.consent({k: original[k] for k in ("endpoint", "protocol", "model")})
    updated = client.call(CAT + "/endpoint", {"preset": "openrouter", "model": "host/next"})
    assert updated["state"] == "not_checked"
    active, = [r for r in client.entries().values() if r["active"]]
    assert active["model"] == "host/original"
    assert client.check(updated["id"])["state"] == "verified"
    assert client.call(MODEL)["selected_model"] == "host/original"
    assert client.world.review_agent.consent == ["front"]
    assert client.call(MODEL, dict(id=updated["id"]))["selected_model"] == "host/next"
    assert not client.world.review_agent.consent and not client.world.frames


def test_only_approved_corrections_on_this_profile_count(isolated, tmp_path):
    cases = [dict(approval=False), dict(parent_id=None), dict(state="interrupted"),
             dict(measurement_source="fixture"), dict(profile="mujoco_rover"), dict(simulated=False),
             dict(physical_accuracy_eligible=True), dict(parent_id="r7")]
    for i, change in enumerate(cases + [{}]*22):
        folder = tmp_path / ("r"+str(i))
        folder.mkdir()
        run = dict(profile="mujoco_arm", id=folder.name, parent_id="source", approval=True, state="done",
                   simulated=True, physical_accuracy_eligible=False)
        (folder/"run.json").write_text(json.dumps(dict(run, **change)))
        # The last two rows lack evidence or have an export from a different domain.
        if i < len(cases) + 21:
            receipt = dict(simulated=i < len(cases)+20, physical_accuracy_eligible=False,
                           frames=8, digest="a"*64)
            (folder/"export.json").write_text(json.dumps(receipt))
    with station(tmp_path) as c:
        rows = [r for r in c.entries().values() if r["category"] == "policy"]
        assert len(rows) == 3
        for r in rows:
            assert r["kind"] == "family" and r["eligible_runs"] == r["required_runs"] == 20
            assert r["execution"] == "none" and r["checkpoint"] is None and not r["active"]
            assert set(r["actions"]) <= {"open_history", "set_up"}


@pytest.mark.parametrize("mutation", [dict(active=True), dict(checkpoint={}), dict(execution="station"),
                                     dict(actions=["use"]), dict(actions=["approve"]), dict(actions=["run"])])
def test_contract_refuses_family_privilege_changes(client, mutation):
    families = [r for r in client.entries().values() if r.get("kind") == "family"]
    assert len(families) == 3
    for row in families:
        with pytest.raises(AssertionError):
            contract([dict(row, **mutation)])


def test_consumer_contract_rejects_unknown_vocabulary(client):
    row = client.entries()[SIGNED]
    for field in ("category", "state", "runs"):
        with pytest.raises(AssertionError):
            contract([{**row, field: "unknown_value"}])
    with pytest.raises(AssertionError):
        contract([dict(row, latency=dict(row["latency"], source="estimated"))])


def test_optional_contract_artifact_matches_public_vocabulary_and_live_response(client):
    # The integration job supplies its published JSON schema. Source tests
    # remain dependency-free when run without integration artifacts.
    payload = client.call(CAT+"?include=hidden")
    contract(payload["entries"])
    if path := os.environ.get("ROBORUN_TEST_CATALOG_SCHEMA"):
        from jsonschema import Draft202012Validator, FormatChecker
        with open(path, encoding="utf-8") as stream:
            schema = json.load(stream)
        Draft202012Validator.check_schema(schema)
        validator = Draft202012Validator(schema, format_checker=FormatChecker())
        validator.validate(payload)
        calibration = validator.evolve(schema=schema["$defs"]["calibration"])
        for row in payload["entries"]:
            if "calibration" in row:
                meta = row["calibration"]
                assert calibration.is_valid(meta)
                assert not calibration.is_valid(dict(meta, view="top"))
                assert not calibration.is_valid({k: v for k, v in meta.items() if k != "view"})
        for name, values in (("state", STATES), ("category", CATEGORIES),
                             ("runs", {"cloud", "this_computer", "station", "robot"})):
            choices = validator.evolve(schema=schema["$defs"][name])
            assert set(schema["$defs"][name]["enum"]) == values
            assert all(choices.is_valid(v) for v in values)
            assert not choices.is_valid("unknown_value")


def test_review_dashboard_camera_wrapper_preserves_catalog_get_and_etag(isolated, review, tmp_path):
    from roborun_sdk.dashboard import camera_handler
    agent, sample = review
    world = agent.w
    with server(lambda port: camera_handler(dashboard_handler(world, port, tmp_path))) as port:
        http = Client(port, world)
        status = http.call("/v1/status")
        assert status["review_connected"] and not status["motion_gate"]["motion_enabled"]
        response, headers = http.http(CAT)
        assert not response["simulated"] and response["robot"]["review_only"]
        assert headers["ETag"] == status["catalog_etag"]
        assert not any(r.get("calibration", {}).get("applies_to_this_view") for r in response["entries"])
        http.http(CAT, code=304, **{"If-None-Match": headers["ETag"]})
        assert http.http("/v1/status")[1]["Cache-Control"] == "no-store"


def test_credential_in_legacy_config_never_enters_model_or_catalog(isolated, tmp_path):
    with station(tmp_path) as c:
        path = c.world.review_agent.config
    invalid = dict(protocol="openai", model="test-vision", endpoint=SPEC["endpoint"],
                   api_key="discard-me")
    path.write_text(json.dumps(invalid))
    with station(tmp_path) as c:
        model = c.call(MODEL)
        assert model["status"] == "unconfigured"
        assert "discard-me" not in json.dumps([model, c.call(CAT), c.call("/v1/status")])
        assert json.loads(path.read_text()) == invalid


@pytest.mark.parametrize("op", ["session", "consent", "ask", "compare", "catalog/check", "catalog/rescan"])
def test_credentials_are_not_ignored_by_other_planner_routes(client, op):
    res = client.call("/v1/agent/"+op, {"authorization": "Bearer discard-me"}, 400)
    assert res["error_code"] == "key_in_request" and "discard-me" not in json.dumps(res)
    assert not client.world.frames


@pytest.mark.parametrize("platform", ["arm", "rover", "custom"], indirect=True)
def test_egl_calibration_only_matches_original_arm_front(platform):
    def verdict():
        rows = platform("agent/catalog?camera=front")["entries"]
        return [e["calibration"]["applies_to_this_view"] for e in rows if e.get("calibration")]

    world = platform.world
    if world.profile != "mujoco_arm":
        rows = platform("agent/catalog")["entries"]
        assert [e["calibration"]["applies_to_this_view"] for e in rows if e.get("calibration")] == [False, False]
        return
    assert verdict() == [True, True]
    cam = world.m.cam("front")
    cam.fovy[0] += 1
    assert verdict() == [False, False]
    cam.fovy[0] -= 1
    assert verdict() == [True, True]
    world.cameras["front"] = "top"
    assert verdict() == [False, False]
