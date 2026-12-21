"""CPU-only decision tests. All transports and model tensors are in memory."""

import json
import math
import re
import subprocess
import sys
from collections import OrderedDict
from contextlib import nullcontext
from pathlib import Path
from threading import Lock
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from roborun_sdk import decision_engine as de

SAFE = {"ready": True, "blocked": False, "stale": False}
QUERIES = [
    de.BoolQuery("b", "ready"),
    de.ChoiceQuery("c", "color", ["red", "blue", "green"]),
    de.ScoreQuery("s", "level", "0", "10"),
]


def batch(queries=QUERIES, telemetry=SAFE, jpeg=b"frame"):
    return de.DecideBatch(queries, "top", jpeg, telemetry, "Inspect")


def test_import_and_source_boundary():
    src = Path(de.__file__)
    script = f"""
import sys
sys.path.insert(0, {str(src.parents[1])!r})
from roborun_sdk.decision_engine import TelemetryPredicateBackend
TelemetryPredicateBackend()
assert not set(sys.modules).intersection({{"torch", "transformers", "numpy", "PIL"}})
"""
    subprocess.run([sys.executable, "-I", "-S", "-B", "-c", script], check=True)
    assert not re.search(r"fal|minimax|dreamlab|Sol|H3|\bAgentic\b", src.read_text())
    assert ".generate(" not in src.read_text()


def test_predicate_batch_and_unknown():
    t = dict(SAFE, color="blue", level=8, clearance_mm=-20, camera_fresh=True)
    questions = QUERIES + [
        de.BoolQuery("clear", "clearance_mm >= -35"),
        de.BoolQuery("fresh", "camera_fresh"),
        de.BoolQuery("unknown", "foo"),
        de.BoolQuery("bad", "ready > 0"),
        de.BoolQuery("safe", "blocked"),
    ]
    out = de.DecisionEngine(de.TelemetryPredicateBackend(), min_confidence=0).decide(batch(questions, t, None))
    assert out["b"].value and out["clear"].value and out["fresh"].value
    assert out["safe"].value is False
    assert out["c"].choice == "blue" and out["c"].probabilities["blue"] == 1
    assert out["s"].score == pytest.approx(0.8)
    for key in ("unknown", "bad"):
        assert out[key].value is None and out[key].abstain and out[key].escalate_to == "system2"


@pytest.mark.parametrize("t", [0, -1, float("nan"), float("inf"), True])
def test_invalid_temperature(t):
    with pytest.raises(ValueError):
        de.DecisionEngine(de.TelemetryPredicateBackend(), temperature=t)
    with pytest.raises(ValueError):
        de.softmax([1.0, 2.0], t)


@pytest.mark.parametrize(
    "qs",
    [
        [],
        QUERIES * 2,
        [de.BoolQuery("b", "?", -1)],
        [de.ChoiceQuery("c", "?", ["a", "a"])],
        [de.ChoiceQuery("c", "?", ["a", "b"], 1.01)],
        [de.ScoreQuery("s", "?", "low", "low")],
    ],
)
def test_invalid_query(qs):
    with pytest.raises(ValueError):
        de.DecisionEngine(de.TelemetryPredicateBackend()).decide(batch(qs))


def test_calibration_and_confidence():
    assert de.softmax([10000, -10000]) == [1.0, 0.0]
    assert de.softmax([0, 2 * math.log(3)], 2) == pytest.approx([0.25, 0.75])
    assert de.confidence_metrics([0.5, 0.5]) == (1, 0)
    assert de.confidence_metrics([1, 0]) == (0, 1)
    backend = Mock(requires_image=True)
    backend.logits.return_value = [[0, 2], [2, 2, -20], [1, 1]]
    out = de.DecisionEngine(backend, temperature=2, min_confidence=0).decide(
        batch([de.BoolQuery("b", "ok", 0.8), *QUERIES[1:]])
    )
    assert out["b"].probability == pytest.approx(1 / (1 + math.exp(-1)))
    assert out["b"].value is False
    assert out["c"].abstain and out["c"].choice is None
    assert out["s"].abstain and out["s"].score == 0.5
    assert de.DecisionEngine(backend, temperature=10).decide(batch())["b"].reason == "low_confidence"
    assert not de.DecisionEngine(backend, temperature=0.5).decide(batch())["b"].abstain


@pytest.mark.parametrize(
    "rows",
    [
        [],
        [[1, 2]],
        [[0, 9], [1, 2], [1, 2]],
        [[0, 9], [1, 2, math.nan], [0, 9]],
        [[0, 9], [1, 2, 3], [1, math.inf]],
    ],
)
def test_invalid_model_output(rows):
    backend = Mock(requires_image=True)
    backend.logits.return_value = rows
    result = de.DecisionEngine(backend).decide(batch())
    assert all(d.abstain and d.reason == "backend_error" for d in result.values())


@pytest.mark.parametrize(
    "state",
    [
        None,
        {},
        {"ready": True},
        dict(SAFE, ready=False),
        dict(SAFE, blocked=True),
        dict(SAFE, blocked="false"),
        dict(SAFE, stale=True),
        dict(SAFE, moving=True),
        dict(SAFE, stale=0),
        dict(SAFE, camera_fresh=False),
        dict(SAFE, camera_age_ms=2000),
        dict(SAFE, frame_age_ms=math.nan),
        dict(SAFE, camera_age_ms=-1),
        dict(SAFE, motion_gate={"mode": "review_only"}),
        dict(SAFE, motion_gate={"arm_interlocks": {"left": ["limit"]}}),
        dict(SAFE, interlocks=["fault"]),
        dict(SAFE, motion_gate={"arm_interlocks": "bad"}),
        dict(SAFE, calibrated=False),
        dict(SAFE, motion_enabled=False),
    ],
)
def test_routing_fails_closed(state):
    backend = Mock(requires_image=True)
    router = de.RobotActionRouter(de.DecisionEngine(backend))
    out = router.route(batch(telemetry=state), robot="arm", tools={"lift_up": {}}, goal="lift")
    assert out.abstain and out.choice is None and out.escalate_to == "system2"
    backend.logits.assert_not_called()


@pytest.mark.parametrize(
    "state,jpeg",
    [
        (SAFE, None),
        (SAFE, b""),
        (dict(SAFE, stale=True), b"x"),
        (dict(SAFE, ready=False), b"x"),
        (dict(SAFE, blocked=True), b"x"),
    ],
)
def test_no_forward_on_gate(state, jpeg):
    backend = Mock(requires_image=True)
    out = de.DecisionEngine(backend).decide(batch(telemetry=state, jpeg=jpeg))
    assert all(d.abstain and d.escalate_to == "system2" and not d.confidence for d in out.values())
    backend.logits.assert_not_called()


@pytest.mark.parametrize("robot,name", [("arm", "lift_up"), ("rover", "forward")])
def test_router_intersection_and_escalation(robot, name):
    backend = Mock(requires_image=True)
    router = de.RobotActionRouter(de.DecisionEngine(backend))

    def route():
        return router.route(
            batch(), robot=robot, tools={name: {}, "reset": {}, "stop": {"enabled": False}}, goal="go"
        )

    backend.logits.return_value = [[10, 0]]
    assert route().choice == name
    assert backend.logits.call_args.args[0].queries[0].options == [name, "escalate"]
    backend.logits.return_value = [[0, 10]]
    assert route().reason == "model_escalation" and route().choice is None
    backend.logits.return_value = [[0, 0.1]]
    assert route().reason == "low_confidence"
    assert router.route(batch(), robot=robot, tools={"reset": {}}, goal="go").abstain


def test_recheck_age_after_scoring(monkeypatch):
    backend = Mock(requires_image=True)
    backend.logits.return_value = [[10, 0]]
    monkeypatch.setattr(de, "monotonic", iter([0, 0, 0.1, 0.1]).__next__)
    result = de.RobotActionRouter(de.DecisionEngine(backend)).route(
        batch(telemetry=dict(SAFE, camera_age_ms=1950)), robot="arm", tools={"lift_up": {}}, goal="go"
    )
    assert result.choice is None and result.reason == "stale"


@pytest.mark.parametrize(
    "url",
    [
        *(f"http://127.0.0.1:{port}" for port in [8080, 8100, 8120, 8140, 18135, 18139, 80, 8001]),
        "https://localhost:8000",
        "http://@localhost:1234",
        "http://127.1:1234",
        "http://localhost:8000/redirect",
        "http://example.org:1234/v1",
        "http://[::2]:1234",
        "http://localhost:1234?x",
        "http://localhost:1234#x",
        "http://127.0.0.1:8000\n",
    ],
)
def test_reject_unsafe_endpoints(url):
    with pytest.raises(ValueError):
        de.LocalLogprobsBackend(url)


@pytest.mark.parametrize("host,port", [("localhost", 11434), ("127.0.0.1", 8000), ("[::1]", 1234)])
def test_mock_local_server(monkeypatch, host, port):
    server = Mock()
    monkeypatch.setattr(de, "HTTPConnection", server)
    conn = server.return_value
    reply = conn.getresponse.return_value
    reply.status = 200

    def body(top):
        return json.dumps(
            {
                "choices": [
                    {
                        "logprobs": {
                            "content": [
                                {"top_logprobs": [{"token": k, "logprob": math.log(p)} for k, p in top.items()]}
                            ]
                        }
                    }
                ]
            }
        ).encode()

    reply.read.return_value = body({"A": 0.01, "B": 0.02, "C": 0.95, "D": 0.02})
    backend = de.LocalLogprobsBackend(f"http://{host}:{port}/v1/")
    engine = de.DecisionEngine(backend)
    request = batch([QUERIES[0], QUERIES[2]])
    result = engine.decide(request)
    server.assert_called_once_with("::1" if host == "[::1]" else "127.0.0.1", port, timeout=5.0)
    assert result["b"].probability == pytest.approx(0.97)
    assert result["s"].score == pytest.approx(0.04)
    conn.request.assert_called_once()
    method, path, payload, _ = conn.request.call_args.args
    assert (method, path) == ("POST", "/v1/chat/completions")
    data = json.loads(payload)
    assert data["logprobs"] and data["max_tokens"] == 1 and data["top_logprobs"] == 20
    assert payload.count("data:image/jpeg;") == 1
    reply.read.return_value = body({" A": 0.5, "B": 0.5})
    assert engine.decide(request)["b"].abstain
    reply.status = 302
    assert engine.decide(request)["b"].reason == "backend_error"
    assert server.call_count == 3 and conn.close.call_count == 3
    assert engine.decide(batch([de.BoolQuery(str(i), "?") for i in range(5)]))["0"].abstain
    assert server.call_count == 3


class Inputs(dict):
    def to(self, device):
        return self


def test_clip_one_encode_and_cache(monkeypatch):
    backend = de.ClipSinglePassBackend.__new__(de.ClipSinglePassBackend)
    backend.device = "cpu"
    backend._cache = OrderedDict()
    backend._lock = Lock()
    monkeypatch.setattr(de, "_rgb", lambda b: "rgb")
    backend.processor = Mock(
        side_effect=lambda **kw: (
            Inputs(input_ids=SimpleNamespace(shape=(7, 6))) if "text" in kw else Inputs(pixel_values="pixels")
        )
    )
    backend._torch = Mock(inference_mode=nullcontext)
    backend._torch.nn.functional.normalize.side_effect = lambda x: x
    backend.model = Mock()
    backend.model.get_text_features.return_value = [Mock() for _ in range(7)]

    class Image:
        def __matmul__(self, matrix):
            assert matrix is backend._torch.stack.return_value.T
            product = Mock()
            product.__mul__ = Mock(return_value=[SimpleNamespace(tolist=lambda: [0, 9, 0, 9, 0, 9, 0])])
            return product

    backend.model.get_image_features.return_value = Image()
    engine = de.DecisionEngine(backend)
    for count in [1, 2]:
        result = engine.decide(batch())
        assert result["b"].value and result["c"].choice == "blue" and result["s"].score < 0.001
        assert backend.model.get_image_features.call_count == count
        backend.model.get_text_features.assert_called_once()
        backend.model.generate.assert_not_called()


def test_vlm_reads_exact_logits_once(monkeypatch):
    backend = de.VlmLogitSinglePassBackend.__new__(de.VlmLogitSinglePassBackend)
    backend.device = "cpu"
    backend._smol = False
    backend._lock = Lock()
    monkeypatch.setattr(de, "_rgb", lambda b: "rgb")
    backend._torch = Mock(inference_mode=nullcontext)
    backend._torch.tensor.side_effect = lambda ids, **kw: ids
    backend.processor = Mock(
        return_value=Inputs(input_ids=SimpleNamespace(shape=(1, 8)), pixel_values="pixels")
    )
    backend.processor.apply_chat_template.side_effect = ["one", "one two", "one two three"]
    tok = backend.processor.tokenizer
    tok.encode.side_effect = lambda text, **kw: [ord(text)] if len(text) == 1 else [10, 11]
    tok.decode.side_effect = lambda ids: chr(ids[0])

    class Logits:
        def __getitem__(self, key):
            assert key == (0, slice(None), [65, 66, 67])
            return SimpleNamespace(tolist=lambda: [[0, 9, 99], [1, 2, 10], [9, 0, 99]])

    backend.model = Mock(return_value=SimpleNamespace(logits=Logits()))
    result = de.DecisionEngine(backend).decide(batch())
    assert result["b"].value and result["c"].choice == "green" and result["s"].score < 0.001
    backend.processor.assert_called_once()
    backend.model.assert_called_once()
    assert backend.model.call_args.kwargs["pixel_values"] == "pixels"
    assert backend.model.call_args.kwargs["logits_to_keep"] == [7, 9, 11]
    backend.model.generate.assert_not_called()
    tok.encode.side_effect = lambda text, **kw: [1, 2]
    assert de.DecisionEngine(backend).decide(batch())["b"].reason == "backend_error"
    backend.model.assert_called_once()


@pytest.mark.parametrize(
    "extra",
    [
        {"min_clearance_mm": -35, "clearance_mm": -42},
        {"min_clearance_mm": -35},
        {"motion_gate": {"ready": False}},
        {"motion_gate": {"stale": True}},
    ],
)
def test_nested_safety_and_clearance(extra):
    backend = Mock(requires_image=True)
    router = de.RobotActionRouter(de.DecisionEngine(backend))
    result = router.route(batch(telemetry={**SAFE, **extra}), robot="arm", tools={"lift_up": {}}, goal="lift")
    assert result.abstain and result.choice is None
    backend.logits.assert_not_called()


def test_recheck_tool_after_inference():
    tools = {"forward": {}}
    backend = Mock(requires_image=True)

    def score(_):
        tools.clear()
        return [[10, 0]]

    backend.logits.side_effect = score
    router = de.RobotActionRouter(de.DecisionEngine(backend))
    result = router.route(batch(), robot="rover", tools=tools, goal="advance")
    assert result.abstain and result.reason == "tool_unavailable"
