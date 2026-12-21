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
    assert not re.search(r"f-?al|mini-?max|dream-?lab|S-?ol|H-?3|\bAgent-?ic\b", src.read_text())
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


@pytest.mark.parametrize(
    "style,temp,minimum",
    [
        ("unknown", 1, 0.6),
        ("ensemble", 0, 0.5),
        ("letters", math.inf, 0.5),
        ("compact", 1, math.nan),
        ("words", 1, 1.01),
    ],
)
def test_invalid_calibration_presets(style, temp, minimum):
    with pytest.raises(ValueError):
        de.CalibrationPreset(style, temp, minimum)


def test_preset_compatibility_without_model_load(monkeypatch):
    loader = Mock(side_effect=AssertionError("incompatible model should never load"))
    monkeypatch.setattr(de.importlib, "import_module", loader)
    with pytest.raises(ValueError):
        de.ClipSinglePassBackend(preset=de.VLM_ROBOT_PRESET)
    with pytest.raises(ValueError):
        de.VlmLogitSinglePassBackend(preset=de.CLIP_ROBOT_PRESET)
    loader.assert_not_called()


def test_calibrated_floor_cannot_be_relaxed_by_query_or_engine():
    backend = Mock(requires_image=True, preset=de.CalibrationPreset("ensemble", 2, 0.8))
    backend.logits.return_value = [[0.0, 4.0], [0.0, 4.0]]
    request = batch([de.ChoiceQuery("c", "?", ["left", "right"], 0), de.BoolQuery("b", "?")])
    out = de.DecisionEngine(backend, min_confidence=0).decide(request)
    assert out["b"].probability == pytest.approx(de.softmax([0.0, 4.0], 2)[1])
    assert all(d.abstain and d.escalate_to == "system2" for d in out.values())


@pytest.mark.parametrize("preset", [de.CLIP_ROBOT_PRESET, de.VLM_ROBOT_PRESET])
@pytest.mark.parametrize("robot", ["arm", "rover"])
def test_fitted_view_rejects_unseen_or_changed_prompts_and_unsafe_routes(preset, robot):
    backend = Mock(requires_image=True, preset=preset)
    engine = de.DecisionEngine(backend)
    qs = de.robot_review_queries(robot)
    forward = de.DecideBatch(qs, jpeg_bytes=b"jpeg")
    assert preset._profile(forward)
    qs[0].options.reverse()
    assert not preset._profile(forward)
    fresh = de.robot_review_queries(robot)
    assert fresh[0].options != qs[0].options
    for request in (forward, de.DecideBatch(fresh[::-1], jpeg_bytes=b"jpeg"), batch(fresh)):
        out = engine.decide(request)
        assert all(d.reason == "outside_calibration" and d.abstain for d in out.values())
    result = de.RobotActionRouter(engine).route(
        batch(), robot=robot, tools={"forward": {}, "lift_up": {}}, goal="move"
    )
    assert result.choice is None and result.abstain
    backend.logits.assert_not_called()


@pytest.mark.parametrize("preset", [de.CLIP_ROBOT_PRESET, de.VLM_ROBOT_PRESET])
def test_fitted_bias_and_disabled_queries(preset):
    backend = Mock(requires_image=True, preset=preset)
    request = de.DecideBatch(de.robot_review_queries("rover"), jpeg_bytes=b"frame")
    fit = preset._profile(request)
    backend.logits.return_value = [list(fit.adjustments[0].bias), [0, 0, 100, 0], [0, 100]]
    out = de.DecisionEngine(backend).decide(request)
    assert out["color"].abstain and out["color"].confidence == pytest.approx(0)
    assert out["color"].choice is None
    for name in ("direction", "close"):
        assert out[name].confidence > 0.99
        assert out[name].reason == "insufficient_calibration" and out[name].escalate_to == "system2"
    for index, option in enumerate(request.queries[0].options):
        row = list(fit.adjustments[0].bias)
        row[index] += 10
        backend.logits.return_value[0] = row
        assert de.DecisionEngine(backend).decide(request)["color"].choice == option


def test_out_of_view_abstains_before_encoding(monkeypatch):
    backend = de.ClipSinglePassBackend.__new__(de.ClipSinglePassBackend)
    backend.preset = de.CLIP_ROBOT_PRESET
    request = de.DecideBatch(de.robot_review_queries("arm"), jpeg_bytes=b"frame")
    image = Mock()
    image.resize.return_value.tobytes.return_value = bytes(27)
    monkeypatch.setattr(de, "_rgb", lambda b: image)
    out = de.DecisionEngine(backend).decide(request)
    assert all(d.abstain and d.reason == "outside_calibration" for d in out.values())
    image.resize.return_value.tobytes.return_value = bytes(backend.preset._profile(request).scene.rgb)
    monkeypatch.setattr(de, "_variation", lambda im: [0.0] * 6)
    assert de._vision_image(request, backend.preset) is image
    monkeypatch.setattr(de, "_variation", lambda im: [0.0, 0.0, 0.0, 0.0, 0.0, 100.0])
    assert all(d.reason == "outside_calibration" for d in de.DecisionEngine(backend).decide(request).values())


def test_clip_ensemble_normalizes_pools_and_caches(monkeypatch):
    backend = de.ClipSinglePassBackend.__new__(de.ClipSinglePassBackend)
    backend.preset = de.CalibrationPreset("ensemble", 1, 0.6)
    backend._cache = OrderedDict()
    backend._lock = Lock()
    backend.device = "cpu"
    backend.model = Mock()
    backend.processor = Mock(
        side_effect=lambda **kw: (
            Inputs(input_ids=SimpleNamespace(shape=(8, 12))) if "text" in kw else Inputs(pixel_values="pixels")
        )
    )
    monkeypatch.setattr(de, "_rgb", lambda b: "frame")
    backend._torch = Mock(inference_mode=nullcontext)
    features = SimpleNamespace(pooler_output="features")
    backend.model.get_text_features.return_value = features
    vectors = Mock()
    pooled = vectors.reshape.return_value.mean.return_value
    backend.model.get_image_features.return_value = SimpleNamespace(pooler_output="image")

    class Image:
        def __matmul__(self, matrix):
            product = Mock()
            product.__mul__ = Mock(return_value=[SimpleNamespace(tolist=lambda: [0, 9])])
            return product

    normalize = backend._torch.nn.functional.normalize
    normalize.side_effect = [vectors, [Mock(), Mock()], Image(), Image()]
    for _ in range(2):
        assert backend.logits(batch(QUERIES[:1])) == [[0, 9]]
    assert normalize.call_args_list[0].args == ("features",)
    assert normalize.call_args_list[1].args == (pooled,)
    vectors.reshape.assert_called_once_with(2, 4, -1)
    vectors.reshape.return_value.mean.assert_called_once_with(dim=1)
    prompts = backend.processor.call_args_list[0].kwargs["text"]
    assert len(set(prompts)) == 8 and all("Inspect" in s for s in prompts)
    backend.model.get_text_features.assert_called_once()
    assert backend.model.get_image_features.call_count == 2 and len(backend._cache) == 2
    backend.model.generate.assert_not_called()


def test_vlm_compact_maps_yes_no_and_single_words_and_preserves_order():
    backend = de.VlmLogitSinglePassBackend.__new__(de.VlmLogitSinglePassBackend)
    backend.preset = de.VLM_ROBOT_PRESET
    backend._smol = True
    tokens = [" No", " Yes", " Green", " Orange", " Empty", " A", " B", " C", " D"]
    tok = Mock()
    tok.encode.side_effect = lambda s, **kw: [tokens.index(s)] if s in tokens else [99, 100]
    tok.decode.side_effect = lambda ids: tokens[ids[0]]
    backend.processor = SimpleNamespace(tokenizer=tok)
    color, direction, close = de.robot_review_queries("rover")
    assert backend._format(close)[1] == [0, 1]
    assert backend._format(color)[1] == [2, 3, 4]
    assert backend._format(direction)[1] == [5, 6, 7, 8]
    color.options[:] = ["green cube", "green ball", "orange cube"]
    assert backend._format(color)[1] == [5, 6, 7]


def test_smol_cpu_uses_fp32_fit_and_explicit_offline_loading(monkeypatch):
    torch = Mock()
    transformers = Mock()
    model = (
        transformers.AutoModelForImageTextToText.from_pretrained.return_value.to.return_value.eval.return_value
    )
    model.config.model_type = "smolvlm"
    deps = {"torch": torch, "transformers": transformers}
    monkeypatch.setattr(de.importlib, "import_module", deps.__getitem__)
    backend = de.VlmLogitSinglePassBackend(preset=de.VLM_ROBOT_PRESET, device="cpu")
    assert backend.preset is de.VLM_CPU_ROBOT_PRESET
    assert de.DecisionEngine(backend).temperature == de.VLM_CPU_ROBOT_PRESET.temperature
    call = transformers.AutoModelForImageTextToText.from_pretrained.call_args
    assert call.kwargs["local_files_only"] is True and call.kwargs["dtype"] is torch.float32
    assert call.args[0] == "HuggingFaceTB/SmolVLM2-500M-Video-Instruct"
    with pytest.raises(ValueError):
        de.VlmLogitSinglePassBackend(preset=de.VLM_CPU_ROBOT_PRESET, device="cuda")
    assert de.VlmLogitSinglePassBackend(device="cuda", preset=de.VLM_ROBOT_PRESET).preset is de.VLM_ROBOT_PRESET
    assert de.VlmLogitSinglePassBackend().preset is None


def test_mixed_option_logit_rows_share_one_forward(monkeypatch):
    backend = de.VlmLogitSinglePassBackend.__new__(de.VlmLogitSinglePassBackend)
    backend.preset = de.CalibrationPreset("letters", 1, 0.6)
    backend.device = "cpu"
    backend._smol = True
    backend._lock = Lock()
    monkeypatch.setattr(de, "_rgb", lambda b: "rgb")
    backend._torch = Mock(inference_mode=nullcontext)
    backend._torch.tensor.side_effect = lambda ids, **kw: ids
    backend.processor = Mock(
        return_value=Inputs(input_ids=SimpleNamespace(shape=(1, 4)), pixel_values="pixels")
    )
    backend.processor.apply_chat_template.side_effect = ["turn1", "turn1 next"]
    labels = [" No", " Yes", " A", " B", " C"]
    tok = backend.processor.tokenizer
    tok.encode.side_effect = lambda s, **kw: [labels.index(s)] if s in labels else [30, 31]
    tok.decode.side_effect = lambda ids: labels[ids[0]]

    class Output:
        def __getitem__(self, key):
            assert key == (0, slice(None), [0, 1, 2, 3, 4])
            return SimpleNamespace(tolist=lambda: [[1, 8, 99, 99, 99], [99, 99, 3, 4, 5]])

    backend.model = Mock(return_value=SimpleNamespace(logits=Output()))
    assert backend.logits(batch(QUERIES[:2])) == [[1, 8], [3, 4, 5]]
    backend.model.assert_called_once()
    backend.model.generate.assert_not_called()
    assert backend.model.call_args.kwargs["logits_to_keep"] == [3, 5]
