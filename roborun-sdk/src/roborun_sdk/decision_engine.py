"""Single-pass System-1 decision engine. Outputs are proposals for review only.

Use DecisionEngine(backend).decide(batch) for classification or RobotActionRouter
for a restricted action vocabulary. The caller owns frame acquisition, station
validation, interlocks and operator approval. This module has no controller client.
"""

from __future__ import annotations

import base64
import importlib
import io
import itertools
import json
import math
import operator
import re
from collections import OrderedDict
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from http.client import HTTPConnection, HTTPException
from threading import Lock
from time import monotonic
from typing import Any, Literal, Protocol


@dataclass(frozen=True)
class BoolQuery:
    id: str
    question: str
    threshold: float = 0.5


@dataclass(frozen=True)
class ChoiceQuery:
    id: str
    question: str
    options: list[str]
    min_confidence: float = 0.6


@dataclass(frozen=True)
class ScoreQuery:
    id: str
    question: str
    low_anchor: str
    high_anchor: str


Query = BoolQuery | ChoiceQuery | ScoreQuery


@dataclass(frozen=True)
class DecideBatch:
    queries: Sequence[Query]
    camera: str | None = None
    jpeg_bytes: bytes | None = None
    telemetry: Mapping[str, Any] | None = None
    instruction: str = ""


@dataclass(frozen=True, kw_only=True)
class Decision:
    confidence: float
    abstain: bool
    escalate_to: Literal["system2"] | None
    reason: str | None


@dataclass(frozen=True, kw_only=True)
class BoolDecision(Decision):
    value: bool | None
    probability: float | None


@dataclass(frozen=True, kw_only=True)
class ChoiceDecision(Decision):
    choice: str | None
    probabilities: dict[str, float]


@dataclass(frozen=True, kw_only=True)
class ScoreDecision(Decision):
    score: float | None


Result = BoolDecision | ChoiceDecision | ScoreDecision


class Backend(Protocol):
    requires_image: bool

    def logits(self, batch: DecideBatch) -> Sequence[Sequence[float] | None]:
        """One row per query in option order, or None for unknown evidence."""
        ...


def _number(x: Any) -> bool:
    return (type(x) is int and x.bit_length() < 1024) or (type(x) is float and math.isfinite(x))


def _unit(x: float) -> bool:
    return _number(x) and 0 <= x <= 1


def _text(x: Any) -> bool:
    return isinstance(x, str) and bool(x.strip()) and len(x) <= 512


def _options(q: Query) -> Sequence[str]:
    if isinstance(q, BoolQuery):
        return ("no", "yes")
    if isinstance(q, ScoreQuery):
        return (q.low_anchor, q.high_anchor)
    return q.options


def _validate(batch: DecideBatch) -> None:
    if not 1 <= len(batch.queries) <= 32:
        raise ValueError("Expected 1 to 32 queries")
    if not isinstance(batch.instruction, str) or len(batch.instruction) > 2048:
        raise ValueError("Invalid instruction")
    seen = set()
    for q in batch.queries:
        if not isinstance(q, (BoolQuery, ChoiceQuery, ScoreQuery)):
            raise TypeError("Unsupported query")
        if not _text(q.id) or q.id in seen or not _text(q.question):
            raise ValueError("Expected unique ids and nonempty questions")
        seen.add(q.id)
        opts = _options(q)
        if (
            not isinstance(opts, (list, tuple))
            or not 2 <= len(opts) <= 20
            or not all(map(_text, opts))
            or len(set(opts)) != len(opts)
        ):
            raise ValueError("Expected 2 to 20 distinct options")
        if isinstance(q, BoolQuery) and not _unit(q.threshold):
            raise ValueError("Invalid threshold")
        if isinstance(q, ChoiceQuery) and not _unit(q.min_confidence):
            raise ValueError("Invalid confidence floor")


def softmax(logits: Sequence[float], temperature: float = 1.0) -> list[float]:
    """Temperature-scale finite logits without exponentiating the maximum."""
    if not _number(temperature) or temperature <= 0:
        raise ValueError("Expected positive finite temperature")
    if len(logits) < 2 or not all(map(_number, logits)):
        raise ValueError("Invalid logits")
    peak = max(logits)
    weights = [math.exp((x - peak) / temperature) for x in logits]
    total = math.fsum(weights)
    return [w / total for w in weights]


def confidence_metrics(probabilities: Sequence[float]) -> tuple[float, float]:
    """Return normalized Shannon entropy and top-two probability margin."""
    if (
        len(probabilities) < 2
        or not all(map(_unit, probabilities))
        or not math.isclose(math.fsum(probabilities), 1.0)
    ):
        raise ValueError("Invalid distribution")
    a, b = sorted(probabilities, reverse=True)[:2]
    entropy = -math.fsum(p * math.log(p) for p in probabilities if p)
    return min(1.0, entropy / math.log(len(probabilities))), a - b


def _gate(batch: DecideBatch, image: bool, routing: bool = False, elapsed_ms: float = 0) -> str | None:
    if batch.telemetry is not None and not isinstance(batch.telemetry, Mapping):
        return "invalid_telemetry"
    t = batch.telemetry or {}
    if routing and not all(k in t for k in ("ready", "blocked", "stale")):
        return "missing_safety_state"
    if t.get("blocked", False) is not False or t.get("ready", True) is not True:
        return "telemetry_blocked"
    if (
        t.get("stale", False) is not False
        or t.get("camera_fresh", True) is not True
        or t.get("camera_stale", False) is not False
        or t.get("image_stale", False) is not False
    ):
        return "stale"
    for key in ("camera_age_ms", "frame_age_ms"):
        if key not in t:
            continue
        age = t[key]
        if not _number(age) or age < 0 or age + elapsed_ms >= 2000:
            return "stale"
    gate = t.get("motion_gate", {})
    if not isinstance(gate, Mapping):
        return "invalid_telemetry"
    for state in (t, gate):
        if (
            state.get("moving", False) is not False
            or state.get("fault")
            or state.get("ready", True) is not True
            or state.get("stale", False) is not False
        ):
            return "interlocked"
        if "min_clearance_mm" in state:
            clearance = state.get("clearance_mm")
            limit = state["min_clearance_mm"]
            if not _number(clearance) or not _number(limit) or clearance < limit:
                return "clearance"
        arms = state.get("arm_interlocks", {})
        if (
            not isinstance(arms, Mapping)
            or any(arms.values())
            or state.get("interlocks")
            or state.get("global_interlocks")
            or state.get("blocked", False) is not False
            or (
                routing
                and (
                    state.get("mode") == "review_only"
                    or state.get("motion_enabled", True) is not True
                    or state.get("calibrated", True) is not True
                    or state.get("monitor_ready", True) is not True
                )
            )
        ):
            return "interlocked"
    if routing and elapsed_ms >= 2000:
        return "stale"
    if image and (not isinstance(batch.jpeg_bytes, bytes) or not batch.jpeg_bytes):
        return "missing_image"
    return None


def _decision(q: Query, p: list[float], confidence: float, reason: str | None) -> Result:
    common = {
        "confidence": confidence,
        "abstain": reason is not None,
        "escalate_to": "system2" if reason else None,
        "reason": reason,
    }
    if isinstance(q, BoolQuery):
        return BoolDecision(
            value=None if reason else p[1] >= q.threshold, probability=p[1] if p else None, **common
        )
    if isinstance(q, ScoreQuery):
        return ScoreDecision(score=p[1] if p else None, **common)
    return ChoiceDecision(
        choice=None if reason else q.options[p.index(max(p))], probabilities=dict(zip(q.options, p)), **common
    )


class DecisionEngine:
    """Score a batch once. Unknown, missing and ambiguous inputs escalate."""

    def __init__(self, backend: Backend, *, temperature: float = 1.0, min_confidence: float = 0.6):
        if not _number(temperature) or temperature <= 0 or not _unit(min_confidence):
            raise ValueError("Invalid calibration")
        self.backend = backend
        self.temperature = temperature
        self.min_confidence = min_confidence

    def decide(self, batch: DecideBatch) -> dict[str, Result]:
        _validate(batch)
        reason = _gate(batch, self.backend.requires_image)
        if reason:
            return {q.id: _decision(q, [], 0, reason) for q in batch.queries}
        started = monotonic()
        try:
            rows = self.backend.logits(batch)
            reason = _gate(batch, self.backend.requires_image, elapsed_ms=(monotonic() - started) * 1000)
            if reason:
                return {q.id: _decision(q, [], 0, reason) for q in batch.queries}
            if len(rows) != len(batch.queries):
                raise ValueError("Unexpected batch length")
            return {q.id: self._evaluate(q, row) for q, row in zip(batch.queries, rows)}
        except (
            OSError,
            HTTPException,
            ImportError,
            RuntimeError,
            ValueError,
            TypeError,
            KeyError,
            IndexError,
            OverflowError,
        ):
            return {q.id: _decision(q, [], 0, "backend_error") for q in batch.queries}

    def _evaluate(self, q: Query, row: Sequence[float] | None) -> Result:
        if row is None:
            return _decision(q, [], 0, "unknown_evidence")
        if len(row) != len(_options(q)):
            raise ValueError("Unexpected option count")
        p = softmax(row, self.temperature)
        entropy, margin = confidence_metrics(p)
        confidence = (1 - entropy + margin) / 2
        minimum = q.min_confidence if isinstance(q, ChoiceQuery) else self.min_confidence
        reason = "low_confidence" if confidence < minimum or margin == 0 else None
        return _decision(q, p, confidence, reason)


_OPERATORS = {
    "<": operator.lt,
    "<=": operator.le,
    ">": operator.gt,
    ">=": operator.ge,
    "==": operator.eq,
    "!=": operator.ne,
}


class TelemetryPredicateBackend:
    """Read a field, a numeric comparison or a categorical field from telemetry.

    Examples include ready, camera_fresh, clearance_mm >= 15 and speed < 0.2.
    Numeric score anchors specify endpoints for linear interpolation.
    """

    requires_image = False

    def logits(self, batch: DecideBatch) -> list[list[float] | None]:
        return [self._row(q, batch.telemetry or {}) for q in batch.queries]

    @staticmethod
    def _row(q: Query, t: Mapping[str, Any]) -> list[float] | None:
        key = q.question.strip()
        value = t.get(key)
        if isinstance(q, BoolQuery):
            match = re.fullmatch(r"(\w+)\s*(<=|>=|==|!=|<|>)\s*(-?\d+(?:\.\d+)?)", key)
            if match:
                field, op, limit = match.groups()
                value = t.get(field)
                if not _number(value) or not _number(float(limit)):
                    return None
                value = _OPERATORS[op](value, float(limit))
            if type(value) is bool:
                return [-1000.0, 0.0] if value else [0.0, -1000.0]
        elif isinstance(q, ChoiceQuery):
            if isinstance(value, str) and value in q.options:
                return [0.0 if option == value else -1000.0 for option in q.options]
        elif _number(value):
            try:
                lo, hi = float(q.low_anchor), float(q.high_anchor)
            except ValueError:
                return None
            if lo != hi and _number(lo) and _number(hi):
                fraction = min(1.0, max(0.0, (value - lo) / (hi - lo)))
                return [math.log(x) if x else -1000.0 for x in (1 - fraction, fraction)]
        return None


_ACTIONS = {
    "arm": ("lift_up", "lower", "move_left", "move_right", "open_gripper", "close_gripper", "hold_stop"),
    "rover": ("forward", "turn_left", "turn_right", "stop"),
}


class RobotActionRouter:
    """Intersect primitive names with station-approved tools. Never supply parameters."""

    def __init__(self, engine: DecisionEngine):
        self.engine = engine

    def route(
        self,
        batch: DecideBatch,
        *,
        robot: Literal["arm", "rover"],
        tools: Mapping[str, Mapping[str, Any]],
        goal: str,
        min_confidence: float = 0.6,
    ) -> ChoiceDecision:
        start = monotonic()
        reason = _gate(batch, True, routing=True)
        options = [
            name
            for name in _ACTIONS.get(robot, ())
            if name in tools and isinstance(tools[name], Mapping) and tools[name].get("enabled", True) is True
        ]
        if reason or not options or not _text(goal):
            return ChoiceDecision(
                choice=None,
                probabilities={},
                confidence=0.0,
                abstain=True,
                escalate_to="system2",
                reason=reason or "missing_tools_or_goal",
            )
        query = ChoiceQuery("action", goal, options + ["escalate"], min_confidence)
        request = DecideBatch([query], batch.camera, batch.jpeg_bytes, batch.telemetry, batch.instruction)
        result = self.engine.decide(request)["action"]
        assert isinstance(result, ChoiceDecision)
        reason = _gate(batch, True, routing=True, elapsed_ms=(monotonic() - start) * 1000)
        if result.choice in options:
            schema = tools.get(result.choice)
            if not isinstance(schema, Mapping) or schema.get("enabled", True) is not True:
                reason = "tool_unavailable"
        if reason or result.choice == "escalate":
            return ChoiceDecision(
                choice=None,
                probabilities=result.probabilities,
                confidence=result.confidence,
                abstain=True,
                escalate_to="system2",
                reason=reason or "model_escalation",
            )
        return result


def _rgb(batch: DecideBatch) -> Any:
    from PIL import Image

    with Image.open(io.BytesIO(batch.jpeg_bytes), formats=["JPEG"]) as image:
        if image.width * image.height > 16_000_000:
            raise ValueError("Image too large")
        return image.convert("RGB")


class ClipSinglePassBackend:
    """One image projection and one similarity matrix per batch, with a bounded text cache."""

    requires_image = True

    def __init__(
        self,
        model_name: str = "openai/clip-vit-base-patch32",
        *,
        device: str = "cpu",
        local_files_only: bool = True,
    ):
        self._torch = importlib.import_module("torch")
        transformers = importlib.import_module("transformers")
        self.device = device
        self.processor = transformers.CLIPProcessor.from_pretrained(
            model_name, local_files_only=local_files_only
        )
        self.model = (
            transformers.CLIPModel.from_pretrained(
                model_name, attn_implementation="eager", local_files_only=local_files_only
            )
            .to(device)
            .eval()
        )
        self._cache: OrderedDict[str, Any] = OrderedDict()
        self._lock = Lock()

    def logits(self, batch: DecideBatch) -> list[list[float]]:
        prompts = [f"{batch.instruction} {q.question} {o}".strip() for q in batch.queries for o in _options(q)]
        with self._lock, self._torch.inference_mode():
            missing = [s for s in dict.fromkeys(prompts) if s not in self._cache]
            if missing:
                inputs = self.processor(text=missing, padding=True, truncation=False, return_tensors="pt").to(
                    self.device
                )
                if inputs["input_ids"].shape[1] > 77:
                    raise ValueError("Option exceeds model context")
                features = self.model.get_text_features(**inputs)
                vectors = self._torch.nn.functional.normalize(getattr(features, "pooler_output", features))
                for s, vector in zip(missing, vectors):
                    self._cache[s] = vector.clone()
            text = self._torch.stack([self._cache[s] for s in prompts])
            for s in prompts:
                self._cache.move_to_end(s)
            while len(self._cache) > 640:
                self._cache.popitem(last=False)
            pixels = self.processor(images=_rgb(batch), return_tensors="pt").to(self.device)
            features = self.model.get_image_features(**pixels)
            image = self._torch.nn.functional.normalize(getattr(features, "pooler_output", features))
            scores = ((image @ text.T) * self.model.logit_scale.exp())[0].tolist()
        values = iter(scores)
        return [[next(values) for _ in _options(q)] for q in batch.queries]


def _prompt(q: Query) -> str:
    labels = "\n".join(f"{chr(65 + i)}. {opt}" for i, opt in enumerate(_options(q)))
    return f"{q.question}\n{labels}\nReply with just the option letter."


class VlmLogitSinglePassBackend:
    """Pack causal question turns behind one image and read each answer position.

    Each option maps to a verified single-token letter. No answer is fed back.
    Later positions see prior questions, so keep the query order stable.
    """

    requires_image = True

    def __init__(
        self,
        model_name: str = "HuggingFaceTB/SmolVLM2-500M-Video-Instruct",
        *,
        device: str = "cpu",
        local_files_only: bool = True,
    ):
        self._torch = importlib.import_module("torch")
        transformers = importlib.import_module("transformers")
        self.device = device
        self.processor = transformers.AutoProcessor.from_pretrained(
            model_name, local_files_only=local_files_only
        )
        self.model = (
            transformers.AutoModelForImageTextToText.from_pretrained(
                model_name,
                attn_implementation="eager",
                local_files_only=local_files_only,
                dtype=self._torch.float16 if device.startswith("cuda") else self._torch.float32,
            )
            .to(device)
            .eval()
        )
        self._smol = self.model.config.model_type == "smolvlm"
        self._lock = Lock()

    def _tokens(self, n: int) -> list[int]:
        tok = self.processor.tokenizer
        labels = []
        for i in range(n):
            letter = (" " if self._smol else "") + chr(65 + i)
            ids = tok.encode(letter, add_special_tokens=False)
            if len(ids) != 1 or tok.decode(ids) != letter or ids[0] in labels:
                raise ValueError("Ambiguous option token")
            labels.append(ids[0])
        return labels

    def logits(self, batch: DecideBatch) -> list[list[float]]:
        labels = self._tokens(max(len(_options(q)) for q in batch.queries))
        messages = []
        previous = ""
        positions = []
        with self._lock, self._torch.inference_mode():
            for i, q in enumerate(batch.queries):
                content = [{"type": "text", "text": _prompt(q)}]
                if not i:
                    content[0]["text"] = batch.instruction + "\n" + content[0]["text"]
                    content.insert(0, {"type": "image"})
                messages.append({"role": "user", "content": content})
                prompt = self.processor.apply_chat_template(
                    messages, tokenize=False, add_generation_prompt=True
                )
                if not i:
                    image = _rgb(batch)
                    if self._smol:
                        self.processor.image_processor.do_image_splitting = False
                        self.processor.image_processor.size = {"longest_edge": 512}
                    inputs = self.processor(text=prompt, images=[image], return_tensors="pt")
                    length = inputs["input_ids"].shape[1]
                else:
                    if not prompt.startswith(previous):
                        raise ValueError("Incompatible chat template")
                    ids = self.processor.tokenizer.encode(prompt[len(previous) :], add_special_tokens=False)
                    extra = self._torch.tensor([ids])
                    inputs["input_ids"] = self._torch.cat([inputs["input_ids"], extra], dim=1)
                    inputs["attention_mask"] = self._torch.ones_like(inputs["input_ids"])
                    length += len(ids)
                if length > 4096:
                    raise ValueError("Batch exceeds the local context budget")
                positions.append(length - 1)
                previous = prompt
                messages.append({"role": "assistant", "content": [{"type": "text", "text": ""}]})
            inputs = inputs.to(self.device)
            keep = self._torch.tensor(positions, device=self.device)
            output = self.model(**inputs, use_cache=False, logits_to_keep=keep)
            rows = output.logits[0, :, labels].tolist()
        if len(rows) != len(batch.queries):
            raise ValueError("Unexpected answer positions")
        return [row[: len(_options(q))] for q, row in zip(batch.queries, rows)]


class LocalLogprobsBackend:
    """One local chat completion with a single token for each joint answer.

    At most 20 joint alternatives fit in a top-20 response. Missing alternatives
    or oversized products abstain instead of assigning an unseen token zero mass.
    """

    requires_image = True

    def __init__(
        self, base_url: str = "http://127.0.0.1:11434/v1", *, model: str = "local", timeout: float = 5.0
    ):
        match = re.fullmatch(r"http://(localhost|127\.0\.0\.1|\[::1\]):(11434|8000|1234)(?:/v1)?/?", base_url)
        if not match or not _number(timeout) or timeout <= 0:
            raise ValueError("Expected an approved loopback URL and positive timeout")
        self._host = "::1" if match[1] == "[::1]" else "127.0.0.1"
        self._port = int(match[2])
        self.model = model
        self.timeout = timeout

    def logits(self, batch: DecideBatch) -> list[list[float] | None]:
        options = [_options(q) for q in batch.queries]
        if math.prod(map(len, options)) > 20:
            return [None] * len(options)
        combinations = list(itertools.product(*options))
        labels = [chr(65 + i) for i in range(len(combinations))]
        prompt = "\n".join(
            [
                batch.instruction,
                "Answer all questions in order with one joint option letter.",
                *[q.question for q in batch.queries],
                *[f"{k}. {json.dumps(v)}" for k, v in zip(labels, combinations)],
            ]
        )
        data = base64.b64encode(batch.jpeg_bytes or b"").decode("ascii")
        content = [
            {"type": "text", "text": prompt},
            {"type": "image_url", "image_url": {"url": "data:image/jpeg;base64," + data}},
        ]
        body = {
            "model": self.model,
            "messages": [{"role": "user", "content": content}],
            "max_tokens": 1,
            "logprobs": True,
            "top_logprobs": 20,
            "temperature": 1,
            "stream": False,
        }
        # A numeric host and a fixed path avoid proxies, name resolution and redirects.
        conn = HTTPConnection(self._host, self._port, timeout=self.timeout)
        try:
            conn.request("POST", "/v1/chat/completions", json.dumps(body), {"Content-Type": "application/json"})
            response = conn.getresponse()
            if response.status != 200:
                raise RuntimeError("Model unavailable")
            top = json.loads(response.read(1 << 20))["choices"][0]["logprobs"]["content"][0]["top_logprobs"]
        finally:
            conn.close()
        logs = {item["token"]: item["logprob"] for item in top}
        if len(logs) != len(top) or any(k not in logs or not _number(logs[k]) or logs[k] > 0 for k in labels):
            return [None] * len(options)
        rows = []
        for i, opts in enumerate(options):
            row = []
            for option in opts:
                subset = [logs[k] for k, combo in zip(labels, combinations) if combo[i] == option]
                peak = max(subset)
                row.append(peak + math.log(math.fsum(math.exp(x - peak) for x in subset)))
            rows.append(row)
        return rows
