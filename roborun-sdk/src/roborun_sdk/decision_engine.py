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


@dataclass(frozen=True)
class _Scene:
    questions: tuple[tuple[str, tuple[str, ...] | None], ...]
    rgb: tuple[int, ...]
    radius: float
    max_variation: tuple[int, ...]


@dataclass(frozen=True)
class _Adjustment:
    bias: tuple[float, ...]
    enabled: bool


@dataclass(frozen=True)
class _Profile:
    scene: _Scene
    adjustments: tuple[_Adjustment, ...]


@dataclass(frozen=True)
class CalibrationPreset:
    """Opt-in visual scoring parameters for a particular prompt format.

    The supplied presets are limited to robot_review_queries batches and
    matching simulator camera views. Use a separate fit for other domains.
    """

    style: Literal["ensemble", "letters", "words", "compact"]
    temperature: float
    min_confidence: float
    profiles: tuple[_Profile, ...] = ()

    def __post_init__(self) -> None:
        if self.style not in ("ensemble", "letters", "words", "compact"):
            raise ValueError("Unknown prompt style")
        if not _number(self.temperature) or self.temperature <= 0 or not _unit(self.min_confidence):
            raise ValueError("Invalid preset")

    def _profile(self, batch: DecideBatch) -> _Profile | None:
        if batch.instruction or any(isinstance(q, ScoreQuery) for q in batch.queries):
            return None
        signature = tuple(
            (q.question, tuple(q.options) if isinstance(q, ChoiceQuery) else None) for q in batch.queries
        )
        return next((p for p in self.profiles if p.scene.questions == signature), None)


# MuJoCo EGL calibration, eight frames per view. Each RGB centroid describes
# a 3 x 3 thumbnail. Biases are equal-class means of centered option logits.
# Disabled rows lack class support or leave-one-out accuracy of at least 75%.
_ARM_SCENE = _Scene(
    questions=(
        ("Is a red cube visible on the table?", ("red cube on the table", "bare tabletop")),
        ("Is there a tall yellow obstacle in the workspace?", None),
        ("How high is the gripper above the table?", ("raised high", "lowered halfway", "near the table")),
        ("How far apart are the gripper fingers?", ("wide open", "nearly closed")),
    ),
    rgb=(
        (3, 8, 18, 6, 14, 29, 0, 1, 4)
        + (69, 76, 82, 64, 66, 60, 48, 50, 48)
        + (177, 182, 170, 130, 129, 118, 95, 93, 86)
    ),
    radius=34,
    max_variation=(13, 15, 15, 17, 18, 19),
)

_ROVER_SCENE = _Scene(
    questions=(
        ("What color is the block on the floor?", ("green block", "orange block", "empty floor")),
        ("Where is the block in the camera view?", ("left side", "center ahead", "right side", "empty floor")),
        ("Is there a large obstacle very close to the camera?", None),
    ),
    rgb=(
        (89, 90, 90, 110, 111, 111, 91, 91, 91)
        + (55, 50, 40, 59, 54, 43, 55, 52, 40)
        + (62, 54, 43, 65, 54, 43, 64, 54, 44)
    ),
    radius=37,
    max_variation=(6, 4, 4, 10, 10, 9),
)

CLIP_ROBOT_PRESET = CalibrationPreset(
    style="ensemble",
    temperature=0.60650689,
    min_confidence=0.6,
    profiles=(
        _Profile(
            _ARM_SCENE,
            (
                _Adjustment((-0.51263285, 0.51263285), True),
                _Adjustment((-0.302809, 0.302809), True),
                _Adjustment((0.28193467, -0.4731659, 0.19123123), False),
                _Adjustment((-0.23851812, 0.23851812), False),
            ),
        ),
        _Profile(
            _ROVER_SCENE,
            (
                _Adjustment((0.56651921, -0.23812273, -0.32839648), True),
                _Adjustment((0.29572946, -0.46541637, 0.17449027, -0.00480336), False),
                _Adjustment((0.0, 0.0), False),
            ),
        ),
    ),
)

VLM_ROBOT_PRESET = CalibrationPreset(
    style="compact",
    temperature=0.25731695,
    min_confidence=0.6,
    profiles=(
        _Profile(
            _ARM_SCENE,
            (
                _Adjustment((1.13574219, -1.13574219), True),
                _Adjustment((-0.42382812, 0.42382812), True),
                _Adjustment((1.12760417, 0.81423611, -1.94184028), False),
                _Adjustment((-1.01171875, 1.01171875), False),
            ),
        ),
        _Profile(
            _ROVER_SCENE,
            (
                _Adjustment((2.73813657, -0.9458912, -1.79224537), True),
                _Adjustment((1.03100586, 0.86108398, -0.7668457, -1.12524414), False),
                _Adjustment((0.0, 0.0), False),
            ),
        ),
    ),
)


# The FP32 CPU path has different option priors from the FP16 accelerator.
VLM_CPU_ROBOT_PRESET = CalibrationPreset(
    style="compact",
    temperature=0.26154172,
    min_confidence=0.6,
    profiles=(
        _Profile(
            _ARM_SCENE,
            (
                _Adjustment((0.84822547, -0.84822547), False),
                _Adjustment((-0.19213569, 0.19213569), True),
                _Adjustment((0.81683773, 0.60426055, -1.42109829), False),
                _Adjustment((-0.62529242, 0.62529242), False),
            ),
        ),
        _Profile(
            _ROVER_SCENE,
            (
                _Adjustment((2.18707607, -1.36175534, -0.82532074), True),
                _Adjustment((0.87064782, 0.65797487, -0.76060399, -0.76801869), False),
                _Adjustment((0.0, 0.0), False),
            ),
        ),
    ),
)


def robot_review_queries(robot: Literal["arm", "rover"]) -> list[Query]:
    """Build fresh queries in the fitted order. Keep instruction empty."""
    if robot == "arm":
        scene, keys = _ARM_SCENE, ("cube", "obstacle", "height", "jaws")
    elif robot == "rover":
        scene, keys = _ROVER_SCENE, ("color", "direction", "close")
    else:
        raise ValueError("Unknown review scene")
    return [
        ChoiceQuery(key, question, list(options)) if options else BoolQuery(key, question)
        for key, (question, options) in zip(keys, scene.questions)
    ]


class _OutsideCalibration(ValueError):
    """The image is outside the fitted camera domain."""


class DecisionEngine:
    """Score a batch once. Unknown, missing and ambiguous inputs escalate."""

    def __init__(self, backend: Backend, *, temperature: float = 1.0, min_confidence: float = 0.6):
        if not _number(temperature) or temperature <= 0 or not _unit(min_confidence):
            raise ValueError("Invalid calibration")
        self.backend = backend
        preset = getattr(backend, "preset", None)
        self.preset = preset if isinstance(preset, CalibrationPreset) else None
        self.temperature = temperature * self.preset.temperature if self.preset else temperature
        self.min_confidence = min_confidence

    def decide(self, batch: DecideBatch) -> dict[str, Result]:
        _validate(batch)
        reason = _gate(batch, self.backend.requires_image)
        profile = self.preset._profile(batch) if self.preset and self.preset.profiles else None
        if self.preset and self.preset.profiles and profile is None:
            reason = reason or "outside_calibration"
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
            return {
                q.id: self._evaluate(q, row, profile.adjustments[i] if profile else None)
                for i, (q, row) in enumerate(zip(batch.queries, rows))
            }
        except _OutsideCalibration:
            return {q.id: _decision(q, [], 0, "outside_calibration") for q in batch.queries}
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

    def _evaluate(self, q: Query, row: Sequence[float] | None, fit: _Adjustment | None = None) -> Result:
        if row is None:
            return _decision(q, [], 0, "unknown_evidence")
        if len(row) != len(_options(q)):
            raise ValueError("Unexpected option count")
        if fit:
            row = [value - bias for value, bias in zip(row, fit.bias, strict=True)]
        p = softmax(row, self.temperature)
        entropy, margin = confidence_metrics(p)
        confidence = (1 - entropy + margin) / 2
        minimum = q.min_confidence if isinstance(q, ChoiceQuery) else self.min_confidence
        if self.preset:
            minimum = max(minimum, self.preset.min_confidence)
        reason = "low_confidence" if confidence < minimum or margin == 0 else None
        if fit and not fit.enabled:
            reason = "insufficient_calibration"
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


def _variation(image: Any) -> list[float]:
    """Mean absolute RGB differences along both axes of a small image."""
    from PIL import ImageChops, ImageStat

    small = image.resize((32, 24))
    differences = []
    for dx, dy in ((1, 0), (0, 1)):
        a = small.crop((dx, dy, 32, 24))
        b = small.crop((0, 0, 32 - dx, 24 - dy))
        differences.extend(ImageStat.Stat(ImageChops.difference(a, b)).mean)
    return differences


def _vision_image(batch: DecideBatch, preset: CalibrationPreset | None) -> Any:
    image = _rgb(batch)
    if preset and preset.profiles:
        profile = preset._profile(batch)
        if profile is None:
            raise _OutsideCalibration
        scene = profile.scene
        thumbnail = image.resize((3, 3)).tobytes()
        if math.dist(thumbnail, scene.rgb) > scene.radius * math.sqrt(len(thumbnail)) or any(
            v > limit for v, limit in zip(_variation(image), scene.max_variation, strict=True)
        ):
            raise _OutsideCalibration
    return image


def _captions(instruction: str, query: Query, option: str) -> tuple[str, ...]:
    context = f"{instruction} {query.question}".strip()
    return (
        f"{context} {option}",
        f"A robot camera view showing {option}. {context}",
        f"A photo of {option} in a robot workspace. {context}",
        f"{context} The image shows {option}.",
    )


class ClipSinglePassBackend:
    """One image projection and one similarity matrix per batch, with a bounded text cache."""

    requires_image = True
    preset: CalibrationPreset | None = None

    def __init__(
        self,
        model_name: str = "openai/clip-vit-base-patch32",
        *,
        device: str = "cpu",
        local_files_only: bool = True,
        preset: CalibrationPreset | None = None,
    ):
        if preset and preset.style != "ensemble":
            raise ValueError("Incompatible calibration preset")
        self.preset = preset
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
        self._cache: OrderedDict[tuple[str, ...], Any] = OrderedDict()
        self._lock = Lock()

    def logits(self, batch: DecideBatch) -> list[list[float]]:
        image = _vision_image(batch, self.preset)
        prompts = [
            _captions(batch.instruction, q, o)
            if self.preset
            else (f"{batch.instruction} {q.question} {o}".strip(),)
            for q in batch.queries
            for o in _options(q)
        ]
        with self._lock, self._torch.inference_mode():
            missing = [s for s in dict.fromkeys(prompts) if s not in self._cache]
            if missing:
                phrases = [text for group in missing for text in group]
                inputs = self.processor(text=phrases, padding=True, truncation=False, return_tensors="pt").to(
                    self.device
                )
                if inputs["input_ids"].shape[1] > 77:
                    raise ValueError("Option exceeds model context")
                features = self.model.get_text_features(**inputs)
                vectors = self._torch.nn.functional.normalize(getattr(features, "pooler_output", features))
                if self.preset:
                    pooled = vectors.reshape(len(missing), len(missing[0]), -1).mean(dim=1)
                    vectors = self._torch.nn.functional.normalize(pooled)
                for s, vector in zip(missing, vectors):
                    self._cache[s] = vector.clone()
            text = self._torch.stack([self._cache[s] for s in prompts])
            for s in prompts:
                self._cache.move_to_end(s)
            while len(self._cache) > 640:
                self._cache.popitem(last=False)
            pixels = self.processor(images=image, return_tensors="pt").to(self.device)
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

    Each option maps to one verified letter or word token. No answer is fed back.
    Later positions see prior questions, so keep the query order stable.
    VLM_ROBOT_PRESET selects the corresponding FP32 profile on CPU.
    """

    requires_image = True
    preset: CalibrationPreset | None = None

    def __init__(
        self,
        model_name: str = "HuggingFaceTB/SmolVLM2-500M-Video-Instruct",
        *,
        device: str = "cpu",
        local_files_only: bool = True,
        preset: CalibrationPreset | None = None,
    ):
        if preset and preset.style not in ("letters", "words", "compact"):
            raise ValueError("Incompatible calibration preset")
        if preset is VLM_ROBOT_PRESET and device.startswith("cpu"):
            preset = VLM_CPU_ROBOT_PRESET
        if preset is VLM_CPU_ROBOT_PRESET and not device.startswith("cpu"):
            raise ValueError("CPU calibration requires the FP32 CPU backend")
        self.preset = preset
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
        if preset and preset.profiles and not self._smol:
            raise ValueError("Robot VLM calibration requires SmolVLM2")
        self._lock = Lock()

    def _tokens(self, words: Sequence[str]) -> list[int]:
        tok = self.processor.tokenizer
        labels = []
        for word in words:
            letter = (" " if self._smol else "") + word
            ids = tok.encode(letter, add_special_tokens=False)
            if len(ids) != 1 or tok.decode(ids) != letter or ids[0] in labels:
                raise ValueError("Ambiguous option token")
            labels.append(ids[0])
        return labels

    def _format(self, q: Query) -> tuple[str, list[int]]:
        options = _options(q)
        letters = [chr(65 + i) for i in range(len(options))]
        if not self.preset:
            return _prompt(q), self._tokens(letters)
        if isinstance(q, BoolQuery):
            return f"{q.question} Answer Yes or No.", self._tokens(["No", "Yes"])
        if self.preset.style == "compact" and len(options) == 2:
            return _prompt(q), self._tokens(letters)
        if self.preset.style in ("words", "compact"):
            words = [option.split()[0].capitalize() for option in options]
            try:
                ids = self._tokens(words)
            except ValueError:
                pass  # A multi-token or repeated prefix needs letter labels.
            else:
                return f"{q.question} Answer with one word: {', '.join(words)}.", ids
        choices = " ".join(f"{key}) {value}" for key, value in zip(letters, options))
        return f"{q.question} {choices} Answer with one letter.", self._tokens(letters)

    def logits(self, batch: DecideBatch) -> list[list[float]]:
        prompts = [self._format(q) for q in batch.queries]
        labels = list(dict.fromkeys(token for _, ids in prompts for token in ids))
        messages = []
        previous = ""
        positions = []
        with self._lock, self._torch.inference_mode():
            for i, (question, _) in enumerate(prompts):
                content = [{"type": "text", "text": question}]
                if not i:
                    content[0]["text"] = batch.instruction + "\n" + content[0]["text"]
                    content.insert(0, {"type": "image"})
                messages.append({"role": "user", "content": content})
                prompt = self.processor.apply_chat_template(
                    messages, tokenize=False, add_generation_prompt=True
                )
                if not i:
                    image = _vision_image(batch, self.preset)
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
        return [[row[labels.index(token)] for token in ids] for (_, ids), row in zip(prompts, rows)]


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
