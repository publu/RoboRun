"""Review-only station adapter for typed local decisions. No plan or motor APIs."""

import base64
from dataclasses import asdict, replace
import io
import re
import time

from . import decision_engine as de
from .dashboard_agent import AgentRequestError, READINESS_MESSAGES, camera_limit

_QUERIES = {"bool": de.BoolQuery, "choice": de.ChoiceQuery, "score": de.ScoreQuery}
_VISUAL = {"clip": de.ClipSinglePassBackend, "vlm": de.VlmLogitSinglePassBackend}
_PRESETS = {"clip": de.CLIP_ROBOT_PRESET, "vlm": de.VLM_ROBOT_PRESET}


def preset_name(name, backend):
    """Report the fit actually loaded, or the adapter's default CPU fit before loading."""
    actual = getattr(backend, "preset", None)
    if backend is None:
        actual = de.VLM_CPU_ROBOT_PRESET if name == "vlm" else _PRESETS[name]
    if actual is _PRESETS[name]:
        return name.upper() + "_ROBOT_PRESET"
    if name == "vlm" and actual is de.VLM_CPU_ROBOT_PRESET:
        return "VLM_CPU_ROBOT_PRESET"
    return None


_FIELDS = {"backend", "camera", "instruction", "queries", "route", "mode",
           "min_confidence", "temperature", "telemetry", "jpeg_base64"}
# Only semantic aliases for known station tools. No default distances or angles.
_ALIASES = {
    "lift_left": ("lift_up", "lower"),
    "grip": ("open_gripper", "close_gripper"),
    "forward": ("forward",),
    "turn": ("turn_left", "turn_right"),
}


def _parse(body, world):
    name = body.get("backend", "predicate")
    if name == "telemetry":
        name = "predicate"
    if (name not in ("predicate", "clip", "vlm", "local_logprobs")
            or set(body) - _FIELDS or ("route" in body) == ("queries" in body)):
        raise ValueError
    camera = body.get("camera")
    if "camera" in body and (not de._text(camera) or camera not in world.names):
        raise ValueError
    mode = body.get("mode", "route" if "route" in body else "classify")
    if mode not in (("route", "task", "replay") if "route" in body else
                    ("classify", "describe", "task", "replay")):
        raise ValueError
    if mode == "replay" and not {"telemetry", "jpeg_base64"}.intersection(body):
        raise ValueError
    floor = body.get("min_confidence", .6)
    temperature = body.get("temperature", 1)
    if not de._unit(floor) or not de._number(temperature) or temperature <= 0:
        raise ValueError
    # The fitted temperature is part of the profile, not a user tuning knob.
    if name in _PRESETS and temperature != 1:
        raise ValueError
    floor = max(.6, floor)
    instruction = body.get("instruction", "")
    if not isinstance(instruction, str) or len(instruction) > 2048:
        raise ValueError
    queries = []
    route = body.get("route")
    if "route" in body:
        if (not isinstance(route, dict) or set(route) != {"robot", "goal", "tools"}
                or route["robot"] != world.kind or world.kind not in de._ACTIONS
                or not de._text(route["goal"])):
            raise ValueError
        tools = route["tools"]
        if (not isinstance(tools, list) or not tools or len(tools) != len(set(tools))
                or not set(tools) <= set(de._ACTIONS[world.kind])):
            raise ValueError
    else:
        rows = body["queries"]
        if not isinstance(rows, list) or not 1 <= len(rows) <= 32:
            raise ValueError
        for row in rows:
            if not isinstance(row, dict):
                raise ValueError
            fields = row.copy()
            query = _QUERIES[fields.pop("type")](**fields)
            queries.append(query)
        de._validate(de.DecideBatch(queries, instruction=instruction))
        queries = [replace(q, min_confidence=max(floor, q.min_confidence))
                   if isinstance(q, de.ChoiceQuery) else q for q in queries]

    replay = body.get("telemetry", {})
    if not isinstance(replay, dict):
        raise ValueError
    for key in ("ready", "blocked", "stale", "camera_fresh"):
        if key in replay and type(replay[key]) is not bool:
            raise ValueError
    if "camera_age_ms" in replay and (not de._number(replay["camera_age_ms"]) or replay["camera_age_ms"] < 0):
        raise ValueError
    jpeg = None
    if "jpeg_base64" in body:
        encoded = body["jpeg_base64"]
        if not isinstance(encoded, str) or not 1 <= len(encoded) <= 11184812:
            raise ValueError
        jpeg = base64.b64decode(encoded, validate=True)
        if len(jpeg) > 8 << 20 or not jpeg.startswith(b"\xff\xd8") or not jpeg.endswith(b"\xff\xd9"):
            raise ValueError
        try:
            from PIL import Image
        except ImportError:
            raise ValueError from None
        try:
            with Image.open(io.BytesIO(jpeg), formats=["JPEG"]) as im:
                if im.width * im.height > 16_000_000:
                    raise ValueError
                im.load()
        except (OSError, Image.DecompressionBombError):
            raise ValueError from None
    return name, de.DecideBatch(queries, camera, jpeg, replay, instruction), route, temperature, floor


def _camera_facts(facts, camera, status, gate, world):
    """Use the selected feed only. A streaming flag is not a timestamp."""
    limit = camera_limit(world)
    cameras = status.get("cameras")
    if isinstance(cameras, list):
        cameras = {c["id"]: c for c in cameras if isinstance(c, dict) and isinstance(c.get("id"), str)}
    if not isinstance(cameras, dict) and isinstance(gate, dict):
        cameras = gate.get("cameras")
    if not isinstance(cameras, dict):
        cameras = getattr(world, "camera_info", {})
    info = cameras.get(camera) or {}
    if not isinstance(info, dict):
        facts["camera_fresh"] = False
        return
    # A global veto still applies. Unscoped positive facts on a multi-camera
    # station cannot establish that the selected feed has a recent frame.
    age_ms = facts.pop("camera_age_ms", None)
    if age_ms is not None and (not de._number(age_ms) or not 0 <= age_ms < limit * 1000):
        facts["camera_fresh"] = False
    if len(world.names) > 1 and status.get("camera") != camera:
        if facts.get("camera_fresh") is True:
            del facts["camera_fresh"]
        age_ms = None
    if info.get("state") not in (None, "streaming") or info.get("camera_fresh") is False:
        facts["camera_fresh"] = False
    age = info.get("age_s")
    if age is not None:
        if not de._number(age) or not 0 <= age < limit:
            facts["camera_fresh"] = False
            return
        age_ms = age * 1000
    else:
        age_ms = info.get("age_ms", info.get("camera_age_ms", age_ms))
    if age_ms is not None:
        if not de._number(age_ms) or not 0 <= age_ms < limit * 1000:
            facts["camera_fresh"] = False
        else:
            facts["camera_age_ms"] = age_ms
            facts.setdefault("camera_fresh", True)


def _facts(agent, camera):
    """Never overlay caller evidence on trusted station readiness or geometry."""
    try:
        status = agent.station_status()
    except (OSError, RuntimeError, ValueError, KeyError, TypeError):
        return {"ready": False, "blocked": True, "stale": True}
    world = agent.w
    facts = dict(status.get("telemetry") or {})
    # A healthy outer status must never erase an inner sensor veto.
    veto = de._gate(de.DecideBatch([], telemetry=facts), False)
    if veto:
        return {"ready": False, "blocked": True, "stale": veto == "stale"}
    for key in ("fault", "blocked", "stale", "camera_fresh", "camera_age_ms", "feedback_age_s",
                "min_clearance_mm", "clearance_mm", "calibrated", "monitor_ready", "interlocks",
                "arm_interlocks", "global_interlocks", "motion_enabled"):
        if key in status:
            facts[key] = status[key]
    gate = status.get("motion_gate", facts.get("motion_gate", {}))
    facts.update(ready=status.get("ok") is True and status.get("ready") is True,
                 moving=status.get("moving", True), motion_gate=gate,
                 simulated=agent.flags["simulated"], profile=world.profile, platform=world.kind)
    facts.setdefault("blocked", False)
    facts.setdefault("stale", False)
    facts.setdefault("stage", "working" if facts["moving"] else "idle")
    if (not agent.flags["simulated"] and not gate) or status.get("operator_guards"):
        facts["blocked"] = True
    if isinstance(gate, dict) and (gate.get("operator_guards") or gate.get("guard_reasons")
                                   or gate.get("calibrated", True) is not True):
        facts["blocked"] = True
    if facts.get("monitor_ready", True) is not True or facts.get("calibrated", True) is not True:
        facts["blocked"] = True
    if "feedback_age_s" in facts:
        age = facts["feedback_age_s"]
        if not de._number(age) or not 0 <= age < .18:
            facts["stale"] = True
    reports = gate.get("joint_diagnostics", {}) if isinstance(gate, dict) else {}
    for side in ("left", "right"):
        clearance = reports.get(side, {}).get("geometry", {}).get("clearance_mm")
        if de._number(clearance):
            facts[side + "_clearance_mm"] = clearance
    if all(k in facts for k in ("left_clearance_mm", "right_clearance_mm")):
        facts["clearance_mm"] = min(facts["left_clearance_mm"], facts["right_clearance_mm"])
    reason = status.get("readiness_reason")
    facts.pop("readiness_reason", None)
    if isinstance(reason, str) and reason in READINESS_MESSAGES:
        facts["readiness_reason"] = reason
    if camera:
        _camera_facts(facts, camera, status, gate, world)
    return facts


def _tools(world, route):
    result = {}
    for tool, schema in world.tools.items():
        primitive = getattr(world, "actions", {}).get(tool, tool)
        for label in _ALIASES.get(primitive, (primitive,)):
            if label in route["tools"] and schema.get("enabled", True) is True:
                result[label] = schema
    return result


def _permission(agent, name, camera):
    if name == "predicate":
        return None
    if not camera or agent.batch_consent:
        raise AgentRequestError("consent_missing")
    if name in _VISUAL:
        if agent.decision_consent != (name, camera):
            raise AgentRequestError("consent_missing")
        return None
    spec = agent.model
    if (agent.consent != [camera] or agent.decision_endpoint != spec
            or agent.status != "ready" or spec not in agent.checked_models
            or spec.get("protocol") != "openai" or agent.selected_model != spec["model"]):
        raise AgentRequestError("consent_missing")
    # Bind the exact verified destination. Never accept a URL from a decision request.
    endpoint = spec["endpoint"]
    if not re.fullmatch(r"http://(?:127[.]0[.]0[.]1|localhost):(?:11434|8000|1234)/v1/chat/completions", endpoint):
        raise ValueError
    return de.LocalLogprobsBackend(endpoint.removesuffix("/chat/completions"), model=spec["model"], timeout=1.5)


def decide(agent, body, session):
    started = time.monotonic()
    world = agent.w
    with world.lock:
        if not session or session != agent.session:
            raise AgentRequestError("session_expired")
        agent.expire_reviews()
        cancel = agent.cancel
    name, batch, route, temperature, floor = _parse(body, world)
    replay = "telemetry" in body or "jpeg_base64" in body

    profile = None
    ran = False
    limit_ms = camera_limit(world) * 1000

    def response(**data):
        result = dict(backend=name, review_only=True, motor_access=False,
                      latency_ms=round((time.monotonic()-started)*1000, 3), **data)
        if ran and not replay:
            with world.lock:
                agent.catalog.record_decision(name, batch.camera, result["latency_ms"], spec)
        if profile:
            result.update(preset_name=profile, calibrated=True)
        if replay:
            result["measurement_source"] = "replay"
        return result

    def abstain(reason):
        if route:
            return response(candidate=asdict(de.ChoiceDecision(
                confidence=0., choice=None, probabilities={}, abstain=True,
                escalate_to="system2", reason=reason)))
        return response(results={q.id: asdict(de._decision(q, [], 0, reason)) for q in batch.queries})

    def snapshot():
        with world.lock:
            if session != agent.session or cancel.is_set():
                return None, "session_changed"
            # Use the same view gate as the catalog, even for direct requests.
            # Recheck after setup, capture and inference in case the view changed.
            if name in _VISUAL and not agent.catalog.matches_visual_fit(batch.camera):
                return None, "outside_calibration"
            facts = _facts(agent, batch.camera)
            reason = de._gate(replace(batch, telemetry=facts), False, routing=bool(route))
            if reason:
                if name == "predicate":
                    if facts.get("ready") is not True:
                        reason = facts.get("readiness_reason", "readiness_false")
                    elif facts.get("camera_fresh") is False:
                        reason = "camera_stale"
                    elif reason in ("telemetry_blocked", "interlocked"):
                        reason = "blocked"
                return None, reason
            if cancel.is_set() or session != agent.session:
                return None, "session_changed"
            return facts, None

    with world.lock:
        if session != agent.session or cancel.is_set():
            return abstain("session_changed")
        backend = _permission(agent, name, batch.camera)
        spec = agent.model.copy() if name == "local_logprobs" else None
    facts, reason = snapshot()
    if reason:
        return abstain(reason)
    if replay:
        # Replay evidence may only veto, never authorize. No live capture in replay mode.
        reason = de._gate(batch, False)
        if reason:
            return abstain(reason)
        if route:
            return abstain("replay_only")
    if name in _VISUAL:
        # Slow imports and inference must never hold the station lock or delay STOP.
        with agent.decision_load_lock:
            if cancel.is_set():
                return abstain("session_changed")
            try:
                if name not in agent.decision_models:
                    agent.decision_models[name] = _VISUAL[name](
                        local_files_only=True, preset=_PRESETS[name])
                backend = agent.decision_models[name]
                # SmolVLM2 switches to a distinct FP32 fit on CPU. Report
                # the effective preset, including on out-of-domain abstentions.
                profile = preset_name(name, backend)
            except (ImportError, OSError, RuntimeError, AttributeError, ValueError):
                name = "predicate"
        # Cold model setup can outlast the original telemetry sample.
        facts, reason = snapshot()
        if reason:
            return abstain(reason)
    if name == "predicate":
        backend = de.TelemetryPredicateBackend()
    else:
        if cancel.is_set():
            return abstain("session_changed")
        if not replay:
            try:
                jpeg, stamp = world.frame(batch.camera)
            except (OSError, RuntimeError, KeyError, ValueError):
                return abstain("missing_image")
            if type(stamp) is not int or not isinstance(jpeg, bytes) or not jpeg.startswith(b"\xff\xd8"):
                return abstain("missing_image")
            age = (time.monotonic_ns() - stamp) / 1e6
            if not 0 <= age < limit_ms:
                return abstain("stale")
            facts, reason = snapshot()
            if reason:
                return abstain(reason)
            age = (time.monotonic_ns() - stamp) / 1e6
            if not 0 <= age < limit_ms:
                return abstain("stale")
            facts.update(camera_age_ms=age, camera_fresh=True)
            batch = replace(batch, jpeg_bytes=jpeg)
    if cancel.is_set():
        return abstain("session_changed")
    batch = replace(batch, telemetry=batch.telemetry if replay else facts)
    engine = de.DecisionEngine(backend, temperature=temperature, min_confidence=floor)
    if route:
        candidate = de.RobotActionRouter(engine).route(
            batch, robot=world.kind, tools=_tools(world, route), goal=route["goal"], min_confidence=floor)
        result = dict(candidate=asdict(candidate))
    else:
        rows = {key: asdict(value) for key, value in engine.decide(batch).items()}
        if name == "predicate":
            for query in batch.queries:
                row = rows[query.id]
                if row["reason"] != "unknown_evidence":
                    continue
                question = query.question.strip()
                if re.match(r"camera_(?:fresh|age_ms)\b", question):
                    row["reason"] = "camera_age_missing"
                elif re.match(r"(?:(?:left|right)_)?clearance_mm\b", question):
                    row["reason"] = "clearance_unavailable"
        result = dict(results=rows)
    # Only count a completed call to the backend that really ran. A preflight
    # veto or an optional backend falling back must not look like visual inference.
    ran = True
    if name != "predicate":
        _, reason = snapshot()
        if reason:
            return abstain(reason)
        if not replay and time.monotonic_ns()-stamp >= limit_ms * 1_000_000:
            return abstain("stale")
    return abstain("session_changed") if cancel.is_set() else response(**result)
