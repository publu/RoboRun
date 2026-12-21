"""Session-only planner comparisons. No execution authority or client-supplied actions."""
from concurrent.futures import ThreadPoolExecutor, wait
import hashlib
import time
import uuid

from .dashboard_agent import AgentRequestError, DATA, PROVIDER, omit_invalid
from .dashboard_evals import destination, record_metric

TIMEOUT = 90


def _specs(agent, body):
    specs = body.get("models")
    if not isinstance(specs, list) or not 2 <= len(specs) <= 3:
        raise AgentRequestError("invalid_request")
    checked = []
    for spec in specs:
        if not isinstance(spec, dict):
            raise AgentRequestError("invalid_request")
        spec = spec.copy()
        if spec.get("protocol") == "codex":
            spec.setdefault("endpoint", "")
        if spec not in agent.checked_models or spec in checked:
            raise AgentRequestError("consent_missing")
        checked.append(spec)
    return checked


def grant(agent, body):
    cameras = body["cameras"]
    if (len(cameras) != 1 or cameras[0] not in agent.w.names or body.get("data") != DATA
            or body.get("simulated") is not agent.flags["simulated"]):
        raise AgentRequestError("consent_missing")
    agent.batch_consent = dict(models=_specs(agent, body), cameras=cameras.copy(),
                               data=DATA, simulated=agent.flags["simulated"])
    agent.consent = cameras.copy()
    return agent.batch_consent.copy()


def authorized(agent, body):
    grant = agent.batch_consent
    if (not grant or grant.get("used") or [body.get("camera")] != grant["cameras"]
            or _specs(agent, body) != grant["models"]):
        raise AgentRequestError("consent_missing")
    return grant["models"]


def _infer(slots, endpoint, codex, context, jpeg, cancel):
    start = time.monotonic()
    if not slots.acquire(blocking=False):
        return None, None
    try:
        cancel.check()
        raw = endpoint.raw(context, jpeg, **({"cancel": cancel} if codex else {}))
    except (RuntimeError, OSError, ValueError, TypeError):
        # Never forward an upstream exception body, credential, or model text.
        raw = None
    finally:
        slots.release()
    return raw, time.monotonic() - start


def _validate(agent, run):
    agent.validate_reply(run, run["raw"])
    if run["state"] == "invalid":
        return
    preview = run.get("preview", {})
    blocked = bool(run["parsed"].keys() - {"answer", "proposal", "predicted_effect"})
    if run["mode"] == "describe":
        blocked |= run["proposal_suppressed"]
    else:
        blocked |= not run.get("proposal")
    if preview.get("gate"):
        from .t701_station import scoped_interlocks, REVIEW_ONLY
        gate = preview["gate"]
        side = preview["step"]["side"]
        # A review-only candidate is eligible for review, never execution.
        reasons = scoped_interlocks(gate, side)
        blocked |= any(reason != REVIEW_ONLY for reason in reasons)
        blocked |= not preview["projection_ok"]
        if agent.w.link_model:
            from .t701_links import envelope
            bounds = envelope(agent.w.link_model[side], preview["workspace_m"])
            blocked |= not all(lo <= v <= hi for v, (lo, hi) in zip(preview["points"][-1], bounds))
        run["motion_gate"] = gate
    if blocked:
        run.update(state="invalid", validation_error="No proposal within current station limits and interlocks.")
        omit_invalid(run)


def _result(agent, spec, context, mode, revision, raw, latency):
    provider = PROVIDER if spec["protocol"] == "codex" else spec["endpoint"]
    run = dict(id=uuid.uuid4().hex, created=time.time(), profile=agent.w.profile,
               camera=context["camera"], instruction=context["instruction"], model=spec,
               protocol=spec["protocol"], provider=provider, selected_model=spec["model"],
               tools=context["tools"], mode=mode, revision=revision, state="answered",
               outcome="unknown", raw=raw, answer=None, proposal=None, frames={},
               latency_s=latency, **agent.flags)
    if raw is None:
        run.update(state="unavailable", error_code="model_unavailable")
    else:
        _validate(agent, run)
    valid = run["state"] in ("proposed", "answered")
    preview = run.get("preview") if valid else None
    action = run["proposal"]
    deltas = action["arguments"] if action else None
    step = (preview or {}).get("step") or {}
    if step.get("action") == "gripper":
        current = agent.w.status["arms"][step["side"]]["gripper_rad"]
        deltas = dict(pos=step["pos"] - current)
    elif deltas and "opening_mm" in deltas and agent.flags["simulated"]:
        opening = agent.w.sample().get("opening_m")
        deltas = dict(opening_mm=deltas["opening_mm"] - opening*1000) if opening is not None else None
    row = dict(id=run["id"], model=spec["model"], provider=provider, destination=destination(spec),
               latency_s=latency, status=run["state"], valid=valid, error_code=run.get("error_code"),
               validation_error=run.get("validation_error"), raw_omitted=not valid, action=action,
               deltas=deltas, preview=preview,
               clearance_mm=(preview or {}).get("clearance_mm"),
               summary=(run.get("predicted_effect") or run["answer"]) if valid else None)
    return row, run


def compare(agent, specs, context, mode, revision, jpeg, stamp, cancel):
    def check():
        agent.check_request(context["camera"], mode, cancel)
        if revision != agent.revision():
            raise AgentRequestError("revision_changed")

    with agent.w.lock:
        check()
        if (not jpeg.startswith(b"\xff\xd8") or not jpeg.endswith(b"\xff\xd9")
                or not 0 <= time.monotonic_ns() - stamp < 2_000_000_000):
            raise AgentRequestError("camera_unavailable")
        captured = time.time() - (time.monotonic_ns() - stamp) / 1e9
        endpoints = [agent.endpoint(spec, TIMEOUT) for spec in specs]
    pool = ThreadPoolExecutor(max_workers=len(specs))
    try:
        deadline = time.monotonic() + TIMEOUT
        jobs = [pool.submit(_infer, agent.comparison_slots, endpoint, spec["protocol"] == "codex", context, jpeg, cancel)
                for endpoint, spec in zip(endpoints, specs)]
        while True:
            pending = wait(jobs, timeout=.05).not_done
            cancel.check()
            if time.monotonic() >= deadline:
                with agent.w.lock:
                    cancel.check()
                    agent.invalidate()
                raise AgentRequestError("model_unavailable")
            if not pending:
                break
    finally:
        pool.shutdown(wait=False, cancel_futures=True)
    with agent.w.lock:
        check()
        rows, candidates = [], {}
        for spec, job in zip(specs, jobs):
            row, run = _result(agent, spec, context, mode, revision, *job.result())
            record_metric(agent, run)
            rows.append(row)
            if row["valid"] and row["action"]:
                candidates[row["id"]] = run
        same = bool(rows[0]["action"]) and all(r["action"] == rows[0]["action"] for r in rows)
        frame_id = uuid.uuid4().hex
        url = f"/v1/agent/frames/{frame_id}.jpg"
        agent.comparison = dict(jpeg=jpeg, stamp=stamp, frame_id=frame_id, frame_url=url,
                                deadline=time.monotonic()+90, pose_revision=revision, runs=candidates)
        return dict(ok=True, frame_id=frame_id, frame_url=url, camera=context["camera"],
                    captured_at=captured, frame_sha256=hashlib.sha256(jpeg).hexdigest(),
                    pose_revision=revision, instruction=context["instruction"], mode=mode,
                    results=rows, agreement=dict(same_action=same, summary=(
                        "Identical validated actions" if same else "No unanimous action")))


def select(agent, body):
    batch = agent.comparison
    if not batch or time.monotonic() >= batch["deadline"] or (
            getattr(agent.w, "commissioned", False)
            and time.monotonic_ns()-batch["stamp"] > 27_000_000_000):
        raise AgentRequestError("proposal_expired")
    if (set(body) != {"frame_id", "pose_revision", "result_id"}
            or body["frame_id"] != batch["frame_id"] or not isinstance(body["result_id"], str)
            or body["result_id"] not in batch["runs"]):
        raise AgentRequestError("invalid_request")
    if body["pose_revision"] != batch["pose_revision"]:
        raise AgentRequestError("revision_changed")
    run = batch["runs"][body["result_id"]]
    agent.check_request(run["camera"], "task", agent.cancel)
    if batch.get("stale") or agent.revision() != run["revision"]:
        agent.invalidate()
        raise AgentRequestError("revision_changed")
    _validate(agent, run)
    agent.invalidate()
    if run["state"] != "proposed":
        raise AgentRequestError("invalid_proposal")
    agent.task_token = agent.token
    (agent.root / run["id"]).mkdir()
    agent.frame(run, "before", batch["jpeg"], batch["stamp"])
    return agent.stage(run)
