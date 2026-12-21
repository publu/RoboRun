"""Read-only replay of timestamped attempts. All times use one station instance's seconds."""
from copy import deepcopy
import hashlib
import json
import math
import re
import time
from typing import Dict, Literal, Optional, TypedDict

Outcome = Literal["success", "miss", "slip", "abort"]
OUTCOMES = ("success", "miss", "slip", "abort")


class Tactile(TypedDict, total=False):
    measurement_source: str
    ok: bool
    age_s: Optional[float]
    stale: bool
    status: str
    pads: Dict[str, dict]
    pad_status: Dict[str, str]
    contact: Optional[bool]
    total_normal_n: Optional[float]
    total_shear_n: Optional[float]


def source(record):
    tag = record.get("measurement_source")
    tags = [str(record.get(k, "")).strip().lower().replace("-", "_")
            for k in ("measurement_source", "mode", "surface", "source", "provenance")
            if isinstance(record.get(k), str)]
    if tag == "physical_measured" and isinstance(record.get("instance"), str):
        tags.append(record["instance"].strip().lower().replace("-", "_"))
    if any(t in ("fixture", "synthetic") for t in tags) or record.get("fixture") or record.get("synthetic"):
        return "fixture"
    if (any(t in ("test_station", "simulation", "simulated", "simulator") for t in tags)
            or any(record.get(k) for k in ("simulated", "simulation", "test_station"))):
        return "simulated"
    return "physical_measured" if tag == "physical_measured" and "unknown" not in tags else "unknown"


def evidence_source(diff):
    """Inspect all nested records, including replayed tracks and sensor metadata."""
    tag = source(diff)
    if "physical_accuracy" in diff and tag == "physical_measured":
        # Older replay projections can be missing the original source verdict.
        origin = diff.get("provenance")
        if not isinstance(origin, dict) or origin.get("measurement_source") != "physical_measured":
            tag = "unknown"
    pending = list(diff.values())
    while pending:
        record = pending.pop()
        if isinstance(record, dict):
            origin = source(record)
            if origin == "fixture":
                return origin
            if origin == "simulated":
                tag = origin
            elif tag == "physical_measured" and origin == "unknown":
                if "measurement_source" in record:
                    tag = "unknown"
                elif any(k in record for k in ("instance", "surface", "source", "provenance", "mode")):
                    tag = source(dict(record, measurement_source=tag))
            pending.extend(record.values())
        elif isinstance(record, (list, tuple)):
            pending.extend(record)
    return tag


def fresh(age, limit):
    return type(age) in (int, float) and 0 <= age < limit


def _condition(record, age, reported="fresh"):
    status = str(record.get("status", "fresh")).strip().lower()
    error = str(record.get("error") or "").lower()
    if (record.get("unplugged") or record.get("disconnected") or record.get("connected", True) is not True
            or status in ("unplugged", "disconnected", "offline")
            or any(word in error for word in ("unplug", "adapter", "disconnect", "not found"))):
        return "unplugged"
    if record.get("missing") or status == "missing" or "missing" in error:
        return "missing"
    if reported != "fresh":
        return reported if reported in ("stale", "unplugged", "missing") else "unavailable"
    if (record.get("stale") or record.get("fresh", True) is not True or status == "stale"
            or "stale" in error or not fresh(age, .18)):
        return "stale"
    if status != "fresh" or record.get("ok", True) is not True or error:
        return "unavailable"
    return "fresh"


def tactile_state(raw, expected_pads=()) -> Tactile:
    """Normalize a snapshot. Raw pad values remain evidence even when unusable."""
    raw = raw or {}
    pads = raw.get("pads") or {}
    if not isinstance(pads, dict) or any(not isinstance(p, dict) for p in pads.values()):
        raise ValueError("Invalid tactile pad map")
    age = raw.get("age_s")
    status = _condition(raw, age if pads else 0)
    if not pads and status in ("fresh", "unavailable"):
        status = "missing"
    elif status == "fresh" and raw.get("ok") is not True:
        status = "unavailable"
    reported = raw.get("pad_status", {})
    if not isinstance(reported, dict):
        raise ValueError("Invalid pad status")
    states = {}
    contacts = []
    for name in sorted(set(expected_pads).union(pads, reported)):
        pad = pads.get(name)
        state = (_condition(pad, pad.get("age_s", age), reported.get(name, "fresh"))
                 if pad else "missing")
        if state == "fresh" or status in ("missing", "unplugged", "unavailable"):
            state = status
        states[name] = state
        if state == "fresh" and type(pad.get("contact")) is bool:
            contacts.append(pad["contact"])
    if status == "fresh":
        status = next((v for v in states.values() if v != "fresh"), status)
    ok = status == "fresh"
    contact = any(contacts) if ok and contacts and len(contacts) == len(states) else None
    return dict(raw, measurement_source=source(raw), status=status, pads=pads,
                stale=status == "stale" or "stale" in states.values(), pad_status=states, ok=ok, contact=contact)


def timeline(diff: dict, *, label: Optional[Outcome] = None, prediction: Optional[Outcome] = None,
             expected_pads=()) -> dict:
    """Replay one attempt per diff. Supply an independent label and a separately recorded prediction."""
    if any(x is not None and x not in OUTCOMES for x in (label, prediction)):
        raise ValueError("Expected success, miss, slip or abort")
    rows = deepcopy(diff["samples"])
    names = set(expected_pads)
    tag = evidence_source(diff)
    instances = {r["instance"] for r in [diff, *rows] if r.get("instance")}
    if len(instances) > 1:
        raise ValueError("Mixed station instances")
    for row in rows:
        raw = row.get("tactile") or {}
        names.update(raw.get("pads") or {})
    issues = set()
    previous = last_seq = None
    has_feedback = False
    refs = diff.get("references") or []
    tracks = {p["t_s"]: p for p in diff.get("metrics", {}).get("trace", []) if "t_s" in p}
    for row in rows:
        t = row.get("source_s")
        if type(t) not in (float, int) or not math.isfinite(t) or (previous is not None and t <= previous):
            issues.add("invalid sample time")
        else:
            previous = t
        index = row.get("reference_index")
        if type(index) is int and 0 <= index < len(refs):
            row["reference"] = refs[index]
            row["camera_track"] = tracks.get(refs[index].get("t_s"))
        seq = row.get("sample_seq")
        if type(seq) is int:
            if last_seq is not None and seq != last_seq + 1:
                issues.add("sample sequence gap")
            last_seq = seq
        q = row.get("q_rad")
        measured = isinstance(q, list) and bool(q) and all(type(x) in (int, float) and math.isfinite(x) for x in q)
        if row.get("valid") is not True or row.get("gap") or not measured:
            issues.add("invalid or missing feedback")
        else:
            has_feedback = True
        motors = ((row.get("tracking") or {}).get(row.get("side")) or {}).get("motors") or []
        if measured and len(motors) == len(q) + 1:
            row.setdefault("gripper_rad", motors[-1].get("rad"))
        if row.get("gripper_rad") is None or not measured:
            issues.add("missing joint or gripper state")
        cameras = row.get("cameras") or {}
        if not cameras or any(not fresh(c.get("age_s"), .5) or c.get("fresh") is False for c in cameras.values()):
            issues.add("missing or stale camera")
        raw = row.get("tactile") or {}
        tactile = row["tactile"] = tactile_state(raw, names)
        if "measurement_source" not in raw:
            tactile["measurement_source"] = tag
        if any(not p or p.get("points_fz") is None for p in tactile["pads"].values()):
            issues.add("tactile taxels missing")
        if not tactile["ok"]:
            issues.add("tactile " + tactile["status"])
    actual = diff.get("metrics", {}).get("actual") or {}
    gaps = {k: v["gaps_s"] for k, v in actual.items() if isinstance(v, dict) and v.get("gaps_s")}
    if gaps:
        issues.add("gaps in measured trajectory")
    if not rows:
        issues.add("no measured samples")
    elif not actual:
        issues.add("missing trajectory comparison")
    scored = (tag == "physical_measured" and has_feedback and "invalid sample time" not in issues
              and label is not None and prediction is not None)
    # Keep the full-tree verdict separately from the caller-editable display header.
    # This also covers evidence (e.g. raw metrics) omitted from the replay projection.
    return dict(rollout_id=diff.get("rollout_id"), measurement_source=tag, label=label,
                provenance={"measurement_source": tag}, surface=diff.get("surface"),
                prediction=prediction, physical_accuracy=float(prediction == label) if scored else None,
                samples=rows, camera_tracks=list(tracks.values()), gaps_s=gaps, issues=sorted(issues))


def _checksum(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(",", ":"),
                                     allow_nan=False).encode()).hexdigest()


def trial_label(diff: dict, outcome: Outcome, *, pad: str) -> dict:
    """Bind an observer-supplied outcome to one recorded execution. Pin separately."""
    if outcome not in OUTCOMES or not isinstance(pad, str) or not pad:
        raise ValueError("An independent outcome and pad are required")
    instance = diff.get("instance")
    if not isinstance(instance, str) or not instance.strip() or instance == "[redacted]" or not diff.get("samples"):
        raise ValueError("Missing recorded trial")
    for key in ("rollout_id", "task_id", "trajectory_digest"):
        pattern = "[a-f0-9]{64}" if key == "trajectory_digest" else "[a-f0-9]{32}"
        if not isinstance(diff.get(key), str) or not re.fullmatch(pattern, diff[key]):
            raise ValueError("Invalid trial identity")
    attempt = timeline(diff, expected_pads=[pad])
    if attempt["measurement_source"] == "unknown" or "invalid sample time" in attempt["issues"]:
        raise ValueError("Unaligned trial")
    track = []
    for row in attempt["samples"]:
        seq = row.get("sample_seq")
        if (row.get("instance") != instance or type(seq) is not int or seq < 1
                or (track and seq <= track[-1][0]) or row["source_s"] < 0):
            raise ValueError("Unaligned sample")
        tactile = row["tactile"]
        track.append([seq, row["source_s"], tactile["pad_status"][pad], tactile["contact"]])
    return dict(schema="roborun.trial-label/1", trial_id=diff["task_id"], rollout_id=diff["rollout_id"],
                trajectory_digest=diff["trajectory_digest"], instance_digest=_checksum(instance),
                measurement_source=attempt["measurement_source"], outcome=outcome, pad=pad,
                first_s=track[0][1], last_s=track[-1][1], sample_count=len(track),
                trial_digest=_checksum(diff), timeline_digest=_checksum(track))


def replay_trial(diff: dict, label: dict, *, expected_checksum: str, current_rollout_id: str) -> dict:
    """Verify against an independently supplied label checksum. Never derive an outcome from touch."""
    if (not isinstance(label, dict) or not isinstance(current_rollout_id, str)
            or not re.fullmatch("[a-f0-9]{32}", current_rollout_id)
            or diff.get("rollout_id") == current_rollout_id or _checksum(label) != expected_checksum):
        raise ValueError("Missing, changed or non-historical trial label")
    bound = trial_label(diff, label.get("outcome"), pad=label.get("pad"))
    if _checksum(bound) != expected_checksum:
        raise ValueError("Trial and label do not match")
    return timeline(diff, label=bound["outcome"], expected_pads=[bound["pad"]])


def physical_accuracy(attempts) -> Optional[float]:
    """Fraction of correct independent predictions across scored physical attempts."""
    correct = count = 0
    for attempt in attempts:
        if evidence_source(attempt) != "physical_measured":
            continue
        checked = timeline(attempt, label=attempt.get("label"), prediction=attempt.get("prediction"))
        if checked["physical_accuracy"] is not None:
            correct += checked["physical_accuracy"]
            count += 1
    return correct / count if count else None


def _inspect_approval(diff):
    """Check recorded structure only. Local replay cannot authenticate the issuer."""
    receipt = diff.get("approval")
    if not isinstance(receipt, dict):
        return False, "missing_receipt"
    if receipt.get("approved") is not True:
        return False, "denied"
    if receipt.get("revoked", False) is not False:
        return False, "revoked"
    if receipt.get("expired", False) is not False:
        return False, "expired"
    for key in ("expires", "expires_at"):
        if key in receipt:
            expiry = receipt[key]
            if type(expiry) not in (int, float) or (type(expiry) is float and not math.isfinite(expiry)):
                return False, "invalid_expiry"
            if expiry <= time.time():
                return False, "expired"
    binding = {k: diff.get(k) for k in ("rollout_id", "plan_id", "task_id", "trajectory_digest")}
    for key, value in binding.items():
        pattern = "[a-f0-9]{64}" if key == "trajectory_digest" else "[a-f0-9]{32}"
        if not isinstance(value, str) or not re.fullmatch(pattern, value) or receipt.get(key) != value:
            return False, "mismatch"
    allowed = {"approved", "verified", "revoked", "expired", "expires", "expires_at"}
    if receipt.get("verified") is not True or receipt.keys() - binding.keys() - allowed:
        return False, "unverified"
    return binding, "unauthenticated_local_record"


def diagnose(diff):
    result = timeline(diff)
    rows = result.pop("samples")
    steps = []
    if any(not row.get("executed_action") for row in rows):
        result["issues"].append("missing command acknowledgement")
    if diff.get("stop_unconfirmed"):
        steps.append("Confirm stop at the station before any further motion.")
    binding, approval_reason = _inspect_approval(diff)
    if not binding:
        steps.append("Check the station approval record before relying on this replay.")
    if diff["outcome"] != "verified" or result["issues"]:
        steps.append("Compare reference indices with valid feedback and check controller freshness.")
    if any("tactile" in i for i in result["issues"]):
        steps.append("Check pad connections and timestamps with roborun tactile before judging contact.")
    if any("camera" in i for i in result["issues"]):
        steps.append("Check camera streams and ages with roborun observe.")
    if result["measurement_source"] != "physical_measured":
        steps.append("Collect independently labeled physical trials before scoring.")
    if not steps:
        steps.append("Label the observed pickup independently of trajectory verification.")
    return dict(result, outcome=diff["outcome"], reason=diff.get("reason"), next_steps=steps,
                start_s=diff.get("start_s"), end_s=diff.get("end_s"),
                proposed=dict(trajectory_digest=diff.get("trajectory_digest"), references=diff["references"],
                              policy_action=diff.get("policy_action"), expert_action=diff.get("expert_action")),
                approved=False, approval_recorded=bool(binding), approval_binding=binding or None,
                approval_reason=approval_reason, station_authenticated=False,
                executed=[{k: r.get(k) for k in ("sample_seq", "source_s", "reference_index", "intervention",
                                                  "executed_action")} for r in rows if r.get("executed_action")],
                measured=rows, metrics=diff["metrics"])


def observation(status, capabilities, tools, tactile):
    arms, cameras = {}, {}
    live = status.get("controller") is True and fresh(status.get("feedback_age_s"), .14)
    faults = dict(current=[], historical=[], unknown=[])
    for side, arm in (status.get("arms") or {}).items():
        motors = arm.get("motors") or []
        arms[side] = dict(arm, fresh=bool(live and arm.get("ok") and motors and
                          all(m.get("fresh") is True for m in motors)))
        for index, motor in enumerate(motors):
            if motor.get("fault"):
                faults["current" if live and motor.get("fresh") else "unknown"].append(
                    dict(side=side, motor=index, code=motor["fault"]))
    for side, arm in (status.get("manipulator") or {}).items():
        active = arm.get("fault_active")
        if arm.get("last_error") or active:
            group = "current" if live and active is True else "historical" if active is False else "unknown"
            faults[group].append(dict(side=side, id=arm.get("fault_id"), message=arm.get("last_error")))
    for role, camera in (status.get("cameras") or {}).items():
        cameras[role] = dict(camera, fresh=camera.get("state") == "streaming" and fresh(camera.get("age_s"), .5))
    blockers = []
    if not status.get("ready") or not live:
        blockers.append("Check station readiness and controller feedback")
    if status.get("moving") or status.get("motion_enabled") or status.get("task"):
        blockers.append("Wait for the station to be idle before teaching")
    if not arms or not all(a["fresh"] for a in arms.values()):
        blockers.append("Check arm feedback")
    if not cameras or not all(c["fresh"] for c in cameras.values()):
        blockers.append("Check camera streams")
    if faults["current"] or faults["unknown"] or not status.get("manipulator"):
        blockers.append("Inspect interlocks and current fault state")
    if not tactile["ok"]:
        blockers.append("Check tactile pads before contact tasks")
    return dict(instance=status.get("instance"), controller=status.get("controller"),
                measurement_source=source(status), ready=not blockers, station_ready=status.get("ready"),
                feedback_age_s=status.get("feedback_age_s"), blockers=blockers, faults=faults,
                capabilities=capabilities, tools=tools, arms=arms, cameras=cameras, tactile=tactile)
