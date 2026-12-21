"""Read local evidence only. Scores belong to a run and its particular holdout."""
from collections import defaultdict
import hashlib
import json
import math
import statistics
import uuid

from .dashboard_agent import save


def destination(spec):
    return ("OpenAI via signed-in Codex app-server" if spec.get("protocol") == "codex"
            else spec.get("endpoint"))


def record_metric(agent, run):
    # Unselected comparisons and rejected requests have no History folder.
    # Persist only what the aggregate needs, never the image or either text.
    folder = agent.root / "metrics"
    folder.mkdir(exist_ok=True)
    save(folder / (run["id"] + ".json"), {k: run[k] for k in (
        "id", "profile", "simulated", "physical_accuracy_eligible", "model",
        "mode", "latency_s", "state", "error_code", "measurement_source") if k in run})


def record_failure(agent, spec, body, code):
    if spec:
        record_metric(agent, dict(id=uuid.uuid4().hex, profile=agent.w.profile,
                      model=spec, mode="describe" if body.get("read_only") else body.get("mode", "task"),
                      state="failed", error_code=code, **agent.flags))


def _read(path):
    try:
        data = json.loads(path.read_text())
        return data if isinstance(data, dict) else {}
    except (OSError, ValueError, RecursionError):
        return {}


def _number(x):
    return type(x) in (float, int) and x >= 0 and math.isfinite(x)


def _policies(folder, run, provenance, *, export=None):
    train = _read(folder / "train.json")
    evaluation = _read(folder / "eval.json")

    def matches(record):
        return (record.get("simulated") is run["simulated"]
                and record.get("physical_accuracy_eligible") is run["physical_accuracy_eligible"])

    if export is None:
        export = _read(folder / "export.json")
    if (not matches(export) or export.get("digest") != train.get("dataset_digest")
            or not matches(train) or not all(train.get(k) for k in ("parent", "recipe", "digest", "dataset_digest"))
            or run.get("state") != "done" or run.get("approval") is not True or not run.get("parent_id")):
        return []
    evaluated = (matches(evaluation) and all(evaluation.get(k) == train[k]
                 for k in ("parent", "recipe", "digest", "dataset_digest"))
                 and all(_number(evaluation.get(k)) for k in ("mse", "baseline_mse"))
                 and type(evaluation.get("frames")) is int and evaluation["frames"] > 0)
    common = dict(**provenance, run_id=run["id"], frame_count=evaluation["frames"] if evaluated else None,
                  baseline_mse=evaluation["baseline_mse"] if evaluated else None)
    base = common["baseline_mse"]
    ratio = evaluation["mse"]/base if base else None
    candidate = dict(**common, id=train["digest"], name=train["recipe"], trained_at=train.get("trained_at"),
                     status="not_activated" if evaluated else "candidate",
                     mse=evaluation["mse"] if evaluated else None,
                     ratio_vs_baseline=ratio if _number(ratio) else None)
    if not evaluated:
        return [candidate]
    return [dict(**common, id=train["parent"], name=train["parent"], mse=base,
                 ratio_vs_baseline=1 if base else None, status="active" if run["simulated"] and train["parent"] == "hold-v1" else "candidate",
                 trained_at=None), candidate]


def catalog_policies(root, profile, simulated, *, title_for=None):
    """Only approved, completed corrections with matching provenance can count."""
    from .training import RECIPE

    policies = []
    eligible = 0
    for path in root.glob("*/run.json"):
        r = _read(path)
        if (path.is_symlink() or path.parent.is_symlink()
                or r.get("profile") != profile or r.get("id") != path.parent.name
                or r.get("simulated") is not simulated or r.get("measurement_source") == "fixture"
                or type(r.get("physical_accuracy_eligible")) is not bool
                or (simulated and r["physical_accuracy_eligible"])
                or r.get("approval") is not True or r.get("state") != "done"
                or not isinstance(r.get("parent_id"), str) or not r["parent_id"]
                or r["id"] == r["parent_id"]):
            continue
        source = dict(source="simulated" if simulated else "physical",
                      physical_accuracy_eligible=r["physical_accuracy_eligible"])
        try:
            export = _read(path.parent / "export.json")
            exported = (export.get("simulated") is simulated
                        and export.get("physical_accuracy_eligible") is r["physical_accuracy_eligible"]
                        and type(export.get("frames")) is int and export["frames"] > 0
                        and isinstance(export.get("digest"), str) and bool(export["digest"]))
            # Count a completed, recorded correction or a matching export receipt.
            # A bare History row does not establish the existence of training data.
            replay = path.parent / "replay.json"
            if exported or (r.get("task_id") and r.get("proposal") and r.get("measured")
                            and not replay.is_symlink() and replay.is_file() and replay.stat().st_size):
                eligible += 1
            linked = _policies(path.parent, r, source, export=export)
            if not linked:
                continue
            # The simulator's residual checkpoint lives beside the receipts.
            # A deleted or replaced file must not advertise a usable artifact.
            if simulated and linked[-1]["name"] == RECIPE:
                weights = path.parent / "weights.json"
                if weights.is_symlink() or not weights.is_file():
                    continue
                digest = hashlib.sha256()
                with weights.open("rb") as stream:
                    for chunk in iter(lambda: stream.read(65536), b""):
                        digest.update(chunk)
                if digest.hexdigest() != linked[-1]["id"]:
                    continue
            # Only the candidate belongs to this correction. Keep the parent
            # checkpoint independent and do not copy whole runs into the catalog.
            if title_for is not None:
                linked[-1]["title"] = title_for(r)
            policies.extend(linked)
        except (OSError, OverflowError, TypeError, ValueError):
            continue
    return policies, eligible


def leaderboard(root, profile):
    records = {}
    # A selected proposal supersedes its comparison metric, using the same id.
    for paths in ((root / "metrics").glob("*.json"), root.glob("*/run.json")):
        for path in paths:
            r = _read(path)
            if (r.get("profile") == profile and type(r.get("simulated")) is bool
                    and type(r.get("physical_accuracy_eligible")) is bool
                    and not (r["simulated"] and r["physical_accuracy_eligible"])
                    and r.get("id") == (path.parent.name if path.name == "run.json" else path.stem)):
                records[r["id"]] = r
    def source_of(r):
        return "simulated" if r["simulated"] or r.get("measurement_source") == "fixture" else "physical"

    corrected = {(r["parent_id"], source_of(r)) for r in records.values()
                 if isinstance(r.get("parent_id"), str) and r.get("approval") is True and r.get("state") == "done"}
    groups = defaultdict(list)
    policies = []
    for r in records.values():
        source = source_of(r)
        eligible = r["physical_accuracy_eligible"]
        if r.get("parent_id"):
            policies.extend(_policies(root / r["id"], r, dict(source=source, physical_accuracy_eligible=eligible)))
            continue
        spec = r.get("model")
        if isinstance(spec, dict) and isinstance(spec.get("model"), str) and isinstance(destination(spec), str):
            groups[source, eligible, spec["model"], destination(spec)].append(r)
    models = []
    for (source, eligible, model, dest), rows in sorted(groups.items()):
        latencies = [r["latency_s"] for r in rows if _number(r.get("latency_s"))]
        tasks = [r for r in rows if r.get("mode") == "task" and r.get("error_code") != "readiness_dropped"]
        models.append(dict(source=source, physical_accuracy_eligible=eligible, model=model,
                           destination=dest, requests=len(rows), eligible_requests=len(tasks),
                           valid_proposals=sum(bool(r.get("proposal")) or r.get("state") == "proposed" for r in tasks),
                           approved=sum(r.get("approval") is True for r in tasks),
                           corrected=sum((r["id"], source) in corrected for r in tasks),
                           rejected=sum(r.get("state") == "rejected" for r in tasks),
                           median_latency_s=statistics.median(latencies) if latencies else None,
                           readiness_drops=sum(r.get("error_code") == "readiness_dropped" for r in rows)))
    return dict(policies=sorted(policies, key=lambda x: (x["source"], x["run_id"])), models=models)
