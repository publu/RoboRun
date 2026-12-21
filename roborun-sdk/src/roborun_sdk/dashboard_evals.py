"""Read local evidence only. Scores belong to a run and its particular holdout."""
from collections import defaultdict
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
    except (OSError, ValueError):
        return {}


def _number(x):
    return type(x) in (float, int) and x >= 0 and math.isfinite(x)


def _policies(folder, run, provenance):
    train = _read(folder / "train.json")
    evaluation = _read(folder / "eval.json")

    def matches(record):
        return (record.get("simulated") is run["simulated"]
                and record.get("physical_accuracy_eligible") is run["physical_accuracy_eligible"])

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
