"""Version 1 of the local training contract."""

import http.client
import json
import re

from .dagger_export import check, identifier

BASE = "/v1/finetunes"
RECIPE = "residual-bc-v1"
ROOT = "hold-v1"
ID = "[0-9a-f]{32}"
STATES = [
    "queued",
    "running",
    "cancelling",
    "cancelled",
    "succeeded",
    "failed",
    "unknown",
]


def validate(body, key):
    check(
        type(body) is dict
        and set(body)
        == {
            "dataset_id",
            "manifest_digest",
            "round_id",
            "base_policy",
            "recipe",
            "seed",
            "consent",
        }
    )
    check(re.fullmatch("[a-zA-Z0-9_-]{1,128}", key or ""))
    check(identifier(body["dataset_id"]) == body["manifest_digest"])
    check(re.fullmatch("[a-zA-Z0-9_.-]{1,64}", body["round_id"]))
    check(body["base_policy"] == ROOT or re.fullmatch(ID, body["base_policy"]))
    check(
        body["recipe"] == RECIPE
        and type(body["seed"]) is int
        and 0 <= body["seed"] < 2**32
    )
    c = body["consent"]
    check(type(c) is dict and set(c) == {"upload", "paid", "max_cost_usd"})
    cap = c["max_cost_usd"]
    check(type(cap) in (float, int) and 0.000001 <= cap <= 1000000)
    if c["upload"] is not True or c["paid"] is not True:
        raise PermissionError
    return cap


def job(data, detail=False):
    fields = {"id", "status", "stage", "request_id"}
    if detail:
        fields.update(("candidate_id", "dataset_id", "metrics", "cost"))
        identifier(data["dataset_id"])
        check(data["candidate_id"] is None or re.fullmatch(ID, data["candidate_id"]))
        check(type(data["cost"]) in (int, float) and 0 <= data["cost"] <= 1000000)
        if data["status"] == "succeeded":
            check(data["candidate_id"] == data["id"] and data["metrics"] is not None)
            metrics(data["metrics"])
        else:
            check(data["candidate_id"] is None and data["metrics"] is None)
    check(set(data) == fields and data["stage"] == data["status"] in STATES)
    check(all(re.fullmatch(ID, data[k]) for k in ("id", "request_id")))
    return data


def metrics(data):
    check(set(data) == {"candidate", "parent", "counters"})
    for name in ("candidate", "parent"):
        result = data[name]
        check(
            set(result) == {"mae", "violations", "shadow"}
            and type(result["mae"]) is list
            and len(result["mae"]) == 16
        )
        check(all(type(x) in (float, int) and 0 <= x <= 100 for x in result["mae"]))
        check(set(result["shadow"]) == {"frames", "violations"})
        check(
            all(
                type(x) is int and 0 <= x <= 1000000
                for x in [result["violations"], *result["shadow"].values()]
            )
        )
        frames = result["shadow"]["frames"]
        check(0 <= result["violations"] <= result["shadow"]["violations"] <= frames)
        check(frames > 0 and frames == data["parent"]["shadow"]["frames"])
    c = data["counters"]
    check(
        set(c)
        == {
            "count",
            "total_ms",
            "peak_ms",
            "last_ms",
            "latency_ms",
            "timeouts",
            "drops",
            "fallbacks",
        }
    )
    check(all(type(x) in (float, int) and 0 <= x <= 1e15 for x in c.values()))


def request(robot, jid=None, cancel=False, body=None, key=None):
    from .client import RobotError

    path = BASE
    if jid is None:
        validate(body, key)
    else:
        check(re.fullmatch(ID, jid))
        path += "/" + jid
        if cancel:
            path += "/cancel"
            body = {}
    headers = {"Idempotency-Key": key} if key else {}
    try:
        with robot._open(
            "GET" if body is None else "POST", path, body, headers
        ) as response:
            raw = response.read(16385)
            check(
                len(raw) <= 16384 and response.status == (200 if body is None else 202)
            )
            def unique(pairs):
                obj = dict(pairs)
                check(len(obj) == len(pairs))
                return obj

            data = job(json.loads(raw, object_pairs_hook=unique), body is None)
            check(jid is None or jid == data["id"])
            return data
    except RobotError as exc:
        raise RobotError(exc.status, "training", "Training request rejected or unavailable") from None
    except (OSError, http.client.HTTPException, ValueError, TypeError, KeyError,
            AttributeError, OverflowError, RecursionError):
        raise RobotError(503, "invalid", "Invalid training response") from None


def command(args):
    import sys

    from .client import Robot, RobotError

    try:
        return run_command(args, Robot())
    except (RobotError, ValueError, PermissionError, TypeError):
        print("Training request rejected or unavailable.", file=sys.stderr)
        return 1


def run_command(args, robot):
    if args.action == "submit":
        data = robot.finetune(
            args.dataset_id,
            manifest_digest=args.manifest_digest,
            round_id=args.round_id,
            base_policy=args.base_policy,
            recipe=args.recipe,
            seed=args.seed,
            request_id=args.request_id,
            consent={
                "upload": args.upload,
                "paid": args.paid,
                "max_cost_usd": args.max_cost_usd,
            },
        )
    elif args.action == "status":
        data = robot.finetune_job(args.id)
    else:
        data = robot.cancel_finetune(args.id)
    print(json.dumps(data, sort_keys=True))


def add_parser(sub):
    actions = sub.add_parser(
        "finetune", help="Manage supervised training jobs"
    ).add_subparsers(dest="action", required=True)
    submit = actions.add_parser("submit")
    for name in (
        "dataset-id",
        "manifest-digest",
        "round-id",
        "base-policy",
        "request-id",
    ):
        submit.add_argument("--" + name, required=True)
    submit.add_argument("--recipe", default=RECIPE, choices=[RECIPE])
    submit.add_argument("--seed", type=int, required=True)
    submit.add_argument("--max-cost-usd", type=float, required=True)
    for name in ("upload", "paid"):
        submit.add_argument("--" + name, action="store_true", required=True)
    submit.set_defaults(func=command)
    for name in ("status", "cancel"):
        parser = actions.add_parser(name)
        parser.add_argument("id")
        parser.set_defaults(func=command)


def policy_id(value):
    if value != ROOT and (not isinstance(value, str) or not re.fullmatch(ID, value)):
        raise ValueError("Expected a policy ID or hold-v1")
    return value


def valid_evaluation(report, pid):
    from .dagger_export import digest
    try:
        check(report["candidate_id"] == pid)
        identifier(report["evaluation_digest"])
        if pid == ROOT:
            return len(report) == 2
        check(len(report) == 7 and re.fullmatch("[a-zA-Z0-9_.-]{1,64}", report["round_id"]))
        identifier(report["dataset_id"])
        identifier(report["model_digest"])
        policy_id(report["parent"])
        metrics(report["metrics"])
        return report["evaluation_digest"] == digest({
            k: v for k, v in report.items() if k != "evaluation_digest"})
    except (KeyError, TypeError, ValueError, AttributeError):
        return False
