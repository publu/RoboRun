"""Data-only imagination jobs on the local station."""

from decimal import Decimal
import json
import re
from typing import Literal, TypedDict

from .vector_plan import validate_vector_plan

BASE = "/v1/imagination/jobs"


class Consent(TypedDict):
    paid: bool
    image_transfer: bool
    max_cost_usd: float


class Job(TypedDict):
    id: str
    status: Literal["queued", "running", "cancelling", "cancelled", "succeeded", "failed", "unknown"]
    stage: Literal["goal", "video", "check", "vectorize"]
    request_id: str


class Result(TypedDict):
    verified: Literal[True]
    vector_plan: dict


def valid_cap(cap):
    return type(cap) in (int, float) and 0 < cap <= 1000 and Decimal(str(cap)) * 1000000 % 1 == 0


def submit(robot, prompt, side, consent, request_id):
    from .client import RobotError

    if (
        not isinstance(prompt, str)
        or not prompt.strip()
        or len(prompt) > 500
        or side not in ("left", "right")
        or not isinstance(request_id, str)
        or not re.fullmatch("[a-zA-Z0-9_-]{1,128}", request_id)
        or type(consent) != dict
        or set(consent) != {"paid", "image_transfer", "max_cost_usd"}
        or consent["paid"] is not True
        or consent["image_transfer"] is not True
        or not valid_cap(consent["max_cost_usd"])
    ):
        raise RobotError(400, "invalid", "Check prompt, side, consent, price cap and request ID")
    body = dict(prompt=prompt, side=side, view="top", goal="flux", video="default", consent=consent)
    return request(robot, body=body, key=request_id)


def request(robot, jid=None, suffix="", body=None, key=None):
    from .client import RobotError

    path = BASE
    if key is None:
        if not isinstance(jid, str) or not re.fullmatch("[a-zA-Z0-9_-]{1,64}", jid):
            raise RobotError(400, "invalid", "Invalid job ID")
        path += "/" + jid + suffix
    try:
        headers = {"Idempotency-Key": key} if key else {}
        with robot._open("POST" if body is not None else "GET", path, body, headers) as response:
            raw = response.read(524289)
            if len(raw) > 524288 or response.status != (202 if body is not None else 200):
                raise ValueError
            data = json.loads(raw)
            if suffix == "/result":
                if set(data) != {"vector_plan", "verified"} or data["verified"] is not True:
                    raise ValueError
                size = response.headers.get("X-RoboRun-Source-Size", "")
                if not re.fullmatch(r"[1-9][0-9]{0,3}x[1-9][0-9]{0,3}", size):
                    raise ValueError
                width, height = map(int, size.split("x"))
                if max(width, height) > 4096:
                    raise ValueError
                validate_vector_plan(data["vector_plan"], image_size=(width, height))
            elif (
                set(data) != {"id", "request_id", "status", "stage"}
                or data["stage"] not in ("goal", "video", "check", "vectorize")
                or data["status"]
                not in ("queued", "running", "cancelling", "cancelled", "succeeded", "failed", "unknown")
                or any(not re.fullmatch("[a-zA-Z0-9_-]{1,64}", data[k]) for k in ("id", "request_id"))
                or (jid and data["id"] != jid)
            ):
                raise ValueError
            return data
    except RobotError as exc:
        if exc.status in (405, 501) or (key and exc.status == 404):
            raise RobotError(exc.status, "unsupported", "Station lacks imagination jobs") from None
        raise
    except (ValueError, TypeError, KeyError, RecursionError):
        raise RobotError(503, "invalid_response", "Invalid imagination response") from None


def cli(args):
    from .client import Robot, RobotError
    import sys

    robot = Robot()
    try:
        if args.operation == "submit":
            if not valid_cap(args.max_cost_usd):
                raise RobotError(400, "invalid", "Invalid USD cap")
            if not args.confirm:
                print(
                    json.dumps(
                        dict(
                            preview=True,
                            transfer="blurred top image and task",
                            side=args.side,
                            max_cost_usd=args.max_cost_usd,
                        )
                    )
                )
                return 0
            result = robot.imagine(
                args.prompt,
                side=args.side,
                request_id=args.request_id,
                consent=dict(paid=True, image_transfer=True, max_cost_usd=args.max_cost_usd),
            )
        else:
            result = {
                "status": robot.imagination_job,
                "cancel": robot.cancel_imagination,
                "result": robot.vector_plan,
            }[args.operation](args.id)
        print(json.dumps(result, allow_nan=False))
        return 0
    except RobotError as exc:
        print(exc.code, file=sys.stderr)
        return 1
    finally:
        robot.close()


def add_parser(sub):
    parser = sub.add_parser("imagine", help="preview or manage a private imagination job")
    parser.set_defaults(func=cli)
    commands = parser.add_subparsers(dest="operation", required=True)
    submit_parser = commands.add_parser("submit", allow_abbrev=False)
    submit_parser.add_argument("prompt")
    submit_parser.add_argument("--side", choices=["left", "right"], required=True)
    submit_parser.add_argument("--request-id", required=True)
    submit_parser.add_argument("--max-cost-usd", type=float, required=True)
    submit_parser.add_argument(
        "--confirm", action="store_true", help="allow image transfer and paid generation"
    )
    for name in ("status", "cancel", "result"):
        commands.add_parser(name).add_argument("id")
