"""Private, locally authenticated DAgger examples for the two simulators only."""
import hmac
import json
import math
import os
from pathlib import Path
import secrets
import stat

from roborun_sdk.attempts import OUTCOMES
from roborun_sdk.vlm import _validate

_LIMIT = 4 * 1024 * 1024
_FIELDS = {"wrist-sim": ("tool_x_mm", "opening_mm"), "forward-sim": ("x_m", "y_m", "yaw_rad")}


def feedback(observation):
    telemetry = observation["telemetry"]
    if telemetry["source"] != "simulated":
        raise ValueError("Expected simulator feedback")
    instance = observation["instance"]
    values = telemetry["odometry"] if instance == "forward-sim" else telemetry
    state = {name: values[name] for name in _FIELDS[instance]}
    state["tick"] = telemetry["tick"]
    state["frame"] = values["frame"]
    if instance == "wrist-sim":
        contact = observation.get("tactile", {}).get("contact")
        state["contact"] = "unknown" if contact is None else contact
    return state


def trial(result):
    before, after = result["before"], result["after"]
    if before["instance"] != after["instance"] or result["stopped"]:
        raise ValueError("Incomplete simulator action")
    return dict(instance=before["instance"], measurement_source="simulated",
                before=feedback(before), after=feedback(after), proposed=result["proposed"],
                executed=result["executed"], expert=result["expert"], outcome=None)


def _validate_rows(rows, robot):
    snapshot = robot.snapshot()
    instance = snapshot.instance
    if instance not in _FIELDS or not isinstance(rows, list) or not rows:
        raise ValueError("Expected simulator corrections")
    previous = -1
    for row in rows:
        if (not isinstance(row, dict) or set(row) != {"instance", "measurement_source", "before", "after",
                                                     "proposed", "executed", "expert", "outcome"}
                or row["instance"] != instance or row["measurement_source"] != "simulated"
                or row["expert"] is not True or row["outcome"] not in (*OUTCOMES, None)):
            raise ValueError("Invalid simulator correction")
        for field in ("proposed", "executed"):
            _validate(snapshot.tools, row[field])
        fields = _FIELDS[instance]
        expected = {"tick", "frame", *fields}
        if instance == "wrist-sim":
            expected.add("contact")
        for state in (row["before"], row["after"]):
            if (not isinstance(state, dict) or set(state) != expected
                    or state["frame"] != ("bench_base" if instance == "wrist-sim" else "odom")
                    or type(state["tick"]) is not int or state["tick"] < 0
                    or any(type(state[k]) not in (int, float) or not math.isfinite(state[k]) for k in fields)
                    or ("contact" in expected and state["contact"] != "unknown")):
                raise ValueError("Invalid simulator feedback")
        tick = row["before"]["tick"]
        if tick <= previous or row["after"]["tick"] != tick + 1:
            raise ValueError("Invalid simulator sequence")
        previous = tick


def _encode(value):
    return json.dumps(value, sort_keys=True, allow_nan=False, separators=(",", ":")).encode()


def _create(path, data):
    with os.fdopen(os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), "wb") as stream:
        os.fchmod(stream.fileno(), 0o600)
        stream.write(data)


def _read(path):
    with os.fdopen(os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK), "rb") as stream:
        info = os.fstat(stream.fileno())
        if (not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid()
                or stat.S_IMODE(info.st_mode) != 0o600 or info.st_size > _LIMIT):
            raise ValueError("Expected a private local file")
        return stream.read(_LIMIT + 1)


def _tag(payload, create=False):
    path = Path.home() / ".roborun" / "vlm-demo.key"
    if create:
        path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        try:
            _create(path, secrets.token_bytes(32))
        except FileExistsError:
            pass
    key = _read(path)
    if len(key) != 32:
        raise ValueError("Invalid local signing key")
    return hmac.digest(key, _encode(payload), "sha256").hex()


def save_corrections(path, rows, robot):
    """Write a new file. No model text, camera frames, approvals or provider configuration."""
    _validate_rows(rows, robot)
    payload = dict(format="vlm-demo-v1", corrections=rows)
    data = _encode(dict(payload=payload, tag=_tag(payload, create=True))) + b"\n"
    if len(data) > _LIMIT:
        raise ValueError("Too many corrections")
    _create(path, data)


def load_corrections(path, robot):
    """Verify the whole file before exposing any action. Never execute it."""
    try:
        data = _read(path)
        envelope = json.loads(data)
        payload = envelope["payload"]
        if (data != _encode(envelope) + b"\n" or set(envelope) != {"payload", "tag"}
                or set(payload) != {"format", "corrections"} or payload["format"] != "vlm-demo-v1"
                or not hmac.compare_digest(envelope["tag"], _tag(payload))):
            raise ValueError
        rows = payload["corrections"]
        _validate_rows(rows, robot)
        return rows
    except (ValueError, TypeError, KeyError, OSError, OverflowError, RecursionError):
        raise ValueError("Invalid, untrusted or incompatible correction file") from None
