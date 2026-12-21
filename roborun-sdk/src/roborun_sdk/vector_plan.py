"""Closed, data-only table trajectories. Validation grants no execution authority."""
import hashlib
import json
import math
import re


def _require(ok):
    if not ok:
        raise ValueError("Invalid vector plan")


def _object(value, keys):
    _require(type(value) is dict and value.keys() == set(keys.split()))


def _number(x, low, high):
    _require(type(x) in (int, float) and low <= x <= high)
    return x


def _array(value, least, most):
    _require(type(value) is list and least <= len(value) <= most)
    return value


def _vector(value, size):
    return [_number(x, -1e6, 1e6) for x in _array(value, size, size)]


def validate_vector_plan(plan: dict, *, image_size: tuple = (640, 480)) -> dict:
    """Validate against the source (width, height), defaulting to the fixture size."""
    width, height = image_size
    for dim in image_size:
        _require(type(dim) is int and 0 < dim <= 65536)
    _object(plan, "schema id job_id observation_id calibration_id frame side duration_s waypoints events warnings trace")
    _require(plan["schema"] == "roborun.vector_plan/1" and plan["frame"] == "table")
    _require(plan["side"] in ("left", "right"))
    for field in ("id", "job_id", "observation_id", "calibration_id"):
        value = plan[field]
        _require(type(value) is str and re.fullmatch(r"[A-Za-z0-9_-]{1,64}", value))
    for code in _array(plan["warnings"], 0, 32):
        _require(type(code) is str and re.fullmatch(r"[a-zA-Z][a-zA-Z0-9_]{0,63}", code))
    duration = _number(plan["duration_s"], 0, 15)
    for field, keys, minimum, maximum in (
        ("waypoints", "t_s xyz_m quat_xyzw confidence", 2, 128),
        ("events", "t_s gripper_open", 0, 128),
        ("trace", "t_s uv_px valid", 1, 4096),
    ):
        previous = -1
        for row in _array(plan[field], minimum, maximum):
            _object(row, keys)
            t = _number(row["t_s"], 0, duration)
            _require(t > previous)
            previous = t
            if field == "waypoints":
                _vector(row["xyz_m"], 3)
                q = _vector(row["quat_xyzw"], 4)
                _require(abs(math.sqrt(sum(x*x for x in q)) - 1) <= 1e-6)
                _number(row["confidence"], 0, 1)
            elif field == "events":
                _number(row["gripper_open"], 0, 1)
            else:
                _require(type(row["valid"]) is bool)
                if row["valid"]:
                    u, v = _vector(row["uv_px"], 2)
                    _require(0 <= u < width and 0 <= v < height)
                else:
                    _require(row["uv_px"] is None)
    _require(plan["waypoints"][0]["t_s"] == 0 and plan["waypoints"][-1]["t_s"] == duration)
    return plan


def vector_digest(plan: dict, **kwargs) -> str:
    validated = validate_vector_plan(plan, **kwargs)
    wire = json.dumps(validated, sort_keys=True, separators=(",", ":"), allow_nan=False)
    return hashlib.sha256(wire.encode("ascii")).hexdigest()
