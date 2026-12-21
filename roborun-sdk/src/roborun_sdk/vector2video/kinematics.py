"""Offline model protocol by example. Units are metres, radians and seconds."""

from copy import deepcopy
import hashlib
import json
import math
import secrets
import numpy as np
from scipy.spatial.transform import Rotation
from ..vector_plan import vector_digest


def digest(x):
    return hashlib.sha256(
        json.dumps(x, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()
    ).hexdigest()


def provenance_digest(r):
    """Detect inconsistent artifact metadata. Signed input verification stays upstream."""
    keys = ("vector_id", "vector_digest", "model_digest", "calibration_id",
            "trajectory_digest", "camera_digest", "observation_digest", "instance")
    return digest([{k: r[k] for k in keys}, r.get("provenance")])


def require(ok):
    if not ok:
        raise ValueError("Invalid geometry or infeasible trajectory")


def array(value, shape):
    a = np.asarray(value)
    require(a.shape == shape and a.dtype.kind in "ifu" and np.isfinite(a).all())
    return a.astype(float)


def transform(value):
    a = array(value, (4, 4))
    r = a[:3, :3]
    require(
        np.array_equal(a[3], [0, 0, 0, 1])
        and np.max(abs(r.T @ r - np.eye(3))) < 1e-7
        and np.linalg.det(r) > 0
    )
    return a


def camera(c):
    require(set(c) == {"size", "intrinsics", "base_to_camera"})
    w, h = c["size"]
    require(all(type(i) == int and 0 < i <= 4096 for i in (w, h)))
    fx, fy, cx, cy = array(c["intrinsics"], (4,))
    require(fx > 0 and fy > 0 and 0 <= cx < w and 0 <= cy < h)
    transform(c["base_to_camera"])
    return w, h


def project(c, xyz):
    fx, fy, cx, cy = c["intrinsics"]
    x, y, z = np.asarray(c["base_to_camera"])[:3] @ np.r_[array(xyz, (3,)), 1.0]
    require(z > 0)
    return array([fx * x / z + cx, fy * y / z + cy], (2,)).tolist()


class SyntheticModel:
    """Ideal Cartesian test rig with three linear coordinates and a rotation vector."""

    hz = 100
    bounds = np.array([[-4] * 7 + [0], [4] * 7 + [2]])
    velocity = [2] * 8
    acceleration = [8] * 8

    def __init__(self, config):
        require(
            set(config)
            == {"schema", "calibration_id", "table_to_base", "cameras", "jaw_rad"}
            and config["schema"] == "roborun.synthetic/1"
        )
        self.config = config
        self.model_digest = digest(config)

    def ik(self, xyz, r, seed, g):
        return np.r_[xyz, Rotation.from_matrix(r).as_rotvec(), 0]

    def fk(self, p):
        return p[:3], Rotation.from_rotvec(p[3:6]).as_quat()

    def check(self, p, other):
        require(p[2] >= 0 and np.linalg.norm(p[:3] - other[:3]) > 0.01)

    def segment(self, a, b, d):
        return lambda t: (
            a + (b - a) * (t / d) ** 3 * (10 - 15 * t / d + 6 * (t / d) ** 2)
        )


def build(plan, model, obs):
    plan = deepcopy(plan)
    cfg = model.config
    cams = deepcopy(cfg["cameras"])
    require(set(cams) <= {"top", "front", "right"} and "top" in cams)
    for c in cams.values():
        camera(c)
    size = camera(cams["top"])
    source = vector_digest(plan, image_size=size)
    require(any(r["valid"] for r in plan["trace"]))
    require(
        plan["calibration_id"] == obs["calibration_id"] == cfg["calibration_id"]
        and plan["observation_id"] == obs["observation_id"]
    )
    table = transform(cfg["table_to_base"])
    side = plan["side"]
    start = array(obs["arms"][side], (8,))
    other = array(obs["arms"][{"left": "right", "right": "left"}[side]], (8,))
    lo, hi = array(model.bounds, (2, 8))
    v = array(model.velocity, (8,))
    acc = array(model.acceleration, (8,))
    require(np.all(v > 0) and np.all(acc > 0))
    jaw = array(cfg["jaw_rad"], (2,))
    require(jaw[0] != jaw[1] and np.all((lo[-1] <= jaw) & (jaw <= hi[-1])))
    hz = model.hz
    require(type(hz) == int and 20 <= hz <= 1000)

    def tick(t):
        require(abs(t * hz - round(t * hz)) < 1e-7)
        return round(t * hz)

    events = {tick(e["t_s"]): e["gripper_open"] for e in plan["events"]}
    require(events.keys() <= {tick(w["t_s"]) for w in plan["waypoints"]})
    samples = []
    segments = []
    previous = start
    velocity = np.zeros(8)
    last = 0
    for i, w in enumerate(plan["waypoints"]):
        end = tick(w["t_s"])
        xyz = table[:3] @ np.r_[w["xyz_m"], 1.0]
        r = table[:3, :3] @ Rotation.from_quat(w["quat_xyzw"]).as_matrix()
        g = (
            previous[-1]
            if end not in events
            else jaw[0] + events[end] * (jaw[1] - jaw[0])
        )
        target = start.copy()
        if i:
            target = np.r_[array(model.ik(xyz, r, previous[:7], g), (7,)), g]
            d = (end - last) / hz
            require(d >= 0.05)
            # Exact peak derivatives of the shared rest-to-rest quintic.
            delta = abs(target - previous)
            require(
                np.all(delta * 1.875 / d <= v)
                and np.all(delta * 10 / math.sqrt(3) / d**2 <= acc)
            )
            evaluate = model.segment(previous, target, d)
            require(np.allclose(evaluate(0), previous, rtol=0, atol=1e-10))
            segments.append(
                dict(start=last, end=end, a=previous.tolist(), b=target.tolist())
            )
        else:
            require(abs(g - start[-1]) < 1e-9)
        for k in range(last + int(i > 0), end + 1):
            p = array(evaluate((k - last) / hz) if i else start, (8,))
            require(np.all((lo <= p) & (p <= hi)))
            speed = (p - previous) * hz
            require(
                np.all(abs(speed) <= v) and np.all(abs(speed - velocity) * hz <= acc)
            )
            model.check(p, other)
            x, q = model.fk(p)
            x, q = array(x, (3,)), array(q, (4,))
            require(abs(np.linalg.norm(q) - 1) < 1e-6)
            samples.append(
                dict(
                    t_s=k / hz,
                    side=side,
                    q_rad=p[:7].tolist(),
                    gripper_rad=float(p[7]),
                    tool_xyz_m=x.tolist(),
                    quat_xyzw=q.tolist(),
                )
            )
            previous, velocity = p, speed
        require(
            np.max(abs(previous - target)) < 1e-9
            and np.linalg.norm(x - xyz) <= 0.001
            and Rotation.from_matrix(
                r @ Rotation.from_quat(q).as_matrix().T
            ).magnitude()
            < 0.01
        )
        last = end
    require(np.all(abs(velocity) * hz <= acc))
    path = dict(
        schema="roborun.quintic/1", hz=hz, side=side, segments=segments, samples=samples
    )
    result = dict(
        schema="roborun.rollout/1",
        id=secrets.token_hex(16),
        vector_id=plan["id"],
        model_digest=model.model_digest,
        calibration_id=plan["calibration_id"],
        trajectory_digest=digest(path),
        feasible=True,
        violations=[],
        samples=samples,
        views={},
        trajectory=path,
        cameras=cams,
        camera_digest=digest(cams),
        instance=obs["instance"],
        imagined=plan,
        vector_digest=source,
        observation_digest=digest(obs),
    )
    result["provenance_digest"] = provenance_digest(result)
    return result
