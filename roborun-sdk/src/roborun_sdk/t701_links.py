"""Optional display geometry from a station's local T701-HT model.

Only the vendor's axis-aligned, zero-origin-rotation chain is supported. This
module is independent of command validation, collision checking and approvals.
"""
import math
from pathlib import Path
from xml.etree import ElementTree

TOOL_OFFSET_M = .11315


def _vector(values, count):
    return (isinstance(values, list) and len(values) == count
            and all(type(x) in (int, float) and math.isfinite(x) for x in values))


class Chain(list):
    """URDF rotations with corresponding encoder-space joint limits."""

    def __init__(self):
        super().__init__()
        self.limits = []


def _chain(root, robot, side):
    import yaml

    params = root / "T701-HT_robot_param" / f"T701-HT_{side}.yaml"
    kin = yaml.safe_load(params.read_text(encoding="utf-8"))["kinematics"]
    names = [f"{side[0]}_joint{i}" for i in range(1, 8)]
    signs = kin["joint_signs"]
    if kin["joint_names"] != names or not _vector(signs, 7) or any(abs(x) != 1 for x in signs):
        raise ValueError("Unsupported encoder mapping")

    parent = "base_link"
    chain = Chain()
    for i, (name, sign) in enumerate(zip(names, signs), 1):
        joint, = robot.findall(f"joint[@name='{name}']")
        child = f"{side[0]}_link{i}"
        origin = joint.find("origin")
        xyz = list(map(float, origin.get("xyz").split()))
        axis = list(map(float, joint.find("axis").get("xyz").split()))
        if (joint.get("type") != "revolute" or joint.find("parent").get("link") != parent
                or joint.find("child").get("link") != child or not _vector(xyz, 3)
                or list(map(float, origin.get("rpy", "0 0 0").split())) != [0, 0, 0]
                or sorted(map(abs, axis)) != [0, 0, 1]):
            raise ValueError("Unsupported joint geometry")
        k = next(j for j, x in enumerate(axis) if x)
        chain.append((xyz, k, sign * axis[k]))
        limit = joint.find("limit")
        if limit is not None:
            lo, hi = (float(limit.get(key, "nan")) for key in ("lower", "upper"))
            if math.isfinite(lo) and math.isfinite(hi) and lo < hi:
                chain.limits.append((name, *sorted((sign*lo, sign*hi))))
        parent = child
    return chain


def load_model(directory):
    """Load only an explicitly configured local model, once at adapter startup."""
    if not directory:
        return None
    try:
        root = Path(directory).expanduser()
        robot = ElementTree.parse(root / "T701-HT_URDF/urdf/T701-HT.urdf").getroot()
        return {side: _chain(root, robot, side) for side in ("left", "right")}
    except Exception:
        # Optional model and parser failures must never disable review or STOP.
        return None


def envelope(chain, workspace):
    """Conservative reach box clipped to the planner envelope, not an IK test."""
    origin = chain[0][0]
    radius = TOOL_OFFSET_M + sum(math.hypot(*xyz) for xyz, _, _ in chain[1:])
    return [[max(x-radius, lo), min(x+radius, hi)] for x, (lo, hi) in zip(origin, workspace)]


def landmarks(chain, arm):
    """Return link 2, 4 and 7 origins and verified TCP in the URDF base frame."""
    angles, tool = arm.get("joints_rad"), arm.get("tool_pos_m")
    if arm.get("ok") is not True or not _vector(angles, 7) or not _vector(tool, 3):
        return None
    # Basis columns map local coordinates to base coordinates. Each revolute
    # joint rotates just the two columns perpendicular to its local axis.
    basis = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]]
    point = [0., 0., 0.]
    points = []
    for i, ((xyz, axis, sign), angle) in enumerate(zip(chain, angles), 1):
        point = [x + sum(v * t for v, t in zip(row, xyz)) for x, row in zip(point, zip(*basis))]
        if i in (2, 4, 7):
            points.append(point)
        a, b = (axis + 1) % 3, (axis + 2) % 3
        c, s = math.cos(angle * sign), math.sin(angle * sign)
        u, v = basis[a], basis[b]
        basis[a] = [c*x + s*y for x, y in zip(u, v)]
        basis[b] = [c*y - s*x for x, y in zip(u, v)]
    tcp = [x + TOOL_OFFSET_M * direction for x, direction in zip(point, basis[0])]
    # Native tool coordinates are rounded to five decimal places in metres.
    if not math.dist(tcp, tool) <= 1e-5:
        return None
    return points + [tool.copy()]
