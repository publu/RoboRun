"""T701-HT encoder-space checks. Diagnostics only, never authorize motion."""
import math

RIGHT = ((-1.6581, 3.0543), (-.2793, 3.4208), (-1.5708, 1.5708),
         (-1.0472, 2.2689), (-1.3614, 1.3614), (-.7854, .7854), (-3.14, 0))
LIMITS = {"right": RIGHT, "left": tuple((-hi, -lo) for lo, hi in RIGHT)}
RECOVERY = [
    "On site, secure the work area and inspect the arm, encoder zero and cable routing with the controller disabled.",
    "Have the hardware operator verify both arms released, CAN OK, all 8 motors fresh (<100 ms), fault-free and stationary (<0.035 rad/s), joints inside command limits and gripper within 0–2.1 rad.",
    "Review the original fault locally. Only the on-site operator may acknowledge the matching fault and controller instance via the commissioned controls. If unavailable or recurring, keep disabled and escalate to service.",
    "Recheck table registration, collision guards and tactile readiness before separately authorizing any motion."
]


def diagnose(arms, manipulator):
    result = {}
    for side, limits in LIMITS.items():
        arm = arms.get(side) or {}
        rows = arm.get("motors") or []
        error = ((manipulator or {}).get(side) or {}).get("last_error")
        checks = []
        for i, (lo, hi) in enumerate(limits, 1):
            row = next((m for m in rows if m.get("id") == i), {})
            q = row.get("encoder_rad")
            if type(q) not in (float, int) or not math.isfinite(q) or not row.get("fresh"):
                continue
            low, high = lo + .015, hi - .015
            checks.append(dict(joint=i, encoder_rad=q, command_rad=[low, high],
                               sample_rad=[low-.01, high+.01],
                               sample_ok=low-.01 <= q <= high+.01,
                               command_ok=low <= q <= high))
        violations = [j for j in checks if not j["sample_ok"]]
        if violations:
            detail = ", ".join(f"J{j['joint']} {j['encoder_rad']:.5f} rad outside {j['sample_rad']}" for j in violations)
        elif len(checks) != 7:
            detail = "Incomplete encoder feedback"
        else:
            detail = "All seven current encoders within sample limits"
        if error and error.endswith("joint out of limits"):
            detail += ". Stored encoder warning from _sample, triggering joint unavailable in last_error"
        result[side] = dict(last_error=error, checks=checks, detail=detail,
                            recovery=RECOVERY if error or violations or len(checks) != 7 else [])
    return result
