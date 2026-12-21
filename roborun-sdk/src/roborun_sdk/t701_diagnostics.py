"""T701-HT encoder-space checks. Diagnostics only, never authorize motion."""
import math

RIGHT = ((-1.6581, 3.0543), (-.2793, 3.4208), (-1.5708, 1.5708),
         (-1.0472, 2.2689), (-1.3614, 1.3614), (-.7854, .7854), (-3.14, 0))
LIMITS = {"right": RIGHT, "left": tuple((-hi, -lo) for lo, hi in RIGHT)}
RECOVERY = [
    "On site, secure the work area and inspect the arm, encoder zero and cable routing with the controller disabled.",
    "Investigate both arms, including any stored right joint warning and left clearance discrepancy. Verify encoder registration, both table references and actual clearances on site. Model geometry cannot establish contact or a safe recovery direction.",
    "Have the hardware operator verify both arms released, CAN OK, all 8 motors fresh (<100 ms), fault-free and stationary (<0.035 rad/s), joints inside command limits and gripper within 0–2.1 rad.",
    "Review the original fault locally. Only the on-site operator may acknowledge the matching fault and controller instance via the commissioned controls. If unavailable or recurring, keep disabled and escalate to service.",
    "Recheck table registration, collision guards and tactile readiness before separately authorizing any motion."
]


def table_geometry(arm):
    """Signed model clearance. The -35 mm test applies to inactive teleop entry."""
    fields = ("low_z_mm", "table_z_mm")
    invalid = [k for k in fields if type(arm.get(k)) not in (int, float)
               or not math.isfinite(arm[k])]
    clearance = None if invalid else arm["low_z_mm"] - arm["table_z_mm"]
    if clearance is not None and not math.isfinite(clearance):
        invalid = list(fields)
        clearance = None
    if invalid:
        state = "unknown"
        detail = "Table clearance unknown · missing or invalid " + ", ".join(invalid)
    else:
        state = "below_threshold" if clearance < -35 else "below_reference" if clearance < 0 else "measured"
        detail = f"Model table clearance {clearance:+.2f} mm"
        if state == "below_threshold":
            detail += " · below -35 mm inactive teleop threshold"
        elif state == "below_reference":
            detail += " · below table reference"
    return dict(clearance_mm=clearance, state=state, invalid_fields=invalid,
                threshold_mm=-35, detail=detail)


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
        geometry = table_geometry(arm)
        needs_review = error or violations or len(checks) != 7 or geometry["state"] != "measured"
        result[side] = dict(last_error=error, checks=checks, detail=detail,
                            geometry=geometry, recovery=RECOVERY if needs_review else [])
    return result
