"""Alignment is by source time. Missing ticks remain missing."""


def compare(rollout, actual):
    """Align measured source_s to start_s on the recorded instance.

    Supply instance, calibration_id, start_s and ordered samples with instance,
    source_s, side, tool_xyz_m and q_rad. Flag lost records with valid=False.
    A changed instance ends the comparable interval. Joint error is the L2 norm.
    """
    import math
    from .kinematics import camera, array, project, require, digest
    from ..vector_plan import vector_digest

    from .kinematics import provenance_digest

    require(provenance_digest(rollout) == rollout["provenance_digest"])
    require(digest(rollout["cameras"]) == rollout["camera_digest"])
    c = rollout["cameras"]["top"]
    plan = rollout["imagined"]
    require(
        vector_digest(plan, image_size=camera(c)) == rollout["vector_digest"]
        and plan["calibration_id"] == rollout["calibration_id"]
    )
    path = rollout["trajectory"]
    rows = rollout["samples"]
    require(path["samples"] == rows and digest(path) == rollout["trajectory_digest"])
    hz = path["hz"]
    measured = {}
    if actual is not None:
        require(
            actual["instance"] == rollout["instance"]
            and actual["calibration_id"] == rollout["calibration_id"]
        )
        start = actual["start_s"]
        require(math.isfinite(start) and len(actual["samples"]) <= 100000)
        prev = -math.inf
        for a in actual["samples"]:
            t = a["source_s"] - start
            require(math.isfinite(t) and t > prev)
            prev = t
            if a["instance"] != actual["instance"]:
                break
            k = round(t * hz)
            require(type(a.get("valid", True)) is bool)
            if 0 <= k < len(rows) and abs(k - t * hz) < 0.5 and a.get("valid", True):
                require(k not in measured and a["side"] == plan["side"])
                array(a["tool_xyz_m"], (3,))
                array(a["q_rad"], (7,))
                measured[k] = a

    def stats(pairs):
        good = [(e, t) for t, e in pairs if e is not None]
        peak = max(good, key=lambda x: x[0]) if good else (None, None)
        return dict(
            coverage=len(good) / len(pairs),
            rms=math.sqrt(sum(e * e for e, t in good) / len(good)) if good else None,
            peak=peak[0],
            peak_t_s=peak[1],
            gaps_s=[t for t, e in pairs if e is None],
        )

    trace = []

    def pixels(mapping, key):
        pairs = []
        for j, tr in enumerate(plan["trace"]):
            t = tr["t_s"]
            k = round(t * hz)
            row = mapping.get(k) if abs(k - t * hz) < 0.5 else None
            uv = project(c, row["tool_xyz_m"]) if row else None
            if key == "planned":
                trace.append(dict(t_s=t, imagined=tr["uv_px"], actual=None))
            trace[j][key] = uv
            pairs.append(
                (t, math.dist(uv, tr["uv_px"]) if tr["valid"] and uv else None)
            )
        return stats(pairs)

    out = dict(
        label="imagined clip trace",
        trace=trace,
        planned_px=pixels(dict(enumerate(rows)), "planned"),
        actual=None,
    )
    require(out["planned_px"]["coverage"] > 0)
    if actual is not None:

        def errors(field, scale):
            return stats(
                [
                    (
                        r["t_s"],
                        scale * math.dist(r[field], measured[i][field])
                        if i in measured
                        else None,
                    )
                    for i, r in enumerate(rows)
                ]
            )

        out["actual"] = dict(
            tool_mm=errors("tool_xyz_m", 1000),
            joint_rad=errors("q_rad", 1),
            imagined_px=pixels(measured, "actual"),
        )
    return out
