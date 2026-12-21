"""Review-only tool paths. Display samples never feed trajectory generation."""

import json

import io
import hashlib
from ..sim_video import TAGS


def validate(views, fps):
    if (
        type(views) not in (list, tuple)
        or not 1 <= len(views) <= 3
        or not all(v in ("top", "front", "right") for v in views)
        or len(set(views)) != len(views)
        or type(fps) != int
        or not 1 <= fps <= 60
    ):
        raise ValueError("Invalid views or fps")


def render(r, views, fps):
    import av
    import cv2
    import numpy as np
    from .kinematics import project, digest, require, camera
    from scipy.spatial.transform import Rotation

    from .kinematics import provenance_digest

    require(provenance_digest(r) == r["provenance_digest"])
    validate(views, fps)
    videos = {}
    rows = r["samples"]
    # A saved planned.json can be rendered alone, without the imagined clip.
    path = r.get("trajectory") or {
        k: r[k] for k in ("schema", "hz", "side", "segments", "samples")
    }
    require(digest(path) == r["trajectory_digest"] and path["samples"] == rows)
    require(digest(r["cameras"]) == r["camera_digest"])
    camera(r["cameras"]["top"])
    count = ((len(rows) - 1) * fps + path["hz"] - 1) // path["hz"]
    trace = []
    if "imagined" in r:
        from .diff import compare

        trace = compare(r, None)["trace"]
    for role in views:
        c = r["cameras"].get(role)
        label = role + (" calibrated" if c else " virtual")

        def screen(x):
            if c:
                u, v = project(c, x)
                w, h = c["size"]
                return round(640 * u / w), round(480 * v / h)
            return round(320 + 350 * x[1 if role == "front" else 0]), round(
                370 - 350 * x[2]
            )

        points = [screen(row["tool_xyz_m"]) for row in rows]
        canvas = np.full((480, 640, 3), (27, 22, 17), np.uint8)
        cv2.polylines(
            canvas, [np.asarray(points, np.int32)], False, (116, 97, 79), 2, cv2.LINE_AA
        )
        buf = io.BytesIO()
        source = dict(
            simulated=True, physical_accuracy_eligible=False,
            schema="roborun.render/1",
            role=role,
            label=label,
            fps=fps,
            frames=count,
            **{
                k: r[k]
                for k in (
                    "vector_id",
                    "vector_digest",
                    "model_digest",
                    "calibration_id",
                    "trajectory_digest",
                    "observation_digest",
                    "camera_digest",
                )
            },
        )
        if "provenance" in r:
            source["source_digest"] = r["provenance"]["signed_digest"]
        with av.open(buf, "w", format="mp4", options={"movflags": "use_metadata_tags"}) as container:
            container.metadata.update(TAGS)
            container.metadata["comment"] = json.dumps(source, sort_keys=True)
            stream = container.add_stream("libx264", rate=fps)
            stream.width, stream.height, stream.pix_fmt = 640, 480, "yuv420p"
            stream.options = {"preset": "veryfast"}
            for i in range(count):
                t = i / fps
                k = round(t * path["hz"])
                frame = canvas.copy()
                cv2.polylines(
                    frame,
                    [np.asarray(points[: k + 1], np.int32)],
                    False,
                    (188, 214, 67),
                    3,
                    cv2.LINE_AA,
                )
                cv2.circle(frame, points[k], 7, (188, 214, 67), -1)
                origin = np.asarray(rows[k]["tool_xyz_m"])
                axes = Rotation.from_quat(rows[k]["quat_xyzw"]).as_matrix().T
                for axis, color in zip(
                    axes, [(94, 104, 255), (113, 220, 128), (255, 183, 78)]
                ):
                    tip = origin + 0.05 * axis
                    if not c or np.dot(c["base_to_camera"][2], np.r_[tip, 1]) > 0:
                        cv2.line(frame, points[k], screen(tip), color, 2, cv2.LINE_AA)
                if role == "top" and trace:
                    for tr in trace:
                        if tr["imagined"] and tr["t_s"] <= t:
                            u, v = tr["imagined"]
                            w, h = c["size"]
                            cv2.circle(
                                frame,
                                (round(640 * u / w), round(480 * v / h)),
                                5,
                                (60, 167, 255),
                                2,
                            )
                    cv2.putText(
                        frame,
                        "Imagined clip",
                        (24, 454),
                        0,
                        0.55,
                        (60, 167, 255),
                        1,
                        cv2.LINE_AA,
                    )
                cv2.putText(
                    frame,
                    f"{label}   /   Planned FK   {t:.2f} s",
                    (24, 36),
                    0,
                    0.65,
                    (188, 214, 67),
                    1,
                    cv2.LINE_AA,
                )
                for packet in stream.encode(
                    av.VideoFrame.from_ndarray(frame, format="bgr24")
                ):
                    container.mux(packet)
            for packet in stream.encode():
                container.mux(packet)
        videos[role] = buf.getvalue()
        r.setdefault("views", {})[role] = dict(
            source, sha256=hashlib.sha256(videos[role]).hexdigest()
        )
    return videos
