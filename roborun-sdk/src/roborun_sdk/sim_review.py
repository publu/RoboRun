"""Offline run operations. No network, controller writes or policy activation."""

import base64
import hashlib
import json
import random
import tempfile
import time
from .dashboard_agent import FLAGS, save
from .sim_video import tag_videos
from .training import RECIPE, ROOT


def read(path):
    return json.loads(path.read_text())


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def export(folder, run, arm):
    from .dataset import append_episode

    record = read(folder / "replay.json")
    rows = record["rows"]
    if (
        not rows
        or record["task"]["id"] != run["task_id"]
        or record["task"]["action"] != run["proposal"]
    ):
        raise ValueError
    if any(item.get("simulated") is not True for item in [run, record, *rows]):
        raise ValueError
    n = len(rows)
    channels = (
        ["yaw_rad", "reach_m", "lift_m", "jaw_a_m", "jaw_b_m"]
        if arm
        else ["left_rad_s", "right_rad_s"]
    )
    columns = {
        "action": [row["ctrl"] for row in rows],
        "observation.state": [row["qpos"] for row in rows],
        "observation.hold": [
            row["qpos"][: len(channels)] if arm else [0.0] * len(channels)
            for row in rows
        ],
    }
    features = {
        key: dict(
            names=channels
            if key != "observation.state"
            else [f"qpos_{i}" for i in range(len(values[0]))]
        )
        for key, values in columns.items()
    }
    for key, value in dict(FLAGS, expert=True).items():
        columns[key] = [value] * n
        features[key] = dict(names=[key], dtype="bool")
    if rows[0].get("force_n"):
        names = list(rows[0]["force_n"])
        features["observation.force"] = dict(names=names, units="N")
        columns["observation.force"] = [
            [row["force_n"][k] for k in names] for row in rows
        ]
    frames = [
        (i, base64.b64decode(row["front_jpeg"], validate=True))
        for i, row in enumerate(rows)
    ]
    meta = dict(
        **FLAGS,
        expert=True,
        measurement_source="simulated",
        run_id=run["id"],
        parent_id=run["parent_id"],
        camera=run["camera"],
        proposed=run["original"],
        corrected=run["proposal"],
        outcome=run["outcome"],
    )
    dest = folder / "lerobot"
    if not dest.exists():
        with tempfile.TemporaryDirectory(dir=folder) as tmp:
            from pathlib import Path

            root = Path(tmp) / "dataset"
            append_episode(
                root,
                robot_type=run["profile"],
                robot=record["instance"],
                profile=run["profile"],
                fps=20,
                features=features,
                rows=columns,
                cameras={"observation.images.camera": frames},
                prompt=run["instruction"],
                extras=meta,
            )
            info = root / "meta/info.json"
            save(info, dict(read(info), **FLAGS, measurement_source="simulated"))
            save(root / "replay.json", dict(record, **meta))
            tag_videos(root)
            root.rename(dest)
    else:
        tag_videos(dest)
    return dict(
        **FLAGS,
        frames=n,
        channels=channels,
        dataset=f"{run['id']}/lerobot",
        digest=digest(parquet(folder)),
    )


def parquet(folder):
    (path,) = (folder / "lerobot/data").rglob("*.parquet")
    return path


def fit(residuals):
    """Seeded eight-pass residual intercept fit over actuator channels."""
    import numpy as np

    weights = np.zeros(residuals.shape[1])
    rng = random.Random(4)
    indices = list(range(len(residuals)))
    for epoch in range(1, 9):
        rng.shuffle(indices)
        for i in indices:
            weights += (residuals[i] - weights) * (0.5 / epoch)
    return weights


def policy(folder, train):
    import numpy as np
    import pyarrow.parquet as pq

    meta = read(folder / "export.json")
    path = parquet(folder)
    if digest(path) != meta["digest"]:
        raise ValueError
    table = pq.read_table(path)
    residual = np.array(table["action"].to_pylist()) - np.array(
        table["observation.hold"].to_pylist()
    )
    n = len(residual)
    if n < 5 or not np.isfinite(residual).all():
        raise ValueError
    split = n * 4 // 5
    weights_file = folder / "weights.json"
    common = dict(
        **FLAGS,
        recipe=RECIPE,
        parent=ROOT,
        channels=meta["channels"],
        dataset_digest=meta["digest"],
        split=split,
    )
    if train:
        weights = fit(residual[:split])
        save(weights_file, dict(common, weights=weights.tolist(), seed=4, epochs=8))
        sample = residual[:split]
    else:
        training = read(folder / "train.json")
        if (
            training["digest"] != digest(weights_file)
            or training["dataset_digest"] != meta["digest"]
        ):
            raise ValueError
        weights = np.array(read(weights_file)["weights"])
        sample = residual[split:]
    errors = (sample - weights) ** 2
    return dict(
        common,
        digest=digest(weights_file),
        frames=len(sample),
        mse=float(errors.mean()),
        channel_mse=errors.mean(axis=0).tolist(),
        baseline_mse=float((sample**2).mean()),
    )


def operation(world, op, run, body, **flags):
    agent = world.review_agent
    folder = agent.root / run["id"]
    if op == "correction":
        return agent.correct(run, body)
    if op == "replay":
        record = read(folder / "replay.json")
        return dict(
            **FLAGS,
            rows=record["rows"],
            original=run.get("original", run["proposal"]),
            corrected=run["proposal"] if run.get("parent_id") else None,
        )
    if (
        op not in ("export", "train", "eval")
        or not run.get("parent_id")
        or run["state"] != "done"
        or run.get("approval") is not True
    ):
        raise ValueError
    with agent.artifacts_lock:
        path = folder / (op + ".json")
        if path.exists():
            if op == "export":
                tag_videos(folder / "lerobot")
            return read(path)
        result = (
            export(folder, run, world.arm)
            if op == "export"
            else policy(folder, op == "train")
        )
        if op == "train":
            result["trained_at"] = time.time()
        save(path, result)
        return result
