"""Verify the local snapshot and materialize its fixed LeRobot v2.1 profile."""
import base64
import hashlib
import json
import os
from pathlib import Path
import re
import tempfile

NAMES = [side + "_" + name for side in ("left", "right")
         for name in ("j1", "j2", "j3", "j4", "j5", "j6", "j7", "jaw")]
FEATURES = {key: dict(names=NAMES, units=(["rad"] * 7 + ["normalized"]) * 2, dtype="float32")
            for key in ("observation.state", "action")}


def check(ok):
    if not ok:
        raise ValueError("Invalid dataset")


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(",", ":"),
                                     allow_nan=False).encode()).hexdigest()


def vector(row):
    check(type(row) is list and len(row) == 16 and
          all(type(x) in (int, float) and -10 <= x <= 10 for x in row)
          and all(0 <= row[i] <= 1 for i in (7, 15)))
    return row


def identifier(value):
    check(isinstance(value, str) and re.fullmatch("[0-9a-f]{64}", value))
    return value


def verify(manifest, expected, training=False):
    check(manifest["id"] == identifier(expected) ==
          digest({k: v for k, v in manifest.items() if k != "id"}))
    check(manifest["schema"] == "roborun.dataset/1" and manifest["fps"] == 10
          and manifest["feature_digest"] == digest(FEATURES))
    views = manifest["views"]
    check(manifest["profile"] == "t701-bimanual-v1" and type(views) is list
          and all(v in ("top", "front", "right") for v in views) and len(set(views)) == len(views))
    train, val = manifest["train"], manifest["val"]
    episodes = manifest["episodes"]
    check(len(manifest["files"]) == len(episodes) and all(
        type(e["length"]) is int and e["length"] > 0 and
        all(re.fullmatch("[0-9a-f]{32}", e[k]) for k in ("source", "group")) for e in episodes))
    check(all(type(i) is int for i in train + val))
    check(train + val == list(range(len(episodes))) and episodes)
    check({episodes[i]["source"] for i in train}.isdisjoint(episodes[i]["source"] for i in val))
    check({manifest["files"][i] for i in train}.isdisjoint(manifest["files"][i] for i in val))
    groups = [{episodes[i]["group"] for i in split} for split in (train, val)]
    check(groups[0].isdisjoint(groups[1]) and (not training or all(groups)))
    check(manifest["counts"] == dict(episodes=len(episodes), frames=sum(e["length"] for e in episodes)))
    return manifest


def local_path(path):
    path = Path(path).absolute()
    check(".." not in path.parts and not any(p.is_symlink() for p in (path, *path.parents)))
    return path


def export_bundle(bundle, expected, out):
    from . import dataset
    m = verify(bundle["manifest"], expected)
    intervals = bundle["intervals"]
    check(m["files"] == [digest(rows) for rows in intervals] and len(intervals) == len(m["episodes"]))
    dest = local_path(out)
    dest.parent.mkdir(parents=True, exist_ok=True)
    if dest.exists():
        raise FileExistsError(dest)
    with tempfile.TemporaryDirectory(dir=dest.parent) as tmp:
        root = Path(tmp) / "dataset"
        sidecar = []
        for i, rows in enumerate(intervals):
            episode = m["episodes"][i]
            check(len(rows) == episode["length"] > 0)
            cameras = {"observation.images." + view: [] for view in m["views"]}
            for j, row in enumerate(rows):
                check(row["label"] in ("expert", "accepted") and
                      abs(row["at"] - rows[0]["at"] - j / 10) <= .050000001)
                for view in m["views"]:
                    check(view in ("top", "front", "right"))
                    cameras["observation.images." + view].append((j, base64.b64decode(row["media"][view], validate=True)))
                sidecar.append(dict(episode_index=i, frame_index=j, source=episode["source"],
                                    **{k: v for k, v in row.items() if k not in ("media", "state", "action")}))
            dataset.append_episode(root, robot_type="t701", robot="t701", profile=m["profile"],
                                   fps=10, features=FEATURES, cameras=cameras, prompt="Reviewed correction",
                                   rows={"observation.state": [vector(r["state"]) for r in rows],
                                         "action": [vector(r["action"]) for r in rows]})
        info = root / "meta/info.json"
        data = json.loads(info.read_text())
        n = len(m["train"])
        data["splits"] = dict(train=f"0:{n}", val=f"{n}:{len(intervals)}")
        info.write_text(json.dumps(data, sort_keys=True))
        (root / "provenance.jsonl").write_text("".join(json.dumps(r, sort_keys=True) + "\n" for r in sidecar))
        (root / "snapshot.json").write_text(json.dumps(m, sort_keys=True))
        hashes = {str(p.relative_to(root)): hashlib.sha256(p.read_bytes()).hexdigest()
                  for p in sorted(root.rglob("*")) if p.is_file()}
        (root / "checksums.json").write_text(json.dumps(hashes, sort_keys=True))
        os.rename(root, dest)
    return m


def verify_export(root, expected):
    """Check the published files against their local inventory before reuse.

    Submission also requires a fresh station-side source and withdrawal check.
    """
    root = local_path(root)
    paths = list(root.rglob("*"))
    check(not any(p.is_symlink() for p in paths))
    inventory = json.loads((root / "checksums.json").read_text())
    check(inventory == {str(p.relative_to(root)): hashlib.sha256(p.read_bytes()).hexdigest()
                        for p in paths if p.is_file() and p != root / "checksums.json"})
    m = verify(json.loads((root / "snapshot.json").read_text()), expected, training=True)
    from .dataset import CHUNKS_SIZE, DATA_PATH, VIDEO_PATH
    required = {"meta/info.json", "meta/tasks.jsonl", "meta/episodes.jsonl",
                "meta/episodes_stats.jsonl", "provenance.jsonl", "snapshot.json"}
    for i in range(len(m["episodes"])):
        fmt = dict(episode_chunk=i // CHUNKS_SIZE, episode_index=i)
        required.add(DATA_PATH.format(**fmt))
        for view in m["views"]:
            required.add(VIDEO_PATH.format(video_key="observation.images." + view, **fmt))
    check(required <= inventory.keys())
    return m
