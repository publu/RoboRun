import base64
import io
import json

import pytest

from roborun_sdk.dagger_export import FEATURES, digest, export_bundle, verify


def fixture(video=False):
    intervals, episodes = [], []
    for i in range(2):
        rows = []
        for j in range(3):
            media = {}
            if video:
                from PIL import Image
                data = io.BytesIO()
                Image.new("RGB", (64, 48), (50 * j, 80 * i, 90)).save(data, "JPEG")
                media["top"] = base64.b64encode(data.getvalue()).decode()
            rows.append(dict(state=[.1] * 8 + [.2] * 8, action=[j + .3] * 7 + [.4] + [i + .5] * 7 + [.6],
                             at=1+j/10, label="expert", media=media, sample=j, valid=dict(expert=True)))
        intervals.append(rows)
        episodes.append(dict(length=3, group=str(i)*32, source=str(i)*32))
    m = dict(schema="roborun.dataset/1", profile="t701-bimanual-v1", fps=10,
             feature_digest=digest(FEATURES), episodes=episodes, train=[0], val=[1],
             files=list(map(digest, intervals)), views=["top"] if video else [],
             counts=dict(episodes=2, frames=6))
    m["id"] = digest(m)
    return dict(manifest=m, intervals=intervals)


def test_export(tmp_path):
    bundle = fixture()
    root = tmp_path / "out"
    export_bundle(bundle, bundle["manifest"]["id"], root)
    assert len((root / "provenance.jsonl").read_text().splitlines()) == 6
    assert not list(root.rglob("*.mp4"))
    assert json.loads((root / "meta/info.json").read_text())["splits"] == {"train":"0:1", "val":"1:2"}
    with pytest.raises(FileExistsError):
        export_bundle(bundle, bundle["manifest"]["id"], root)


@pytest.mark.parametrize("bad", [[], [0]*15, [False]*16, [2]*16, [float("inf")]*16])
def test_invalid_label(tmp_path, bad):
    b = fixture()
    b["intervals"][1][0]["action"] = bad
    m = b["manifest"]
    with pytest.raises(ValueError):
        m["files"] = list(map(digest, b["intervals"]))
        del m["id"]
        m["id"] = digest(m)
        export_bundle(b, m["id"], tmp_path / "out")
    assert not list(tmp_path.iterdir())


def test_corruption(tmp_path):
    b = fixture()
    b["intervals"][0].pop()
    with pytest.raises(ValueError):
        export_bundle(b, b["manifest"]["id"], tmp_path / "out")


def test_leakage():
    m = fixture()["manifest"]
    m["episodes"][1]["group"] = "0"*32
    del m["id"]
    m["id"] = digest(m)
    with pytest.raises(ValueError):
        verify(m, m["id"], training=True)


def test_cli_download_and_recheck(tmp_path, monkeypatch):
    from roborun_sdk.client import Robot
    from roborun_sdk.cli import main
    from roborun_sdk.dagger_export import verify_export
    bundle = fixture(True)
    key = bundle["manifest"]["id"]
    def download(self, method, path):
        assert method == "GET" and path == f"/v1/datasets/{key}/bundle"
        return bundle
    monkeypatch.setattr(Robot, "call", download)
    root = tmp_path / "cli"
    assert main(["dagger", "export", "--dataset", key, "--out", str(root)]) == 0
    assert verify_export(root, key) == bundle["manifest"]
    export_bundle(bundle, key, tmp_path / "repeat")
    assert (root/"checksums.json").read_bytes() == (tmp_path/"repeat/checksums.json").read_bytes()
    next(root.rglob("*.mp4")).write_bytes(b"partial")
    with pytest.raises(ValueError):
        verify_export(root, key)


def test_no_external_transport():
    from roborun_sdk.client import Robot, RobotError
    with pytest.raises(RobotError):
        Robot(api="http://127.0.0.1:9").dataset("0"*64)


def test_linked_output(tmp_path):
    from roborun_sdk.dagger_export import verify_export
    b = fixture()
    key = b["manifest"]["id"]
    link = tmp_path/"alias"
    link.symlink_to(tmp_path)
    for dest in (link/"out", tmp_path/".."/"out"):
        with pytest.raises(ValueError):
            export_bundle(b, key, dest)
    export_bundle(b, key, tmp_path/"out")
    with pytest.raises(ValueError):
        verify_export(link/"out", key)


def test_inventory_and_parquet(tmp_path):
    from roborun_sdk.dagger_export import verify_export
    b = fixture()
    key = b["manifest"]["id"]
    root = tmp_path/"out"
    export_bundle(b, key, root)
    inv = root/"checksums.json"
    parquet = next(root.rglob("*.parquet"))
    for path in (parquet, inv, root/"snapshot.json", root/"provenance.jsonl"):
        original = path.read_bytes()
        path.write_bytes(b"{}")
        with pytest.raises((KeyError, ValueError)):
            verify_export(root, key)
        path.write_bytes(original)
    hashes = json.loads(inv.read_text())
    del hashes[str(parquet.relative_to(root))]
    parquet.unlink()
    inv.write_text(json.dumps(hashes))
    with pytest.raises(ValueError):
        verify_export(root, key)


@pytest.mark.parametrize("field", ["source", "file", "view"])
def test_invalid_manifest(field):
    m = fixture()["manifest"]
    if field == "source":
        m["episodes"][1]["source"] = m["episodes"][0]["source"]
    elif field == "file":
        m["files"][1] = m["files"][0]
    else:
        m["views"] = ["../top"]
    del m["id"]
    m["id"] = digest(m)
    with pytest.raises(ValueError):
        verify(m, m["id"])


def test_bundle_transport_limit(monkeypatch):
    from roborun_sdk.client import Robot, RobotError
    class Oversized(io.BytesIO):
        def read(self, size):
            assert size == (256 << 20) + 1
            self.length = 1
            return b"{}"
    robot = Robot()
    monkeypatch.setattr(robot, "_open", lambda *args: Oversized())
    with pytest.raises(RobotError):
        robot.export_dataset("a"*64, "unused")
    with pytest.raises(ValueError):
        robot.export_dataset("../anything", "unused")
