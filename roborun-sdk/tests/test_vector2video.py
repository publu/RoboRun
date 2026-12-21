import io
import json
import runpy
from pathlib import Path
import av
import pytest
from roborun_sdk.vector2video import compare, synthesize
from roborun_sdk.vector2video.kinematics import build, SyntheticModel
from roborun_sdk.cli import main

fixture = runpy.run_path(str(Path(__file__).parents[1] / "examples/vector2video.py"))[
    "fixture"
]
views = ["top", "front", "right"]


def test_video(tmp_path):
    p, m, o = fixture()
    r = synthesize(p, model=m, observation=o, views=views)
    assert r["diff"]["actual"] is None and r["diff"]["planned_px"]["peak"] < 1
    assert r["diff"]["planned_px"]["gaps_s"] == [1]
    assert r["samples"][100]["tool_xyz_m"] == pytest.approx([0.15, 0, 0.2], abs=0.001)
    assert (
        r["trajectory_digest"]
        == synthesize(p, model=m, observation=o, views=["top"], fps=10)[
            "trajectory_digest"
        ]
    )
    assert "virtual" in r["views"]["front"]["label"]
    for v in views:
        with av.open(io.BytesIO(r.videos[v])) as vid:
            assert vid.metadata["simulated"] == "true"
            assert vid.metadata["physical_accuracy_eligible"] == "false"
            comment = json.loads(vid.metadata["comment"])
            assert comment["simulated"] and not comment["physical_accuracy_eligible"]
            frames = list(vid.decode(video=0))
            assert len(frames) == 40 and frames[-1].time == pytest.approx(1.95)
    r.save(tmp_path)
    assert json.loads((tmp_path / "imagined.json").read_text()) == p
    assert (
        json.loads((tmp_path / "planned.json").read_text())["vector_digest"]
        == r["vector_digest"]
    )


def test_gap():
    p, m, o = fixture()
    r = build(p, SyntheticModel(m), o)
    samples = [
        dict(
            a,
            instance="sim",
            source_s=22 + a["t_s"],
            tool_xyz_m=[a["tool_xyz_m"][0] + 0.01, 0, 0.2],
        )
        for a in r["samples"]
        if a["t_s"] != 1
    ]
    a = dict(instance="sim", start_s=22, calibration_id="cal_1", samples=samples)
    d = compare(r, a)["actual"]
    assert d["tool_mm"]["rms"] == pytest.approx(10, abs=0.1)
    assert d["tool_mm"]["gaps_s"] == [1] and d["joint_rad"]["peak"] == 0
    assert d["imagined_px"]["peak"] == pytest.approx(10)
    assert d["imagined_px"]["coverage"] == pytest.approx(2 / 3)
    samples[4]["instance"] = "other"
    assert compare(r, a)["actual"]["tool_mm"]["coverage"] == 4 / 201
    samples[0].pop("tool_xyz_m")
    with pytest.raises(KeyError):
        compare(r, a)


@pytest.mark.parametrize(
    "bad",
    [
        "stale",
        "reflection",
        "missing",
        "midpoint",
        "rate",
        "event",
        "empty",
        "invalid_camera",
        "start",
        "jaw",
        "seam",
    ],
)
def test_reject(bad):
    p, m, o = fixture()
    if bad == "stale":
        o["calibration_id"] = "old"
    if bad == "reflection":
        m["table_to_base"][0][0] = -1
    if bad == "missing":
        m["cameras"].clear()
    if bad == "midpoint":
        o["arms"]["left"][0] = 0.15
    if bad == "rate":
        p["waypoints"][-1]["xyz_m"][0] = 3
    if bad == "event":
        p["events"] = [dict(t_s=0.5, gripper_open=1)]
    if bad == "empty":
        p["trace"] = p["trace"][1:2]
    if bad == "invalid_camera":
        m["cameras"]["top"]["intrinsics"][0] = 0
    if bad == "start":
        o["arms"]["right"][0] = 0
    if bad == "jaw":
        m["jaw_rad"] = [0, 3]
    if bad == "seam":
        p["waypoints"].insert(1, dict(p["waypoints"][-1], t_s=0.1))
    with pytest.raises(ValueError):
        build(p, SyntheticModel(m), o)


def test_cli(tmp_path):
    for name, data in zip(("plan", "model", "obs"), fixture()):
        (tmp_path / name).write_text(json.dumps(data))
    assert (
        main(
            [
                "vector2video",
                str(tmp_path / "plan"),
                "--model",
                str(tmp_path / "model"),
                "--observation",
                str(tmp_path / "obs"),
                "--out",
                str(tmp_path),
            ]
        )
        == 0
    )
    assert (tmp_path / "right.mp4").stat().st_size > 0


def test_reuse_and_binding(tmp_path):
    from roborun_sdk.vector2video import render

    p, m, o = fixture()
    r = synthesize(p, model=m, observation=o, views=["top"])
    r.save(tmp_path)
    planned = json.loads((tmp_path / "planned.json").read_text())
    movie = render(planned, ["top"], 10)["top"]
    with av.open(io.BytesIO(movie)) as video:
        src = json.loads(video.metadata["comment"])
        assert src["trajectory_digest"] == r["trajectory_digest"]
        assert src["vector_digest"] == r["vector_digest"]
        assert len(list(video.decode(video=0))) == 20
    r["cameras"]["top"]["intrinsics"][0] = 123
    with pytest.raises(ValueError):
        compare(r, None)
    with pytest.raises(ValueError):
        render(r, ["top"], 10)


def test_metadata_tampering(tmp_path):
    from roborun_sdk.vector2video import render

    p, m, o = fixture()
    r = synthesize(p, model=m, observation=o, views=["top"])
    r.save(tmp_path)
    planned = json.loads((tmp_path / "planned.json").read_text())
    for field in ("vector_id", "model_digest", "observation_digest", "instance",
                  "calibration_id", "vector_digest"):
        with pytest.raises(ValueError):
            compare(dict(r, **{field: "0" * 64}), None)
        with pytest.raises(ValueError):
            render(dict(planned, **{field: "0" * 64}), ["top"], 10)


def test_packaged_fixture_layout(tmp_path):
    import shutil
    root = Path(__file__).parents[1]
    docs = tmp_path / "_docs"
    for rel in ("examples/vector2video.py", "tests/data/vector_plan_v1.json"):
        (docs / rel).parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(root / rel, docs / rel)
    assert runpy.run_path(str(docs / "examples/vector2video.py"))["fixture"]() == fixture()
