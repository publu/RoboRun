import pytest
from test_dagger_export import fixture
from roborun_sdk.dagger_export import export_bundle


@pytest.mark.parametrize("video", [False, True])
def test_independent(tmp_path, video):
    import torch
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    bundle = fixture(video)
    root = tmp_path / "out"
    m = export_bundle(bundle, bundle["manifest"]["id"], root)
    reader = LeRobotDataset("local/fixture", root=root, video_backend="torchcodec")
    assert len(reader) == 6 and reader.num_episodes == 2 and reader.fps == 10
    assert reader.meta.info["splits"] == {"train":"0:1", "val":"1:2"}
    assert {m["episodes"][i]["group"] for i in m["val"]}.isdisjoint(
        m["episodes"][i]["group"] for i in m["train"])
    for name in ("observation.state", "action"):
        f = reader.meta.info["features"][name]
        assert f["names"] == [s+"_"+j for s in ("left","right") for j in "j1 j2 j3 j4 j5 j6 j7 jaw".split()]
        assert f["units"] == (["rad"]*7+["normalized"])*2
    for k in range(len(reader)):
        row = reader[k]
        i, j = divmod(k, 3)
        assert row["episode_index"].item() == i and row["frame_index"].item() == j
        assert row["timestamp"].item() == pytest.approx(j/10)
        torch.testing.assert_close(row["action"], torch.tensor([j+.3]*7+[.4]+[i+.5]*7+[.6]))
        torch.testing.assert_close(row["observation.state"], torch.tensor([.1]*8+[.2]*8))
        if video:
            frame = row["observation.images.top"]
            assert tuple(frame.shape) == (3,48,64)
            assert frame[0].mean().item() == pytest.approx(50*j/255, abs=.04)
