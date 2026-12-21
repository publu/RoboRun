"""Discovery is read-only and independent of the model and motion sessions."""
from types import SimpleNamespace

from roborun_sdk.dashboard_agent import compatible_models
from roborun_sdk.t701_links import load_model


def test_model_choices_follow_station_without_aliasing():
    world = SimpleNamespace(
        names=["overhead", "side", "rear"],
        camera_info={"side": {"state": "failed"}, "rear": {"state": "stale"}},
        tools={"pick": {}, "open": {}},
    )
    choices = compatible_models(world)
    assert [(m["family"], m["protocols"], m["default_model"]) for m in choices] == [
        ("codex", ["codex"], "gpt-6.3-astra"),
        ("offline", ["openai"], "Qwen/Qwen3-VL-2B-Instruct"),
        ("byo", ["openai", "anthropic"], None),
    ]
    for model in choices:
        assert model["proposal_only"] is True
        assert model["modes"] == ["describe", "task"]
        assert model["cameras"] == ["overhead"]
        assert model["actions"] == ["pick", "open"]
    choices[0]["cameras"].clear()
    choices[0]["actions"].clear()
    assert choices[1]["cameras"] == ["overhead"]
    assert world.names[0] == "overhead" and len(world.tools) == 2
    world.tools.clear()
    assert all(m["modes"] == ["describe"] for m in compatible_models(world))
    world.camera_info["overhead"] = {"state": "offline"}
    assert compatible_models(world) == []


def test_missing_or_invalid_model_is_optional(tmp_path):
    assert load_model(None) is None
    assert load_model(tmp_path) is None
    urdf = tmp_path / "T701-HT_URDF/urdf/T701-HT.urdf"
    urdf.parent.mkdir(parents=True)
    urdf.write_text("<invalid")
    assert load_model(tmp_path) is None
