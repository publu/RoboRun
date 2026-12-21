"""Render a synthetic Cartesian rig. Run with the render extra installed."""

import argparse
import json
from pathlib import Path


def fixture():
    plan = json.loads(
        (
            Path(__file__).resolve().parents[1] / "tests/data/vector_plan_v1.json"
        ).read_text()
    )
    plan.update(duration_s=2, events=[])
    plan["waypoints"][-1]["t_s"] = 2
    for i, row in enumerate(plan["trace"]):
        row["t_s"] = i
    identity = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
    camera = dict(
        size=[640, 480], intrinsics=[200, 200, 0, 120], base_to_camera=identity
    )
    model = dict(
        schema="roborun.synthetic/1",
        table_to_base=identity,
        cameras=dict(top=camera),
        jaw_rad=[0, 1],
        calibration_id="cal_1",
    )
    obs = dict(
        observation_id="obs_1",
        calibration_id="cal_1",
        instance="sim",
        arms=dict(
            right=[0.1, 0, 0.2, 0, 0, 0, 0, 0], left=[-0.3, 0, 0.2, 0, 0, 0, 0, 0]
        ),
    )
    return plan, model, obs


if __name__ == "__main__":
    argparse.ArgumentParser(description=__doc__).parse_args()
    from roborun_sdk.vector2video import synthesize

    plan, model, obs = fixture()
    synthesize(
        plan, model=model, observation=obs, views=["top", "front", "right"]
    ).save("review")
