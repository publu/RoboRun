import runpy
from pathlib import Path
from unittest.mock import Mock

import pytest

review = runpy.run_path(
    str(Path(__file__).parents[1] / "examples/supervised_round.py")
)["review"]


@pytest.mark.parametrize(
    "outcome,coverage,gaps,expected",
    [
        ("verified", 1, [], True),
        ("verified", 0.94, [], False),
        ("verified", True, [], False),
        ("verified", float("nan"), [], False),
        ("verified", 0.99, [0.2], False),
        ("aborted", 1, [], False),
    ],
)
def test_review_only(outcome, coverage, gaps, expected):
    robot = Mock(spec=["rollout_diff"])
    robot.rollout_diff.return_value = {
        "rollout_id": "a" * 32,
        "outcome": outcome,
        "samples": [{}],
        "metrics": {"actual": {"joint_rad": {"coverage": coverage, "gaps_s": gaps}}},
    }
    assert review(robot, "a" * 32) is expected
    robot.rollout_diff.assert_called_once_with("a" * 32)
