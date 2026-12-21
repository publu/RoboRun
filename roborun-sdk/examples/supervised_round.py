"""Review an existing supervised rollout without issuing any commands."""

import argparse
import re

from roborun_sdk import Robot


def review(robot, rollout_id):
    diff = robot.rollout_diff(rollout_id)
    if diff["rollout_id"] != rollout_id or diff["outcome"] != "verified":
        return False
    return complete(diff["metrics"], diff["samples"])


def complete(metrics, samples):
    actual = metrics.get("actual") or {}
    joints = actual.get("joint_rad") or {}
    coverage = joints.get("coverage")
    return (
        type(coverage) in (int, float)
        and 0.95 <= coverage <= 1
        and joints.get("gaps_s") == []
        and bool(samples)
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("rollout_id", nargs="?")
    source.add_argument("--demo", action="store_true", help="Review the simulated miss offline")
    args = parser.parse_args()
    if not args.demo and not re.fullmatch("[0-9a-f]{32}", args.rollout_id):
        raise SystemExit("Use a rollout ID from Studio (32 lowercase hex digits) or --demo for offline review.")
    robot = None
    try:
        if not args.demo:
            robot = Robot(timeout=5)
        if args.demo or hasattr(robot, "diagnose_rollout"):
            if args.demo:
                from agentic_workflow import fixture
                from roborun_sdk.attempts import diagnose

                report = diagnose(fixture())
            else:
                report = robot.diagnose_rollout(args.rollout_id)
            print("Measurement source", report["measurement_source"])
            print("Tracking", report["outcome"], "confirmed commands", len(report["executed"]))
            for item in report["issues"] + report["next_steps"]:
                print("-", item)
            ready = (report["outcome"] == "verified" and not report["issues"]
                     and complete(report["metrics"], report["measured"]))
        else:
            ready = review(robot, args.rollout_id)
    except Exception:  # noqa: BLE001 - suppress transport details
        raise SystemExit("Run roborun observe to check station access, verify the rollout ID in Studio, "
                         "or use --demo for offline review.") from None
    finally:
        if robot is not None:
            robot.close()
    print("Inspect measured replay" if ready else "Hold for investigation")
