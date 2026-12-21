"""Practice a supervised round offline, or inspect station evidence without changing it."""
import argparse
import json
import secrets
import select
import sys

from roborun_sdk import Robot
from roborun_sdk.attempts import timeline, diagnose


def fixture():
    target = dict(q_rad=[0.] * 7, gripper_rad=.5)
    rows = []
    for i, age in enumerate((.02, .31, .01)):
        pad = dict(fx=0., fy=0., fz=0., points_fz=[0., 0.], contact=False)
        rows.append(dict(target, source_s=10+i/10, sample_seq=i+1, reference_index=i,
                         executed_action=target, valid=True, intervention=i == 2,
                         cameras=dict(top=dict(age_s=.02)),
                         tactile=dict(ok=True, age_s=age, pads={"Index-Middle": pad})))
    return dict(measurement_source="simulated", rollout_id="example", plan_id="review",
                outcome="verified", samples=rows, references=[dict(target,t_s=i/10) for i in range(3)],
                metrics=dict(actual=dict(joint_rad=dict(coverage=1., gaps_s=[]))))


def replay(diff, label=None, expected_pads=()):
    report = diagnose(diff)
    attempt = timeline(diff, label=label, expected_pads=expected_pads)
    return dict(source=attempt["measurement_source"], label=label,
                tracking=report["outcome"], approved=report["approved"],
                approval_recorded=report["approval_recorded"],
                approval_reason=report["approval_reason"], station_authenticated=report["station_authenticated"],
                commands=len(report["executed"]), physical_accuracy=attempt["physical_accuracy"],
                pads=[(s["source_s"], s["tactile"]["status"], s["tactile"]["contact"])
                      for s in attempt["samples"]], next_steps=report["next_steps"])


def shadow(robot, state):
    """Record one operator correction without dispatching an arm command."""
    if not state["ready"] or not sys.stdin.isatty():
        raise ValueError("An idle, ready station and an interactive operator are required")
    if input("Type record to save a shadow episode: ") != "record":
        return
    step = robot.dagger_transition
    round_id = secrets.token_hex(16)
    try:
        episode = step("start", mode="shadow", side="right", round_id=round_id,
                       policy_version="hold-v1", recording_consent=True)
        proposal = step("proposal")
        obs = proposal["observation"]
        decision = proposal["decision_id"]
        target = obs["q_rad"] + [obs["gripper"]]
        review = step("submit", rows={"right": [target]}, hz=1, decision_id=decision)
        print("Proposed hold", target, "rollout", review["rollout_id"])
        if not review["rollout_id"] or input("Type takeover to pause and correct: ") != "takeover":
            step("cancel")
            return
        step("takeover", decision_id=decision)
        print("Enter seven joint radians and normalized jaw as a JSON array.")
        print("Renewing the 30-second expert lease every 10 seconds. Ctrl-C requests Stop.", flush=True)
        while not select.select([sys.stdin], [], [], 10)[0]:
            step("heartbeat", decision_id=decision)
        row = json.loads(input())
        correction = step("label", rows={"right": [row]}, hz=1, decision_id=decision, freeze_passive=True)
        if not correction["rollout_id"]:
            raise ValueError("Correction rejected")
        step("release", decision_id=decision)
        print("Review", robot.diagnose_rollout(correction["rollout_id"])["issues"])
        step("finish")
        print("Closed shadow episode", episode["episode_id"], "round", round_id)
    except (Exception, KeyboardInterrupt):
        try:
            confirmed = robot.stop().get("confirmed") is True
        except (Exception, KeyboardInterrupt):
            confirmed = False
        if not confirmed:
            raise SystemExit("STOP UNCONFIRMED. Use the on-site emergency stop procedure immediately. "
                             "Keep clear until the operator verifies a safe state.") from None
        raise SystemExit("Stop confirmed. Verify standstill and check the episode and lease before a fresh review.") from None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--station", action="store_true", help="Use local read-only discovery")
    parser.add_argument("--rollout")
    parser.add_argument("--label", choices=["success", "miss", "slip", "abort"])
    parser.add_argument("--pad", action="append", help="Expected pad name, repeat for every installed pad")
    parser.add_argument("--policy")
    parser.add_argument("--shadow", action="store_true", help="Interactively record a shadow correction")
    args = parser.parse_args()
    if not args.station:
        if args.rollout or args.policy or args.label or args.shadow:
            parser.error("Use --station for existing evidence")
        print(json.dumps(replay(fixture(), "miss", args.pad or ["Index-Middle"]), indent=2))
        return
    robot = Robot()
    try:
        state = robot.observe()
        print(json.dumps({k: state[k] for k in ("measurement_source", "ready", "blockers", "faults")}))
        if args.shadow:
            shadow(robot, state)
        if args.rollout:
            print(json.dumps(replay(robot.rollout_diff(args.rollout), args.label, args.pad or ()), indent=2))
        if args.policy:
            print(json.dumps(robot.policy_evaluation(args.policy), indent=2))
    except (Exception, KeyboardInterrupt):
        raise SystemExit("Run roborun observe on the station and check access and evidence IDs. Omit --station for offline replay.") from None
    finally:
        robot.close()


if __name__ == "__main__":
    main()
