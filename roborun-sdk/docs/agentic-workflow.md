# From a proposal to a supervised round

## Install the examples and SDK together

From a clean SDK checkout at the revision you want to test, record the commit
and install that local source in a fresh environment. For an offline install,
stage the build dependencies and wheels first, including roborun-station
0.1.x. Use the same checkout for both scripts.

```sh
git rev-parse HEAD
python3.12 -m venv .venv
. .venv/bin/activate
python -m pip install .
python examples/agentic_workflow.py
python examples/supervised_round.py --demo
```

Both examples run offline after installation. They replay the same simulated
miss with a stale middle sample. Tracking can be verified while pickup fails.
Local replay always reports `station_authenticated=False` and `approved=False`.
A matching historical receipt sets `approval_recorded=True` and
`approval_reason="unauthenticated_local_record"`. A fabricated record can match.
Missing, denied, unverified, expired, revoked or mismatched receipts leave
`approval_recorded=False`. Check `approval_reason` for the cause. Only the
station can authorize execution after checking current state and operator consent.

On the station computer, check access before requesting evidence.

```sh
roborun observe
roborun tactile
python examples/agentic_workflow.py --station
```

Read `measurement_source`, current faults and blockers. Check each camera clock,
the controller and pad ages. Establish an on-site operator, clearance, support
and a working physical stop before any supervised action. Keep one `Robot()`
open throughout a review. Close it in a `finally` block.

## Practice a correction

```sh
python examples/agentic_workflow.py --station --shadow
```

This requests recording consent, proposes a stationary right-arm target and
asks before takeover. Enter a reviewed target as a JSON array of seven joint
angles in radians followed by the jaw opening from 0 to 1. The station freezes
the passive arm from that capture. While waiting for input the example sends
a heartbeat every 10 seconds to renew the 30-second expert lease. On interruption
or renewal failure it requests Stop once. If unconfirmed, follow the on-site
emergency stop procedure immediately and verify safety before recovery. A rejected correction or expired decision
requires a new review. Shadow mode cannot dispatch a trajectory.

## Review and supervise

1. Inspect `robot.observe()["tools"]` and the station prices. For an existing
   approved generation, read `robot.imagination_job(job_id)`. To request a new
   one, separately confirm transfer of the top image and prompt, then the charge
   ceiling. Only then call `robot.imagine(prompt, side="right", request_id=request_id,
   consent=dict(image_transfer=True, paid=True, max_cost_usd=cap))`. Save the
   request ID before sending. Poll reads with a deadline. Stop on unknown status.
2. After success, inspect `robot.vector_plan(job_id)`. Call
   `rid = robot.rollout(job_id)["id"]` and wait for
   `robot.rollout_status(rid)["status"] == "succeeded"`. Review top, front and
   right in Studio or retrieve each rendered view with `robot.rollout_view(rid, role)`.
   With separate permission, share the numeric summary via
   `robot.share_rollout(rid, ttl_s=120)`. Match the paired viewer's ID and revoke
   with `ttl_s=0` in a finally block.
3. Read `plan = robot.review_rollout(rid)["plan"]`. Review the start pose,
   duration, guard reasons, endpoint and trajectory digest. Require fresh
   clearance and explicit approval of this specific executable plan.

The following function dispatches once. Call it only in a commissioned session
with the operator present. Keep Stop accessible throughout.

```python
def supervise_once(robot, plan):
    if not plan["executable"] or plan["guard_reasons"] or not robot.observe()["ready"]:
        raise RuntimeError("Review blocked")
    checksum = plan["trajectory_digest"]
    print(plan["id"], plan["expected_terminal_pose"], checksum)
    if input("Type the reviewed digest to approve this motion: ") != checksum:
        robot.cancel_plan(plan["id"])
        return
    try:
        task = robot.execute_plan(plan["id"], trajectory_digest=checksum)["task"]
        with robot.supervise(task["id"]):
            result = robot.wait(task["id"], timeout=20)
        if result["status"] != "done":
            raise RuntimeError("Execution incomplete")
    finally:
        if robot.stop().get("confirmed") is not True:
            raise RuntimeError("Stop unconfirmed. Follow the on-site stop procedure.")
    return robot.diagnose_rollout(plan["rollout_id"])
```

A teaching session uses its own guarded pause after execution. For a supervised
correction, start with `mode="supervised"`, use the shadow example's
proposal, submit, takeover, label and release sequence, then review and approve
the **new** rollout separately. Wait for verification before `finish`. A global
Stop aborts an active episode. Never retry an ambiguous dispatch, takeover or
charge. On interruption request Stop, follow the physical stop procedure if
confirmation is missing, and reconcile tasks, jobs and active policy before resuming.

## Diagnose a miss

Replace ROLLOUT_ID with the 32 lowercase hexadecimal digits from the reviewed
rollout. Repeat `--pad NAME` for each pad in the installed gripper inventory.
Check names against a known complete `roborun tactile` snapshot. A disconnected
pad may be absent from the current snapshot.

```sh
roborun rollout inspect ROLLOUT_ID
python examples/supervised_round.py ROLLOUT_ID
python examples/agentic_workflow.py --station --rollout ROLLOUT_ID --label miss --pad Index-Middle
```

Compare proposed references, approved digest, acknowledged commands and
measured rows. Use independent labels. PaXini normal force is `fz`, shear is
`fx` and `fy`, and `points_fz` preserves the taxels. Missing or stale pads
(180 ms or older) leave contact unknown. Do not turn tracking coverage into
pickup accuracy. Only labeled physical trials with separate predictions score.

For independently reviewed replay, have the observer record the outcome from
separate evidence. Bind that outcome to the original measured diff with
`trial_label(diff, observer_outcome, pad="Index-Middle")`. Keep the label checksum
in an independently controlled record. A checksum supplied by the same caller
as the label cannot establish who observed the trial.

```python
from roborun_sdk.attempts import replay_trial

prior = robot.rollout_diff(historical_id)
attempt = replay_trial(prior, observer_label, expected_checksum=trusted_checksum,
                       current_rollout_id=current_id)
```

The checksum is SHA-256 over `json.dumps(observer_label, sort_keys=True,
separators=(",", ":"), allow_nan=False).encode()`, encoded as lowercase hex.
Replay retains the source derived from the full evidence tree in
`provenance.measurement_source`. Changing the display source cannot make an
excluded trial eligible for scoring. Keep the original pinned records for
independent verification. Local JSON alone cannot authenticate a recording.

The label binds the execution task, rollout, trajectory, instance, sample times,
pad timeline, source and complete diff. Compare times only within one instance.

## Export and evaluate

The shadow example prints its round and episode IDs for review. Only approved
supervised episodes with recorded execution qualify for export. Before collecting
a supervised round, generate `round_id = secrets.token_hex(16)` once with Python's
`secrets` module and save it. Pass that value to each
`robot.dagger_transition("start", mode="supervised", round_id=round_id, ...)`
and save each returned `episode_id`. Select two independent approved episodes
as `episode_id` and `other_id`. Reuse the round ID for aggregation and training.

Install the export extra with `python -m pip install '.[dataset]'`. For the
independent reader check use Python 3.12 and the versions in
`tools/lerobot-reader.lock` including LeRobot 0.3.3, torch 2.7.1+cpu,
torchvision 0.22.1+cpu and torchcodec 0.5. Provide the matching CPU wheel
index and FFmpeg shared libraries. Run the reader in its own environment
if the station dependencies differ, passing the exported directory and frame count.

```python
from lerobot.datasets.lerobot_dataset import LeRobotDataset

m = robot.aggregate_dataset(round_id, [episode_id, other_id])
if not m["train"] or not m["val"]:
    raise RuntimeError("Collect an independent validation group")
robot.export_dataset(m["id"], output_directory)
reader = LeRobotDataset("local/review", root=output_directory, video_backend="torchcodec")
assert len(reader) == m["counts"]["frames"]
print(reader[0]["action"], reader.meta.info["splits"])
```

Only after separate upload, training and charge approvals, submit
`robot.finetune(m["id"], manifest_digest=m["id"], round_id=round_id,
base_policy="hold-v1", seed=4, request_id=request_id,
consent=dict(upload=True, paid=True, max_cost_usd=cap))` once.
Read `robot.finetune_job(id)` to completion and inspect
`robot.policy_evaluation(candidate_id)`. Reject mismatched lineage,
empty shadow replay, any violations or worse held-out error on any joint.
Shadow metrics describe evaluation without commanding hardware.

After explicit promotion approval, call `robot.promote_policy(candidate_id,
expected_parent=parent_id, evaluation_digest=report["evaluation_digest"], approve=True)`.
For a separately approved rollback, review the **parent's** evaluation and call
`robot.rollback_policy(parent_id, expected_parent=candidate_id,
evaluation_digest=parent_report["evaluation_digest"], approve=True)`.
Confirm the returned active ID, hand control back and close the client.
