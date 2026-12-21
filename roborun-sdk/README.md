# Roborun

Tell your robot arms what to do. Manifest turns your words and your camera view into motion, and Roborun runs it on your
arms, with safety and Stop on your own computer.

**Using an AI assistant?** Have it read `roborun docs agents` (also `~/.roborun/AGENTS.md` after install): one short file
with what it needs to install, start, drive and stop Roborun for you.

## 1. Install

```sh
python -m pip install https://github.com/publu/RoboRun/releases/download/sdk-v0.1.13/roborun_station-0.1.13-py3-none-any.whl 'roborun-sdk[robot] @ https://github.com/publu/RoboRun/releases/download/sdk-v0.1.13/roborun_sdk-0.1.13-py3-none-any.whl'
```

Use a fresh Python 3.12 environment. Run `roborun dashboard` and open the printed loopback URL.
With Codex signed in on the station, choose GPT-6.3 Astra and verify the destination before sharing any camera image.
Qwen is an optional offline alternative. See [dashboard setup](docs/dashboard.md) for simulation and model options.

## 2. Sign in

```sh
roborun login
```

It prints a link: open it, sign in on <https://app.roborun.app> and approve this computer. The next `roborun up` saves the
new key (`roborun login --wait` waits for the approval right there). Use the email verification flow at [sign-in](https://app.roborun.app/login). Local dashboard review and simulation do not require an account.

## 3. Start a simulated robot

```sh
roborun up --sim cup
```

Two simulated YAM arms and a cup, on this computer. The first start downloads the robot runtime, so it takes a minute or two.
It ends with `ready: open https://app.roborun.app on this computer`. Your own arms instead: plug them in and run `roborun up`,
which walks you through a guided setup the first time.

## 4. Run a first task

Type a prompt on <https://app.roborun.app> (open it on this computer), or use the local API, which answers only on this
computer. Set STATION_URL to the HTTP loopback origin on port 8120.

```sh
curl -X POST "$STATION_URL/v1/tasks" -H 'Content-Type: application/json' -d '{"prompt": "pick up the cup"}'
```

```json
{"id": "e01ae6e8...", "status": "running", "mode": "run", "model": "manifest-1-beta", "arm": null, "prompt": "pick up the cup", "moves": 0,
 "message": "Working", "created": "2026-11-18T10:43:39+00:00", "elapsed_s": 1.2,
 "recording_url": null, "error": null}
```

Follow it with `GET $STATION_URL/v1/tasks/{id}` until `status` is `done`, `stopped` or `failed`. From Python
(`roborun python my_script.py`):

```python
from roborun_sdk.client import Robot
task = Robot().run('pick up the cup')      # starts it and waits until it ends
print(task['status'], task['message'], task['outcome'])
```

## 5. Stop

The Stop button on the page, `roborun stop`, or `POST /v1/stop` on the local API stop all motion at any time and are never
refused; `GET /v1/stop/status` says when everything is still (`200` means the Stop was taken; `503` means it could not be
confirmed: support the arm or cut its power). `roborun down` stops Roborun and
leaves the arms safe.

## Where to go next

- `roborun --help` for the commands, `roborun status` for what is running, `roborun view` for this robot's own viewer.
- [docs/BUILDING.md](docs/BUILDING.md), the reference: [your own arms](docs/BUILDING.md#your-arms-setup-and-hardware-checks),
  [profiles and simulation](docs/BUILDING.md#profiles-and-simulation), [the local API](docs/BUILDING.md#the-local-api),
  [run a DreamLabs policy](docs/BUILDING.md#run-a-dreamlabs-policy) (use DreamLabs through the same `Robot` client and switch providers anytime),
  [your own driver, camera and rules](docs/BUILDING.md#your-own-arm-driver), [your own robot body](docs/BUILDING.md#your-own-robot-body)
  (a mobile base or humanoid), [privacy and your data](docs/BUILDING.md#privacy-and-your-data),
  and [upgrading or removing Roborun](docs/BUILDING.md#install-upgrade-and-remove).
- [examples/](examples/): a client, an LLM's tools, a minimal arm, a camera, a rules file, a rover. `roborun docs` says where all of
  this is on your computer.
- `roborun docs changelog` (CHANGELOG.md): what each release changed. Read it before `roborun upgrade`.

## License

Apache-2.0, see [LICENSE](LICENSE) and [NOTICE](NOTICE). Third-party components keep their own licenses:
[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md). The hosted Roborun service and the robot runtime that `roborun up`
downloads are covered by separate terms.

### T701 API & DAgger

On the station computer, use the installed SDK with the running T701 station.
Start with `roborun observe` and `roborun tactile`. Check `blockers`, the tool catalog
and provider capabilities. A recovered fault remains in `faults.historical`.
An unknown fault needs investigation. Older stations may return 404 for discovery.

This example records one shadow decision with consent. The proposed target holds
the observed pose. Replace that target with a policy prediction for your task.
Keep the same Robot open for the session. No motion or paid job is requested.

```python
from roborun_sdk import Robot

robot = Robot()
try:
    state = robot.observe()
    if not state["ready"]:
        raise SystemExit(state["blockers"])
    episode = robot.dagger_transition("start", mode="shadow", side="right",
        policy_version="hold-v1", round_id="cup-1", recording_consent=True)
    try:
        decision = robot.dagger_transition("proposal")
        obs = decision["observation"]
        target = obs["q_rad"] + [obs["gripper"]]  # seven radians and normalized jaw
        review = robot.dagger_transition("submit", rows={"right": [target]}, hz=1,
            decision_id=decision["decision_id"], expected_revision=decision["revision"])
        print(episode["episode_id"], review["rollout_id"])
        if review["rollout_id"]:
            print(robot.diagnose_rollout(review["rollout_id"])["issues"])
        robot.dagger_transition("finish")
    except Exception:
        robot.dagger_transition("cancel")
        raise
finally:
    robot.close()
```

For a correction during review, use `dagger_transition("takeover")`, then
`dagger_transition("label", rows={"right": [corrected_target]}, hz=1)`.
Check for a new rollout before `release`. Use `resume` for another decision.
Renew the 30-second expert lease with `heartbeat` every 10 seconds during corrections.
Save each episode ID. Use `aggregate_dataset(round_id, episode_ids)` with at
least two independent eligible episodes and inspect the split before training.
Training requires separate upload and spending consent.

A shadow review has no executed samples. In supervised mode, inspect
`review_rollout(id)["plan"]`, live views, clearance and interlocks before any
approval. Execution requires the reviewed plan ID and trajectory digest.
Keep the task supervised with `robot.supervise(task_id)` while waiting for completion.
Never retry an ambiguous approval.

### Preview an imagination job

On the station, preview the blurred top image and task transfer with a USD spending cap.
The preview sends nothing. Add `--confirm` to authorize both transfer and payment.
Keep the same request ID for the same submission. Check status before retrying.

```sh
roborun imagine submit "lift the cup" --side right --request-id cup-1 --max-cost-usd 0.50
roborun imagine status JOB_ID
roborun imagine cancel JOB_ID
roborun imagine result JOB_ID
```

Python callers use `Robot.imagine(prompt, side="right", consent=consent, request_id="cup-1")`
with explicit `image_transfer`, `paid` and `max_cost_usd` consent fields.
Use `imagination_job(id)`, `cancel_imagination(id)` and `vector_plan(id)` on the same station.
Each call makes one request. Stop polling on cancellation, failure, unknown status or timeout.
A pending result raises `RobotError` with status 409. A verified result contains
`vector_plan` and `verified` and grants no motion authority. Call `close()` when done.

### Review a supervised round

Run [supervised_round.py](examples/supervised_round.py) with an existing rollout ID.
It reads the measured replay and flags incomplete tracking for investigation.
It grants no execution, upload, training or promotion approval.

Use `roborun rollout inspect ID` or `robot.diagnose_rollout(id)` to compare
proposed references, approval evidence, confirmed commands and measured rows.
A missing or invalid receipt returns `approved=False`. A local match cannot authenticate the station. Verification describes tracking only.

```python
from roborun_sdk.attempts import timeline

attempt = timeline(robot.rollout_diff(rollout_id), label="miss", prediction="success",
                   expected_pads=["Index-Middle"])
for sample in attempt["samples"]:
    print(sample["source_s"], sample["gripper_rad"], sample["tactile"]["pad_status"])
```

Use one rollout per attempt. Supply an independent observer label and a separate
prediction from `success`, `miss`, `slip` or `abort`. Save the returned dictionary
as JSON for replay. Station seconds share one instance clock. Camera ages are in
seconds and the camera track contains pixel coordinates when aligned. Keep raw
pad normal force (`fz`), shear components (`fx`, `fy`) and taxel values
(`points_fz`) in newtons. Missing pads and samples aged 180 ms or more make
contact unknown. Provide the expected pad names to detect an absent pad even
when it never appeared. Use the installed inventory and repeat `--pad NAME` in
`examples/agentic_workflow.py` for each expected pad. Never use a stale raw value as evidence of touch.

`physical_accuracy` is the per-trial match (0 or 1) only for labeled
`physical_measured` evidence with a prediction and valid samples. Simulated,
fixture and unknown sources return `None`. Use `roborun_sdk.attempts.physical_accuracy(attempts)` to average only scored trials.

Use `robot.share_rollout(id, ttl_s=60)` for a paired viewer summary or
`ttl_s=0` to revoke. The CLI equivalent is `roborun rollout share ID --ttl-s 60`.

For a completed training candidate, inspect `robot.policy_evaluation(candidate_id)`
or `roborun policy evaluation ID`. Review metrics and lineage before choosing
`promote_policy` or `rollback_policy`. Both take the target ID, the current active
ID as `expected_parent`, the target's reviewed `evaluation_digest` and explicit
`approve=True`. Rollback targets the previous ID, including `hold-v1` when
appropriate. CLI commands `roborun policy promote ID` and `roborun policy rollback ID`
require `--expected-parent`, `--evaluation-digest` and `--approve`.

### Try the guided workflow

[Bring your own vision agent](docs/vlm.md) for a wrist camera or forward-facing rover.

Run `python examples/agentic_workflow.py` for an offline simulated miss.
Add `--station` for read-only discovery or `--station --shadow` to practice
a recorded correction with explicit consent. The [dashboard guide](docs/dashboard.md)
covers supervision, Stop and measured replay.
