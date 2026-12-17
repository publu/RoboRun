# Gorino: autonomy and human mimicry

Both tracks now run on the actual M3.2 model in **free-base MuJoCo dynamics**: gravity, floor contacts,
23 body motors, optional three-axis head torque control and feedback. No hardware or hosted account is needed to run the simulation benchmark.
This extends Pablo's `mimicverse-m3` integration ([PR #3](https://github.com/publu/RoboRun/pull/3)).
See [validation, including failed experiments](VALIDATION.md).

## Talk to Gorino

Start one M3.2 MuJoCo body and leave it running between prompts. This path uses the
[signed-in Codex app server](https://developers.openai.com/codex/app-server/) over stdio.
It needs a working `codex` command with image input and structured output. Voice also needs
audio input. The app-server path does not require a separate Responses API key. From
`roborun-sdk/` with the example assets, dependencies and residual arm checkpoint installed, run

```sh
PYTHONPATH=src:examples .venv-gorino/bin/python -m gorino.talk \
  --assets gorino-data/assets --checkpoint gorino-data/arm-diffusion.pt \
  --pedestrian --preview --speak
```

Type a prompt in the terminal, or press **M** in the preview to record four seconds.
The left view follows the robot and the right view shows its head camera. **Space** in the
preview or **stop** in the terminal interrupts locally without waiting for inference.
**Esc** or **/quit** closes the simulator. Terminal commands **/mic** and **/audio FILE.wav**
work without the preview. Optional spoken replies use local `say` or `espeak`. Use
`--mic-seconds` to change the capture window (maximum 20). Recording a new command first
stops current motion. Speech transcription has network latency. Use the local stop control
for immediate interruption.

Try “Give me a left-handed wave”, “Now the other one”, “Spread your arms and nod” or
“Follow the person for twelve seconds and stop about seventy centimeters back”.
The console waits for a measured stop before replacing a running task. The simulator also
serves `Robot.run()` on loopback port 8120. Concurrent API tasks still return busy.
For API-only use run `python -m gorino.api --planner app-server` with the same assets
and checkpoint, or set `body.autonomy.backend` to `app-server` with the simulated
`GorinoBody` adapter and optionally enable its `pedestrian` option. Omit `vlm_model` to
use the signed-in default or select a supported model. The physical adapter does not opt in.

The planner receives the protected head image, robot state, prompt, up to eight recent action
receipts and the previous three tasks' prompts and action choices. This assumes one operator
per running service. Selected audio is sent to the model for transcription. Each decision
uses an ephemeral thread. RoboRun validates the returned action and owns all movement.
The process stays available between tasks. The task limit remains 600 seconds and the longest
follow action is 540 seconds.

### Following through a crossing

Replace `--pedestrian` with `--crossing` in the console or API command, or set `crossing: true`
on the simulated `GorinoBody`. The two walkers start moving away immediately. Ask early,
while they are in view. For example, “Follow the walker in blue pants for twenty seconds,
wait if blocked, then stop.” Try “Now wave with your right arm” during the walk.
The console interrupts the old task and waits for measured Stop before starting the new one.

GPT sees the head image with candidate positions and clothing colors. The `follow_selected`
action takes a candidate ID scoped to that observation. Plain `follow` requires exactly one
candidate. The local controller compares visible lower-body color and motion at 10 Hz while
the balance policy runs at 50 Hz. A missing match or an obstruction immediately requests
zero velocity. Reacquisition needs four consistent observations and five settled control
ticks. With the app-server planner, seven or more missed observations also trigger a comparison
of two masked fabric samples by GPT. Motion stays paused while that check runs. A rejected or
expired check, 30 missed samples without resuming, or multiple matching figures ends the
action. The caller must explicitly request a new follow after loss.

The walkers are non-colliding render fixtures. Matching clothing can fool the tracker, especially
if two people exchange places out of view. Clutter can look like clothing. The range estimate
uses visible surfaces. This test covers neither general obstacle avoidance nor hardware use.
See [results and limitations](VALIDATION.md#following-through-a-crossing).

Without `--out`, the resident simulator retains five seconds of physics and timing history.
With `--out NEW_DIRECTORY` it saves the last ten simulated minutes of physics, timing and video
on clean shutdown. HTTP event history is capped at 2,000 entries, task memory at 50.
Recorded prompts and video may contain private data. See [measured results](VALIDATION.md#app-server-dialogue).


## MuJoCo locomotion courses

From `roborun-sdk/` after asset setup, run the policy directly without an inference service.
Add `--video` for a 25 fps MuJoCo recording of the first ten runs (requires ffmpeg).

```sh
PYTHONPATH=src:examples .venv-gorino/bin/python -m gorino.courses \
  --assets gorino-data/assets --episodes 100 --seed 42 --workers 4 \
  --compare --video --out gorino-data/courses
```

Use a fresh output directory. The suite writes individual segment results and a summary.
It exits nonzero when the new controller misses a course. Repeat with `--seed 93017 --episodes 300`
and a different output directory for the second batch. Set `GORINO_TEST_CHECKPOINT` to the trained
arm residual checkpoint alongside `GORINO_TEST_ASSETS` to include the gesture handoff tests.

The resident simulator and synchronous adapter now leave all 23 body axes with the released
walking actor during travel and braking. Arm diffusion takes over the 12 arm axes for a gesture.
The simulated `drive` action tracks a body-frame arc using measured base pose. Inspect
`position_error_m`, `heading_error_rad` and `reached` after settling. On `incomplete`, observe
again before choosing another action. [Course results and limits](VALIDATION.md#locomotion-courses).

## Autonomous tasks through RoboRun's API

This is the primary autonomy path. RoboRun hosts the VLM loop and a separate, resident 50 Hz
locomotion/diffusion controller. `POST /v1/tasks` accepts the goal once; the robot then observes,
asks the VLM, executes one bounded policy action, reads feedback and repeats. The policy keeps
balancing during inference. Task completion waits for measured Stop.

With your Responses provider configured (`OPENAI_API_KEY`, optional `OPENAI_BASE_URL`):

```sh
.venv-gorino/bin/python -m gorino.api --assets gorino-data/assets \
  --checkpoint gorino-data/arm-diffusion.pt --out gorino-data/api-run --model gpt-6.1-sol
```

Use the normal client from another process:

```python
from roborun_sdk.client import Robot

bot = Robot(api="http://127.0.0.1:8120")
result = bot.run("Find the blue floor marker, approach it, check, then wave left and stop.", timeout=300)
print(result["status"], result["message"], result["final_stop"])
```

The same task API is available when the body loads through normal RoboRun startup. Install
`gorino/gorino_m32.yaml` into your selected `ROBORUN_HOME/bodies/`, and configure `robot.yaml`:

```yaml
body:
  adapter: gorino.runtime:GorinoBody
  assets: /absolute/path/to/assets
  checkpoint: /absolute/path/to/arm-diffusion.pt
  vlm_model: gpt-6.1-sol
  # Optional provider endpoint and credential file, also usable with systemd:
  # vlm_base_url: https://your-provider.example/v1
  # vlm_key_file: /absolute/path/to/provider.key
  record_dir: /absolute/path/to/a/new/run-directory
```

Then `roborun up --profile gorino_m32` loads the same controller and enables native VLM tasks.
This custom body explicitly reports **simulation**. Its policy and assets stay in the bot process;
the VLM receives only the current protected image, state, action history and advertised tools.
The SDK source and `examples/` must be on `PYTHONPATH` as in Setup below.

For the existing physical M3 FIFO adapter, `M3Body` also accepts `vlm_model`, `vlm_base_url` and
`vlm_key_file` in its body configuration. This calls its existing locomotion/posture policies.
It refuses drive when that policy is absent. Its estimated odometry still cannot confirm physical
Stop; no hardware-policy qualification or replacement weights are claimed.

| API | Behavior |
| --- | --- |
| `POST /v1/tasks` | Start one autonomous goal; 409 while another task owns the body |
| `GET /v1/tasks/{id}` and `/live` | Task stage, action history, outcome and final measured Stop; SSE works with `Robot.run()` |
| `POST /v1/tasks/{id}/stop` or `/v1/stop` | Cancel pending inference and interrupt motion; late model replies cannot resume it |
| `GET /v1/body/observation` | Fresh face-protected image, observation ID and proprioception |
| `POST /v1/body/action` | Bounded policy action; requires the running task's `X-Roborun-Task` ownership |
| `GET /v1/body` | Discover configured VLM backend and action capabilities |

The default backend calls Responses automatically inside the runtime. An explicit `--planner relay`
or native `body.autonomy.backend: relay` instead connects an existing VLM over local inference
requests: read `GET /v1/autonomy/inference`, then POST one `{name, arguments}` response to
`/v1/autonomy/inference/{request_id}`. This is model transport, not a scripted planner or fallback.
The calling conversation exercised actual vision decisions through this transport. The independent app-server path was subsequently tested. A direct Responses account remains unverified.

The API records physics, deadlines, HTTP events, task results and a video in the selected run directory.
The defaults bound each task to 600 seconds / 60 VLM turns, each walking command to two seconds,
pixel navigation to four seconds and gestures to six seconds. Camera selections expire after 60 seconds or intervening motion. Invalid/stale actions return errors;
policy failure, exhausted budgets or inference failure stop the task. API task completion does not
mean the VLM can perform capabilities absent from the action interface.

| Track | Working simulation path | Current boundary |
| --- | --- | --- |
| Conversational autonomy | Egocentric RGB-D → image-selected ground target → walking/gesture tools → measured Stop; this conversation completed an adaptive blue/red target episode | Independent app-server tasks verified in MuJoCo. Direct Responses and live microphone untested |
| Diffusion control | Trained 12-arm-axis, proprioception/reference-conditioned residual DDPM; four-step DDIM sampling at 50 Hz; named joint checkpoint validation and goal/rate projection | Walking remains the released 78×23 actor; this is a hybrid controller, not diffusion-only locomotion |
| Human mimicry | Causal pose producer → head/wrist/body references → diffusion arms + constrained inverse dynamics at 50 Hz | Paced 5 Hz video tested; live hardware capture, fingers and arbitrary foot-placement imitation remain unqualified |
| Foot placement | Contact QP with friction/CoP/torque bounds; measured unload, 25 mm lift, 40 mm step and landing guards | Four slow alternating steps tested separately from human tracking; no recovery controller yet |
| Speech | Bounded recorded-file or explicitly selected microphone input → transcription → the same task tools; optional local spoken reply | Synthetic WAV verified through app-server transcription and robot motion. Live microphone untested |

The measured video demo ran 12.82 simulated seconds, with no falls or non-foot contacts, maximum foot
drift **0.512 mm** and hip-height RMSE **9.63 mm**. This is one 5 Hz test video, replayed at 50 Hz;
it does not establish live latency or general full-body imitation. A wider motion stress set passed
8/10 runs; one run touched the floor with a wrist and one fell. Preserve those failures.

## Working architecture

```text
voice/text -> VLM task planner -> bounded named skill -> diffusion action chunks
                                                          |
cameras -> human pose -> morphology-aware retargeting ------+-> local controller -> Gorino
                                                          |
                        synchronized robot-view/state/action recordings -> training
```

The existing robot bridge drives the older M3 keyboard/FIFO locomotion runtime. The current Onboard v0.5.0
release uses a different Task/Control stack and explicit `78x23` policy contracts. Its published model has
26 hinges, while its locomotion contract controls 23. These interfaces are **not interchangeable**.
The older visual 26-joint diffusion baseline below still runs only in the kinematic preview.
The new dynamics path instead uses the actor's 23-axis order and a separate 12-axis arm policy. Deploying it through
Onboard requires a separately versioned policy adapter and qualification; it cannot be dropped into an
existing 78x23 ONNX slot.

## Setup

From the repository root, use a separate environment (Python 3.12 recommended):

```sh
python3.12 -m venv .venv-gorino
.venv-gorino/bin/pip install -e ./roborun-station -e ./roborun-sdk
.venv-gorino/bin/pip install -r roborun-sdk/examples/gorino/requirements.txt
export PYTHONPATH="$PWD/roborun-sdk/src:$PWD/roborun-station/src:$PWD/roborun-sdk/examples"
.venv-gorino/bin/python -m gorino.assets ./gorino-data/assets --runtime
```

The downloader pins the M3.2 archive SHA-256 from Onboard v0.5.0. Downloaded geometry stays in
`gorino-data/assets/`, with its upstream GPL-3.0 license/notice. It is not bundled into the SDK wheel.
These modules currently run from the source checkout's `examples/` directory.

## Run both tracks in MuJoCo

Start with the published walking actor. The combined benchmark below also runs a motor-off negative control:

```sh
.venv-gorino/bin/python -m gorino.physics --assets gorino-data/assets \
  --seconds 20 --vx .1 --out gorino-data/walk.json
```

`physics.py` uses 5 ms physics / 20 ms control, no stand weld and no pose writes after reset.
It preserves the policy's body-frame angular velocity, joint ordering and one-tick IMU delay.
Its sampled motor/friction approximation omits upstream backlash. Optional head control uses three bounded
0.18 Nm motors with rate limits and the checksum-pinned upstream head configuration.
The stance tracker uses bounded direct torques rather than the servo approximation.

Train the arm diffusion controller on actions actually executed in simulation:

```sh
.venv-gorino/bin/python -m gorino.motion collect --assets gorino-data/assets \
  --episodes 100 --wide --out gorino-data/arms.npz
.venv-gorino/bin/python -m gorino.motion train --dataset gorino-data/arms.npz \
  --steps 4000 --out gorino-data/arm-diffusion.pt
```

Failed episodes are excluded from training and retained in the collection receipt. The tested wide
collection retained 63/100 episodes (25,200 frames); its 37 failures are evidence that arbitrary arm
poses cannot be layered onto the walking actor safely. Split training/validation by episode. The
current checkpoint's held-out action RMSE is 0.0181 rad, separately from the closed-loop results.
Sampling predicts a four-frame chunk and executes its first target. Goal/rate projection can hold or
advance a sample toward its reference, preventing drift/overshoot; it does not guarantee balance.

Run task tools plus actual video inference in one command:

```sh
# Test video: https://github.com/tensorflow/tfjs-models/blob/master/pose-detection/test_data/pose_squats.mp4
# Pose model: https://storage.googleapis.com/mediapipe-models/pose_landmarker/pose_landmarker_lite/float16/latest/pose_landmarker_lite.task
.venv-gorino/bin/python -m gorino.benchmark --assets gorino-data/assets \
  --checkpoint gorino-data/arm-diffusion.pt --video /path/pose_squats.mp4 \
  --pose-model /path/pose_landmarker_lite.task --out gorino-data/benchmark
```

This writes `autonomy.gif`, `mimic/mimic.gif`, source observations, physics traces and measured receipts.
The benchmark's marker/wave sequence is fixed code, not a fabricated hosted VLM result. The separate
`gorino.agent` path below supplies conversational planning. For mimicry alone:

```sh
.venv-gorino/bin/python -m gorino.sim_mimic --assets gorino-data/assets \
  --source /path/person.mp4 --pose-model /path/pose_landmarker_lite.task \
  --checkpoint gorino-data/arm-diffusion.pt --head --constrained --out gorino-data/mimic
```

Capture and replay are separate: video inference cannot change the physics timestep. Source frame
cadence is retained, then landmarks interpolate onto the 50 Hz clock. Invalid/low-confidence samples
hold the preceding reference; the test clip held 10 of 641 ticks. Camera/Visio input can also be captured
for replay. This is not a real-time motor relay. The stance controller projects incompatible human
leg axes into a feet-supported squat, shifts the pelvis to keep COM over support, and prioritizes
wrist clearance. The optional `--constrained` path uses OSQP to bound unilateral normal force, friction, sole center
of pressure, torsion and motor torque. Head and wrist orientation references are optional, confidence-gated
and morphology-dependent; exact wrist angular error has not been scored. Evaluate slips,
saturation and contact violations on each new motion; no general imitation capability is claimed.

For a vision/tool model with provider access:

```sh
.venv-gorino/bin/python -m gorino.agent 'Go to the red marker, then wave left' \
  --sim-assets gorino-data/assets --checkpoint gorino-data/arm-diffusion.pt --execute
# Push-to-talk (captures only when this command is explicitly run), or use --audio FILE:
.venv-gorino/bin/python -m gorino.voice --mic-seconds 5 --sim-assets gorino-data/assets \
  --checkpoint gorino-data/arm-diffusion.pt --out gorino-data/dialogue --execute --speak
```

`voice.py` uses the current [file transcription API](https://developers.openai.com/api/docs/guides/speech-to-text)
(`gpt-transcribe`, configurable) and an installed local speech engine (`say`/`espeak`). It records a
bounded utterance rather than streaming audio. Spoken replies use a synthesized voice. Provider access
is needed only for hosted conversation/speech recognition, never for simulation development.

## Earlier kinematic preview

```sh
.venv-gorino/bin/python -m gorino.demo \
  --model gorino-data/assets/m3.2-mjcf/robot.xml --out gorino-data/synthetic-demo
```

This writes `mimic.gif`, named-joint samples and a receipt. Input is explicitly synthetic human landmarks,
not a successful camera test. MuJoCo supplies geometry and Jacobians; `mj_forward` updates the pose.
There is no physics stepping, free walking, collision avoidance or balance validation.

For an actual person, obtain a [MediaPipe Pose Landmarker task model](https://developers.google.com/edge/mediapipe/solutions/vision/pose_landmarker?tab=Python)
and run:

```sh
.venv-gorino/bin/python -m gorino.mimic \
  --model gorino-data/assets/m3.2-mjcf/robot.xml --pose-model /path/pose_landmarker_lite.task \
  --source camera:0 --out gorino-data/person-001 --seconds 30
```

Input may instead be a video path, `visio:/dev/ttyACM0`, `visio:tcp://HOST:50001` or `mcap:/path/session.mcap`.
Visio input needs the SDK's existing `[visio]` extra. A filename is replayed as fast as the inference loop
can process it, while timestamps retain its recorded frame rate. Live Visio uses the adapter's capture clock and
rejects frames older than 250 ms. USB webcam timestamps are host read times, not proven exposure times.
`latest.png` and `frames.jsonl` contain previews; this program exposes no motor output.

One visible person is accepted. Zero or multiple detections, missing/low-confidence landmarks,
non-finite geometry and repeated/backward timestamps hold the last pose. A long tracking gap does
not permit a large catch-up jump. Single-camera 3D pose is an estimate: this is not metric multi-view mocap.
The preview solver fits limb endpoints and optional wrist orientation. The physics path additionally
tracks optional head references. Fingers are not actuated.

## Conversational task control

The robot must already be running the `mimicverse_m3` RoboRun body. Configure its existing FIFO,
camera and bring-up command as described in `../mimicverse_m3.py`. This example does not start robot services.

Set `OPENAI_API_KEY` in the environment and use an accessible vision/tool model. The default is
`gpt-6.1-sol`, configurable with `--model`. Account access is not assumed or verified by the example.

```sh
# Observations and proposed actions; no body moves (Stop remains callable).
.venv-gorino/bin/python -m gorino.agent 'Look around and describe what you can do'
# Actions through the existing local body API.
.venv-gorino/bin/python -m gorino.agent 'Stand up' --execute
```

The agent uses the [Responses function-calling interface](https://developers.openai.com/api/docs/guides/function-calling),
with a 12-call/180-second task budget, serial tools, argument checks, no automatic API retries and Stop
on exit/interruption. Head images pass through the SDK's local face detector before leaving the computer;
failure to initialize or run that detector ends the task. Ensure its verified model is installed through
the existing RoboRun camera setup. The `gorino.voice` adapter adds bounded speech input and local synthesized replies.
Onboard also has its own separate voice relay; it has not been connected to this tool loop.

Posture fixes in the accompanying M3 bridge require a fresh controller acknowledgment. Timeout,
controller failure and cancellation cannot report posture success. `supports_prompt()` is an optional,
side-effect-free routing hook that lets recognized local postures run without a hosted planning key.
Estimated FIFO odometry cannot confirm a measured Stop. A controller mode acknowledgment is still
not an independent physical-pose measurement.

## Earlier visual diffusion baseline and kinematic preview

This is a compact DDPM baseline, not pretrained Gorino intelligence and not an implementation of the
full published Diffusion Policy architecture. Inputs are one 64×64 RGB image, current joint positions,
and a named demonstrated skill; output is a chunk of absolute joint targets. Wrist/head rotations can
be learned only when supplied in robot demonstrations. There is no built-in task-success classifier.

Each `.npz` file is one fixed-rate episode, with no pickled objects:

| Field | Shape / meaning |
| --- | --- |
| `source` | Scalar string `measured_robot` or `simulated_robot` |
| `joint_names` | 26 names in exact MJCF hinge order |
| `skill` | Scalar skill name, e.g. `wave` |
| `timestamp` | `[T]`, increasing, fixed cadence, seconds |
| `state` | `[T,26]`, observed joints in radians |
| `action` | `[T,26]`, commanded absolute joint targets in radians |
| `rgb` | `[T,64,64,3]`, uint8 RGB robot observation images |

Do not label retargeted human-view footage `measured_robot`. The live mimic output is deliberately a
different schema; the loader refuses it. Retargeting can supply reference motions, but training needs
the corresponding robot-view observations, commanded actions and measured robot response. Split by
person/session/scene before training; keep held-out task-success evaluation separate from training loss.

```sh
.venv-gorino/bin/python -m gorino.diffusion \
  --model gorino-data/assets/m3.2-mjcf/robot.xml \
  --dataset /path/to/training-episodes --out gorino-data/policy.pt
.venv-gorino/bin/python -m gorino.agent 'Run the wave skill' --execute \
  --sim-model gorino-data/assets/m3.2-mjcf/robot.xml --checkpoint gorino-data/policy.pt
```

The latter runs generated joints only in `PreviewRobot`, with a fixed pelvis and 1.5 rad/s per-joint
preview cap. Its image is an **external render**, not the robot's head view. Completion means preview
completion, never successful physical execution. Every checkpoint is marked unqualified for hardware.

## Causal tracking, measured stepping and interactive vision tools

Run camera capture or a paced video concurrently with the 50 Hz controller:

```sh
.venv-gorino/bin/python -m gorino.live_mimic --assets gorino-data/assets \
  --source /path/pose_squats.mp4 --pose-model /path/pose_landmarker_lite.task \
  --checkpoint gorino-data/arm-diffusion.pt --seconds 14 --render --out gorino-data/live
# Use --source camera:0 or visio:PORT for an explicitly selected live source.
.venv-gorino/bin/python -m gorino.stepping --assets gorino-data/assets \
  --steps 4 --out gorino-data/steps
.venv-gorino/bin/python -m gorino.session --assets gorino-data/assets \
  --checkpoint gorino-data/arm-diffusion.pt --out gorino-data/vision-session
```

The live path uses a separate pose process and a bounded latest-observation queue. It never interpolates
future frames. References older than 250 ms hold; timings and failures are saved. Its tested paced-video
run held 50 Hz for 13.02 s with 52.3 ms p95 source-to-action latency, no fall/non-foot contact and
0.533 mm maximum foot drift. This measures paced recorded input, not a physical camera exposure clock.
On macOS bounded waits avoid severe background timer coalescing; this can consume CPU and is not a
hard real-time scheduler. CLI failure includes missing the measured timing qualification.

The step planner is separate from the human stance path. It shifts COM, verifies unloading, lifts and
moves one foot, waits for measured landing, then transfers weight. Four alternating 40 mm placements
completed in 35.86 simulated seconds; maximum landing error was 4.10 mm and max body tilt 0.554 rad.
It is a slow flat-ground prototype. Failed faster steps and hovering-foot experiments are preserved in
[validation](VALIDATION.md), rather than counted as successful contact schedules.

`session` accepts JSON lines on stdin, returns feedback and observation image paths on stdout, and
records tool calls plus physics. It starts no server or model. Send `{"tool":"look"}`, inspect the saved
head image, then supply normalized visible ground coordinates and the returned `observation_id` to
`navigate_pixel`. Other tools are `robot_status`, `drive`, `look_direction`, `move`, `stop`, and `close`.
Navigation deprojects the selected pixel through measured depth; it rejects stale images and off-ground
points. `drive` is bounded to two seconds. `close`/EOF confirms Stop and saves the recording.

The current conversation used that bridge to approach blue, look down and re-observe, turn to find red,
approach red, wave and nod. Both selected targets finished within 0.120 m, with no fall/non-foot contact.
This is an actual visual tool episode by the calling assistant, not an external provider acceptance run.
The same tools are available to `gorino.agent` for bounded hosted execution.

## Remaining acceptance work

1. Connect human foot-motion intentions to the measured stepping controller, add identity continuity,
   metric stereo calibration and fall/get-up/resumption. The stationary path still projects legs to squat.
2. Broaden held-out motions, disturbances and scene tasks. The older wide arm stress result remains 8/10.
3. Test physical camera clocks, stereo occlusion handling and hosted speech/VLM round trips. Keep those
   measurements distinct from paced video and this conversation's tool episode.
4. Collect synchronized robot-view demonstrations and qualify any hardware controller adapter separately.

For full-body motion, start camera comparison with a fixed external view; add a calibrated second view
when occlusion/depth error justifies it. GI Labs' [EGO1GS](https://www.gilabs.xyz/products/ego1gs) provides
stereo/IMU capture and hand detection, not a verified whole-body pose stream. A worn headset is useful
for manipulation data but does not see the wearer's whole body. Synchronizing two separate devices
and their world frames is additional work; one device's internal synchronization does not establish that.

## Tests

```sh
GORINO_TEST_MJCF="$PWD/gorino-data/assets/m3.2-mjcf/robot.xml" \
GORINO_TEST_ASSETS="$PWD/gorino-data/assets" \
  .venv-gorino/bin/python -m pytest -q roborun-sdk/tests/test_gorino_tracks.py roborun-sdk/tests/test_gorino_physics.py
```

Without that model path the geometry/diffusion integration checks skip; bridge/agent tests still run.
Synthetic gradient/sampling checks verify implementation contracts, not learned task performance.

On macOS use `MUJOCO_GL=cgl` for the existing SDK renderer tests.
