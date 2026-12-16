# Gorino: autonomy and human mimicry

Both tracks now run on the actual M3.2 model in **free-base MuJoCo dynamics**: gravity, floor contacts,
23 torque motors and feedback. No hardware or hosted account is needed to run the simulation benchmark.
This extends Pablo's `mimicverse-m3` integration ([PR #3](https://github.com/publu/RoboRun/pull/3)).
See [validation, including failed experiments](VALIDATION.md).

| Track | Working simulation path | Current boundary |
| --- | --- | --- |
| Conversational autonomy | Responses/Sol tools share a MuJoCo robot adapter; task tools navigate to a visible scene marker, wave, and confirm Stop from simulated velocities | Hosted provider conversation and microphone round trip have not been run; the account-free benchmark uses a fixed task sequence |
| Diffusion control | Trained 12-arm-axis, proprioception/reference-conditioned residual DDPM; four-step DDIM sampling at 50 Hz; named joint checkpoint validation and goal/rate projection | Walking remains the released 78×23 actor; this is a hybrid controller, not diffusion-only locomotion |
| Human mimicry | Real video → MediaPipe 3D pose → morphology-aware references → floating-base inverse dynamics, COM balance and foot support | Stationary stance and squat; legs project to a feasible sagittal squat, head stays fixed, no hand/finger copying or stepping planner |
| Speech | Bounded recorded-file or explicitly selected microphone input → transcription → the same task tools; optional local spoken reply | Adapter implemented; no live audio/provider acceptance in this session |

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
Its sampled motor/friction approximation omits upstream backlash; the head axes are fixed.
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
  --checkpoint gorino-data/arm-diffusion.pt --out gorino-data/mimic
```

Capture and replay are separate: video inference cannot change the physics timestep. Source frame
cadence is retained, then landmarks interpolate onto the 50 Hz clock. Invalid/low-confidence samples
hold the preceding reference; the test clip held 10 of 641 ticks. Camera/Visio input can also be captured
for replay. This is not a real-time motor relay. The stance controller projects incompatible human
leg axes into a feet-supported squat, shifts the pelvis to keep COM over support, and prioritizes
wrist clearance. Its contact force allocation is not a friction-constrained QP. Evaluate slips,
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
The current solver fits limb endpoints; it does not separately track head or wrist rotations/fingers.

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

## Remaining acceptance work

1. Broaden held-out MuJoCo tasks and human motions, including perturbations and recovery. Add a stepping planner,
   calibrated multi-view input, head/wrist orientation and identity continuity.
2. Run the hosted conversation and speech round trip against the simulation adapter. Hardware details do
   not block this simulation work. Before eventual transfer, verify the robot/runtime and measured Stop.
3. Compare recorded human motions to a simulated reference on the real geometry; measure endpoint
   error, dropout frequency, identity switches and end-to-end latency. Qualify a supported torso/arm
   tracking mode before attempting free-standing whole-body copying.
4. Add contact/support-aware motion tracking and balance control. Measure falls, slips, contact
   violations and thermal/current limits on held-out motions; raw kinematic IK is insufficient.
5. Collect synchronized robot-view demonstrations during mimic/teleoperation. Train diffusion skills,
   then evaluate held-out tasks against the existing controller before enabling VLM skill selection.
6. Connect speech input/output and test a small set of end-to-end spoken tasks with observed outcomes.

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
