# Gorino: autonomy and human mimicry

These two experimental tracks extend Pablo's `mimicverse-m3` integration ([PR #3](https://github.com/publu/RoboRun/pull/3)).
Both use the named joints of MimicVerse's M3.2 model. They are implementation milestones, not a finished autonomous robot.
See [validation and unresolved checks](VALIDATION.md) for measured results and limits.

| Track | Implemented | Still needed |
| --- | --- | --- |
| Conversational autonomy | Bounded Sol Responses tool loop over the existing RoboRun body API; local posture routing, camera observations, Stop, task results | Live provider run, microphone/speech connection, actual robot acceptance |
| Diffusion action control | Visual/proprioceptive, named-skill-conditioned DDPM; training, action chunk sampling, checkpoint joint-order checks; kinematic preview adapter | Robot-view demonstrations, held-out success evaluation, balance/contact-aware controller and physical qualification |
| Human mimicry | Webcam, video and existing Visio/MCAP adapter input; single-person 3D pose; torso-normalized limb IK on real M3.2 geometry; dropout holds and rate caps | Device verification, calibrated multi-view fusion, head/wrist orientation, reliable identity continuity, support/contact tracking and dynamic balance |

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
The new 26-joint diffusion baseline therefore runs only in the kinematic preview. Deploying it through
Onboard requires a separately versioned policy adapter and qualification; it cannot be dropped into an
existing 78x23 ONNX slot.

## Setup

From the repository root, use a separate environment (Python 3.12 recommended):

```sh
python3.12 -m venv .venv-gorino
.venv-gorino/bin/pip install -e ./roborun-station -e ./roborun-sdk
.venv-gorino/bin/pip install -r roborun-sdk/examples/gorino/requirements.txt
export PYTHONPATH="$PWD/roborun-sdk/src:$PWD/roborun-station/src:$PWD/roborun-sdk/examples"
.venv-gorino/bin/python -m gorino.assets ./gorino-data/assets
```

The downloader pins the M3.2 archive SHA-256 from Onboard v0.5.0. Downloaded geometry stays in
`gorino-data/assets/`, with its upstream GPL-3.0 license/notice. It is not bundled into the SDK wheel.
These modules currently run from the source checkout's `examples/` directory.

## First reproducible mimic preview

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
can process it; it is not a source-timed dataset export. Live Visio uses the adapter's capture clock and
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
the existing RoboRun camera setup. This is a text entry point: microphone capture, transcription and
spoken replies are not implemented here. Onboard already has a separate voice relay, but connecting it
to this tool loop requires confirming which runtime is installed on the actual Gorino.

Posture fixes in the accompanying M3 bridge require a fresh controller acknowledgment. Timeout,
controller failure and cancellation cannot report posture success. `supports_prompt()` is an optional,
side-effect-free routing hook that lets recognized local postures run without a hosted planning key.
Estimated FIFO odometry cannot confirm a measured Stop. A controller mode acknowledgment is still
not an independent physical-pose measurement.

## Diffusion training and preview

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

## Acceptance sequence for both tracks

1. Confirm robot revision, installed runtime, existing checkout and measured joint/camera interfaces.
2. Verify bridge acknowledgments, physical Stop feedback and camera freshness on that robot.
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
  .venv-gorino/bin/python -m pytest -q roborun-sdk/tests/test_gorino_tracks.py
```

Without that model path the geometry/diffusion integration checks skip; bridge/agent tests still run.
Synthetic gradient/sampling checks verify implementation contracts, not learned task performance.
