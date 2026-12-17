# Validation — December 16, 2026

This is a simulation/software milestone. No physical Gorino, live camera or microphone was used.
The December 16 relay tests below predate the independent app-server runs on December 17 UTC.

## App-server dialogue

[Measured tasks and trace hashes](validation/dialogue-20261217.json) · [Run instructions](README.md#talk-to-gorino)

Six MuJoCo sessions used a signed-in Codex app server (CLI 0.178.0, account default model).
The test driver supplied natural-language prompts. The model selected actions from head images,
state and history. The original relay was unused. Ten tasks completed and two were deliberately
interrupted. All twelve returned measured final Stop. No fall or non-foot floor contact was sampled.

- A left wave followed by “Now the other one” moved the left and right shoulders respectively
  by 0.98 and 0.90 rad. A new instruction combined spreading both arms (0.91 rad each) with a
  0.30 rad nod. The arm residual checkpoint and released biped actor were unchanged.
- A 15 cm forward request ended with 1.34 cm position error. Through the native
  `roborun_sdk.cli body serve` startup path a separate single prompt produced a short drive
  followed by a 0.40 rad head shake. A visual question identified the walker’s legs and the two
  floor markers without issuing a motion command.
- A twelve-second follow used 120 depth measurements. Estimated range changed from 1.37 m to
  0.73 m for a requested 0.70 m. This measures the visible surface of a moving synthetic figure.
  Only the renderer receives the trajectory. No person recognition or real sensor was tested.
- One continuous console session transcribed a synthetic spoken WAV, waved, followed the walker,
  interrupted following to nod and cancelled another instruction during planning before any motion.
  A new task was observed 0.76 s after requesting replacement during follow, including polling.
  This is one observation, not a stop latency bound. GPT decisions took several seconds each.
- A separate 96.6 simulated second direct-controller check followed for 25 s, then removed
  the target mid-action. The second action failed as intended with measured settling. The robot
  stayed upright during 64 seconds of idle and then waved. Both non-recording trace buffers
  held 250 samples. This does not establish day-long uptime or recovery after a fall.
- The microphone and physical body were unused. Live capture, acoustic feedback, crowded scenes,
  terrain, arbitrary gestures and physical Stop remain unqualified. The macOS renderer warned
  of limited depth precision. An initial unrelated rover test selected Linux EGL. The macOS
  rerun used `MUJOCO_GL=cgl`.

### Following through a crossing

December 17 UTC. [Trial data and trace hashes](validation/follow-lock-20261217.json) ·
[Try it with GPT](README.md#following-through-a-crossing) · [Controller](visual_track.py).

The earlier depth-only failures below motivated a fixed color reference and motion checks.
The controller sees the simulated head camera, its calibration and odometry. Only the renderer
and offline scorer use the scripted positions. The walkers have no collision geometry.

| Direct MuJoCo trial | Runs | Outcome |
| --- | ---: | --- |
| Solo, separate walkers, same-depth crossing | 12 | Tracked blue for 70 of 70 samples per run |
| Closer walker blocking view, or original absent for 0.9 s | 8 | Paused and resumed on blue |
| Replacement in place or after walking 32 cm alongside | 8 | Braked on disappearance and ended with loss |
| Second blue walker visible | 4 | Stopped on ambiguity |

All 32 met their scenario criteria with measured Stop, no falls and no non-foot floor contacts.
Peak tracked position error against the original fixture center was 17.9 cm or less. The earlier
build passed 27/32. Three trials saw no target after selection and two rejected partial views as
lookalikes. The rerun explicitly included all capsules in depth rendering and used the central
96% of each cluster to estimate its span. The same-depth crossing allows silhouettes to pass
through each other. The four variants include repeated controls and vary color or side where
applicable. This small synthetic set cannot estimate a real-world switch rate.

From `roborun-sdk/`, run a single trial as follows. A rejection counts as a pass only when the
specified scene requires a stop at the known time. Use a new output location for each batch.

```sh
PYTHONPATH=src:examples .venv-gorino/bin/python -m gorino.follow_trials \
  --assets gorino-data/assets --checkpoint gorino-data/arm-diffusion.pt \
  --out gorino-data/follow-check --case blocked --variant 0
```

**Signed-in app server.** In a separate RoboRun HTTP run GPT selected blue trousers from
two visible figures for 20 seconds. A green passerby crossed after four seconds of following.
The local controller braked. During the 4.70 s GPT fabric comparison, measured base speed
stayed below 0.00030 m/s. Gorino resumed, advanced 1.10 m in total and finished at a
1.003 m estimated range with Stop confirmed. The direct trials above used no model.

**Longer runs.** In an early version the walkers reversed at 25 s and obstructed the robot.
It stopped at 32.82 s. A straight-path prototype reached the end of both a 65 s local test and
a 60 s GPT test while blocked. Both stopped and reported failure. The current crossing route
continues forward, with a crossing every 12 s. A 60 s GPT run advanced 2.53 m and resumed
four times. It too ended during a crossing with no confirmed target. Timed actions keep their
deadline through pauses and report failure when the view is still uncertain at the end.

**Interrupting with a new prompt.** In one continuous HTTP session the open-ended instruction
selected a 540 s follow. After five resumptions the operator script requested a right-handed
wave during an outstanding clothing check. The console confirmed the previous stop and
submitted the new task in 0.18 s while the robot was already stationary. The subsequent
three-second wave moved the right shoulder by 0.923 rad and elbow by 0.575 rad. Both tasks
returned measured Stop. This one handoff does not bound stopping latency while walking.

**Repeated crossings.** The 92 s app-server trial advanced 4.23 m. It resumed eight times
and finished at a measured surface range of 1.043 m. Seven clothing checks accounted for
29.4 s of that interval. The robot was tracking on 535 of 920 camera updates. While tracking,
the largest error from the blue figure's center was 17.9 cm. Final Stop was confirmed with
base speed 0.000152 m/s. No falls or non-foot floor contacts were observed. Separately, when
asked to follow one of two people without specifying which, GPT asked for clarification
without issuing any motion. RoboRun marked that request failed pending a new prompt.

### Following with distractors

December 17 UTC. The original [follow controller](follow.py) tracked a single cluster of depth points
above the floor. It could not identify people. In the earlier GPT follow trial the base advanced
1.06 m. [Four direct MuJoCo probes](validation/follow-distraction-20261217.json) tested the
unchanged controller with the visual walker and a green copy. Each case ran once after about
0.8 s of settling. An earlier immediate-start attempt rejected the initial view in the pair case.

- The lone walker stayed tracked across 70 samples. Adding a second figure 85 cm to the side at
  simulation time 2 s triggered a lost-target stop. The robot settled by 2.58 s.
- With the second figure 32 cm to the side at 2 s and the original removed at 3.4 s, the robot
  followed the remaining figure and reported success. The final heading was −0.432 rad versus
  +0.012 rad in the control. Replacing the original at the same location and then moving the
  replacement sideways also went undetected. No claim of identity retention is supported.

## Locomotion courses

December 17 UTC. [Measurements, failed trials and trace hashes](validation/locomotion-20261217.json)
cover ten flat-floor courses with the released M3.2 biped actor, free base and actuated head.
The simulator advances 5 ms physics steps and samples tracking and contacts every 20 ms.
These are policy tests with predetermined commands. They require no hosted inference.

| Run | Passed | Median endpoint error | 95th percentile | Slowest confirmed stop |
| --- | ---: | ---: | ---: | ---: |
| Fixed home arms and raw velocity, seed 42 | 34/100 | 4.86 cm | 19.71 cm | 1.54 s, one unconfirmed |
| Whole-body tracking, seed 42 | 100/100 | 1.38 cm | 3.43 cm | 1.00 s |
| Whole-body tracking, seed 93017 | 300/300 | 1.37 cm | 3.56 cm | 1.02 s |

The baseline reconstructs the earlier neutral arm override and raw drive commands under the same
scoring and stop checks. No arm checkpoint is needed for these comparisons. Both batches vary
warmup and friction, with speed, turn rate, duration or force varied where applicable. Courses
cover forward, reverse, left and right steps, opposing pivots, S-turns, out-and-back, interrupted
travel with restart, reduced friction and a 100 ms lateral trunk force. Each segment starts from
its actual pose. Multi-segment trials retain the full physical state. The course runner measures
segment errors independently, so the results do not bound accumulated long-route drift.

Across 560 final segments there were zero falls or sampled non-foot floor contacts. Peak tilt
was 0.1201 rad. Median endpoint error was 1.38 cm, p95 was 3.54 cm and worst was 4.98 cm.
The p95 heading error was 0.0913 rad. The worst in-motion path error was 6.18 cm.
A passing course requires finite state, tilt below 0.25 rad, no fall or non-foot floor contact,
and measured settling within 1.5 s on each segment. Each endpoint must be within 6 cm and
0.18 rad with at least half the requested projected progress for translations of 2 cm or more
and turns of 0.1 rad or more. Stop requires five consecutive supported samples below 0.01 m/s
base speed, 0.02 rad/s absolute yaw speed and 0.3 rad/s maximum joint speed.

### Failures and retests

- Holding the arms at home could leave the feet planted in reverse. The released actor now owns
  the full body while walking. A first feedback variant passed 299/300 on seed 916. The reverse
  leg of shuttle 116 missed by 6.12 cm. Removing lateral sway correction in reverse brought the
  rerun to 300/300. The original miss remains in the receipt and the course is a regression test.
- In a scripted `Robot.run()` test a right step stalled after a diffusion wave. A timed transfer
  succeeded once and stalled on another run. Feedback now checks lateral travel and applies a
  bounded yaw correction when transfer has yet to occur. Repeated alternating steps also exposed
  leftward heading error, addressed by stronger counter-steering. All 24 varied delay and diffusion
  seeds passed the right-step handoff test. The final HTTP run completed reverse, forward, right
  wave, right step, left step and confirmed Stop. This checks the API with a scripted planner.
- These results cover the tested short commands on a plane. Terrain, arbitrary command combinations,
  independent GPT planning, physical telemetry and hardware remain unverified by this suite.

## Current: native RoboRun API autonomy

The requested acceptance boundary is now the robot API, not direct calls to the simulation adapter.
The [API autonomy receipt](validation/api-autonomy-20261216.json) records three actual VLM-led tasks:

- The robot's resident task worker called the head-observation and bounded-action HTTP routes, using
  this conversation as the real VLM over an explicitly configured inference relay. No scripted model
  or fixed action planner supplied these decisions. Default Responses/Sol inference is implemented
  in-process; external provider-account access has not been tested.
- Two blue-marker tasks completed approach, downward visual checking, left-arm gesture and measured
  Stop through the API. One used the standard client task event stream.
- A red-marker task ran through **`roborun_sdk.cli body serve`**, the normal custom-body loader,
  `gorino_m32`, and **`Robot.run()`**. It completed red approach, downward checking, right-arm gesture
  and measured Stop. The selected depth target ended 0.1113 m away; final base speed was 0.000349 m/s
  and maximum joint speed 0.0451 rad/s. The native API correctly reported simulation.
- Continuous resident policies advanced for 306.64 / 256.08 / 251.72 simulated seconds at
  49.93 / 49.97 / 49.97 Hz, including deliberately long VLM waits. All three had zero falls and
  non-foot contacts; max tilt was 0.0911 rad. These are best-effort wall-clock rates, with occasional
  missed deadlines preserved in the receipt, not hard real-time guarantees.
- Stop while the VLM waited cancelled inference; physics advanced 0.28 s across a 0.25 s host wait.
  Stop during a two-second walking action confirmed in **0.969 s**. Ended task leases expire, stale
  model replies are rejected, and queued actions cannot resume an ended task.
- **164 targeted checks passed across runs**: eight native API/autonomy tests, 38 Gorino tests and 118 existing
  builder/custom-body checks. The standard `Robot.run()` stream, delayed Stop completion, policy
  failure, cancellation/deadline handling, model-request image payload and ownership are covered.
  A real-model regression separately checks that physics advances during inference wait and expired
  image selections are refused. Scripted planners in unit tests are explicitly test doubles, separate from the actual VLM runs.

The fixed policy integration includes one policy owner thread, continued balance during inference,
serialized bounded actions, measured Stop before terminal task status, cancellation after HTTP/model
failure, fail-closed image protection, explicit simulated custom-body metadata and normal startup
without requiring the separate motion-planning service. The physical M3 adapter exposes its existing
walking/posture policies and refuses drive when its locomotion controller/FIFO are absent.

Walking weights were not replaced or retrained in this API integration. The released walking actor
and trained arm residual DDPM remain the policies. No physical robot, microphone or external Sol
account was tested. The physical FIFO adapter's estimated odometry still cannot qualify measured Stop;
that limit is reported rather than turned into successful physical completion.

## Current extension: head-camera tools, causal tracking and guarded foot placement

[Machine-readable receipt](validation/interaction-and-contact-20261216.json) records:

- **155 regression tests passed** with the real assets: Gorino tracks/physics and existing builder/custom-body tests.
- This conversation's VLM inspected six successive egocentric RGB-D images and issued 17 tools.
  Blue approach required a fresh downward look; red required turning and re-observation. Both selected
  ground targets finished within 0.120 m, followed by a diffusion gesture, nod and measured Stop.
  Total 16.20 simulated seconds, max tilt 0.103 rad, no fall or non-foot contacts. Exact marker coordinates
  are absent from status; pixel navigation uses measured depth. Hosted-provider acceptance remains untested.
- Causal, paced actual-video inference: **651 ticks / 13.02 s / 50.00 Hz**, zero late or stale ticks,
  640 valid head/wrist/body reference ticks, source-to-action p50 **32.34 ms**, p95 **52.30 ms**.
  No fall/non-foot contact, max foot drift **0.533 mm**, max tilt 0.0455 rad. This is recorded input paced
  on a wall clock, not physical live-camera validation. The controller cannot read future frames. A second run again held 50 Hz for 651 ticks, zero late/stale
  ticks, no fall/contact violation and 40.75 ms p95 latency.
- Head/wrist recorded replay with contact QP: 12.82 s, no fall/non-foot contact, maximum foot drift
  0.877 mm. Wrist reference availability is counted; exact wrist angular accuracy is not yet measured.
- Four slow alternating steps: measured unloading, 25 mm target lift, 40 mm forward placement,
  measured landing before load transfer. **35.86 s**, maximum final placement error **4.10 mm**,
  max tilt **0.554 rad**, no fall/non-foot contacts. This is separate from human tracking.
- OSQP 1.0.5 / SciPy 1.17.1 provide bounded contact wrenches, sole CoP, friction and torque constraints.
  Only solved/solved-inaccurate results below the residual gate are accepted; iteration-limit results fail.
  Model-bound cached workspaces use weak references. Dependency dry-run resolved 68 packages.

The head has three torque-controlled joints (0.18 Nm limit), passive centering/damping and rate limits.
The egocentric camera follows the simulated head. macOS CGL reports limited depth precision without
`ARB_clip_control`; pixel deprojection is approximate and ground-height validation uses a 4 cm bound.
The simulation remains an approximate actuator/contact model, not qualified hardware control.

Preserved extension failures: the faster 1.5 s support shift fell before a completed step; a strict
landing gate exposed a hovering foot, leading to higher swing-foot task priority and a bounded downward
search before weight transfer. Early live attempts ran 10.6–15 Hz, including solver failures. Profiling
then isolated macOS background sleeps: a requested 15 ms wait measured roughly 133 ms. Process isolation,
small preview IPC, cached solvers/renderers and bounded deadline waits produced the paced result above.
The wait strategy consumes CPU near deadlines and provides measured best-effort pacing, not hard real-time.
No failures or receipts were overwritten. An absent-person negative control now exits nonzero after
saving its receipt; this also caught and fixed integer landmark-fixture serialization. Earlier 8/10 wide-motion qualification still applies.

## Earlier free-base baseline: diffusion and actual video inference

Pablo's correction was explicit: use MuJoCo and keep developing both tracks without hardware details
as a prerequisite. The earlier kinematic-only milestone below is superseded for simulation execution.

| Check | Result |
| --- | --- |
| Targeted Gorino + existing builder/custom-body regression suite | **149 passed**, with actual assets, PyTorch and `MUJOCO_GL=cgl` |
| Free-base actor walking | 20 seconds at 0.1 m/s command, no fall; 2.17 m net displacement, max tilt 0.089 rad (not a straight-line accuracy claim) |
| Motor-off negative control | Fell after 0.66 s; no stand weld or joint-pose playback |
| Task tools: marker navigation → diffusion arm wave → measured Stop | Passed, 11.72 simulated seconds; within 0.120 m of marker, no non-foot contacts, max tilt 0.073 rad |
| Actual video → MediaPipe → reference → diffusion arms + stance inverse dynamics | 12.82 seconds, 65 source frames / 641 simulation ticks; 631 valid references and 10 held ticks; no fall or non-foot contact |
| Video mimic foot drift / hip-height RMSE | Maximum **0.512 mm** / **9.63 mm**; max tilt 0.04295 rad |
| Video mimic motor demand | Peak requested 0.272 Nm, no saturated substeps; bounded direct torque control |
| Trained arm residual DDPM | 25,200 retained simulation frames, 4,000 updates; held-out action RMSE 0.01814 rad, episode split |
| Wider arm-motion stress set | **8/10** 20-second runs completed contact-clean; seed 5 contacted the floor at 2.74 s, seed 8 fell at 3.04 s |
| Complete pinned dependency resolution | Dry-run resolved 65 packages; unused declared JAX dependencies were not downloaded into the tested runtime |
| Hosted Responses/Sol and speech | Interfaces implemented; no hosted acceptance run or microphone recording |

Machine-readable evidence: [combined benchmark](validation/physics-20261216.json),
[training](validation/diffusion-training-20261216.json), and
[wide-motion failures](validation/wide-motion-stress-20261216.json).
The local benchmark command in README reproduces videos, source observations and physics traces.
Checkpoint SHA-256 is recorded in the combined receipt; weights and human footage are not bundled.

The task benchmark is a fixed sequence, **not a hosted VLM transcript**. Separately, the current
conversation's assistant inspected the rendered scene and issued the same task tools successfully;
that does not establish an unattended external provider round trip. The camera is an external scene
render, not an egocentric robot camera. The speech adapter is bounded push-to-talk/file input, not
streaming audio. The walking actor owns 11 lower-body/waist targets and the DDPM owns 12 arm targets;
the actor's action-history observation receives the actual final commanded targets.

The controller samples a four-target chunk with four DDIM denoising updates and executes its first
target each 20 ms tick. Rate/goal projection prevents sampled arm references from overshooting or
drifting away from the desired reference. The combined task receipt records 6,231 projected channel
values across 586 ticks × 12 channels (most channels are intentionally held neutral). These results
include that projection; they are not an intervention-free policy evaluation.

The wide teacher collection attempted 100 episodes and retained 63: 37 episodes failed a fall,
finite-state or non-foot-contact gate and were excluded from training, with their failure states saved
locally. The earlier small-range collection retained a failed episode and its 10/10 small-range result
is historical evidence, not qualification for the wider controller. Broad random references remain
outside a reliable operating range, as the 8/10 stress result demonstrates.

The stance path preserves support by projecting human leg references into a symmetric sagittal squat,
tracking COM over the initial stance and prioritizing wrist clearance. This loses human lateral foot
placement and independent leg motion. Head axes are fixed; head/wrist orientation and fingers are not
tracked. Contact allocation is soft inverse dynamics, not a friction-constrained QP or stepping planner.
Joint-reference RMSE in the video is 0.1203 rad; the small foot slip does not mean exact pose copying.
Capture runs before replay, so this is recorded-video acceptance, not a measured live-camera latency.

Physics environment: Python 3.12.11, MuJoCo 4.1.0, NumPy 1.26.4, ONNX Runtime 1.20.1,
PyTorch 2.6.0, MediaPipe 0.10.21 and OpenCV 4.11.0 on Apple Silicon macOS.
The walking servo approximation uses released electromechanical constants but omits backlash;
the stance tracker drives bounded torques directly. Neither is a qualified hardware adapter.

Primary source assets: [Onboard v0.5.0](https://github.com/mimicverse/onboard/releases/tag/v0.5.0),
[control runtime](https://github.com/mimicverse/onboard-robot-control),
[TensorFlow.js test video](https://github.com/tensorflow/tfjs-models/blob/master/pose-detection/test_data/pose_squats.mp4),
and [MediaPipe pose model](https://developers.google.com/edge/mediapipe/solutions/vision/pose_landmarker).
Downloads retain their own license/notice; the SDK does not bundle the upstream model or runtime source.

## Earlier milestone: kinematic scaffold (preserved)

| Check | Result |
| --- | --- |
| `tests/test_gorino_tracks.py`, with the pinned M3.2 MJCF | **24 passed**, no skips |
| Existing `tests/test_builder_experience.py` + `tests/test_custom_bodies.py` | **118 passed** |
| Additional builder + policy Stop selection | 70 passed, one timing failure; see below |
| Synthetic human landmarks → actual M3.2 geometry | 75/75 accepted; maximum joint delta 0.05 rad/frame at 30 Hz |
| Visual diffusion gradients, save/load, sampled envelopes and dataset rejection | Passed with PyTorch 2.6.0; also independently smoke-checked with 2.8.0 |
| Training entry point → checkpoint → `PreviewRobot` | Passed on a 12-frame synthetic kinematic fixture, three optimizer steps, four sampled rows |
| Local face detector on public MediaPipe `pose.jpg` | Initialized and covered one face with OpenCV 4.14.0 |
| Live MediaPipe/Visio capture, speech, free-standing tracking and physical Stop | Not run |
| Live Sol/Responses API | Not run; no `OPENAI_API_KEY` in the session environment |

Geometry/diffusion environment: Python 3.12.11, MuJoCo 4.1.0, NumPy 2.5.5, PyTorch 2.6.0
and pytest 9.2.0 on Apple Silicon macOS. Existing renderer tests need `MUJOCO_GL=cgl` here;
their Linux EGL default is invalid on this machine. The MediaPipe-compatible requirements file
is a proposed pinned setup, not a claim that the full capture stack has been acceptance-tested.
Large dependency downloads were interrupted after delays; the completed official PyTorch wheel
was installed directly for the tests above.

## Existing Stop timing failure

`test_policy_task_stop.py::test_the_door_s_stop_stops_a_policy_run_when_the_backend_hangs_or_fails[hang]`
failed its 2.5-second bound in the working tree (approximately 2.51–2.54 seconds).
A separate untouched worktree at `origin/mimicverse-m3` commit `11fc74c` first passed that case,
then failed the same case's viewer-Stop lease deadline. This is evidence of an existing
timing-sensitive failure; the overall Stop selection is **not green**. No tolerance or Stop
fallback code was altered to hide it. Investigate the timeout/fallback lease sequence before
physical acceptance. New posture/cancellation/estimated-feedback regressions pass independently.

## Meaning of the learning checks

Gradient flow, finite samples and synthetic previews do not measure task success. The tiny
fixture checkpoint is briefly optimized test data, marked unqualified for hardware. It is not
a pretrained Gorino skill. Positional IK with a fixed base establishes neither dynamic
feasibility nor contact-safe motion.

Model: [Onboard v0.5.0](https://github.com/mimicverse/onboard/releases/tag/v0.5.0), archive SHA-256
`d7fd4a0c9370ed8babfe84659e7efee5c32a17285462fc869afc3add35db6473`.
This work extends [RoboRun PR #3](https://github.com/publu/RoboRun/pull/3); its earlier reported
robot-side trial is separate from this validation.
