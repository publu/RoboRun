# Validation — December 16, 2026

This is a simulation/software milestone. No physical Gorino, live camera, microphone or hosted VLM was used.

## Current: free-base MuJoCo, diffusion and actual video inference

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
