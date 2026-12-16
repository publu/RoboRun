# Validation — December 16, 2026

This is a simulation/software milestone. No physical Gorino, live camera, microphone or hosted VLM was used.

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
