# Vector plan v1

A vector plan describes imagined geometry for one arm. A valid plan grants no permission to move. Signatures, ownership and source image dimensions belong outside the payload. Keep the original trace, planned path and measurements separately addressable.

```python
import json
from importlib.resources import files
from roborun_sdk.vector_plan import validate_vector_plan, vector_digest

plan = json.loads(files("roborun_sdk").joinpath("_docs/tests/data/vector_plan_v1.json").read_text())
validate_vector_plan(plan, image_size=(640, 480))
print(vector_digest(plan, image_size=(640, 480)))
```

Use the actual source width and height for every clip. The default 640 × 480 is the synthetic fixture. The SHA-256 input is ASCII JSON with recursively sorted keys, compact separators, finite numbers and Python JSON number formatting.

All fields are required. Unknown fields, scripts, URLs and motor commands are invalid.

| Field | Meaning |
|---|---|
| schema | `roborun.vector_plan/1` |
| id, job_id, observation_id, calibration_id | Each contains 1–64 ASCII letters, digits, underscores or hyphens |
| frame, side | `table` and either `left` or `right` |
| duration_s | Positive, at most 15 seconds |
| waypoints | 2–128 samples from zero to duration inclusive. Each has t_s, xyz_m (three coordinates in metres), quat_xyzw (unit norm within 1e-6) and confidence in [0,1] |
| events | Up to 128 entries with t_s and gripper_open in [0,1] |
| warnings | Up to 32 machine codes of 1–64 ASCII letters, digits or underscores, starting with a letter |
| trace | 1–4096 entries with t_s, boolean valid and uv_px. Use [u,v] inside the image for valid points and null for gaps |

Each time series increases strictly within the duration. Coordinates use a numerical ceiling of one million in absolute value. Physical reachability requires a separate calibrated check.

## Local discovery and measurement

```python
from roborun_sdk import Robot
robot = Robot()
print(robot.capabilities())
print(robot.tools())
print(robot.telemetry())
robot.close()
```

GET /v1/tools returns a roborun.tools/1 catalog with OpenAPI 3.1 paths, read-only tool definitions, JSON Schema inputs and SDK examples. A preview and approval share one Robot instance. Closing the handle discards its session.

In roborun.telemetry/1, tracking is ordered left then right. Each arm contains motors 1–7 and gripper 8 in radians. Error is measured minus reference. RMS and absolute peak cover up to 20 samples. Velocity uses rad/s, torque uses Nm and the effort percentage uses absolute torque relative to the joint abort threshold. External torque is measured minus modeled gravity and can include dynamics and friction. It does not establish contact.

Tool position in metres and roll, pitch, yaw in degrees describe FK. Linear and angular speeds use m/s and rad/s. Clearance uses mm. Camera fields include fps, age_s and drops. Tactile normal, peak and shear forces use N. Policy and provider counters include count, timeouts, last_ms, total_ms and peak_ms. Unavailable readings are null. Sparse numeric exports omit missing values. Respect freshness, gaps and controller instance boundaries when aligning feedback_at monotonic timestamps.

## Video workflow

Native `video2vector` projection runs in the hosted private service. The public client wheel has no native projection command.
Given a plan, the SDK runs `vector2video` forward kinematics and preview rendering locally. Try the bundled synthetic example in a fresh environment.

```sh
python -m pip install https://github.com/publu/RoboRun/releases/download/sdk-v0.1.13/roborun_station-0.1.13-py3-none-any.whl 'roborun-sdk[render] @ https://github.com/publu/RoboRun/releases/download/sdk-v0.1.13/roborun_sdk-0.1.13-py3-none-any.whl'
python -m roborun_sdk._docs.examples.vector2video
```

The review directory contains synthetic previews. Keep the unchanged input plan with the rollout metadata for provenance.
