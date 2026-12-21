# RoboRun dashboard

The local dashboard runs on your computer. Start with simulation. It does not require an account or a hosted model. The hosted app at app.roborun.app will use the same built interface when that release is published.

## Install and launch

Use a fresh Python 3.12 environment with a working MuJoCo graphics backend (EGL on Linux).

```sh
python -m pip install https://github.com/publu/RoboRun/releases/download/sdk-v0.1.18/roborun_station-0.1.18-py3-none-any.whl 'roborun-sdk[sim,dataset] @ https://github.com/publu/RoboRun/releases/download/sdk-v0.1.18/roborun_sdk-0.1.18-py3-none-any.whl' mujoco==3.17.0
```

With the two 0.1.18 release wheels in `./dist`, run `python -m pip install --find-links ./dist 'roborun-sdk[sim,dataset]==0.1.18' mujoco==3.17.0`. This still uses PyPI or your configured index for dependencies. The two RoboRun wheels alone are insufficient for offline installation.

For offline use, prepare a complete wheelhouse on a connected machine with the same OS, architecture and Python version. Include both release wheels and every transitive dependency. Transfer the resulting directory to the offline computer.

```sh
# Connected computer
python -m pip download --only-binary=:all: --dest wheelhouse --find-links ./dist 'roborun-sdk[sim,dataset]==0.1.18' mujoco==3.17.0
# Offline computer
python -m pip install --no-index --find-links ./wheelhouse 'roborun-sdk[sim,dataset]==0.1.18' mujoco==3.17.0
```

The optional local model needs its own dependencies and weight files.

Run one station in a terminal. Pick the arm on port 18120 or the rover on 18121.

```sh
roborun sim arm
# Alternatively
roborun sim rover
```

Run `roborun dashboard` in another terminal and open http://127.0.0.1:18130/ . Choose **Try in MuJoCo**, select the station, then **Connect**. Verify the Simulation badge and a live image. The camera selector lists every view. If stale, restart the simulation and press Robot, then Connect.

### Your own project

For example, save this as `cart.py` in your project. The names on the left are public. Those on the right select real simulated cameras and primitives. More complex embodiments can subclass World and supply their own physics, target validation, sampling and outcome measurement.

```python
import os
import sys
from types import SimpleNamespace

if sys.platform.startswith("linux"):
    os.environ.setdefault("MUJOCO_GL", "egl")
from roborun_sdk.sim_station import World, serve

scene = SimpleNamespace(kind="rover", goal=(1.6, .42), obstacle=(1, -.32))
world = World(scene, profile="cart", cameras={"mast_cam": "front"},
              actions={"drive_ahead": "forward", "pivot_yaw": "turn"},
              sensors=["odometry"])
serve(world, port=18122)
```

Run `python cart.py`. Choose **Connect my robot** and enter `http://127.0.0.1:18122`, or launch `roborun dashboard --station http://127.0.0.1:18122`. No website changes are needed. This example remains simulated. Hardware needs its own compatible station with independent safety interlocks. Never connect physical actuators to the simulation server.

For a custom station that already runs separately, the dashboard alone needs only the base pair.

```sh
python -m pip install https://github.com/publu/RoboRun/releases/download/sdk-v0.1.18/roborun_station-0.1.18-py3-none-any.whl https://github.com/publu/RoboRun/releases/download/sdk-v0.1.18/roborun_sdk-0.1.18-py3-none-any.whl
roborun dashboard
```

For a stationary arm, reuse the imports and graphics setup above and replace the scene through the serve call. The cube position is table x and y in metres.

```python
scene = SimpleNamespace(kind="arm", object=(.35, 0))
world = World(scene, profile="bench",
              cameras={"ceiling": "top", "jaw_cam": "wrist"},
              actions={"pinch": "grip", "raise_head": "lift_left"},
              sensors=["joint_tracking", "tactile"])
serve(world, port=18123)
```

Aliases retain the original limits. For example, pinch accepts opening_mm from 20 to 100 mm.
Stock MuJoCo arms preview tool positions in metres using forward kinematics. Rovers preview left and right wheel targets in rad/s. A subclass can override `World.preview(action)` after schema and target validation.
For `{"tool":"pinch","arguments":{"opening_mm":40}}`, forecast on a copy of the state without changing the world.
Return a JSON object such as `{"points":[[100],[70],[40]],"unit":"mm jaw opening","simulated":true,"physical_accuracy_eligible":false}`.
Each inner array holds one ordered sample with consistent coordinate order and units. Convert metres to mm for this display. A forecast is neither execution nor approval.

## Connect a vision model

### GPT-6.3 Astra via Codex app-server

Sign in with the Codex CLI on the station host. In **02 / Connect a model**, select
**Codex app-server · GPT-6.3 Astra** and **Save & check**. The dashboard starts an
ephemeral, read-only app-server over stdio and checks the signed-in account and
exact requested model ID without sending a frame. The default is `gpt-6.3-astra`. Each check and image request requires an explicit `openai` provider and the exact model ID.
You can edit the ID. A different selection by the server blocks the request.
There is no automatic fallback and no local model, weights or HTTP URL required.

Review the verified ID, destination and camera before sharing. Each consented
request sends one fresh JPEG, camera ID, instruction, action definitions, provenance
and response format to **OpenAI via signed-in Codex app-server**. This uses the
host account and may consume its usage allowance. Use a trusted station and
browser. STOP cancels an in-flight planner process and clears sharing. Changing
camera or model, reconnecting or restarting also requires fresh consent.

The planner can describe or propose. It cannot run tools or operate motors.
Station validation and separate approval still apply. `--t701` stays review-only.
Only an explicitly commissioned station can accept hardware approvals with
`--t701-commissioned` under the prerequisites below.

### Optional offline Qwen or compatible HTTP models

For local CPU inference, use a separate Python 3.12 environment. Download the Qwen snapshot once with the Hugging Face CLI. The server reads local files only. CPU inference was tested with Transformers 5.5.4 in the build walkthrough and 5.24.1 in independent verification. The command below selects the latter. The tested CPU pair was torch 2.16.0+cpu and torchvision 0.29.2+cpu. The SDK wheel bundles the example Python modules under `roborun_sdk._docs.examples`, so the module command runs without a checkout.

```sh
python -m pip install https://github.com/publu/RoboRun/releases/download/sdk-v0.1.18/roborun_station-0.1.18-py3-none-any.whl https://github.com/publu/RoboRun/releases/download/sdk-v0.1.18/roborun_sdk-0.1.18-py3-none-any.whl
python -m pip install torch --index-url https://download.pytorch.org/whl/cpu
python -m pip install torchvision --index-url https://download.pytorch.org/whl/cpu
python -m pip install 'transformers==5.24.1' pillow huggingface_hub
python -m roborun_sdk._docs.examples.sim_qwen --help
hf download Qwen/Qwen3-VL-2B-Instruct --local-dir ./qwen
python -m roborun_sdk._docs.examples.sim_qwen ./qwen
```

Select **Local offline Qwen3-VL-2B** or choose OpenAI compatible and enter `http://127.0.0.1:18080/v1/chat/completions` and `Qwen/Qwen3-VL-2B-Instruct`, then **Save & check**. Other compatible servers must list the model ID at GET /v1/models and accept images at the full chat completions or Anthropic messages URL. Use HTTPS outside loopback. For authentication set ROBORUN_MODEL_ENDPOINT to that exact URL and ROBORUN_MODEL_KEY in the station environment before launch. Keep credentials out of URLs and forms. A hosted model may charge for requests.

## Dashboard data for custom clients

Both `GET /v1/capabilities` and `GET /v1/status` include `compatible_models` on agent stations.
Each entry has `family`, `protocols`, `default_model`, `cameras`, `actions`, `modes` and
`proposal_only`. Use the camera and action IDs advertised by this station. For example,
a station with one camera and a single lift action could advertise this entry.

```json
{"family":"codex","protocols":["codex"],"default_model":"gpt-6.3-astra","cameras":["top"],"actions":["lift_left"],"modes":["describe","task"],"proposal_only":true}
```

The other families are `offline` (local Qwen using the `openai` protocol) and `byo`
(`openai` or `anthropic`, with a null default model). Choose one protocol when configuring
the model. Discovery performs no provider checks and grants no sharing or execution
permission. Check the selected model and provider and obtain session consent. A station
without actions advertises only `describe`. A disconnected station or one with no
eligible camera returns an empty list. Readiness, interlocks and frame freshness still
apply to every request.

### Skills and model discovery

Use the dashboard session header `X-RoboRun-Session` on writes. Keep the session on
the station that issued it. Stop and station or camera changes require fresh consent.

* `GET /v1/agent/skills` lists `builtins` and `custom` prompt templates for this profile.
  To save a prompt, POST a JSON object to the same URL with `name` (80 characters),
  `description` (320, may be empty), `instruction` (2048) and `kind` (`describe` or `task`).
  Supply the returned `skill.id` to edit an existing prompt. To delete it, send
  `DELETE /v1/agent/skills/{id}` with an empty body. Built-ins are immutable.
  Up to 50 custom skills are stored in a private file under `~/.local/share/roborun`.
  Avoid putting credentials in prompts.
* To use a skill, submit its instruction, selected camera and kind as `mode` through
  `POST /v1/agent/ask`. A task can produce a proposal only. Review the preview and
  explicitly approve or reject it. Simulation and local review proposals expire
  after 26.5 seconds. Commissioned plans retain their shorter station deadline.
* `GET /v1/agent/local-models` reads catalogs on loopback ports 11434, 8000 and
  1234. Each entry in `servers` includes the endpoint, protocol, label, model IDs
  and reachability. Discovery neither starts a model nor tests vision capability.
* To check a second model, POST its `protocol`, `model` and HTTP `endpoint` to
  `/v1/agent/model/check`. Omit the endpoint for Codex. A successful check
  updates `checked_models` for this session without sending an image or changing
  the active selection. An empty object checks the current selection. Switching
  to a checked model still clears sharing. Compare needs separate consent for
  every destination on the same frame.

### Models for the connected robot

Open **Models** to see planners, local models, fast checks and policies.
The catalog shows where a request runs and what a check has measured. A policy
family is a setup option. It has no active checkpoint and cannot run on a robot.

* `GET /v1/agent/catalog?camera=front` returns `roborun.catalog/1`. Pass the
  current camera ID. Use `include=hidden` to inspect incompatible entries.
  Keep the ETag for that query and send it in `If-None-Match` to reuse a
  cached response on HTTP 304.
* Use the dashboard session for writes. POST an empty object to
  `/v1/agent/catalog/rescan` to refresh local discovery. To configure a server,
  POST `preset`, `protocol`, `endpoint`, `model` and `key_env` to
  `/v1/agent/catalog/endpoint`. Supply only the name of the environment variable
  holding the credential on the station. Never send a key in JSON or a URL.
* POST an entry's `id` to `/v1/agent/catalog/check` to check reachability
  without sharing an image. POST the `id` to `/v1/agent/model` to select it,
  then review and renew camera sharing.
* Visual fast checks are for review questions on the stock **simulated arm**
  front camera only. Other robots, remapped cameras and modified views are
  outside this calibration. The station abstains before visual inference.
  Telemetry still uses the selected camera's measured age. An age at or above
  `camera_stale_after_s` is stale. A fast check never grants motion authority.

### Optional arm geometry

MuJoCo joint rows include a `role` of `arm`, `gripper` or `base`. A gripper finger
resting at its normal travel endpoint should not raise an arm warning. Keep its
actual position and limits visible. A missing baseline training date in Evals is
JSON null, not a timestamp.


When available, `telemetry.link_points_m` maps each arm ID to four finite XYZ triples in
metres. Render the points in order from the current poll only. Clear them on disconnect,
missing data or a change of station. Label the drawing **Model geometry · not
contact-verified**. It is unsuitable for collision checking or authorizing motion.

* The MuJoCo polar arm uses `left` for the yaw-axis intersection with the rail, carriage,
  hand and TCP in world coordinates. The fourth point equals `telemetry.tool_pos_m`.
  The rover has no arm points.
* For T701, set `ROBORUN_T701_SDK_DIR` before starting the dashboard to a trusted local
  vendor SDK directory containing `T701-HT_URDF/urdf/T701-HT.urdf` and
  `T701-HT_robot_param/T701-HT_{left,right}.yaml`. Both review and commissioned
  adapters can use it. The model is read once at adapter startup. No meshes, extra
  physics library or additional requests are needed.
* T701 points for `left` and `right` are the shoulder, elbow and wrist (link frames
  2, 4 and 7), then the station tool point in the same base frame. The fourth point
  equals `telemetry[side].tool_pos_m`. The map `telemetry.gripper_rad` contains finite
  gripper readings by side while connected. The nested arm fields remain available. If the local model is absent or unsupported,
  feedback is stale, or either computed TCP disagrees with the reported point by
  more than 0.01 mm, use the ordinary tool and joint readouts instead.

## Physical T701-HT review

A reachable controller with fresh feedback stays connected during brief workspace
camera delays. **Waiting for workspace feedback** pauses tasks and invalidates
pending previews. Scene questions can still use a fresh selected frame while
stationary. The dashboard prefers a streaming top camera on connect and lists
each camera’s state and age. Changing cameras requires new sharing consent.
A lost connection clears sharing. Check the address and any port forwarding,
then choose Retry. Commissioned control retains its full readiness requirements.

Install the matching release wheels with the SDK cameras extra. On the station host, start `roborun dashboard --t701` and open <http://127.0.0.1:18130/>. Override `--camera-socket` for a nonstandard camera broker. Select **t701_ht**. The older `--t701-read-only` mode serves status and camera names only.

The review adapter reads local telemetry on port 8120 using GET only. It obtains verified acquisition time and RGB together from the local broker and applies the SDK face filter before JPEG encoding. Face detection can miss people. Review the camera and model destination before sharing. A new session or camera change requires new consent. Scene questions cannot create executable proposals.

The adapter maps side-specific absolute gripper angles (0–2.1 rad) or XYZ tool deltas (±0.5 m per axis) to native steps. Review both arms’ model-relative clearances and any missing references. An inactive arm more than 35 mm below its configured table fails the teleoperation entry check. This does not prove contact or indicate a recovery direction. Check encoder registration and the physical table on site. The preview estimates clearance at fixed orientation. A change in either arm’s encoder readings invalidates the proposal. Corrections capture the original run’s camera, identified before review. It cannot certify reachability or collision clearance. Approval is refused even when telemetry is healthy. On-site commissioning and a separate execution-capable station are required. STOP cancels pending local work and consent. Use the physical emergency stop for the arm. Before and after images bracket review only. Corrected labels never count as executed demonstrations.

## Commissioned T701-HT controls

Approval shows **Dispatching** immediately. **Executing** indicates an active task.
STOP remains available. In a stopped run, `stop.snapshot_at_stop_response=true`
marks `stop.task_state` as the immediate station observation. It may still read
`running`. Read the top-level `task_state` after monitoring finishes for the
terminal outcome. Treat any unconfirmed stop as an emergency.

Use this mode only with a separately commissioned local station and an on-site operator. Review mode has no motor transport. The hosted viewer, the normal API on 8120 and the viewer proxy on 8135 cannot be selected as the dashboard's commissioned endpoint.

The station owner must explicitly configure the dedicated loopback listener with `ROBORUN_OPERATOR_PORT` at supervised station startup. Use the same Linux account, network namespace and private XDG runtime directory as the station. The API listener must belong to the same process as the local SDK session issuer. For example, if the station owner selected 18135, run the following on the camera host.

```sh
roborun dashboard --t701-commissioned --station-url http://127.0.0.1:18135
```

Open <http://127.0.0.1:18130/> locally. Keep a single operator tab visible. The browser never receives the station lease. The local operator uses a separate run directory by default. Do not share a run directory between active dashboards.

Open Diagnostics to inspect both arms, camera health and frame hashes.
For a validated single-arm Cartesian move or gripper action the SDK checks
the selected arm and all global conditions. Tactile feedback is required for
tactile-dependent work and rollouts. Rollouts check both arms. The native
owner may require fresh tactile feedback and both arms for every action.
Its vetoes remain binding even when the selected arm passes local checks.

1. Verify the emergency stop, table references, both arms' encoder registration, tactile feedback, camera registration, lighting and collision clearance on site. Check the owner’s commissioning record. The station's motion_enabled reports movement or holding. A stationary review requires it to be false. It conveys no permission to start. Resolve any warning through the hardware owner. This dashboard has no fault-clear, enable or reset control.
2. Request a typed action, a model proposal after sharing consent, or enter the ID of an already reviewed local rollout. Compare the exact station plan, expiry, guard reasons and expected endpoint with the current physical scene. A preview cannot establish a collision-free path. Reject cancels that station plan.
3. Only if cleared on site, confirm the checklist and approve the specific plan within 25 seconds. Any changed pose, controller instance, stop epoch or invalidated session requires fresh review. A rollout carries its trajectory digest and needs uninterrupted heartbeat supervision. Losing the browser or station connection can interrupt supervision. Never rely on software alone to stop the robot.
4. STOP requests a measured station stop and clears sharing. If unconfirmed, use the physical emergency stop immediately. Check measured deltas and review the stored frames and samples. A correction to a direct action creates a new plan for separate approval. Reopening history never executes a plan.

Invalid model responses retain an error, digest and byte count. The ordinary record omits the invalid model text.

## Run, review and improve in simulation

1. Check the separate Robot and Model indicators. Read the sharing summary, check the consent box and choose **Ask about scene**. Each request shares one fresh selected JPEG, your instruction and the available actions. Changing cameras requires new consent.
2. Ask for one bounded motion such as “Drive forward 10 cm.” Inspect the exact tool, values and predicted effect. Approve once or reject. **STOP** interrupts motion and clears consent. Reconnect and ask again if a proposal expires. A model may misunderstand the scene or return no usable action.
3. On a fresh arm, try “Close the gripper to 40 mm using grip.” The hand starts above the cube. No contact after closing counts as a miss. Open **Recent runs**, select the attempt, compare frames and check contact and tracking. **Replay** scrubs the recorded timeline without moving anything.
4. Choose **Teach a correction**. Check the current pose. For example, reopen to 90 mm to prepare another approach. Select **Review correction**, verify the exact values and choose **Approve Correction**. This records the original proposal and your executed label together. Success on reopening does not establish a successful grasp.
5. Reopen the correction after refresh or restart. Reconnect if necessary. The model configuration and runs persist locally, while approvals do not. Default storage is `~/.local/share/roborun/runs`, configurable with `--runs-dir` on the station. Each run has its own directory.
6. In the completed correction choose **Export LeRobot v2.1**, **Train offline policy**, then **Evaluate candidate**. The run folder contains the lerobot dataset, replay, weights and metrics. The eight-pass residual-bc-v1 fit learns one offset per actuator from the first 80% of samples (rounded down). The remaining chronological frames compare candidate and hold-v1 mean squared control error. Hold uses measured joint positions for position control and zero wheel velocity for the rover. Compare channel errors in train.json and eval.json when units differ.

Simulation only · excluded from physical accuracy. Simulation records carry `simulated=true` and `physical_accuracy_eligible=false`. A single episode measures imitation on that trace. It cannot establish independent task success or hardware safety. No policy is deployed.

Exported simulation MP4s carry both flags in container metadata and a comment. Check the original file with PyAV. Players may hide custom tags and transcoding or remuxing may strip them. These tags apply to the file, not individual frames.

Standard LeRobot `tasks.jsonl` and `episodes_stats.jsonl` inherit simulated=true and physical_accuracy_eligible=false from the enclosing simulation dataset’s meta/info.json and episode records. Keep those files together. Detached rows alone cannot establish provenance.

## Video workflow

Native `video2vector` projection runs in the hosted private service. The public client wheel has no native projection command.
Given a plan, the SDK runs `vector2video` forward kinematics and preview rendering locally. Try the bundled synthetic example in a fresh environment.

```sh
python -m pip install https://github.com/publu/RoboRun/releases/download/sdk-v0.1.18/roborun_station-0.1.18-py3-none-any.whl 'roborun-sdk[render] @ https://github.com/publu/RoboRun/releases/download/sdk-v0.1.18/roborun_sdk-0.1.18-py3-none-any.whl'
python -m roborun_sdk._docs.examples.vector2video
```

The review directory contains synthetic previews. Keep the unchanged input plan with the rollout metadata for provenance.
