# Bring your own vision agent

From the SDK checkout root, install in a fresh environment. The examples
use Pillow. The base install needs roborun-station 0.1.x on your package
index or in your wheelhouse. The last two commands run scripted simulations.

```sh
python3.12 -m venv .venv
. .venv/bin/activate
python -m pip install . "Pillow>=10"
python examples/vlm_arm.py
python examples/vlm_rover.py
```

These use a color detector on synthetic JPEGs, scripted answers and a scripted
operator. Both show a bounded preview, approval, feedback, expert takeover of
the next proposal, Stop and local replay. The wrist example simulates a 12 mm
tracking error. The script supplies `operator_outcome="miss"` to `ask` only
after an explicit operator report. A stale finger reading
says nothing about contact. The cart asks for 0.20 m and gets an odometry
estimate of 0.18 m. Wheel slip or drift can separate that from ground truth.

## One live turn on a physical station

Use the unchanged station viewer to check the scene and clearance. Keep
physical Stop available. Supply a trusted vision endpoint and model, and
unset VLM_KEY for unauthenticated local inference. Select the script for
the physical station on loopback port 8120.

```sh
python examples/vlm_arm.py --live --camera front --chat-url "$VLM_URL" --model "$VLM_MODEL"
python examples/vlm_rover.py --live --camera front --chat-url "$VLM_URL" --model "$VLM_MODEL"
```

Confirm data and image sharing separately. The live port requires a physical
station identity and a streaming non-head camera. The SDK requires both headers
on the same local JPEG response, `X-RoboRun-Frame-Redacted: true` and
`X-RoboRun-Capture-Monotonic-Ns` (capture time in nanoseconds on the same
host's monotonic clock). These are SDK requirements. The audited T701
response lacks this evidence. Missing, duplicate, malformed, future or
stale evidence withholds the image and ends the turn before inference.
The JPEG must remain under 500 ms old through validation. Neither a blur
request nor a separate stream reading qualifies the bytes.

Review the model answer, measurements, action and exact station request.
Only typing the displayed one-time approval in a terminal permits dispatch.
The T701 direct plan offers a 1–10 mm left lift. A wheeled station must
expose measured base x/y/yaw, a blurred camera, body_move capability and
job completion in state.latest. Its preview is a 1–5 cm forward **request**
for one second, with distance enforcement dependent on the station.
Use only with a supervised local controller that enforces those limits.
A head-only station cannot share images. Missing readiness or active arm
motion suppresses tools. A changed pose invalidates review. Check measured
feedback after completion. On uncertainty use physical Stop and verify
standstill. Never retry an ambiguous dispatch. Live mode has no scripted,
text-only, simulation or replay fallback.

## Interactive review and local corrections

Use scripted answers with your own decisions, or add the HTTP options below.
Both robots remain simulated. Choose a new filename for each recording.

```sh
python examples/vlm_arm.py --interactive --save-corrections arm.json
python examples/vlm_rover.py --interactive --save-corrections rover.json
python examples/vlm_arm.py --load-corrections arm.json
python examples/vlm_rover.py --load-corrections rover.json
```

1. Ask a question. Type `yes` for data sharing, then separately `yes` for
   one image. Enter declines each prompt. Declining data skips the request.
2. Inspect the original action, units, frame and limits. Type `review` then
   `approve original` for one execution. Enter discards the preview.
3. Alternatively type `takeover` and enter an expert action. Try
   `{"tool":"grasp","arguments":{"x":18,"opening":12}}` on the arm or
   `{"tool":"drive","arguments":{"vx":0,"yaw_rate":0.2,"duration":0.5}}`
   on the rover. Consent to local recording with `yes`, inspect the replacement,
   then type `review` and `approve expert`. The original approval expires
   on replacement. The 30-second review window starts at the first preview.
4. Label each executed action `miss`, `success`, `slip`, `abort` or `none`.
   The label accompanies the next consented question. Contact remains unknown
   for absent, stale or unplugged pads. Model prose is unverified.
5. At the question prompt, `replay` shows executed actions and feedback.
   Simulated rows never count as `physical_measured`. Their
   `physical_accuracy` is None. Type `stop` at any prompt to latch Stop
   and exit. Ctrl-C also exits. An unconfirmed Stop gives emergency guidance.

After confirmed Stop, `--save-corrections` writes only executed expert rows
to a new private JSON file (POSIX mode 0600). Keep the local integrity key
at `~/.roborun/vlm-demo.key` private. Reload requires that key, the same
simulator and an unchanged file. This checks local integrity only. Loading
prints the validated records without executing them. At a **new** proposal
choose `reuse 1` to substitute the first saved action, then follow the expert
review and approval steps. Loaded history is never sent automatically.
For local training pairs use `before` and `executed` from the validated
rows returned by `load_corrections(path, robot)` in `examples/vlm_records.py`.

## Use your model

With your own running image-capable server and model, try either script with
a complete Chat Completions URL. Set VLM_MODEL to your installed vision model ID.
HTTP mode is interactive automatically. The first two examples assume an
unauthenticated local server. For Messages set MESSAGES_HTTPS_URL and
VLM_KEY separately before running the final command.

```sh
unset VLM_KEY
python examples/vlm_arm.py --chat-url http://127.0.0.1:11434/v1/chat/completions --model "$VLM_MODEL"
python examples/vlm_rover.py --chat-url http://127.0.0.1:11434/v1/chat/completions --model "$VLM_MODEL"
python examples/vlm_arm.py --protocol anthropic --chat-url "$MESSAGES_HTTPS_URL" --model "$VLM_MODEL"
```

For hosted inference, supply your own trusted HTTPS endpoint and VLM_KEY
through your environment. The demo displays only the endpoint origin.
Keep credentials out of command-line arguments. Use the default protocol for OpenAI-compatible
chat or `anthropic` for Messages. Check costs before consenting. The scripts
remain simulations. Text shares the question, current sensor and tool
descriptions, telemetry, any explicit outcome and a summary of executed
actions from the last eight events. This includes expert actions and numeric
feedback. Prior questions, answers and images stay out of automatic history.
Image adds one current JPEG. Each turn asks again.
Never put credentials or images in the text fields. Start a new session
when changing destination, robot or operator.

For an in-process model use `Agent(port, chat)` from `roborun_sdk.vlm`.
The callable receives a detached context dict and JPEG bytes or None. Return
`{"answer":"I can turn","proposal":null}` or replace null with one object
such as `{"tool":"drive","arguments":{"vx":0,"yaw_rate":0.2,"duration":0.5}}`.
HTTP models must emit this JSON as plain message text. Translate native
function calls in your own adapter if needed. Never pass a robot handle to
the model. Treat its words as unverified, even when it claims success.

## Connect a robot you own

Implement the four methods of `vlm.Port` in your project. See
[the two ports](../examples/vlm_demo.py). No SDK registry changes are needed.

1. Build `Snapshot` from connected inventory and fresh owner feedback.
   Use a unique connection instance and change revision on any material
   scene, calibration, safety or pose change. Set ready false on uncertainty.
   Describe live sensors and publish only allowed bounded numeric tools with
   frame and parameter triples of unit, minimum and maximum. Omit unavailable
   actions. Never expose generic dispatch, fault reset or approval tools.
   Use curated JSON telemetry, including timestamps, source and tracking
   evidence. For an arm select joints_rad and tool_mm from `Robot.state()`
   where available. Supply installed pad names plus `Robot.tactile()` when
   supported. Missing or stale pads (age ≥180 ms) yield null contact.
   For a rover read `BaseAdapter.state()` or the base in
   `Robot.call("GET", "/v1/body/state")`. Include odometry frame and units.
2. Mark a camera `blurred_jpeg=True` only when you can guarantee redaction.
   Return `CameraFrame(camera, jpeg, captured_at, redacted=True)` from
   `blurred_jpeg(camera)`. Use the actual capture time on the local
   `time.monotonic()` clock. Frames must be under 500 ms old. Never stamp
   a cached frame at retrieval. A wrist JPEG from `Robot.frame("right",
   blur=True)` alone lacks redaction and capture evidence. Pair it with reliable metadata
   for that frame or disable sharing. The body head endpoint ignores blur. Keep that
   raw stream local. Use a verified local face filter on your own camera
   before enabling sharing. Fail closed on filter errors.
3. Keep approval and Stop in trusted operator code. `ask` cannot execute.
   Review the exact action, schema and observation before passing the
   preview's approval_id to `approve` once within 30 seconds. A new turn
   invalidates it. This preview is a parameter review. Require the owner's
   collision checks, trajectory preview, interlocks, clearance and all
   existing permissions separately. Implement `execute` through your
   supervised owner, atomically checking the expected snapshot and Stop
   before starting. Monitor cancellation, enforce limits and deadman, and
   wait for completion and fresh feedback. Do not wire directly to motors.
   Leave tools empty for read-only deployments.
4. Wire `stop` directly to owner Stop and verify standstill independently.
   Return the owner's status dict. Only `state="stopped"` with
   `confirmed=True` confirms Stop. Otherwise `agent.stop()` raises
   `StopUnconfirmed` with emergency guidance and the owner's result in
   `.status` (None on failure to obtain a result). Treat stopping as
   potentially moving. Keep physical Stop available during model calls.
   Use one operator thread plus an independent Stop path. For live takeover
   stop first and follow owner handoff procedures. Never auto-retry an
   ambiguous result. A stopped agent stays latched.

For a pending action use `agent.takeover(expert_action, record=True)` with
recording consent. Review and approve the new preview. `agent.replay()`
returns local events including potentially sensitive model echoes. Inspect `agent.corrections()` and retain selected JSON
rows as DAgger state/action examples using before.telemetry and executed,
checking after for evidence. These in-memory labels carry no training,
upload or execution permission. For station episodes, continuous telemetry,
trajectory review and dataset export use the [existing workflow](agentic-workflow.md).

This runs beside the hosted site. Existing compatible local profiles retain
their normal viewer and controls. A Python port alone does not register a
web profile or add hosted chat. For body integration see [rover.py](../examples/rover.py).
