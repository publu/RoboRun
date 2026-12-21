# Local MuJoCo stations

All runs here are simulation only (`simulated=true`). Never include their records in physical accuracy.
Use a checkout with the sibling roborun-station package. Set `SIM_PY` to Python with
MuJoCo, NumPy, Pillow, PyArrow and PyAV. Set `VLM_PY` to Python with CPU PyTorch,
Transformers supporting Qwen3-VL, and Pillow. Set `MODEL_DIR` to a complete local
Qwen/Qwen3-VL-2B-Instruct snapshot. From the SDK directory, run each server in its own shell.

```sh
export PYTHONPATH="$PWD/src:$PWD/../roborun-station/src"
HF_HUB_OFFLINE=1 "$VLM_PY" examples/sim_qwen.py "$MODEL_DIR"
MUJOCO_GL=egl "$SIM_PY" examples/sim_station.py arm --object .35 0
MUJOCO_GL=egl "$SIM_PY" examples/sim_station.py rover --goal 1.6 .42 --obstacle 1 -.32
```

Positions are world X and Y in metres. Change the flags at launch for new poses.
The arm has yaw, extension, lift and two opposed sliding fingers. The lift tool
retains the SDK name `lift_left`. Negative millimetres lower it. The default cube
is under the open hand. The rover moves along +X at launch and +Y is left.
The green goal and orange obstacle are collision boxes. The rover uses two driven
wheel hinges and a caster, with roll and pitch constrained.

For each client shell set the same PYTHONPATH. Both commands require interactive
consent and one-time approval. Use a new destination per turn. Add `--correct-sim`
to substitute a reviewed expert action before approval, for example
`{"tool":"forward","arguments":{"cm":7}}`. Use `--camera wrist` or `--camera top`
for other arm views. The dataset camera remains front.

```sh
chat=http://127.0.0.1:18080/v1/chat/completions
model=Qwen/Qwen3-VL-2B-Instruct
"$SIM_PY" examples/vlm_arm.py --sim-url http://127.0.0.1:18120 --chat-url "$chat" --model "$model" --record-sim sim-arm-1
"$SIM_PY" examples/vlm_rover.py --sim-url http://127.0.0.1:18121 --chat-url "$chat" --model "$model" --record-sim sim-rover-1
```

Use `Robot("http://127.0.0.1:18120").stop()` from a second client for arm Stop,
or substitute port 18121 for the rover. Stop invalidates plans and zeros velocities.
The station advances simulation time during actions and pauses between actions.
A new HTTP camera request always renders the current state. Station JPEGs contain
only scene geometry. Identical poses can produce identical bytes with new capture times.
A completed command does not establish task success.

The station keeps the last 16 tasks in memory. Use
`robot.call("GET", "/v1/sim/replay/" + task_id)` for samples, including interrupted moves.
Recorded complete turns also write `simulated-replay.json` with Agent history and 20 Hz
simulation-time samples, and `simulated-lerobot` with Parquet actions, measured state,
expert labels, and front video. Replay the MP4 locally or inspect the synchronized
rows without sending motion. Action columns are actuator setpoints, not achieved positions.

Run the opt-in tests with a private loopback namespace on Linux from the SDK directory.

```sh
export SIM_PY
unshare -Urn bash -c 'ip link set lo up && ROBORUN_TEST_MUJOCO_STATION=1 "$SIM_PY" -m pytest -q tests/test_mujoco_station.py'
```
