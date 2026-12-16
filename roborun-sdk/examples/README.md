# Examples

Small, runnable examples of building on Roborun from your own files. [docs/BUILDING.md](../docs/BUILDING.md) explains
each extension point; `roborun new my-robot` writes a starter project with a driver, rules and a task client.

| File | What it shows | Run it |
| --- | --- | --- |
| `minimal_arm.py` | The smallest arm driver: an `ArmAdapter` with `read()` and `command()` | `python minimal_arm.py` (starts it on a station on a free port) |
| `folder_camera.py` | Your own camera: a class whose `read()` returns RGB images | `python folder_camera.py FOLDER_OF_IMAGES` |
| `keep_out_box.py` | A rules file: the gripper stays out of a box on the table | `python keep_out_box.py` |
| `robot_client.py` | A command line on `roborun_sdk.client.Robot`: tasks, live stream, Stop, a camera frame | `roborun python robot_client.py status` (needs `roborun up`) |
| `rover.py` (+ `my_rover.yaml`, `my_rover.xml`) | Your own robot body: a diff-drive rover with a fixed camera, its profile and its simulation model | `roborun python rover.py` (offline), `--mujoco` (simulated), `install` (then `roborun up --profile my_rover --sim room`) |
| `mimicverse_m3.py` (+ `mimicverse_m3.yaml`) | A real humanoid: the MimicVerse M3 walks with MimicVerse's own locomotion controller; posture prompts (get up, gorilla, stand) run on the robot | on the robot: `roborun up --profile mimicverse_m3 --body mimicverse_m3.py:M3Body` |
| `llm_tools.py` | The robot as an LLM's tools: specs (JSON Schema) and `call_tool()` for look, run a task, arm state, Stop | `roborun python llm_tools.py tools` |
| `dreamlabs_policy.py` | A DreamLabs policy (Dream-1) on two YAM arms through Roborun, from Python: check, shadow, run | `roborun python dreamlabs_policy.py check` (needs `pip install 'roborun-sdk[dreamlabs]'` and your DreamLabs credentials) |
| `my_policy.py` | Your own policy: a provider that sways the wrist, run as a Roborun task through every limit and Stop | `roborun policy run --provider my_policy.py:Sway --arms left --prompt "sway"` (needs `roborun up`) |

Run them with `roborun python FILE`: Roborun's own Python, where `roborun_sdk` is installed. `roborun docs --examples DIR`
copies them out of an installed Roborun.

Experimental Gorino autonomy and human mimicry (source checkout):
[run guide](https://github.com/publu/RoboRun/tree/codex/gorino-dual-track-20261216/roborun-sdk/examples/gorino).
