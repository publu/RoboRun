"""Two SDK-side ports. Synthetic scenes contain no people. Offline unless --chat-url is supplied."""
from io import BytesIO
from urllib.parse import unquote, unquote_plus, urlsplit
import json
import math
import re
import threading
import time

from PIL import Image, ImageDraw

from roborun_sdk.attempts import OUTCOMES, physical_accuracy
from roborun_sdk.vlm import Agent, CameraFrame, Snapshot, StopUnconfirmed
from vlm_records import feedback, load_corrections, save_corrections, trial


class Simulation:
    def __init__(self):
        self.step = 0
        self.lock = threading.Lock()
        self.halted = False

    def stop(self):
        with self.lock:
            self.halted = True
            return dict(state="stopped", confirmed=True)

    def execute(self, proposal, expected, stopped):
        with self.lock:
            if self.halted or stopped.is_set() or self.snapshot() != expected:
                raise RuntimeError("Owner rejected dispatch")
            self.advance(**proposal["arguments"])
            self.step += 1

    def blurred_jpeg(self, camera):
        captured_at = time.monotonic()
        frame = Image.new("RGB", (320, 240), "white")
        ImageDraw.Draw(frame).rectangle(self.box(), fill="red")
        out = BytesIO()
        frame.save(out, format="JPEG")
        return CameraFrame(self.camera, out.getvalue(), captured_at, redacted=True)

    def observe(self, telemetry, **kwargs):
        sensors = {self.camera: dict(frame=self.camera + "_optical", blurred_jpeg=True,
                                     image_px=[320, 240], origin="top left, right/down")}
        telemetry.update(source="simulated", tick=self.step, red_box_xyxy_px=self.box())
        return Snapshot(self.camera + "-sim", str(self.step), sensors, self.tools,
                        telemetry, not self.halted, **kwargs)


class Bench(Simulation):
    camera = "wrist"
    tools = {"grasp": dict(frame="bench_base, +x right, fixed approach",
                           parameters={"x": ["mm", -40, 40], "opening": ["mm", 0, 50]})}
    x = 0
    opening = 50

    def __init__(self, tactile=True):
        super().__init__()
        self.pads = ("finger",) if tactile else ()

    def box(self):
        x = 160 + 2 * (20 - self.x)
        return [x - 10, 110, x + 10, 130]

    def snapshot(self):
        pad = dict(ok=True, age_s=.25, pads={"finger": dict(contact=False)})
        return self.observe(dict(tool_x_mm=self.x, opening_mm=self.opening, frame="bench_base",
                                 calibration="2 px/mm at table, tool center u=160"),
                            pads=self.pads, tactile=pad if self.pads else None)

    def advance(self, x, opening):
        # Simulated 12 mm tracking error on the first approach.
        self.x, self.opening = x - (12 if not self.step else 0), opening


class Cart(Simulation):
    camera = "forward"
    tools = {"drive": dict(frame="base_link, x forward, yaw CCW, no lateral motion",
                           parameters={"vx": ["m/s", -.2, .5], "yaw_rate": ["rad/s", -1, 1],
                                       "duration": ["s", .1, 1]})}
    x = y = yaw = 0.

    def box(self):
        u = 160 + round(80 * self.yaw)
        size = 20 + round(30 * self.x)
        return [u - size, 120 - size, u + size, 120 + size]

    def snapshot(self):
        return self.observe(dict(odometry=dict(frame="odom", x_m=self.x, y_m=self.y, yaw_rad=self.yaw,
                                                source="simulated wheel encoders", drift_possible=True)))

    def advance(self, vx, yaw_rate, duration):
        for _ in range(100):
            self.yaw += yaw_rate * duration / 100
            distance = .9 * vx * duration / 100
            self.x += distance * math.cos(self.yaw)
            self.y += distance * math.sin(self.yaw)


def mock(context, jpeg):
    """Scripted answers using the simulator's tracker and feedback, no visual inference."""
    state = context["observation"]["telemetry"]
    actions = [row for row in context["history"] if "executed" in row]
    first = not actions
    scene = "No image."
    if jpeg:
        with Image.open(BytesIO(jpeg)) as image:
            red, green, _ = image.split()
            from PIL import ImageChops
            box = ImageChops.subtract(red, green).point(lambda v: 255 if v > 128 else 0).getbbox()
            if box:
                scene = f"Red object near u={(box[0] + box[2]) // 2} px."
    if "odometry" in state:
        if first:
            answer = scene + " Ahead of me, I can drive forward/backward and turn, no gripper."
            action = dict(tool="drive", arguments=dict(vx=.2, yaw_rate=0, duration=1))
        else:
            command = actions[-1]["executed"]["arguments"]
            distance = command["vx"] * command["duration"]
            answer = (f"Requested {distance:.2f} m along the drive path. Wheel odometry estimates "
                      f"x={state['odometry']['x_m']:.2f} m in odom, subject to drift.")
            action = dict(tool="drive", arguments=dict(vx=.1, yaw_rate=.2, duration=.5))
    else:
        action = dict(tool="grasp", arguments=dict(x=20, opening=10))
        if first:
            answer = scene + " Center the wrist 20 mm right and close to 10 mm."
        else:
            previous = actions[-1]
            error = previous["executed"]["arguments"]["x"] - state["tool_x_mm"]
            answer = f"Target minus measured position: {error} mm. Contact unknown."
            if context.get("operator_outcome") == "miss":
                answer = "Operator reported a miss. " + answer
                if error:
                    answer += " Tracking error is a possible cause."
            if "tactile" in context["observation"]:
                answer += " Pad status: " + context["observation"]["tactile"]["status"]
    return dict(answer=answer, proposal=action)


def demo(robot, questions):
    session = Agent(robot, mock)
    for i, (question, outcome) in enumerate(questions):
        reply = session.ask(question, share_data=True, camera=robot.camera, share_image=True,
                            operator_outcome=outcome)
        print("Mock:", reply["answer"], "Preview:", reply["preview"])
        # Scripted operator for this offline simulation only.
        preview = reply["preview"]
        if i:
            expert = (dict(tool="drive", arguments=dict(vx=0, yaw_rate=.2, duration=.5))
                      if isinstance(robot, Cart) else dict(tool="grasp", arguments=dict(x=20, opening=12)))
            preview = session.takeover(expert, record=True)
            print("Expert preview:", preview)
        result = session.approve(preview["approval_id"])
        print("Feedback:", result["after"]["telemetry"])
    status = session.stop()
    print("Stop:", status, "Replay events:", len(session.replay()))
    labels = json.loads(json.dumps(session.corrections()))
    print("Operator training pair:", labels[0]["before"]["telemetry"], labels[0]["executed"])


def prompt(message):
    value = input(message + "> ").strip()
    if value.lower() == "stop":
        raise EOFError
    return value


def review(session, preview, loaded):
    print("Original preview", json.dumps(preview["action"]), json.dumps(preview["schema"]))
    choice = prompt("review, takeover, reuse NUMBER or Enter to discard")
    expert = choice == "takeover" or choice.startswith("reuse ")
    if expert:
        if choice == "takeover":
            action = json.loads(prompt("Expert action JSON (tool and arguments)"))
        else:
            index = int(choice.split(" ", 1)[1])
            if not 1 <= index <= len(loaded):
                raise ValueError("No such correction")
            action = loaded[index - 1]["executed"]
        if prompt("Record this correction locally? Type yes") != "yes":
            return
        preview = session.takeover(action, record=True)
        print("Expert preview", json.dumps(preview["action"]), json.dumps(preview["schema"]))
        if prompt("Type review to continue") != "review":
            return
    elif choice != "review":
        return
    kind = "expert" if expert else "original"
    confirmation = "approve " + kind
    if prompt(f"Type '{confirmation}' to simulate once") == confirmation:
        return session.approve(preview["approval_id"])


def replay(rows):
    for index, row in enumerate(rows, 1):
        print("Trial", index, json.dumps(row, sort_keys=True))
    print("physical_accuracy =", physical_accuracy(rows))


def private_echoes(url, header_key):
    """Match wire and decoded query forms, including fields without an equals sign."""
    query = urlsplit(url).query
    secrets = {query}
    keys = set()
    for field in query.split("&"):
        key, separator, value = field.partition("=")
        if separator:
            keys.add(key)
            secrets.add(value)
        else:
            secrets.add(field)

    def forms(parts):
        return {re.escape(form) for part in parts if part
                for form in (part, unquote(part), unquote_plus(part)) if form}

    # A key like "mode" should not hide ordinary words like "model".
    patterns = forms(secrets) | {rf"(?<!\w){key}(?!\w)" for key in forms(keys)}
    if header_key:
        patterns.add(re.escape(header_key))
    return re.compile("|".join(patterns)) if patterns else None


def interact(session, robot, loaded, rows, echo_pattern):
    outcome = None
    while True:
        question = prompt("Question, replay or stop")
        if question == "replay":
            replay(rows)
            continue
        if not question or prompt("Share question, state, outcome and action history? Type yes") != "yes":
            continue
        image = prompt(f"Share one redacted {robot.camera} image? Type yes or Enter for text only") == "yes"
        try:
            reply = session.ask(question, share_data=True, camera=robot.camera if image else None,
                                share_image=image, operator_outcome=outcome)
            outcome = None
            answer = reply["answer"]
            decoded = unquote(answer)
            if ((echo_pattern and (echo_pattern.search(answer) or echo_pattern.search(decoded)))
                    or "data:image/" in decoded.lower() or "/9j/" in decoded):
                answer = "[possible credential or image echo withheld]"
            print("Unverified model answer", json.dumps(answer))
            print("Current simulated feedback", json.dumps(feedback(reply["before"])))
            if "preview" not in reply:
                continue
            result = review(session, reply["preview"], loaded)
        except StopUnconfirmed:
            raise
        except (ValueError, RuntimeError, PermissionError, OverflowError, RecursionError):
            print("No approved result. Check the response, action and preview expiry.")
            continue
        if result is None:
            continue
        row = trial(result)
        rows.append(row)
        print("Executed", json.dumps(row["executed"]), "simulated feedback", json.dumps(row["after"]))
        while True:
            label = prompt("Operator outcome for this action (success, miss, slip, abort or none)")
            if label in (*OUTCOMES, "", "none"):
                outcome = row["outcome"] = label if label in OUTCOMES else None
                print("Operator outcome", outcome)
                break


def run(robot, questions):
    """Optional interactive conversation, still restricted to the simulation."""
    import argparse
    import os
    from roborun_sdk.vlm import ChatEndpoint

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--interactive", action="store_true")
    parser.add_argument("--save-corrections", metavar="PATH")
    parser.add_argument("--load-corrections", metavar="PATH")
    parser.add_argument("--chat-url")
    parser.add_argument("--model")
    parser.add_argument("--protocol", choices=("openai", "anthropic"), default="openai")
    args = parser.parse_args()
    if not any((args.interactive, args.chat_url, args.save_corrections, args.load_corrections)):
        return demo(robot, questions)
    chat = mock
    echo_pattern = None
    if args.chat_url:
        if not args.model:
            parser.error("--model required with --chat-url")
        try:
            chat = ChatEndpoint(args.chat_url, args.model, protocol=args.protocol, key=os.getenv("VLM_KEY"))
        except ValueError:
            parser.error("Invalid chat endpoint")
        echo_pattern = private_echoes(args.chat_url, os.getenv("VLM_KEY"))
        print("Simulation. Requests may incur charges. Destination:", chat.origin)
    else:
        print("Simulation with offline scripted answers.")
    loaded = []
    if args.load_corrections:
        try:
            loaded = load_corrections(args.load_corrections, robot)
        except ValueError as exc:
            parser.error(str(exc))
        print("Loaded corrections for review only")
        replay(loaded)
    session = Agent(robot, chat)
    rows = []
    print("Type stop at any prompt to latch Stop and exit.")
    stop_failed = False
    try:
        try:
            interact(session, robot, loaded, rows, echo_pattern)
        except (EOFError, KeyboardInterrupt):
            pass
        except StopUnconfirmed:
            stop_failed = True
            raise
        finally:
            if not stop_failed:
                print("Stop", session.stop()["state"])
    except StopUnconfirmed as exc:
        parser.exit(1, str(exc) + "\n")
    if args.save_corrections:
        corrections = [r for r in rows if r["expert"]]
        if corrections:
            try:
                save_corrections(args.save_corrections, corrections, robot)
            except (OSError, ValueError):
                parser.error("Could not save corrections. Use a new writable path.")
            print("Saved corrections", len(corrections))
        else:
            print("No corrections to save.")
