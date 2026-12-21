"""Interactive one-shot station walkthrough. Choose --sim-url or --live."""
import argparse
import json
import os
import sys
from urllib.parse import unquote

from roborun_sdk import Robot, RobotError
from roborun_sdk.vlm import Agent, ChatEndpoint, StopUnconfirmed
from roborun_sdk.vlm_live import LivePort
from vlm_demo import private_echoes


def require(message, phrase="yes"):
    if not sys.stdin.isatty() or not sys.stdout.isatty():
        raise PermissionError("Live consent requires an interactive terminal")
    if input(f"{message} Type '{phrase}' > ") != phrase:
        raise PermissionError("Consent or approval declined")


def run_live(kind):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--live", action="store_true")
    mode.add_argument("--sim-url", choices=["http://127.0.0.1:18120", "http://127.0.0.1:18121"])
    parser.add_argument("--chat-url", required=True)
    parser.add_argument("--model", required=True)
    parser.add_argument("--protocol", choices=("openai", "anthropic"), default="openai")
    parser.add_argument("--camera", default="front", choices=("front", "top", "left", "right", "wrist"))
    parser.add_argument("--record-sim", metavar="NEW_DIRECTORY")
    parser.add_argument("--correct-sim", action="store_true", help="Enter an expert action JSON after preview")
    args = parser.parse_args()
    if args.sim_url and not args.sim_url.endswith("18120" if kind == "arm" else "18121"):
        parser.error("Wrong simulation endpoint for this embodiment")
    if (args.record_sim or args.correct_sim) and not args.sim_url:
        parser.error("Simulation options require --sim-url")
    if args.correct_sim and not args.record_sim:
        parser.error("Correction requires --record-sim")
    if args.sim_url and (args.chat_url != "http://127.0.0.1:18080/v1/chat/completions" or args.protocol != "openai"):
        parser.error("Simulation requires the isolated local Qwen endpoint")
    if args.camera == "wrist" and not args.sim_url:
        parser.error("wrist is a simulation camera")
    key = None if args.sim_url else os.getenv("VLM_KEY")
    if not args.model.strip():
        parser.error("Missing vision model")
    try:
        chat = ChatEndpoint(args.chat_url, args.model, protocol=args.protocol, key=key)
    except ValueError:
        parser.error("Invalid provider URL")
    echoes = private_echoes(args.chat_url, key)
    robot = Robot(args.sim_url) if args.sim_url else Robot()
    port = LivePort(robot, kind, args.camera)
    agent = Agent(port, chat)
    try:
        if args.sim_url:
            print("simulated=true", kind, args.sim_url, chat.origin)
        else:
            print("Physical", kind, "at loopback :8120. Check clearance and keep physical Stop available.")
            print("Vision provider", chat.origin, "may incur charges.")
        require("Share question, measurements and tool descriptions?")
        require(f"Share one fresh blurred {args.camera} JPEG?")
        question = input("Question (ask for observations and one proposed action) > ").strip()
        if not question:
            raise ValueError("Empty question")
        reply = agent.ask(question, share_data=True, camera=args.camera, share_image=True)
        print("Before", json.dumps(reply["before"]))
        answer = reply["answer"]
        decoded = unquote(answer)
        if ((echoes and (echoes.search(answer) or echoes.search(decoded)))
                or "data:image/" in decoded.lower() or "/9j/" in decoded):
            answer = "[possible credential or image echo withheld]"
        print("Unverified model answer", json.dumps(answer))
        if "preview" not in reply:
            print("No executable proposal. No motion requested.")
            return
        preview = reply["preview"]
        print("Proposed", json.dumps(preview["action"]), json.dumps(preview["schema"]))
        if args.correct_sim:
            action = json.loads(input("Expert replacement action JSON > "))
            preview = agent.takeover(action, record=True)
        port.review(preview)
        print("Approved", json.dumps(preview["action"]))
        try:
            result = agent.approve(preview["approval_id"])
        except KeyboardInterrupt:
            agent.stop()
            raise
        if args.record_sim:
            from sim_record import save
            save(port, agent, args.record_sim)
        print("Measured after", json.dumps(result["after"]["telemetry"]))
    except StopUnconfirmed as exc:
        parser.exit(1, str(exc) + "\n")
    except RobotError as exc:
        parser.exit(1, f"Station request failed (HTTP {exc.status}). Check station state.\n")
    except (EOFError, KeyboardInterrupt):
        parser.exit(1, "Interrupted. Check station state.\n")
    except (KeyError, TypeError, AttributeError, OverflowError, RecursionError):
        parser.exit(1, "Missing or malformed station or model data. Check station state.\n")
    except (PermissionError, RuntimeError, ValueError) as exc:
        parser.exit(1, f"Live session ended. {exc}\n")
    finally:
        robot.close()
