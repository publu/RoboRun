"""Preview a transfer, or submit once and watch for up to 60 seconds."""
import argparse
import time

from roborun_sdk import Robot, RobotError


def main():
    parser = argparse.ArgumentParser(allow_abbrev=False)
    parser.add_argument("prompt")
    parser.add_argument("--side", choices=("left", "right"), required=True)
    parser.add_argument("--max-cost-usd", type=float, required=True)
    parser.add_argument("--request-id", required=True)
    parser.add_argument("--confirm", action="store_true")
    args = parser.parse_args()
    print(f"Transfer blurred top image and task for the {args.side} arm, up to USD {args.max_cost_usd}")
    if not args.confirm:
        return
    robot = Robot(timeout=5)
    try:
        job = robot.imagine(
            args.prompt, side=args.side, request_id=args.request_id,
            consent={"image_transfer": True, "paid": True, "max_cost_usd": args.max_cost_usd},
        )
        print(job["id"])
        deadline, delay = time.monotonic() + 60, 0.25
        while job["status"] in ("queued", "running"):
            if time.monotonic() + delay + robot.timeout > deadline:
                print("Polling stopped. Use the job ID to check status later.")
                return
            time.sleep(delay)
            delay = min(delay * 2, 4)
            job = robot.imagination_job(job["id"])
        if job["status"] == "succeeded":
            print(robot.vector_plan(job["id"]))
        else:
            print(job["status"])
    except RobotError as error:
        raise SystemExit(error.code) from None
    finally:
        robot.close()


if __name__ == "__main__":
    main()
