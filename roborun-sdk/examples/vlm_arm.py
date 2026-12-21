"""Use --live for one interactive station turn. Otherwise simulation only."""
import sys

if __name__ == "__main__":
    if any(a == "--live" or a.split("=")[0] == "--sim-url" for a in sys.argv[1:]):
        from vlm_live import run_live
        run_live("arm")
    else:
        from vlm_demo import Bench, run
        run(Bench(), [("What do you see and how would you grasp it?", None),
                       ("I saw a miss. Why might that have happened? Suggest a retry.", "miss")])
