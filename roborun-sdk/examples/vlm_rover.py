"""Use --live for one interactive station turn. Otherwise simulation only."""
import sys

if __name__ == "__main__":
    if any(a == "--live" or a.split("=")[0] == "--sim-url" for a in sys.argv[1:]):
        from vlm_live import run_live
        run_live("rover")
    else:
        from vlm_demo import Cart, run
        run(Cart(), [("What can you see ahead and what movement is available?", None),
                      ("Where did we end up? Suggest a small turn.", None)])
