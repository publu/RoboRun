"""Best-effort wall-clock pacing; the measured deadline error remains authoritative."""
import sys
import time


def wait_until(deadline):
    # On macOS in a background terminal, a single 15 ms sleep was measured at
    # 133 ms. Bound those sleeps and yield near the deadline rather than allowing
    # App Nap/timer coalescing to slow the simulation clock by 7x. This is not a
    # hard-real-time scheduler and may consume a CPU core near each deadline.
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return
        if sys.platform == 'darwin':
            time.sleep(min(.001, remaining / 10) if remaining > .003 else 0)
        else:
            time.sleep(max(0, remaining - .001) if remaining > .002 else 0)
