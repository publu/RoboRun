"""Serve Gorino behind RoboRun's actual task API with a resident VLM loop.

    python -m gorino.api --assets ASSETS --checkpoint WEIGHTS --out RUN
    # In another process: Robot(api=ADDRESS).run('Approach the blue marker and wave')

Use --planner app-server for signed-in Codex, --planner relay for an external
inference client, or the default Responses backend.
"""
from collections import deque
import argparse
import json
from pathlib import Path
import signal
import threading
import time

from roborun_sdk.body import profiles
from roborun_sdk.body.autonomy import enable, InferenceRelay, ResponsesPlanner
from roborun_sdk.body.server import BodyRobot, serve
from .runtime import Runtime


class RunningAPI:
    def __init__(self, assets, checkpoint=None, *, planner=None, port=0, out=None, seconds=600, max_calls=60, visual_fixture=None):
        self.out = Path(out) if out else None
        if self.out: self.out.mkdir(parents=True, exist_ok=False)
        self.runtime = Runtime(assets, checkpoint, record=bool(out), visual_fixture=visual_fixture)
        profile_id = profiles.add_file(Path(__file__).with_name('gorino_m32.yaml'))
        self.body = BodyRobot(profile_id, self.runtime.base, self.runtime.head, robot='gorino',
                              simulated='gorino-free-base', close=self.runtime.close)
        self.body.record = False
        self.body.http_events = deque(maxlen=2000)
        enable(self.body, self.runtime, planner or InferenceRelay(), seconds=seconds, max_calls=max_calls)
        self.server = serve(self.body, port=port)
        self.address = self.body.autonomy.api
        self.thread = threading.Thread(target=self.server.serve_forever, name='gorino-http', daemon=True)
        self.thread.start()

    def close(self):
        stop = self.body.stop()
        deadline = time.monotonic()+3
        while self.body.current is not None and time.monotonic()<deadline:
            time.sleep(.01)
        self.server.shutdown(); self.server.server_close(); self.thread.join(timeout=3)
        self.runtime.close()
        if self.out:
            self.runtime.save(self.out)
            (self.out/'tasks.json').write_text(json.dumps(self.body.tasks(), indent=2))
            (self.out/'shutdown-stop.json').write_text(json.dumps(stop, indent=2))


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--assets', required=True); p.add_argument('--checkpoint'); p.add_argument('--out', help='Optional rolling ten-minute capture directory')
    p.add_argument('--crossing', action='store_true', help='Add two walkers with periodic crossings')
    p.add_argument('--pedestrian', action='store_true', help='Include a moving simulated walker')
    p.add_argument('--port', type=int, default=8120); p.add_argument('--planner', choices=['responses','relay','app-server'], default='responses')
    p.add_argument('--model'); p.add_argument('--seconds', type=float, default=600)
    args = p.parse_args()
    from .pedestrian import crossing, pedestrian
    if args.planner == 'app-server':
        from .app_server import AppServerPlanner
        planner = AppServerPlanner(args.model)
    elif args.planner == 'responses':
        from openai import OpenAI
        planner = ResponsesPlanner(OpenAI(max_retries=0), args.model or 'gpt-6.1-sol')
    else:
        planner = InferenceRelay()
    api = RunningAPI(args.assets, args.checkpoint, planner=planner, port=args.port, out=args.out, seconds=args.seconds,
                     visual_fixture=crossing if args.crossing else pedestrian if args.pedestrian else None)
    ended = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: ended.set())
    signal.signal(signal.SIGTERM, lambda *_: ended.set())
    print(json.dumps(dict(ready=True, api=api.address, planner=planner.name)), flush=True)
    try:
        ended.wait()
    finally:
        api.close()
