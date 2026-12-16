"""Serve Gorino behind RoboRun's actual task API with a resident VLM loop.

    python -m gorino.api --assets ASSETS --checkpoint WEIGHTS --out RUN
    # In another process: Robot(api=ADDRESS).run('Approach the blue marker and wave')

Responses is the default inference backend; --planner relay attaches an existing
VLM caller over the local inference transport. Neither starts a scripted planner.
"""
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
    def __init__(self, assets, checkpoint=None, *, planner=None, port=0, out=None, seconds=600, max_calls=60):
        self.out = Path(out) if out else None
        if self.out: self.out.mkdir(parents=True, exist_ok=False)
        self.runtime = Runtime(assets, checkpoint, record=bool(out))
        profile_id = profiles.add_file(Path(__file__).with_name('gorino_m32.yaml'))
        self.body = BodyRobot(profile_id, self.runtime.base, self.runtime.head, robot='gorino',
                              simulated='gorino-free-base', close=self.runtime.close)
        self.body.record = False
        self.body.http_events = []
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
    p.add_argument('--assets', required=True); p.add_argument('--checkpoint'); p.add_argument('--out', required=True)
    p.add_argument('--port', type=int, default=8120); p.add_argument('--planner', choices=['responses','relay'], default='responses')
    p.add_argument('--model', default='gpt-6.1-sol'); p.add_argument('--seconds', type=float, default=600)
    args = p.parse_args()
    if args.planner == 'responses':
        from openai import OpenAI
        planner = ResponsesPlanner(OpenAI(max_retries=0), args.model)
    else:
        planner = InferenceRelay()
    api = RunningAPI(args.assets, args.checkpoint, planner=planner, port=args.port, out=args.out, seconds=args.seconds)
    ended = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: ended.set())
    signal.signal(signal.SIGTERM, lambda *_: ended.set())
    print(json.dumps(dict(ready=True, api=api.address, planner=planner.name)), flush=True)
    try:
        ended.wait()
    finally:
        api.close()
