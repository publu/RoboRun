"""Local JSON-lines robot tool session for a VLM connected through stdio.

No model is spawned here. The calling conversation/provider supplies decisions
after inspecting actual observations. The transcript records tools and feedback.
"""
import argparse
import json
from pathlib import Path
import sys

from .sim_robot import SimulationRobot


def main(args):
    import torch
    torch.set_num_threads(2)
    out = Path(args.out); out.mkdir(parents=True, exist_ok=False)
    robot = SimulationRobot(args.assets, args.checkpoint, head=True, record=True)
    print(json.dumps(dict(ready=True, planner=args.planner, tools=['look', 'robot_status', 'navigate_pixel',
                     'drive', 'look_direction', 'move', 'stop', 'close'])), flush=True)
    with (out / 'transcript.jsonl').open('w') as log:
        try:
            for line in sys.stdin:
                request = json.loads(line)
                name, arguments = request['tool'], request.get('arguments', {})
                if name == 'close': break
                try:
                    if name == 'look':
                        content = robot.frame()
                        path = out / f'observation-{robot.observation_id:04}.jpg'
                        path.write_bytes(content)
                        result = dict(**robot.last_observation, image_path=str(path.resolve()))
                    elif name == 'robot_status': result = robot.status()
                    elif name == 'move': result = robot.body_run(**arguments)
                    elif name in ('navigate_pixel', 'drive', 'look_direction', 'stop'):
                        result = getattr(robot, name)(**arguments)
                    else: raise ValueError('Unknown tool')
                except (ValueError, RuntimeError) as error:
                    result = dict(error=str(error), stop=robot.stop())
                row = dict(planner=args.planner, request=request, result=result)
                log.write(json.dumps(row) + '\n'); log.flush()
                print(json.dumps(dict(id=request.get('id'), result=result)), flush=True)
        finally:
            final = robot.stop()
            (out / 'physics.jsonl').write_text(''.join(json.dumps(s) + '\n' for s in robot.physics.history))
            (out / 'final.json').write_text(json.dumps(final, indent=2))
            if robot.frames:
                robot.frames[0].save(out / 'session.gif', save_all=True, append_images=robot.frames[1:], duration=100, loop=0)
            robot.physics.close()


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--assets', required=True); p.add_argument('--checkpoint'); p.add_argument('--out', required=True)
    p.add_argument('--planner', default='external VLM caller')
    main(p.parse_args())
