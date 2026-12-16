"""Run an account-free task-tools benchmark, with optional real video pose inference.

The default task sequence is fixed benchmark code, not a claimed VLM response.
Use gorino.agent or gorino.voice for a hosted conversational task planner.
"""
import argparse
import hashlib
import json
from pathlib import Path

import torch

from .physics import PhysicsRobot
from .sim_robot import SimulationRobot


def main(args):
    out = Path(args.out); out.mkdir(parents=True, exist_ok=False)
    torch.set_num_threads(2)
    sim = SimulationRobot(args.assets, args.checkpoint, seed=args.seed, record=True)
    scene = sim.frame(); (out / 'initial-scene.jpg').write_bytes(scene)
    results = []
    try:
        for action in ('walk to red marker', 'wave left'):
            result = sim.body_run(action, 8)
            results.append(result)
            if result['status'] != 'done' or result['stop']['status'] != 'stopped': break
    finally:
        stop = sim.stop()
    trace = dict(planner='fixed benchmark sequence; no hosted VLM call', calls=results, final_stop=stop)
    (out / 'task-tools.json').write_text(json.dumps(trace, indent=2))
    (out / 'task-physics.jsonl').write_text(''.join(json.dumps(s) + '\n' for s in sim.physics.history))
    if sim.frames:
        sim.frames[0].save(out / 'autonomy.gif', save_all=True, append_images=sim.frames[1:], duration=100, loop=0)
    unpowered = PhysicsRobot(args.assets)
    for _ in range(100):
        state = unpowered.step(motors=False)
        if state['fallen']: break
    summary = dict(task_complete=len(results) == 2 and all(r['status'] == 'done' and r['stop']['status'] == 'stopped' for r in results),
                   task_simulated_seconds=sim.physics.data.time,
                   maximum_task_tilt_rad=max(s['tilt_rad'] for s in sim.physics.history),
                   nonfoot_contact_ticks=sum(bool(s['nonfoot_contacts']) for s in sim.physics.history),
                   unpowered_falls=state['fallen'], unpowered_time_s=state['t'],
                   diffusion_ticks=sim.controller.diffusion_steps,
                   projected_arm_channels=sim.controller.projected_channels,
                   checkpoint_sha256=hashlib.sha256(Path(args.checkpoint).read_bytes()).hexdigest() if args.checkpoint else None)
    if args.video:
        if not args.pose_model: raise ValueError('--video requires --pose-model')
        from .sim_mimic import capture, replay
        rows, images = capture(args.video, args.pose_model, 30)
        summary['mimic'] = replay(args.assets, rows, out / 'mimic', source='video_pose_inference',
                                  images=images, checkpoint=args.checkpoint, seed=args.seed)
        summary['video_sha256'] = hashlib.sha256(Path(args.video).read_bytes()).hexdigest()
        summary['pose_model_sha256'] = hashlib.sha256(Path(args.pose_model).read_bytes()).hexdigest()
    (out / 'summary.json').write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary))
    return 0 if summary['task_complete'] and state['fallen'] and (not args.video or
        (summary['mimic']['tracking_complete'] and summary['mimic']['valid_reference_ticks'] > 0 and summary['mimic']['finite'] and not summary['mimic']['fallen'] and summary['mimic']['nonfoot_contact_ticks'] == 0)) else 1


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--assets', required=True); p.add_argument('--checkpoint'); p.add_argument('--out', required=True)
    p.add_argument('--video'); p.add_argument('--pose-model'); p.add_argument('--seed', type=int, default=0)
    raise SystemExit(main(p.parse_args()))
