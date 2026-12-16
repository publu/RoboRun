"""Causal camera/video pose tracking with a separately paced 50 Hz MuJoCo controller.

No future frames are read by the control loop. A producer estimates the latest
person pose; control holds stale references while maintaining dynamic support.
"""
import argparse
import json
from pathlib import Path
import multiprocessing
import queue
import time

import numpy as np
from PIL import Image, ImageDraw

from .motion import ArmDiffusion, arm_indices
from .physics import PhysicsRobot
from .sim_mimic import pose_stream
from .stance import HumanReference, StanceTracker
from .timing import wait_until


def _produce(source, pose_model, seconds, packets, done, stop, errors, source_log):
    # Inference and result conversion run outside the controller's Python GIL.
    import cv2
    cv2.setNumThreads(1)
    try:
        with Path(source_log).open('w') as log:
            for sequence, (row, rgb) in enumerate(pose_stream(source, pose_model, seconds, realtime=True), 1):
                if stop.is_set(): break
                log.write(json.dumps(row) + '\n'); log.flush()
                # Bound preview IPC: a full-resolution frame must not stall servo updates.
                preview = cv2.resize(rgb, (300, max(1, round(rgb.shape[0] * 300 / rgb.shape[1]))))
                packet = dict(row=row, rgb=preview, sequence=sequence)
                try:
                    packets.put_nowait(packet)
                except queue.Full:
                    try: packets.get_nowait()
                    except queue.Empty: pass
                    try: packets.put_nowait(packet)
                    except queue.Full: pass
    except Exception as error:
        errors.put(str(error))
    finally:
        done.set()


def run(args):
    import torch
    torch.set_num_threads(2)
    out = Path(args.out); out.mkdir(parents=True, exist_ok=False)
    robot = PhysicsRobot(args.assets, head=True)
    controller = StanceTracker(robot, constrained=True)
    controller.step(robot.home, robot.data.qpos[2])
    robot.reset()
    controller = StanceTracker(robot, constrained=True)
    reference = HumanReference(robot, Path(args.assets) / 'm3.2-mjcf/robot.xml', ik_iterations=args.ik_iterations)
    if args.render: robot.render()
    policy = ArmDiffusion.load(args.checkpoint, robot) if args.checkpoint else None
    indices, generator = arm_indices(robot), torch.Generator().manual_seed(args.seed)
    if policy: policy.sample(robot.observation((0, 0, 0))[0], robot.home[indices], generator=generator)
    context = multiprocessing.get_context('spawn')
    packets, errors = context.Queue(maxsize=2), context.Queue()
    done, stop = context.Event(), context.Event()
    producer = context.Process(target=_produce, args=(args.source, args.pose_model, args.seconds,
                               packets, done, stop, errors, str(out / 'source.jsonl')), daemon=True)
    producer.start()
    try:
        packet = packets.get(timeout=30)
    except queue.Empty:
        stop.set(); producer.join(timeout=3)
        if producer.is_alive():
            producer.terminate(); producer.join(timeout=1)
        robot.close()
        raise RuntimeError('Pose capture did not start')
    began = time.monotonic(); deadline = began
    frames, timings, latencies = [], [], []
    last_sequence, late_ticks, stale_ticks, valid_ticks, wrist_ticks = 0, 0, 0, 0, 0
    failure = None
    try:
        while time.monotonic() - began < args.seconds:
            wait_until(deadline)
            now = time.monotonic()
            lateness = now - deadline
            if lateness > .02:
                late_ticks += 1
                deadline = now
            while True:
                try: packet = packets.get_nowait()
                except queue.Empty: break
            row, sequence, rgb = packet['row'], packet['sequence'], packet['rgb']
            age = now - row['acquired_at']
            if done.is_set() and now - row['delivered_at'] > .22: break
            stage_start = time.monotonic()
            fresh = 0 <= age <= .25
            ref = reference.update(row['landmarks'] if fresh else {}, now - began)
            valid_ticks += ref['valid']; wrist_ticks += bool(ref['wrist_orientation_tracked'])
            stale_ticks += not fresh
            goal = ref['goal']
            robot.set_head(ref['head_goal'])
            reference_at = time.monotonic()
            if policy and ref['valid']:
                sample = policy.sample(robot.observation((0, 0, 0))[0], goal[indices], generator=generator)[0]
                goal[indices] = np.clip(sample, np.minimum(controller.reference[indices], goal[indices]),
                                        np.maximum(controller.reference[indices], goal[indices]))
            policy_at = time.monotonic()
            state = controller.step(goal, ref['height'])
            applied_at = time.monotonic()
            if sequence != last_sequence:
                latencies.append(applied_at - row['acquired_at'])
                last_sequence = sequence
            timings.append(dict(control_tick=len(robot.history), source_sequence=sequence, source_age_s=age,
                                source_to_action_s=applied_at - row['acquired_at'], lateness_s=lateness,
                                wall_elapsed_s=applied_at - began, simulation_time_s=state['t'],
                                packet_ms=(stage_start-now)*1000, reference_ms=(reference_at-stage_start)*1000, policy_ms=(policy_at-reference_at)*1000,
                                physics_ms=(applied_at-policy_at)*1000))
            if args.render and len(robot.history) % 5 == 0:
                human = Image.fromarray(rgb); human.thumbnail((300, 480))
                canvas = Image.new('RGB', (940, 480), '#181c23'); canvas.paste(human, ((300 - human.width) // 2, 0))
                canvas.paste(Image.fromarray(robot.render()), (300, 0))
                ImageDraw.Draw(canvas).text((312, 12), f'CAUSAL LIVE CONTROL / age={age * 1000:.0f}ms / t={state["t"]:.2f}s', fill='white')
                frames.append(canvas)
            if state['fallen'] or not state['finite'] or state['nonfoot_contacts']:
                failure = 'Lost measured support'; break
            deadline += .02
    except (RuntimeError, ValueError, np.linalg.LinAlgError) as error:
        failure = str(error)
    finally:
        stop.set(); producer.join(timeout=3)
        if producer.is_alive():
            producer.terminate(); producer.join(timeout=1)
            failure = failure or 'Pose capture did not stop within three seconds'
        robot.data.ctrl[:] = 0
    elapsed = time.monotonic() - began
    producer_errors = []
    while True:
        try: producer_errors.append(errors.get_nowait())
        except queue.Empty: break
    source_rows = [json.loads(line) for line in (out / 'source.jsonl').read_text().splitlines()]
    (out / 'physics.jsonl').write_text(''.join(json.dumps(row) + '\n' for row in robot.history))
    (out / 'timing.jsonl').write_text(''.join(json.dumps(row) + '\n' for row in timings))
    if frames:
        frames[0].save(out / 'live.gif', save_all=True, append_images=frames[1:], duration=100, loop=0)
    receipt = dict(source=args.source, source_frames=len(source_rows), causal=True, lookahead_frames=0,
                   control_ticks=len(robot.history), simulated_seconds=robot.data.time, wall_seconds=elapsed,
                   achieved_control_hz=len(robot.history) / elapsed, late_ticks=late_ticks,
                   stale_reference_ticks=stale_ticks, valid_reference_ticks=int(valid_ticks), wrist_orientation_ticks=int(wrist_ticks),
                   source_to_action_p50_ms=float(np.percentile(latencies, 50) * 1000) if latencies else None,
                   source_to_action_p95_ms=float(np.percentile(latencies, 95) * 1000) if latencies else None,
                   max_foot_drift_m=max((s['foot_drift_m'] for s in robot.history), default=None),
                   max_tilt_rad=max((s['tilt_rad'] for s in robot.history), default=None),
                   nonfoot_contact_ticks=sum(bool(s['nonfoot_contacts']) for s in robot.history),
                   fallen=robot.state()['fallen'], finite=robot.state()['finite'], controller_failure=failure, producer_errors=producer_errors,
                   realtime_qualified=len(robot.history) / elapsed >= 48 and late_ticks <= max(2, .02 * len(robot.history)),
                   head_enabled=True, physical_hardware=False)
    (out / 'receipt.json').write_text(json.dumps(receipt, indent=2)); print(json.dumps(receipt))
    robot.close()
    return receipt


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    for name in ('assets', 'source', 'pose-model', 'out'): p.add_argument('--' + name, required=True)
    p.add_argument('--checkpoint'); p.add_argument('--seconds', type=float, default=30)
    p.add_argument('--seed', type=int, default=0); p.add_argument('--render', action='store_true')
    p.add_argument('--ik-iterations', type=int, default=6)
    args = p.parse_args()
    if not 0 < args.seconds <= 600: p.error('Expected duration in (0,600] seconds')
    result = run(args)
    raise SystemExit(1 if result['controller_failure'] or result['producer_errors'] or result['fallen'] or not result['finite'] or not result['realtime_qualified'] or not result['valid_reference_ticks'] else 0)
