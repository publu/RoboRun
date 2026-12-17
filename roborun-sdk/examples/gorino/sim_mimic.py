"""Recorded human video -> pose -> whole-body MuJoCo stance tracking.

Capture and replay are separate, so inference latency cannot change simulation dt.
JSON input can replay published 33-landmark test fixtures without claiming camera inference.
"""
import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

from .physics import PhysicsRobot
from .retarget import LANDMARKS, OPTIONAL_LANDMARKS
from .stance import HumanReference, StanceTracker


def pose_stream(source, pose_model, seconds, *, realtime=False):
    import time
    import mediapipe as mp
    from mediapipe.tasks import python
    from mediapipe.tasks.python import vision
    from .mimic import frames
    options = vision.PoseLandmarkerOptions(base_options=python.BaseOptions(model_asset_path=pose_model),
                                           running_mode=vision.RunningMode.VIDEO, num_poses=2)
    first, last_ms, origin = None, -1, None
    with vision.PoseLandmarker.create_from_options(options) as detector:
        for rgb, timestamp in frames(source, seconds):
            if first is None: first = timestamp
            t = timestamp - first
            if origin is None: origin = time.monotonic()
            if realtime and not source.startswith(('camera:', 'visio:', 'mcap:')):
                from .timing import wait_until
                wait_until(origin + t)
            acquired_at = timestamp if source.startswith(('camera:', 'visio:', 'mcap:')) else origin + t
            ms = max(last_ms + 1, round(t * 1000)); last_ms = ms
            result = detector.detect_for_video(mp.Image(image_format=mp.ImageFormat.SRGB, data=np.ascontiguousarray(rgb)), ms)
            points = {}
            if len(result.pose_world_landmarks) == 1:
                p = result.pose_world_landmarks[0]
                points = {n: [p[i].x, p[i].y, p[i].z, min(p[i].visibility, p[i].presence)] for n, i in {**LANDMARKS, **OPTIONAL_LANDMARKS}.items()}
            yield dict(t=t, landmarks=points, people=len(result.pose_world_landmarks), acquired_at=acquired_at,
                       delivered_at=time.monotonic()), rgb


def capture(source, pose_model, seconds):
    rows, images = [], []
    for row, rgb in pose_stream(source, pose_model, seconds):
        rows.append(row)
        image = Image.fromarray(rgb); image.thumbnail((300, 480)); images.append(image)
    return rows, images


def replay(assets, rows, out, *, source, images=None, checkpoint=None, seed=0, head=False, constrained=False):
    out = Path(out); out.mkdir(parents=True, exist_ok=False)
    if len(rows) < 2 or not all(rows[i]['t'] < rows[i + 1]['t'] for i in range(len(rows) - 1)):
        raise ValueError('Need at least two source-timed observations')
    r = PhysicsRobot(assets, head=head)
    reference = HumanReference(r, Path(assets) / 'm3.2-mjcf' / 'robot.xml')
    controller = StanceTracker(r, constrained=constrained)
    arm_policy, arm_ix = None, None
    if checkpoint:
        import torch
        from .motion import ArmDiffusion, arm_indices
        torch.set_num_threads(2)
        generator = torch.Generator().manual_seed(seed)
        arm_policy, arm_ix = ArmDiffusion.load(checkpoint, r), arm_indices(r)
    (out / 'source.jsonl').write_text(''.join(json.dumps(row) + '\n' for row in rows))
    frames, index, accepted, total, diffusion_ticks, wrist_ticks = [], 0, 0, 0, 0, 0
    controller_error = None
    end = rows[-1]['t']
    for tick in range(round(end / .02) + 1):
        t = tick * .02
        while index + 1 < len(rows) - 1 and rows[index + 1]['t'] <= t:
            index += 1
        left, right = rows[index], rows[index + 1]
        landmarks = left['landmarks']
        if set(LANDMARKS).issubset(left['landmarks']) and set(left['landmarks']) == set(right['landmarks']):
            u = np.clip((t - left['t']) / (right['t'] - left['t']), 0, 1)
            landmarks = {n: ((1 - u) * np.array(left['landmarks'][n]) + u * np.array(right['landmarks'][n])).tolist() for n in left['landmarks']}
        ref = reference.update(landmarks, t)
        goal = ref['goal']
        if r.head_names: r.set_head(ref['head_goal'])
        wrist_ticks += bool(ref['wrist_orientation_tracked'])
        accepted += int(ref['valid']); total += 1
        if arm_policy and ref['valid']:
            sampled = arm_policy.sample(r.observation((0, 0, 0))[0], goal[arm_ix], generator=generator)[0]
            goal[arm_ix] = np.clip(sampled, np.minimum(controller.reference[arm_ix], goal[arm_ix]),
                                  np.maximum(controller.reference[arm_ix], goal[arm_ix]))
            diffusion_ticks += 1
        try:
            state = controller.step(goal, ref['height'])
        except RuntimeError as error:
            controller_error = str(error)
            r.data.ctrl[:] = 0
            state = r.state()
            if not r.history:
                r.history.append(dict(**state, foot_drift_m=0., root_height_target_m=controller.height,
                                      joint_reference_rmse_rad=0.))
            frames.append(Image.fromarray(r.render()))
            break
        if tick % 5 == 0:
            canvas = Image.new('RGB', (940, 480), '#181c23')
            if images:
                human = images[index]
                canvas.paste(human, ((300 - human.width) // 2, (480 - human.height) // 2))
            canvas.paste(Image.fromarray(r.render()), (300, 0))
            draw = ImageDraw.Draw(canvas)
            draw.text((12, 12), f'HUMAN / {source}', fill='white')
            draw.text((312, 12), f'MUJOCO / FREE BASE / t={state["t"]:.2f}s / tilt={state["tilt_rad"]:.3f}rad', fill='white')
            frames.append(canvas)
        if state['fallen'] or not state['finite']:
            break
    (out / 'physics.jsonl').write_text(''.join(json.dumps(row) + '\n' for row in r.history))
    frames[0].save(out / 'mimic.gif', save_all=True, append_images=frames[1:], duration=100, loop=0)
    frames[len(frames) // 2].save(out / 'comparison.png')
    receipt = dict(source=source, source_frames=len(rows), resampling='linear landmarks on 50 Hz simulation clock',
                   ticks=total, completed_ticks=len(r.history), valid_reference_ticks=accepted, simulated_seconds=state['t'],
                   controller_error=controller_error, tracking_complete=controller_error is None and total == round(end / .02) + 1,
                   fallen=state['fallen'], finite=state['finite'],
                   max_tilt_rad=max(s['tilt_rad'] for s in r.history),
                   max_foot_drift_m=max(s['foot_drift_m'] for s in r.history),
                   root_height_range_m=[min(s['xyz'][2] for s in r.history), max(s['xyz'][2] for s in r.history)],
                   root_height_tracking_rmse_m=float(np.sqrt(np.mean([(s['xyz'][2] - s['root_height_target_m']) ** 2 for s in r.history]))),
                   joint_reference_rmse_rad=float(np.sqrt(np.mean([s['joint_reference_rmse_rad'] ** 2 for s in r.history]))),
                   nonfoot_contact_ticks=sum(bool(s['nonfoot_contacts']) for s in r.history),
                   peak_requested_torque_nm=controller.peak_requested_torque, saturated_substeps=controller.saturated_steps,
                   clearance_substeps=controller.clearance_steps,
                   diffusion_arm_ticks=diffusion_ticks, wrist_orientation_ticks=wrist_ticks,
                   seed=seed, physical_hardware=False, head_fixed=not head, friction_constrained=constrained,
                   control='direct torque inverse dynamics; no servo backlash model; both feet in initial stance')
    (out / 'receipt.json').write_text(json.dumps(receipt, indent=2))
    print(json.dumps(receipt))
    r.close()
    return receipt


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--assets', required=True); p.add_argument('--out', required=True)
    src = p.add_mutually_exclusive_group(required=True)
    src.add_argument('--source', help='Video, camera:0, visio:PORT or mcap:FILE')
    src.add_argument('--landmarks-clip', help='33x3 world-landmark JSON test fixture; no detector confidence')
    p.add_argument('--pose-model'); p.add_argument('--seconds', type=float, default=30)
    p.add_argument('--fps', type=float, default=5); p.add_argument('--checkpoint')
    p.add_argument('--seed', type=int, default=0)
    p.add_argument('--head', action='store_true'); p.add_argument('--constrained', action='store_true')
    args = p.parse_args()
    if not 0 < args.seconds <= 600 or not np.isfinite(args.fps) or args.fps <= 0:
        p.error('Expected seconds in (0,600] and positive finite fps')
    if args.source:
        if not args.pose_model: p.error('--source requires --pose-model')
        rows, images = capture(args.source, args.pose_model, args.seconds)
        source = 'video_pose_inference'
    else:
        raw = np.array(json.loads(Path(args.landmarks_clip).read_text()), dtype=float)
        if raw.ndim != 3 or raw.shape[1:] != (33, 3) or not np.isfinite(raw).all():
            p.error('Expected finite [T,33,3] fixture')
        rows = [dict(t=i / args.fps, landmarks={n: [*points[j], 1.] for n, j in {**LANDMARKS, **OPTIONAL_LANDMARKS}.items()}) for i, points in enumerate(raw)]
        images, source = None, 'published_landmark_test_fixture; confidence not measured'
    result = replay(args.assets, rows, args.out, source=source, images=images, checkpoint=args.checkpoint, seed=args.seed,
                    head=args.head, constrained=args.constrained)
    raise SystemExit(0 if result['tracking_complete'] and result['valid_reference_ticks'] > 0 and result['finite'] and not result['fallen'] and not result['nonfoot_contact_ticks'] else 1)
