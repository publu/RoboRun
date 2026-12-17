"""Reproducible free-base locomotion courses. No inference service or robot required."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import hashlib
import json
from pathlib import Path

import mujoco
import numpy as np

from .locomotion import Drive, STOP_TICKS, measured_state, pose, settled
from .motion import MotionController
from .physics import PhysicsRobot

COURSES = ('lane', 'reverse', 'left', 'right', 'pivot', 'slalom', 'shuttle', 'brake', 'traction', 'nudge')


def course(index, seed):
    rng = np.random.default_rng([seed, index])
    name = COURSES[index % len(COURSES)]
    speed = float(rng.uniform(.075, .12))
    turn = float(rng.uniform(.28, .4))
    sign = 1 if (index // len(COURSES)) % 2 == 0 else -1
    friction = float(rng.uniform(.55, .75) if name == 'traction' else rng.uniform(.9, 1.1))
    force = float(sign*rng.uniform(.55, 1.1)) if name == 'nudge' else 0.
    # (forward, lateral, turn rate, ticks). Never reset between segments.
    routes = dict(lane=[(speed, 0, 0, 100)], reverse=[(-speed, 0, 0, 100)],
                  left=[(0, .03, 0, 100)], right=[(0, -.03, 0, 100)],
                  pivot=[(0, 0, sign*turn, 100), (0, 0, -sign*turn, 100)],
                  slalom=[(speed, 0, sign*turn, 100), (speed, 0, -sign*turn, 100)],
                  shuttle=[(speed, 0, 0, 100), (-speed, 0, 0, 100)],
                  brake=[(.12, 0, 0, int(rng.integers(30, 60))), (speed, 0, 0, 75)],
                  traction=[(speed, 0, sign*turn, 100)], nudge=[(speed, 0, 0, 100)])
    return dict(index=index, name=name, friction=friction, force_y_n=force,
                warmup_ticks=int(rng.integers(45, 81)), route=routes[name])


def run(robot, case, baseline=False, frame=None):
    robot.reset()
    # MuJoCo mixes sliding friction using max for equal-priority geoms.
    feet = [i for i in range(robot.model.ngeom) if 'ankle' in robot.model.geom(i).name]
    robot.model.geom_friction[[robot.floor, *feet], 0] = case['friction']
    controller = MotionController(robot)
    for _ in range(case['warmup_ticks']):
        controller.step()
    segments = []
    for *twist, ticks in case['route']:
        drive = Drive(pose(robot), twist)
        quiet = 0
        worst = 0.
        for k in range(ticks+150):
            # External force acts on the trunk for 100 ms, without writing pose or velocity.
            robot.data.xfrc_applied[robot.root, 1] = case['force_y_n'] if 35 <= k < 40 else 0.
            command = np.zeros(3)
            if k < ticks:
                command = twist if baseline else drive.command(pose(robot), k*.02)
            state = measured_state(robot, controller.step(command) if baseline else controller.walk(command))
            quiet = quiet + 1 if k >= ticks and settled(state) else 0
            reference = drive.reference(min(k+1, ticks)*.02)
            worst = max(worst, float(np.linalg.norm(reference[:2] - pose(robot)[:2])))
            if frame:
                frame(robot, case, drive, state, k, ticks)
            if (state['fallen'] or not state['finite'] or state['nonfoot_contacts'] or quiet >= STOP_TICKS):
                break
        result = drive.result(pose(robot), ticks*.02)
        result.update(start=drive.start.tolist(), end=pose(robot).tolist(), max_path_error_m=worst,
                      stop_s=(k+1-ticks)*.02 if quiet >= STOP_TICKS else None)
        segments.append(result)
        if quiet < STOP_TICKS:
            break
    history = robot.history
    peak = max(s['tilt_rad'] for s in history)
    fallen = any(s['fallen'] for s in history)
    contacts = sum(bool(s['nonfoot_contacts']) for s in history)
    stable = (not fallen and not contacts and all(s['finite'] for s in history) and peak < .25
              and all(s['stop_s'] is not None and s['stop_s'] <= 1.5 for s in segments))
    return dict(**case, segments=segments, peak_tilt_rad=peak, fallen=fallen, nonfoot_ticks=contacts,
                stable=stable, passed=stable and all(s['reached'] for s in segments))


def batch(args):
    assets, cases, baseline = args
    robot = PhysicsRobot(assets, head=True)
    try:
        return [run(robot, case, baseline) for case in cases]
    finally:
        robot.close()


def summary(rows):
    segments = [s for r in rows for s in r['segments']]
    return dict(episodes=len(rows), stable=sum(r['stable'] for r in rows), passed=sum(r['passed'] for r in rows),
                falls=sum(r['fallen'] for r in rows), nonfoot_ticks=sum(r['nonfoot_ticks'] for r in rows),
                stops=sum(s['stop_s'] is not None for s in segments), segments=len(segments),
                peak_tilt_rad=max(r['peak_tilt_rad'] for r in rows),
                slowest_stop_s=max((s['stop_s'] for s in segments if s['stop_s'] is not None), default=None),
                **{key: dict(median=float(np.median(v)), p95=float(np.percentile(v,95)), worst=max(v))
                   for key in ['position_error_m','heading_error_rad','max_path_error_m']
                   for v in [[s[key] for s in segments]]},
                failed_indices=[r['index'] for r in rows if not r['passed']])


def main(args):
    cases = [course(i, args.seed) for i in range(args.episodes)]
    if not cases or args.workers < 1:
        raise ValueError('episodes and workers must be positive')
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=False)
    report = dict(seed=args.seed, mujoco=mujoco.__version__,
                  actor_sha256=hashlib.sha256((Path(args.assets)/'bipedal_walk.onnx').read_bytes()).hexdigest())
    workers = min(args.workers, len(cases))
    with ProcessPoolExecutor(workers) as pool:
        for baseline in ([True, False] if args.compare else [False]):
            jobs = [(args.assets, cases[i::workers], baseline) for i in range(workers)]
            rows = sorted([r for results in pool.map(batch, jobs) for r in results], key=lambda r:r['index'])
            name = 'fixed_arms' if baseline else 'whole_body'
            report[name] = summary(rows)
            print(name, json.dumps(report[name]), flush=True)
            (out/(name+'.json')).write_text(json.dumps(rows, indent=2, allow_nan=False))
            (out/'summary.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
    if args.video:
        from .course_video import record
        record(args.assets, cases[:len(COURSES)], out)
    return int(report['whole_body']['passed'] != len(cases))


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--assets', required=True)
    p.add_argument('--out', required=True)
    p.add_argument('--seed', type=int, default=42)
    p.add_argument('--episodes', type=int, default=100)
    p.add_argument('--workers', type=int, default=2)
    p.add_argument('--compare', action='store_true')
    p.add_argument('--video', action='store_true')
    raise SystemExit(main(p.parse_args()))
