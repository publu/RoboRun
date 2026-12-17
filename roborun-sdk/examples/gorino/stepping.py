"""Measured-support footstep planner over the constrained whole-body controller."""
import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image

from .physics import PhysicsRobot
from .stance import StanceTracker


def smooth(value):
    value = np.clip(value, 0, 1)
    return value * value * (3 - 2 * value)


class StepPlanner:
    def __init__(self, robot):
        self.robot = robot
        self.controller = StanceTracker(robot, constrained=True)
        self.feet = np.array(self.controller.positions)
        patches = np.array(self.controller.patches)
        self.centers = np.column_stack([(patches[:, 0] + patches[:, 1]) / 2,
                                        (patches[:, 2] + patches[:, 3]) / 2])
        self.com_offset = self.controller.com_origin[:2] - (self.feet[:, :2] + self.centers).mean(0)
        self.goal = robot.home.copy()
        for side, sign in [('right', 1), ('left', -1)]:
            for part, value in [('hip_pitch', .5), ('knee_pitch', 1.), ('ankle_pitch', .5)]:
                self.goal[robot.names.index(side + '_' + part + '_joint')] = sign * value
        self.steps = []

    def settle(self, seconds=2):
        for _ in range(round(seconds / .02)):
            yield self._tick(self.feet, [True, True], (self.feet[:, :2] + self.centers).mean(0) + self.com_offset, [.5, .5])

    def step(self, side, stride=.04):
        if side not in ('left', 'right') or not .005 <= stride <= .06:
            raise ValueError('Expected left/right and stride in [0.005,0.06] m')
        swing = 0 if side == 'left' else 1
        stance = 1 - swing
        start = self.feet.copy(); end = self.feet.copy()
        end[swing, 0] = max(start[:, 0]) + stride
        com_start = (start[:, :2] + self.centers).mean(0) + self.com_offset
        com_stance = start[stance, :2] + self.centers[stance] + self.com_offset
        com_end = (end[:, :2] + self.centers).mean(0) + self.com_offset
        one_load = np.zeros(2); one_load[stance] = 1
        began = self.robot.data.time
        minimum_swing_load = np.inf
        for phase, seconds in [('shift', 3.), ('lift', 1.), ('swing', 1.), ('lower', 1.), ('load', 1.5)]:
            for tick in range(round(seconds / .02)):
                u = smooth((tick + 1) * .02 / seconds)
                feet, support = start.copy(), np.ones(2, dtype=bool)
                if phase == 'shift':
                    com, load = (1 - u) * com_start + u * com_stance, (1 - u) * .5 + u * one_load
                elif phase == 'load':
                    feet = end.copy()
                    com, load = (1 - u) * com_stance + u * com_end, (1 - u) * one_load + u * .5
                else:
                    support[swing] = False
                    com, load = com_stance, one_load
                    if phase == 'lift': feet[swing, 2] += .025 * u
                    elif phase == 'swing':
                        feet[swing] = (1 - u) * start[swing] + u * end[swing]
                        feet[swing, 2] += .025
                    else:
                        feet = end.copy(); feet[swing, 2] += .025 * (1 - u)
                state = self._tick(feet, support, com, load)
                state['step_phase'], state['swing_side'] = phase, side
                if phase == 'swing':
                    minimum_swing_load = min(minimum_swing_load, self._foot_load(swing))
                yield state
            if phase == 'lower':
                # Do not transfer weight until the real collision model reports landing.
                for guard_tick in range(75):
                    if self._foot_load(swing) > .6:
                        break
                    landing = end.copy()
                    landing[swing, 2] -= min(.01, guard_tick * .00015)
                    state = self._tick(landing, [stance == 0, stance == 1], com_stance, one_load)
                    state['step_phase'], state['swing_side'] = 'landing_guard', side
                    yield state
                else:
                    raise RuntimeError('Swing foot did not make measured ground contact')
            if phase == 'shift':
                for _ in range(150):
                    center = self.robot.data.subtree_com[self.robot.root, :2]
                    foot = self.robot.data.xpos[self.controller.feet[stance], :2]
                    patch = self.controller.patches[stance]
                    inside = (foot[0] + patch[0] + .003 < center[0] < foot[0] + patch[1] - .003
                              and foot[1] + patch[2] + .003 < center[1] < foot[1] + patch[3] - .003)
                    if self._foot_load(swing) < .6 and inside:
                        break
                    state = self._tick(start, [True, True], com_stance, one_load)
                    state['step_phase'], state['swing_side'] = 'unload_guard', side
                    yield state
                else:
                    raise RuntimeError('Foot did not unload within the support transfer window')
        self.feet = end
        self.steps.append(dict(side=side, duration_s=self.robot.data.time - began,
                               target_position_m=end[swing].tolist(), actual_position_m=self.robot.data.xpos[self.controller.feet[swing]].tolist(),
                               swing_minimum_normal_force_n=float(minimum_swing_load),
                               landed_normal_force_n=float(self._foot_load(swing))))

    def _foot_load(self, foot):
        import mujoco
        m, d = self.robot.model, self.robot.data
        body = self.controller.feet[foot]; force = np.zeros(6); normal = 0.
        for i, contact in enumerate(d.contact):
            if self.robot.floor not in (contact.geom1, contact.geom2): continue
            other = contact.geom2 if contact.geom1 == self.robot.floor else contact.geom1
            if m.geom_bodyid[other] == body:
                mujoco.mj_contactForce(m, d, i, force); normal += max(0., force[0])
        return normal

    def _tick(self, feet, support, com, loads):
        state = self.controller.step(self.goal, .22, feet=feet, support=np.array(support), com_xy=com, load_weights=loads)
        state['foot_normal_force_n'] = [self._foot_load(i) for i in range(2)]
        if state['fallen'] or not state['finite'] or state['nonfoot_contacts']:
            raise RuntimeError('Footstep lost measured support')
        return state


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--assets', required=True); p.add_argument('--out', required=True); p.add_argument('--steps', type=int, default=4)
    args = p.parse_args()
    if not 1 <= args.steps <= 100: p.error('--steps must be in [1,100]')
    out = Path(args.out); out.mkdir(parents=True, exist_ok=False)
    robot = PhysicsRobot(args.assets, head=True); planner = StepPlanner(robot)
    frames, failure = [], None
    def capture(iterator):
        for state in iterator:
            if len(robot.history) % 5 == 0: frames.append(Image.fromarray(robot.render()))
    try:
        capture(planner.settle())
        for i in range(args.steps):
            capture(planner.step('left' if i % 2 == 0 else 'right'))
            print(json.dumps(planner.steps[-1]), flush=True)
        capture(planner.settle())
    except RuntimeError as error:
        failure = str(error); robot.data.ctrl[:] = 0
    (out / 'physics.jsonl').write_text(''.join(json.dumps(s) + '\n' for s in robot.history))
    receipt = dict(steps=planner.steps, failure=failure, seconds=robot.data.time, final=robot.state())
    (out / 'receipt.json').write_text(json.dumps(receipt, indent=2))
    if frames: frames[0].save(out / 'stepping.gif', save_all=True, append_images=frames[1:], duration=100, loop=0)
    print(json.dumps(dict(completed_steps=len(planner.steps), failure=failure)), flush=True)
    robot.close()
    raise SystemExit(1 if failure else 0)
