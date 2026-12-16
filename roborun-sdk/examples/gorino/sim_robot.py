"""RoboRun task-tool adapter over actual free-base MuJoCo physics.

The scene camera is an external simulation observer, not a physical head camera.
Time advances synchronously at 50 Hz; wall time may be faster than real time.
"""
import io
import re
import time

import mujoco
import numpy as np
from PIL import Image

from .motion import MotionController
from .physics import PhysicsRobot


class SimulationRobot:
    def __init__(self, assets, checkpoint=None, *, seed=0, record=False):
        self.physics = PhysicsRobot(assets, scene=True)
        self.controller = MotionController(self.physics, checkpoint, seed=seed)
        self.frames = []
        self.events = []
        self.record = record

    def status(self):
        return dict(mode='mujoco_physics', measured_in_simulation=True, physical_hardware=False,
                    state=self.physics.state(), scene_markers=self.physics.markers,
                    diffusion_arm_control=self.controller.policy is not None,
                    camera='external simulation observer', supported_actions=[
                        'stand', 'walk forward', 'walk backward', 'turn left', 'turn right',
                        'walk to red marker', 'walk to blue marker', 'wave left', 'wave right'])

    def frame(self, camera='head'):
        image = Image.fromarray(self.physics.render(view='scene'))
        output = io.BytesIO(); image.save(output, format='JPEG')
        return output.getvalue()

    def _tick(self, command=(0, 0, 0), goal=None):
        state = self.controller.step(command, goal)
        if self.record and len(self.physics.history) % 5 == 0:
            self.frames.append(Image.fromarray(self.physics.render(view='scene')))
        if state['fallen'] or not state['finite'] or state['nonfoot_contacts']:
            raise RuntimeError('Simulation lost its standing support; end the task and inspect the trace')
        return state

    def stop(self):
        # Stopping the twist is immediate; confirmation comes from subsequent measured dynamics.
        r = self.physics
        state = r.state()
        if state['fallen'] or not state['finite'] or state['nonfoot_contacts']:
            r.data.ctrl[:] = 0
            return dict(status='failed', confirmed_in_simulation=False, torque_command='off', state=state)
        for _ in range(150):
            state = self._tick()
            velocity = np.zeros(6)
            mujoco.mj_objectVelocity(r.model, r.data, mujoco.mjtObj.mjOBJ_XBODY, r.root, velocity, 1)
            if max(np.abs(state['dq_rad_s'])) < .3 and np.linalg.norm(velocity[3:]) < .02 and np.linalg.norm(velocity[:3]) < .1:
                result = dict(status='stopped', confirmed_in_simulation=True, simulation_time_s=state['t'],
                              max_joint_speed_rad_s=max(np.abs(state['dq_rad_s'])),
                              base_speed_m_s=float(np.linalg.norm(velocity[3:])))
                self.events.append(result)
                return result
        return dict(status='unconfirmed', confirmed_in_simulation=False, state=state)

    def body_run(self, prompt, duration_s=8, timeout=160):
        if not isinstance(prompt, str) or not np.isfinite(duration_s) or not 0 < duration_s <= 8:
            raise ValueError('Expected an action and duration in (0, 8] seconds')
        prompt = prompt.lower().strip().rstrip('.')
        match = re.fullmatch(r'(?:walk|go) to (?:the )?(red|blue) marker', prompt)
        commands = {'stand': (0, 0, 0), 'walk forward': (.06, 0, 0),
                    'walk backward': (-.04, 0, 0), 'turn left': (0, 0, .25), 'turn right': (0, 0, -.25)}
        wave = re.fullmatch(r'wave (left|right)', prompt)
        if not match and not wave and prompt not in commands:
            raise ValueError('Unsupported simulation skill; read robot_status for supported actions')
        started, deadline = self.physics.data.time, time.monotonic() + timeout
        reached = False
        for i in range(round(duration_s / .02)):
            if time.monotonic() >= deadline:
                self.stop()
                raise TimeoutError('Simulation action exceeded its wall-clock deadline')
            goal = self.physics.home[self.controller.indices].copy()
            command = commands.get(prompt, (0, 0, 0))
            if match:
                target = np.array(self.physics.markers[match[1]])
                delta = target - self.physics.data.qpos[:2]
                distance = np.linalg.norm(delta)
                if distance < .12:
                    reached = True
                    break
                rotation = self.physics.data.xmat[self.physics.root].reshape(3, 3)
                heading = np.arctan2(rotation[1, 0], rotation[0, 0])
                angle = np.arctan2(np.sin(np.arctan2(delta[1], delta[0]) - heading),
                                   np.cos(np.arctan2(delta[1], delta[0]) - heading))
                command = (min(.08, .5 * distance) * max(0., np.cos(angle)), 0, np.clip(angle, -.3, .3))
            if wave:
                sign = 1 if wave[1] == 'left' else -1
                side = wave[1]
                names = [self.physics.names[j] for j in self.controller.indices]
                # Smooth raise/lower envelope; elbow oscillates while the arm is raised.
                envelope = np.sin(np.pi * min(i * .02 / duration_s, 1)) ** 2
                goal[names.index(side + '_shoulder_pitch_joint')] -= sign * 1.2 * envelope
                goal[names.index(side + '_shoulder_roll_joint')] -= sign * .3 * envelope
                goal[names.index(side + '_elbow_pitch_joint')] -= sign * .8 * envelope * (.6 + .4 * np.sin(i * .02 * 5))
            self._tick(command, goal)
        state = self.physics.state()
        result = dict(status='done' if not match or reached else 'incomplete', action=prompt,
                      elapsed_simulation_s=state['t'] - started, state=state,
                      diffusion_ticks=self.controller.diffusion_steps, measured_in_simulation=True)
        if match:
            result['distance_to_marker_m'] = float(np.linalg.norm(target - np.array(state['xyz'][:2])))
        result['stop'] = self.stop()
        self.events.append(result)
        return result
