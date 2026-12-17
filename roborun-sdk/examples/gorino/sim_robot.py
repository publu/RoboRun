"""RoboRun task-tool adapter over actual free-base MuJoCo physics.

The planner uses calibrated egocentric RGB-D; recordings use an external observer.
Time advances synchronously at 50 Hz; wall time may be faster than real time.
"""
import io
import re
import time

import numpy as np
from PIL import Image

from .locomotion import Drive, STOP_TICKS, measured_state, pose, settled
from .motion import MotionController
from .physics import PhysicsRobot


class SimulationRobot:
    def __init__(self, assets, checkpoint=None, *, seed=0, record=False, head=False):
        self.physics = PhysicsRobot(assets, scene=True, head=head)
        self.controller = MotionController(self.physics, checkpoint, seed=seed)
        self.frames = []
        self.events = []
        self.record = record
        self.walking = False
        self.last_observation = None
        self.observation_id = 0

    def status(self):
        return dict(mode='mujoco_physics', measured_in_simulation=True, physical_hardware=False,
                    state=self.physics.state(),
                    diffusion_arm_control=self.controller.policy is not None,
                    camera='calibrated egocentric RGB-D simulation camera', supported_actions=[
                        'stand', 'walk forward', 'walk backward', 'turn left', 'turn right',
                        'walk to red marker', 'walk to blue marker', 'wave left', 'wave right'])

    def frame(self, camera='head'):
        view = 'ego' if camera == 'head' else 'scene'
        image = Image.fromarray(self.physics.render(view=view))
        if camera == 'head':
            self.observation_id += 1
            self.depth = self.physics.render(view='ego', depth=True)
            cam = self.physics.model.camera('ego').id
            self.camera_position = self.physics.data.cam_xpos[cam].copy()
            self.camera_rotation = self.physics.data.cam_xmat[cam].reshape(3, 3).copy()
            self.last_observation = dict(observation_id=self.observation_id, simulation_time_s=self.physics.data.time,
                                         width=image.width, height=image.height, camera='egocentric_rgbd')
        output = io.BytesIO(); image.save(output, format='JPEG')
        return output.getvalue()

    def drive(self, forward_m_s, lateral_m_s, yaw_rad_s, duration_s):
        values = np.asarray([forward_m_s, lateral_m_s, yaw_rad_s, duration_s], float)
        if not np.isfinite(values).all() or np.any(np.abs(values[:3]) > [.12, .03, .4]) or not .02 <= duration_s <= 2:
            raise ValueError('Drive bounds: 0.12 m/s forward, 0.03 m/s lateral, 0.4 rad/s yaw, at most 2 seconds')
        drive = Drive(pose(self.physics), values[:3])
        self.walking = True
        for i in range(round(duration_s / .02)):
            self._tick(drive.command(pose(self.physics), i*.02))
        stop = self.stop()
        result = drive.result(pose(self.physics), duration_s)
        status = 'done' if result['reached'] else 'incomplete'
        return dict(status=status if stop['confirmed_in_simulation'] else 'failed', state=self.physics.state(),
                    measured_in_simulation=True, stop=stop, **result)

    def look_direction(self, pitch_rad, yaw_rad, roll_rad=0):
        if not self.physics.head_names:
            raise ValueError('Head axes are not enabled in this session')
        self.physics.set_head([pitch_rad, yaw_rad, roll_rad])
        for _ in range(40): self._tick()
        return self.physics.state()

    def navigate_pixel(self, x, y, observation_id, duration_s=4):
        observation = self.last_observation
        if type(observation_id) is not int or observation is None or observation_id != observation['observation_id'] or self.physics.data.time != observation['simulation_time_s']:
            raise ValueError('Take a fresh look before selecting a navigation pixel')
        if not np.isfinite([x, y, duration_s]).all() or not 0 <= x <= 1 or not 0 <= y <= 1 or not .02 <= duration_s <= 4:
            raise ValueError('Expected image coordinates [0,1] and duration in (0,4]')
        u, v = round(x * (observation['width'] - 1)), round(y * (observation['height'] - 1))
        z = float(self.depth[v, u])
        focal = observation['height'] / (2 * np.tan(np.deg2rad(80) / 2))
        ray = np.array([(u - (observation['width'] - 1) / 2) / focal,
                        -(v - (observation['height'] - 1) / 2) / focal, -1])
        target = self.camera_position + self.camera_rotation @ (ray * z)
        distance = np.linalg.norm(target[:2] - self.physics.data.qpos[:2])
        if not np.isfinite(target).all() or abs(target[2]) > .04 or not .08 < distance < 1.5:
            raise ValueError('Selected pixel must be nearby walkable ground')
        self.walking = True
        for _ in range(round(duration_s / .02)):
            delta = target[:2] - self.physics.data.qpos[:2]
            distance = np.linalg.norm(delta)
            if distance < .12:
                break
            R = self.physics.data.xmat[self.physics.root].reshape(3, 3)
            heading = np.arctan2(R[1, 0], R[0, 0])
            angle = np.arctan2(delta[1], delta[0]) - heading
            angle = np.arctan2(np.sin(angle), np.cos(angle))
            self._tick((min(.08, .5 * distance) * max(0., np.cos(angle)), 0, np.clip(angle, -.3, .3)))
        stop = self.stop()
        distance = np.linalg.norm(target[:2] - self.physics.data.qpos[:2])
        status = 'done' if distance < .12 else 'incomplete'
        return dict(status=status if stop['confirmed_in_simulation'] else 'failed',
                    target_from_depth_m=target.tolist(), distance_to_target_m=float(distance), stop=stop)

    def _tick(self, command=(0, 0, 0), goal=None):
        state = self.controller.walk(command) if self.walking else self.controller.step(command, goal)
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
        quiet = 0
        for _ in range(150):
            state = measured_state(r, self._tick())
            quiet = quiet + 1 if settled(state) else 0
            if quiet >= STOP_TICKS:
                result = dict(status='stopped', confirmed_in_simulation=True, simulation_time_s=state['t'],
                              max_joint_speed_rad_s=state['maximum_joint_speed_rad_s'],
                              base_speed_m_s=state['base_speed_m_s'])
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
        self.walking = not wave
        drive = Drive(pose(self.physics), commands[prompt]) if prompt in commands else None
        for i in range(max(1, round(duration_s / .02))):
            if time.monotonic() >= deadline:
                self.stop()
                raise TimeoutError('Simulation action exceeded its wall-clock deadline')
            goal = self.physics.home[self.controller.indices].copy()
            command = drive.command(pose(self.physics), i*.02) if drive else (0, 0, 0)
            if match:
                target = np.array(self.physics.markers[match[1]])
                delta = target - self.physics.data.qpos[:2]
                distance = np.linalg.norm(delta)
                if distance < .12:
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
        result = dict(status='done', action=prompt,
                      elapsed_simulation_s=state['t'] - started, state=state,
                      diffusion_ticks=self.controller.diffusion_steps, measured_in_simulation=True)
        result['stop'] = self.stop()
        if match:
            result['distance_to_marker_m'] = float(np.linalg.norm(target - pose(self.physics)[:2]))
            if result['distance_to_marker_m'] >= .12:
                result['status'] = 'incomplete'
        if drive:
            result.update(drive.result(pose(self.physics), duration_s))
            if not result['reached']:
                result['status'] = 'incomplete'
        if not result['stop']['confirmed_in_simulation']:
            result['status'] = 'failed'
        self.events.append(result)
        return result
