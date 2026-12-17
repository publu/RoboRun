"""Resident Gorino policy owner. Physics keeps running during HTTP and VLM waits."""
import io
import json
from pathlib import Path
import queue
import subprocess
import threading
import time

import numpy as np
from PIL import Image

from roborun_sdk.body import BaseAdapter, HeadAdapter
from roborun_sdk.body.autonomy import function
from .locomotion import Drive, STOP_TICKS, measured_state, pose, settled, wrap
from .motion import MotionController
from .physics import PhysicsRobot
from .timing import wait_until


def number(low, high):
    return dict(type='number', minimum=low, maximum=high)


class Runtime:
    tools = [function('drive', 'Walk/turn for a bounded interval, then settle. Re-observe afterward.',
                      dict(forward_m_s=number(-.12, .12), lateral_m_s=number(-.03, .03),
                           yaw_rad_s=number(-.4, .4), duration_s=number(.02, 2))),
             function('look_direction', 'Look with the physical simulated head, then inspect the next image.',
                      dict(pitch_rad=number(-.52, .52), yaw_rad=number(-.52, .52), roll_rad=number(-.27, .31))),
             function('navigate_pixel', 'Approach visible ground chosen in the current head RGB-D image. Re-observe if incomplete.',
                      dict(x=number(0, 1), y=number(0, 1), observation_id=dict(type='integer'), duration_s=number(.02, 4))),
             function('gesture', 'Execute the configured arm-policy wave, then settle.',
                      dict(side=dict(type='string', enum=['left', 'right']), duration_s=number(2, 6)))]

    def __init__(self, assets, checkpoint=None, *, record=False, seed=0, max_observation_age_s=60):
        if not np.isfinite(max_observation_age_s) or not 0 < max_observation_age_s <= 60:
            raise ValueError('Observation age limit must be in (0,60] seconds')
        self.max_observation_age_s = max_observation_age_s
        self.assets, self.checkpoint, self.seed = assets, checkpoint, seed
        self.record = record
        self.requests = queue.Queue()
        self.shutdown = threading.Event()
        self.brake = threading.Event()
        self.ready = threading.Event()
        self.failure = None
        self.snapshot = {}
        self.frames, self.timings = [], []
        self.task_records = []
        self.thread = threading.Thread(target=self._run, name='gorino-policy-owner', daemon=True)
        self.thread.start()
        if not self.ready.wait(30) or self.failure:
            raise RuntimeError(self.failure or 'Gorino controller did not start')
        self.base, self.head = Base(self), Head(self)

    def _request(self, name, arguments=None, cancelled=None):
        if self.shutdown.is_set(): raise RuntimeError('Gorino controller is closed')
        if self.failure: raise RuntimeError(self.failure)
        job = dict(name=name, arguments=arguments or {}, cancelled=cancelled, done=threading.Event())
        if name == 'halt': self.brake.set()
        self.requests.put(job)
        if not job['done'].wait(15):
            self.brake.set()
            raise TimeoutError('Policy owner did not answer within 15 seconds')
        if 'error' in job: raise job['error']
        return job['result']

    def observe(self):
        return self._request('observe')

    def perform(self, name, arguments, cancelled=None):
        if name != 'halt':
            spec = next((t['parameters'] for t in self.tools if t['name'] == name), None)
            if spec is None or set(arguments) != set(spec['required']):
                raise ValueError('Unknown action or invalid arguments')
            for key, value in arguments.items():
                field = spec['properties'][key]
                if field['type'] in ('number', 'integer'):
                    if isinstance(value, bool) or not isinstance(value, (float, int)) or not np.isfinite(value):
                        raise ValueError(f'{key} must be finite')
                    if field['type'] == 'integer' and type(value) is not int: raise ValueError(f'{key} must be an integer')
                    if not field.get('minimum', -np.inf) <= value <= field.get('maximum', np.inf):
                        raise ValueError(f'{key} is outside the action bounds')
                elif value not in field['enum']:
                    raise ValueError(f'Invalid {key}')
        elif arguments:
            raise ValueError('halt takes no arguments')
        return self._request(name, arguments, cancelled)

    def _state(self):
        return measured_state(self.physics)

    def _image(self):
        r = self.physics
        rgb, self.depth = r.render(view='ego'), r.render(view='ego', depth=True)
        cam = r.model.camera('ego').id
        self.camera_position = r.data.cam_xpos[cam].copy()
        self.camera_rotation = r.data.cam_xmat[cam].reshape(3, 3).copy()
        self.observation_id += 1
        self.observed_revision = self.motion_revision
        self.observed_at = time.monotonic()
        self.observed_pose = r.data.qpos[:2].copy()
        self.observed_heading = self._heading()
        image = io.BytesIO(); Image.fromarray(rgb).save(image, format='JPEG')
        return dict(jpeg=image.getvalue(), observation_id=self.observation_id, acquired_at_s=time.monotonic(),
                    simulation_time_s=float(r.data.time), width=rgb.shape[1], height=rgb.shape[0],
                    camera='head_rgbd', measured_in_simulation=True, physical_hardware=False,
                    diffusion_arm_control=self.controller.policy is not None, state=self._state())

    def _heading(self):
        rotation = self.physics.data.xmat[self.physics.root].reshape(3, 3)
        return np.arctan2(rotation[1, 0], rotation[0, 0])

    def _target(self, args):
        if (args['observation_id'] != self.observation_id or self.observed_revision != self.motion_revision
                or time.monotonic() - self.observed_at > self.max_observation_age_s
                or np.linalg.norm(self.physics.data.qpos[:2] - self.observed_pose) > .03
                or abs(wrap(self._heading()-self.observed_heading)) > .1):
            raise ValueError('Observation expired or is stale after motion: inspect a fresh image')
        height, width = self.depth.shape
        u, v = round(args['x']*(width-1)), round(args['y']*(height-1))
        focal = height / (2*np.tan(np.deg2rad(80)/2))
        ray = np.array([(u-(width-1)/2)/focal, -(v-(height-1)/2)/focal, -1])
        target = self.camera_position + self.camera_rotation @ (ray*float(self.depth[v, u]))
        distance = np.linalg.norm(target[:2] - self.physics.data.qpos[:2])
        if not np.isfinite(target).all() or abs(target[2]) > .04 or not .08 < distance < 1.5:
            raise ValueError('Choose visible nearby walkable ground')
        return target[:2]

    def _run(self):
        active, halts = None, []
        try:
            import torch
            torch.set_num_threads(2)
            self.physics = PhysicsRobot(self.assets, scene=True, head=True)
            self.controller = MotionController(self.physics, self.checkpoint, seed=self.seed)
            self.observation_id, self.motion_revision, self.observed_revision = 0, 0, -1
            self._image()  # Warm renderer and calibrated depth before claiming ready.
            self.snapshot = self._state()
            self.ready.set()
            deadline, tick = time.monotonic(), 0
            walking, quiet_ticks = False, 0
            while not self.shutdown.is_set():
                wait_until(deadline)
                now = time.monotonic()
                self.timings.append(dict(wall_time_s=now, simulation_time_s=self.physics.data.time,
                                         lateness_s=max(0., now-deadline)))
                if now-deadline > .02: deadline = now
                if self.brake.is_set():
                    if active: active['stopping'] = True; active['cancelled_by_stop'] = True
                    self.physics.set_head(self.physics.data.qpos[self.physics.head_qa])
                    self.brake.clear()
                while True:
                    try: job = self.requests.get_nowait()
                    except queue.Empty: break
                    try:
                        name, args = job['name'], job['arguments']
                        if name == 'observe':
                            job['result'] = self._image(); job['done'].set(); continue
                        if name == 'halt':
                            halts.append(job)
                            if active: active['stopping'] = True; active['cancelled_by_stop'] = True
                            continue
                        if job['cancelled'] is not None and job['cancelled'].is_set():
                            raise RuntimeError('The action task has ended')
                        if active: raise RuntimeError('A policy action is already running')
                        job.update(start_tick=tick, stopping=False, cancelled_by_stop=False)
                        if name == 'navigate_pixel': job['target'] = self._target(args)
                        if name == 'look_direction': self.physics.set_head([args[k] for k in ('pitch_rad','yaw_rad','roll_rad')])
                        if name == 'drive':
                            job['drive'] = Drive(pose(self.physics), [args['forward_m_s'], args['lateral_m_s'], args['yaw_rad_s']])
                        if name in ('drive', 'navigate_pixel'):
                            walking = True
                        elif name == 'gesture':
                            walking = False
                        quiet_ticks = 0
                        self.motion_revision += 1
                        active = job
                    except Exception as error:
                        job['error'] = error; job['done'].set()
                command = np.zeros(3)
                goal = self.physics.home[self.controller.indices].copy()
                if active:
                    elapsed = (tick - active['start_tick']) * .02
                    args, name = active['arguments'], active['name']
                    if active['cancelled'] is not None and active['cancelled'].is_set():
                        active['stopping'] = True; active['cancelled_by_stop'] = True
                    duration = args.get('duration_s', .8)
                    if elapsed + 1e-9 >= duration: active['stopping'] = True
                    if not active['stopping']:
                        if name == 'drive': command = active['drive'].command(pose(self.physics), elapsed)
                        if name == 'navigate_pixel':
                            delta = active['target']-self.physics.data.qpos[:2]
                            distance = np.linalg.norm(delta)
                            if distance < .12: active['stopping'] = True
                            else:
                                angle = np.arctan2(delta[1],delta[0])-self._heading()
                                angle = np.arctan2(np.sin(angle),np.cos(angle))
                                command[:] = [min(.08,.5*distance)*max(0.,np.cos(angle)),0,np.clip(angle,-.3,.3)]
                        if name == 'gesture':
                            side, sign = args['side'], 1 if args['side']=='left' else -1
                            envelope = np.sin(np.pi*min(elapsed/duration,1))**2
                            names = [self.physics.names[i] for i in self.controller.indices]
                            for joint, value in [('shoulder_pitch',1.2),('shoulder_roll',.3),('elbow_pitch',.8*(.6+.4*np.sin(elapsed*5)))]:
                                goal[names.index(side+'_'+joint+'_joint')] -= sign*value*envelope
                if walking:
                    # Leave all 23 axes with the walking actor through braking and idle.
                    state = self.controller.walk(command)
                else:
                    state = self.controller.step(command, goal)
                state = measured_state(self.physics, state)
                self.snapshot = state
                if state['fallen'] or not state['finite'] or state['nonfoot_contacts']:
                    raise RuntimeError('Gorino policy lost measured support')
                if self.record and tick%10 == 0:
                    image = io.BytesIO()
                    Image.fromarray(self.physics.render(view='scene')).save(image, format='JPEG', quality=85)
                    self.frames.append(image.getvalue())
                quiet_ticks = quiet_ticks + 1 if settled(state) and (not active or active['stopping']) else 0
                stopped = quiet_ticks >= STOP_TICKS
                if active and active['stopping'] and (stopped or elapsed > duration + 3):
                    result = dict(status='stopped' if active['cancelled_by_stop'] else 'done',
                                  state=state, settled=stopped, measured_in_simulation=True)
                    if 'target' in active:
                        result['distance_to_target_m'] = float(np.linalg.norm(active['target']-self.physics.data.qpos[:2]))
                        if result['status'] != 'stopped':
                            result['status'] = 'done' if result['distance_to_target_m'] < .12 else 'incomplete'
                    if 'drive' in active and not active['cancelled_by_stop']:
                        result.update(active['drive'].result(pose(self.physics), duration))
                        if not result['reached']: result['status'] = 'incomplete'
                    if not stopped: result['status'] = 'failed'
                    active['result'] = result; active['done'].set(); active = None
                if halts and stopped:
                    for job in halts:
                        job['result'] = dict(confirmed=True, state='stopped', measured_in_simulation=True,
                                             base_speed_m_s=state['base_speed_m_s'],
                                             maximum_joint_speed_rad_s=state['maximum_joint_speed_rad_s'])
                        job['done'].set()
                    halts.clear()
                tick += 1; deadline += .02
        except Exception as error:
            self.failure = str(error)
            if active: active['error'] = error; active['done'].set()
            for job in halts: job['error'] = error; job['done'].set()
        finally:
            self.ready.set()
            while True:
                try: job = self.requests.get_nowait()
                except queue.Empty: break
                job['error'] = RuntimeError(self.failure or 'Gorino controller closed')
                job['done'].set()
            if hasattr(self, 'physics'):
                self.physics.data.ctrl[:] = 0
                self.physics.close()

    def close(self):
        self.brake.set(); self.shutdown.set(); self.thread.join(timeout=5)

    def record_task(self, task):
        self.task_records.append(json.loads(json.dumps(task)))

    def save(self, out):
        out = Path(out)
        (out/'physics.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in self.physics.history))
        (out/'timing.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in self.timings))
        (out/'http.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in getattr(self,'http_events',[])))
        (out/'tasks.json').write_text(json.dumps(dict(tasks=self.task_records),indent=2))
        if self.frames:
            encoder = subprocess.Popen(['ffmpeg','-hide_banner','-loglevel','error','-f','image2pipe','-framerate','5',
                                        '-vcodec','mjpeg','-i','-','-pix_fmt','yuv420p','-movflags','+faststart',
                                        str(out/'autonomy.mp4')],stdin=subprocess.PIPE)
            for frame in self.frames: encoder.stdin.write(frame)
            encoder.stdin.close()
            if encoder.wait(timeout=30): raise RuntimeError('Video encoding failed')


class Base(BaseAdapter):
    simulated = 'gorino-free-base'
    def __init__(self, runtime): self.runtime = runtime
    def command(self, vx, vy, vyaw):
        raise RuntimeError('Use bounded resident policy actions through the task API')
    def stop(self): return self.runtime.perform('halt', {})
    def state(self):
        s = self.runtime.snapshot
        if self.runtime.failure: raise RuntimeError(self.runtime.failure)
        return dict(x=s['xyz'][0], y=s['xyz'][1], yaw=s['heading_rad'], vx=s['base_speed_m_s'], vy=0,
                    vyaw=s['yaw_speed_rad_s'], estimated=False, t=time.time(),
                    policy='released biped actor' + (' + arm residual diffusion' if self.runtime.controller.policy
                                                     else ' + bounded arm references'), physics=s)


class Head(HeadAdapter):
    def __init__(self, runtime): self.runtime = runtime
    def command(self, pitch, yaw): raise RuntimeError('Use look_direction through the task API')
    def state(self):
        q = self.runtime.snapshot.get('head_q_rad',[0,0,0]); return dict(pitch=q[0], yaw=q[1])
    def frame(self): return dict(jpeg=self.runtime.observe()['jpeg'])


class GorinoBody:
    """The same runtime loaded by `roborun up --body ...:GorinoBody`."""
    profile = 'gorino_m32'

    def __init__(self, profile, assets, checkpoint=None, vlm_model='gpt-6.1-sol', vlm_base_url=None, vlm_key_file=None,
                 record_dir=None):
        self.record_dir = Path(record_dir) if record_dir else None
        if self.record_dir: self.record_dir.mkdir(parents=True,exist_ok=False)
        self.runtime = Runtime(assets, checkpoint, record=bool(record_dir))
        self.base, self.head = self.runtime.base, self.runtime.head
        self.base.autonomy_controller = self.runtime
        self.base.autonomy_config = dict(model=vlm_model)
        if vlm_base_url: self.base.autonomy_config['base_url'] = vlm_base_url
        if vlm_key_file: self.base.autonomy_config['key_file'] = vlm_key_file

    def close(self):
        self.runtime.close()
        if self.record_dir: self.runtime.save(self.record_dir)
