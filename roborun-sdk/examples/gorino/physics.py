"""Free-base M3.2 MuJoCo dynamics, torque motors and the published walking policy.

No pose writes occur after reset. Commands advance actual gravity/contact dynamics.
Assets and policies are fetched separately with their upstream license/notice.
"""
import json
from pathlib import Path

import mujoco
import numpy as np


class PhysicsRobot:
    def __init__(self, assets, *, mode='bipedal', dt=.005, scene=False, head=False):
        import onnxruntime as ort
        if mode != 'bipedal' or dt != .005:
            raise ValueError('This controller is evaluated for bipedal mode at 5 ms physics / 20 ms control')
        assets = Path(assets)
        policy_path = assets / f'{mode}_walk.onnx'
        options = ort.SessionOptions()
        options.intra_op_num_threads = options.inter_op_num_threads = 1
        self.policy = ort.InferenceSession(str(policy_path), options, providers=['CPUExecutionProvider'])
        self.meta = self.policy.get_modelmeta().custom_metadata_map
        self.names = tuple(self.meta['joint_names'].split(','))
        self.home = np.array([float(v) for v in self.meta['default_joint_pos'].split(',')])
        self.offset = np.array([float(v) for v in self.meta['action_offset'].split(',')])
        self.scale = np.array([float(v) for v in self.meta['action_scale'].split(',')])
        self.pos_order = np.array([self.names.index(n) for n in self.meta['joint_pos_names'].split(',')])
        self.vel_order = np.array([self.names.index(n) for n in self.meta['joint_vel_names'].split(',')])
        self.start_pose = json.loads((assets / f'{mode}-home.json').read_text())
        spec = mujoco.MjSpec.from_file(str(assets / 'm3.2-mjcf' / 'robot.xml'))
        spec.option.timestep = dt
        spec.option.iterations = 10
        spec.option.ls_iterations = 20
        spec.option.ccd_iterations = 100
        spec.option.disableflags &= ~int(mujoco.mjtDisableBit.mjDSBL_MULTICCD)
        spec.visual.global_.offwidth = spec.visual.global_.offheight = 640
        # Body collisions and the ground use separate masks, with self collision enabled.
        for geom in spec.geoms:
            if geom.contype or geom.conaffinity:
                geom.contype, geom.conaffinity = 2, 3
        spec.worldbody.add_geom(name='floor', type=mujoco.mjtGeom.mjGEOM_PLANE,
                                size=[10, 10, .05], rgba=[.17, .19, .22, 1],
                                friction=[1, .005, .0001], contype=1, conaffinity=2)
        spec.worldbody.add_light(pos=[0, 0, 3], dir=[0, 0, -1], diffuse=[.8, .8, .8])
        self.markers = {'red': [.45, .10], 'blue': [.35, -.25]} if scene else {}
        for name, xy in self.markers.items():
            spec.worldbody.add_geom(name=name + '_marker', type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                                    pos=[*xy, .002], size=[.06, .002, 0], contype=0, conaffinity=0,
                                    rgba=[.9, .12, .08, 1] if name == 'red' else [.08, .3, .95, 1])
        # The published actor controls 23 body axes. Keep head pose fixed relative to the body
        # for this first dynamics baseline, exactly as the head-disabled deployment scene.
        self.head_names = ('head_pitch_joint', 'head_yaw_joint', 'head_roll_joint') if head else ()
        if head:
            import hashlib
            content = (assets / 'head-actuators.json').read_bytes()
            if hashlib.sha256(content).hexdigest() != '3521fb2f574217330420cb73eef5e1144ed6da84089eeee505c46f6f052e0786':
                raise ValueError('Head actuator settings checksum mismatch')
            config = json.loads(content)
            self.head_config = [config[axis] for axis in ('pitch', 'yaw', 'roll')]
            for name, values in zip(self.head_names, self.head_config):
                joint = spec.joint(name)
                joint.range = values['range_rad']
                joint.stiffness[0] = values['centering_stiffness_nm_per_rad']
                joint.damping[0] = values['passive_damping_nm_s_per_rad']
                motor = spec.add_actuator(name=name, target=name, trntype=mujoco.mjtTrn.mjTRN_JOINT,
                                          gear=[1, 0, 0, 0, 0, 0], forcelimited=True, forcerange=[-.18, .18])
                motor.set_to_motor()
            for a, b in [('base_link', 'head_yaw_link'), ('base_link', 'head_roll_link'), ('head_pitch_link', 'head_roll_link')]:
                spec.add_exclude(bodyname1=a, bodyname2=b)
        else:
            for name in ('head_pitch_joint', 'head_yaw_joint', 'head_roll_joint'):
                spec.delete(spec.joint(name))
        if head:
            camera_parent = spec.body('head_roll_link')
            xyaxes, position = [-1, 0, 0, 0, np.cos(.35), np.sin(.35)], [0, 0, .045]
        else:
            camera_parent = spec.body('base_link')
            xyaxes, position = [0, -1, 0, np.sin(.35), 0, np.cos(.35)], [.045, 0, .064]
        camera_parent.add_camera(name='ego', pos=position, xyaxes=xyaxes, fovy=80)
        for name in self.names:
            joint = spec.joint(name)
            joint.armature = .002672694063183408
            actuator = spec.add_actuator(name=name, target=name, trntype=mujoco.mjtTrn.mjTRN_JOINT,
                                         gear=[1, 0, 0, 0, 0, 0], forcelimited=True,
                                         forcerange=[-1.72, 1.72])
            actuator.set_to_motor()
        self.model = spec.compile()
        self.data = mujoco.MjData(self.model)
        self.root = self.model.body('base_link').id
        self.jids = np.array([self.model.joint(n).id for n in self.names])
        self.qa = self.model.jnt_qposadr[self.jids]
        self.va = self.model.jnt_dofadr[self.jids]
        self.body_ctrl = np.array([self.model.actuator(n).id for n in self.names])
        self.head_ctrl = np.array([self.model.actuator(n).id for n in self.head_names], dtype=int)
        head_joints = np.array([self.model.joint(n).id for n in self.head_names], dtype=int)
        self.head_qa, self.head_va = self.model.jnt_qposadr[head_joints], self.model.jnt_dofadr[head_joints]
        self.model.dof_solref[self.va] = [-5e4, -2e2]
        self.model.dof_solimp[self.va] = [.99, .9999, .001, .5, 2]
        self.limits = np.array([self.model.jnt_range[j] if self.model.jnt_limited[j] else [-np.pi, np.pi] for j in self.jids])
        self.floor = self.model.geom('floor').id
        self.initial_friction = self.model.dof_frictionloss.copy()
        self.initial_damping = self.model.dof_damping.copy()
        self._renderers = {}
        self.reset()

    def reset(self):
        mujoco.mj_resetData(self.model, self.data)
        self.model.dof_frictionloss[:] = self.initial_friction
        self.model.dof_damping[:] = self.initial_damping
        self.data.qpos[:3] = self.start_pose['root_position_m']
        self.data.qpos[3:7] = self.start_pose['root_orientation_wxyz']
        self.data.qpos[self.qa] = [self.start_pose['joint_positions_rad'][n] for n in self.names]
        mujoco.mj_forward(self.model, self.data)
        self.last_action = np.zeros(23)
        self.previous_body = None
        self.history = []
        self.target = self.data.qpos[self.qa].copy()
        self.head_target = np.zeros(len(self.head_names))
        self.head_reference = self.head_target.copy()

    def set_head(self, targets):
        targets = np.asarray(targets, float)
        if targets.shape != (len(self.head_names),) or not np.isfinite(targets).all():
            raise ValueError('Expected finite head targets matching enabled axes')
        limits = np.array([v['range_rad'] for v in self.head_config])
        self.head_target = np.clip(targets, limits[:, 0], limits[:, 1])

    def head_step(self):
        if not self.head_names:
            return np.zeros(self.model.nv)
        self.head_reference += np.clip(self.head_target - self.head_reference, -.0075, .0075)
        q, dq = self.data.qpos[self.head_qa], self.data.qvel[self.head_va]
        kp = np.array([v['kp_nm_per_rad'] for v in self.head_config])
        kd = np.array([v['kd_nm_s_per_rad'] for v in self.head_config])
        spring = np.array([v['centering_stiffness_nm_per_rad'] for v in self.head_config])
        torque = np.clip(kp * (self.head_reference - q) - kd * dq + spring * self.head_reference, -.18, .18)
        self.data.ctrl[self.head_ctrl] = torque
        force = np.zeros(self.model.nv); force[self.head_va] = torque
        return force

    def observation(self, command, *, advance=False):
        command = np.asarray(command, float)
        if command.shape != (3,) or not np.isfinite(command).all():
            raise ValueError('Expected finite forward, lateral and yaw command')
        R = self.data.xmat[self.root].reshape(3, 3)
        velocity = np.zeros(6)
        mujoco.mj_objectVelocity(self.model, self.data, mujoco.mjtObj.mjOBJ_XBODY, self.root, velocity, 1)
        body = np.concatenate([velocity[:3], R.T @ [0., 0., -1.]])
        q = self.data.qpos[self.qa]
        dq = self.data.qvel[self.va]
        # The release delays the inertial observation by one policy tick; velocity remains current.
        inertial = body if self.previous_body is None else self.previous_body
        obs = np.concatenate([inertial, (q - self.home)[self.pos_order], dq[self.vel_order],
                              self.last_action, command]).astype('float32')[None]
        if advance:
            self.previous_body = body.copy()
        return obs

    def actor(self, command):
        obs = self.observation(command, advance=True)
        action = self.policy.run(None, {self.policy.get_inputs()[0].name: obs})[0].reshape(23)
        self.last_action = action.copy()
        return np.clip(self.offset + action * self.scale, self.limits[:, 0], self.limits[:, 1])

    def step(self, command=(0., 0., 0.), *, target=None, arm_reference=None, motors=True):
        target = self.actor(command) if target is None else np.asarray(target, float).copy()
        if arm_reference is not None:
            for name, value in arm_reference.items():
                if name not in self.names or ('shoulder' not in name and 'elbow' not in name and 'wrist' not in name):
                    raise ValueError(f'Not an arm reference: {name}')
                target[self.names.index(name)] = value
        if target.shape != (23,) or not np.isfinite(target).all():
            raise ValueError('Expected 23 finite motor targets')
        self.target = np.clip(target, self.limits[:, 0], self.limits[:, 1])
        self.last_action = (self.target - self.offset) / self.scale
        for _ in range(4):
            q, dq = self.data.qpos[self.qa], self.data.qvel[self.va]
            # Sampled servo P control, motor back-EMF and identified load-dependent friction.
            encoder = np.rint(q * 4096 / (2 * np.pi))
            target_encoder = np.rint(self.target * 4096 / (2 * np.pi))
            voltage = 8.2 * np.clip((target_encoder - encoder) / 1000, -1, 1)
            torque = .589953789112615 / 2.813144048814169 * voltage - .589953789112615 ** 2 / 2.813144048814169 * dq
            stribeck = np.exp(-np.abs(dq / 5.057453092944647) ** 9.977471841330216)
            external = self.data.qfrc_constraint[self.va] - self.data.qfrc_bias[self.va]
            friction_rows = self.data.efc_type == int(mujoco.mjtConstraint.mjCNSTR_FRICTION_DOF)
            for j, dof in enumerate(self.va):
                external[j] -= self.data.efc_force[friction_rows & (self.data.efc_id == dof)].sum()
            previous_torque = self.data.qfrc_actuator[self.va]
            friction = (.0035720982406538936 + np.abs(external * 4.6941411116247284e-05 - previous_torque * .24008439277707352)
                        + (.018818723240743473 + np.abs(external * .01995984974789471 - previous_torque * .17322755848115332)) * stribeck)
            self.model.dof_frictionloss[self.va] = friction
            self.model.dof_damping[self.va] = .008604482524264497
            self.data.ctrl[self.body_ctrl] = torque if motors else 0
            if motors: self.head_step()
            else: self.data.ctrl[self.head_ctrl] = 0
            mujoco.mj_step(self.model, self.data)
            mujoco.mj_forward(self.model, self.data)
        state = self.state()
        self.history.append(state)
        return state

    def state(self):
        R = self.data.xmat[self.root].reshape(3, 3)
        contacts, unexpected = [], []
        force = np.zeros(6)
        for i, c in enumerate(self.data.contact):
            if self.floor not in (c.geom1, c.geom2):
                continue
            other = c.geom2 if c.geom1 == self.floor else c.geom1
            mujoco.mj_contactForce(self.model, self.data, i, force)
            if force[0] > .01:
                name = self.model.geom(other).name
                contacts.append(name)
                if 'ankle' not in name:
                    unexpected.append(name)
        tilt = float(np.arccos(np.clip(R[2, 2], -1, 1)))
        return dict(t=float(self.data.time), xyz=self.data.xpos[self.root].tolist(), tilt_rad=tilt,
                    q_rad=self.data.qpos[self.qa].tolist(), dq_rad_s=self.data.qvel[self.va].tolist(),
                    target_rad=self.target.tolist(), contacts=contacts, nonfoot_contacts=unexpected,
                    fallen=bool(tilt > .9 or self.data.xpos[self.root][2] < .14),
                    finite=bool(np.isfinite(self.data.qpos).all() and np.isfinite(self.data.qvel).all()),
                    max_torque_nm=float(np.max(np.abs(self.data.qfrc_actuator[self.va]))),
                    head_joint_names=self.head_names, head_q_rad=self.data.qpos[self.head_qa].tolist(),
                    head_dq_rad_s=self.data.qvel[self.head_va].tolist(),
                    head_target_rad=self.head_target.tolist())

    def render(self, width=640, height=480, *, view='follow', depth=False):
        camera = mujoco.MjvCamera()
        camera.lookat[:] = self.data.xpos[self.root]
        camera.distance, camera.azimuth, camera.elevation = .9, 130, -16
        if view == 'scene':
            camera.lookat[:] = [.2, 0, .05]
            camera.distance, camera.azimuth, camera.elevation = 1.2, 140, -45
        elif view == 'lane':
            camera.lookat[:] = [1., 0, .8]
            camera.distance, camera.azimuth, camera.elevation = 3., 108, -14
        elif view == 'ego':
            camera = 'ego'
        options = mujoco.MjvOption()
        options.geomgroup[:] = [1, 1, 1, 0, 0, 0]
        import threading
        key = threading.get_ident(), width, height, depth
        if key not in self._renderers:
            renderer = mujoco.Renderer(self.model, width=width, height=height)
            if depth: renderer.enable_depth_rendering()
            self._renderers[key] = renderer
        renderer = self._renderers[key]
        renderer.update_scene(self.data, camera=camera, scene_option=options)
        if getattr(self, 'visual_fixture', None):
            self.visual_fixture(renderer.scene, self.data.time)
        return renderer.render().copy()

    def close(self):
        for renderer in self._renderers.values(): renderer.close()
        self._renderers.clear()


if __name__ == '__main__':
    import argparse
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--assets', required=True)
    p.add_argument('--seconds', type=float, default=10)
    p.add_argument('--vx', type=float, default=0)
    p.add_argument('--out', required=True)
    args = p.parse_args()
    robot = PhysicsRobot(args.assets)
    for _ in range(round(args.seconds / .02)):
        s = robot.step((args.vx, 0, 0))
        if s['fallen'] or not s['finite']:
            break
    result = dict(seconds=s['t'], displacement_m=float(np.linalg.norm(np.array(s['xyz'][:2]))),
                  fallen=s['fallen'], max_tilt_rad=max(x['tilt_rad'] for x in robot.history), final=s)
    Path(args.out).write_text(json.dumps(result, indent=2))
    print(json.dumps(result))
