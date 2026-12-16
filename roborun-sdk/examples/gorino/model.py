"""Named joints and kinematics from MimicVerse's separately downloaded M3.2 MJCF.

The free base is fixed for preview. This is deliberately not a balance controller.
"""
from pathlib import Path

import mujoco
import numpy as np


class GorinoModel:
    def __init__(self, path):
        self.path = Path(path).resolve()
        self.model = mujoco.MjModel.from_xml_path(str(self.path))
        self.model.vis.global_.offwidth = 640
        self.model.vis.global_.offheight = 640
        self.data = mujoco.MjData(self.model)
        self.ids = np.array([j for j in range(self.model.njnt)
                             if self.model.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE])
        self.names = tuple(mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, int(j)) for j in self.ids)
        if len(self.names) != 26 or 'waist_pitch_joint' not in self.names:
            raise ValueError('Expected the M3.2 26-joint model; select the correct revision')
        self.qadr = self.model.jnt_qposadr[self.ids]
        self.dadr = self.model.jnt_dofadr[self.ids]
        # Continuous MJCF hinges get a finite preview envelope; this is NOT a physical motor limit.
        self.limits = np.array([self.model.jnt_range[j] if self.model.jnt_limited[j] else [-np.pi, np.pi]
                                for j in self.ids])
        self.set(np.zeros(26))

    def set(self, q):
        q = np.asarray(q, float)
        if q.shape != (26,) or not np.isfinite(q).all():
            raise ValueError('Expected 26 finite joint positions in model order')
        self.data.qpos[self.qadr] = np.clip(q, self.limits[:, 0], self.limits[:, 1])
        mujoco.mj_forward(self.model, self.data)

    @property
    def q(self):
        return self.data.qpos[self.qadr].copy()

    def body(self, name):
        idx = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, name)
        if idx < 0:
            raise ValueError(f'Model has no body {name}')
        return idx

    def point(self, name):
        return self.data.xpos[self.body(name)].copy()

    def solve(self, targets, *, orientations=None, iterations=35, damping=0.002):
        """Damped least-squares positional IK, regularized to the preceding frame."""
        previous = self.q
        jac = np.zeros((3, self.model.nv))
        angular = np.zeros_like(jac)
        for _ in range(iterations):
            errors, rows = [], []
            for name, target in targets.items():
                body = self.body(name)
                p = self.data.xpos[body]
                errors.append(np.asarray(target) - p)
                mujoco.mj_jac(self.model, self.data, jac, None, p, body)
                rows.append(jac[:, self.dadr].copy())
            for name, rotation in (orientations or {}).items():
                body = self.body(name)
                desired, current, error = np.zeros(4), np.zeros(4), np.zeros(3)
                mujoco.mju_mat2Quat(desired, np.asarray(rotation).reshape(9))
                mujoco.mju_mat2Quat(current, self.data.xmat[body])
                mujoco.mju_subQuat(error, desired, current)
                # MuJoCo quaternion subtraction is local; the Jacobian is world-frame.
                error = self.data.xmat[body].reshape(3, 3) @ error
                mujoco.mj_jacBody(self.model, self.data, jac, angular, body)
                errors.append(error * .03)
                rows.append(angular[:, self.dadr].copy() * .03)
            error = np.concatenate(errors)
            J = np.vstack(rows)
            delta = np.linalg.solve(J.T @ J + damping * np.eye(26),
                                    J.T @ error + damping * 0.02 * (previous - self.q))
            self.set(self.q + np.clip(delta, -0.15, 0.15))
            if np.linalg.norm(delta) < 1e-5:
                break
        residual = np.sqrt(np.mean([np.sum((self.point(n) - p) ** 2) for n, p in targets.items()]))
        return self.q, float(residual)

    def render(self, width=640, height=640):
        camera = mujoco.MjvCamera()
        camera.lookat[:] = self.point('waist_link')
        camera.distance, camera.azimuth, camera.elevation = .75, 135, -12
        option = mujoco.MjvOption()
        option.geomgroup[:] = [1, 1, 1, 0, 0, 0]
        with mujoco.Renderer(self.model, height=height, width=width) as renderer:
            renderer.update_scene(self.data, camera=camera, scene_option=option)
            return renderer.render().copy()
