"""Contact-aware inverse-dynamics tracking for stationary whole-body references.

Soft task priorities reconcile human poses with a floating base. The default is
stationary inverse dynamics; constrained=True bounds contact wrenches and supports
scheduled foot/COM references. Measured dynamics determine success.
"""
import mujoco
import numpy as np


class StanceTracker:
    def __init__(self, robot, *, constrained=False):
        self.robot = robot
        m, d = robot.model, robot.data
        self.control_dofs = np.r_[robot.va, robot.head_va]
        self.control_ids = np.r_[robot.body_ctrl, robot.head_ctrl]
        self.torque_limits = np.r_[np.full(23, 1.72), np.full(len(robot.head_names), .18)]
        self.feet = [m.body(side + '_ankle_link').id for side in ('left', 'right')]
        self.positions = [d.xpos[i].copy() for i in self.feet]
        self.foot_targets = np.array(self.positions)
        self.support = np.ones(2, dtype=bool)
        self.quaternions = []
        for i in self.feet:
            quat = np.zeros(4)
            mujoco.mju_mat2Quat(quat, d.xmat[i])
            self.quaternions.append(quat)
        self.origin = d.qpos[:3].copy()
        self.com_origin = d.subtree_com[robot.root].copy()
        self.com_target = self.com_origin[:2].copy()
        self.orientation = d.qpos[3:7].copy()
        self.previous_jac = None
        self.reference = d.qpos[robot.qa].copy()
        self.height = self.origin[2]
        self.peak_requested_torque = 0.
        self.saturated_steps = 0
        self.clearance_steps = 0
        self.constrained = constrained
        self.qp_previous = None
        self.qp_result = None
        self.mobile = False
        self.load_weights = np.array([.5, .5])
        if constrained:
            from .contact_qp import sole_patch
            self.patches = [sole_patch(m, d, body) for body in self.feet]

    def step(self, goal, height, *, feet=None, support=None, com_xy=None, load_weights=None):
        r = self.robot
        goal = np.asarray(goal, float)
        if goal.shape != (23,) or not np.isfinite(goal).all() or not np.isfinite(height):
            raise ValueError('Expected finite 23-axis stance reference and root height')
        if feet is not None:
            feet = np.asarray(feet, float)
            if feet.shape != (2, 3) or not np.isfinite(feet).all():
                raise ValueError('Expected two finite foot positions')
            self.foot_targets = feet.copy()
        if support is not None:
            support = np.asarray(support)
            if support.shape != (2,) or support.dtype != bool or not support.any():
                raise ValueError('At least one support foot is required')
            self.support = support.copy()
        if com_xy is not None:
            com_xy = np.asarray(com_xy, float)
            if com_xy.shape != (2,) or not np.isfinite(com_xy).all():
                raise ValueError('Expected finite COM support target')
            self.com_target = com_xy.copy()
            self.mobile = True
        if load_weights is not None:
            values = np.asarray(load_weights, float)
            if values.shape != (2,) or not np.isfinite(values).all() or np.min(values) < 0 or values.sum() <= 0:
                raise ValueError('Expected nonnegative foot load weights')
            self.load_weights = values / values.sum()
        goal = np.clip(goal, r.limits[:, 0], r.limits[:, 1])
        self.reference += np.clip(goal - self.reference, -.03, .03)
        self.height += np.clip(float(height) - self.height, -.002, .002)
        self.height = float(np.clip(self.height, .18, self.origin[2] + .005))
        for _ in range(4):
            self._substep()
        r.target = self.reference.copy()
        r.last_action = (r.target - r.offset) / r.scale
        state = r.state()
        state.update(controller='stance_inverse_dynamics', root_height_target_m=self.height,
                     foot_drift_m=max(float(np.linalg.norm(r.data.xpos[i] - p)) for i, p, active in zip(self.feet, self.foot_targets, self.support) if active),
                     feet_xyz_m=r.data.xpos[self.feet].tolist(), support=self.support.tolist(),
                     foot_target_xyz_m=self.foot_targets.tolist(), contact_qp=self.qp_result,
                     joint_reference_rmse_rad=float(np.sqrt(np.mean((r.data.qpos[r.qa] - self.reference) ** 2))),
                     saturated_substeps=self.saturated_steps, clearance_substeps=self.clearance_steps)
        r.history.append(state)
        return state

    def _substep(self):
        r, m, d = self.robot, self.robot.model, self.robot.data
        r.head_step()
        jac, angular = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        rows, accelerations = [], []
        for body, p, quat in zip(self.feet, self.foot_targets, self.quaternions):
            mujoco.mj_jacBody(m, d, jac, angular, body)
            current_quat, error = np.zeros(4), np.zeros(3)
            mujoco.mju_mat2Quat(current_quat, d.xmat[body])
            mujoco.mju_subQuat(error, quat, current_quat)
            error = d.xmat[body].reshape(3, 3) @ error
            rows.extend([jac.copy(), angular.copy()])
            accelerations.extend([400 * (p - d.xpos[body]) - 40 * (jac @ d.qvel),
                                  400 * error - 40 * (angular @ d.qvel)])
        contacts = np.vstack(rows)
        drift = np.zeros(12) if self.previous_jac is None else (contacts - self.previous_jac) @ d.qvel / m.opt.timestep
        self.previous_jac = contacts.copy()
        # The root is unactuated. Foot forces and joint torques must produce its motion.
        error = np.zeros(m.nv)
        error[r.va] = self.reference - d.qpos[r.qa]
        error[r.head_va] = r.head_reference - d.qpos[r.head_qa]
        error[:3] = self.origin - d.qpos[:3]
        error[2] = self.height - d.qpos[2]
        mujoco.mju_subQuat(error[3:6], self.orientation, d.qpos[3:7])
        desired = 120 * error - 24 * d.qvel
        weights = np.ones(m.nv); weights[:6] = 8
        weights[:2] = .2
        weights[2] = 40
        if self.mobile:
            weights[3:5] = .2
        contact_weights = np.repeat(np.where(self.support, 30., 120.), 6)
        A = np.vstack([np.diag(weights), contacts * contact_weights[:, None]])
        b = np.concatenate([weights * desired, contact_weights * (np.concatenate(accelerations) - drift)])
        # Shift the pelvis as arms move so total COM remains over the initial support.
        # Root position alone cannot balance a changing upper-body mass distribution.
        mujoco.mj_jacSubtreeCom(m, d, jac, r.root)
        com_acceleration = 120 * (self.com_target - d.subtree_com[r.root, :2]) - 24 * (jac[:2] @ d.qvel)
        com_weight = 100 if self.mobile else 40
        A = np.vstack([A, jac[:2] * com_weight])
        b = np.r_[b, com_acceleration * com_weight]
        for side in ('left', 'right'):
            wrist = m.body(side + '_wrist_roll_link').id
            z = d.xpos[wrist][2]
            if z < .08:
                mujoco.mj_jacBody(m, d, jac, angular, wrist)
                A = np.vstack([A, jac[2] * 20])
                b = np.r_[b, 20 * (400 * (.08 - z) - 40 * (jac[2] @ d.qvel))]
                self.clearance_steps += 1
        if self.constrained:
            from .contact_qp import solve
            rows = np.repeat(self.support, 6)
            torque, self.qp_previous, self.qp_result = solve(
                m, d, self.control_dofs, contacts[rows], (np.concatenate(accelerations) - drift)[rows],
                A, b, np.array(self.patches)[self.support], previous=self.qp_previous,
                load_weights=self.load_weights[self.support] / self.load_weights[self.support].sum(), torque_limits=self.torque_limits)
            self._integrate(torque)
            return
        acceleration = np.linalg.lstsq(A, b,rcond=None)[0]
        mass = np.zeros((m.nv, m.nv))
        mujoco.mj_fullM(m, d, mass)
        required = mass @ acceleration + d.qfrc_bias - d.qfrc_passive
        supported_rows = np.repeat(self.support, 6)
        wrench = contacts[supported_rows].T
        actuated = wrench[self.control_dofs]
        # Allocate contact wrenches while satisfying the six floating-base equations.
        nforces = wrench.shape[1]
        G = actuated.T @ actuated + np.eye(nforces) * 1e-4
        system = np.block([[G, wrench[:6].T], [wrench[:6], np.zeros((6, 6))]])
        forces = np.linalg.solve(system, np.r_[actuated.T @ required[self.control_dofs], required[:6]])[:nforces]
        torque = required[self.control_dofs] - actuated @ forces
        self._integrate(torque)

    def _integrate(self, torque):
        r, m, d = self.robot, self.robot.model, self.robot.data
        self.peak_requested_torque = max(self.peak_requested_torque, float(np.max(np.abs(torque))))
        self.saturated_steps += int(np.any(np.abs(torque) > self.torque_limits))
        d.ctrl[self.control_ids] = np.clip(torque, -self.torque_limits, self.torque_limits)
        mujoco.mj_step(m, d)
        mujoco.mj_forward(m, d)


class HumanReference:
    """Torso-relative 23-axis IK plus a morphology-scaled hip-height reference."""
    def __init__(self, robot, model_path, *, ik_iterations=35):
        from .model import GorinoModel
        from .retarget import Retargeter
        self.robot = robot
        self.model = GorinoModel(model_path)
        self.model.set([robot.home[robot.names.index(n)] if n in robot.names else 0 for n in self.model.names])
        self.retarget = Retargeter(self.model, ik_iterations=ik_iterations)
        self.initial_human_height = None
        self.height = robot.data.qpos[2]
        self.goal = robot.home.copy()
        self.head_goal = np.zeros(len(robot.head_names))

    def update(self, landmarks, timestamp):
        result = self.retarget.update(landmarks, timestamp)
        if result['valid']:
            p = {n: np.asarray(v[:3]) for n, v in landmarks.items()}
            # Use the instantaneous torso's up vector; world landmarks have no calibrated floor.
            from .retarget import torso_frame
            basis = torso_frame(p)
            up = basis[:, 2]
            if self.robot.head_names:
                try:
                    face = [np.asarray(landmarks[n], float) for n in ('nose', 'left_ear', 'right_ear')]
                    if any(v.shape != (4,) or not np.isfinite(v).all() or v[3] < .6 for v in face):
                        raise ValueError('Face tracking confidence')
                    nose, left, right = [basis.T @ v[:3] for v in face]
                    forward = nose - (left + right) / 2
                    ears = left - right
                    if np.linalg.norm(forward) < .01 or np.linalg.norm(ears) < .02:
                        raise ValueError('Degenerate face geometry')
                    angles = [np.arctan2(-forward[2], np.linalg.norm(forward[:2])),
                              -np.arctan2(forward[1], forward[0]), np.arctan2(ears[2], ears[1])]
                    bounds = np.array([v['range_rad'] for v in self.robot.head_config])
                    self.head_goal = np.clip(angles, bounds[:, 0], bounds[:, 1])
                except (KeyError, ValueError):
                    pass
            h = abs(np.dot((p['left_hip'] + p['right_hip'] - p['left_ankle'] - p['right_ankle']) / 2, up))
            if self.initial_human_height is None:
                self.initial_human_height = max(h, .2)
            self.height = float(np.clip(self.robot.start_pose['root_position_m'][2]
                                       + .18 * (h / self.initial_human_height - 1), .18, .245))
            self.goal = np.array([self.model.q[self.model.names.index(n)] for n in self.robot.names])
            # M3.2 has no hip-roll axis. Arbitrary human hip/ankle yaw cannot preserve
            # the two fixed support feet. Project the legs to a symmetric sagittal
            # squat at the observed hip height; keep raw IK as a diagnostic.
            self.raw_goal = self.goal.copy()
            self.height = max(.205, self.height)
            knee = min(1.5, 2 * np.arccos(np.clip(np.cos(.176 / 2) + (self.height - .243) / .18, -1, 1)))
            for side, sign in [('right', 1), ('left', -1)]:
                for part, value in [('hip_pitch', knee / 2), ('knee_pitch', knee), ('ankle_pitch', knee / 2),
                                    ('hip_yaw', 0), ('ankle_roll', 0)]:
                    self.goal[self.robot.names.index(side + '_' + part + '_joint')] = sign * value
            waist = self.robot.names.index('waist_pitch_joint')
            self.goal[waist] = np.clip(self.goal[waist], -.15, .15)
        return dict(valid=result['valid'], goal=self.goal.copy(), height=self.height,
                    head_goal=self.head_goal.copy(), wrist_orientation_tracked=result.get('wrist_orientation_tracked', []),
                    reason=result.get('reason'), ik_residual_m=result.get('ik_residual_m'))
