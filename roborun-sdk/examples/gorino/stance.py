"""Contact-aware inverse-dynamics tracking for stationary whole-body references.

Both feet stay in the initial stance. Soft task priorities reconcile incompatible
human poses with a floating base. This is a flat-ground baseline, not a stepping
planner or a friction-constrained whole-body QP. Measured contacts determine success.
"""
import mujoco
import numpy as np


class StanceTracker:
    def __init__(self, robot):
        self.robot = robot
        m, d = robot.model, robot.data
        self.feet = [m.body(side + '_ankle_link').id for side in ('left', 'right')]
        self.positions = [d.xpos[i].copy() for i in self.feet]
        self.quaternions = []
        for i in self.feet:
            quat = np.zeros(4)
            mujoco.mju_mat2Quat(quat, d.xmat[i])
            self.quaternions.append(quat)
        self.origin = d.qpos[:3].copy()
        self.com_origin = d.subtree_com[robot.root].copy()
        self.previous_jac = None
        self.reference = d.qpos[robot.qa].copy()
        self.height = self.origin[2]
        self.peak_requested_torque = 0.
        self.saturated_steps = 0
        self.clearance_steps = 0

    def step(self, goal, height):
        r = self.robot
        goal = np.asarray(goal, float)
        if goal.shape != (23,) or not np.isfinite(goal).all() or not np.isfinite(height):
            raise ValueError('Expected finite 23-axis stance reference and root height')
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
                     foot_drift_m=max(float(np.linalg.norm(r.data.xpos[i] - p)) for i, p in zip(self.feet, self.positions)),
                     joint_reference_rmse_rad=float(np.sqrt(np.mean((r.data.qpos[r.qa] - self.reference) ** 2))),
                     saturated_substeps=self.saturated_steps, clearance_substeps=self.clearance_steps)
        r.history.append(state)
        return state

    def _substep(self):
        r, m, d = self.robot, self.robot.model, self.robot.data
        jac, angular = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        rows, accelerations = [], []
        for body, p, quat in zip(self.feet, self.positions, self.quaternions):
            mujoco.mj_jacBody(m, d, jac, angular, body)
            current_quat, error = np.zeros(4), np.zeros(3)
            mujoco.mju_mat2Quat(current_quat, d.xmat[body])
            mujoco.mju_subQuat(error, quat, current_quat)
            rows.extend([jac.copy(), angular.copy()])
            accelerations.extend([400 * (p - d.xpos[body]) - 40 * (jac @ d.qvel),
                                  400 * error - 40 * (angular @ d.qvel)])
        contacts = np.vstack(rows)
        drift = np.zeros(12) if self.previous_jac is None else (contacts - self.previous_jac) @ d.qvel / m.opt.timestep
        self.previous_jac = contacts.copy()
        # The root is unactuated. Foot forces and joint torques must produce its motion.
        error = np.zeros(m.nv)
        error[r.va] = self.reference - d.qpos[r.qa]
        error[:3] = self.origin - d.qpos[:3]
        error[2] = self.height - d.qpos[2]
        mujoco.mju_subQuat(error[3:6], np.array([1., 0., 0., 0.]), d.qpos[3:7])
        desired = 120 * error - 24 * d.qvel
        weights = np.ones(m.nv); weights[:6] = 8
        weights[:2] = .2
        weights[2] = 40
        A = np.vstack([np.diag(weights), contacts * 30])
        b = np.concatenate([weights * desired, 30 * (np.concatenate(accelerations) - drift)])
        # Shift the pelvis as arms move so total COM remains over the initial support.
        # Root position alone cannot balance a changing upper-body mass distribution.
        mujoco.mj_jacSubtreeCom(m, d, jac, r.root)
        com_acceleration = 120 * (self.com_origin[:2] - d.subtree_com[r.root, :2]) - 24 * (jac[:2] @ d.qvel)
        A = np.vstack([A, jac[:2] * 40])
        b = np.r_[b, com_acceleration * 40]
        for side in ('left', 'right'):
            wrist = m.body(side + '_wrist_roll_link').id
            z = d.xpos[wrist][2]
            if z < .08:
                mujoco.mj_jacBody(m, d, jac, angular, wrist)
                A = np.vstack([A, jac[2] * 20])
                b = np.r_[b, 20 * (400 * (.08 - z) - 40 * (jac[2] @ d.qvel))]
                self.clearance_steps += 1
        acceleration = np.linalg.lstsq(A, b, rcond=None)[0]
        mass = np.zeros((m.nv, m.nv))
        mujoco.mj_fullM(m, d, mass)
        required = mass @ acceleration + d.qfrc_bias
        wrench = contacts.T
        actuated = wrench[r.va]
        # Allocate contact wrenches while satisfying the six floating-base equations.
        G = actuated.T @ actuated + np.eye(12) * 1e-4
        system = np.block([[G, wrench[:6].T], [wrench[:6], np.zeros((6, 6))]])
        forces = np.linalg.solve(system, np.r_[actuated.T @ required[r.va], required[:6]])[:12]
        torque = required[r.va] - actuated @ forces
        self.peak_requested_torque = max(self.peak_requested_torque, float(np.max(np.abs(torque))))
        self.saturated_steps += int(np.any(np.abs(torque) > 1.72))
        d.ctrl[:] = np.clip(torque, -1.72, 1.72)
        mujoco.mj_step(m, d)
        mujoco.mj_forward(m, d)


class HumanReference:
    """Torso-relative 23-axis IK plus a morphology-scaled hip-height reference."""
    def __init__(self, robot, model_path):
        from .model import GorinoModel
        from .retarget import Retargeter
        self.robot = robot
        self.model = GorinoModel(model_path)
        self.model.set([robot.home[robot.names.index(n)] if n in robot.names else 0 for n in self.model.names])
        self.retarget = Retargeter(self.model)
        self.initial_human_height = None
        self.height = robot.data.qpos[2]
        self.goal = robot.home.copy()

    def update(self, landmarks, timestamp):
        result = self.retarget.update(landmarks, timestamp)
        if result['valid']:
            p = {n: np.asarray(v[:3]) for n, v in landmarks.items()}
            # Use the instantaneous torso's up vector; world landmarks have no calibrated floor.
            from .retarget import torso_frame
            up = torso_frame(p)[:, 2]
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
                    reason=result.get('reason'), ik_residual_m=result.get('ik_residual_m'))
