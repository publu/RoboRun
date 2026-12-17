"""Torso-normalized limb direction retargeting; camera-space world landmarks in, robot joints out.

No global translation, balance, contacts, hand/finger pose or person re-identification is inferred here.
"""
import numpy as np

LANDMARKS = {'left_shoulder': 11, 'right_shoulder': 12, 'left_elbow': 13, 'right_elbow': 14,
             'left_wrist': 15, 'right_wrist': 16, 'left_hip': 23, 'right_hip': 24,
             'left_knee': 25, 'right_knee': 26, 'left_ankle': 27, 'right_ankle': 28}
OPTIONAL_LANDMARKS = {'nose': 0, 'left_ear': 7, 'right_ear': 8, 'left_index': 19, 'right_index': 20,
                      'left_pinky': 17, 'right_pinky': 18, 'left_thumb': 21, 'right_thumb': 22}


def unit(v):
    n = np.linalg.norm(v)
    if not np.isfinite(n) or n < 1e-5:
        raise ValueError('Degenerate or missing limb/torso geometry')
    return v / n


def torso_frame(points):
    left = unit(points['left_shoulder'] - points['right_shoulder'])
    up = (points['left_shoulder'] + points['right_shoulder'] - points['left_hip'] - points['right_hip']) / 2
    up = unit(up - left * np.dot(up, left))
    return np.column_stack([unit(np.cross(left, up)), left, up])


class Retargeter:
    def __init__(self, robot, *, max_rate_rad_s=1.5, min_confidence=.6, ik_iterations=35):
        if not np.isfinite(max_rate_rad_s) or max_rate_rad_s <= 0 or not 0 <= min_confidence <= 1:
            raise ValueError('Expected a positive finite rate and confidence between 0 and 1')
        self.robot, self.max_rate, self.min_confidence = robot, max_rate_rad_s, min_confidence
        if type(ik_iterations) is not int or not 1 <= ik_iterations <= 100:
            raise ValueError('Expected an IK iteration budget in [1,100]')
        self.ik_iterations = ik_iterations
        self.last_t = None
        self.hand_frames = {}
        self.segments = []
        for side in ('left', 'right'):
            for a, b, c, ra, rb, rc in [
                ('shoulder', 'elbow', 'wrist', 'shoulder_pitch_link', 'elbow_link', 'wrist_roll_link'),
                ('hip', 'knee', 'ankle', 'thigh_pitch_link', 'knee_link', 'ankle_link'),
            ]:
                names = [f'{side}_{v}' for v in (a, b, c)]
                bodies = [f'{side}_{v}' for v in (ra, rb, rc)]
                p = [robot.point(n) for n in bodies]
                lengths = [np.linalg.norm(p[1] - p[0]), np.linalg.norm(p[2] - p[1])]
                self.segments.append((names, bodies, lengths, p[0]))

    def update(self, landmarks, timestamp):
        """All landmarks: [x,y,z,confidence]. Invalid frames hold and cannot enter training data."""
        previous = self.robot.q
        try:
            timestamp = float(timestamp)
            if not np.isfinite(timestamp) or (self.last_t is not None and timestamp <= self.last_t):
                raise ValueError('Timestamp must increase on the capture clock')
            p = {}
            for name in LANDMARKS:
                value = np.asarray(landmarks[name], float)
                if value.shape != (4,) or not np.isfinite(value).all() or not self.min_confidence <= value[3] <= 1:
                    raise ValueError(f'Missing or low-confidence {name}')
                p[name] = value[:3]
            basis = torso_frame(p)
            targets = {}
            for (a, b, c), (ra, rb, rc), (l1, l2), anchor in self.segments:
                elbow = anchor + (basis.T @ unit(p[b] - p[a])) * l1
                targets[rb] = elbow
                targets[rc] = elbow + (basis.T @ unit(p[c] - p[b])) * l2
            old = self.robot.q
            orientations = {}
            for side in ('left', 'right'):
                try:
                    points = [np.asarray(landmarks[side + '_' + part], float) for part in ('wrist', 'index', 'pinky')]
                    if any(v.shape != (4,) or not np.isfinite(v).all() or v[3] < self.min_confidence for v in points):
                        continue
                    wrist, index, pinky = [basis.T @ v[:3] for v in points]
                    forward, lateral = unit((index + pinky) / 2 - wrist), unit(index - pinky)
                    normal = unit(np.cross(forward, lateral))
                    hand = np.column_stack([forward, unit(np.cross(normal, forward)), normal])
                    name = side + '_wrist_roll_link'
                    if side not in self.hand_frames:
                        self.hand_frames[side] = hand.copy(), self.robot.data.xmat[self.robot.body(name)].reshape(3, 3).copy()
                    initial_human, initial_robot = self.hand_frames[side]
                    orientations[name] = hand @ initial_human.T @ initial_robot
                except (KeyError, ValueError):
                    continue
            q, residual = self.robot.solve(targets, orientations=orientations, iterations=self.ik_iterations)
            # No backlog catch-up: a long tracking gap grants at most 50 ms of motion.
            dt = min(.05, timestamp - self.last_t) if self.last_t is not None else 1 / 30
            self.robot.set(old + np.clip(q - old, -self.max_rate * dt, self.max_rate * dt))
            self.last_t = timestamp
            return dict(valid=True, q_rad=self.robot.q.tolist(), ik_residual_m=residual,
                        wrist_orientation_tracked=list(orientations), mode='kinematic_preview', balanced=False)
        except (KeyError, TypeError, ValueError, np.linalg.LinAlgError) as exc:
            self.robot.set(previous)
            return dict(valid=False, q_rad=self.robot.q.tolist(), reason=str(exc),
                        mode='kinematic_preview', balanced=False)
