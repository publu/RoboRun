"""Body-frame velocity tracking for the simulated M3.2 at 50 Hz."""
import mujoco
import numpy as np

LIMITS = np.array([.12, .03, .4])
STOP_TICKS = 5


def wrap(angle):
    return np.arctan2(np.sin(angle), np.cos(angle))


def rotate(xy, angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([c*xy[0] - s*xy[1], s*xy[0] + c*xy[1]])


def pose(robot):
    rotation = robot.data.xmat[robot.root].reshape(3, 3)
    return np.array([*robot.data.xpos[robot.root, :2], np.arctan2(rotation[1, 0], rotation[0, 0])])


def measured_state(robot, state=None):
    if state is None:
        state = robot.state()
    velocity = np.zeros(6)
    mujoco.mj_objectVelocity(robot.model, robot.data, mujoco.mjtObj.mjOBJ_XBODY, robot.root, velocity, 1)
    state.update(base_speed_m_s=float(np.linalg.norm(velocity[3:])), yaw_speed_rad_s=float(velocity[2]),
                 heading_rad=float(pose(robot)[2]),
                 maximum_joint_speed_rad_s=float(np.max(np.abs(robot.data.qvel[np.r_[robot.va, robot.head_va]]))))
    return state


def settled(state):
    return (state['finite'] and not state['fallen'] and not state['nonfoot_contacts'] and bool(state['contacts'])
            and state['base_speed_m_s'] < .01 and abs(state['yaw_speed_rad_s']) < .02
            and state['maximum_joint_speed_rad_s'] < .3)


class Drive:
    """Compare measured pose with a constant body twist integrated from the start pose."""
    def __init__(self, start, twist):
        self.start = np.array(start, float)
        self.twist = np.array(twist, float)
        if (self.twist.shape != (3,) or not np.isfinite(self.twist).all()
                or np.any(abs(self.twist) > LIMITS)):
            raise ValueError('Invalid Gorino drive velocity')
        self.filtered = np.zeros(3)
        self.right_travel = 0.

    def reference(self, t):
        # Exact circular arc, including the zero yaw-rate limit.
        turn = self.twist[2] * t
        xy = rotate(self.twist[:2], self.start[2] + turn/2) * t * np.sinc(turn / (2*np.pi))
        return self.start + np.array([*xy, turn])

    def command(self, current, t):
        if not np.any(self.twist):
            return self.twist.copy()
        delta = self.reference(t) - current
        error = np.array([*rotate(delta[:2], -current[2]), wrap(delta[2])])
        # Filter step-to-step trunk sway before steering. Allow the initial
        # weight transfer on side steps before correcting the induced yaw.
        self.filtered += .2 * (error - self.filtered)
        vx, vy, yaw = self.twist
        lateral = abs(vy) > abs(vx) and abs(yaw) < .05
        # From a settled stance the actor can keep both feet planted on a
        # right strafe. Initiate weight transfer with a brief forward bias,
        # then counter the turn before closing the pose loop.
        if lateral and vy < 0 and t < 1.16:
            command = self.twist.copy()
            right = -rotate(current[:2] - self.start[:2], -self.start[2])[1]
            self.right_travel = max(self.right_travel, right)
            if t < .18:
                command[0] -= .5*vy
            elif .32 <= t < .8 and self.right_travel < .007:
                # Some post-gesture stances need additional unweighting.
                # Disengage on measured lateral transfer or the time limit.
                command[2] = (10/3)*vy
            elif t > .3:
                command[2] -= (4/3)*vy
            return np.clip(command, -LIMITS, LIMITS)
        if lateral and vy > 0 and t < .32:
            return self.twist.copy()
        command = self.twist * [1.35 if vx < 0 else .94, .95, .7] + self.filtered * [2., 1.2, 2.]
        # The reverse gait loses stride length when trunk sway feeds back into
        # lateral requests. Keep the requested lateral component and steer with yaw.
        if vx < 0:
            command[1] = vy
        if lateral:
            command[2] -= vy * (10 if vy > 0 else 2)
        return np.clip(command, -LIMITS, LIMITS)

    def result(self, current, t):
        error = self.reference(t) - current
        distance = float(np.linalg.norm(error[:2]))
        angle = float(abs(wrap(error[2])))
        # A bounded action can settle without having made meaningful progress.
        target = self.reference(t)[:2] - self.start[:2]
        progress = float((current[:2] - self.start[:2]) @ target)
        turn = self.twist[2] * t
        turned = wrap(current[2] - self.start[2])
        reached = (distance <= .06 and angle <= .18 and
                   (abs(turn) < .1 or turned * turn >= .5 * turn**2) and
                   (np.linalg.norm(target) < .02 or progress >= .5 * (target @ target)))
        return dict(position_error_m=distance, heading_error_rad=angle, reached=bool(reached))
