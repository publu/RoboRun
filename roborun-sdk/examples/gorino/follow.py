"""Follow one isolated upright target using calibrated simulated head depth only."""
import numpy as np

from .locomotion import rotate, wrap


def target_xy(depth, camera, rotation):
    """Recover a compact cluster above the floor. Reject ambiguous or sparse geometry."""
    h, w = depth.shape
    v, u = np.mgrid[2:h:4, 2:w:4]
    d = depth[v, u]
    valid = np.isfinite(d) & (d > .18) & (d < 4.)
    focal = h / (2*np.tan(np.deg2rad(80)/2))
    rays = np.column_stack(((u[valid]-(w-1)/2)/focal, -(v[valid]-(h-1)/2)/focal, -np.ones(valid.sum())))
    points = (rays*d[valid, None]) @ rotation.T + camera
    points = points[(points[:, 2] > .08) & (points[:, 2] < 2.2)]
    if len(points) < 60 or np.ptp(points[:, 2]) < .23:
        return None
    center = np.median(points[:, :2], axis=0)
    if np.max(np.linalg.norm(points[:, :2] - center, axis=1)) > .42:
        return None
    return center


class Tracking:
    def __init__(self, standoff):
        self.standoff = standoff
        self.last = None
        self.samples = 0
        self.distance = self.initial = None
        self.travel = 0.
        self.command = np.zeros(3)
        self.lost = False

    def update(self, target, pose):
        if (self.lost or target is None or not np.isfinite(target).all()
                or (self.last is not None and np.linalg.norm(target-self.last) > .18)):
            self.lost = True
            self.command[:] = 0
            return
        if self.last is None:
            self.last = self.origin = target.copy()
        else:
            self.last = .6*self.last + .4*target
        self.travel = max(self.travel, float(np.linalg.norm(self.last-self.origin)))
        self.samples += 1
        relative = rotate(self.last-pose[:2], -pose[2])
        self.distance = float(np.linalg.norm(relative))
        if self.initial is None:
            self.initial = self.distance
        angle = wrap(np.arctan2(relative[1], relative[0]))
        forward = np.clip((self.distance-self.standoff)*.6, 0, .095) if abs(angle) < .48 else 0.
        yaw = np.clip(angle*1.1, -.32, .32) if abs(angle) > .08 else 0.
        self.command[:] = [forward, 0., yaw] if self.distance > self.standoff-.08 else 0.

    def report(self):
        return dict(tracking_samples=self.samples, lost=self.lost, initial_range_m=self.initial,
                    last_range_m=self.distance, target_displacement_m=self.travel, standoff_m=self.standoff)
