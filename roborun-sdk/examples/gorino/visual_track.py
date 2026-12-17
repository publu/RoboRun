"""Short-term clothing association using only calibrated head RGB-D and odometry.

A candidate is a visible cluster, not proof that a person is present. No access
to the simulation scene, body IDs, object masks or pedestrian trajectory.
"""
from dataclasses import dataclass

import cv2
import numpy as np

from .follow import Tracking
from .locomotion import rotate


@dataclass
class Candidate:
    xy: np.ndarray
    color: np.ndarray
    x: float
    width: float
    crop: np.ndarray
    ambiguous: bool = False

    def describe(self, index):
        return dict(candidate_id=index, ambiguous=self.ambiguous, normalized_center_x=round(self.x, 3),
                    normalized_width=round(self.width, 3),
                    clothing_rgb_ratios=self.color.round(3).tolist())


def candidates(rgb, depth, camera, rotation):
    """Segment clothing in the height band visible from a knee-high camera."""
    h, w = depth.shape
    stride = max(1, h//120)
    v, u = np.mgrid[1:h:stride, 1:w:stride]
    d = depth[v,u]
    valid = (d > .18) & (d < 4.) & np.isfinite(d)
    d, u, v = d[valid], u[valid], v[valid]
    f = h / (2*np.tan(np.deg2rad(80)/2))
    points = np.column_stack(((u-(w-1)/2)*d/f, -(v-(h-1)/2)*d/f, -d)) @ rotation.T + camera
    colors = rgb[v,u].astype(float)
    light = colors.sum(axis=1)
    visible = (points[:,2] > .16) & (points[:,2] < .68) & (light > 32)
    u, v, points = u[visible], v[visible], points[visible]
    chroma = colors[visible]/light[visible,None]
    found = []
    # Separate dominant fabric colors first. A crossing can merge silhouettes
    # in the image even when their appearances remain distinct.
    remaining = np.ones(len(points), bool)
    for _ in range(8):
        if remaining.sum() < 35:
            break
        quantized = np.minimum((chroma[remaining,:2]*20).astype(int), 20)
        bins = quantized[:,0]*21 + quantized[:,1]
        peak = np.bincount(bins).argmax()
        center = np.median(chroma[remaining][bins == peak], axis=0)
        mask = remaining & (np.linalg.norm(chroma-center, axis=1) < .095)
        remaining[mask] = False
        if mask.sum() < 35:
            continue
        # Group nearby points on a 2 cm ground grid, bridging the two legs
        # without joining people separated in depth.
        xy = points[mask,:2]
        grid = np.floor((xy-xy.min(axis=0))/.02).astype(int)
        image = np.zeros(tuple(grid.max(axis=0)+1),np.uint8)
        image[tuple(grid.T)] = 1
        _, labels = cv2.connectedComponents(cv2.dilate(image, np.ones((13,13),np.uint8)))
        groups = labels[tuple(grid.T)]
        for label in np.unique(groups):
            ids = np.flatnonzero(mask)[groups == label]
            if len(ids) < 35 or np.ptp(points[ids,2]) < .20:
                continue
            pos = points[ids,:2]
            median = np.median(pos,axis=0)
            # Preserve merged silhouettes as negative evidence even when
            # they cannot be selected, so a later split cannot steal the lock.
            merged = np.linalg.norm(np.diff(np.percentile(pos, [2, 98], axis=0), axis=0)) > .52
            xs, ys = u[ids], v[ids]
            # Store only the sampled fabric pixels. No face or background crop.
            patch = np.zeros(((ys.max()-ys.min())//stride+1,(xs.max()-xs.min())//stride+1,3),np.uint8)
            patch[(ys-ys.min())//stride,(xs-xs.min())//stride] = rgb[ys,xs]
            # Exclude narrow slivers and isolated specular highlights.
            if len(ids) < .17 * patch.shape[0]*patch.shape[1] or np.ptp(xs)*np.median(depth[ys,xs])/f < .055:
                continue
            # Specular highlights can form a second color island on the same leg.
            if any(np.linalg.norm(c.xy-median) < .22 and np.linalg.norm(c.color-center) < .19 for c in found):
                continue
            found.append(Candidate(median, np.median(chroma[ids],axis=0),
                                   float(np.median(xs)/w), float(np.ptp(xs)/w), patch, bool(merged)))
    return sorted(found, key=lambda c:c.x)


class VisualTrack:
    """Never change the reference after selection. A lost lock brakes immediately."""
    max_missing = 30  # 10 Hz samples
    confirmations = 4

    def __init__(self, anchor, standoff, observation_age, verifier=None):
        self.anchor = anchor
        self.motion = Tracking(standoff)
        self.gate = min(1.25, .20 + .15*max(0., observation_age))
        self.verifier = verifier
        self.pending = None
        self.frames = self.missing = self.matches = self.holds = self.resumes = 0
        self.verifications = self.distractors = 0
        self.status = 'acquiring'
        self.reason = ''
        self.last_match = None

    @property
    def command(self):
        return self.motion.command

    @property
    def lost(self):
        return self.motion.lost

    def close(self):
        if self.pending is not None:
            self.pending.cancel()
            self.pending = None

    def fail(self, reason):
        self.close()
        self.reason = reason
        self.status = 'lost'
        self.motion.lost = True
        self.command[:] = 0

    def hold(self, reason):
        self.close()
        self.command[:] = 0
        self.status = 'holding'
        self.reason = reason
        self.matches = 0
        self.holds += 1
        self.missing += 1
        if self.missing >= self.max_missing:
            self.fail(reason)

    def update(self, visible, pose, stationary):
        if self.lost:
            return
        self.frames += 1
        matches = [c for c in visible if np.linalg.norm(c.color-self.anchor.color) < .075]
        if len(matches) > 1 or any(c.ambiguous for c in matches):
            self.fail('Multiple similar-looking targets. Select the person again.')
            return
        if not matches:
            self.hold('Original clothing no longer visible')
            return
        target = matches[0]
        prev = self.motion.last
        predicted = self.anchor.xy if prev is None else prev
        gate = self.gate if prev is None else .18 + min(.16, self.missing*.012)
        if self.missing and self.matches and self.last_match is not None:
            predicted, gate = self.last_match, .16
        if np.linalg.norm(target.xy-predicted) > gate:
            self.hold('Appearance match outside the motion gate')
            return
        if len(visible) > 1:
            self.distractors += 1
            for other in visible:
                if other is target:
                    continue
                x, y = rotate(other.xy-pose[:2], -pose[2])
                bearing = target.xy - pose[:2]
                along, across = rotate(other.xy-pose[:2], -np.arctan2(bearing[1], bearing[0]))
                if 0 < along < np.linalg.norm(bearing)-.19 and abs(across) < .13:
                    self.hold('Line of sight obstructed')
                    return
                if 0 < x < .65 and abs(y) < .28:
                    self.hold('Another figure blocks the path')
                    return
        if self.last_match is not None and np.linalg.norm(target.xy-self.last_match) > .18:
            self.last_match = None
            self.hold('Target moved too far between samples')
            return
        self.last_match = target.xy.copy()
        self.matches += 1
        if self.missing:
            self.command[:] = 0
            if self.matches < self.confirmations or not stationary:
                return
            if self.verifier and self.missing >= 7:
                if self.pending is None:
                    self.pending = self.verifier(self.anchor.crop, target.crop)
                    self.status = 'verifying'
                    self.verifications += 1
                if not self.pending.done():
                    return
                if not self.pending.result():
                    self.fail('Visual confirmation unavailable or inconclusive')
                    return
                self.close()
            self.resumes += 1
            self.missing = 0
            self.motion.last = target.xy.copy() if prev is not None else None
        self.status = 'tracking'
        self.reason = ''
        self.motion.update(target.xy, pose)
        if self.motion.lost:
            self.fail('Motion inconsistent with previous track')

    def report(self):
        return dict(**self.motion.report(), lock=self.status, hold_reason=self.reason,
                    held_samples=self.holds, reacquisitions=self.resumes, visual_checks=self.verifications,
                    distractor_samples=self.distractors, frames=self.frames,
                    target_xy_m=self.motion.last.tolist() if self.motion.last is not None else None)
