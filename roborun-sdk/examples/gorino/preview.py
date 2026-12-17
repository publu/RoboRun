"""Diffusion skill execution on the kinematic preview, with a Robot-compatible task interface.

The pelvis is fixed. Completion means the generated preview finished, never physical task success.
"""
import io
import threading

import numpy as np
from PIL import Image

from .diffusion import DiffusionPolicy
from .model import GorinoModel


class PreviewRobot:
    def __init__(self, model, checkpoint):
        self.robot = GorinoModel(model)
        self.policy = DiffusionPolicy.load(checkpoint, self.robot)
        self.cancelled = threading.Event()

    def status(self):
        return dict(profile='gorino_diffusion_kinematic_preview', simulated=True, balanced=False,
                    camera_view='external model render, not a head camera',
                    measured_robot=False, skills=list(self.policy.skills), joint_names=self.robot.names,
                    q_rad=self.robot.q.tolist())

    def frame(self, camera='head'):
        # An external view of the model, not a simulated onboard camera.
        out = io.BytesIO()
        Image.fromarray(self.robot.render()).save(out, 'JPEG')
        return out.getvalue()

    def body_run(self, prompt, duration_s=4, timeout=160):
        if prompt not in self.policy.skills:
            return dict(status='failed', error='Use exactly one of the trained skill names', skills=self.policy.skills)
        self.cancelled.clear()
        rgb = Image.fromarray(self.robot.render()).resize((64, 64))
        image = np.asarray(rgb).transpose(2, 0, 1).astype('float32') / 255
        rows = self.policy.sample(self.robot.q, image, prompt)
        for row in rows:
            if self.cancelled.is_set():
                return dict(status='stopped', verified=False)
            # 30 Hz preview cadence, capped to 1.5 rad/s. No motor command is available here.
            self.robot.set(self.robot.q + np.clip(row - self.robot.q, -.05, .05))
            if self.cancelled.wait(1 / 30):
                return dict(status='stopped', verified=False)
        return dict(status='done', verified=False, balanced=False, physical_motion=False,
                    message='Generated kinematic preview only; task success was not evaluated', rows=len(rows))

    def stop(self):
        self.cancelled.set()
        return dict(stopped=True, physical_motion=False)
