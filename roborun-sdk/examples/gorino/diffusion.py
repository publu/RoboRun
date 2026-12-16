"""Trainable visual, skill-conditioned DDPM action-chunk baseline for M3.2.

Experimental simulation model. No pretrained weights, robot driver or physical qualification.
VLMs choose a named demonstrated skill; the policy predicts continuous 26-joint targets.
"""
import argparse
import json
from pathlib import Path

import numpy as np
import torch
from torch import nn


class Denoiser(nn.Module):
    def __init__(self, horizon=8, skills=1, joints=26):
        super().__init__()
        self.horizon, self.joints = horizon, joints
        self.vision = nn.Sequential(nn.Conv2d(3, 16, 5, stride=2), nn.SiLU(),
                                    nn.Conv2d(16, 32, 5, stride=2), nn.SiLU(), nn.AdaptiveAvgPool2d(1), nn.Flatten())
        self.skill = nn.Embedding(skills, 16)
        self.net = nn.Sequential(nn.Linear(horizon * joints + joints + 32 + 16 + 2, 256), nn.SiLU(),
                                 nn.Linear(256, 256), nn.SiLU(), nn.Linear(256, horizon * joints))

    def forward(self, noisy, t, state, image, skill):
        time = torch.stack([torch.sin(t * torch.pi), torch.cos(t * torch.pi)], dim=-1)
        features = torch.cat([noisy.flatten(1), state, self.vision(image), self.skill(skill), time], dim=1)
        return self.net(features).reshape(-1, self.horizon, self.joints)


class DiffusionPolicy:
    def __init__(self, names, limits, skills, *, horizon=8, steps=32):
        if type(horizon) is not int or horizon < 1 or type(steps) is not int or steps < 2:
            raise ValueError('Expected a positive horizon and at least two diffusion steps')
        if len(names) != 26 or len(set(names)) != 26 or not skills or len(set(skills)) != len(skills):
            raise ValueError('Expected 26 unique joint names and distinct skill names')
        self.names, self.skills, self.horizon, self.steps = tuple(names), tuple(skills), horizon, steps
        self.limits = torch.as_tensor(limits, dtype=torch.float32)
        if self.limits.shape != (26, 2) or not torch.isfinite(self.limits).all() or not (self.limits[:, 1] > self.limits[:, 0]).all():
            raise ValueError('Expected finite [low, high] per joint')
        self.model = Denoiser(horizon, len(skills))
        self.beta = torch.linspace(1e-4, .02, steps)
        self.alpha = 1 - self.beta
        self.abar = self.alpha.cumprod(dim=0)

    def normalize(self, q):
        return 2 * (q - self.limits[:, 0]) / (self.limits[:, 1] - self.limits[:, 0]) - 1

    def loss(self, state, images, skills, actions):
        clean = self.normalize(actions)
        idx = torch.randint(self.steps, (len(state),))
        noise = torch.randn_like(clean)
        a = self.abar[idx].reshape(-1, 1, 1)
        noisy = a.sqrt() * clean + (1 - a).sqrt() * noise
        predicted = self.model(noisy, idx.float() / (self.steps - 1), self.normalize(state), images, skills)
        return torch.nn.functional.mse_loss(predicted, noise)

    @torch.no_grad()
    def sample(self, state, image, skill):
        if skill not in self.skills:
            raise ValueError(f'Untrained skill {skill!r}; available: {self.skills}')
        state = torch.as_tensor(state, dtype=torch.float32).reshape(1, 26)
        image = torch.as_tensor(image, dtype=torch.float32)
        if image.shape != (3, 64, 64) or not torch.isfinite(image).all() or image.min() < 0 or image.max() > 1:
            raise ValueError('Expected finite RGB image [3,64,64] scaled to [0,1]')
        if not torch.isfinite(state).all():
            raise ValueError('Expected finite measured joint positions')
        s = torch.tensor([self.skills.index(skill)])
        x = torch.randn(1, self.horizon, 26)
        self.model.eval()
        for i in reversed(range(self.steps)):
            eps = self.model(x, torch.tensor([i / (self.steps - 1)]), self.normalize(state), image[None], s)
            x0 = ((x - (1 - self.abar[i]).sqrt() * eps) / self.abar[i].sqrt()).clamp(-1, 1)
            if i == 0:
                x = x0
            else:
                a_prev = self.abar[i - 1]
                mean = (a_prev.sqrt() * self.beta[i] * x0 + self.alpha[i].sqrt() * (1 - a_prev) * x) / (1 - self.abar[i])
                variance = self.beta[i] * (1 - a_prev) / (1 - self.abar[i])
                x = mean + variance.sqrt() * torch.randn_like(x)
        return (self.limits[:, 0] + (x[0] + 1) / 2 * (self.limits[:, 1] - self.limits[:, 0])).numpy()

    def save(self, path):
        torch.save(dict(schema='roborun.gorino-diffusion/1', joint_names=self.names, limits=self.limits,
                        skills=self.skills, horizon=self.horizon, steps=self.steps,
                        qualified_for_hardware=False, weights=self.model.state_dict()), path)

    @classmethod
    def load(cls, path, robot):
        data = torch.load(path, map_location='cpu', weights_only=True)
        if data.get('schema') != 'roborun.gorino-diffusion/1' or tuple(data['joint_names']) != robot.names:
            raise ValueError('Diffusion checkpoint joint names/order do not match this robot model')
        if not np.allclose(data['limits'].numpy(), robot.limits, atol=1e-6):
            raise ValueError('Diffusion checkpoint joint envelopes do not match this robot model')
        result = cls(data['joint_names'], data['limits'], data['skills'], horizon=data['horizon'], steps=data['steps'])
        result.model.load_state_dict(data['weights'])
        return result


def load_episode(path, robot, horizon):
    """One fixed-rate episode: state[t], image[t], action[t:t+H]. Never cross episode boundaries."""
    with np.load(path, allow_pickle=False) as d:
        if str(d['source']) not in ('measured_robot', 'simulated_robot'):
            raise ValueError('Human-view preview trajectories are not robot demonstration data')
        if tuple(d['joint_names'].tolist()) != robot.names:
            raise ValueError('Demonstration joint names/order do not match the model')
        state, actions, images, timestamps = (d[n].copy() for n in ('state', 'action', 'rgb', 'timestamp'))
        skill = str(d['skill'])
    n = len(state)
    if n < horizon or state.shape != (n, 26) or actions.shape != (n, 26) or images.shape != (n, 64, 64, 3) or timestamps.shape != (n,):
        raise ValueError('Episode shape mismatch or too short')
    if not all(np.isfinite(a).all() for a in (state, actions, images, timestamps)) or images.dtype != np.uint8:
        raise ValueError('Expected finite data and uint8 RGB images')
    if n > 1 and (np.any(np.diff(timestamps) <= 0) or not np.allclose(np.diff(timestamps), np.diff(timestamps)[0], rtol=.1, atol=.001)):
        raise ValueError('Episode must be resampled to a fixed rate before training')
    if np.any(actions < robot.limits[:, 0] - 1e-5) or np.any(actions > robot.limits[:, 1] + 1e-5):
        raise ValueError('Demonstration targets exceed the model envelope')
    return skill, state.astype('float32'), actions.astype('float32'), images


def train(args):
    from .model import GorinoModel
    torch.set_num_threads(2)
    torch.manual_seed(0)
    robot = GorinoModel(args.model)
    episodes = [load_episode(p, robot, args.horizon) for p in sorted(Path(args.dataset).glob('*.npz'))]
    if not episodes:
        raise ValueError('No robot demonstration episodes found; record robot-view data first')
    skills = sorted({e[0] for e in episodes})
    policy = DiffusionPolicy(robot.names, robot.limits, skills, horizon=args.horizon)
    windows = [(e, i) for e in episodes for i in range(len(e[1]) - args.horizon + 1)]
    optimizer = torch.optim.AdamW(policy.model.parameters(), lr=1e-4)
    for step in range(args.steps):
        batch = [windows[i] for i in torch.randint(len(windows), (min(32, len(windows)),)).tolist()]
        state = torch.tensor(np.stack([e[1][i] for e, i in batch]))
        images = torch.tensor(np.stack([e[3][i].transpose(2, 0, 1) / 255 for e, i in batch]), dtype=torch.float32)
        action = torch.tensor(np.stack([e[2][i:i + args.horizon] for e, i in batch]))
        label = torch.tensor([skills.index(e[0]) for e, _ in batch])
        loss = policy.loss(state, images, label, action)
        optimizer.zero_grad(); loss.backward(); optimizer.step()
        if step % 100 == 0:
            print(json.dumps(dict(step=step, train_noise_mse=float(loss.detach()))), flush=True)
    policy.save(args.out)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--model', required=True)
    p.add_argument('--dataset', required=True)
    p.add_argument('--out', required=True)
    p.add_argument('--horizon', type=int, default=8)
    p.add_argument('--steps', type=int, default=2000)
    args = p.parse_args()
    if args.horizon < 1 or args.steps < 1:
        p.error('horizon and steps must be positive')
    train(args)
