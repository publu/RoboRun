"""Reference-conditioned arm diffusion, sharing a free-base walking controller.

During gestures the DDPM owns 12 arm motor targets and the ONNX actor owns
the remaining 11. During locomotion the ONNX actor controls all 23 axes.
Training examples are actions actually executed in MuJoCo, with measured states.
"""
import argparse
import json
from pathlib import Path

import numpy as np
import torch
from torch import nn


def arm_indices(robot):
    return np.array([i for i, n in enumerate(robot.names)
                     if any(part in n for part in ('shoulder', 'elbow', 'wrist'))])


class ArmDiffusion:
    horizon = 4
    steps = 16

    def __init__(self, names, home):
        self.names = tuple(names)
        self.home = np.asarray(home, np.float32)
        if len(self.names) != 12 or self.home.shape != (12,):
            raise ValueError('Expected the 12 named M3.2 arm axes')
        self.net = nn.Sequential(nn.Linear(78 + 12 + 48 + 2, 256), nn.SiLU(),
                                 nn.Linear(256, 256), nn.SiLU(), nn.Linear(256, 48))
        self.obs_mean = torch.zeros(78)
        self.obs_scale = torch.ones(78)
        # Cosine schedule ends in near-pure noise, unlike a short linear DDPM schedule.
        t = torch.linspace(0, 1, self.steps + 1)
        a = torch.cos((t + .008) / 1.008 * torch.pi / 2).square()
        self.abar = (a / a[0])[1:].clamp_min(1e-5)

    def forward(self, x, idx, obs, goal):
        phase = idx.float() / (self.steps - 1) * torch.pi
        features = torch.cat([(obs - self.obs_mean) / self.obs_scale,
                              goal - (obs[:, 52:64] + torch.from_numpy(self.home)), x.flatten(1),
                              phase.sin()[:, None], phase.cos()[:, None]], dim=1)
        return self.net(features).reshape(-1, 4, 12)

    def loss(self, obs, goal, actions):
        baseline = obs[:, 52:64] + torch.from_numpy(self.home)
        clean = (actions - baseline[:, None]) / .12
        idx = torch.randint(self.steps, (len(obs),))
        a = self.abar[idx, None, None]
        noisy = a.sqrt() * clean + (1 - a).sqrt() * torch.randn_like(clean)
        # Predict clean targets; this is a reweighted denoising objective.
        return (self.forward(noisy, idx, obs, goal) - clean).square().mean()

    @torch.no_grad()
    def sample(self, obs, goal, *, generator=None):
        obs, goal = np.asarray(obs), np.asarray(goal)
        if obs.shape != (78,) or goal.shape != (12,) or not np.isfinite(obs).all() or not np.isfinite(goal).all():
            raise ValueError('Expected finite measured observation[78] and arm reference[12]')
        obs, goal = torch.as_tensor(obs, dtype=torch.float32)[None], torch.as_tensor(goal, dtype=torch.float32)[None]
        x = torch.randn(1, 4, 12, generator=generator)
        self.net.eval()
        # Four deterministic DDIM denoising updates from a stochastic initial sample.
        schedule = [15, 10, 5, 0]
        for k, i in enumerate(schedule):
            a = self.abar[i]
            clean = self.forward(x, torch.tensor([i]), obs, goal).clamp(-1.8, 1.8)
            if k == len(schedule) - 1:
                x = clean
            else:
                noise = (x - a.sqrt() * clean) / (1 - a).sqrt()
                previous = self.abar[schedule[k + 1]]
                x = previous.sqrt() * clean + (1 - previous).sqrt() * noise
        baseline = obs[0, 52:64].numpy() + self.home
        return x[0].numpy() * .12 + baseline

    def save(self, path):
        torch.save(dict(schema='gorino.arm-diffusion/2', names=self.names, home=self.home.tolist(),
                        mean=self.obs_mean, scale=self.obs_scale, weights=self.net.state_dict(),
                        qualified_for_hardware=False), path)

    @classmethod
    def load(cls, path, robot):
        d = torch.load(path, map_location='cpu', weights_only=True)
        indices = arm_indices(robot)
        if d.get('schema') != 'gorino.arm-diffusion/2' or tuple(d['names']) != tuple(robot.names[i] for i in indices):
            raise ValueError('Checkpoint does not match the arm controller')
        if not np.allclose(d['home'], robot.home[indices]):
            raise ValueError('Checkpoint home pose does not match the walking policy')
        policy = cls(d['names'], d['home'])
        policy.obs_mean, policy.obs_scale = d['mean'], d['scale']
        policy.net.load_state_dict(d['weights'])
        return policy


class MotionController:
    def __init__(self, robot, checkpoint=None, *, seed=0):
        self.robot = robot
        self.indices = arm_indices(robot)
        self.policy = ArmDiffusion.load(checkpoint, robot) if checkpoint else None
        self.generator = torch.Generator().manual_seed(seed)
        self.reference = robot.data.qpos[robot.qa][self.indices].copy()
        self.diffusion_steps = 0
        self.projected_channels = 0

    def walk(self, command):
        """Use the complete walking actor and synchronize arm references for the next gesture."""
        state = self.robot.step(command)
        self.reference[:] = self.robot.target[self.indices]
        return state

    def step(self, command=(0, 0, 0), goal=None):
        goal = self.robot.home[self.indices] if goal is None else np.asarray(goal, float)
        if goal.shape != (12,) or not np.isfinite(goal).all():
            raise ValueError('Expected 12 finite arm reference angles')
        # This envelope is a simulation operating range, not motor qualification.
        goal = np.clip(goal, self.robot.home[self.indices] - 1.5, self.robot.home[self.indices] + 1.5)
        if self.policy:
            target = self.policy.sample(self.robot.observation(command)[0], goal, generator=self.generator)[0]
            self.diffusion_steps += 1
        else:
            target = goal
        # A sampled reference may advance toward the goal or hold, but cannot overshoot
        # or integrate persistent denoiser bias away from a stationary goal.
        projected = np.clip(target, np.minimum(self.reference, goal), np.maximum(self.reference, goal))
        self.projected_channels += int(np.count_nonzero(np.abs(projected - target) > 1e-6))
        target = projected
        self.reference += np.clip(target - self.reference, -.03, .03)
        references = {self.robot.names[i]: v for i, v in zip(self.indices, self.reference)}
        return self.robot.step(command, arm_reference=references)


def collect(assets, out, episodes=80, seconds=8, seed=0, wide=False):
    from .physics import PhysicsRobot
    robot, rng = PhysicsRobot(assets), np.random.default_rng(seed)
    indices = arm_indices(robot)
    home = robot.home[indices]
    observations, goals, actions, lengths, failures = [], [], [], [], []
    for episode in range(episodes):
        robot.reset()
        controller = MotionController(robot)
        command = np.array([rng.uniform(-.06, .06), 0, rng.uniform(-.1, .1)])
        start = len(actions)
        goal = home.copy()
        for frame in range(round(seconds / .02)):
            if frame % 100 == 0:
                if wide:
                    goal = home + rng.uniform(-1, 1, 12) * np.tile([1.4, 1., .5, 1.5, 1.5, .4], 2)
                    goal[0], goal[6] = abs(goal[0]), -abs(goal[6])
                    goal[3], goal[9] = abs(goal[3]), -abs(goal[9])
                else:
                    goal = home + rng.uniform(-1, 1, 12) * np.tile([.7, 1., .4, .8, .3, .3], 2)
            obs = robot.observation(command)[0]
            state = controller.step(command, goal)
            observations.append(obs); goals.append(goal.copy()); actions.append(controller.reference.copy())
            if state['fallen'] or not state['finite'] or state['nonfoot_contacts']:
                failures.append(dict(episode=episode, state=state))
                break
        if failures and failures[-1]['episode'] == episode:
            # Keep the failed result as evidence, but do not imitate a failed episode.
            del observations[start:]; del goals[start:]; del actions[start:]
        else:
            lengths.append(len(actions) - start)
    np.savez_compressed(out, schema='gorino.sim-arm-demonstrations/1', source='simulated_robot',
                        observation=np.array(observations), goal=np.array(goals), action=np.array(actions),
                        lengths=lengths, arm_names=np.array([robot.names[i] for i in indices]), home=home,
                        physics_dt=.005, control_dt=.02)
    receipt = dict(attempted_episodes=episodes, retained_episodes=len(lengths), frames=len(actions),
                   excluded_failures=failures, reference_range='wide' if wide else 'small')
    Path(str(out) + '.json').write_text(json.dumps(receipt, indent=2))
    print(json.dumps({k: v for k, v in receipt.items() if k != 'excluded_failures'}), flush=True)


def train(dataset, out, steps=3000):
    torch.set_num_threads(2); torch.manual_seed(0)
    with np.load(dataset, allow_pickle=False) as d:
        if str(d['schema']) != 'gorino.sim-arm-demonstrations/1' or str(d['source']) != 'simulated_robot':
            raise ValueError('Expected physics-executed demonstrations')
        obs, goal, action, lengths = [d[k].copy() for k in ('observation', 'goal', 'action', 'lengths')]
        policy = ArmDiffusion(d['arm_names'].tolist(), d['home'])
    # Split by episode, with no train/validation windows crossing a reset.
    split = int(len(lengths) * .8)
    starts, ends, offset = [], [], 0
    for i, n in enumerate(lengths):
        (starts if i < split else ends).extend(range(offset, offset + n - 3))
        offset += n
    if not starts or not ends:
        raise ValueError('Need separate training and held-out episodes')
    indices = torch.tensor(starts)
    obs, goal, action = [torch.tensor(x, dtype=torch.float32) for x in (obs, goal, action)]
    policy.obs_mean = obs[indices].mean(0)
    policy.obs_scale = obs[indices].std(0).clamp_min(.1)
    optimizer = torch.optim.AdamW(policy.net.parameters(), lr=3e-4)
    for step in range(steps):
        ix = indices[torch.randint(len(indices), (128,))]
        targets = action[ix[:, None] + torch.arange(4)[None]]
        loss = policy.loss(obs[ix], goal[ix], targets)
        optimizer.zero_grad(); loss.backward(); optimizer.step()
        if step % 250 == 0:
            print(json.dumps(dict(step=step, denoising_mse=float(loss.detach()))), flush=True)
    policy.save(out)
    errors = []
    for i in ends[::max(1, len(ends) // 100)]:
        errors.extend((policy.sample(obs[i].numpy(), goal[i].numpy()) - action[i:i + 4].numpy()).flatten().tolist())
    receipt = dict(training_frames=len(starts), validation_frames=len(ends), optimizer_steps=steps,
                   held_out_target_rmse_rad=float(np.sqrt(np.mean(np.square(errors)))),
                   meaning='Held-out action prediction; closed-loop stability must be evaluated separately')
    Path(str(out) + '.json').write_text(json.dumps(receipt, indent=2))
    print(json.dumps(receipt))


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest='command', required=True)
    c = sub.add_parser('collect'); c.add_argument('--assets', required=True); c.add_argument('--out', required=True)
    c.add_argument('--episodes', type=int, default=80)
    c.add_argument('--wide', action='store_true', help='Include raised/folded arm references and wider wrist rotation')
    t = sub.add_parser('train'); t.add_argument('--dataset', required=True); t.add_argument('--out', required=True)
    t.add_argument('--steps', type=int, default=3000)
    args = p.parse_args()
    if args.command == 'collect': collect(args.assets, args.out, episodes=args.episodes, wide=args.wide)
    else: train(args.dataset, args.out, args.steps)
