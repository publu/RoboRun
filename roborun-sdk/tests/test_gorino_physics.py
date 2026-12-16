"""Actual gravity/contact regressions. Assets are downloaded separately, never mocked."""
import os
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'examples'))


@pytest.fixture
def robot():
    pytest.importorskip('mujoco'); pytest.importorskip('onnxruntime')
    assets = os.environ.get('GORINO_TEST_ASSETS')
    if not assets:
        pytest.skip('Set GORINO_TEST_ASSETS to the checksum-pinned geometry/policy/poses')
    from gorino.physics import PhysicsRobot
    return PhysicsRobot(assets)


def test_walking_advances_free_base_with_loaded_foot_contacts(robot):
    for _ in range(400):
        state = robot.step((.06, 0, 0))
        assert state['finite'] and not state['fallen'] and not state['nonfoot_contacts']
    assert np.linalg.norm(state['xyz'][:2]) > .25
    assert any(s['contacts'] for s in robot.history)
    assert max(s['max_torque_nm'] for s in robot.history) <= 1.72 + 1e-8


def test_unpowered_model_falls_instead_of_replaying_a_pose(robot):
    for _ in range(100):
        state = robot.step(motors=False)
        if state['fallen']: break
    assert state['fallen'] and state['t'] < 2


def test_actor_angular_velocity_uses_link_frame_not_inertia_frame(robot):
    import mujoco
    robot.data.qvel[3:6] = [.2, -.1, .3]
    mujoco.mj_forward(robot.model, robot.data)
    assert robot.observation((0, 0, 0))[0, :3] == pytest.approx([.2, -.1, .3], abs=1e-6)


@pytest.mark.parametrize('target', [np.zeros(26), np.full(23, np.nan)])
def test_invalid_targets_cannot_advance_dynamics(robot, target):
    with pytest.raises(ValueError): robot.step(target=target)
    assert robot.data.time == 0


def test_stance_can_lower_body_without_pin_or_nonfoot_support(robot):
    from gorino.stance import StanceTracker
    controller = StanceTracker(robot)
    goal = robot.home.copy()
    for side, sign in [('right', 1), ('left', -1)]:
        for name, value in [('hip_pitch', .6), ('knee_pitch', 1.2), ('ankle_pitch', .6)]:
            goal[robot.names.index(side + '_' + name + '_joint')] = sign * value
    for _ in range(150):
        state = controller.step(goal, .215)
        assert state['finite'] and not state['fallen'] and not state['nonfoot_contacts']
    assert .20 < state['xyz'][2] < .235
    assert state['foot_drift_m'] < .01


def test_simulation_stop_requires_measured_settling(robot):
    from gorino.sim_robot import SimulationRobot
    sim = SimulationRobot(os.environ['GORINO_TEST_ASSETS'])
    result = sim.body_run('walk forward', duration_s=2)
    assert result['stop']['status'] == 'stopped'
    assert result['stop']['confirmed_in_simulation']
    assert result['stop']['base_speed_m_s'] < .02
    assert result['stop']['max_joint_speed_rad_s'] < .3
    with pytest.raises(ValueError): sim.body_run('invent an unimplemented skill')
