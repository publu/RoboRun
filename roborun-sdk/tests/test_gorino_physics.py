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


def test_head_tracks_bounded_reference_without_losing_support(robot):
    from gorino.physics import PhysicsRobot
    r = PhysicsRobot(os.environ['GORINO_TEST_ASSETS'], head=True)
    r.set_head([.25, -.2, .1])
    previous = r.head_reference.copy()
    for _ in range(150):
        state = r.step()
        assert np.max(np.abs(r.head_reference - previous)) <= .030001
        previous = r.head_reference.copy()
        assert not state['fallen'] and not state['nonfoot_contacts']
        assert np.max(np.abs(r.data.actuator_force[r.head_ctrl])) <= .180001
    assert state['head_q_rad'] == pytest.approx([.25, -.2, .1], abs=.035)
    r.close()


def test_contact_qp_bounds_wrenches_and_actuation(robot):
    pytest.importorskip('osqp')
    from gorino.stance import StanceTracker
    c = StanceTracker(robot, constrained=True)
    for _ in range(50):
        state = c.step(robot.home, .235)
        assert not state['fallen'] and not state['nonfoot_contacts']
        assert state['contact_qp']['status'] in ('solved', 'solved inaccurate')
        assert state['contact_qp']['residual'] < .005
        assert np.max(np.abs(robot.data.ctrl[robot.body_ctrl])) <= 1.720001
        for w, patch in zip(state['contact_qp']['contact_wrenches'], c.patches):
            fx, fy, fz, mx, my, mz = w
            xmin, xmax, ymin, ymax, z = patch
            assert fz >= -.005
            assert max(abs(fx), abs(fy)) <= .8 * fz + .005
            if fz > .1:
                assert xmin + .003 - .002 <= -(my-z*fx)/fz <= xmax-.003+.002
                assert ymin + .003 - .002 <= (mx+z*fy)/fz <= ymax-.003+.002
            assert abs(mz) <= .02 * fz + .005
    assert state['foot_drift_m'] < .002


def test_pixel_navigation_requires_current_ground_observation(robot):
    from gorino.sim_robot import SimulationRobot
    s = SimulationRobot(os.environ['GORINO_TEST_ASSETS'], head=True)
    with pytest.raises(ValueError, match='fresh look'):
        s.navigate_pixel(.5, .8, 1)
    s.frame()
    with pytest.raises(ValueError, match='walkable ground'):
        s.navigate_pixel(.5, 0, s.observation_id)
    observation = s.observation_id
    s.drive(0, 0, 0, .02)
    with pytest.raises(ValueError, match='fresh look'):
        s.navigate_pixel(.5, .8, observation)
    s.physics.close()


def test_step_unloads_lifts_and_lands_before_weight_transfer(robot):
    pytest.importorskip('osqp')
    from gorino.physics import PhysicsRobot
    from gorino.stepping import StepPlanner
    r = PhysicsRobot(os.environ['GORINO_TEST_ASSETS'], head=True)
    p = StepPlanner(r)
    list(p.settle())
    start = r.data.xpos[p.controller.feet[0]].copy()
    states = list(p.step('left'))
    assert p.steps[0]['swing_minimum_normal_force_n'] < .1
    assert p.steps[0]['landed_normal_force_n'] > .6
    assert max(s['feet_xyz_m'][0][2] for s in states) - start[2] > .018
    assert np.linalg.norm(np.array(p.steps[0]['actual_position_m']) - p.steps[0]['target_position_m']) < .005
    assert all(not s['fallen'] and not s['nonfoot_contacts'] for s in states)
    r.close()


def test_mimic_cli_rejects_absent_person_after_saving_receipt(robot, tmp_path):
    import json
    import subprocess
    source = tmp_path / 'empty-person.json'
    source.write_text(json.dumps([[[0, 0, 0]] * 33] * 2))
    out = tmp_path / 'run'
    result = subprocess.run([sys.executable, '-m', 'gorino.sim_mimic', '--assets',
                             os.environ['GORINO_TEST_ASSETS'], '--landmarks-clip', str(source),
                             '--out', str(out)], capture_output=True, text=True,
                            env=dict(os.environ, PYTHONPATH=str(Path(__file__).resolve().parents[1] / 'examples')))
    receipt = json.loads((out / 'receipt.json').read_text())
    assert result.returncode == 1, result.stderr
    assert receipt['valid_reference_ticks'] == 0
    assert receipt['finite'] and not receipt['fallen']


def test_resident_policy_advances_while_inference_waits_and_expires_images(robot):
    import threading
    import time
    from gorino.runtime import Runtime
    runtime = Runtime(os.environ['GORINO_TEST_ASSETS'], max_observation_age_s=.01)
    try:
        observation = runtime.observe()
        time.sleep(.08)
        assert runtime.snapshot['t'] - observation['simulation_time_s'] >= .04
        args = dict(x=.79,y=.79,observation_id=observation['observation_id'],duration_s=.02)
        with pytest.raises(ValueError,match='expired'):
            runtime.perform('navigate_pixel',args,threading.Event())
        assert runtime.perform('halt',{})['confirmed']
        assert not runtime.failure and not runtime.snapshot['fallen']
    finally:
        runtime.close()
