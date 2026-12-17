"""Motion tracking and support regressions for the resident simulation controller."""
import os
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'examples'))
pytest.importorskip('mujoco')
from gorino.locomotion import Drive, LIMITS, settled


def test_integrates_body_arc_across_yaw_wrap():
    drive = Drive([0, 0, np.pi], [.1, 0, .4])
    end = drive.reference(2.)
    assert end[:2] == pytest.approx([-.25*np.sin(.8), -.25*(1-np.cos(.8))])
    end[2] -= 2*np.pi
    assert drive.result(end, 2.)['reached']


@pytest.mark.parametrize('twist', [(-.12,0,0), (0,.03,0), (0,0,.4)])
def test_stalled_drive_is_incomplete_and_corrections_stay_bounded(twist):
    drive = Drive([0,0,0], twist)
    assert not drive.result(np.zeros(3), 2.)['reached']
    for k in range(100):
        assert np.all(abs(drive.command(np.array([1.,-1.,3.]), .02*k)) <= LIMITS)


def test_quiet_without_support_is_not_a_stop():
    assert not settled(dict(finite=True, fallen=False, contacts=[], nonfoot_contacts=[]))


@pytest.fixture(scope='module')
def robot():
    assets = os.environ.get('GORINO_TEST_ASSETS')
    if not assets:
        pytest.skip('Set GORINO_TEST_ASSETS to the M3.2 assets')
    pytest.importorskip('onnxruntime')
    pytest.importorskip('torch')
    from gorino.physics import PhysicsRobot
    r = PhysicsRobot(assets, head=True)
    yield r
    r.close()


@pytest.mark.parametrize('index', [*range(10), 116])
def test_course(robot, index):
    from gorino.courses import course, run
    row = run(robot, course(index, 916 if index == 116 else 42))
    assert row['passed'], row
    assert len(row['segments']) == len(row['route'])


def test_fixed_arm_reverse_negative_control(robot):
    from gorino.courses import course, run
    row = run(robot, course(1, 42), baseline=True)
    assert not row['passed']
    assert row['segments'][0]['position_error_m'] > .1


def test_alternating_side_steps_from_walking_stance(robot):
    from gorino.courses import course, run
    case = course(0, 42)
    case['route'] += [(0, -.03, 0, 100), (0, .03, 0, 100)] * 2
    row = run(robot, case)
    assert row['passed'], row
    assert len(row['segments']) == 5


@pytest.mark.parametrize('seed', [0, 5])
def test_diffusion_to_lateral_transfer(robot, seed):
    """Different inter-action delays leave different foot loads after the wave."""
    checkpoint = os.environ.get('GORINO_TEST_CHECKPOINT')
    if not checkpoint:
        pytest.skip('Set GORINO_TEST_CHECKPOINT to the trained arm residual checkpoint')
    from gorino.motion import MotionController
    from gorino.locomotion import pose, measured_state, STOP_TICKS
    robot.reset()
    controller = MotionController(robot, checkpoint, seed=seed)
    rng = np.random.default_rng(seed)
    for _ in range(int(rng.integers(25, 65))):
        controller.step()
    for vx in [-.1, .1]:
        drive = Drive(pose(robot), [vx, 0, 0])
        for i in range(100):
            controller.walk(drive.command(pose(robot), i*.02))
        for _ in range(int(rng.integers(48, 77))):
            controller.walk(np.zeros(3))
    names = [robot.names[i] for i in controller.indices]
    for i in range(210+int(rng.integers(0, 48))):
        goal = robot.home[controller.indices].copy()
        envelope = np.sin(np.pi*min(i/150, 1))**2
        for joint, value in [('shoulder_pitch', 1.2), ('shoulder_roll', .3),
                             ('elbow_pitch', .8*(.6+.4*np.sin(i*.1)))]:
            goal[names.index('right_'+joint+'_joint')] += value*envelope
        controller.step(goal=goal)
    drive = Drive(pose(robot), [0, -.03, 0])
    for i in range(100):
        controller.walk(drive.command(pose(robot), i*.02))
    quiet = 0
    for _ in range(75):
        state = measured_state(robot, controller.walk(np.zeros(3)))
        quiet = quiet+1 if settled(state) else 0
        if quiet >= STOP_TICKS:
            break
    assert quiet >= STOP_TICKS
    assert all(s['finite'] and not s['fallen'] and not s['nonfoot_contacts'] for s in robot.history)
    assert drive.result(pose(robot), 2.)['reached']
