"""M3 bridge and experimental Gorino tracks; no hardware or network."""
import importlib.util
import json
import os
from pathlib import Path
import sys
import threading
from types import SimpleNamespace

import pytest

EXAMPLES = Path(__file__).resolve().parents[1] / 'examples'
sys.path.insert(0, str(EXAMPLES))
spec = importlib.util.spec_from_file_location('m3_example', EXAMPLES / 'mimicverse_m3.py')
m3 = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m3)


def base():
    b = m3.M3Base.__new__(m3.M3Base)
    b.sent_keys = []
    b.k = SimpleNamespace(send=b.sent_keys.append)
    b.mode = 'walk'
    return b


def test_posture_timeout_does_not_claim_success(monkeypatch):
    b = base()
    monkeypatch.setattr(m3, '_loco_size', lambda: 0)
    with pytest.raises(RuntimeError, match='No controller confirmation'):
        b._mode_key('g', 'gorilla', threading.Event(), 0)
    assert b.mode is None and b.sent_keys == ['xg', 'x']


def test_posture_needs_new_controller_confirmation(monkeypatch):
    b = base()
    monkeypatch.setattr(m3, '_loco_size', lambda: 100)
    monkeypatch.setattr(m3, '_loco_tail', lambda pos: ('Locomotion: gorilla\nready', 140))
    monkeypatch.setattr(m3, '_controller_running', lambda: True)
    b._mode_key('g', 'gorilla', threading.Event(), 1)
    assert b.mode == 'gorilla' and b.sent_keys[-1] == 'x'


def test_cancel_before_posture_emits_no_mode_key():
    b, stop = base(), threading.Event()
    stop.set()
    with pytest.raises(m3.BodyJobError) as error:
        b.prompt_action('stand', stop)
    assert error.value.code == 'stopped' and b.sent_keys == []


def test_cancel_during_posture_does_not_publish_mode(monkeypatch):
    b = base()
    monkeypatch.setattr(m3, '_loco_size', lambda: 0)
    stop = SimpleNamespace(is_set=lambda: False, wait=lambda timeout: True)
    with pytest.raises(m3.BodyJobError):
        b._mode_key('g', 'gorilla', stop, 1)
    assert b.mode is None and b.sent_keys[-1] == 'x'


def test_stale_m3_camera_is_not_reused(monkeypatch):
    camera = m3.Camera.__new__(m3.Camera)
    camera.lock, camera.jpeg, camera.at = threading.Lock(), b'jpeg', 1.
    monkeypatch.setattr(m3.time, 'monotonic', lambda: 1.2)
    assert camera.get() == b'jpeg'
    monkeypatch.setattr(m3.time, 'monotonic', lambda: 2.)
    assert camera.get() is None


@pytest.mark.parametrize('prompt,expected', [('stand', True), ('please crouch', True), ('get up', True),
                                          ('stand then walk across the room', False), ('look at that', False)])
def test_local_prompt_routing_is_bounded(prompt, expected):
    assert base().supports_prompt(prompt) is expected


def test_body_local_action_without_a_hosted_key(monkeypatch):
    from roborun_sdk.body.server import BodyRobot
    from roborun_sdk.body import profiles
    monkeypatch.setattr(profiles, 'load', lambda _: {'robot': {'kind': 'humanoid'}})
    b = SimpleNamespace(supports_prompt=lambda p: p == 'stand', prompt_action=lambda p, stop: 'Standing', stop=lambda: None)
    r = BodyRobot('fake', b, None, jobs=None)
    status, rec = r.move('stand')
    assert status == 202
    for _ in range(100):
        if r.current is None:
            break
        threading.Event().wait(.001)
    assert r.moves[rec['id']]['status'] == 'done'
    assert r.move('walk to table')[0] == 503


def test_cancelled_local_action_cannot_finish_done(monkeypatch):
    from roborun_sdk.body.server import BodyRobot
    from roborun_sdk.body import profiles
    monkeypatch.setattr(profiles, 'load', lambda _: {'robot': {'kind': 'humanoid'}})
    def action(prompt, stop):
        stop.set()
        return 'Standing'
    b = SimpleNamespace(prompt_action=action, stop=lambda: None)
    r = BodyRobot('fake', b, None, jobs=None)
    rec = {'prompt': 'stand', 'id': 'fake'}
    r._run(rec, threading.Event())
    assert rec['status'] == 'stopped'


def test_estimated_base_does_not_confirm_measured_stop(monkeypatch):
    from roborun_sdk.body.server import BodyRobot
    from roborun_sdk.body import profiles
    monkeypatch.setattr(profiles, 'load', lambda _: {'robot': {'kind': 'humanoid'}})
    r = BodyRobot('fake', SimpleNamespace(state=lambda: {'vx': 0., 'vyaw': 0., 'estimated': True}), None)
    _, result = r.stop_status()
    assert result['state'] == 'unknown' and result['confirmed'] is False


@pytest.fixture
def robot():
    pytest.importorskip('mujoco')
    from gorino.model import GorinoModel
    path = os.environ.get('GORINO_TEST_MJCF')
    if not path:
        pytest.skip('Set GORINO_TEST_MJCF to the checksum-verified M3.2 model')
    return GorinoModel(path)


def test_actual_model_joint_order_and_validation(robot):
    import numpy as np
    assert len(robot.names) == 26 and robot.names[0] == 'right_shoulder_pitch_joint'
    for q in ([0.] * 25, [float('nan')] * 26):
        with pytest.raises(ValueError):
            robot.set(q)
    robot.set(np.ones(26) * 100)
    assert np.all(robot.q <= robot.limits[:, 1])


def test_ik_recovers_reachable_wrist_motion(robot):
    import numpy as np
    q = robot.q
    q[robot.names.index('left_shoulder_roll_joint')] = -.4
    q[robot.names.index('left_elbow_pitch_joint')] = .4
    robot.set(q)
    target = {n: robot.point(n) for n in ('left_elbow_link', 'left_wrist_roll_link')}
    robot.set(np.zeros(26))
    initial = sum(np.linalg.norm(robot.point(n) - p) for n, p in target.items())
    _, residual = robot.solve(target, iterations=100)
    assert residual < initial / 5 and residual < .003


def test_retarget_dropout_rate_and_clock(robot):
    import numpy as np
    from gorino.demo import pose
    from gorino.retarget import Retargeter
    r = Retargeter(robot)
    a = r.update(pose(1), 1.)
    assert a['valid'] and max(abs(v) for v in a['q_rad']) <= .050001
    before = robot.q
    assert not r.update({}, 1.03)['valid']
    assert np.array_equal(before, robot.q)
    assert not r.update(pose(), 1.)['valid']
    p = pose(); p['left_wrist'][3] = .1
    assert not r.update(p, 1.04)['valid']
    r.update(pose(1), 10.)
    assert np.max(np.abs(robot.q - before)) <= .075001


def test_torso_normalization_is_rigid_transform_invariant():
    import numpy as np
    from gorino.demo import pose
    from gorino.retarget import torso_frame
    p = {k: np.array(v[:3]) for k, v in pose(1).items()}
    R = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1.]])
    changed = {k: R @ (v * 2) + [3, 4, 5] for k, v in p.items()}
    old_direction = torso_frame(p).T @ (p['left_wrist'] - p['left_shoulder'])
    new_direction = torso_frame(changed).T @ (changed['left_wrist'] - changed['left_shoulder']) / 2
    assert np.allclose(old_direction, new_direction)


class FakeRobot:
    def __init__(self):
        self.moved, self.stopped = [], 0
    def status(self):
        return {'simulated': True}
    def body_run(self, **kw):
        self.moved.append(kw)
        return {'status': 'done', 'verified': False}
    def stop(self):
        self.stopped += 1
        return {'stopped': True}


def test_agent_preview_cannot_actuate_and_arguments_are_enforced():
    from gorino.agent import dispatch
    r = FakeRobot()
    assert dispatch(r, 'move', {'prompt': 'stand', 'duration_s': 4}, execute=False, timeout=30)['status'] == 'preview'
    assert r.moved == []
    with pytest.raises(ValueError):
        dispatch(r, 'move', {'prompt': 'stand', 'duration_s': True}, execute=True, timeout=30)
    with pytest.raises(ValueError):
        dispatch(r, 'shell', {}, execute=True, timeout=30)
    dispatch(r, 'stop', {}, execute=False, timeout=30)
    assert r.stopped == 1


def test_agent_stops_on_tool_budget_exhaustion():
    from gorino.agent import run
    call = SimpleNamespace(type='function_call', name='move', arguments=json.dumps({'prompt': 'stand', 'duration_s': 4}), call_id='1')
    response = SimpleNamespace(status='completed', output=[call], output_text='')
    client = SimpleNamespace(responses=SimpleNamespace(create=lambda **kw: response))
    robot = FakeRobot()
    with pytest.raises(TimeoutError):
        run(client, robot, 'stand', model='test', execute=True, max_calls=1)
    assert len(robot.moved) == 1 and robot.stopped == 1


def test_visual_diffusion_gradient_sample_and_checkpoint(robot, tmp_path):
    torch = pytest.importorskip('torch')
    import numpy as np
    from gorino.diffusion import DiffusionPolicy
    torch.set_num_threads(2); torch.manual_seed(1)
    policy = DiffusionPolicy(robot.names, robot.limits, ['wave'], horizon=4, steps=8)
    state, image = torch.zeros(2, 26), torch.rand(2, 3, 64, 64)
    loss = policy.loss(state, image, torch.zeros(2, dtype=torch.long), torch.zeros(2, 4, 26))
    loss.backward()
    assert torch.isfinite(loss) and policy.model.vision[0].weight.grad.abs().sum() > 0
    path = tmp_path / 'model.pt'; policy.save(path)
    loaded = DiffusionPolicy.load(path, robot)
    targets = loaded.sample(np.zeros(26), np.zeros((3, 64, 64)), 'wave')
    assert targets.shape == (4, 26) and np.isfinite(targets).all()
    assert np.all(targets >= robot.limits[:, 0] - 1e-6) and np.all(targets <= robot.limits[:, 1] + 1e-6)
    with pytest.raises(ValueError, match='Untrained skill'):
        loaded.sample(np.zeros(26), np.zeros((3, 64, 64)), 'walk')


def test_diffusion_refuses_human_preview_as_robot_data(robot, tmp_path):
    pytest.importorskip('torch')
    import numpy as np
    from gorino.diffusion import load_episode
    path = tmp_path / 'human.npz'
    np.savez(path, source='human_retarget_preview')
    with pytest.raises(ValueError, match='not robot demonstration data'):
        load_episode(path, robot, 4)


def test_diffusion_training_input_requires_order_and_cadence(robot, tmp_path):
    pytest.importorskip('torch')
    import numpy as np
    from gorino.diffusion import load_episode
    path = tmp_path / 'episode.npz'
    episode = dict(source='simulated_robot', joint_names=np.array(robot.names), skill='wave',
                   state=np.zeros((4, 26)), action=np.zeros((4, 26)), rgb=np.zeros((4, 64, 64, 3), np.uint8),
                   timestamp=np.arange(4) / 30)
    np.savez(path, **episode)
    assert load_episode(path, robot, 4)[0] == 'wave'
    episode['joint_names'] = episode['joint_names'][::-1]
    np.savez(path, **episode)
    with pytest.raises(ValueError, match='joint names/order'):
        load_episode(path, robot, 4)
    episode['joint_names'] = np.array(robot.names)
    episode['timestamp'] = np.array([0, .1, .2, .1])
    np.savez(path, **episode)
    with pytest.raises(ValueError, match='fixed rate'):
        load_episode(path, robot, 4)


def test_incomplete_vlm_response_cannot_execute():
    from gorino.agent import run
    response = SimpleNamespace(status='incomplete', output=[], output_text='')
    client = SimpleNamespace(responses=SimpleNamespace(create=lambda **kw: response))
    robot = FakeRobot()
    with pytest.raises(RuntimeError, match='incomplete'):
        run(client, robot, 'stand', model='test', execute=True)
    assert robot.moved == [] and robot.stopped == 1


def test_face_filter_does_not_require_opencv_private_logging(monkeypatch):
    pytest.importorskip('numpy')
    from roborun_sdk import camera_privacy
    sentinel = object()
    fake_cv2 = SimpleNamespace(FaceDetectorYN=SimpleNamespace(create=lambda *args: sentinel))
    monkeypatch.setitem(sys.modules, 'cv2', fake_cv2)
    assert camera_privacy.FaceBlur().detector is sentinel


def test_wrist_orientation_ik_uses_world_jacobian_frame(robot):
    import mujoco
    import numpy as np
    body = robot.body('left_wrist_roll_link')
    q = robot.q
    q[robot.names.index('waist_pitch_joint')] = .4
    robot.set(q)
    start = robot.q
    target = robot.point('left_wrist_roll_link')
    q[robot.names.index('left_wrist_roll_joint')] += .2
    robot.set(q)
    desired_matrix = robot.data.xmat[body].copy().reshape(3, 3)
    robot.set(start)
    def error():
        desired, current, difference = np.zeros(4), np.zeros(4), np.zeros(3)
        mujoco.mju_mat2Quat(desired, desired_matrix.reshape(9))
        mujoco.mju_mat2Quat(current, robot.data.xmat[body])
        mujoco.mju_subQuat(difference, desired, current)
        return np.linalg.norm(difference)
    before = error()
    robot.solve({'left_wrist_roll_link': target}, orientations={'left_wrist_roll_link': desired_matrix})
    assert error() < before * .5
    assert np.linalg.norm(robot.point('left_wrist_roll_link') - target) < .005
