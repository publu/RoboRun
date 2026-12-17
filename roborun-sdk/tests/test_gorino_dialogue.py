"""Offline session regressions. No microphone, credentials or model calls."""
from pathlib import Path
import os
import sys
import time
from threading import Event, Timer

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'examples'))
pytest.importorskip('mujoco')
pytest.importorskip('torch')
from gorino.follow import Tracking, target_xy
from gorino.talk import Dialogue, transcribe
from gorino.app_server import AppServerPlanner


@pytest.mark.parametrize('missing', [None, np.array([np.nan, 0]), np.array([1.5, 0])])
def test_track_loss_latches_brake(missing):
    tracker = Tracking(.7)
    tracker.update(np.array([1., .1]), np.zeros(3))
    assert tracker.command[0] > 0
    tracker.update(missing, np.zeros(3))
    tracker.update(np.array([1., .1]), np.zeros(3))
    assert tracker.lost and not tracker.command.any()


def test_close_target_never_requests_forward_travel():
    tracker = Tracking(.8)
    tracker.update(np.array([.5, .05]), np.zeros(3))
    assert not tracker.command.any()


def test_empty_depth_and_multiple_targets_rejected():
    depth = np.zeros((240,320))
    camera = np.array([0,0,.3])
    rotation = np.array([[0,0,-1],[-1,0,0],[0,1,0]])
    assert target_xy(depth,camera,rotation) is None
    depth[20:155,30:60] = 1.
    assert target_xy(depth,camera,rotation) is not None
    depth[20:155,260:290] = 1.
    assert target_xy(depth,camera,rotation) is None


class Robot:
    def __init__(self, confirmed=True):
        self.confirmed = confirmed
        self.requests = []

    def start(self, text):
        self.requests.append(text)
        return dict(id=text)

    def call(self, method, path, args):
        self.requests.append(path)
        return dict(confirmed=True)

    def task(self, task_id):
        return dict(status='stopped', final_stop=dict(confirmed=self.confirmed))


def test_new_prompt_and_stop_preempt_without_planner():
    robot = Robot()
    dialogue = Dialogue(robot)
    dialogue.submit('walk')
    dialogue.submit('wave')
    dialogue.submit('Stop!')
    assert robot.requests == ['walk','/v1/stop','wave','/v1/stop']
    assert not dialogue.active


def test_do_not_replace_unconfirmed_action():
    robot = Robot(False)
    d = Dialogue(robot)
    d.submit('walk')
    with pytest.raises(RuntimeError):
        d.submit('wave')
    assert 'wave' not in robot.requests


def test_app_server_prompt_contains_context_and_image(monkeypatch):
    def infer(inputs, schema, instructions, *args):
        assert 'left' in inputs[0]['text']
        assert inputs[1]['url'] == 'data:image/jpeg;base64,abc'
        assert schema['properties']['action']['anyOf'][0]['properties']['name']['enum'] == ['gesture']
        return dict(action=dict(name='gesture', arguments=dict(side='right')))
    monkeypatch.setattr('gorino.app_server.infer', infer)
    observation = dict(jpeg_base64='abc')
    req = dict(prompt='other arm', recent=['left'], observation=observation, history=[],
               tools=[dict(name='gesture', parameters={}, description='wave')], remaining_s=5, turns_remaining=3)
    assert AppServerPlanner().next(req, Event(), time.monotonic()+5)['arguments']['side']=='right'
    assert 'jpeg_base64' in observation


def test_silence_does_not_submit_task(tmp_path, monkeypatch):
    import wave
    path = tmp_path/'silence.wav'
    with wave.open(str(path),'wb') as f:
        f.setparams((1, 2, 16000, 0, 'NONE',''))
        f.writeframes(bytes(32000))
    monkeypatch.setattr('gorino.talk.infer', lambda *args: dict(transcript=' '))
    with pytest.raises(ValueError, match='No clear speech'):
        transcribe(path, None, Event())


def test_follow_target_disappears_then_next_prompt_works():
    from gorino.pedestrian import pedestrian
    from gorino.runtime import Runtime
    assets = os.environ.get('GORINO_TEST_ASSETS')
    if not assets:
        pytest.skip('Set GORINO_TEST_ASSETS to the M3.2 assets')
    hidden = Event()
    def fixture(scene,t):
        if not hidden.is_set():
            pedestrian(scene,t)
    runtime = Runtime(assets, visual_fixture=fixture)
    try:
        obs = runtime.observe()
        timer = Timer(1., hidden.set)
        timer.start()
        result = runtime.perform('follow', dict(duration_s=8,standoff_m=.65,observation_id=obs['observation_id']))
        assert result['lost'] and result['status']=='failed' and result['settled']
        assert result['tracking_samples'] >= 2
        assert runtime.perform('halt',{})['confirmed']
        args = dict(left_forward=0.,right_forward=0.,left_outward=1.,right_outward=1.,
                    left_bend=0.,right_bend=0.,nod=.25,shake=0.,duration_s=3.)
        result = runtime.perform('express',args)
        assert result['status']=='done' and result['peak_absolute_head_rad'][0] > .18
        assert result['peak_arm_change_rad']['left_shoulder_roll_joint'] > .65
        assert len(runtime.timings) <= 250 and len(runtime.physics.history) <= 250
    finally:
        runtime.close()
