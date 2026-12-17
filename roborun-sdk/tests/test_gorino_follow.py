"""Camera association and stop behavior. No external inference or microphone."""
import os
from pathlib import Path
import sys
from threading import Event
import time

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'examples'))
pytest.importorskip('cv2')
pytest.importorskip('mujoco')
from gorino.visual_track import Candidate, VisualTrack, candidates

POSE = np.zeros(3)
BLUE = np.array([.15, .33, .52])
GREEN = np.array([.1, .65, .25])


def walker(x=1.1, y=0., color=BLUE, merged=False):
    return Candidate(np.array([x,y]), color, .5, .2, np.zeros((12,8,3), np.uint8), merged)


def start(verify=None):
    track = VisualTrack(walker(), .7, 0., verify)
    track.update([walker()], POSE, True)
    assert track.command[0] > 0
    return track


def test_brightness_change_preserves_reference():
    depth = np.zeros((240,320))
    depth[60:138,139:176] = 1.
    camera = np.array([0,0,.3])
    rotation = np.array([[0,0,-1],[-1,0,0],[0,1,0]])
    rgb = np.full((240,320,3), [40,80,128], dtype=np.uint8)
    a, = candidates(rgb,depth,camera,rotation)
    b, = candidates(rgb//2,depth,camera,rotation)
    np.testing.assert_allclose(a.color,b.color)
    assert candidates(rgb,np.zeros_like(depth),camera,rotation) == []


@pytest.mark.parametrize('scene', [[walker(),walker(y=.65)], [walker(merged=True)]])
def test_lookalikes_require_reselection(scene):
    track = start()
    track.update(scene,POSE,False)
    track.update([walker()],POSE,True)
    assert track.lost and not track.command.any()


@pytest.mark.parametrize('replacement', [walker(color=GREEN), walker(y=.6), None])
def test_nearby_different_clothing_then_replacement(replacement):
    track = start()
    track.update([walker(y=.32,color=GREEN),walker()],POSE,False)
    assert track.command[0] > 0 and track.distractors == 1
    for _ in range(track.max_missing):
        track.update([replacement] if replacement else [],POSE,True)
        assert not track.command.any()
    assert track.lost


def test_crossing_requires_clear_view_and_settled_robot():
    track = start()
    track.update([walker(.75,color=GREEN),walker()],POSE,False)
    assert not track.command.any()
    for _ in range(track.confirmations-1):
        track.update([walker()],POSE,True)
        assert not track.command.any()
    track.update([walker()],POSE,False)
    assert not track.command.any()
    track.update([walker()],POSE,True)
    assert track.command[0] > 0 and track.resumes == 1


@pytest.mark.parametrize('answer',[False, True, None])
def test_remote_check_is_a_veto_and_can_be_cancelled(answer):
    class Check:
        cancelled = False
        ready = False

        def done(self):
            return self.ready

        def result(self):
            return answer

        def cancel(self):
            self.cancelled = True

    check = Check()
    track = start(lambda before, after: check)
    for _ in range(9):
        track.update([],POSE,True)
    for _ in range(8):
        track.update([walker()],POSE,True)
        assert not track.command.any()
    assert track.status == 'verifying' and track.verifications == 1
    if answer is None:
        track.update([],POSE,True)
        assert track.status == 'holding' and not track.command.any()
    else:
        check.ready = True
        track.update([walker()],POSE,True)
        assert track.lost == (not answer)
        assert bool(track.command[0]) == answer
    assert check.cancelled


def test_expired_clothing_result_cannot_authorize_motion(monkeypatch):
    from gorino import app_server
    monkeypatch.setattr(app_server, 'infer', lambda *args: {'consistent': True})
    check = app_server.ClothingCheck(walker().crop,walker().crop,None)
    assert check.finished.wait(2) and check.result()
    check.deadline = time.monotonic()-1
    assert check.done() and not check.result()


def test_two_walkers_require_fresh_explicit_selection():
    pytest.importorskip('torch')
    from gorino.follow_trials import scene
    from gorino.runtime import Runtime
    assets = os.environ.get('GORINO_TEST_ASSETS')
    if not assets:
        pytest.skip('Set GORINO_TEST_ASSETS to the M3.2 assets')
    runtime = Runtime(assets,visual_fixture=scene('selected',0))
    try:
        args = dict(duration_s=1.,standoff_m=.7,observation_id=runtime.observe()['observation_id'])
        with pytest.raises(ValueError,match='Select one'):
            runtime.perform('follow',args)
        args['candidate_id'] = 0
        obs = runtime.observe()
        with pytest.raises(ValueError,match='stale'):
            runtime.perform('follow_selected',args)
        args['observation_id'] = obs['observation_id']
        result = runtime.perform('follow_selected',args,Event())
        assert result['status']=='done' and result['settled']
        assert result['tracking_samples'] == result['distractor_samples'] == 10
    finally:
        runtime.close()


def test_halt_during_pending_clothing_check():
    pytest.importorskip('torch')
    from concurrent.futures import Future, ThreadPoolExecutor
    from gorino.pedestrian import pedestrian
    from gorino.runtime import Runtime
    assets = os.environ.get('GORINO_TEST_ASSETS')
    if not assets:
        pytest.skip('Set GORINO_TEST_ASSETS to the M3.2 assets')
    pending = Future()
    waiting = Event()

    def verify(before, after):
        waiting.set()
        return pending

    def fixture(scene,t):
        if not 1.1 <= t < 2.:
            pedestrian(scene,t)

    runtime = Runtime(assets, visual_fixture=fixture)
    runtime.verify_clothing = verify
    try:
        args = dict(duration_s=9.,standoff_m=.7,observation_id=runtime.observe()['observation_id'])
        with ThreadPoolExecutor(max_workers=1) as pool:
            action = pool.submit(runtime.perform,'follow',args)
            assert waiting.wait(7)
            assert runtime.perform('halt',{})['confirmed']
            result = action.result(timeout=2)
            assert pending.cancelled() and result['settled'] and result['status']=='stopped'
    finally:
        runtime.close()
