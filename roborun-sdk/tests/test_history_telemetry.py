"""Tests for structured prompt + heating + positioning + camera telemetry tracking and local history query API."""
import json
import urllib.request

import pytest

from fake_policy_bits import own_home
from test_policy_runner import Rig

from roborun_sdk import history
from roborun_sdk.client import Robot
from roborun_sdk.local_proxy import LocalProxy
from roborun_sdk.policy import run as run_policy


@pytest.fixture
def home(tmp_path, monkeypatch):
    return own_home(tmp_path, monkeypatch)


@pytest.fixture
def rig(tmp_path, home):
    r = Rig(tmp_path, cameras=('top', 'left', 'right'))
    # Enable video recording so camera frames + joints.npz + telemetry.json are all written
    (r.runtime / 'config.json').write_text(json.dumps({
        'video_record': {'enabled': True, 'cameras': ['top', 'left', 'right']},
    }))
    yield r
    r.close()


def _http_json(url, headers=None):
    req = urllib.request.Request(url, headers=headers or {})
    with urllib.request.urlopen(req, timeout=5) as resp:
        return resp.status, json.loads(resp.read())


def _http_bytes(url, headers=None):
    req = urllib.request.Request(url, headers=headers or {})
    with urllib.request.urlopen(req, timeout=5) as resp:
        return resp.status, resp.headers.get('Content-Type'), resp.read()


def test_policy_run_tracks_prompt_heating_positioning_and_camera_recording(rig):
    # Inject motor temperatures on both simulated arms so heating telemetry is non-trivial
    rig.station.left.temps = [41.5, 44.0, 52.3, 47.1, 45.0, 42.2, 39.8]
    rig.station.right.temps = [40.0, 43.2, 48.9, 46.0, 44.5, 41.0, 38.5]

    result = run_policy('hold', prompt='inspect the tray', arms='both', seconds=1.2, **rig.kw())
    assert result.status == 'done', result

    # 1. Task record carries prompt + heating + positioning + camera recording metadata (outside sqlite)
    task_path = rig.runtime / 'log' / 'tasks' / f'{result.task_id}.json'
    rec = json.loads(task_path.read_text())
    assert rec['prompt'] == 'inspect the tray'
    assert rec['telemetry']['heating']['max_temp_c'] == pytest.approx(52.3, abs=0.2)
    assert rec['telemetry']['heating']['arms']['left']['peak_motor'] == 3
    assert rec['telemetry']['positioning']['arms']['left']['start_tool_mm'] is not None
    assert rec['telemetry']['cameras']['top'] >= 1

    # 2. Recording folder has browser-ready telemetry.json alongside joints.npz and camera .mjpg
    rec_dir = rig.runtime / 'log' / 'video-motion' / result.task_id / f'recording-{result.task_id}-01'
    telem = json.loads((rec_dir / 'telemetry.json').read_text())
    assert telem['schema'] == 'roborun-telemetry/1'
    assert telem['prompt'] == 'inspect the tray'
    assert len(telem['series']['t_s']) >= 2
    assert len(telem['series']['arms']['left']['temps_c']) == len(telem['series']['t_s'])
    assert telem['series']['arms']['left']['tool_mm'][0] is not None

    # 3. Direct history module + Robot.history() / task_telemetry() query it cleanly
    listed = history.list_history(rig.runtime, q='tray')
    assert len(listed['tasks']) == 1
    item = listed['tasks'][0]
    assert item['id'] == result.task_id
    assert item['heating']['max_temp_c'] == pytest.approx(52.3, abs=0.2)
    assert item['recording']['available'] is True and item['recording']['cameras']['top'] >= 1

    detail = history.task_detail(result.task_id, rig.runtime)
    assert detail['task']['prompt'] == 'inspect the tray'
    assert detail['telemetry']['summary']['heating']['max_temp_c'] == pytest.approx(52.3, abs=0.2)
    assert detail['recording']['frame_url'] == f'/v1/history/{result.task_id}/frames/{{camera}}/{{frame}}.jpg'

    jpeg = history.recording_frame(result.task_id, 'top', 0, rig.runtime)
    assert jpeg is not None and jpeg.startswith(b'\xff\xd8\xff')

    robot = Robot().with_policy('hold', runtime=rig.runtime)
    assert robot.history()['tasks'][0]['id'] == result.task_id
    assert robot.task_telemetry(result.task_id)['task']['prompt'] == 'inspect the tray'


def test_local_proxy_serves_history_telemetry_and_frames_for_app_and_viewer(rig):
    rig.station.left.temps = [45.0, 50.0, 72.5, 48.0, 46.0, 44.0, 40.0]
    res = run_policy('hold', prompt='pick up the mug', arms='left', seconds=1.0, **rig.kw())
    assert res.status == 'done'

    # Write a sample continuous hourly telemetry log too
    tlog = rig.runtime / 'log' / 'telemetry'
    tlog.mkdir(parents=True, exist_ok=True)
    import time as _t
    (tlog / '2026-11-27-14.jsonl').write_text(
        json.dumps({'ts': _t.time() - 30, 'arms': {'left': {'motor_temps_c': [42.0, 43.0, 55.0], 'positions_rad': [0.1] * 6}}}) + '\n'
    )

    # Start LocalProxy pointing at a dead backend port to prove history works directly from local files
    proxy = LocalProxy('127.0.0.1', 9, port=0, robot='testbot', runtime=rig.runtime).bind()
    import threading
    th = threading.Thread(target=proxy.server.serve_forever, daemon=True)
    th.start()
    base = f'http://127.0.0.1:{proxy.port}'
    try:
        # 1. /roborun/hello advertises history=True for app.roborun.app/history
        code, hello = _http_json(f'{base}/roborun/hello', headers={'Origin': 'https://app.roborun.app'})
        assert code == 200 and hello['history'] is True and hello['key'] == proxy.key

        # 2. app.roborun.app (/k/<key>/...) queries /v1/history, /v1/history/{id}, frames, /v1/telemetry/recent
        origin = {'Origin': 'https://app.roborun.app'}
        code, hlist = _http_json(f'{base}/k/{proxy.key}/v1/history?q=mug', headers=origin)
        assert code == 200 and len(hlist['tasks']) == 1
        assert hlist['tasks'][0]['heating']['state'] == 'warning'

        code, hdetail = _http_json(f'{base}/k/{proxy.key}/v1/history/{res.task_id}', headers=origin)
        assert code == 200 and hdetail['task']['prompt'] == 'pick up the mug'
        assert hdetail['telemetry']['summary']['heating']['max_temp_c'] == pytest.approx(72.5, abs=0.2)

        code, ctype, raw = _http_bytes(f'{base}/k/{proxy.key}/v1/history/{res.task_id}/frames/top/0.jpg', headers=origin)
        assert code == 200 and ctype == 'image/jpeg' and raw.startswith(b'\xff\xd8\xff')

        code, recent = _http_json(f'{base}/k/{proxy.key}/v1/telemetry/recent?hours=24', headers=origin)
        assert code == 200 and len(recent['samples']) == 1 and recent['samples'][0]['arms']['left']['max_temp_c'] == 55.0

        # 3. Built-in local viewer (/v/<view_key>/...) can read the exact same local history routes
        code, vlist = _http_json(f'{base}/v/{proxy.view_key}/v1/history')
        assert code == 200 and vlist['tasks'][0]['id'] == res.task_id

        code, vdetail = _http_json(f'{base}/v/{proxy.view_key}/v1/tasks/{res.task_id}/telemetry')
        assert code == 200 and vdetail['task']['id'] == res.task_id
    finally:
        proxy.stop()


def test_history_synthesizes_telemetry_when_only_joints_npz_exists(rig):
    rig.station.left.temps = [38.0, 40.0, 49.0, 41.0, 39.0, 37.0, 36.0]
    res = run_policy('hold', prompt='legacy npz run', arms='left', seconds=1.0, **rig.kw())
    assert res.status == 'done'
    rec_dir = rig.runtime / 'log' / 'video-motion' / res.task_id / f'recording-{res.task_id}-01'
    # Remove telemetry.json to verify fallback synthesis from joints.npz
    (rec_dir / 'telemetry.json').unlink()
    detail = history.task_detail(res.task_id, rig.runtime)
    assert detail['telemetry'] is not None
    assert detail['telemetry']['summary']['heating']['max_temp_c'] == pytest.approx(49.0, abs=0.2)
    assert len(detail['telemetry']['series']['t_s']) >= 2


def test_history_works_for_both_dreamlabs_and_real_roborun_runtime_layouts(rig, monkeypatch):
    """Both DreamLabs policy runs and ordinary Roborun/Manifest runtime tasks (with separate clip_id,
    7-DOF NaN-boundary joints.npz, and gzipped + telemetry-current continuous logs) appear in /v1/history."""
    import gzip
    import threading
    import numpy as np
    from fake_dreamlabs import FakeDreamLabs

    # 1. Run a DreamLabs policy task through the SDK using DreamLabs' real client against local FakeDreamLabs
    rig.station.left.temps = [44.0, 46.0, 58.5, 47.0, 45.0, 43.0, 41.0]
    rig.station.right.temps = [42.0, 44.0, 51.0, 45.0, 43.0, 41.0, 39.0]
    fake_dl = FakeDreamLabs()
    for k, v in fake_dl.env(rig.runtime.parent, 'dl_test_key_not_real_7f3a').items():
        monkeypatch.setenv(k, v)
    monkeypatch.delenv('DREAM_LOG_DIR', raising=False)
    dl_robot = Robot().with_policy('dreamlabs', runtime=rig.runtime)
    try:
        dl_res = run_policy('dreamlabs', prompt='fold the towel with dreamlabs', model='dreamlabs/dream-1-beta',
                            arms='both', seconds=1.0, consent=True, **rig.kw())
    finally:
        fake_dl.close()
    assert dl_res.status == 'done', dl_res

    # 2. Drop a realistic Roborun/Manifest runtime task + recording in the exact on-disk layout:
    #    - log/tasks/<task_id>.json with model="manifest/motion", no telemetry key
    #    - log/video-motion/<other_clip_id>/recording-<task_id>-01/
    #    - 57-col 7-DOF joints.npz with boundary row t=NaN + valid t_tap + arm_joints=[7,7]
    #    - real JPEG frame in top.mjpg + frames.jsonl
    rr_id = 'ec1756e49e1c4a79a1a8c68da0ec8fe5'
    clip_id = '99998888777766665555444433332222'
    (rig.runtime / 'log' / 'tasks' / f'{rr_id}.json').write_text(json.dumps({
        'id': rr_id,
        'prompt': 'pick up the box with roborun',
        'model': 'manifest/motion',
        'status': 'done',
        'created': 1700000000.0,
        'ended': 1700000010.0,
        'elapsed_s': 10.0,
    }))
    rr_dir = rig.runtime / 'log' / 'video-motion' / clip_id / f'recording-{rr_id}-01'
    rr_dir.mkdir(parents=True, exist_ok=True)
    # Copy a real JPEG frame from the DreamLabs recording so it's valid JPEG bytes
    dl_rec = rig.runtime / 'log' / 'video-motion' / dl_res.task_id / f'recording-{dl_res.task_id}-01'
    sample_jpg = history.recording_frame(dl_res.task_id, 'top', 0, rig.runtime)
    assert sample_jpg and sample_jpg.startswith(b'\xff\xd8\xff')
    (rr_dir / 'top.mjpg').write_bytes(sample_jpg)
    (rr_dir / 'frames.jsonl').write_text(json.dumps({'cam': 'top', 'k': 0, 'jpg': [0, len(sample_jpg)], 'acq': 100.0}) + '\n')
    (rr_dir / 'recording.json').write_text(json.dumps({'cameras': {'top': 1}, 'hz': 9.0}))

    cols = (
        ['t', 't_tap', 'source', 'arm', 'label']
        + [f'left_q{i}' for i in range(1, 8)] + [f'left_c{i}' for i in range(1, 8)]
        + ['left_jaw', 'left_jaw_cmd', 'left_effort', 'left_motor_effort']
        + [f'left_T{i}' for i in range(1, 9)]
        + [f'right_q{i}' for i in range(1, 8)] + [f'right_c{i}' for i in range(1, 8)]
        + ['right_jaw', 'right_jaw_cmd', 'right_effort', 'right_motor_effort']
        + [f'right_T{i}' for i in range(1, 9)]
    )
    rows = np.full((3, len(cols)), np.nan, dtype=np.float64)
    # Row 0: boundary row with t=NaN, valid t_tap (exact real Roborun runtime pattern)
    rows[0, 1] = 100.0
    rows[1, 0] = 100.5
    rows[1, 1] = 100.5
    rows[2, 0] = 101.0
    rows[2, 1] = 101.0
    idx = {c: i for i, c in enumerate(cols)}
    for r_i, val in enumerate((0.1, 0.2, 0.3)):
        for j in range(1, 8):
            rows[r_i, idx[f'left_q{j}']] = val * j
            rows[r_i, idx[f'left_c{j}']] = val * j + 0.01
            rows[r_i, idx[f'right_q{j}']] = -val * j
            rows[r_i, idx[f'right_c{j}']] = -val * j
        rows[r_i, idx['left_jaw']] = 0.8
        rows[r_i, idx['right_jaw']] = 0.7
        for m in range(1, 9):
            rows[r_i, idx[f'left_T{m}']] = 30.0 + m
            rows[r_i, idx[f'right_T{m}']] = 35.0 + m + r_i
    np.savez(rr_dir / 'joints.npz', rows=rows, columns=np.array(cols),
             arm_joints=np.array([7, 7]), arm_names=np.array(['left', 'right']))

    # 3. Drop real Roborun continuous telemetry: gzipped archive + telemetry-current with boolean arms + measured dict
    tlog = rig.runtime / 'log' / 'telemetry'
    tcur = rig.runtime / 'log' / 'telemetry-current'
    tlog.mkdir(parents=True, exist_ok=True)
    tcur.mkdir(parents=True, exist_ok=True)
    old_ts = 1700000000.0
    with gzip.open(tlog / '2026-11-20-10.jsonl.gz', 'wt', encoding='utf-8') as f:
        f.write(json.dumps({
            'ts': old_ts,
            'arms': {'left': True, 'right': True},
            'measured': {
                'left': {'positions_rad': [0.1] * 7, 'motor_temps_c': [31.0, 32.0, 44.0, 33.0, 31.0, 30.0, 29.0, 27.0], 'gripper': 0.9},
                'right': {'positions_rad': [0.2] * 7, 'motor_temps_c': [30.0, 31.0, 48.0, 34.0, 31.0, 30.0, 29.0, 27.0], 'gripper': 0.8},
            },
        }) + '\n')
    (tcur / '2026-11-20-11.jsonl').write_text(
        json.dumps({'ts': old_ts + 60, 'event': 'task_done', 'label': 'pick up the box'}) + '\n'
    )

    # 4. Query both through LocalProxy (exactly how app.roborun.app/history talks to the local robot)
    proxy = LocalProxy('127.0.0.1', 9, port=0, robot='dual-test', runtime=rig.runtime).bind()
    th = threading.Thread(target=proxy.server.serve_forever, daemon=True)
    th.start()
    base = f'http://127.0.0.1:{proxy.port}/k/{proxy.key}'
    origin = {'Origin': 'https://app.roborun.app'}
    try:
        # Unfiltered: both DreamLabs and Roborun tasks appear with heating + recordings
        code, both = _http_json(f'{base}/v1/history', headers=origin)
        assert code == 200
        by_id = {t['id']: t for t in both['tasks']}
        assert dl_res.task_id in by_id and rr_id in by_id
        assert by_id[dl_res.task_id]['provider'] == 'dreamlabs'
        assert by_id[dl_res.task_id]['heating']['max_temp_c'] == pytest.approx(58.5, abs=0.2)
        assert by_id[dl_res.task_id]['recording']['available'] is True
        assert by_id[rr_id]['provider'] == 'roborun'
        assert by_id[rr_id]['heating']['max_temp_c'] == pytest.approx(45.0, abs=0.2)
        assert by_id[rr_id]['recording']['available'] is True

        # Provider filters separate DreamLabs vs Roborun cleanly
        _, only_dl = _http_json(f'{base}/v1/history?provider=dreamlabs', headers=origin)
        assert [t['id'] for t in only_dl['tasks']] == [dl_res.task_id]
        _, only_rr = _http_json(f'{base}/v1/history?provider=roborun', headers=origin)
        assert [t['id'] for t in only_rr['tasks']] == [rr_id]

        # Detail + strict JSON + camera JPEG for BOTH runs
        for tid, expected_dof in ((dl_res.task_id, 6), (rr_id, 7)):
            code, det = _http_json(f'{base}/v1/history/{tid}', headers=origin)
            assert code == 200
            json.dumps(det, allow_nan=False)
            assert det['telemetry'] is not None
            assert len(det['telemetry']['series']['arms']['left']['q_rad'][0]) == expected_dof
            code, ctype, raw = _http_bytes(f'{base}/v1/history/{tid}/frames/top/0.jpg', headers=origin)
            assert code == 200 and ctype == 'image/jpeg' and raw.startswith(b'\xff\xd8\xff')

        # Continuous telemetry reads .jsonl.gz + telemetry-current + falls back to newest recorded window
        code, recent = _http_json(f'{base}/v1/telemetry/recent?hours=24', headers=origin)
        assert code == 200
        assert recent['window_note'] == 'showing newest recorded window'
        assert len(recent['samples']) == 1
        assert recent['samples'][0]['arms']['right']['max_temp_c'] == 48.0
        assert len(recent['events']) == 1 and recent['events'][0]['detail'] == 'pick up the box'
        assert dl_robot.history(provider='dreamlabs')['tasks'][0]['id'] == dl_res.task_id
    finally:
        proxy.stop()
