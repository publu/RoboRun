"""Tests for unified Robot provider switching and Dream Labs API compatibility upgrades."""
import json
import os
import time
from types import SimpleNamespace

import pytest

from fake_policy_bits import own_home
from test_policy_runner import HOME_Q, Rig

from roborun_sdk import cli
from roborun_sdk.client import Robot, RobotError
from roborun_sdk.policy import Chunk, Needs, Provider, dream_client as dl, dreamlabs_data as dd, runner as runner_mod
from roborun_sdk.policy import cli as policy_cli
from roborun_sdk.policy.provider import ArmInfo, RunSpec
from roborun_sdk.policy.station import Cameras


@pytest.fixture
def home(tmp_path, monkeypatch):
    return own_home(tmp_path, monkeypatch)


@pytest.fixture
def rig(tmp_path, home):
    r = Rig(tmp_path, cameras=('top', 'left', 'right'))
    yield r
    r.close()


# ---- Robot unified provider switching --------------------------------------------------------------------------------
def test_robot_with_policy_runs_shadows_starts_stops_and_switches_back(rig, monkeypatch):
    robot = Robot().with_policy('hold', seconds=1.2, **rig.kw())
    info = robot.check_policy()
    assert info['ok'] is True and info['provider'] == 'hold'

    # Normal run via Robot.run() returns a standard Task dict
    task = robot.run('hold steady', arm='left')
    assert task['status'] == 'done' and task['provider'] == 'hold' and task['mode'] == 'run'
    assert task['id'] and task['moves'] >= 1 and task['error'] is None

    # mode='preview' runs shadow mode without leasing or moving anything
    before_leases = len([e for e in rig.station.events if e[1] == 'lease_start'])
    preview = robot.run('hold steady', mode='preview', arm='left', seconds=0.6)
    after_leases = len([e for e in rig.station.events if e[1] == 'lease_start'])
    assert preview['status'] == 'done' and preview['mode'] == 'preview'
    assert after_leases == before_leases and isinstance(preview['summary'], dict)

    # Background start + stop_task works even without a backend server on :8120
    started = robot.start('hold long', arm='left', seconds=10.0)
    assert started['status'] == 'running' and started['id']
    time.sleep(0.2)
    stopped = robot.stop_task(started['id'])
    assert stopped['status'] in ('stopping', 'stopped')
    final = robot.wait(started['id'], timeout=5.0)
    assert final['status'] == 'stopped'

    # Switching back to the hosted API with provider='roborun' hits POST /v1/tasks
    calls = []
    monkeypatch.setattr(robot, 'call', lambda m, p, b=None: calls.append((m, p, b)) or {'id': 't1', 'status': 'done'})
    hosted = robot.start('pick up the cup', provider='roborun')
    assert hosted['id'] == 't1' and calls == [('POST', '/v1/tasks', {'prompt': 'pick up the cup', 'mode': 'run'})]


def test_robot_policy_refusals_and_non_loopback_raise_robot_error(rig):
    remote = Robot('http://192.0.2.1:8120')
    with pytest.raises(RobotError) as exc:
        remote.run('hold', provider='hold')
    assert exc.value.status == 400 and exc.value.code == 'invalid'

    robot = Robot().with_policy('no_such_provider', **rig.kw())
    with pytest.raises(RobotError) as exc2:
        robot.check_policy()
    assert exc2.value.status == 400 and exc2.value.code == 'policy_refused'


# ---- Dream Labs provider ergonomics & fixes (no dreamlabs_client required) --------------------------------------------
def _spec(model=None):
    arms = (
        ArmInfo(side='left', model='yam', semantics=None, joints=6, limits_rad=(), gripper=True, home_rad=tuple(HOME_Q), jaw_range=(0.0, 1.0)),
        ArmInfo(side='right', model='yam', semantics=None, joints=6, limits_rad=(), gripper=True, home_rad=tuple(HOME_Q), jaw_range=(0.0, 1.0)),
    )
    return RunSpec(prompt='fold', arms=arms, cameras=('top', 'left', 'right'), model=model, options={}, robot='r', log_dir='/tmp')


def test_dreamlabs_default_model_and_aliases(monkeypatch):
    monkeypatch.setattr(dl, 'installed', lambda: True)
    monkeypatch.setattr(dl, 'client_version', lambda: '1.1.7')
    monkeypatch.setenv('DREAM_API_KEY', 'dl_test_key')
    for raw in (None, '', 'dream-1', 'dream-1-beta', dl.BASE_MODEL):
        prov = dl.DreamLabsProvider()
        needs = prov.needs(_spec(raw))
        assert prov.model == dl.BASE_MODEL and needs.remote is True


def test_dreamlabs_restores_dream_log_dir_on_close(tmp_path, monkeypatch):
    monkeypatch.delenv('DREAM_LOG', raising=False)
    monkeypatch.delenv('DREAM_LOG_DIR', raising=False)
    prov = dl.DreamLabsProvider()
    prov.model = dl.BASE_MODEL
    prov.embodiment = {'state': {}, 'action': {}, 'video': {}}
    prov.robot = 'yam'

    class FakeClient:
        def policy(self, cfg):
            self.cfg = cfg

        def close(self):
            pass

    fake_mod = SimpleNamespace(__version__='1.1.7', DreamClient=FakeClient, DreamConfigError=ValueError)
    monkeypatch.setattr(dl, 'client_version', lambda: '1.1.7')
    monkeypatch.setattr('roborun_sdk._optional.require', lambda mod, extra: fake_mod)
    prov.start(RunSpec(prompt='p', arms=(), cameras=(), model=dl.BASE_MODEL, options={}, robot='r', log_dir=str(tmp_path)))
    assert os.environ.get('DREAM_LOG_DIR') == str(tmp_path / 'dream-log')
    prov.close()
    assert 'DREAM_LOG_DIR' not in os.environ


def test_dreamlabs_finetune_prefers_per_key_over_q_chunks():
    prov = dl.DreamLabsProvider()
    prov.model = 'dream-1-ft:abc-towels'
    prov.drive = ('left', 'right')
    prov.action_parts = {'left': ('left_arm', 'left_gripper'), 'right': ('right_arm', 'right_gripper')}
    prov.client = SimpleNamespace(last_timing={'serve_infer_ms': 10, 'gateway_ms': 25, 'network_ms': 15}, session_id='s1')

    # Deliberately swap q_l_chunk / q_r_chunk vs per_key: fine-tune must trust per_key!
    action = {
        'q_l_chunk': [[9.0] * 6 + [0.9]],
        'q_r_chunk': [[8.0] * 6 + [0.8]],
        'per_key': {
            'action.left_arm': [[0.1] * 6],
            'action.left_gripper': [0.2],
            'action.right_arm': [[0.3] * 6],
            'action.right_gripper': [0.4],
        },
    }
    chunk = prov._chunk(action)
    assert chunk.rows['left'] == [[0.1] * 6 + [0.2]]
    assert chunk.rows['right'] == [[0.3] * 6 + [0.4]]
    assert chunk.meta['gateway_ms'] == 25 and chunk.meta['network_ms'] == 15


# ---- Runner cold-session refresh & gateway_ms logging ----------------------------------------------------------------
class ColdOnceProvider(Provider):
    name = 'cold_once'

    def __init__(self):
        self.calls = 0

    def needs(self, spec):
        self.model = 'cold/v1'
        return Needs(arms=('left',), cameras={}, frame_hz=5.0, frame_size=None, remote=False, sends=(), version='cold 1')

    def act(self, obs):
        self.calls += 1
        if self.calls == 1:
            time.sleep(0.6)             # longer than the 0.5 s chunk span (15 rows at 30 Hz), under max_chunk_age (3 s)
        q = list(obs.arms['left'].commanded_rad) + [1.0]
        return Chunk({'left': [q] * 15}, hz=30.0, meta={'provider_ms': 11, 'gateway_ms': 22, 'network_ms': 33})


def test_runner_refreshes_expired_cold_first_chunk_and_logs_gateway_ms(rig):
    prov = ColdOnceProvider()
    res = runner_mod.PolicyRunner(prov, prompt='p', arms='left', seconds=1.0, **rig.kw()).run()
    assert res.status == 'done', res
    assert prov.calls >= 2
    assert res.summary['model'] == 'cold/v1'
    assert res.summary['discarded_late'] == 0
    assert res.summary['chunks_accepted'] >= 1
    assert not (res.summary.get('safety') or {}).get('refused')
    reqs = [json.loads(l) for l in (rig.runtime / 'log' / 'policy' / res.task_id / 'requests.jsonl').read_text().splitlines()]
    assert any(r.get('gateway_ms') == 22 and r.get('network_ms') == 33 for r in reqs)


# ---- Station extra_roles, CLI flags, jaw ranges, models/datasets commands -------------------------------------------
def test_cameras_roles_includes_streaming_extra_roles():
    cams = Cameras('/nonexistent.sock')
    cams._client = SimpleNamespace(status=lambda: {
        'available_roles': ['top'],
        'extra_roles': ['side_cam', 'offline_cam'],
        'cameras': {'top': {'state': 'streaming'}, 'side_cam': {'state': 'streaming'}, 'offline_cam': {'state': 'stopped'}},
    })
    assert cams.roles() == ['top', 'side_cam']


def test_policy_cli_sim_and_station_flags():
    a = SimpleNamespace(model=None, arms='both', option=[], sim=True, station=None, camera_socket=None)
    got = policy_cli._common(a)
    assert got['station_url'] == 'http://127.0.0.1:8191'
    assert got['camera_socket'].endswith('sim-camera.sock')

    b = SimpleNamespace(model='dream-1', arms=None, option=[], sim=False, station='http://127.0.0.1:8999',
                        camera_socket='/tmp/c.sock')
    got_b = policy_cli._common(b)
    assert got_b['station_url'] == 'http://127.0.0.1:8999' and got_b['camera_socket'] == '/tmp/c.sock'


def test_cli_help_lists_policy_and_dreamlabs(capsys):
    with pytest.raises(SystemExit):
        cli.main(['--help'])
    out = capsys.readouterr().out
    assert 'policy' in out and 'dream' in out


def test_jaw_range_knows_catalog_arms_and_still_refuses_unknown():
    assert dd._jaw_range('yam') == (0.0, 1.0)
    assert dd._jaw_range('yam_pro') == (0.0, 1.0)
    assert dd._jaw_range('so101') == (0.0, 1.0)
    assert dd._jaw_range('completely_unknown_arm') is None


def test_dreamlabs_models_sync_and_datasets_commands(home, monkeypatch):
    emb_cfg = {'state': {'left_arm': [0, 6], 'left_gripper': [6, 7]}, 'action': {'left_arm': [0, 6], 'left_gripper': [6, 7]},
               'video': {'overhead': 'observation.images.top'}}

    class FakeDreamClient:
        def get_models(self):
            return [
                {'id': dl.BASE_MODEL, 'embodiment': 'yam', 'cameras': ['overhead', 'wrist_l', 'wrist_r'], 'servable': True},
                {'id': 'dream-1-ft:sync-test', 'embodiment': 'me/roborun-abc', 'cameras': ['overhead'], 'servable': True,
                 'embodiment_config': None},
            ]

        def get_embodiments(self):
            return [SimpleNamespace(name='me/roborun-abc', embodiment_config=emb_cfg)]

        def get_datasets(self):
            return [SimpleNamespace(id='ds_123', name='me/towels', status='ready', episodes=12)]

    monkeypatch.setattr(dd, '_dream', lambda: SimpleNamespace(DreamClient=FakeDreamClient))
    said = []
    rows = dd.models(sync=True, say=said.append)
    assert len(rows) == 2
    assert 'dream-1-ft:sync-test' in dl.known_models()
    assert dl.known_models()['dream-1-ft:sync-test']['embodiment_config'] == emb_cfg

    ds_said = []
    ds_rows = dd.datasets(say=ds_said.append)
    assert len(ds_rows) == 1 and any('ds_123' in line for line in ds_said)


def test_robot_runs_dreamlabs_end_to_end_when_client_present(rig, home, monkeypatch):
    pytest.importorskip('dream')
    from fake_dreamlabs import FakeDreamLabs

    fake = FakeDreamLabs()
    for k, v in fake.env(home, 'dl_test_robot_key').items():
        monkeypatch.setenv(k, v)
    monkeypatch.delenv('DREAM_LOG_DIR', raising=False)
    try:
        robot = Robot().with_policy('dream', consent=True, seconds=1.5, **rig.kw())
        info = robot.check_policy()
        assert info['ok'] and info['model'] == dl.BASE_MODEL
        task = robot.run('fold the towel')
        assert task['status'] == 'done' and task['provider'] == 'dream'
        assert task['model'] == f'dream:{dl.BASE_MODEL}' and task['moves'] >= 1
    finally:
        fake.close()


def test_earlier_policy_identifiers_and_revocation(monkeypatch, capsys):
    import importlib
    from roborun_sdk.policy import consent, registry
    old = dl.NAMESPACE
    assert importlib.import_module("roborun_sdk.policy." + old) is dl
    assert registry.resolve(old) is registry.resolve("dream")
    with pytest.raises(SystemExit) as result:
        cli.main([old, "--help"])
    assert result.value.code == 0 and "export" in capsys.readouterr().out
    store = {old+":a": {}, "dream:a": {}, "dream:b": {}, "other:a": {}}
    monkeypatch.setattr(consent, "_load", lambda: store)
    monkeypatch.setattr(consent, "_save", lambda value: None)
    assert set(consent.revoke("dream:a")) == {old+":a", "dream:a"}
    assert consent.revoke(old) == ["dream:b"]
    assert store == {"other:a": {}}
