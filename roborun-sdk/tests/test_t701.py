import io
import json
import unittest
from unittest.mock import patch
from urllib.error import HTTPError

from roborun_sdk.client import Robot, RobotError


class T701(unittest.TestCase):
    def setUp(self):
        self.robot = Robot()
        mock = patch('urllib.request.urlopen')
        self.http = mock.start()
        self.addCleanup(mock.stop)
        transport = patch("urllib.request.OpenerDirector.open", self.http)
        transport.start()
        self.addCleanup(transport.stop)
        self.robot._session = unittest.mock.Mock(return_value="synthetic")
        self.addCleanup(self.robot.close)

    def response(self, data):
        self.http.return_value = io.BytesIO(json.dumps(data).encode())

    def sent(self, path, body=None):
        request = self.http.call_args.args[0]
        self.assertEqual(request.full_url, self.robot.api + '/v1/' + path)
        self.assertEqual(request.method, 'GET' if body is None else 'POST')
        self.assertEqual(json.loads(request.data) if request.data else None, body)

    def test_plans(self):
        self.response({'plan': {'id': 'p'}})
        self.assertEqual(self.robot.plan('inspect')['plan']['id'], 'p')
        self.sent('plans', dict(prompt='inspect', consent=False, execute=False))
        self.response({'plan': {'id': 'q'}})
        self.robot.plan('inspect', provider='custom')
        self.sent('plans', dict(prompt='inspect', provider='custom', consent=False, execute=False))
        self.response({})
        self.robot.execute_plan('p')
        self.sent('plans/p/execute', {'approve': True})
        self.response({})
        self.robot.cancel_plan('p')
        self.sent('plans/p/cancel', {})

    def test_fault(self):
        self.http.side_effect = [io.BytesIO(b'{"instance":"i","manipulator":{"left":{"fault_id":"f"}}}'),
                                 io.BytesIO(b'{"ok":true}')]
        self.assertTrue(self.robot.clear_fault('left')['ok'])
        self.sent('faults/clear', dict(side='left', instance='i', expected_id='f'))

    def test_read_and_record(self):
        for read, path in [(self.robot.capabilities, 'capabilities'), (self.robot.telemetry, 'telemetry/latest'),
                           (lambda: self.robot.telemetry('history', seconds=5), 'telemetry/history?seconds=5'),
                           (self.robot.tasks, 'tasks?limit=30'), (lambda: self.robot.task('a'), 'tasks/a'),
                           (self.robot.dagger_status, 'dagger/status')]:
            self.response(dict(state='idle', policy_paused=True) if path == 'dagger/status' else {'tasks': []})
            read()
            self.sent(path)
        self.response(dict(state='review', policy_paused=True, session_id='a'*32, episode_id='b'*32))
        self.robot.dagger_transition('label', success=True)
        self.sent('dagger/transition', dict(action='label', success=True))
        self.http.return_value = io.BytesIO(b't,x')
        self.assertEqual(self.robot.export_telemetry(seconds=5), b't,x')
        self.sent('telemetry/export?format=csv&seconds=5')

    def test_stream(self):
        stream = self.http.return_value = io.BytesIO(b': heartbeat\n\nevent: telemetry\ndata: {"id":1}\n\n')
        samples = self.robot.stream_telemetry(timeout=4)
        self.assertEqual(next(samples), {'id': 1})
        self.sent('telemetry/stream')
        self.assertEqual(self.http.call_args.kwargs['timeout'], 4)
        samples.close()
        self.assertTrue(stream.closed)

    def test_older_server(self):
        self.http.side_effect = HTTPError('', 404, 'missing', {}, io.BytesIO(b'{}'))
        with self.assertRaises(RobotError) as error:
            self.robot.capabilities()
        self.assertEqual(error.exception.status, 404)

    def test_remote_denied_before_ipc(self):
        robot = Robot("https://example.org")
        with patch.object(robot, "_session") as session, self.assertRaises(RobotError):
            robot.execute_plan("p")
        session.assert_not_called()
        self.http.assert_not_called()

    def test_stop_transport_independent(self):
        self.response({})
        self.robot.call("POST", "/v1/stop", {})
        self.robot._session.assert_not_called()
