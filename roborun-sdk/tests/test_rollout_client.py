import io
import json
import time
import unittest
from unittest.mock import patch

from roborun_sdk import cli
from roborun_sdk.client import Robot, RobotError

ID = "b" * 32
D = "a" * 64
APPROVED = dict(plan=dict(id=ID, trajectory_digest=D), task=dict(id=ID, plan_id=ID))


class Client(unittest.TestCase):
    def setUp(self):
        self.robot = Robot()
        self.addCleanup(self.robot.close)
        self.enterContext(
            patch.object(self.robot, "_session", return_value="synthetic")
        )
        self.http = self.enterContext(
            patch(
                "urllib.request.OpenerDirector.open",
                side_effect=lambda *a, **k: io.BytesIO(b"{}"),
            )
        )

    def test_routes(self):
        self.http.side_effect = [io.BytesIO(json.dumps(x).encode()) for x in [
            dict(id=ID, status="queued"), dict(plan=dict(rollout_id=ID, version="roborun.plan/1")),
            APPROVED, dict(seq=0, status="running"), dict(schema="roborun.diff/1", rollout_id=ID,
            samples=[], references=[], metrics={}, outcome="unverified"), {}]]
        self.robot.rollout(ID, request_id="render")
        self.robot.review_rollout(ID)
        self.robot.execute_plan(ID, trajectory_digest=D)
        self.robot.heartbeat(ID, 0)
        self.robot.rollout_diff(ID)
        self.robot.cancel_plan(ID)
        req = [c.args[0] for c in self.http.call_args_list]
        self.assertTrue(all(r.get_header("X-roborun-session") for r in req))
        self.assertEqual(req[0].get_header("Idempotency-key"), "render")
        self.assertEqual(json.loads(req[1].data), dict(rollout_id=ID, execute=False))
        self.assertEqual(
            json.loads(req[2].data), dict(trajectory_digest=D, approve=True)
        )
        self.assertEqual(req[3].selector, f"/v1/tasks/{ID}/heartbeat")
        self.assertEqual(req[4].selector, f"/v1/rollouts/{ID}/diff")
        self.assertEqual(json.loads(req[5].data), {})

    def test_local(self):
        r = Robot("https://example.org")
        for method, args in [
            (r.rollout, (ID,)),
            (r.rollout_diff, (ID,)),
            (r.heartbeat, (ID, 1)),
        ]:
            with self.assertRaises(RobotError):
                method(*args)
        self.http.assert_not_called()

    def test_scoped(self):
        with patch.object(
            self.robot,
            "heartbeat",
            side_effect=[dict(status="running"), dict(status="done")],
        ) as beat:
            with self.robot.supervise(ID):
                time.sleep(0.2)
            self.assertEqual([c.args[1] for c in beat.call_args_list], [0, 1])
            self.assertFalse(self.robot._contexts)

    def test_exit(self):
        with patch.object(
            self.robot, "heartbeat", return_value=dict(status="running")
        ) as beat:
            with self.robot.supervise(ID):
                self.robot.close()
                time.sleep(0.12)
            beat.assert_called_once()

    def test_adapter(self):
        r = self.robot
        self.http.side_effect = [io.BytesIO(json.dumps(APPROVED).encode())]
        r.invoke_tool(
            "execute_plan", dict(plan_id=ID, approve=True, trajectory_digest=D)
        )
        self.assertEqual(
            json.loads(self.http.call_args.args[0].data),
            dict(approve=True, trajectory_digest=D),
        )
        for name, args in [
            ("review_rollout", dict(rollout_id=ID, execute=True)),
            ("execute_plan", dict(plan_id=ID, approve=1, trajectory_digest=D)),
            ("heartbeat", dict(task_id=ID, seq=True)),
            ("call", {}),
        ]:
            with self.assertRaises(ValueError):
                r.invoke_tool(name, args)
        self.http.assert_called_once()

    def test_cli(self):
        for op, method in [
            ("create", "rollout"),
            ("review", "review_rollout"),
            ("diff", "rollout_diff"),
        ]:
            with (
                patch.object(Robot, method, return_value={}) as call,
                patch("builtins.print"),
            ):
                self.assertEqual(cli.main(["rollout", op, ID]), 0)
                call.assert_called_once_with(ID)

    def test_bad_response(self):
        for raw in (b"[]", b"{", b'{"a":NaN}', b'{"outcome":"verified"}'):
            self.http.side_effect = lambda *a, **k: io.BytesIO(raw)
            with self.assertRaises(RobotError):
                self.robot.rollout_diff(ID)

    def test_response_bound(self):
        class Limited(io.BytesIO):
            def read(self, n=-1):
                if n < 0:
                    raise AssertionError("unbounded")
                return super().read(n)
        self.http.side_effect = lambda *a, **k: Limited(b" " * 100000 + b"{}")
        with self.assertRaises(RobotError):
            self.robot.heartbeat(ID, 0)

    def test_cli_error(self):
        with patch.object(Robot, "rollout_diff", side_effect=RobotError(422, "bad", "private")), patch("sys.stderr", new_callable=io.StringIO) as err:
            self.assertNotEqual(cli.main(["rollout", "diff", ID]), 0)
            self.assertNotIn("private", err.getvalue())

    def test_stop_rejects_empty_ack(self):
        with patch.object(self.robot, "_policy", return_value=None), patch.object(self.robot, "call", return_value={}):
            with self.assertRaises(RobotError):
                self.robot.stop()

    def test_short_stopped_recording(self):
        from roborun_sdk.policy.record import Recorder
        recorder = Recorder.__new__(Recorder)
        recorder.poses = []
        with self.assertRaisesRegex(ValueError, "too short"):
            recorder.episode(20)

    def test_wrong_approval_response(self):
        with self.assertRaises(RobotError):
            self.robot.execute_plan(ID, trajectory_digest=D)
        self.http.assert_called_once()
