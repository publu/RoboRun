"""One decision per call. No dispatch, station lease or automatic refill."""

import queue
import threading
from .provider import ArmInfo, ArmState, Observation, Chunk, Needs, RunSpec


class Supervised:
    def __init__(self, robot, timeout=5):
        if not 0 < timeout <= 60:
            raise ValueError("Invalid policy deadline")
        self.robot, self.timeout = robot, timeout
        self.busy = threading.Lock()

    def run(self, runner):
        if runner._stopping.is_set() or not self.busy.acquire(False):
            raise ValueError("Policy unavailable")
        try:
            start = self.robot.dagger_transition("proposal")
            obs = start["observation"]
            side = obs["side"]
            arm = ArmState(
                tuple(obs["q_rad"]), obs["gripper"], tuple(obs["q_rad"]), obs["gripper"]
            )
            observation = Observation(obs["t"], {side: arm}, {}, runner.prompt)
        except Exception:
            self.busy.release()
            raise
        guard = dict(
            session_id=start["session_id"],
            expected_revision=start["revision"],
            decision_id=start["decision_id"],
        )
        result = queue.Queue(1)

        def infer():
            provider = runner.provider
            active = False
            try:
                info = ArmInfo(side, "unknown", None, 7, (), True, arm.q_rad)
                spec = RunSpec(
                    runner.prompt,
                    (info,),
                    (),
                    runner.model,
                    runner.options,
                    "local",
                    runner.paths.provider,
                )
                needs = provider.needs(spec)
                if (
                    not isinstance(needs, Needs)
                    or runner._stopping.is_set()
                    or needs.remote is not False
                    or needs.cameras
                    or tuple(needs.arms) != (side,)
                ):
                    raise ValueError
                active = True
                provider.start(spec)
                provider.observe(observation)
                result.put(provider.act(observation))
            except Exception:
                result.put(None)
            finally:
                if active:
                    for end in ("end_episode", "close"):
                        try:
                            getattr(provider, end)()
                        except Exception:
                            pass
                self.busy.release()

        threading.Thread(target=infer, daemon=True).start()
        try:
            chunk = result.get(timeout=self.timeout)
        except queue.Empty:
            return self.robot.dagger_transition("timeout", **guard)
        if runner._stopping.is_set():
            return self.robot.dagger_transition("drop", **guard)
        try:
            if (
                not isinstance(chunk, Chunk)
                or set(chunk.rows) != {side}
                or not 1 <= len(chunk.rows[side]) <= 64
            ):
                raise ValueError
            rows = [list(r) for r in chunk.rows[side]]
            if (
                type(chunk.hz) not in (float, int)
                or not 0.1 <= chunk.hz <= 20
                or len(rows) / chunk.hz > 15
                or any(
                    len(r) != 8
                    or not 0 <= r[-1] <= 1
                    or any(type(x) not in (float, int) or not -10 <= x <= 10 for x in r)
                    for r in rows
                )
            ):
                raise ValueError
        except (TypeError, ValueError, KeyError):
            return self.robot.dagger_transition("drop", **guard)
        return self.robot.dagger_transition(
            "submit", rows={side: rows}, hz=chunk.hz, **guard
        )
