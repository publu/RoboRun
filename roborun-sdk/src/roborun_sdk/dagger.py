"""Revision-bound local teaching requests."""

import re


def checked(state):
    if not isinstance(state, dict):
        raise ValueError("Invalid teaching response")
    if "revision" not in state:
        if (state.get("state") not in ("idle", "observing", "rollout", "intervention", "review", "completed")
                or type(state.get("policy_paused")) is not bool
                or set(state) - {"state", "session_id", "episode_id", "policy_paused", "manifest", "job"}):
            raise ValueError("Invalid annotation response")
        for key in ("session_id", "episode_id"):
            if state.get(key) is None and state["state"] == "idle":
                continue
            if not isinstance(state.get(key), str) or not re.fullmatch("[0-9a-f]{32}", state[key]):
                raise ValueError("Invalid annotation identifier")
    else:
        keys = {
            "state",
            "session_id",
            "episode_id",
            "revision",
            "decision_id",
            "owner",
            "policy_paused",
            "rollout_id",
            "counters",
            "data_loss",
            "mode",
            "observation",
        }
        if set(state) - keys:
            raise ValueError("Unexpected teaching field")
        if (
            type(state["revision"]) is not int
            or state["revision"] < 1
            or state.get("state")
            not in (
                "observing",
                "proposal",
                "review",
                "running",
                "pausing",
                "expert",
                "verify",
                "aborted",
                "completed",
            )
            or state.get("owner") not in (None, "expert", "policy")
            or type(state.get("policy_paused")) is not bool
            or "decision_id" not in state
            or "owner" not in state
        ):
            raise ValueError("Invalid teaching state")
        for key in ("session_id", "episode_id", "decision_id", "rollout_id"):
            if key in ("decision_id", "rollout_id") and state.get(key) is None:
                continue
            if not isinstance(state.get(key), str) or not re.fullmatch(
                "[0-9a-f]{32}", state[key]
            ):
                raise ValueError("Invalid teaching identifier")
        stage = state["state"]
        owner = state["owner"]
        if (stage == "running" and owner is None
                or stage != "running" and owner != {"expert": "expert", "proposal": "policy"}.get(stage)
                or state["policy_paused"] != (stage not in ("proposal", "observing") and owner != "policy")
                or stage == "observing" and state["decision_id"] is not None
                or stage not in ("observing", "completed", "aborted") and state["decision_id"] is None
                or state.get("mode") not in ("shadow", "supervised")
                or type(state.get("data_loss", False)) is not bool):
            raise ValueError("Inconsistent teaching state")
        counters = state.get("counters", {})
        if not isinstance(counters, dict) or any(
            k not in ("count", "total_ms", "peak_ms", "last_ms", "latency_ms", "timeouts", "drops", "fallbacks")
            or type(v) not in ((int, float) if k.endswith("_ms") else (int,))
            or not 0 <= v < 2**53 for k, v in counters.items()
        ):
            raise ValueError("Invalid policy counters")
        if "observation" in state:
            obs = state["observation"]
            if (stage != "proposal" or not isinstance(obs, dict)
                    or set(obs) != {"side", "t", "q_rad", "gripper"}
                    or obs["side"] not in ("left", "right")
                    or type(obs["t"]) not in (float, int) or not 0 <= obs["t"] < 2**53
                    or type(obs["gripper"]) not in (float, int) or not 0 <= obs["gripper"] <= 1
                    or type(obs["q_rad"]) is not list or len(obs["q_rad"]) != 7
                    or any(type(v) not in (float, int) or not -10 <= v <= 10 for v in obs["q_rad"])):
                raise ValueError("Invalid teaching observation")
    return state


def transition(robot, action, params):
    if "hold_target" in params:
        from .dagger_export import vector
        vector([0] * 8 + list(params["hold_target"]))
    path = "/v1/dagger/transition"
    if action == "start":
        if "payload" in params:
            if set(params) != {"payload"} or type(params["payload"]) is not dict:
                raise ValueError("Invalid teaching start")
            params = dict(params["payload"])
            params.setdefault("mode", "shadow")
        if any(k in params for k in ("round_id", "mode", "recording_consent")):
            params.setdefault("mode", "shadow")
        result = checked(robot.call("POST", path, dict(action=action, **params)))
        if "mode" in params and (
            "revision" not in result or result["state"] != "observing" or result["mode"] != params["mode"]
        ):
            raise ValueError("Invalid start acknowledgement")
        return result
    if action == "label" and "success" in params:
        return checked(robot.call("POST", path, dict(action=action, **params)))
    state = robot.dagger_status()
    if "revision" not in state:
        if (
            action in ("submit", "proposal", "timeout", "drop", "release", "heartbeat")
            or "expected_revision" in params
        ):
            raise ValueError("No active teaching decision")
        reply = robot.call("POST", path, dict(action=action, **params))
        return reply if action in ("submit_job", "cancel_job", "job_status") else checked(reply)
    body = dict(
        action=action,
        session_id=state["session_id"],
        expected_revision=state["revision"],
        decision_id=state["decision_id"],
    )
    for key in ("session_id", "expected_revision", "decision_id"):
        if params.pop(key, body[key]) != body[key]:
            raise ValueError("Stale decision")
    if params:
        body["payload"] = params["payload"] if set(params) == {"payload"} else params
    result = checked(robot.call("POST", path, body))
    expected = {"proposal": "proposal", "submit": "review", "drop": "review", "timeout": "review",
                "takeover": "expert", "label": "expert", "heartbeat": "expert", "release": "review",
                "resume": "observing", "finish": "completed", "cancel": "aborted"}
    if (
        result.get("state") != expected.get(action)
        or result.get("mode") != state["mode"]
        or action == "proposal" and "observation" not in result
        or result.get("session_id") != body["session_id"]
        or result.get("episode_id") != state["episode_id"]
        or result.get("revision", 0) < state["revision"] + int(action != "heartbeat")
        or action not in ("proposal", "resume")
        and result.get("decision_id") != state["decision_id"]
    ):
        raise ValueError("Invalid transition acknowledgement")
    return result
