"""Explicit local operator surface. No remote, viewer, discovery or fallback writes."""
import json
import math
import os
import re
import socket
import struct
import threading
import time
import uuid
from http.client import HTTPConnection, HTTPException
from pathlib import Path

from .client import Robot, RobotError
from .dashboard_agent import save, schema
from .t701_station import Station, WORKSPACE, WORKSPACE_MAX_AGE_S, gate, scoped_interlocks, tactile_ready

ID = r"[0-9a-f]{32}"
SIDES = ("left", "right")
EMERGENCY = "STOP unconfirmed. Use the physical emergency stop immediately."
SUPERVISION_LEASE_S = .35


class HeartbeatRejected(RuntimeError):
    """Only a task heartbeat 404/409 can race native completion."""

    def __init__(self, status):
        super().__init__("Station declined the heartbeat")
        self.status = status


def operator_port(url):
    match = re.fullmatch(r"http://127[.]0[.]0[.]1:([1-9][0-9]{3,4})", url)
    if not match or not 1024 <= int(match[1]) <= 65535 or int(match[1]) in (8120, 8135):
        raise ValueError("Use the dedicated local operator API port, never 8120 or the viewer.")
    return int(match[1])


def local_socket(port, remote=0):
    """Verify Linux loopback ownership without trusting browser-supplied headers."""
    with open("/proc/net/tcp") as table:
        for line in table:
            fields = line.split()
            if (fields[1] == f"0100007F:{port:04X}" and fields[3] == ("01" if remote else "0A")
                    and (not remote or fields[2] == f"0100007F:{remote:04X}")
                    and int(fields[7]) == os.getuid()):
                return fields[9]
    raise PermissionError("Local operator identity unavailable")


class Transport:
    def __init__(self, url):
        self.port = operator_port(url)
        self.robot = Robot(url, timeout=1)
        self.pid = None
        self.call("status")

    def lease(self):
        try:
            with self.robot._lease_lock:
                value = self.robot._session()
                peer = self.robot._lease[0]
                pid, uid, _ = struct.unpack("3i", peer.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12))
                if uid != os.getuid() or pid <= 0 or self.pid not in (None, pid):
                    raise PermissionError
                self.pid = pid
                return value
        except (OSError, RobotError) as exc:
            raise RuntimeError("Start the same-user local station session first.") from exc

    def call(self, route, body=None, *, expected_lease=None):
        read = r"(status|cameras|tactile|rollouts/" + ID + r"(/diff)?)"
        write = rf"(plans|plans/{ID}/(execute|cancel)|tasks/{ID}/heartbeat|stop)"
        if not re.fullmatch(read if body is None else write, route):
            raise ValueError
        conn = HTTPConnection("127.0.0.1", self.port, timeout=1.8 if route == "stop" else 1)
        try:
            headers = {"Content-Type": "application/json"}
            if route != "stop":
                headers["X-RoboRun-Session"] = self.lease()
                if expected_lease is not None and headers["X-RoboRun-Session"] != expected_lease:
                    raise PermissionError("Operator session changed")
            conn.connect()
            # Never forward an SDK lease to a different local service.
            inode = local_socket(self.port)
            if not any(os.path.realpath(fd).endswith(f"/socket:[{inode}]")
                       for fd in Path(f"/proc/{self.pid}/fd").iterdir()):
                raise PermissionError("Operator port must belong to the session issuer")
            conn.request("GET" if body is None else "POST", "/v1/" + route,
                         None if body is None else json.dumps(body, allow_nan=False), headers)
            response = conn.getresponse()
            if route.endswith("/heartbeat") and response.status in (404, 409):
                raise HeartbeatRejected(response.status)
            if response.status not in (200, 202):
                raise RuntimeError("Station declined the operation")
            value = json.loads(response.read(4_000_000))
            if route == "status" and value.get("operator_api") != 1:
                raise ValueError("Dedicated commissioned listener required")
            return value
        except HTTPException as exc:
            raise RuntimeError("Station response unavailable") from exc
        finally:
            conn.close()


def snapshot(s):
    return dict(instance=s["instance"], stop_epoch=s["stop_epoch"], at=s["feedback_at"],
                arms={side: {key: s["arms"][side][key] for key in (
                    "joints_rad", "tool_pos_m", "gripper_rad", "low_z_mm", "table_z_mm")}
                      for side in SIDES})


def delta(before, after):
    changes = {}
    for side in SIDES:
        a, b = before["arms"][side], after["arms"][side]
        row = {k: [round(y-x, 6) for x, y in zip(a[k], b[k])]
               for k in ("tool_pos_m", "joints_rad")}
        row["gripper_rad"] = round(b["gripper_rad"]-a["gripper_rad"], 6)
        changes[side] = row
    return changes


def _number(value):
    return type(value) in (int, float) and math.isfinite(value)


def _vector(value, size):
    return isinstance(value, list) and len(value) == size and all(_number(x) for x in value)


def commissioned_gate(s, cameras):
    """Keep the native owner's entire veto list, even when stricter than local policy.

    Some station versions require tactile and both arms for every preview.
    Never interpret or remove their reasons based on a plan's selected arm.
    """
    result = gate(s, cameras, commissioned=True)
    reasons = result["global_interlocks"]
    owner = s.get("operator_guards")
    if not isinstance(owner, list) or not all(isinstance(reason, str) for reason in owner):
        owner = ["Station operator guards unavailable"]
    reasons.extend(owner)
    now = time.monotonic()
    if (s.get("motion_enabled") is not False
            or type(s.get("stop_epoch")) is not int or s["stop_epoch"] < 0
            or s.get("measurement_source") not in ("physical_measured", "fixture")
            or not _number(s.get("feedback_at")) or not 0 <= now-s["feedback_at"] <= .11
            or not _number(s.get("feedback_age_s")) or not 0 <= s["feedback_age_s"] <= .11):
        reasons.append("Require fresh idle station feedback")
    for side in SIDES:
        arm = s["arms"].get(side) or {}
        can = arm.get("can") or {}
        if (not _vector(arm.get("joints_rad"), 7) or not _vector(arm.get("tool_pos_m"), 3)
                or not _number(arm.get("gripper_rad")) or not 0 <= arm["gripper_rad"] <= 2.1
                or any(type(can.get(key)) is not int or can[key] != 0 for key in ("tx_errors", "rx_errors"))
                or any(type(m.get("id")) is not int or m["id"] != i
                       or not _number(m.get("rad_s")) or abs(m["rad_s"]) >= .035
                       or not _number(m.get("seen_at")) or not 0 <= now-m["seen_at"] <= .11
                       for i, m in enumerate(arm.get("motors") or [], 1))):
            result["arm_interlocks"][side].append(side + ": feedback incomplete or not stationary")
    result.update(motion_enabled=s.get("motion_enabled"), commissioned=True,
                  operator_guards=list(owner), interlocks=scoped_interlocks(result))
    return result


def _reasons(current, side, requires_tactile):
    reasons = scoped_interlocks(current, side)
    if requires_tactile and not current["tactile_ready"]:
        reasons.append("Fresh tactile feedback required")
    return list(dict.fromkeys(reasons))


def guards(s, side=None, *, requires_tactile=False):
    """A missing, unknown or dual target must satisfy both sets of arm checks."""
    return _reasons(commissioned_gate(s, {}), side, requires_tactile)


def plan_scope(plan):
    """Only a single validated ordinary step can use one arm without tactile.

    Rollouts do not attest a single arm or absence of tactile dependencies.
    """
    steps = plan.get("steps") or []
    if "rollout_id" in plan or len(steps) != 1:
        return None, True
    step = steps[0]
    if step.get("action") not in ("move_cartesian", "gripper"):
        return None, True
    side = step.get("side")
    tactile = any(item.get("requires_tactile") or item.get("tactile") for item in (plan, step))
    return side, tactile


def bound(plan, run, now):
    pose = run["before"]
    return (plan["executable"] is True and not plan["guard_reasons"]
            and plan["instance"] == pose["instance"] and plan["stop_epoch"] == pose["stop_epoch"]
            and plan["created_at"] <= now < plan["expires_at"] <= plan["created_at"] + 25
            and all(plan["observation"]["arms"][side] == pose["arms"][side]["joints_rad"]
                    for side in SIDES))


class Operator(Station):
    commissioned = True
    build_gate = staticmethod(commissioned_gate)

    def __init__(self, url, camera_socket):
        super().__init__(camera_socket)
        self.transport = Transport(url)
        self.read_station = self.transport.call
        self.source = self.read_station("status")["measurement_source"]
        self.flags = dict(self.flags, commissioned=True, measurement_source=self.source)
        self.last_stop = dict(confirmed=False)
        self.active = None
        self.dispatch = threading.Lock()
        self.attended = 0
        self.finished_task = None
        self.get("/v1/status")

    @staticmethod
    def local_client(handler, port):
        try:
            local_socket(handler.client_address[1], port)
        except OSError:
            return False
        return (handler.headers.get("Host") == f"127.0.0.1:{port}"
                and (handler.command == "GET" or
                     (handler.headers.get_all("Origin") == [f"http://127.0.0.1:{port}"]
                      and handler.headers.get("Sec-Fetch-Site") == "same-origin")))

    def get(self, path):
        if path == "/v1/stop/status":
            return self.last_stop
        result = super().get(path)
        if path == "/v1/status":
            s = self.status
            if s["measurement_source"] != self.source:
                raise RuntimeError
            result.update(stop_epoch=s["stop_epoch"], moving=s["moving"] or bool(self.active),
                          ready=result["ready"] and not self.active)
        return result

    def manual(self, body):
        agent = self.review_agent
        camera = body["camera"]
        if camera not in self.names or not self.get("/v1/status")["ready"]:
            raise ValueError
        agent.invalidate()
        run = dict(id=uuid.uuid4().hex, created=time.time(), profile=self.profile, camera=camera,
                   tools=schema(self), proposal_id=uuid.uuid4().hex, revision=agent.revision(),
                   state="proposed", outcome="unknown", frames={}, **self.flags)
        if set(body) == {"camera", "rollout_id"} and re.fullmatch(ID, body["rollout_id"]):
            run.update(rollout_id=body["rollout_id"], instruction="Review rollout " + body["rollout_id"],
                       proposal=None)
        elif set(body) == {"camera", "action"}:
            self.target(body["action"], 1)
            run.update(proposal=body["action"], instruction="Operator proposal", preview=self.preview(body["action"]))
        else:
            raise ValueError
        (agent.root / run["id"]).mkdir()
        agent.frame(run, "before", *self.frame(camera))
        return agent.stage(run)

    def bind(self, run):
        if not self.get("/v1/status")["ready"] or self.review_agent.revision() != run["revision"]:
            raise ValueError
        run.update(before=snapshot(self.status), motion_gate=self.motion_gate, approval=False)
        rollout = run.get("rollout_id")
        payload = dict(rollout_id=rollout) if rollout else dict(steps=[self.target(run["proposal"], 1)])
        deadline = time.monotonic() + 25
        plan = self.transport.call("plans", dict(payload, execute=False))["plan"]
        if (not re.fullmatch(ID, plan["id"]) or plan["preview_only"] is not True
                or plan["version"] != "roborun.plan/1" or plan["status"] != "preview"
                or plan.get("rollout_id") != rollout or plan.get("steps") != payload.get("steps", [])
                or (rollout and not re.fullmatch(r"[0-9a-f]{64}", plan["trajectory_digest"]))):
            raise ValueError
        reasons = [*_reasons(self.motion_gate, *plan_scope(plan)), *plan["guard_reasons"]]
        if not bound(plan, run, time.time()):
            reasons.append("Station plan blocked, stale or mismatched")
        if rollout:
            # Owner contract: t_s == index / 100, starting at index zero.
            end = (plan.get("expected_terminal_pose") or {}).get("t_s")
            if type(end) in (int, float) and 0 <= end < 1000 and end == round(end*100)/100:
                plan.setdefault("sample_count", round(end*100) + 1)
        else:
            preview = run["preview"]
            step = preview["step"]
            geometry = self.motion_gate["joint_diagnostics"][step["side"]]["geometry"]
            if (not all(lo <= x <= hi for x, (lo, hi) in zip(preview["points"][-1], WORKSPACE))
                    or geometry["clearance_mm"] is None
                    or geometry["clearance_mm"] + 1000 * step.get("delta_m", [0]*3)[2] < 0):
                reasons.append("Projected workspace or table violation")
            preview["summary"] = preview["summary"].removeprefix("BLOCKED · ")
        run.update(plan=plan, guard_reasons=list(dict.fromkeys(reasons)))
        return min(deadline, time.monotonic()+plan["expires_at"]-time.time())

    def persist(self, run):
        with self.lock:
            save(self.review_agent.root / run["id"] / "run.json", run)

    def decision(self, op, body):
        agent = self.review_agent
        run, deadline = agent.pending or (None, 0)
        if not run:
            raise ValueError
        plan = run["plan"]
        expected = dict(proposal_id=run["proposal_id"], revision=run["revision"], plan_id=plan["id"])
        if op == "approve":
            expected["on_site"] = True
            if "rollout_id" in plan:
                expected["trajectory_digest"] = plan["trajectory_digest"]
        if body != expected or (op == "approve" and body["on_site"] is not True):
            raise ValueError
        route = "plans/" + plan["id"]
        if op == "reject":
            response = self.transport.call(route + "/cancel", {})
            if response["plan"]["id"] != plan["id"] or response["plan"]["status"] != "cancelled":
                raise ValueError
            agent.pending = None
            run.update(state="rejected", outcome="no motion", feedback="Station plan cancelled")
            try:
                agent.frame(run, "after", *self.frame(run["camera"]))
            except (ValueError, RuntimeError, OSError):
                run["capture_unavailable"] = True
            self.persist(run)
            return run
        with self.dispatch:
            if (run["guard_reasons"] or not self.get("/v1/status")["ready"]
                    or _reasons(self.motion_gate, *plan_scope(plan)) or agent.revision() != run["revision"]
                    or agent.cancel.is_set() or time.monotonic() >= deadline or not bound(plan, run, time.time())
                    or time.monotonic_ns()-run["frames"]["before"]["stamp"] > 27_000_000_000):
                agent.expire_reviews()
                if agent.pending:
                    agent.invalidate("blocked")
                raise ValueError
            agent.pending = None
            run.update(state="executing", approval=True, decision="approve", samples=[])
            self.persist(run)
            self.last_stop = dict(confirmed=False)
            try:
                payload = dict(approve=True)
                if "rollout_id" in plan:
                    payload.update(trajectory_digest=plan["trajectory_digest"])
                # Pin the actual issuing lease, not just the station PID or uid.
                # Never put it in the run, API response or saved evidence.
                lease = self.transport.lease() if "rollout_id" in plan else None
                if agent.cancel.is_set() or time.monotonic() >= deadline or not bound(plan, run, time.time()):
                    raise ValueError
                reply = self.transport.call(route + "/execute", payload, expected_lease=lease)
                task = reply["task"]
                if (reply["plan"]["id"] != plan["id"] or not re.fullmatch(ID, task["id"])
                        or ("rollout_id" in plan and (task["plan_id"] != plan["id"]
                            or any(task[k] != plan[k] for k in ("rollout_id", "trajectory_digest"))))):
                    raise ValueError
                run.update(task_id=task["id"], task_state=task["status"])
                self.active = run
                self.attended = time.monotonic()
                self.persist(run)
                threading.Thread(target=self.monitor, args=(run, agent.session, lease), daemon=True).start()
            except Exception:
                self.active = None
                result = self.brake()
                agent.reset()
                run.update(state="failed", outcome="Execution unverified", stop=result, feedback=result["message"])
                self.persist(run)
            return dict(run)

    def attend(self, body):
        # A visible tab may send one more attendance ping before its next
        # status poll. Acknowledge completion without extending any lease.
        if self.active:
            task, state = self.active["task_id"], self.active["task_state"]
        elif self.finished_task:
            task, state = self.finished_task
        else:
            raise ValueError
        if body != {"task_id": task}:
            raise ValueError
        # Terminal state can precede the final frame capture and disk write.
        if state in ("done", "stopped", "failed"):
            return dict(attended=False, finished=True, active=False, task_state=state)
        if not self.active:
            raise ValueError
        self.attended = time.monotonic()
        return dict(attended=True, active=True, task_state=state)

    def brake(self):
        try:
            result = self.transport.call("stop", {})
            if (result["confirmed"] is not True or result["state"] != "stopped"
                    or result["holding"] != dict(left=False, right=False)):
                raise ValueError
            s = self.read_station("status")
            if (s["instance"] != self.status["instance"] or s["moving"]
                    or type(s["stop_epoch"]) is not int or any(s["holding"].values())):
                raise ValueError
            # The monitor later records the terminal state at the run's top level.
            result.update(snapshot_at_stop_response=True, stop_epoch=s["stop_epoch"],
                          task_state=(s.get("latest") or {}).get("status"),
                          message="Station confirmed STOP · epoch " + str(s["stop_epoch"]))
        except Exception:
            result = dict(confirmed=False, message=EMERGENCY)
        self.last_stop = result
        return result

    def stop(self):
        with self.dispatch:
            self.epoch += 1
            run = self.active
            if run:
                run["stop_requested"] = time.monotonic()
            result = self.brake()
            if run:
                run.update(stop=result, feedback=result["message"])
        with self.lock:
            agent = self.review_agent
            agent.invalidate("aborted")
            agent.reset()
            if run:
                self.persist(run)
        return result

    def _completed_rollout(self, s, run, session, lease, deadline):
        """Read only. The owner can finish between a running sample and renewal.

        During the final save the task is still running but renewals are
        closed (409). After publication it has left the active slot (404).
        Neither response proves completion or extends supervision.
        """
        plan = run["plan"]
        task = run["task_id"]
        before = run["before"]
        deadline = min(deadline, time.monotonic() + .06)
        while True:
            now = time.monotonic()
            report = s["review"]
            latest = s["latest"]
            top = s["cameras"]["top"]
            if (not lease or not session or now >= deadline or "stop_requested" in run
                    or self.review_agent.session != session or now - self.attended > 1
                    or s["controller"] is not True or s["moving"] is not False
                    or s["measurement_source"] != self.source or not tactile_ready(s)
                    or top["state"] != "streaming" or not 0 <= top["age_s"] < WORKSPACE_MAX_AGE_S
                    or not 0 <= now - s["feedback_at"] <= .11
                    or s["instance"] != before["instance"] or latest["instance"] != s["instance"]
                    or type(s["stop_epoch"]) is not int or s["stop_epoch"] != before["stop_epoch"]
                    or latest["id"] != task or latest["plan_id"] != plan["id"]
                    or report["task_id"] != task or report["state"] != "complete"
                    or any(report[k] != plan[k] or latest[k] != plan[k]
                           for k in ("rollout_id", "trajectory_digest"))):
                raise ValueError
            if s["task"] is None:
                if (latest["status"] != "done" or latest["outcome"] != "verified"
                        or latest["stop_unconfirmed"] is not False or latest["holding"] != s["holding"]):
                    raise ValueError
                return s
            # Only wait for publication of this already completed owner record.
            if s["task"] != latest or latest["status"] != "running":
                raise ValueError
            time.sleep(.005)
            s = self.transport.call("status", expected_lease=lease)

    def monitor(self, run, session, lease):
        agent = self.review_agent
        task = run["task_id"]
        seq = 0
        deadline = 0
        closing = None
        _, requires_tactile = plan_scope(run["plan"])
        try:
            while True:
                s = self.transport.call("status", expected_lease=lease)
                current = s["task"] or s["latest"]
                if current["id"] != task or s["instance"] != run["before"]["instance"]:
                    raise ValueError
                if closing is not None or ("rollout_id" in run and current["status"] == "done"):
                    s = self._completed_rollout(s, run, session, lease, deadline)
                    current = s["latest"]
                    if closing is not None:
                        run["terminal_heartbeat_http"] = closing
                point = snapshot(s)
                run["phase"] = current.get("phase")
                run["samples"].append(point)
                if current["status"] in ("failed", "done", "stopped"):
                    if (not 0 <= time.monotonic()-s["feedback_at"] <= .11 or
                            (current["status"] == "done" and (
                                s["moving"] or s["stop_epoch"] != run["before"]["stop_epoch"]))):
                        raise ValueError
                    run.update(task_state=current["status"], outcome=current.get("outcome") or current["status"],
                               measured=point, delta=delta(run["before"], point))
                    break
                if "stop_requested" in run:
                    if time.monotonic()-run["stop_requested"] > 2:
                        raise ValueError
                    time.sleep(.04)
                    continue
                if (current["status"] != "running" or agent.session != session or not s["controller"]
                        or s["stop_epoch"] != run["before"]["stop_epoch"]
                        or time.monotonic()-self.attended > 1 or len(run["samples"]) > 1500
                        or not 0 <= time.monotonic()-s["feedback_at"] <= .11
                        or (requires_tactile and not tactile_ready(s))):
                    raise ValueError
                if "rollout_id" in run:
                    sent = time.monotonic()
                    try:
                        beat = self.transport.call("tasks/" + task + "/heartbeat", dict(seq=seq),
                                                   expected_lease=lease)
                    except HeartbeatRejected as exc:
                        if not seq or sent >= deadline:
                            raise
                        closing = exc.status
                        continue
                    if (type(beat["seq"]) is not int or beat["seq"] != seq
                            or beat["status"] not in ("running", "done")):
                        raise ValueError
                    seq += 1
                    deadline = sent + SUPERVISION_LEASE_S
                    if beat["status"] == "done":
                        closing = 200
                        continue
                if "during" not in run["frames"]:
                    agent.frame(run, "during", *self.frame(run["camera"]))
                self.persist(run)
                time.sleep(.065)
        except Exception:
            with self.dispatch:
                result = run.get("stop") or self.brake()
            run.update(task_state="failed", outcome="Execution unverified", stop=result, feedback=result["message"])
        finally:
            try:
                agent.frame(run, "after", *self.frame(run["camera"]))
            except Exception:
                run["capture_unavailable"] = True
            with self.lock:
                if run.get("stop"):
                    agent.reset()
                self.finished_task = (task, run["task_state"])
                run.update(state=run["task_state"], heartbeat_count=seq)
                self.active = None
                self.persist(run)
