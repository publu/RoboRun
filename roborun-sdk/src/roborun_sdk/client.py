"""A typed Python client for the robot on this computer (the local API at http://127.0.0.1:8120). Standard library only.

    from roborun_sdk.client import Robot, RobotError

    robot = Robot()
    task = robot.run('pick up the cup')          # start it and wait until it ends; mode='preview' moves nothing
    print(task['status'], task['message'])        # done | stopped | failed, and what happened
    jpeg = robot.frame('top')                     # local preview only, no redaction or capture-time evidence
    robot.stop()                                  # all motion, like the Stop button

Every call raises RobotError(status, code, message, retryable) when the robot refuses, and RobotUnavailable (a RobotError
with status 0) when nothing answers at the address: Roborun is not running, start it with `roborun up`. `retryable` says
whether the same call may work later (another task is running, a camera has no fresh frame) or the request must change.

The same calls work on an arm profile and on a humanoid profile where the robot offers them; `start`/`run` are for arm
profiles (a humanoid moves with POST /v1/body/move, `Robot.body_move`).
"""
from __future__ import annotations

from . import imagination
from . import attempts, training
from contextlib import contextmanager
import re
import secrets
import hashlib
import datetime
import os
import socket
import json
import threading
import http.client
from io import BytesIO
from threading import RLock
import time
import urllib.error
import urllib.parse
import urllib.request
from typing import Any, Callable, Dict, Iterator, List, Literal, NoReturn, Optional, TypedDict

from .errors import RoborunError


def _utc_now() -> str:
    """The clock and format of a policy run's record ('ended'), so a Stop's start can be compared with it."""
    return datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='milliseconds')

__all__ = ['API', 'Robot', 'RobotError', 'RobotUnavailable', 'Task', 'ErrorInfo', 'Outcome', 'HeldObject', 'Placed', 'StopResult', 'StopStatus',
           'Marks', 'TERMINAL']

API = 'http://127.0.0.1:8120'
TERMINAL = ('done', 'stopped', 'failed')
STOP_CONFIRM_S = 2.0              # Robot.stop: how long the backend has to answer POST /v1/stop before this computer's policy
                                  # runs are stopped at the arms' station without it (they do not need the backend to move)

Mode = Literal['run', 'preview']
Arm = Literal['left', 'right', 'both']
Camera = Literal['top', 'left', 'right', 'head']
TaskCamera = Literal['top', 'left', 'right']     # the camera a task's motion is generated from


class ToolDefinition(TypedDict):
    name: str
    description: str
    inputSchema: Dict[str, Any]
    annotations: Dict[str, bool]
    sdk_snippet: str


class ToolCatalog(TypedDict):
    schema: Literal["roborun.tools/1"]
    tools: List[ToolDefinition]
    openapi: Dict[str, Any]


class ErrorInfo(TypedDict, total=False):
    """A failed task's cause when Roborun knows it: what your program can do about it."""
    code: str
    retryable: bool
    retry_after_s: Optional[float]
    next: str


class HeldObject(TypedDict, total=False):
    """What one arm holds when a task ended, and which of the task's own checks say so."""
    object: Optional[str]           # what the task was asked to pick up ('cup'); None when the prompt did not name it
    lifted_mm: Optional[int]        # how far it was measured above where it was grasped
    evidence: Optional[str]         # the checks that agree, joined with '+': grip, lift, wrist_camera, overhead_camera
    verified: bool                  # every check the task runs for this step passed


class Placed(TypedDict, total=False):
    """An object a task let go of."""
    arm: str
    object: Optional[str]
    destination: Optional[str]      # what the prompt put it on or in, when it named one
    distance_mm: Optional[int]      # how far from that destination it was let go
    verified: bool


class Outcome(TypedDict, total=False):
    """What an ended task achieved, from the task's own checks; never guessed.

    holding['left'] is a HeldObject, None (the arm was measured not holding anything: its jaw open or empty, the object let go,
    or a camera saw the object stay behind) or 'unknown' (this task ran no check on that arm). placed is 'unknown' when the task
    has no checks to read. verified_by lists the checks behind it all."""
    holding: Dict[str, Any]         # 'left' / 'right' -> HeldObject | None | 'unknown'
    placed: Any                     # List[Placed] | 'unknown'
    verified_by: List[str]


class Marks(TypedDict, total=False):
    """Where things are in frame('top'): boxes [x0, y0, x1, y1] in its pixels, x to the right and y down from the top-left corner.
    target is the object the prompt names (use it when look-alikes stand near it); place is where it goes. Give either or both."""
    target: List[float]
    place: List[float]
    camera: Literal['top']


class Task(TypedDict, total=False):
    """A task as GET /v1/tasks/{id} returns it. outcome is None while it runs, for a preview and when nothing moved."""
    id: str
    status: Literal['running', 'done', 'stopped', 'failed']
    mode: Mode
    model: Optional[str]
    provider: Optional[str]
    arm: Optional[str]
    camera: Optional[TaskCamera]
    marks: Optional[Marks]
    prompt: Optional[str]
    moves: int
    message: str
    created: str
    elapsed_s: Optional[float]
    recording_url: Optional[str]
    error: Optional[str]
    error_info: Optional[ErrorInfo]
    outcome: Optional[Outcome]
    stop_reason: Optional[str]
    summary: Optional[Dict[str, Any]]


class StopResult(TypedDict, total=False):
    """POST /v1/stop: whether the Stop was taken and what the arms are doing."""
    state: Literal['stopped', 'stopping', 'not_confirmed']
    confirmed: bool
    stopped_tasks: List[str]
    arms: Dict[str, str]
    message: str


class StopStatus(TypedDict, total=False):
    """GET /v1/stop/status: has everything stopped."""
    state: str
    confirmed: bool
    arms: Dict[str, Dict[str, Any]]
    task: Optional[Dict[str, str]]
    max_speed_rad_s: Optional[float]
    message: str


class PolicyEvaluation(TypedDict, total=False):
    candidate_id: str
    evaluation_digest: str
    dataset_id: str
    model_digest: str
    round_id: str
    parent: str
    metrics: dict


class PolicyChange(TypedDict):
    active: str
    previous: str


class RolloutShare(TypedDict):
    id: str
    expires_at: float


class RobotError(RoborunError):
    """The robot answered with an error, or did not answer.

    status: the HTTP status (0 when nothing answered). code: a stable word to branch on (invalid, not_found, busy,
    unavailable, stop_not_confirmed, not_running, ...). message: plain words, fine to show a person or an LLM.
    retryable: the same call may work later. body: the robot's whole answer, when it sent one."""

    def __init__(self, status: int, code: str, message: str, retryable: bool = False, body: Any = None):
        super().__init__(f'{status} {code}: {message}' if status else message)
        self.status, self.code, self.message, self.retryable, self.body = status, code, message, retryable, body


class RobotUnavailable(RobotError):
    """Nothing answers at the robot's address: Roborun is not running on this computer (start it with `roborun up`)."""


def error_from(status: int, raw: bytes) -> RobotError:
    """A RobotError from an error answer, whatever its shape: {"error": {code, message, retryable}}, {"error": "text"}, or text."""
    try:
        body = json.loads(raw or b'{}')
    except (ValueError, RecursionError):
        body = None
    err = body.get('error') if isinstance(body, dict) else None
    if isinstance(err, dict):
        return RobotError(status, str(err.get('code') or 'error'), str(err.get('message') or ''), bool(err.get('retryable')), body)
    text = err if isinstance(err, str) else (raw or b'').decode('utf-8', 'replace').strip()[:300]
    return RobotError(status, 'error', text or f'HTTP {status}', status in (429, 502, 503, 504), body)


def _stop_not_taken(finished, exc, out, bound):
    """What Roborun's backend did with a POST /v1/stop it did not confirm, as a clause for the Stop's message."""
    if not finished:
        return f"Roborun's backend has not confirmed the Stop within {bound:g} s"
    if isinstance(exc, RobotUnavailable):
        return "Roborun's backend is not answering"
    if isinstance(exc, RobotError):
        return f"Roborun's backend answered the Stop with an error ({exc.status} {exc.code})"
    if exc is not None:
        return f"Roborun's backend answered the Stop with something broken ({type(exc).__name__})"
    if isinstance(out, dict) and 'error' in out:
        err = out.get('error')
        code = err.get('code') if isinstance(err, dict) else None
        return f"Roborun's backend answered the Stop without confirming it ({code or 'error'})"
    return "Roborun's backend answered the Stop without saying what it stopped"


def _begin_camera_response(response: http.client.HTTPResponse) -> None:
    """Validate the wire prefix before letting HTTPResponse interpret the fields."""
    stream = response.fp
    # A buffered, already parsed response must still expose its original bytes.
    parsed = response.headers is not None
    if parsed:
        if stream is None or not stream.seekable():
            raise ValueError("Image withheld: original HTTP headers unavailable")
        body_offset = stream.tell()
        stream.seek(0)

    prefix = bytearray()
    for index in range(101):
        line = stream.readline(65537 - len(prefix))
        prefix.extend(line)
        if len(prefix) > 65536 or not line.endswith(b"\r\n"):
            raise ValueError("Image withheld: invalid HTTP header size or line ending")
        if index == 0:
            pattern = rb"HTTP/1\.[01] 200 [\t -~\x80-\xff]*\r\n"
        elif line == b"\r\n":
            break
        else:
            pattern = rb"[!#$%&'*+.^_`|~0-9A-Za-z-]+:[\t -~\x80-\xff]*\r\n"
        if not re.fullmatch(pattern, line):
            raise ValueError("Image withheld: malformed HTTP response line")
    else:
        raise ValueError("Image withheld: too many HTTP headers")

    if parsed:
        if stream.tell() != body_offset:
            raise ValueError("Image withheld: inconsistent HTTP header boundary")
        return
    # Parse only the validated prefix. Leave framing and body reads to http.client.
    response.fp = BytesIO(prefix)
    try:
        response.begin()
    finally:
        response.fp = stream


def _read_attested_frame(response: http.client.HTTPResponse) -> tuple[bytes, float]:
    _begin_camera_response(response)
    headers = response.headers
    # The email-based HTTP parser can stop at a malformed field and
    # expose only a valid prefix. It also accepts mail envelopes and
    # obsolete line folding without necessarily reporting a defect.
    if headers.defects or headers.get_unixfrom() is not None or headers.get_payload():
        raise ValueError("Image withheld: malformed HTTP headers")
    if response.status != 200 or headers.get_all("Content-Type") != ["image/jpeg"]:
        raise ValueError("Image withheld: expected a JPEG response")
    if headers.get_all("X-RoboRun-Frame-Redacted") != ["true"]:
        raise ValueError("Image withheld: missing or invalid JPEG redaction attestation")
    stamps = headers.get_all("X-RoboRun-Capture-Monotonic-Ns", [])
    if len(stamps) != 1 or not re.fullmatch("[1-9][0-9]{0,18}", stamps[0]):
        raise ValueError("Image withheld: missing or invalid JPEG capture timestamp")
    captured = int(stamps[0])
    if captured > time.monotonic_ns():
        raise ValueError("Image withheld: future JPEG capture timestamp")
    jpeg = response.read()
    if not 0 <= time.monotonic_ns() - captured < 500_000_000:
        raise ValueError("Image withheld: stale JPEG capture timestamp")
    return jpeg, captured / 1_000_000_000


SIM_APIS = {"http://127.0.0.1:18120": "arm", "http://127.0.0.1:18121": "rover"}


class Robot:
    """The robot on this computer. `api`: its local address (default http://127.0.0.1:8120). `timeout`: seconds per call."""

    def __init__(self, api: str = API, timeout: float = 10.0):
        self.api, self.timeout = api.rstrip('/'), timeout
        self._policy_defaults: Dict[str, Any] = {}
        self._policy_runs: Dict[str, Any] = {}

        self._sim_client = secrets.token_hex(32)
        self._contexts = set()
        self._lease = None
        self._lease_lock = RLock()

    def close(self) -> None:
        """Discard this handle's local approval identity."""
        with self._lease_lock:
            for event in self._contexts:
                event.set()
            self._sim_client = secrets.token_hex(32)
            if self._lease:
                self._lease[0].close()
                self._lease = None

    def _session(self) -> str:
        with self._lease_lock:
            if self._lease and (os.getpid() != self._lease[1] or time.monotonic() >= self._lease[2]):
                self.close()
            if not self._lease:
                try:
                    peer = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
                    try:
                        peer.settimeout(self.timeout)
                        peer.connect(os.path.join(os.environ["XDG_RUNTIME_DIR"], "roborun-session.sock"))
                        key = peer.recv(65)
                        if len(key) != 64 or not key.isalnum():
                            raise OSError
                        self._lease = peer, os.getpid(), time.monotonic() + 295, key.decode("ascii")
                    except Exception:
                        peer.close()
                        raise
                except (OSError, KeyError, AttributeError):
                    raise RobotUnavailable(503, "session", "Local session unavailable") from None
            return self._lease[3]

    def with_policy(self, provider: Any, *, model: Optional[str] = None, options: Optional[Dict[str, Any]] = None,
                    consent: Optional[bool] = None, seconds: Optional[float] = None,
                    max_tool_speed: Optional[float] = None, wait_ready: Optional[float] = None,
                    dataset: bool = True, **runner_kw: Any) -> 'Robot':
        """A Robot handle bound to a policy provider (e.g. 'dream', 'hold', 'my_policy.py:Class', or a Provider).

        start() and run() on the returned handle drive that policy with the same Task return shape, Stop, limits,
        recordings and datasets as the hosted API. Switch back to the hosted API by calling Robot() or passing
        provider='roborun'."""
        clone = Robot(self.api, timeout=self.timeout)
        clone._policy_defaults = dict(provider=provider, model=model, options=dict(options or {}), consent=consent,
                                      seconds=seconds, max_tool_speed=max_tool_speed, wait_ready=wait_ready,
                                      dataset=dataset, runner_kw=dict(runner_kw))
        return clone

    def _resolve_provider(self, provider: Any) -> Any:
        effective = self._policy_defaults.get('provider') if provider is None else provider
        if effective in (None, '', 'roborun', 'manifest', 'hosted'):
            return None
        return effective

    def _policy_task(self, *, task_id: str, status: str, mode: Mode, provider: Any, model: Optional[str],
                     arm: Optional[str], prompt: str, moves: int = 0, message: str = '',
                     stop_reason: Optional[str] = None, summary: Optional[Dict[str, Any]] = None) -> Task:
        pname = provider if isinstance(provider, str) else getattr(provider, 'name', None) or type(provider).__name__
        model_label = f'{pname}:{model}' if model else pname
        return {
            'id': task_id,
            'status': status,                                   # type: ignore[typeddict-item]
            'mode': mode,
            'model': model_label,
            'provider': pname,
            'arm': arm,
            'prompt': prompt,
            'moves': moves,
            'message': message,
            'error': message if status == 'failed' else None,
            'stop_reason': stop_reason,
            'outcome': None,
            'summary': summary,
        }

    def _policy_kwargs(self, *, model: Optional[str], options: Optional[Dict[str, Any]], consent: Optional[bool],
                       seconds: Optional[float]) -> Dict[str, Any]:
        defaults = self._policy_defaults
        merged_options = dict(defaults.get('options') or {})
        if options:
            merged_options.update(options)
        kw: Dict[str, Any] = dict(defaults.get('runner_kw') or {})
        kw['model'] = defaults.get('model') if model is None else model
        kw['options'] = merged_options or None
        kw['consent'] = defaults.get('consent') if consent is None else consent
        kw['seconds'] = defaults.get('seconds') if seconds is None else seconds
        if defaults.get('max_tool_speed') is not None:
            kw['max_tool_speed'] = defaults['max_tool_speed']
        if defaults.get('wait_ready') is not None:
            kw['wait_ready'] = defaults['wait_ready']
        if 'dataset' in defaults:
            kw['dataset'] = defaults['dataset']
        return kw

    def _convert_policy_error(self, exc: BaseException) -> RobotError:
        from .policy.provider import PolicyNotStarted, PolicyRefused
        if isinstance(exc, PolicyNotStarted):
            return RobotError(408, 'model_ready_late', str(exc), retryable=True)
        if isinstance(exc, PolicyRefused):
            return RobotError(400, 'policy_refused', str(exc), retryable=False)
        return RobotError(500, 'policy_error', str(exc), retryable=False)

    def check_policy(self, provider: Any = None, *, model: Optional[str] = None, arm: Optional[Arm] = None,
                     options: Optional[Dict[str, Any]] = None, **kw: Any) -> Dict[str, Any]:
        """Check whether a policy provider fits this robot (reads local station & cameras; sends nothing to the network)."""
        effective = self._resolve_provider(provider)
        if effective is None:
            raise RobotError(400, 'invalid', 'name a policy provider, e.g. check_policy("dream")')
        if self._policy() is None:
            raise RobotError(400, 'invalid', 'policy runs require a local robot on this computer (127.0.0.1 / localhost)')
        from . import policy
        from .policy.provider import PolicyError
        pkw = self._policy_kwargs(model=model, options=options, consent=None, seconds=None)
        merged_kw = dict(self._policy_defaults.get('runner_kw') or {})
        merged_kw.update(kw)
        try:
            return policy.check(effective, model=pkw['model'], arms=arm, options=pkw['options'], **merged_kw)
        except PolicyError as exc:
            raise self._convert_policy_error(exc) from None

    # ------------------------------------------------------------------------------------------------ plumbing
    def _open(self, method: str, path: str, body: Optional[dict] = None, headers: Optional[dict] = None,
              timeout: Optional[float] = None, *, direct: bool = False):
        if path == "/v1/dagger/transition":
            try:
                data = json.dumps(body, allow_nan=False).encode()
                if len(data) > 16384:
                    raise ValueError
            except (ValueError, TypeError, RecursionError):
                raise ValueError("Invalid or oversized teaching request") from None
        else:
            data = None if body is None else json.dumps(body).encode()
        protected = method == "POST" and (path in ("/v1/plans", "/v1/faults/clear", "/v1/dagger/transition")
                                          or path.startswith("/v1/plans/"))
        protected = protected or path.startswith((imagination.BASE, training.BASE, "/v1/policies/", "/v1/rollouts", "/v1/datasets")) or path.endswith("/heartbeat")
        simulation = self.api in SIM_APIS
        if simulation:
            if protected and not (path == "/v1/plans" or re.fullmatch(r"/v1/plans/[0-9a-f]{32}/execute", path)):
                raise RobotError(403, "simulation_only", "Unsupported simulation route")
            headers = {**(headers or {}), "X-RoboRun-Sim-Client": self._sim_client}
        elif protected:
            if self.api not in ("http://127.0.0.1:8120", "http://localhost:8120"):
                raise RobotError(403, "local_only", "Local session required")
            headers = {**(headers or {}), "X-RoboRun-Session": self._session()}
        request = urllib.request.Request(self.api + path, data=data, method=method,
                                         headers={'Content-Type': 'application/json', **(headers or {})})
        try:
            if direct:
                # Camera only. getresponse() would normalize the headers too early.
                port = urllib.parse.urlsplit(self.api).port if simulation else 8120
                connection = http.client.HTTPConnection("127.0.0.1", port, timeout=self.timeout)
                try:
                    connection.request(method, path, headers={"Connection": "close"})
                    return http.client.HTTPResponse(connection.sock, method=method)
                finally:
                    # HTTPResponse owns a separate file reference to the socket.
                    connection.close()
            if protected or simulation:
                # Never send a local lease to a proxy or a redirect destination.
                class Direct(urllib.request.HTTPRedirectHandler):
                    def redirect_request(self, *args):
                        return None
                opener = urllib.request.build_opener(urllib.request.ProxyHandler({}), Direct())
                response = opener.open(request, timeout=self.timeout if timeout is None else timeout)
                if simulation and response.headers.get_all("X-RoboRun-Simulated") != ["true"]:
                    response.close()
                    raise RobotError(502, "simulation_only", "Missing simulation provenance")
                return response
            return urllib.request.urlopen(request, timeout=self.timeout if timeout is None else timeout)
        except urllib.error.HTTPError as exc:
            with exc:
                raise error_from(exc.code, exc.read(65536)) from None
        except (urllib.error.URLError, ConnectionError, TimeoutError, OSError, http.client.HTTPException) as exc:
            reason = getattr(exc, 'reason', exc)
            raise RobotUnavailable(0, 'not_running', f'Roborun is not answering at {self.api} ({reason}): start it with roborun up',
                                   True) from None

    def call(self, method: str, path: str, body: Optional[dict] = None) -> Any:
        """Any local API route, for what this class has no method for: the decoded JSON answer."""
        with self._open(method, path, body) as response:
            if path.startswith(("/v1/policies/", "/v1/tactile")):
                return self._object(response, 2 << 20)
            if path.startswith("/v1/datasets"):
                return self._object(response, 256 << 20)
            if path.startswith(("/v1/rollouts", "/v1/plans", "/v1/dagger/")) or path.endswith("/heartbeat") or path == "/v1/stop":
                limit = 64 << 20 if path.startswith("/v1/rollouts/") else 65536
                return self._object(response, limit)
            raw = response.read()
        try:
            return json.loads(raw) if raw else None
        except ValueError:
            raise RobotError(response.status, 'not_json', 'the robot answered with something that is not JSON') from None

    @staticmethod
    def _object(response, limit=65536):
        import math

        def finite(value):
            x = float(value)
            if not math.isfinite(x):
                raise ValueError
            return x

        def unique(pairs):
            obj = dict(pairs)
            if len(obj) != len(pairs):
                raise ValueError
            return obj

        try:
            raw = response.read(limit + 1)
            if len(raw) > limit or getattr(response, "length", None) not in (None, 0):
                raise ValueError
            result = json.loads(raw, parse_constant=finite, parse_float=finite, object_pairs_hook=unique)
            if isinstance(result, dict):
                return result
        except (ValueError, RecursionError, OSError, http.client.HTTPException):
            pass
        raise RobotError(502, "invalid_response", "Invalid or oversized robot response")

    @staticmethod
    def _checked(result, valid):
        if not valid:
            raise RobotError(502, "invalid_response", "Unexpected robot response")
        return result

    def _policy(self):
        """roborun_sdk.policy.control when this client talks to the robot on this computer (a loopback address), else None:
        a policy run (`roborun policy run`) is a task of this computer's robot that the backend lists but does not drive."""
        if self.api in SIM_APIS or urllib.parse.urlsplit(self.api).hostname not in ('127.0.0.1', 'localhost', '::1'):
            return None
        from .policy import control
        return control

    def _ask_policy(self, name, *args, default=None):
        """policy.control.<name>(*args) for this computer's policy runs, or `default` when this client is not on the robot's
        computer or the lookup fails in any way (a damaged record, a robot.json that is not an object): these lookups
        never stand between a Stop, a task view or a wait and Roborun's backend."""
        try:
            control = self._policy()
            return default if control is None else getattr(control, name)(*args)
        except Exception:
            return default

    def _bytes(self, path: str) -> bytes:
        with self._open('GET', path) as response:
            return response.read()

    def tactile(self) -> attempts.Tactile:
        """Read raw pads plus freshness-qualified contact (None means unknown)."""
        return attempts.tactile_state(self.call("GET", "/v1/tactile"))

    def observe(self) -> Dict[str, Any]:
        """Read station readiness. This summary never authorizes motion."""
        capabilities, tools = self.capabilities(), self.tools()
        try:
            pads = self.tactile()
        except RobotError as exc:
            if exc.status not in (404, 503):
                raise
            pads = attempts.tactile_state({})
        return attempts.observation(self.state(), capabilities, tools, pads)

    def diagnose_rollout(self, rollout_id: str) -> Dict[str, Any]:
        """Inspect an existing diff without creating a review or changing approval."""
        try:
            diff = self.rollout_diff(rollout_id)
        except RobotError as exc:
            if exc.status != 409:
                raise
            job = self.rollout_status(rollout_id)
            pending = job["status"] in ("queued", "running")
            return dict(rollout_id=rollout_id, stage=job.get("stage"), outcome=job["status"],
                        measurement_source="unknown", proposed=None, approved=False, executed=[],
                        approval_recorded=False, approval_binding=None, station_authenticated=False,
                        approval_reason="missing_receipt",
                        measured=[], physical_accuracy=None, issues=["rollout diff unavailable"],
                        next_steps=["Wait for rendering to finish and inspect again." if pending else
                                    "Check the render stage and station calibration before a new review."])
        return attempts.diagnose(diff)

    def share_rollout(self, rollout_id: str, *, ttl_s: int) -> RolloutShare:
        """Grant paired viewers a summary for up to 300 seconds. Zero revokes."""
        if type(ttl_s) is not int or not 0 <= ttl_s <= 300:
            raise ValueError("Expected 0 to 300 seconds")
        result = self.call("POST", "/v1/rollouts/" + self._review_id(rollout_id) + "/share", dict(ttl_s=ttl_s))
        expiry = result.get("expires_at")
        return self._checked(result, set(result) == {"id", "expires_at"} and result["id"] == rollout_id
                             and type(expiry) in (float, int) and (expiry > 0 if ttl_s else expiry == 0))

    def policy_evaluation(self, policy_id: str) -> PolicyEvaluation:
        result = self.call("GET", "/v1/policies/" + training.policy_id(policy_id) + "/evaluation")
        return self._checked(result, training.valid_evaluation(result, policy_id))

    def promote_policy(self, policy_id: str, *, expected_parent: str, evaluation_digest: str,
                       approve: bool) -> PolicyChange:
        """Activate a reviewed candidate only if the expected policy is still active."""
        if approve is not True or not isinstance(evaluation_digest, str) or not re.fullmatch("[a-f0-9]{64}", evaluation_digest):
            raise ValueError("Explicit approval and evaluation digest required")
        body = dict(expected_parent=training.policy_id(expected_parent), evaluation_digest=evaluation_digest, approve=True)
        result = self.call("POST", "/v1/policies/" + training.policy_id(policy_id) + "/promote", body)
        return self._checked(result, result == dict(active=policy_id, previous=expected_parent))

    def rollback_policy(self, policy_id: str, *, expected_parent: str, evaluation_digest: str,
                        approve: bool) -> PolicyChange:
        """Re-activate a previous target using its digest and the currently active policy ID."""
        return self.promote_policy(policy_id, expected_parent=expected_parent,
                                   evaluation_digest=evaluation_digest, approve=approve)

    def finetune(self, dataset_id: str, *, manifest_digest: str, round_id: str, base_policy: str,
                 seed: int, consent: dict, request_id: str, recipe: str = training.RECIPE) -> dict:
        return training.request(self, body=dict(dataset_id=dataset_id, manifest_digest=manifest_digest,
            round_id=round_id, base_policy=base_policy, recipe=recipe, seed=seed, consent=consent), key=request_id)

    def finetune_job(self, id: str) -> dict:
        return training.request(self, id)

    def cancel_finetune(self, id: str) -> dict:
        return training.request(self, id, cancel=True)

    # ------------------------------------------------------------------------------------------------ the robot
    def imagine(self, prompt: str, *, side: Literal["left", "right"], consent: imagination.Consent,
                request_id: str) -> imagination.Job:
        return imagination.submit(self, prompt, side, consent, request_id)

    def imagination_job(self, id: str) -> imagination.Job:
        return imagination.request(self, id)

    def cancel_imagination(self, id: str) -> imagination.Job:
        return imagination.request(self, id, "/cancel", {})

    def vector_plan(self, id: str) -> imagination.Result:
        return imagination.request(self, id, "/result")

    @staticmethod
    def _review_id(value: str) -> str:
        if not isinstance(value, str) or not re.fullmatch("[a-f0-9]{32}", value):
            raise ValueError("Invalid ID")
        return value

    def rollout(self, job_id: str, *, request_id: Optional[str] = None,
                views=("top", "front", "right"), fps: int = 20) -> Dict[str, Any]:
        """Submit a render job. Use the returned id for review after it succeeds."""
        from .vector2video import validate
        validate(views, fps)
        body = dict(job_id=self._review_id(job_id), views=list(views), fps=fps)
        key = secrets.token_hex(16) if request_id is None else request_id
        if not isinstance(key, str) or not re.fullmatch("[a-zA-Z0-9_-]{1,128}", key):
            raise ValueError("Invalid request ID")
        with self._open("POST", "/v1/rollouts", body, {"Idempotency-Key": key}) as response:
            result = self._object(response)
        return self._checked(result, isinstance(result.get("id"), str)
                             and re.fullmatch("[a-f0-9]{32}", result["id"]) and "status" in result)

    def rollout_status(self, id: str) -> Dict[str, Any]:
        result = self.call("GET", "/v1/rollouts/" + self._review_id(id))
        return self._checked(result, result.get("id") == id and "status" in result)

    def rollout_view(self, rollout_id: str, view: Literal["top", "front", "right"]) -> bytes:
        """Read a station-verified rendered view in the same local session."""
        if view not in ("top", "front", "right"):
            raise ValueError("Unknown rollout view")
        with self._open("GET", "/v1/rollouts/" + self._review_id(rollout_id) + "/views/" + view) as response:
            data = response.read((64 << 20) + 1)
        return self._checked(data, 0 < len(data) <= 64 << 20)

    def review_rollout(self, id: str) -> Dict[str, Any]:
        result = self.call("POST", "/v1/plans", dict(rollout_id=self._review_id(id), execute=False))
        plan = result.get("plan")
        return self._checked(result, isinstance(plan, dict) and plan.get("rollout_id") == id
                             and plan.get("version") == "roborun.plan/1")

    def rollout_diff(self, id: str) -> Dict[str, Any]:
        result = self.call("GET", "/v1/rollouts/" + self._review_id(id) + "/diff")
        return self._checked(result, result.get("schema") == "roborun.diff/1"
                             and result.get("rollout_id") == id and isinstance(result.get("metrics"), dict)
                             and isinstance(result.get("references"), list) and isinstance(result.get("samples"), list)
                             and result.get("outcome") in ("verified", "unverified", "aborted", "diverged")
                             and (result["outcome"] != "verified" or result["samples"]))

    def heartbeat(self, task_id: str, seq: int) -> Dict[str, Any]:
        if type(seq) is not int or not 0 <= seq < 2**53:
            raise ValueError("Invalid sequence")
        result = self.call("POST", "/v1/tasks/" + self._review_id(task_id) + "/heartbeat", dict(seq=seq))
        return self._checked(result, type(result.get("seq")) is int and result["seq"] == seq
                             and result.get("status") in ("running", *TERMINAL))

    @contextmanager
    def supervise(self, task_id: str) -> Iterator[None]:
        """Keep a reviewed task leased within this scope. Never retry a lost lease."""
        stop = threading.Event()
        with self._lease_lock:
            self._contexts.add(stop)

        def renew():
            seq = 1
            while not stop.wait(.08):
                try:
                    if self.heartbeat(task_id, seq)["status"] in TERMINAL:
                        return
                    seq += 1
                except RobotError:
                    return

        worker = threading.Thread(target=renew, daemon=True)
        try:
            if self.heartbeat(task_id, 0)["status"] not in TERMINAL:
                worker.start()
            yield
        finally:
            stop.set()
            if worker.is_alive():
                worker.join(.35)
            with self._lease_lock:
                self._contexts.discard(stop)

    def invoke_tool(self, name: str, arguments: Dict[str, Any]) -> Dict[str, Any]:
        """Local MCP adapter. Use only fixed SDK methods and this handle's session."""
        fields = {"capabilities": "", "telemetry": "", "rollout": "job_id views fps request_id",
                  "rollout_status": "id", "rollout_diff": "id", "review_rollout": "rollout_id execute",
                  "heartbeat": "task_id seq", "execute_plan": "plan_id approve trajectory_digest",
                  "cancel_plan": "plan_id"}
        if name not in fields or type(arguments) is not dict or set(arguments) != set(fields[name].split()):
            raise ValueError("Invalid tool arguments")
        if "plan_id" in arguments:
            self._review_id(arguments["plan_id"])
        if name == "review_rollout":
            if arguments["execute"] is not False:
                raise ValueError("Review only")
            return self.review_rollout(arguments["rollout_id"])
        if name == "execute_plan":
            checksum = arguments["trajectory_digest"]
            if arguments["approve"] is not True or not isinstance(checksum, str) or not re.fullmatch("[a-f0-9]{64}", checksum):
                raise ValueError("Explicit approval and digest required")
        if name == "rollout" and (type(arguments["views"]) is not list or type(arguments["request_id"]) is not str):
            raise ValueError("Invalid render arguments")
        return getattr(self, name)(**arguments)

    def tools(self) -> ToolCatalog:
        """Read local tool schemas and SDK examples."""
        return self.call("GET", "/v1/tools")

    def capabilities(self) -> Dict[str, Any]:
        """Discover T701 providers and features. Older servers raise RobotError (404)."""
        return self.call('GET', '/v1/capabilities')

    def clear_fault(self, side: Literal['left', 'right'], fault_id: Optional[str] = None,
                    instance: Optional[str] = None) -> Dict[str, Any]:
        """Acknowledge one recovered fault, matching the observed controller and fault."""
        if side not in ('left', 'right'):
            raise ValueError('Expected left or right')
        if instance is None or fault_id is None:
            state = self.call("GET", "/v1/status")
            if instance is None:
                instance = state.get('instance')
            if fault_id is None:
                fault_id = (state.get('manipulator') or {}).get(side, {}).get('fault_id')
        if not instance or not fault_id:
            raise ValueError('No matching controller and fault available')
        return self.call('POST', '/v1/faults/clear', dict(side=side, expected_id=fault_id, instance=instance))

    def telemetry(self, kind: str = 'latest', **params: Any) -> Dict[str, Any]:
        """Fetch latest feedback or history with optional seconds, end and raw parameters."""
        if kind not in ('latest', 'history'):
            raise ValueError('Expected latest or history')
        query = '?' + urllib.parse.urlencode(params) if params else ''
        return self.call('GET', '/v1/telemetry/' + kind + query)

    def export_telemetry(self, format: str = 'csv', **params: Any) -> bytes:
        """Download a CSV, JSONL or actions export as bytes."""
        if format not in ('csv', 'jsonl', 'actions'):
            raise ValueError('Expected csv, jsonl or actions')
        return self._bytes('/v1/telemetry/export?' + urllib.parse.urlencode(dict(format=format, **params)))

    def stream_telemetry(self, timeout: Optional[float] = None) -> Iterator[Dict[str, Any]]:
        """Yield SSE samples. Use contextlib.closing when exiting early. Timeout applies per read."""
        with self._open('GET', '/v1/telemetry/stream', headers={'Accept': 'text/event-stream'},
                        timeout=max(30., self.timeout) if timeout is None else timeout) as stream:
            for line in stream:
                if line.startswith(b'data:'):
                    try:
                        yield json.loads(line[5:])
                    except ValueError:
                        raise RobotError(200, 'not_json', 'Invalid telemetry sample') from None

    def plan(self, prompt: str, provider: str | None = None, consent: bool = False,
             execute: bool = False, **params: Any) -> Dict[str, Any]:
        """Preview a plan. Paid providers require consent. Only direct plans support immediate execution."""
        body = dict(prompt=prompt, consent=consent, execute=execute, **params)
        if provider is not None:
            body["provider"] = provider
        return self.call('POST', '/v1/plans', body)

    def execute_plan(self, plan_id: str, **params: Any) -> Dict[str, Any]:
        """Approve a reviewed, unexpired plan once from the same client."""
        path = '/v1/plans/' + urllib.parse.quote(plan_id, safe='') + '/execute'
        result = self.call('POST', path, {'approve': True, **params})
        if 'trajectory_digest' in params:
            plan, task = result.get('plan'), result.get('task')
            self._checked(result, isinstance(plan, dict) and plan.get('id') == plan_id
                          and plan.get('trajectory_digest') == params['trajectory_digest']
                          and isinstance(task, dict) and task.get('plan_id') == plan_id
                          and isinstance(task.get('id'), str) and re.fullmatch('[a-f0-9]{32}', task['id']))
        return result

    def cancel_plan(self, plan_id: str) -> Dict[str, Any]:
        """Discard an outstanding preview."""
        return self.call('POST', '/v1/plans/' + urllib.parse.quote(plan_id, safe='') + '/cancel', {})

    def aggregate_dataset(self, round_id, episode_ids, parent_id=None, views=(), fps=10):
        from .dagger_export import verify
        result = self.call("POST", "/v1/datasets", dict(round_id=round_id, episode_ids=list(episode_ids),
                           parent_id=parent_id, views=list(views), fps=fps))
        return verify(result, result["id"])

    def dataset(self, dataset_id):
        from .dagger_export import identifier, verify
        return verify(self.call("GET", "/v1/datasets/" + identifier(dataset_id)), dataset_id)

    def export_dataset(self, dataset_id, out):
        from .dagger_export import identifier, export_bundle
        data = self.call("GET", "/v1/datasets/" + identifier(dataset_id) + "/bundle")
        return export_bundle(data, dataset_id, out)

    def withdraw_episode(self, episode_id):
        return self.call("POST", "/v1/datasets/withdraw", dict(episode_id=episode_id))

    def dagger_status(self) -> Dict[str, Any]:
        """Read the current episode, dataset manifest and job state."""
        from .dagger import checked
        return checked(self.call("GET", "/v1/dagger/status"))

    def dagger_transition(self, action: str, **params: Any) -> Dict[str, Any]:
        """Request one supervised episode transition. No paid consent is implied."""
        from .dagger import transition
        return transition(self, action, params)

    def health(self) -> Dict[str, Any]:
        """{ok, ...}: is Roborun answering."""
        return self.call('GET', '/v1/health')

    def status(self) -> Dict[str, Any]:
        """Profile, arms, cameras and the running task (a policy run on this computer counts as the running task)."""
        out = self.call('GET', '/v1/status')
        return self._ask_policy('merge_status', out, default=out)

    def state(self) -> Dict[str, Any]:
        """The arms now (GET /v1/robot): joints_rad, gripper (0 closed .. 1 open), tool_mm per arm, cameras, safety."""
        return self.call('GET', '/v1/robot')

    def cameras(self) -> Dict[str, Any]:
        """The robot's camera cards (GET /v1/cameras): mount, delivered image size (width, height), pinhole intrinsics,
        pose, depth availability and planning readiness per camera."""
        return self.call('GET', '/v1/cameras')

    def frame(self, camera: Camera = 'top', blur: bool = True) -> bytes:
        """Local JPEG preview. blur=True uses station defaults, which may be configurable.
        The bytes alone prove neither redaction nor capture time. Head cameras ignore blur."""
        if camera == 'head':
            return self._bytes('/v1/cameras/head.jpg')
        return self._bytes(f'/v1/cameras/{urllib.parse.quote(camera)}.jpg' + ('' if blur else '?blur=0'))

    def attested_frame(self, camera: str) -> tuple[bytes, float]:
        """Return a station-attested redacted JPEG and capture time on this host's monotonic clock."""
        simulation = self.api in SIM_APIS
        if not simulation and self.api not in ("http://127.0.0.1:8120", "http://localhost:8120"):
            raise ValueError("Image withheld: capture clock requires a local station")
        if camera not in ("top", "front", "left", "right") and not (simulation and camera == "wrist"):
            raise ValueError("Image withheld: unsupported camera")
        with self._open("GET", f"/v1/cameras/{camera}.jpg?blur=1", direct=True) as response:
            try:
                jpeg, stamp = _read_attested_frame(response)
                if simulation and (response.headers.get_all("X-RoboRun-Simulated") != ["true"]
                                   or response.headers.get_all("X-RoboRun-Frame-SHA256") != [hashlib.sha256(jpeg).hexdigest()]):
                    raise ValueError("Image withheld: invalid simulation attestation")
                return jpeg, stamp
            except (OSError, http.client.HTTPException):
                raise RobotUnavailable(0, "camera_read", "Image withheld: camera response failed", True) from None

    # ------------------------------------------------------------------------------------------------ tasks (arm profiles)
    def start(self, prompt: str, mode: Mode = 'run', arm: Optional[Arm] = None, camera: Optional[TaskCamera] = None,
              marks: Optional[Marks] = None, provider: Any = None, model: Optional[str] = None,
              options: Optional[Dict[str, Any]] = None, consent: Optional[bool] = None,
              seconds: Optional[float] = None) -> Task:
        """Start a task and return at once (status running). mode='preview' plans the motion (or runs a policy in shadow
        mode); nothing moves. camera: the camera the motion is generated from: 'top' (the overhead, the default) or a wrist
        camera ('left', 'right'), which plans its own arm. marks: boxes in frame('top') for the object to pick (target) and
        where it goes (place). provider: run a local or remote policy instead of the hosted API (e.g. 'dream', 'hold',
        'my_policy.py:Class', or a Provider); switch back by leaving provider=None (or passing 'roborun'). Raises RobotError
        code 'busy' (retryable) while another task runs."""
        effective = self._resolve_provider(provider)
        if effective is not None:
            if self._policy() is None:
                raise RobotError(400, 'invalid', 'policy runs require a local robot on this computer (127.0.0.1 / localhost)')
            from . import policy
            from .policy.provider import PolicyError
            pkw = self._policy_kwargs(model=model, options=options, consent=consent, seconds=seconds)
            try:
                run_ = policy.start(effective, prompt=prompt, arms=arm, shadow=(mode == 'preview'), **pkw)
            except PolicyError as exc:
                raise self._convert_policy_error(exc) from None
            self._policy_runs[run_.task_id] = (run_, mode, effective, pkw['model'], arm, prompt)
            return self._policy_task(task_id=run_.task_id, status='running', mode=mode, provider=effective,
                                     model=run_.runner.model or pkw['model'], arm=arm, prompt=prompt,
                                     message='Starting policy run')
        body: Dict[str, Any] = {'prompt': prompt, 'mode': mode}
        if arm:
            body['arm'] = arm
        if camera:
            body['camera'] = camera
        if marks:
            body['marks'] = dict(marks)
        return self.call('POST', '/v1/tasks', body)

    def task(self, task_id: str) -> Task:
        """One task now (GET /v1/tasks/{id}): status running, done, stopped or failed; message, moves, outcome, error_info.
        A policy run of this computer is read from its own record while Roborun's backend is down."""
        try:
            return self.call('GET', f'/v1/tasks/{urllib.parse.quote(task_id)}')
        except RobotUnavailable:
            rec = self._ask_policy('policy_record', task_id)
            view = self._ask_policy('view', rec) if rec is not None else None
            if view is not None:
                return view
            handle = self._policy_runs.get(task_id)
            if handle is not None:
                return self._policy_handle_view(handle)
            raise

    def _policy_handle_view(self, handle) -> Task:
        run_, mode, provider, model, arm, prompt = handle
        resolved_model = getattr(run_.runner, 'model', None) or model
        if run_.error is not None:
            return self._policy_task(task_id=run_.task_id, status='failed', mode=mode, provider=provider,
                                     model=resolved_model, arm=arm, prompt=prompt, message=str(run_.error))
        res = run_.result
        if res is None:
            return self._policy_task(task_id=run_.task_id, status='running', mode=mode, provider=provider,
                                     model=resolved_model, arm=arm, prompt=prompt,
                                     moves=int((getattr(run_.runner, 'counts', None) or {}).get('chunks_accepted') or 0),
                                     message='Running policy')
        if mode == 'preview' or hasattr(res, 'seam_rad_max'):
            summary = dict(res.__dict__)
            return self._policy_task(task_id=run_.task_id, status='done', mode='preview', provider=provider,
                                     model=resolved_model, arm=arm, prompt=prompt, moves=int(res.chunks),
                                     message=f'Shadow run: {res.chunks} chunks (nothing moved)', summary=summary)
        summary = dict(res.summary or {})
        return self._policy_task(task_id=res.task_id, status=res.status, mode=mode, provider=provider,
                                 model=summary.get('model') or resolved_model, arm=arm, prompt=prompt,
                                 moves=int(summary.get('chunks_accepted') or 0), message=res.message,
                                 stop_reason=res.stop_reason, summary=summary)

    def tasks(self, limit: int = 30) -> List[Task]:
        """Recent tasks, newest first."""
        return self.call('GET', f'/v1/tasks?limit={int(limit)}')['tasks']

    def live(self, task_id: str) -> Iterator[Task]:
        """The task each time it changes (and every 5 s), until it ends: the server-sent event stream of /live."""
        with self._open('GET', f'/v1/tasks/{urllib.parse.quote(task_id)}/live', headers={'Accept': 'text/event-stream'},
                        timeout=max(self.timeout, 30.0)) as stream:
            for line in stream:
                if line.startswith(b'data: '):
                    yield json.loads(line[6:])

    def wait(self, task_id: str, timeout: Optional[float] = None, on_update: Optional[Callable[[Task], None]] = None,
             poll_s: float = 1.0) -> Task:
        """Block until the task ends; returns it (status done, stopped or failed). on_update(task) runs on every change.
        Follows the live stream and falls back to polling if the stream drops. timeout: give up (TimeoutError) after this
        many seconds; the task keeps running (stop it with stop_task)."""
        handle = self._policy_runs.get(task_id)
        if handle is not None:
            return self._wait_policy(handle, timeout=timeout, on_update=on_update)
        deadline = None if timeout is None else time.monotonic() + timeout
        last = None
        try:
            for view in self.live(task_id):
                if on_update and view != last:
                    on_update(view)
                last = view
                if view.get('status') in TERMINAL:
                    return self.task(task_id)
                if deadline is not None and time.monotonic() > deadline:
                    raise TimeoutError(f'task {task_id} still running after {timeout} s')
        except RobotUnavailable:
            if self._ask_policy('policy_record', task_id) is None:
                raise                                              # a policy run is polled from its record below
        except (OSError, ValueError, RobotError):
            pass                                                   # the stream dropped: poll instead
        while True:
            view = self.task(task_id)
            if on_update and view != last:
                on_update(view)
            last = view
            if view.get('status') in TERMINAL:
                return view
            if deadline is not None and time.monotonic() > deadline:
                raise TimeoutError(f'task {task_id} still running after {timeout} s')
            time.sleep(poll_s)

    def _wait_policy(self, handle, *, timeout: Optional[float] = None,
                     on_update: Optional[Callable[[Task], None]] = None) -> Task:
        from .policy.provider import PolicyError
        run_, mode, provider, model, arm, prompt = handle
        deadline = None if timeout is None else time.monotonic() + timeout
        while True:
            remaining = None if deadline is None else max(0.0, deadline - time.monotonic())
            step = 0.05 if remaining is None else min(0.05, remaining)
            try:
                res = run_.wait(timeout=step)
            except PolicyError as exc:
                self._policy_runs.pop(run_.task_id, None)
                raise self._convert_policy_error(exc) from None
            if on_update is not None:
                import queue
                while True:
                    try:
                        ev = run_.runner.events.get_nowait()
                    except queue.Empty:
                        break
                    view = self._policy_handle_view(handle)
                    if ev.get('message') or ev.get('why') or ev.get('text'):
                        view = dict(view, message=str(ev.get('message') or ev.get('why') or ev.get('text')))
                    on_update(view)
            if res is not None:
                self._policy_runs.pop(run_.task_id, None)
                return self._policy_handle_view(handle)
            if deadline is not None and time.monotonic() >= deadline:
                raise TimeoutError(f'task {run_.task_id} still running after {timeout} s')

    def run(self, prompt: str, mode: Mode = 'run', arm: Optional[Arm] = None, timeout: Optional[float] = None,
            on_update: Optional[Callable[[Task], None]] = None, camera: Optional[TaskCamera] = None,
            marks: Optional[Marks] = None, provider: Any = None, model: Optional[str] = None,
            options: Optional[Dict[str, Any]] = None, consent: Optional[bool] = None,
            seconds: Optional[float] = None) -> Task:
        """start() then wait(): the finished task. If waiting is interrupted (Ctrl-C, timeout), the task is stopped."""
        effective = self._resolve_provider(provider)
        task = self.start(prompt, mode=mode, arm=arm, camera=camera, marks=marks, provider=provider, model=model,
                          options=options, consent=consent,
                          seconds=seconds if (seconds is not None or effective is None) else timeout)
        try:
            wait_timeout = None if (effective is not None and seconds is None) else timeout
            return self.wait(task['id'], timeout=wait_timeout, on_update=on_update)
        except BaseException:
            try:
                self.stop_task(task['id'])
            except RobotError:
                pass
            raise

    def stop_task(self, task_id: str) -> Task:
        """Stop this task; the arms hold where they are. Stopping a finished task is fine. A policy run (`roborun policy run`)
        is stopped at the arms' station by its id, the same hold, also while Roborun's backend is down; it answers 'stopping'
        until the run has closed its record (then 'stopped'). Raises RobotError code 'stop_not_confirmed' (status 503) when
        the station could not take it. Anything else that goes wrong looking for a policy run (a damaged record, a robot.json
        that is not an object) sends the Stop to Roborun's backend, as for any task."""
        handle = self._policy_runs.get(task_id)
        if handle is not None:
            handle[0].stop()
        if self._ask_policy('policy_record', task_id) is not None:
            control = self._policy()
            try:
                rec = control.stop_run(task_id)
            except control.StopNotConfirmed as exc:
                raise RobotError(503, 'stop_not_confirmed', str(exc), True) from None
            except (KeyError, IndexError) as exc:                 # a damaged record, not "no such policy run"
                return self._stop_damaged_run(task_id, exc)
            except LookupError:                                    # not a policy run after all: the backend's own Stop
                rec = None
            except Exception as exc:                               # anything else: the backend's Stop, never silence
                return self._stop_damaged_run(task_id, exc)
            if rec is not None:
                try:
                    view = self.task(task_id)
                except RobotError:
                    return self._ask_policy('view', rec, default=rec)
                if rec.get('status') == 'stopping' and view.get('status') == 'running':
                    view = dict(view, status='stopping')
                return view
        if handle is not None:
            try:
                handle[0].wait(timeout=1.0)
            except Exception:
                pass
            return self._policy_handle_view(handle)
        return self.call('POST', f'/v1/tasks/{urllib.parse.quote(task_id)}/stop', {})

    def _stop_damaged_run(self, task_id: str, exc: BaseException) -> Task:
        """A policy run whose Stop could not be worked out here: the backend's own Stop all the same, and if the backend does
        not know the task either, the Stop is not confirmed (never a quiet 'no such task' while a run may still move)."""
        try:
            return self.call('POST', f'/v1/tasks/{urllib.parse.quote(task_id)}/stop', {})
        except RobotError:
            raise RobotError(503, 'stop_not_confirmed', f'the Stop of policy run {task_id} could not be sent to the arms\' '
                             f'station ({exc!r}); use roborun stop, or the arm\'s power switch if anything moves',
                             True) from None

    def recording(self, task_id: str) -> Dict[str, Any]:
        """What the cameras recorded during the task: frame counts (frames are numbered from 0) and frame URLs."""
        return self.call('GET', f'/v1/tasks/{urllib.parse.quote(task_id)}/recording')

    def history(self, limit: int = 50, *, kind: Optional[str] = None, provider: Optional[str] = None,
                q: Optional[str] = None) -> Dict[str, Any]:
        """Local run history (prompts, heating, positioning and recording summaries), queried directly from disk on
        loopback or via GET /v1/history."""
        if self._policy() is not None:
            from . import history as hist
            runtime = (self._policy_defaults.get('runner_kw') or {}).get('runtime')
            return hist.list_history(runtime, limit=limit, kind=kind, provider=provider, q=q)
        params = {'limit': str(int(limit))}
        if kind:
            params['kind'] = kind
        if provider:
            params['provider'] = provider
        if q:
            params['q'] = q
        return self.call('GET', '/v1/history?' + urllib.parse.urlencode(params))

    def task_telemetry(self, task_id: str) -> Dict[str, Any]:
        """Full prompt, heating (°C), positioning (joints & tool XYZ) and camera recording index for one task."""
        if self._policy() is not None:
            from . import history as hist
            runtime = (self._policy_defaults.get('runner_kw') or {}).get('runtime')
            out = hist.task_detail(task_id, runtime)
            if out is None:
                raise RobotError(404, 'not_found', f'no local task {task_id}')
            return out
        return self.call('GET', f'/v1/tasks/{urllib.parse.quote(task_id)}/telemetry')

    def recent_telemetry(self, hours: float = 24.0, limit: int = 500) -> Dict[str, Any]:
        """Continuous local robot heating and positioning telemetry over the last `hours`."""
        if self._policy() is not None:
            from . import history as hist
            runtime = (self._policy_defaults.get('runner_kw') or {}).get('runtime')
            return hist.recent_telemetry(runtime, hours=hours, limit=limit)
        return self.call('GET', f'/v1/telemetry/recent?hours={float(hours)}&limit={int(limit)}')

    def clip(self, task_id: str) -> NoReturn:
        """Removed: always raises RobotError (status 410, code 'removed', not retryable) and asks the robot for nothing.

        It existed in 0.1.20261119203708 and was removed in the next release. What the cameras saw during the task is
        recording(task_id). Kept so a program written for the older release gets this message, not an AttributeError."""
        raise RobotError(410, 'removed', f'Robot.clip() was removed in 0.1.20261119224249. '
                                         f'What the cameras saw during task {task_id}: Robot.recording({task_id!r}).')

    # ------------------------------------------------------------------------------------------------ humanoid profiles
    def body_move(self, prompt: str, duration_s: int = 4) -> Dict[str, Any]:
        """A humanoid profile's move (POST /v1/body/move): 202 with the move; follow it with body_move_status(id)."""
        return self.call('POST', '/v1/body/move', {'prompt': prompt, 'duration_s': duration_s})

    def body_move_status(self, move_id: str) -> Dict[str, Any]:
        """One move now (GET /v1/body/moves/{id}): status running, done, stopped or failed; stage; played (odometry_start,
        odometry_end, played_s, stopped); deferred (parts of the prompt left for a next move); error {code, message}."""
        return self.call('GET', f'/v1/body/moves/{urllib.parse.quote(move_id)}')

    def body_run(self, prompt: str, duration_s: int = 4, timeout: Optional[float] = 180.0,
                 on_update: Optional[Callable[[Dict[str, Any]], None]] = None, poll_s: float = 0.5) -> Dict[str, Any]:
        """body_move() then wait until the move ends: the finished move (status done, stopped or failed). on_update(move) runs
        on every change. If waiting is interrupted (Ctrl-C, timeout: TimeoutError), the body is stopped."""
        move = self.body_move(prompt, duration_s=duration_s)
        deadline = None if timeout is None else time.monotonic() + timeout
        last = None
        try:
            while True:
                view = self.body_move_status(move['id'])
                if on_update and view != last:
                    on_update(view)
                last = view
                if view.get('status') in TERMINAL:
                    return view
                if deadline is not None and time.monotonic() > deadline:
                    raise TimeoutError(f"move {move['id']} still running after {timeout} s")
                time.sleep(poll_s)
        except BaseException:
            if (last or {}).get('status') not in TERMINAL:
                try:
                    self.stop()
                except RobotError:
                    pass
            raise

    # ------------------------------------------------------------------------------------------------ Stop
    def stop(self) -> StopResult:
        """Stop all motion now, like the Stop button. Never refused. Returns state 'stopped' or 'stopping' (an arm still
        brakes: see stop_status()). Raises RobotError code 'stop_not_confirmed' (status 503) when it could not be
        confirmed: support the arm or cut its power. A policy run stops with everything else (stopped_tasks names it); while
        Roborun's backend is down, does not answer within STOP_CONFIRM_S, or answers the Stop with anything but a 2xx JSON
        answer with no error in it (an error status, an error in the body, a broken or non-JSON reply), the policy runs on this computer are still stopped at the arms'
        station (the robot-wide hold first)."""
        def send_stop(*, fallback=False):
            answer = self.call('POST', '/v1/stop', {})
            if fallback and isinstance(answer, dict) and 'error' in answer:
                return answer
            if not isinstance(answer, dict) or 'error' in answer or (
                answer.get('state') not in ('stopped', 'stopping') and answer.get('confirmed') is not True
            ):
                raise RobotError(503, 'stop_not_confirmed', 'Stop not confirmed')
            return answer

        control = self._policy()
        if control is None:                                    # another computer's robot: its backend answers, as for any call
            return send_stop()
        since = _utc_now()                                     # a clock reading only: nothing is looked up first
        box, done = {}, threading.Event()

        def send():
            try:
                box['out'] = send_stop(fallback=True)  # first, before anything else is looked up
            except BaseException as exc:                       # noqa: BLE001 - handed back below
                box['exc'] = exc
            finally:
                done.set()
        threading.Thread(target=send, name='roborun-stop', daemon=True).start()
        finished = done.wait(STOP_CONFIRM_S)                # read once: the send thread may finish just after this
        exc, out = box.get('exc'), box.get('out')
        if finished and exc is None and isinstance(out, dict) and 'error' not in out:
            return self._with_stopped_runs(out, since)     # the backend confirmed it: a 2xx JSON answer with no error in it
        # anything else is not the backend taking the Stop (a Stop is never refused): the policy runs here do not need the
        # backend to move, so they are stopped at the arms' station
        backend = _stop_not_taken(finished, exc, out, STOP_CONFIRM_S)
        try:
            result = control.stop_all()
        except Exception as failed:                            # the runs could not be read or stopped: not confirmed
            if not self._running_policy_runs():
                return self._backend_stop_answer(box, done, since)
            raise RobotError(503, 'stop_not_confirmed', str(failed) or 'the arms\' station did not take the Stop',
                             True) from None
        if not result['ids']:                                  # no policy run here: the backend's own answer, as before
            return self._backend_stop_answer(box, done, since)
        message = control.stop_all_message(result, backend)
        if result['failed'] and not result['held']:
            raise RobotError(503, 'stop_not_confirmed', message, True)
        return {'state': 'stopping', 'confirmed': False, 'stopped_tasks': list(result['ids']), 'arms': {},
                'message': message}

    def _backend_stop_answer(self, box, done, since) -> StopResult:
        """The backend's own answer to POST /v1/stop (waited for, within this client's timeout), or its error raised."""
        done.wait(self.timeout + 1.0)
        if not done.is_set():
            raise RobotUnavailable(0, 'not_running', f'Roborun is not answering at {self.api} (the Stop was not answered)',
                                   True)
        if 'exc' in box:
            raise box['exc']
        if 'error' in box['out']:
            raise RobotError(503, 'stop_not_confirmed', 'Stop not confirmed')
        return self._with_stopped_runs(box.get('out'), since)

    def _with_stopped_runs(self, out, since):
        """The backend's Stop answer, with the policy runs this Stop stopped (closed or not) in stopped_tasks."""
        runs = self._ask_policy('stopped_since', since, default=[]) or []
        runs = [r for r in runs if isinstance(r, str)]
        if runs and isinstance(out, dict):
            out = dict(out, stopped_tasks=list(dict.fromkeys(list(out.get('stopped_tasks') or []) + runs)))
        return out

    def _running_policy_runs(self) -> List[str]:
        """The ids of this computer's running policy runs; [] when there are none or they cannot be read."""
        runs = self._ask_policy('running', default=[]) or []
        return [r['id'] for r in runs if isinstance(r, dict) and isinstance(r.get('id'), str)]

    def stop_status(self) -> StopStatus:
        """Has everything stopped: state 'stopped' (confirmed), 'stopping', 'running' (a task runs) or 'moving'. A policy
        run on this computer counts as the running task."""
        out = self.call('GET', '/v1/stop/status')
        return self._ask_policy('merge_stop_status', out, default=out)
