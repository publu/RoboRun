"""Conversational proposals for a locally owned robot. No planner or policy dependency."""
from __future__ import annotations

import base64
from dataclasses import dataclass
import http.client
from io import BytesIO
from ipaddress import IPv6Address
import json
import math
import re
import threading
import time
from typing import Protocol
from urllib.parse import urlsplit
import uuid

from .attempts import OUTCOMES, fresh, tactile_state


def _json(value):
    return json.dumps(value, allow_nan=False, sort_keys=True)


def _validate_authority(authority):
    # Match the entire authority, including any port and IPv6 brackets.
    match = re.fullmatch(r"(?:\[([0-9A-Fa-f:.]+)\]|([A-Za-z0-9.-]+))(?::[0-9]+)?", authority)
    if not match:
        raise ValueError("Invalid chat authority")
    ipv6, name = match.groups()
    if ipv6:
        IPv6Address(ipv6)
        return
    name = name.removesuffix(".")
    if len(name) > 253 or any(not 1 <= len(label) <= 63 or label.startswith("-") or label.endswith("-")
                              for label in name.split(".")):
        raise ValueError("Invalid chat hostname")


class ChatEndpoint:
    """A complete Chat Completions or Messages URL. No redirects or automatic retries."""

    def __init__(self, url, model, *, key=None, protocol="openai", timeout=30):
        try:
            # urlsplit silently removes some controls before parsing.
            if not isinstance(url, str) or re.search(r"[\x00-\x20\x7f]", url):
                raise ValueError("Invalid chat endpoint")
            u = urlsplit(url)
            _validate_authority(u.netloc)
            port = u.port
        except ValueError:
            raise ValueError("Invalid chat endpoint") from None
        local = u.hostname in ("localhost", "127.0.0.1", "::1")
        if not u.hostname or u.username is not None or u.fragment or not (
                u.scheme == "https" or (local and u.scheme == "http")):
            raise ValueError("Use HTTPS or loopback HTTP without embedded credentials")
        if protocol not in ("openai", "anthropic"):
            raise ValueError("Unknown chat protocol")
        host = f"[{u.hostname}]" if ":" in u.hostname else u.hostname
        self.origin = f"{u.scheme}://{host}" + (f":{port}" if port is not None else "")
        self._url, self._key = u, key
        self.model, self.protocol, self.timeout = model, protocol, timeout

    def __call__(self, context, jpeg):
        try:
            return json.loads(self.raw(context, jpeg, reject_echo=False))
        except (TypeError, ValueError):
            raise RuntimeError("Chat transport or response error") from None

    def raw(self, context, jpeg, *, check=False, reject_echo=True):
        anthropic = self.protocol == "anthropic"
        content = [dict(type="text", text=_json(context))]
        if jpeg is not None:
            data = base64.b64encode(jpeg).decode("ascii")
            if anthropic:
                content.append(dict(type="image", source=dict(type="base64", media_type="image/jpeg", data=data)))
            else:
                content.append(dict(type="image_url", image_url=dict(url="data:image/jpeg;base64," + data)))
        body = dict(model=self.model, max_tokens=800, messages=[dict(role="user", content=content)])
        headers = {"Content-Type": "application/json"}
        if anthropic:
            headers["anthropic-version"] = "2023-06-01"
        if self._key:
            if anthropic:
                headers["x-api-key"] = self._key
            else:
                headers["Authorization"] = "Bearer " + self._key
        u = self._url
        connection = http.client.HTTPSConnection if u.scheme == "https" else http.client.HTTPConnection
        try:
            conn = connection(u.hostname, u.port, timeout=self.timeout)
        except (OSError, ValueError, http.client.HTTPException):
            raise RuntimeError("Chat connection error") from None
        try:
            if check:
                path = u.path.removesuffix("/chat/completions").removesuffix("/messages").rstrip("/") + "/models"
                conn.request("GET", path, headers=headers)
                response = conn.getresponse()
                return response.status == 200 and any(item.get("id")==self.model for item in json.loads(response.read(1048576))["data"])
            conn.request("POST", u.path + ("?" + u.query if u.query else ""), _json(body), headers)
            response = conn.getresponse()
            if response.status != 200:
                raise RuntimeError(f"Chat HTTP {response.status}")
            result = json.loads(response.read(1024 * 1024))
            if anthropic:
                message = result["content"][0]["text"]
            else:
                message = result["choices"][0]["message"]["content"]
            if not isinstance(message,str) or (reject_echo and self._key and self._key in message):
                raise ValueError
            return message
        except (OSError, http.client.HTTPException, ValueError, KeyError, IndexError, TypeError):
            raise RuntimeError("Chat transport or response error") from None
        finally:
            conn.close()


@dataclass(frozen=True)
class Snapshot:
    """revision must change on material scene, pose, owner or safety changes."""
    instance: str
    revision: str
    sensors: dict
    tools: dict  # name -> {frame: str, parameters: {name: [unit, low, high]}}
    telemetry: dict  # curated JSON, never images, credentials or raw pad samples
    ready: bool
    pads: tuple[str, ...] = ()
    tactile: dict | None = None


@dataclass(frozen=True)
class CameraFrame:
    """Evidence for this exact JPEG. Capture time uses the local monotonic clock."""
    camera: str
    jpeg: bytes
    captured_at: float
    redacted: bool


def _check_camera(sensor):
    # A live station can defer redaction evidence to the exact CameraFrame.
    # Both paths still require _checked_image before the provider is called.
    if (not isinstance(sensor, dict)
            or not (sensor.get("blurred_jpeg") is True or
                    ("blurred_jpeg" not in sensor and sensor.get("requires_frame_attestation") is True))
            or sensor.get("fresh", True) is not True or sensor.get("stale", False) is not False
            or sensor.get("connected", True) is not True or sensor.get("error")
            or sensor.get("valid", True) is not True or sensor.get("ok", True) is not True
            or sensor.get("status", "fresh") not in ("fresh", "streaming")
            or ("age_s" in sensor and not fresh(sensor["age_s"], .5))):
        raise ValueError("Camera unavailable, stale or not shareable")


def _checked_image(frame, camera):
    if (not isinstance(frame, CameraFrame) or frame.camera != camera or frame.redacted is not True
            or type(frame.captured_at) not in (float, int) or not isinstance(frame.jpeg, bytes)
            or not frame.jpeg.endswith(b"\xff\xd9")):
        raise ValueError("Missing or invalid redacted camera frame")
    try:
        from PIL import Image
    except ImportError:
        raise RuntimeError("Install Pillow to validate camera JPEGs") from None
    try:
        with Image.open(BytesIO(frame.jpeg), formats=["JPEG"]) as image:
            image.load()
    except (OSError, ValueError, Image.DecompressionBombError):
        raise ValueError("Invalid camera JPEG") from None
    if not fresh(time.monotonic() - frame.captured_at, .5):
        raise ValueError("Stale or invalid camera capture time")
    return frame.jpeg


class StopUnconfirmed(RuntimeError):
    """Owner acknowledgement is missing or standstill remains unconfirmed."""

    def __init__(self, status):
        self.status = status
        super().__init__("Stop not confirmed. Assume motion is possible. Use the physical emergency "
                         "Stop and follow the owner's emergency procedure. Support the arm or cut "
                         "power if safe. Verify standstill before approaching.")


class Port(Protocol):
    def snapshot(self) -> Snapshot: ...
    def blurred_jpeg(self, camera: str) -> CameraFrame: ...
    def execute(self, proposal: dict, expected: Snapshot, stopped: threading.Event) -> None:
        """Owner must atomically recheck preconditions and Stop, then supervise to completion."""
        ...
    def stop(self) -> dict: ...


def _observation(s):
    result = dict(instance=s.instance, revision=s.revision, sensors=s.sensors, tools=s.tools,
                  telemetry=s.telemetry, ready=s.ready)
    if s.telemetry.get("simulated") is True:
        result["simulated"] = True
    if s.pads:
        pads = tactile_state(s.tactile, s.pads)
        result["tactile"] = {key: pads[key] for key in ("status", "contact", "pad_status")}
    return json.loads(_json(result))


def _feedback(telemetry):
    """Drop free text, arrays and media blocks from historical telemetry."""
    result = {}
    for key, value in telemetry.items():
        if not key.isidentifier() or len(key) > 64:
            continue
        if type(value) in (int, float, bool):
            result[key] = value
        elif isinstance(value, dict) and "type" not in value:
            nested = _feedback(value)
            if nested:
                result[key] = nested
    return result


def _validate(tools, proposal):
    if not isinstance(proposal, dict) or set(proposal) != {"tool", "arguments"}:
        raise ValueError("Expected one tool and arguments")
    name, args = proposal["tool"], proposal["arguments"]
    if not isinstance(name, str) or name not in tools:
        raise ValueError("Unsupported action for connected robot")
    params = tools[name]["parameters"]
    if not isinstance(args, dict) or args.keys() != params.keys():
        raise ValueError("Expected exactly the advertised arguments")
    for key, (_, low, high) in params.items():
        n = args[key]
        if type(n) not in (float, int) or not low <= n <= high or not math.isfinite(n):
            raise ValueError("Argument outside robot limits")


_GUIDE = """Answer the question using the current observation and history. Distinguish feedback
from commands. No image means no current visual evidence. Null contact is unknown, never a miss.
Only operator_outcome records an operator label. Do not infer outcomes or causes without evidence. Refuse unsupported actions. Tool parameters
are [unit, minimum, maximum]. Return only JSON {"answer":"...", "proposal":null} or replace
null with {"tool":"advertised name","arguments":{"parameter":0}}. Nothing has been executed."""


class Agent:
    """Single operator thread for conversation and approval. Stop may run concurrently."""

    def __init__(self, port: Port, chat):
        self._port, self._chat = port, chat
        self._stopped = threading.Event()
        self._pending = None
        self._history = []
        self._last_capture = {}
        self._instance = None

    def replay(self):
        return json.loads(_json(self._history))

    def stop(self):
        """Latch this session before contacting the owner. Never clear an owner Stop."""
        self._stopped.set()
        self._pending = None
        try:
            status = self._port.stop()
        except StopUnconfirmed:
            raise
        except Exception:
            raise StopUnconfirmed(None) from None
        if (not isinstance(status, dict) or status.get("confirmed") is not True
                or status.get("state") != "stopped" or status.get("error")):
            raise StopUnconfirmed(status)
        return status

    def _read(self):
        s = self._port.snapshot()
        if not s.instance or not s.revision or self._instance not in (None, s.instance):
            raise RuntimeError("Robot identity changed or missing")
        self._instance = s.instance
        return s, _observation(s)

    def ask(self, question, *, share_data=False, camera=None, share_image=False, operator_outcome=None):
        """Consent applies to this turn only, including for local callables."""
        self._pending = None
        if share_data is not True or (camera is not None and share_image is not True):
            raise PermissionError("Consent required for context and any selected image")
        s, before = self._read()
        if not isinstance(question, str):
            raise ValueError("Expected a text question")
        if operator_outcome is not None and operator_outcome not in OUTCOMES:
            raise ValueError("Unknown operator outcome")
        # Replay stays local. Only validated actions and scalar feedback cross turns.
        history = []
        for row in self._history[-8:]:
            if "executed" in row:
                history.append(dict(executed=row["executed"], expert=row["expert"],
                                    stopped=row["stopped"], feedback=_feedback(row["after"]["telemetry"])))
        context = dict(instructions=_GUIDE, question=question, observation=before, camera=camera,
                       operator_outcome=operator_outcome, stopped=self._stopped.is_set(), history=history)
        simulated = getattr(self._port, "simulated", False) is True
        if simulated:
            context["simulated"] = True
            signatures = [dict(tool=k, arguments={name: "number" for name in v["parameters"]})
                          for k, v in before["tools"].items()]
            context["instructions"] = (_GUIDE.split("Return only")[0] +
                'Return JSON only. Field "answer" is a brief description. Field "proposal" is null or '
                'one of the following shapes with a numeric value in place of "number": ' +
                _json(signatures) + ". Nothing has been executed.")
        context = json.loads(_json(context))
        image = None
        if camera is not None:
            _check_camera(s.sensors.get(camera))
            frame = self._port.blurred_jpeg(camera)
            image = _checked_image(frame, camera)
            if camera in self._last_capture and frame.captured_at <= self._last_capture[camera]:
                raise ValueError("Camera capture time must increase")
            self._last_capture[camera] = frame.captured_at
        reply = json.loads(_json(self._chat(context, image)))
        if not isinstance(reply, dict) or set(reply) != {"answer", "proposal"} or not isinstance(reply["answer"], str):
            raise ValueError("Invalid chat response")
        event = dict(question=question, operator_outcome=operator_outcome, before=before, **reply)
        if simulated:
            event["simulated"] = True
        if reply["proposal"] is not None:
            _validate(before["tools"], reply["proposal"])
            if self._stopped.is_set() or s.ready is not True:
                raise RuntimeError("Stopped or not ready")
            event["preview"] = dict(action=reply["proposal"], schema=before["tools"][reply["proposal"]["tool"]],
                                    revision=s.revision, approval_id=uuid.uuid4().hex)
            if simulated:
                event["preview"]["simulated"] = True
            self._pending = (_json(event), time.monotonic())
        self._history.append({k: v for k, v in json.loads(_json(event)).items() if k != "preview"})
        return event

    def takeover(self, correction, *, record=False):
        """Replace a pending proposal with an expert preview. Active motion requires Stop."""
        pending, self._pending = self._pending, None
        if not pending or self._stopped.is_set():
            raise RuntimeError("Stopped or no pending proposal")
        if record is not True:
            raise PermissionError("Recording consent required for correction")
        raw, started = pending
        event = json.loads(raw)
        action = json.loads(_json(correction))
        tools = event["before"]["tools"]
        _validate(tools, action)
        preview = event["preview"]
        preview.update(action=action, schema=tools[action["tool"]], approval_id=uuid.uuid4().hex)
        event["expert"] = True
        self._pending = (_json(event), started)
        return preview

    def approve(self, approval_id):
        """Operator only. Consume the exact original or expert preview once."""
        pending, self._pending = self._pending, None
        if not pending or self._stopped.is_set():
            raise RuntimeError("Stopped or no pending preview")
        raw, started = pending
        event = json.loads(raw)
        if approval_id != event["preview"]["approval_id"]:
            raise PermissionError("Wrong preview")
        s, current = self._read()
        before = event["before"]
        if (s.ready is not True or time.monotonic() - started > 30 or
                any(current[k] != before[k] for k in ("revision", "tools", "sensors"))):
            raise RuntimeError("Preview expired or robot changed")
        action = event["preview"]["action"]
        _validate(current["tools"], action)
        if self._stopped.is_set():
            raise RuntimeError("Stopped")
        try:
            self._port.execute(json.loads(_json(action)), s, self._stopped)
            _, after = self._read()
        except Exception:
            self.stop()
            raise
        result = dict(before=current, proposed=event["proposal"], executed=action, after=after,
                      expert=event.get("expert", False), stopped=self._stopped.is_set(), timestamp_s=time.time())
        if event.get("simulated") is True:
            result.update(simulated=True, measurement_source="simulated")
        self._history.append(json.loads(_json(result)))
        return result

    def corrections(self):
        """Local state/action labels for review. No upload or training authority."""
        return [r for r in self.replay() if r.get("expert") and not r["stopped"]]
