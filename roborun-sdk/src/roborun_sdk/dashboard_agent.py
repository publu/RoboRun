"""Station-side model consent, one-shot proposals and local evidence."""

import base64
import hashlib
import json
import math
from pathlib import Path
import re
import threading
import time
import uuid

from .codex_app_server import CodexAppServer, DEFAULT_MODEL, PlannerError, PROVIDER
from .vlm import ChatEndpoint
from .dashboard_local_models import LocalModels
from .dashboard_skills import Skills, builtins as builtin_skills

FLAGS = dict(simulated=True, physical_accuracy_eligible=False)
DATA = ["jpeg", "instruction", "tools"]
PROPOSAL_TTL_S = 26.5
CAMERA_STALE_AFTER_S = .5
QWEN_MODEL = "Qwen/Qwen3-VL-2B-Instruct"
HOOKS = ("correction", "replay", "export", "train", "eval")


def save(path, data):
    temp = path.with_suffix("." + uuid.uuid4().hex)
    temp.write_text(json.dumps(data, allow_nan=False))
    temp.replace(path)


def schema(world):
    tools = []
    for name, t in world.tools.items():
        params = {}
        for k, v in t["parameters"].items():
            if isinstance(v, dict):
                params[k] = v
            else:
                unit, low, high = v
                params[k] = dict(
                    type="number",
                    unit=unit,
                    min=low,
                    max=high,
                    default=max(low, min(0, high)),
                    step=1,
                )
        tools.append(
            dict(
                name=name,
                label=t.get("label", name.replace("_", " ").title()),
                description=t.get("description", t.get("frame", name)),
                parameters=params,
            )
        )
    return tools


def camera_limit(world):
    """A station can set a stricter camera age limit, never relax the review bound."""
    limit = getattr(world, "camera_stale_after_s", CAMERA_STALE_AFTER_S)
    return limit if type(limit) in (float, int) and 0 < limit <= CAMERA_STALE_AFTER_S else CAMERA_STALE_AFTER_S


def compatible_models(world, entries=None):
    """Describe protocol compatibility only. Never probe, configure or grant access."""
    info = getattr(world, "camera_info", {})
    cameras = [name for name in world.names
               if info.get(name, {}).get("state") in (None, "streaming")]
    if entries is None:
        # Standalone world metadata has no station session or verification proof.
        entries = [
            dict(family="codex", id="planner:signed-in:" + DEFAULT_MODEL, display_name="GPT-6.3 Astra"),
            dict(family="offline", id="local:builtin:qwen3-vl-2b", display_name="Qwen3-VL-2B"),
            dict(family="byo", id="planner:custom", display_name="Your GPU endpoint"),
        ]
    defaults = {"codex": (["codex"], DEFAULT_MODEL), "offline": (["openai"], QWEN_MODEL),
                "byo": (["openai", "anthropic"], None)}
    choices = []
    for entry in entries:
        available = entry.get("cameras", cameras)
        if available:
            protocols, model = defaults[entry["family"]]
            choices.append(dict(family=entry["family"], protocols=protocols, default_model=model,
                                id=entry["id"], display_name=entry["display_name"],
                                state=entry.get("state", "not_checked"), cameras=list(available),
                                actions=list(world.tools), proposal_only=True,
                                modes=["describe", "task"] if world.tools else ["describe"]))
    return choices


REQUEST_ERRORS = {
    "key_in_request": "Keep credentials on the station. Supply only the environment variable name.",
    "invalid_request": "Check the request fields and use a current proposal.",
    "session_expired": "Station session expired. Reconnect and allow sharing again.",
    "consent_missing": "Allow sharing for the selected camera and model, then retry.",
    "model_unavailable": "Planner unavailable. Check the model connection and verify it again.",
    "camera_unavailable": "No fresh frame from the selected camera. Check the stream or select another camera.",
    "readiness_dropped": "Robot readiness changed. Wait for fresh feedback and request a new preview.",
    "revision_changed": "Robot pose, interlocks or station revision changed. Check the live readings and request a new preview.",
    "request_cancelled": "Request stopped or replaced. No proposal was created.",
    "proposal_expired": "This proposal expired. Request a new preview.",
    "invalid_proposal": "Proposal failed station validation. No action is available.",
}
READINESS_MESSAGES = {
    "feedback_stale": "Controller feedback is stale. Wait for fresh readings.",
    "controller_unavailable": "Controller unavailable. Check the station connection.",
    "camera_stale:top": "Top camera is stale. Wait for fresh top or front feedback.",
    "camera_stale:front": "Front camera is stale. Wait for fresh top or front feedback.",
    "workspace_camera_unavailable": "No workspace camera is streaming. Check top and front.",
    "arm_unready:left": "Left arm feedback is unavailable. Check diagnostics.",
    "arm_unready:right": "Right arm feedback is unavailable. Check diagnostics.",
    "moving": "Robot is moving. Wait for it to stop.",
    "monitor_unready": "Workspace monitor is not ready. Check station diagnostics.",
}


class AgentRequestError(ValueError):
    """Public error data is chosen here, never interpolated from an exception."""

    def __init__(self, code, reason=None):
        message = REQUEST_ERRORS[code]
        self.payload = dict(error_code=code, error=message)
        if code == "readiness_dropped" and isinstance(reason, str) and reason in READINESS_MESSAGES:
            self.payload.update(readiness_reason=reason, error=READINESS_MESSAGES[reason])
        super().__init__(self.payload["error"])


class RequestCancellation(threading.Event):
    """Each in-flight turn keeps its own cause through recovery and subsequent turns."""

    failure = None

    def check(self):
        if self.is_set():
            raise self.failure or AgentRequestError("request_cancelled")


class ParameterBoundsError(ValueError):
    """Only advertised fields and numeric values are safe to display."""


def validate(tools, action):
    if not isinstance(action, dict) or set(action) != {"tool", "arguments"}:
        raise ValueError
    tool = next((t for t in tools if t["name"] == action["tool"]), None)
    args = action["arguments"]
    if not tool:
        raise ParameterBoundsError("Unknown tool. Choose an advertised action.")
    fields = tool["parameters"]
    required = ", ".join(fields) or "none"
    if not isinstance(args, dict):
        raise ParameterBoundsError(f"{tool['name']}: expected an arguments object (required: {required})")
    errors = []
    missing = [k for k in fields if k not in args]
    if missing:
        errors.append("missing required arguments: " + ", ".join(missing))
    extra = args.keys() - fields.keys()
    if extra:
        # Never echo model-controlled key names, even when they look benign.
        errors.append(f"unexpected arguments: {len(extra)} unadvertised field(s)")
    if errors:
        raise ParameterBoundsError(f"{tool['name']}: {', '.join(errors)} (required: {required})")
    for k, v in args.items():
        p = tool["parameters"][k]
        types = {
            "number": (int, float),
            "integer": (int,),
            "boolean": (bool,),
            "string": (str,),
        }
        if type(v) not in types[p["type"]]:
            unit = f" in {p['unit']}" if p.get("unit") else ""
            raise ParameterBoundsError(f"{tool['name']}.{k}: expected {p['type']}{unit}")
        if "enum" in p and v not in p["enum"]:
            raise ParameterBoundsError(f"{tool['name']}.{k}: choose an advertised value")
        if type(v) in (int, float) and not (
            math.isfinite(v) and p["min"] <= v <= p["max"]
        ):
            unit = (" " + p["unit"]) if p.get("unit") else ""
            raise ParameterBoundsError(
                f"{tool['name']}.{k}: {v}{unit} is outside [{p['min']}, {p['max']}]{unit}"
            )


def tool_guidance(tools):
    lines = []
    for tool in tools:
        params = tool["parameters"]
        fields = [f"{k} ({v['type']}, {v.get('unit') or 'unitless'})" for k, v in params.items()]
        lines.append(tool["name"] + " requires " + (", ".join(fields) or "no fields"))
    if any(set(t["parameters"]) == {"dx", "dy", "dz"} for t in tools):
        lines.append("For Cartesian moves include all three numbers dx, dy, dz, even zero axes. "
                     "For vertical lifts set dx=0 and dy=0 and convert the requested upward "
                     "distance to positive dz in metres. Preserve orientation.")
    return ". ".join(lines)


def request_mode(body):
    mode = body.get("mode", "task")
    if (
        mode not in ("task", "describe")
        or type(body.get("read_only", False)) is not bool
    ):
        raise ValueError
    return "describe" if body.get("read_only") else mode


def ready_for_request(status, mode):
    if mode == "describe" and status.get("review_connected"):
        return not status["moving"]
    return status["ok"] and status["ready"]


def proposal_for_run(run, parsed):
    """Keep unsolicited tool output in the audit record only."""
    if run["mode"] == "describe":
        run["proposal_suppressed"] = parsed.get("proposal") is not None
        return None
    return parsed["proposal"]


def parse(raw, *, mode="task"):
    if mode == "describe":
        # A single Markdown JSON block is display-only. Never unwrap task output.
        block = re.fullmatch(
            r"\s*```(?:json)?[ \t]*\r?\n(.*?)\r?\n```\s*", raw, re.S | re.I
        )
        if block:
            raw = block[1]

    def unique(pairs):
        if len(dict(pairs)) != len(pairs):
            raise ValueError
        return dict(pairs)

    value = json.loads(raw, object_pairs_hook=unique)
    json.dumps(value, allow_nan=False)
    return value


def omit_invalid(run):
    """Discard untrusted model output before saving or serving, including older runs."""
    if run.get("state") == "invalid":
        raw = run.pop("raw", None)
        run.pop("parsed", None)
        run.pop("predicted_effect", None)
        run.update(raw_omitted=True, answer=None, proposal=None, error_code="invalid_proposal",
                   error=REQUEST_ERRORS["invalid_proposal"])
        run.setdefault("validation_error", REQUEST_ERRORS["invalid_proposal"])
        if isinstance(raw, str):
            data = raw.encode("utf-8", "replace")
            run.update(raw_length=len(data), raw_sha256=hashlib.sha256(data).hexdigest())
    return run


class Agent:
    def __init__(self, world, runs_dir):
        from .dashboard_catalog import Catalog

        self.w = world
        self.flags = getattr(world, "flags", FLAGS)
        world.review_agent = self
        self.artifacts_lock = threading.Lock()
        self.root = Path(
            runs_dir or Path.home() / ".local/share/roborun/runs"
        ).expanduser()
        self.root.mkdir(parents=True, exist_ok=True, mode=0o700)
        self.config = self.root / (
            "model-" + hashlib.sha256(world.profile.encode()).hexdigest()[:16] + ".json"
        )
        self.catalog = Catalog(self)
        self.model, self.selected_model = {}, None
        if self.config.is_file():
            try:
                # Old or hand-edited configuration must never echo credentials.
                stored = self.catalog.decode_request(self.config.read_bytes())
                self.catalog.validate_input(stored)
                selected = stored.pop("selected_model", None)
                stored.pop("provider", None)
                self.model = self.model_spec(stored)
                if selected == self.model["model"]:
                    self.selected_model = selected
            except (OSError, TypeError, ValueError):
                # Leave invalid files untouched and require explicit configuration.
                pass
        self.model_error = None
        self.status = "unchecked" if self.model else "unconfigured"
        self.session = None
        self.skills = Skills(world.profile)
        self.local_models = LocalModels()
        self.checked_models = []
        self.comparison_slots = threading.BoundedSemaphore(3)
        self.decision_models = {}
        self.decision_load_lock = threading.Lock()
        self.task_token = None
        self.reset()
        for path in self.root.glob("*/run.json"):
            r = json.loads(path.read_text())
            if r["profile"] == world.profile and r["state"] == "invalid":
                clean = omit_invalid(dict(r))
                if r != clean:
                    save(path, clean)
            if r["profile"] == world.profile and r["state"] in (
                "executing",
                "proposed",
            ):
                r.update(state="interrupted")
                save(path, r)

    def reset(self, *, failure=None):
        self.decision_consent = None
        self.decision_endpoint = None
        self.batch_consent = None
        self.consent = []
        self.invalidate(failure=failure)

    def expire_reviews(self):
        """Revoke all image grants on deadline, even without browser polling.

        Called under the station lock. Keep the session and verified model so
        the operator can explicitly consent again without reconnecting.
        """
        now = time.monotonic()
        if ((self.pending and now >= self.pending[1])
                or (self.comparison and now >= self.comparison["deadline"])):
            self.reset(failure=AgentRequestError("proposal_expired"))

    def invalidate(self, state="expired", *, failure=None):
        if hasattr(self, "cancel"):
            if not self.cancel.is_set():
                self.cancel.failure = failure
            self.cancel.set()
        self.cancel = RequestCancellation()
        if getattr(self, "pending", None):
            old = dict(self.pending[0], state=state)
            if failure:
                old.update(failure.payload)
            if state == "aborted":
                old.update(outcome="no motion", feedback="Review aborted before approval.")
            save(self.root / old["id"] / "run.json", old)
        self.comparing_revision = None
        self.comparison = None
        self.pending = None
        self.task_token = None
        self.token = uuid.uuid4().hex

    def revision(self):
        w = self.w
        return hashlib.sha256(
            json.dumps(
                [w.instance, w.epoch, w.sample()["qpos"], schema(w), w.names]
            ).encode()
        ).hexdigest()

    @staticmethod
    def model_spec(spec):
        if spec.get("protocol") == "codex":
            spec = dict(spec, endpoint="")
        if set(spec) != {"protocol", "model", "endpoint"}:
            raise ValueError
        return spec

    def identity(self):
        protocol = self.model.get("protocol")
        return dict(protocol=protocol, selected_model=self.selected_model,
                    provider=PROVIDER if protocol == "codex" else self.model.get("endpoint"))

    def model_status(self, spec, status, selected, diagnostic):
        codex = spec.get("protocol") == "codex"
        result = dict(spec, protocol=spec.get("protocol"), selected_model=selected,
                      provider=PROVIDER if codex else spec.get("endpoint"),
                      status=status, diagnostic=diagnostic,
                      transport="stdio" if codex else "http",
                      checked_models=list(self.checked_models))
        # CodexAppServer rejects absent or mismatched providers before returning.
        if codex and status == "ready" and selected == spec["model"]:
            result["modelProvider"] = "openai"
        return result

    def endpoint(self, config, timeout):
        if config.get("protocol") == "codex":
            return CodexAppServer(config["model"], timeout)
        url = config["endpoint"]
        key = self.catalog.credential(config)
        if (
            not isinstance(url, str)
            or (key and (key in url or key in config["model"]))
            or "?" in url
            or "#" in url
            or not re.fullmatch(r"[\w./:-]{1,160}", config["model"])
        ):
            raise ValueError
        from urllib.parse import urlsplit
        from .dashboard_catalog import PROTECTED_PORTS
        if urlsplit(url).port in PROTECTED_PORTS:
            raise ValueError
        return ChatEndpoint(
            url, config["model"], protocol=config["protocol"], key=key, timeout=timeout
        )

    def planner_call(self, spec, endpoint, context, jpeg, cancel):
        """Time real planner invocations, including Compare, never readiness vetoes."""
        started = time.monotonic()
        try:
            kwargs = {"cancel": cancel} if spec["protocol"] == "codex" else {}
            raw = endpoint.raw(context, jpeg, **kwargs)
        finally:
            elapsed = time.monotonic() - started
            with self.w.lock:
                self.catalog.record_planner(spec, elapsed * 1000)
        return raw, elapsed

    def station_status(self):
        """Sample under the station lock. A task cannot span a readiness gap."""
        try:
            s = self.w.get("/v1/status")
        except (OSError, RuntimeError, KeyError, ValueError, TypeError):
            self.reset(failure=AgentRequestError("readiness_dropped", "controller_unavailable"))
            self.session = None
            raise
        self.expire_reviews()  # The status read itself may have crossed the deadline.
        self.catalog.observed(s)
        connected = s.get("review_connected", s["ok"])
        if not connected:
            self.reset(failure=AgentRequestError("readiness_dropped", s.get("readiness_reason")))
            if "review_connected" in s:
                self.session = None
        elif not s["ok"] and (self.pending or self.token == self.task_token):
            self.invalidate(failure=AgentRequestError("readiness_dropped", s.get("readiness_reason")))
        return s

    def check_request(self, camera, mode, cancel=None):
        self.expire_reviews()
        if cancel is not None:
            cancel.check()
        if camera not in self.consent:
            raise AgentRequestError("consent_missing")
        try:
            status = self.station_status()
        except (OSError, RuntimeError, KeyError, ValueError, TypeError):
            raise AgentRequestError("readiness_dropped", "controller_unavailable") from None
        if not ready_for_request(status, mode):
            raise AgentRequestError("readiness_dropped", status.get("readiness_reason"))
        if camera not in self.consent:
            raise AgentRequestError("consent_missing")
        if cancel is not None:
            cancel.check()

    def read(self, path):
        w = self.w
        if path.startswith("/v1/runs"):
            with w.lock:
                self.expire_reviews()
        if path in ("/v1/status", "/v1/capabilities"):
            with w.lock:
                s = self.station_status()
                if self.comparing_revision and self.comparing_revision != self.revision():
                    self.invalidate(failure=AgentRequestError("revision_changed"))
                if self.comparison and self.comparison["pose_revision"] != self.revision():
                    self.comparison["stale"] = True
                if self.pending and self.pending[0]["revision"] != self.revision():
                    self.invalidate(failure=AgentRequestError("revision_changed"))
                connected = s.get("review_connected", s["ok"])
                models, catalog_etag = self.catalog.summary()
                cards = []
                samples = s.get("cameras")
                for i, name in enumerate(w.names):
                    info = getattr(w, "camera_info", {}).get(
                        name, dict(label=name, role="primary" if i == 0 else "alternate")
                    )
                    card = dict(info, id=name)
                    sample = samples.get(name) if isinstance(samples, dict) else None
                    if isinstance(sample, dict):
                        card.update({k: sample[k] for k in ("state", "age_s") if k in sample})
                    cards.append(card)
                return dict(
                    s,
                    connected=connected,
                    kind=w.kind,
                    profile=w.profile,
                    tools=schema(w),
                    compatible_models=models if connected else [],
                    catalog_etag=catalog_etag,
                    camera_stale_after_s=camera_limit(w),
                    cameras=cards,
                    sensors=w.sensors,
                    preview_supported=callable(getattr(w, "preview", None)),
                    stop=w.get("/v1/stop/status"),
                    execution="running" if w.running() else "idle",
                    pending_proposal_id=self.pending[0]["proposal_id"]
                    if self.pending
                    else None,
                    revision=self.revision(),
                    plans=True,
                    body_move=w.kind == "rover",
                )
        if path == "/v1/agent/skills":
            return dict(ok=True, builtins=builtin_skills(w), custom=self.skills.read())
        if path == "/v1/agent/local-models":
            result = self.local_models.read()
            result["servers"] = self.catalog.discovered(result["servers"])
            return result
        if path == "/v1/agent/catalog":
            return self.catalog.read()[0]
        if path == "/v1/agent/evals":
            from .dashboard_evals import leaderboard
            return leaderboard(self.root, w.profile)
        if path.startswith("/v1/agent/frames/"):
            with w.lock:
                self.expire_reviews()
                batch = self.comparison
                if not batch or path != batch["frame_url"]:
                    raise AgentRequestError("proposal_expired")
                return batch["jpeg"], batch["stamp"]
        if path == "/v1/agent/model":
            with w.lock:
                return self.model_status(self.model, self.status, self.selected_model, self.model_error)
        if path == "/v1/runs":
            runs = []
            for p in self.root.glob("*/run.json"):
                r = omit_invalid(json.loads(p.read_text()))
                if r["profile"] == w.profile:
                    runs.append(
                        {
                            k: r.get(k)
                            for k in (
                                "proposal",
                                "parent_id",
                                "protocol", "provider", "selected_model",
                                "id",
                                "created",
                                "instruction",
                                "state",
                                "error_code", "validation_error", "raw_omitted",
                                "outcome",
                                "simulated",
                                "physical_accuracy_eligible",
                            )
                        }
                    )
            return dict(runs=sorted(runs, key=lambda r: r["created"], reverse=True))
        match = re.fullmatch(
            r"/v1/runs/([a-f0-9]{32})(?:/frames/(before|during|after)\.jpg)?", path
        )
        if match:
            folder = self.root / match[1]
            r = omit_invalid(json.loads((folder / "run.json").read_text()))
            if r["profile"] != w.profile:
                raise ValueError
            if match[2]:
                frame = r["frames"][match[2]]
                data = (folder / (match[2] + ".jpg")).read_bytes()
                if hashlib.sha256(data).hexdigest() != frame["sha256"]:
                    raise RuntimeError
                return data, frame["stamp"]
            r["artifacts"] = {
                op: json.loads((folder / (op + ".json")).read_text())
                for op in ("export", "train", "eval")
                if (folder / (op + ".json")).exists()
            }
            return r
        match = re.fullmatch(r"/v1/cameras/([^/]+)\.jpg", path)
        if match and match[1] in w.names:
            return w.frame(match[1])
        return w.get(path)

    def delete_skill(self, skill_id, session):
        with self.w.lock:
            if not session or session != self.session:
                raise AgentRequestError("session_expired")
            return self.skills.change(delete=skill_id)

    def route(self, path, b, session, client=None):
        w = self.w
        if b is None:
            return self.read(path)
        if path == "/v1/stop":
            self.cancel.set()
            if getattr(w, "commissioned", False):
                return w.stop()
            with w.lock:
                stopped = w.post(path, b, client)
                self.invalidate("aborted")
                self.reset()
                return stopped
        hook = re.fullmatch(r"/v1/runs/([a-f0-9]{32})/(" + "|".join(HOOKS) + ")", path)
        if hook:
            if not session or session != self.session:
                raise ValueError
            handler = getattr(w, "run_operation", None)
            if not handler:
                raise ValueError
            if hook[2] == "correction":
                b = dict(b, _session=session)
            result = handler(hook[2], self.read("/v1/runs/" + hook[1]), b, **self.flags)
            if hook[2] in ("export", "train", "eval"):
                with w.lock:
                    self.catalog.history_changed()
            return result
        if not path.startswith("/v1/agent/"):
            return w.post(path, b, client)
        op = path[10:]
        if op in ("catalog/rescan", "catalog/endpoint", "catalog/check", "model", "model/check",
                  "consent", "compare", "ask"):
            with w.lock:
                if not session or session != self.session:
                    raise AgentRequestError("session_expired")
            self.catalog.validate_input(b)
            if (op in ("catalog/check", "model") and set(b) == {"id"}
                    and isinstance(b["id"], str) and b["id"].startswith("local:")):
                self.catalog.discover()
            if op == "catalog/rescan":
                if b:
                    raise ValueError
                return self.catalog.rescan(session)
        if op == "decide":
            from .dashboard_decide import decide
            return decide(self, b, session)
        if op in ("ask", "compare"):
            from .dashboard_evals import record_failure
            with w.lock:
                if not session or session != self.session:
                    raise AgentRequestError("session_expired")
                specs = [self.model] if op == "ask" else (self.batch_consent or {}).get("models", [])
            try:
                return self._request(op, b, session)
            except AgentRequestError as exc:
                if exc.payload["error_code"] in ("readiness_dropped", "model_unavailable", "revision_changed"):
                    for spec in specs:
                        record_failure(self, spec, b, exc.payload["error_code"])
                raise
        return self._request(op, b, session)

    def _request(self, op, b, session):
        w = self.w
        path = "/v1/agent/" + op
        catalog_id = None
        with w.lock:
            if op == "session":
                self.catalog.validate_input(b)
                self.checked_models.clear()
                self.catalog.clear_checks()
                self.reset()
                self.session = uuid.uuid4().hex
                return dict(session=self.session)
            if not session or session != self.session:
                raise AgentRequestError("session_expired")
            self.expire_reviews()
            if op == "disconnect":
                self.reset()
                self.session = None
                return dict(disconnected=True)
            if op == "select":
                from .dashboard_compare import select
                return select(self, b)
            if op == "skills":
                return self.skills.change(body=b)
            if op == "catalog/endpoint":
                return self.catalog.save_endpoint(b)
            if op == "catalog/check":
                if set(b) != {"id"}:
                    raise ValueError
                catalog_id = b["id"]
                b = self.catalog.resolve(catalog_id)
                credential_name = self.catalog.key_env(b)
                op = "model/check"
            if op == "model":
                by_id = set(b) == {"id"}
                b = self.catalog.resolve(b["id"]) if by_id else self.model_spec(b)
                self.endpoint(b, 5)
                self.reset()
                save(self.config, b)
                # Reuse only the exact station-verified spec in this session.
                # Sharing was cleared above. Codex also verifies every turn.
                cached = (by_id or b != self.model) and b in self.checked_models
                self.model = b
                self.selected_model = b["model"] if cached else None
                self.model_error = None
                self.status = "ready" if cached else "unchecked"
                return self.read(path)
            if op == "consent":
                self.reset(failure=AgentRequestError("consent_missing"))
                if not isinstance(b["cameras"], list):
                    raise ValueError
                if "decision_backend" in b:
                    # Local classifier consent never authorizes the configured planner.
                    if (set(b) != {"decision_backend", "cameras", "data", "simulated"}
                            or b["decision_backend"] not in ("clip", "vlm")
                            or len(b["cameras"]) != 1 or b["cameras"][0] not in w.names
                            or b["data"] != ["jpeg", "instruction", "queries"]
                            or b["simulated"] is not self.flags["simulated"]):
                        raise ValueError
                    self.decision_consent = (b["decision_backend"], b["cameras"][0])
                    return dict(b)
                if b["cameras"] and "models" in b:
                    from .dashboard_compare import grant
                    return grant(self, b)
                if b["cameras"]:
                    if (
                        b["data"] != DATA
                        or not set(b["cameras"]) <= set(w.names)
                        or not self.model
                    ):
                        raise ValueError
                    codex = self.model.get("protocol") == "codex"
                    agreed = b.get("model")
                    if codex and isinstance(agreed, dict):
                        agreed = dict(agreed, endpoint="")
                    if (codex or not self.flags["simulated"]) and (
                        len(b["cameras"]) != 1 or agreed != self.model
                        or b.get("simulated") is not self.flags["simulated"] or self.status != "ready"
                    ):
                        raise ValueError
                    self.consent = b["cameras"]
                    # Even on simulations, local image scoring needs an explicit
                    # grant for this exact checked model and this one camera.
                    if (agreed == self.model and len(self.consent) == 1
                            and b.get("simulated") is self.flags["simulated"] and self.status == "ready"):
                        self.decision_endpoint = self.model.copy()
                return dict(cameras=self.consent, data=DATA if self.consent else [])
            if getattr(w, "commissioned", False):
                if op == "preview":
                    return w.manual(b)
                if op == "attend":
                    return w.attend(b)
                if op in ("approve", "reject"):
                    return w.decision(op, b)
            if op in ("approve", "reject"):
                return self.decide(op, b)
            if op in ("ask", "compare"):
                if op == "compare":
                    from .dashboard_compare import authorized, compare
                    specs = authorized(self, b)
                elif self.batch_consent:
                    raise AgentRequestError("consent_missing")
                mode = request_mode(b)
                camera = b.get("camera", w.names[0])
                if (not isinstance(camera, str) or camera not in w.names
                        or not isinstance(b.get("instruction"), str)
                        or len(b["instruction"]) > 4096 or not b["instruction"].strip()):
                    raise AgentRequestError("invalid_request")
                self.check_request(camera, mode)
                if op == "compare":
                    self.batch_consent["used"] = True
                self.invalidate()
                self.task_token = self.token if mode == "task" else None
                revision = self.revision()
                if op == "compare":
                    self.comparing_revision = revision
                tools = schema(w)
            elif op != "model/check":
                raise ValueError
            candidate = op == "model/check" and bool(b)
            spec = self.model_spec(b) if candidate else self.model
            codex = spec.get("protocol") == "codex"
            token, cancel = self.token, self.cancel
            if op != "compare":
                endpoint = self.endpoint(spec, 120 if op == "ask" else (30 if codex else 5))
        if op == "model/check":
            error = None
            started = time.monotonic()
            try:
                ready = (endpoint.check(cancel)["selected_model"] == endpoint.model
                         if codex else endpoint.raw({}, None, check=True))
            except PlannerError as exc:
                error, ready = str(exc), False
            except (RuntimeError, AttributeError, OSError):
                ready = False
            elapsed = (time.monotonic() - started) * 1000
            with w.lock:
                cancel.check()
                if session != self.session or token != self.token:
                    raise AgentRequestError("request_cancelled")
                if catalog_id and (self.catalog.resolve(catalog_id) != spec
                                   or self.catalog.key_env(spec) != credential_name):
                    raise AgentRequestError("request_cancelled")
                self.catalog.record_planner(spec, elapsed, bool(ready))
                status = "ready" if ready else "unavailable"
                selected = spec["model"] if ready else None
                if spec in self.checked_models:
                    self.checked_models.remove(spec)
                if ready:
                    self.checked_models.append(spec.copy())
                    self.checked_models = self.checked_models[-12:]
                if catalog_id:
                    if not ready and spec == self.model:
                        self.status, self.selected_model, self.model_error = status, None, error
                        self.reset()
                    return self.catalog.lookup(catalog_id)
                if candidate:
                    return self.model_status(spec, status, selected, error)
                self.status, self.selected_model, self.model_error = status, selected, error
                if not ready:
                    self.reset()
                save(self.config, dict(self.model, **self.identity()))
                return self.read("/v1/agent/model")
        try:
            jpeg, stamp = w.frame(camera)
        except (OSError, RuntimeError, ValueError):
            cancel.check()
            with w.lock:
                if self.cancel is cancel:
                    self.comparing_revision = None
            raise AgentRequestError("camera_unavailable") from None
        with w.lock:
            self.check_request(camera, mode, cancel)
            if token != self.token:
                raise AgentRequestError("request_cancelled")
        context = dict(
            instruction=b["instruction"],
            camera=camera,
            tools=tools,
            **self.flags,
            response_instructions=(
                "You are a robot planner. Respond with one JSON object only, no markdown. "
                "For a motion command select the matching tool and provide this structure: "
                '{"answer":"explanation","proposal":{"tool":"name from tools","arguments":{"exact parameter name":numeric_value}},"predicted_effect":"expected physical change"}. '
                "Include ALL required arguments, including zeros, using exact field names, types "
                "and units. No extra keys. Do not claim execution. "
                + tool_guidance(tools) + ". "
                + "Only for a question or unsupported command use null for proposal."
            ),
        )
        if mode == "describe":
            context["response_instructions"] = (
                "Describe the visible scene only. Do not suggest or plan motion. "
                "Return a JSON object with a descriptive answer string and a null proposal."
            )
        if op == "compare":
            try:
                return compare(self, specs, context, mode, revision, jpeg, stamp, cancel)
            finally:
                with w.lock:
                    if self.cancel is cancel:
                        self.comparing_revision = None
        try:
            raw, latency = self.planner_call(spec, endpoint, context, jpeg, cancel)
        except InterruptedError:
            cancel.check()
            raise AgentRequestError("request_cancelled") from None
        except (RuntimeError, OSError) as exc:
            with w.lock:
                cancel.check()
                if token == self.token:
                    self.status = "unavailable"
                    if spec in self.checked_models:
                        self.checked_models.remove(spec)
                    self.model_error = str(exc) if isinstance(exc, PlannerError) else None
                    self.reset()
            raise AgentRequestError("model_unavailable") from None
        with w.lock:
            self.check_request(camera, mode, cancel)
            if token != self.token:
                raise AgentRequestError("request_cancelled")
            if revision != self.revision():
                raise AgentRequestError("revision_changed")
            self.status = "ready"
            rid = uuid.uuid4().hex
            folder = self.root / rid
            folder.mkdir()
            r = dict(
                id=rid,
                created=time.time(),
                profile=w.profile,
                camera=camera,
                instruction=b["instruction"],
                model=self.model, latency_s=latency,
                **self.identity(),
                tools=tools,
                raw=raw,
                mode=mode,
                parsed=None,
                answer=None,
                proposal=None,
                revision=revision,
                state="answered",
                outcome="unknown",
                frames={},
                **self.flags,
            )
            self.frame(r, "before", jpeg, stamp)
            if not self.flags["simulated"]:
                r["motion_gate"] = w.motion_gate
            self.validate_reply(r, raw)
            if mode == "task" and r["proposal"]:
                return self.stage(r)
            save(folder / "run.json", r)
            return r

    def validate_reply(self, r, raw):
        w, mode, tools = self.w, r["mode"], r["tools"]
        try:
            parsed = r["parsed"] = parse(raw, mode=mode)
            if not isinstance(parsed, dict):
                raise ValueError
            action = proposal_for_run(r, parsed)
            if action is not None:
                validate(tools, action)
            if not isinstance(parsed.get("answer"), str):
                raise ValueError
            r["answer"] = parsed["answer"]
            if action is None and mode == "task":
                r["predicted_effect"] = parsed.get("predicted_effect")
            if action is not None:
                w.target(action, 1)
                if (
                    not isinstance(parsed["predicted_effect"], str)
                    or not parsed["predicted_effect"].strip()
                ):
                    raise ValueError
                if callable(getattr(w, "preview", None)):
                    r["preview"] = w.preview(action)
                r.update(
                    proposal=action,
                    proposal_id=uuid.uuid4().hex,
                    predicted_effect=parsed["predicted_effect"],
                    state="proposed",
                )
        except ParameterBoundsError as exc:
            r.update(answer=None, validation_error=str(exc), state="invalid")
        except (ValueError, KeyError, TypeError, OverflowError, RecursionError):
            r.update(
                validation_error="Expected a scene answer or one valid action within current limits.",
                state="invalid",
            )
        omit_invalid(r)

    def frame(self, r, name, data, stamp):
        (self.root / r["id"] / (name + ".jpg")).write_bytes(data)
        r["frames"][name] = dict(
            url=f"/v1/runs/{r['id']}/frames/{name}.jpg",
            stamp=stamp,
            sha256=hashlib.sha256(data).hexdigest(),
        )

    def correct(self, parent, body):
        """Stage a human label against current pose. Only decide can execute it."""
        w = self.w
        action = body["action"]
        camera = parent["camera"]
        with w.lock:
            if (
                (self.flags["simulated"] and (parent["state"] != "done" or not parent.get("approval")))
                or (not self.flags["simulated"] and (not parent.get("proposal")
                    or (parent["state"] not in ("rejected", "blocked", "aborted")
                        and not (getattr(w, "commissioned", False) and parent.get("plan")
                                 and parent["state"] in ("done", "stopped")))))
                or parent["tools"] != schema(w)
                or camera not in w.names
                or body["_session"] != self.session
                or not self.station_status()["ready"]
                or body["revision"] != self.revision()
            ):
                raise ValueError
            validate(schema(w), action)
            for k, v in action["arguments"].items():
                spec = next(t for t in parent["tools"] if t["name"] == action["tool"])[
                    "parameters"
                ][k]
                if spec.get("step") and type(v) in (float, int):
                    steps = (v - spec["min"]) / spec["step"]
                    if abs(steps - round(steps)) > 1e-7:
                        raise ValueError
            w.target(action, 1)
            self.invalidate()
            token = self.token
        jpeg, stamp = w.frame(camera)
        with w.lock:
            if (token != self.token or not self.station_status()["ready"]
                    or body["revision"] != self.revision()):
                raise ValueError
            run = dict(
                **self.flags,
                id=uuid.uuid4().hex,
                created=time.time(),
                profile=w.profile,
                parent_id=parent["id"],
                source="operator correction",
                **{key: parent.get(key) for key in ("protocol", "provider", "selected_model")},
                original=parent["proposal"],
                instruction=parent["instruction"],
                camera=camera,
                tools=schema(w),
                proposal=action,
                proposal_id=uuid.uuid4().hex,
                revision=body["revision"],
                state="proposed",
                frames={},
                outcome="unknown",
            )
            folder = self.root / run["id"]
            folder.mkdir()
            if callable(getattr(w, "preview", None)):
                run["preview"] = w.preview(action)
            self.frame(run, "before", jpeg, stamp)
            return self.stage(run)

    def stage(self, run):
        if "protocol" not in run:
            run.update(source="operator", protocol=None, provider=None, selected_model=None)
        deadline = time.monotonic() + PROPOSAL_TTL_S
        if getattr(self.w, "commissioned", False):
            deadline = self.w.bind(run)
        save(self.root / run["id"] / "run.json", run)
        self.pending = (run, deadline)
        return run

    def decide(self, op, b):
        w = self.w
        r = self.pending[0] if self.pending else None

        def require_current():
            self.cancel.check()
            self.expire_reviews()
            if not r or not self.pending:
                raise AgentRequestError("proposal_expired")

        require_current()
        if r.get("mode") == "describe" or b != {k: r[k] for k in ("proposal_id", "revision")}:
            raise AgentRequestError("invalid_request")
        status = self.station_status()
        if status["ok"]:
            status = self.station_status()
        if not ready_for_request(status, "task"):
            error = AgentRequestError("readiness_dropped", status.get("readiness_reason"))
            if self.pending:
                self.invalidate(failure=error)
            raise error
        if self.revision() != r["revision"]:
            error = AgentRequestError("revision_changed")
            self.invalidate(failure=error)
            raise error
        require_current()
        path = self.root / r["id"] / "run.json"
        if op == "reject" or not self.flags["simulated"]:
            self.pending = None
        if not self.flags["simulated"]:
            # A review adapter can never authorize execution. A separately
            # commissioned station owns its independent approval and stop gates.
            gate = w.motion_gate
            r.update(state="rejected" if op == "reject" else "blocked", approval=False,
                     decision=op, motion_gate=gate, outcome="no motion",
                     feedback="Proposal rejected" if op == "reject" else
                     "Motion refused · " + " · ".join(gate["interlocks"]))
            save(path, r)
            try:
                self.frame(r, "after", *w.frame(r["camera"]))
            except (RuntimeError, OSError, ValueError, KeyError):
                r["feedback"] += " · Review frame unavailable"
            save(path, r)
            return r
        if op == "reject":
            r.update(state="rejected", approval=False)
            save(path, r)
            return r
        plan = w.post(
            "/v1/plans",
            dict(provider="direct", execute=False, steps=[r["proposal"]]),
            self.session,
        )["plan"]
        # Keep the unapproved record until the last dispatch check. STOP
        # signals cancellation before waiting for this station lock.
        r = dict(r, state="executing", approval=True, before=w.sample())
        save(path, r)
        w.record_camera = r["camera"]
        require_current()
        self.pending = None
        task = w.post(
            f"/v1/plans/{plan['id']}/execute", dict(approve=True), self.session
        )["task"]
        r["task_id"] = task["id"]
        w.worker.submit(self.finish, r, w.records[task["id"]], path)
        return dict(r)

    def finish(self, r, record, path):
        rows = record["rows"]
        task = record["task"]
        r.update(state=task["status"], measured=task.get("after"))
        if rows:
            mid = rows[len(rows) // 2]
            self.frame(
                r,
                "during",
                base64.b64decode(mid["front_jpeg"]),
                mid["frame_monotonic_ns"],
            )
            if r.get("parent_id"):
                record.update(
                    parent_id=r["parent_id"],
                    original=r["original"],
                    corrected=r["proposal"],
                )
            save(path.with_name("replay.json"), dict(record, **self.flags))
        if r["measured"]:
            self.frame(r, "after", *self.w.frame(r["camera"], self.w.recorder))
            if task["status"] == "done" and hasattr(self.w, "measure"):
                r.update(self.w.measure(r))
        save(path, r)
        if r.get("parent_id"):
            with self.w.lock:
                self.catalog.history_changed()
