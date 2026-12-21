"""Station-local discovery and review metadata. No frame capture or motion authority."""

from collections import OrderedDict, deque
from datetime import datetime, timezone
import hashlib
from importlib.util import find_spec
from ipaddress import ip_address
import json
import math
import os
from pathlib import Path
import re
import statistics
import tempfile
import threading
import time
from urllib.parse import urlsplit
import uuid

from . import codex_app_server
from .dashboard_agent import AgentRequestError, QWEN_MODEL, compatible_models
from .dashboard_local_models import _PORTS
from .vlm import ChatEndpoint

SCHEMA = "roborun.catalog/1"
ASTRA = codex_app_server.DEFAULT_MODEL
QWEN = QWEN_MODEL
PRESETS = {
    # A key name is bound to the exact provider URL and protocol, not to a URL
    # supplied by a browser that happens to know the name.
    "openai": ("OpenAI", "openai", "https://api.openai.com/v1/chat/completions",
               "OPENAI_API_KEY", "gpt-4o-mini"),
    "anthropic": ("Anthropic", "anthropic", "https://api.anthropic.com/v1/messages",
                  "ANTHROPIC_API_KEY", "claude-sonnet-4-5"),
    "openrouter": ("OpenRouter", "openai", "https://openrouter.ai/api/v1/chat/completions",
                   "OPENROUTER_API_KEY", "openai/gpt-4o-mini"),
}
_VISUAL = {"clip": ("Local CLIP", "openai/clip-vit-base-patch32"),
           "vlm": ("SmolVLM2", "HuggingFaceTB/SmolVLM2-500M-Video-Instruct")}
_CALIBRATED_VIEW = "front"
_PRIVATE_LABEL = re.compile(
    r"\b(?:[0-9a-f]{8,}|api[_ -]?key|token|secret|authorization|password|credentials?)\b|[<>]", re.I)
_NAMES = {"t701_ht": "T701-HT", "mujoco_arm": "MuJoCo arm", "mujoco_rover": "MuJoCo rover"}
_SECRET_FIELD = re.compile(r"(?:api[_-]?key|key|token|secret|authorization|password|credential)s?$", re.I)
_SECRET = re.compile(r"(?i)(?:(?<![a-z0-9])sk-[a-z0-9_-]+|bearer\s+|(?:api[_-]?key|token|secret|authorization)\s*[:=]|"
                     r"(?:https?://)[^/\s]*@|-----BEGIN .*PRIVATE KEY|gh[pousr]_[a-z0-9]{20,})")
_RESERVED = re.compile(r"\b(?:f-?al|mini-?max|dream-?labs?|s-?ol|h-?3|agent-?ic)\b", re.I)
_IDENTIFIER = re.compile(r"[A-Za-z0-9][A-Za-z0-9_.:/-]{0,159}")
_ENV = re.compile(r"[A-Z][A-Z0-9_]{0,95}")
_ENV_KEYS = {s[3] for s in PRESETS.values()}
PROTECTED_PORTS = frozenset({8080, 8100, 8120, 8140, 18135, 18139})


def _key_name(name):
    # The browser may not use discovery as a general environment variable probe.
    return (_safe(name) and _ENV.fullmatch(name) and
            (name.endswith(("_KEY", "_TOKEN")) or name + "_ENDPOINT" in os.environ))


def reject_secrets(value, keys=()):
    """Reject credential fields even under nested/extra fields. Never echo input."""
    if isinstance(value, dict):
        if _key_name(value.get("key_env")):
            keys = (*keys, value["key_env"])
        for k, v in value.items():
            if k != "key_env" and (_SECRET_FIELD.search(k) or _SECRET.search(k)):
                raise AgentRequestError("key_in_request")
            reject_secrets(v, keys)
    elif isinstance(value, list):
        for v in value:
            reject_secrets(v, keys)
    elif isinstance(value, str) and (_SECRET.search(value) or _contains_key(value, keys)):
        raise AgentRequestError("key_in_request")


def _contains_key(value, names=()):
    # Cover opaque configured credentials as well as recognizable key formats.
    return any(key and (key == value or len(key) >= 8 and key in value)
               for name in (*_ENV_KEYS, "ROBORUN_MODEL_KEY", *names) if (key := os.environ.get(name)))


def _safe(value):
    return isinstance(value, str) and not (_SECRET.search(value) or _RESERVED.search(value))


def _identifier(value):
    return _safe(value) and bool(_IDENTIFIER.fullmatch(value))


def _utc(stamp):
    if type(stamp) not in (int, float) or not 0 < stamp < 253402300799:
        return None
    now = datetime.fromtimestamp(stamp, timezone.utc)
    return now.isoformat(timespec="milliseconds").replace("+00:00", "Z")


def _signature(spec):
    return spec.get("protocol"), spec.get("endpoint", ""), spec.get("model")


def _validate_url(spec):
    """Validate without DNS, connection, credentials or following redirects."""
    endpoint = spec["endpoint"]
    if not _safe(endpoint) or len(endpoint) > 512 or not _identifier(spec["model"]):
        raise ValueError
    ChatEndpoint(endpoint, spec["model"], protocol=spec["protocol"])
    url = urlsplit(endpoint)
    if (url.port in PROTECTED_PORTS or url.port == 0 or "?" in endpoint or "#" in endpoint
            or not re.fullmatch(r"/[A-Za-z0-9._~/-]+", url.path)
            or any(part in (".", "..") for part in url.path.split("/"))):
        raise ValueError
    host = url.hostname
    if host in ("127.0.0.1", "localhost"):
        if url.port not in _PORTS:
            raise ValueError
    else:
        # Custom servers must use a remote HTTPS authority. Do not accept
        # alternate spellings of loopback, numeric shortcuts or link-local IPs.
        try:
            ip = ip_address(host)
        except ValueError:
            if (url.scheme != "https" or host.endswith(".") or host.endswith(".localhost")
                    or not re.search(r"[a-z]", host.split(".")[-1]) or host.startswith("0x")):
                raise ValueError from None
        else:
            if url.scheme != "https" or not ip.is_global:
                raise ValueError


def _configuration(body):
    if set(body) - {"preset", "protocol", "endpoint", "model", "key_env"}:
        raise ValueError
    preset = body.get("preset", "custom")
    if not isinstance(preset, str):
        raise ValueError
    preset = preset.lower().removeprefix("planner:preset:").removeprefix("planner:")
    if preset in PRESETS:
        _, protocol, endpoint, key, default = PRESETS[preset]
        if any(body.get(k, v) != v for k, v in (
                ("protocol", protocol), ("endpoint", endpoint), ("key_env", key))):
            raise ValueError
        spec = dict(protocol=protocol, endpoint=endpoint, model=body.get("model", default))
    elif preset == "custom":
        spec = {k: body[k] for k in ("protocol", "endpoint", "model")}
        key = body.get("key_env")
        if key == "":
            key = None
        if key is not None and (not _key_name(key) or key in _ENV_KEYS):
            raise ValueError
        if any(spec["endpoint"] == row[2] for row in PRESETS.values()):
            raise ValueError
    else:
        raise ValueError
    _validate_url(spec)
    return dict(spec, preset=preset, key_env=key)


def _config_path(agent):
    return agent.config.with_name(agent.config.name.replace("model-", "catalog-", 1))


def _load(path):
    try:
        items = json.loads(path.read_text())
        if not isinstance(items, list) or not all(isinstance(item, dict) for item in items):
            return {}
        reject_secrets(items)
        configs = [_configuration(item) for item in items]
        return {item["preset"]: item for item in configs}
    except (ValueError, KeyError, TypeError, OSError, RecursionError):
        return {}


def _store(path, configs):
    with tempfile.NamedTemporaryFile("w", dir=path.parent, delete=False) as out:
        tmp = Path(out.name)
        try:
            json.dump(list(configs.values()), out)
            out.close()
            os.replace(tmp, path)
        finally:
            tmp.unlink(missing_ok=True)


def _installed(repo):
    """Look for local files only. Neither import an ML runtime nor fetch a model."""
    try:
        if not all(find_spec(module) for module in ("torch", "transformers", "PIL")):
            return False
        cache = Path(os.environ.get("XDG_CACHE_HOME", Path.home() / ".cache"))
        home = Path(os.environ.get("HF_HOME", cache / "huggingface"))
        hub = Path(os.environ.get("HF_HUB_CACHE") or os.environ.get("HUGGINGFACE_HUB_CACHE") or home / "hub")
        folder = hub / ("models--" + repo.replace("/", "--"))
        ref = (folder / "refs/main").read_text().strip()
        if not re.fullmatch("[0-9a-f]{40,64}", ref):
            return False
        root = folder / "snapshots" / ref
        if not all((root / name).is_file() for name in ("config.json", "preprocessor_config.json")):
            return False
        for name in ("model.safetensors", "pytorch_model.bin"):
            if (root / name).is_file():
                return True
            index = root / (name + ".index.json")
            if index.is_file():
                shards = set(json.loads(index.read_text())["weight_map"].values())
                return bool(shards) and all(Path(s).name == s and (root / s).is_file() for s in shards)
    except (ImportError, OSError, ValueError, KeyError, TypeError, AttributeError):
        return False
    return False


def _installation():
    try:
        codex_app_server.executable()
        codex = True
    except codex_app_server.PlannerError:
        codex = False
    return dict(codex=codex, qwen=_installed(QWEN), **{k: _installed(v[1]) for k, v in _VISUAL.items()})


def _row(identifier, category, family, display, runs, *, provider=None, destination=None,
         state="not_checked", actions=(), reason=None, cameras=(), **extra):
    return dict(id=identifier, category=category, family=family, display_name=display, runs=runs,
                provider=provider, image_destination=destination, state=state, active=False,
                cameras=list(cameras), actions=list(actions), reason=reason, checked_at=None,
                requests=0, latency=dict(source="none", last_ms=None, median_ms=None, n=0),
                scope=dict(proposals_only=category in ("planner", "local"),
                           review_only=category in ("fast_check", "policy"), motor_access=False),
                **extra)


class Measurements:
    """A bounded rolling median per operation. Never mix probes and inference."""
    def __init__(self):
        self.requests = 0
        self.checked_at = self.passed = None
        self.samples = deque(maxlen=101)
        self.checks = deque(maxlen=101)

    def add(self, ms, passed=None):
        if not math.isfinite(ms) or ms < 0:
            return
        if passed is not None:
            self.checked_at, self.passed = _utc(time.time()), passed
            self.checks.append(ms)
        else:
            self.requests += 1
            self.samples.append(ms)

    def apply(self, row):
        values = self.samples or self.checks
        if values:
            row.update(checked_at=self.checked_at, requests=self.requests,
                       latency=dict(last_ms=round(values[-1], 3), median_ms=round(statistics.median(values), 3),
                                    n=len(values), source="measured", operation="request" if self.samples else "check"))
        if self.checks:
            row["check_latency_ms"] = round(self.checks[-1], 3)


def _spec(row):
    if not row.get("model") or row["category"] not in ("planner", "local"):
        return None
    if row["protocol"] == "signed_in":
        return dict(protocol="codex", model=row["model"], endpoint="")
    if row.get("endpoint"):
        return {k: row[k] for k in ("protocol", "model", "endpoint")}
    return None


def _action_title(action, tools):
    """Match the correction title in History using the saved action and units."""
    if not isinstance(action, dict):
        return None
    tool, args = action.get("tool"), action.get("arguments")
    if not _identifier(tool) or not isinstance(args, dict):
        return None
    # Never copy a free-form string argument into a catalog label.
    if any(type(v) not in (int, float) or not math.isfinite(v * 1000) for v in args.values()):
        return None
    if tool in ("left_move_cartesian", "right_move_cartesian"):
        moves = [f"{v*1000:+.1f}".removesuffix(".0").replace("-", "−") + " mm " + k[1].upper()
                 for k, v in args.items() if k in ("dx", "dy", "dz") and v]
        if moves:
            return tool.split("_")[0].capitalize() + " tool " + " · ".join(moves)
    params = {}
    if isinstance(tools, list):
        params = next((t.get("parameters") for t in tools if isinstance(t, dict) and t.get("name") == tool), {})
    parts = []
    for key, value in args.items():
        spec = params.get(key) if isinstance(params, dict) else None
        unit = spec.get("unit") if isinstance(spec, dict) else None
        if not unit:
            unit = key if key in ("mm", "cm", "deg", "degrees", "rad") else ""
            if not unit and "gripper" in tool:
                unit = "rad"
        text = str(value).removesuffix(".0")
        if unit == "rad":
            parts.append(f"{math.degrees(value):.1f}°".replace("-", "−"))
        elif unit == "m":
            parts.append(f"{value*1000:.1f}".removesuffix(".0") + " mm")
        elif unit in ("deg", "degree", "degrees"):
            parts.append(text + "°")
        elif isinstance(unit, str):
            parts.append(f"{text} {unit}".strip())
        else:
            return None
    name = tool.replace("_", " ").capitalize()
    separator = " → " if "gripper" in tool else " "
    return name + separator + ", ".join(parts) if parts else name


def _correction_title(run):
    # The correction inherits the original instruction. Its approved action
    # describes the operator's edit, even when the requested amounts differ.
    try:
        proposal = run.get("correction_action") or run.get("proposal")
        action = _action_title(proposal, run.get("tools"))
    except OverflowError:
        action = None
    for title in (action, run.get("correction_title"), run.get("correction_label"),
                  run.get("title"), run.get("label")):
        if not isinstance(title, str):
            continue
        title = " ".join(title.split()).removeprefix("Candidate · ").strip()
        if (title and len(title) <= 120 and title.isprintable() and _safe(title)
                and not _PRIVATE_LABEL.search(title) and not _contains_key(title)):
            return title


def _checkpoint_rows(policies):
    seen = set()
    def order(row):
        stamp = row.get("trained_at")
        return (row["status"] != "active", -stamp if _utc(stamp) else 0, row["run_id"])

    for p in sorted(policies, key=order):
        identifier = p["id"]
        if (not _identifier(identifier) or not _identifier(p["run_id"]) or identifier in seen
                or _contains_key(identifier) or _contains_key(p["run_id"])):
            continue
        seen.add(identifier)
        active = p["status"] == "active"
        frames = p["frame_count"]
        checkpoint = dict(id=identifier, run_id=p["run_id"], trained_at=_utc(p["trained_at"]),
                          source=p["source"], frames=frames, heldout_mse=p["mse"],
                          baseline_mse=p["baseline_mse"], vs_baseline=p["ratio_vs_baseline"],
                          trust="not_evaluated" if not frames else "too_few_frames" if frames < 30 else "evaluated")
        name = "Baseline" if identifier == "hold-v1" else "Candidate · " + (p.get("title") or identifier[:8])
        if not _safe(name):
            name = "Candidate"
        row = _row("policy:ckpt:" + identifier, "policy", "dagger", name, "station", kind="checkpoint",
                   checkpoint=checkpoint, state="in_use" if active else "not_activated",
                   actions=["open_evals"], execution="station" if active else "none")
        row["active"] = active
        yield row


def _families(eligible):
    for family, name, train, remote in (("act", "ACT", True, False), ("smolvla", "SmolVLA", True, True),
                                        ("pi0", "Pi0", False, True)):
        yield _row("policy:family:" + family, "policy", family, name, "station" if train else "cloud",
                   kind="family", checkpoint=None, execution="none", trainable=train,
                   eligible_runs=eligible, required_runs=20, endpoint_supported=remote,
                   state="train_from_runs" if train else "connect_endpoint",
                   actions=["open_history"] if train else ["set_up"],
                   reason="Corrected runs need an external trainer." if train else "Requires a policy endpoint.")


class Catalog:
    """One catalog per station profile. State mutations use the world's existing lock."""

    def __init__(self, agent):
        self.agent = agent
        self.path = _config_path(agent)
        self.saved = _load(self.path)
        self.metrics = OrderedDict()
        self.installed = _installation()
        self.local = None
        self.discovery_lock = threading.Lock()
        self.history_lock = threading.Lock()
        self.history_version = 0
        self.history_until = 0
        self.policies = None
        self.camera = None
        self.camera_info = {}
        self._changed()

    def _changed(self):
        self.version = uuid.uuid4().hex
        self.generated = _utc(time.time())

    @staticmethod
    def decode_request(data):
        """Do not discard a duplicate JSON field before screening its value."""
        def unique(pairs):
            result = dict(pairs)
            if len(result) != len(pairs):
                for key, value in pairs:
                    reject_secrets({key: value})
                raise ValueError
            return result

        try:
            body = json.loads(data, object_pairs_hook=unique)
            if not isinstance(body, dict):
                reject_secrets(body)
                raise ValueError
            return body
        except RecursionError:
            raise ValueError from None

    def validate_input(self, body):
        names = tuple(c["key_env"] for c in self.saved.values() if c["key_env"])
        try:
            reject_secrets(body, names)
        except RecursionError:
            raise ValueError from None

    def observed(self, status):
        samples = status.get("cameras")
        if isinstance(samples, list):
            samples = {v["id"]: v for v in samples if isinstance(v, dict) and isinstance(v.get("id"), str)}
        if isinstance(samples, dict):
            self.camera_info = samples

    def _camera_info(self, name):
        configured = getattr(self.agent.w, "camera_info", {}).get(name)
        live = self.camera_info.get(name)
        return {**(configured if isinstance(configured, dict) else {}),
                **(live if isinstance(live, dict) else {})}

    def _cameras(self):
        return [name for name in self.agent.w.names if _identifier(name)
                and self._camera_info(name).get("state") in (None, "streaming")]

    def _camera(self, camera):
        if camera is not None:
            if camera not in self.agent.w.names or not _identifier(camera):
                raise ValueError
            return camera
        grant = self.agent.decision_consent
        selected = grant[1] if grant else next(iter(self.agent.consent), self.camera)
        return selected if selected is not None else next(iter(self._cameras()), None)

    def _matches_fit(self, camera, cameras):
        """Restrict visual presets to the unmodified simulated arm front camera."""
        world = self.agent.w
        info = self._camera_info(camera)
        return (self.agent.flags["simulated"] is True
                and (world.profile, world.kind) == ("mujoco_arm", "arm")
                and camera == _CALIBRATED_VIEW and camera in cameras
                and isinstance(getattr(world, "cameras", None), dict)
                and world.cameras.get(camera) == _CALIBRATED_VIEW
                and getattr(world, "stock_arm_view", False) is True
                and info.get("simulated", True) is True and info.get("domain", "simulated") == "simulated")

    def matches_visual_fit(self, camera):
        return self._matches_fit(camera, self._cameras())

    def _measure(self, key, ms, checked=None):
        series = self.metrics.setdefault(key, Measurements())
        series.add(ms, checked)
        self.metrics.move_to_end(key)
        if len(self.metrics) > 512:
            self.metrics.popitem(last=False)
        self._changed()

    def record_planner(self, spec, ms, checked=None):
        self._measure(_signature(spec), ms, checked)

    def record_decision(self, backend, camera, ms, spec):
        self.camera = camera
        # Local image scoring has different timing and consent from planning.
        key = (backend, _signature(spec)) if spec is not None else backend
        self._measure(key, ms)

    def clear_checks(self):
        for metric in self.metrics.values():
            metric.passed = metric.checked_at = None
            metric.checks.clear()
        self.camera = None
        self._changed()

    def history_changed(self):
        self.history_version += 1
        self.policies = None
        self._changed()

    def _history(self):
        """Read persisted evidence on demand, outside the motion/status lock."""
        from .dashboard_evals import catalog_policies
        with self.history_lock:
            with self.agent.w.lock:
                if self.policies is not None and time.monotonic() < self.history_until:
                    return
                version = self.history_version
            rows, eligible = catalog_policies(self.agent.root, self.agent.w.profile, self.agent.flags["simulated"],
                                              title_for=_correction_title)
            result = list(_checkpoint_rows(rows)), eligible
            with self.agent.w.lock:
                if self.history_version == version:
                    if self.policies is not None and result != self.policies:
                        self._changed()
                    self.policies = result
                    # Dashboard writes invalidate immediately. Reconcile out-of-band
                    # trainer updates periodically, never on a status poll.
                    self.history_until = time.monotonic() + 15

    def discover(self, *, force=False):
        # Readers can keep using the last complete snapshot during a slow rescan.
        if not force and self.local is not None:
            return
        # Coalesce concurrent cold reads without holding the lock needed by Stop.
        with self.discovery_lock:
            if not force and self.local is not None:
                return
            servers = self.agent.local_models.read(force=force)["servers"]
            self.discovered(servers, _installation() if force else None)

    def discovered(self, servers, installed=None):
        with self.agent.w.lock:
            keys = tuple(s["key_env"] for s in self.saved.values() if s["key_env"])
            servers = [dict(s, models=[model for model in s["models"]
                                       if _identifier(model) and not _contains_key(model, keys)])
                       for s in servers if s["port"] in _PORTS]
            if ((servers != self.local and (self.local is not None or any(s["reachable"] for s in servers)))
                    or installed and installed != self.installed):
                self._changed()
            self.local = servers
            if installed:
                self.installed = installed
            return servers

    def key_env(self, spec):
        for _, protocol, url, name, _ in PRESETS.values():
            if spec.get("endpoint") == url and spec.get("protocol") == protocol:
                return name
        custom = self.saved.get("custom")
        if custom and _signature(custom) == _signature(spec) and custom["key_env"]:
            return custom["key_env"]
        if spec.get("endpoint") and os.environ.get("ROBORUN_MODEL_ENDPOINT") == spec["endpoint"]:
            return "ROBORUN_MODEL_KEY"
        return None

    @staticmethod
    def _bound(name, endpoint):
        if name in _ENV_KEYS:
            return any(name == p[3] and endpoint == p[2] for p in PRESETS.values())
        variable = "ROBORUN_MODEL_ENDPOINT" if name == "ROBORUN_MODEL_KEY" else name + "_ENDPOINT"
        return endpoint == os.environ.get(variable)

    def credential(self, spec):
        name = self.key_env(spec)
        if not name:
            return None
        # Only a station operator can bind a custom key to a destination. The
        # legacy model variable retains its own, separate endpoint binding.
        if not self._bound(name, spec["endpoint"]):
            raise AgentRequestError("model_unavailable")
        value = os.environ.get(name)
        if not value and (name in _ENV_KEYS or self.saved.get("custom", {}).get("key_env") == name):
            raise AgentRequestError("model_unavailable")
        return value

    def _planner(self, identifier, name, family, spec, cameras, *, provider=None, destination=None,
                 key=None, local=False, installed=True, **extra):
        here = local or urlsplit(spec.get("endpoint", "")).hostname in ("localhost", "127.0.0.1")
        row = _row(identifier, "local" if local else "planner", family, name,
                   "this_computer" if here else "cloud", provider=provider,
                   destination="this computer" if here else destination or provider,
                   cameras=cameras, model=spec.get("model"), endpoint=spec.get("endpoint") or None,
                   protocol="signed_in" if family == "codex" else spec.get("protocol", "openai"), **extra)
        required = dict(key_env=key, key_present=not key or bool(os.environ.get(key)), consent="per_model")
        if local:
            required["installed"] = installed
        row["requires"] = required
        metric = self.metrics.get(_signature(spec))
        if metric:
            metric.apply(row)
        scoring = self.metrics.get(("local_logprobs", _signature(spec)))
        if scoring:
            row["fast_check"] = {"backend": "local_logprobs"}
            scoring.apply(row["fast_check"])
        active = (bool(spec) and spec == self.agent.model and self.agent.status == "ready"
                  and self.agent.selected_model == spec["model"])
        if active and identifier == "planner:custom" and self._is_local(spec):
            # A manually saved alias for a detected model must not yield two active rows.
            active = False
        checked = spec in self.agent.checked_models
        if key and not required["key_present"]:
            row.update(state="key_not_set", actions=["copy_key_name"], reason="Set the key on the station.")
        elif key and not self._bound(key, spec["endpoint"]):
            row.update(state="unavailable", reason="Bind this variable to the endpoint on the station.",
                       error_code="endpoint_not_bound", actions=["set_up"])
        elif ((metric and metric.passed is False)
              or (spec == self.agent.model and self.agent.status == "unavailable" and not checked)):
            row.update(state="unavailable", actions=["check"], error_code="model_unavailable",
                       reason="The model check or request failed.")
        elif not installed and not (checked or active):
            row.update(state="not_installed", reason="Local runtime or weights not found.")
        elif local and not _spec(row):
            row.update(actions=["rescan"], reason="Start the local server and rescan.")
        elif not _spec(row):
            row.update(actions=["set_up"], reason="Configure the endpoint on the station.")
        elif active or (metric and metric.passed and checked):
            row.update(state="in_use" if active else "verified", active=active, actions=["use", "check", "compare"])
        else:
            row.update(actions=["check"])
        return row

    def _signed_in(self, cameras, model=ASTRA):
        spec = dict(protocol="codex", model=model, endpoint="")
        return self._planner("planner:signed-in:" + model, "GPT-6.3 Astra" if model == ASTRA else model,
                             "codex", spec, cameras, provider="OpenAI", installed=self.installed["codex"])

    def _preset(self, preset, cameras):
        label, protocol, endpoint, key, default = PRESETS[preset]
        current = self.agent.model
        configured = (current.get("endpoint") == endpoint and current.get("protocol") == protocol
                      and _identifier(current.get("model")))
        model = self.saved.get(preset, {}).get("model", current["model"] if configured else default)
        spec = dict(endpoint=endpoint, protocol=protocol, model=model)
        dest = "OpenRouter and the model's host" if preset == "openrouter" else label
        return self._planner("planner:preset:" + preset, label, "byo", spec, cameras,
                             provider=label, destination=dest, key=key, suggested_model=default, preset=preset)

    def _custom(self, cameras):
        custom = self.saved.get("custom")
        spec = {}
        if custom:
            spec = {k: custom[k] for k in ("protocol", "model", "endpoint")}
        elif self.agent.model.get("protocol") in ("openai", "anthropic"):
            current = self.agent.model
            try:
                _validate_url(current)
            except (ValueError, TypeError, KeyError):
                pass
            else:
                if not any(p[2] == current["endpoint"] for p in PRESETS.values()) and not self._is_local(current):
                    spec = current
        host = urlsplit(spec.get("endpoint", "")).netloc
        return self._planner("planner:custom", "Your GPU endpoint", "byo", spec, cameras,
                             provider=host or None, destination=host or None, preset="custom",
                             key=self.key_env(spec) if spec else None)

    def _is_local(self, spec):
        return spec.get("protocol") == "openai" and any(
            spec.get("endpoint") == s["endpoint"] and spec.get("model") in s["models"]
            for s in self.local or ())

    def _qwen(self, cameras):
        spec = dict(model=QWEN, protocol="openai")
        detected = {}
        for server in self.local or ():
            if QWEN in server["models"]:
                spec["endpoint"] = server["endpoint"]
                detected["port"] = server["port"]
                break
        return self._planner("local:builtin:qwen3-vl-2b", "Qwen3-VL-2B", "offline",
                             spec, cameras, key=self.key_env(spec), provider="Local", local=True,
                             installed=self.installed["qwen"] or "endpoint" in spec, **detected)

    def _local(self, cameras):
        qwen = self._qwen(cameras)
        yield qwen
        for server in self.local or ():
            port = server["port"]
            provider = {11434: "Ollama", 8000: "vLLM", 1234: "LM Studio"}[port]
            models = server["models"]
            if not models:
                offline = not server["reachable"]
                yield _row("local:server:" + str(port), "local", "offline", provider, "this_computer",
                           provider=provider, destination="this computer", port=port, model=None,
                           endpoint=server["endpoint"], protocol="openai", cameras=cameras,
                           state="not_detected" if offline else "unavailable", actions=["rescan"],
                           reason="Server not detected." if offline else "No compatible models reported.")
            for model in models:
                if model == QWEN and qwen["endpoint"] == server["endpoint"]:
                    continue
                spec = dict(model=model, protocol="openai", endpoint=server["endpoint"])
                yield self._planner(f"local:{port}:" + model, model, "offline", spec, cameras,
                                    key=self.key_env(spec), provider=provider, local=True, port=port)

    def _checkers(self, cameras, camera):
        from .dashboard_decide import preset_name
        for backend in ("predicate", "clip", "vlm"):
            visual = backend != "predicate"
            label, model = _VISUAL[backend] if visual else ("Telemetry", None)
            row = _row("checker:" + (backend if visual else "telemetry"), "fast_check",
                       backend if visual else "telemetry", label, "this_computer" if visual else "robot",
                       destination="this computer" if visual else None, backend=backend, model=model,
                       actions=["use_for_fast_check"], budget_ms=500, cameras=cameras if visual else ())
            metric = self.metrics.get(backend)
            if metric:
                metric.apply(row)
            if visual:
                loaded = self.agent.decision_models.get(backend)
                preset = preset_name(backend, loaded)
                installed = loaded is not None or self.installed[backend]
                matches = self._matches_fit(camera, cameras)
                row.update(requires=dict(consent="per_camera", installed=installed),
                           calibration=dict(calibrated=bool(preset), preset_name=preset, domain="simulated arm",
                                            view=_CALIBRATED_VIEW, applies_to_this_view=bool(matches and preset)))
                if not installed:
                    row.update(state="not_installed", actions=[], reason="Local runtime or weights not found.")
                elif not matches or not preset:
                    row.update(state="unavailable", actions=[], reason="Not calibrated for this view.")
                elif self.agent.decision_consent != (backend, camera):
                    row.update(state="needs_consent")
            else:
                row["requires"] = dict(consent="none", installed=True)
            yield row

    def _planners(self, cameras):
        actual = self.agent.model
        if (actual.get("protocol") == "codex" and actual["model"] != ASTRA and _identifier(actual["model"])):
            yield self._signed_in(cameras, actual["model"])
        yield self._signed_in(cameras)
        http = [self._preset(preset, cameras) for preset in PRESETS] + [self._custom(cameras)]
        yield from http
        # Editing a preset does not select it or hide the still-active destination.
        if (actual.get("protocol") not in ("openai", "anthropic") or self.agent.status != "ready"
                or self._is_local(actual) or any(_spec(row) == actual for row in http)):
            return
        try:
            _validate_url(actual)
        except (ValueError, TypeError, KeyError):
            return
        host = urlsplit(actual["endpoint"]).netloc
        slug = hashlib.sha256(json.dumps(_signature(actual)).encode()).hexdigest()[:16]
        yield self._planner("planner:configured:" + slug, actual["model"], "byo", actual, cameras,
                            provider=host, key=self.key_env(actual))

    def _etag(self, cameras, camera, hidden=False):
        # Stable across telemetry ticks. Include live availability but never key
        # bytes or hashes of keys. Discovery and History publish lightweight revisions.
        agent = self.agent
        keys = sorted(_ENV_KEYS | {"ROBORUN_MODEL_KEY"} | {s["key_env"] for s in self.saved.values() if s["key_env"]})
        states = [(key, bool(os.environ.get(key))) for key in keys]
        custom = self.saved.get("custom")
        bound = bool(custom and custom.get("key_env") and self._bound(custom["key_env"], custom["endpoint"]))
        loaded = {}
        if agent.decision_models:
            from .dashboard_decide import preset_name
            loaded = {k: preset_name(k, agent.decision_models[k]) for k in _VISUAL if k in agent.decision_models}
        value = [self.version, camera, cameras, hidden, states, bound, agent.decision_consent, loaded, self.installed,
                 agent.status, agent.selected_model, _signature(agent.model), agent.flags["simulated"],
                 agent.w.profile, agent.w.kind, bool(agent.w.tools), bool(getattr(agent.w, "commissioned", False)),
                 self._matches_fit(camera, cameras)]
        return 'W/"' + hashlib.sha256(json.dumps(value, sort_keys=True).encode()).hexdigest()[:32] + '"'

    def summary(self):
        cameras = self._cameras()
        rows = [next(self._planners(cameras)), self._qwen(cameras), self._custom(cameras)]
        return compatible_models(self.agent.w, rows), self._etag(cameras, self._camera(None))

    def read(self, *, camera=None, include_hidden=False):
        self.discover()
        while True:
            self._history()
            with self.agent.w.lock:
                if self.policies is not None:
                    return self._snapshot(camera, include_hidden)

    def _snapshot(self, camera, include_hidden):
        agent = self.agent
        world = agent.w
        cameras, selected = self._cameras(), self._camera(camera)
        profile = world.profile if _identifier(world.profile) else "custom"
        name = _NAMES.get(profile, profile.replace("_", " ").replace("-", " ").capitalize())
        if not _safe(name):
            name = "Custom robot"
        robot = dict(name=name, profile=profile, simulated=agent.flags["simulated"],
                     review_only=not agent.flags["simulated"] and not getattr(world, "commissioned", False),
                     cameras=cameras)
        entries, hidden = [], []

        def add(row, reason=None):
            if reason:
                hidden.append(dict(id=row["id"], category=row["category"], reason=reason))
            else:
                entries.append(row)

        missing = None if cameras else "No compatible camera is available."
        for row in self._planners(cameras):
            add(row, missing)
        for row in self._local(cameras):
            add(row, missing)
        for row in self._checkers(cameras, selected):
            add(row, missing if row["backend"] != "predicate" else None)
        policies, eligible = self.policies
        # An endpoint or its credentials can change while History is cached.
        # Check the current bindings before publishing any saved human label.
        keys = tuple(c["key_env"] for c in self.saved.values() if c["key_env"])
        for row in policies:
            label = row["display_name"].removeprefix("Candidate · ")
            if not row["active"] and _contains_key(label, keys):
                row = dict(row, display_name="Candidate · " + row["checkpoint"]["id"][:8])
            add(row)
        for row in _families(eligible):
            add(row, None if world.kind == "arm" and world.tools else "Requires an arm action schema.")
        result = dict(schema=SCHEMA, robot=robot, generated_at=self.generated,
                      entries=entries, hidden_incompatible=len(hidden))
        if include_hidden:
            result["hidden_entries"] = hidden
        return result, self._etag(cameras, selected, include_hidden)

    def lookup(self, identifier):
        if not isinstance(identifier, str):
            raise ValueError
        cameras = self._cameras()
        if not cameras:
            raise AgentRequestError("camera_unavailable")
        rows = self._local(cameras) if identifier.startswith("local:") else self._planners(cameras)
        for row in rows:
            if row["id"] == identifier:
                return row
        raise ValueError

    def resolve(self, identifier):
        row = self.lookup(identifier)
        spec = _spec(row)
        if not spec or row["state"] == "key_not_set" or row.get("error_code") == "endpoint_not_bound":
            raise AgentRequestError("model_unavailable")
        if spec["protocol"] != "codex":
            _validate_url(spec)
        return spec

    def save_endpoint(self, body):
        config = _configuration(body)
        preset = config["preset"]
        configs = dict(self.saved, **{preset: config})
        agent = self.agent
        before = [(spec, self.key_env(spec)) for spec in agent.checked_models + [agent.model]]
        _store(self.path, configs)
        self.saved = configs
        # A new key binding must not inherit a previous check or image grant.
        for spec, key in before:
            if self.key_env(spec) != key:
                if spec in agent.checked_models:
                    agent.checked_models.remove(spec)
                self.metrics.pop(_signature(spec), None)
                if spec == agent.model:
                    agent.status, agent.selected_model, agent.model_error = "unchecked", None, None
                if spec == agent.model or spec in (agent.batch_consent or {}).get("models", []):
                    agent.reset()
        self._changed()
        cameras = self._cameras()
        return self._custom(cameras) if preset == "custom" else self._preset(preset, cameras)

    def rescan(self, session):
        self.discover(force=True)
        with self.agent.w.lock:
            if session != self.agent.session:
                raise AgentRequestError("session_expired")
            cameras = self._cameras()
            return dict(entries=list(self._local(cameras)) if cameras else [])
