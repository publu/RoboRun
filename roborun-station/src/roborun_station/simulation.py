"""Loopback simulation transport. Renderers must run on their owning threads."""

import hashlib
import json
import re
import time
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, unquote
from .http import web_refusal


def serve(world, *, port=None, runs_dir=None, dashboard_port=18130):
    port = port or {"arm": 18120, "rover": 18121}.get(world.kind, 18122)
    handler = dashboard_handler(world, port, runs_dir)
    with ThreadingHTTPServer(("127.0.0.1", port), handler) as server:
        print(f"Simulation http://127.0.0.1:{port} simulated=true physical_accuracy_eligible=false", flush=True)
        server.serve_forever()


def dashboard_handler(world, port, runs_dir, assets=None):
    from roborun_sdk import dashboard_agent
    from roborun_sdk.dashboard_agent import Agent, ParameterBoundsError

    # Older compatible SDK wheels predate structured request errors.
    request_error = getattr(dashboard_agent, "AgentRequestError", ())
    simulated = getattr(world, "flags", {}).get("simulated", True)

    commissioned = getattr(world, "commissioned", False)

    def allowed(headers):
        origin = headers.get("Origin", "")
        if len(headers.get_all("Origin") or []) != 1:
            return False
        if commissioned:
            return origin == f"http://127.0.0.1:{port}"
        if origin == "https://app.roborun.app":
            return True
        if not simulated:
            return origin in (f"http://127.0.0.1:{port}", f"http://localhost:{port}")
        match = re.fullmatch(r"http://(?:127[.]0[.]0[.]1|localhost)(?::([1-9][0-9]{0,4}))?", origin)
        return bool(match and int(match[1] or 80) <= 65535)

    agent = Agent(world, runs_dir)

    thumbnails = {}
    thumbnail_lock = threading.Lock()

    class Handler(BaseHTTPRequestHandler):
        def log_request(self, code="-", size="-"):
            # Catalog filters and credentials never belong in an access log.
            path = unquote(getattr(self, "path", "").partition("?")[0])
            if path.startswith(("/v1/agent/catalog", "/v1/agent/model")):
                safe = re.fullmatch(r"/v1/agent/(catalog(?:/endpoint|/rescan|/check)?|model(?:/check)?)", path)
                self.log_message('"%s %s" %s %s', self.command, path if safe else "/v1/agent/", code, size)
            else:
                super().log_request(code, size)

        def throttle_thumbnail(self, path):
            # RTT is an untrusted hint. Only explicitly marked thumbnails
            # participate. One bounded slot per known camera on this station.
            if self.command != "GET" or not path.startswith("/v1/cameras/"):
                return False
            match = re.fullmatch(r"/v1/cameras/([^/]+)\.jpg", path)
            if not match or match[1] not in world.names:
                return False
            query = parse_qs(self.path.partition("?")[2], max_num_fields=16)
            if query.get("pip") != ["1"]:
                return False
            raw = query.get("rtt_ms", ["0"])[0]
            rtt = int(raw) if re.fullmatch("[0-9]{1,6}", raw) else 0
            self.interval_ms = min(8000, max(250, 6*rtt))
            with thumbnail_lock:
                now = time.monotonic()
                last = thumbnails.get(path)
                if last is not None and (now-last)*1000 < self.interval_ms:
                    return True
                thumbnails[path] = now
            return False

        def setup(self):
            super().setup()
            self.connection.settimeout(5)

        def respond(self, code, value):
            self.send_response(code)
            origin = self.headers.get("Origin")
            self.send_header("Vary", "Origin")
            if allowed(self.headers):
                self.send_header("Access-Control-Allow-Origin", origin)
                self.send_header(
                    "Access-Control-Allow-Headers", "Content-Type, X-RoboRun-Session, X-RoboRun-Sim-Client, If-None-Match"
                )
                self.send_header("Access-Control-Allow-Methods", "GET, POST, DELETE, OPTIONS")
                self.send_header("Access-Control-Allow-Private-Network", "true")
                self.send_header(
                    "Access-Control-Expose-Headers",
                    "ETag, X-RoboRun-Decision-Latency-Ms, X-RoboRun-Motor-Access, X-RoboRun-Measurement-Source, X-RoboRun-Pip-Interval-Ms, X-RoboRun-Frame-Age-Ms, X-RoboRun-Frame-Redacted, X-RoboRun-Capture-Monotonic-Ns, X-RoboRun-Simulated, X-RoboRun-Frame-SHA256, X-RoboRun-Physical-Accuracy-Eligible",
                )
            self.send_header("X-RoboRun-Simulated", str(simulated).lower())
            self.send_header("X-RoboRun-Physical-Accuracy-Eligible", "false")
            if self.catalog_etag is not None and code in (200, 304):
                self.send_header("Cache-Control", "no-cache")
                self.send_header("ETag", self.catalog_etag)
            else:
                self.send_header("Cache-Control", "no-store")
            if hasattr(self, "interval_ms"):
                self.send_header("X-RoboRun-Pip-Interval-Ms", str(self.interval_ms))
            if code in (204, 304):
                self.end_headers()
                return
            if isinstance(value, tuple):
                data, stamp = value
                self.send_header("X-RoboRun-Frame-Age-Ms", str((time.monotonic_ns()-stamp)/1e6))
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("X-RoboRun-Frame-Redacted", "true")
                self.send_header("X-RoboRun-Capture-Monotonic-Ns", str(stamp))
                self.send_header(
                    "X-RoboRun-Frame-SHA256", hashlib.sha256(data).hexdigest()
                )
            else:
                source = getattr(world, "source", "simulated" if simulated else "physical")
                decision = code == 200 and self.command == "POST" and self.path.split("?")[0] == "/v1/agent/decide"
                strict = "application/vnd.roborun.decision+json"
                if decision:
                    if value.get("measurement_source") == "replay":
                        source = "replay"
                    self.send_header("X-RoboRun-Decision-Latency-Ms", str(value["latency_ms"]))
                    self.send_header("X-RoboRun-Motor-Access", "false")
                    self.send_header("X-RoboRun-Measurement-Source", source)
                if decision and self.headers.get("Accept") == strict:
                    # The engine's closed schema carries no station envelope.
                    self.send_header("Content-Type", strict)
                    payload = {k: value[k] for k in ("backend", "review_only", "results", "candidate") if k in value}
                else:
                    self.send_header("Content-Type", "application/json")
                    payload = dict(value, simulated=simulated, physical_accuracy_eligible=False,
                                   measurement_source=source)
                data = json.dumps(payload, allow_nan=False).encode()
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            # Retain the two-argument respond hook used by hardware adapters.
            self.catalog_etag = None
            origin = self.headers.get("Origin")
            if self.command == "GET" and assets and not self.path.startswith("/v1/"):
                return assets.do_GET(self)
            if commissioned and not world.local_client(self, port):
                return self.respond(403, dict(error="Local operator session required"))
            if allowed(self.headers) or (not origin and self.command == "GET"
                                         and self.headers.get("Sec-Fetch-Site") == "same-origin"):
                from copy import deepcopy

                headers = deepcopy(self.headers)
                del headers["Origin"]
                del headers["Sec-Fetch-Site"]
            else:
                headers = self.headers
            refusal = web_refusal(headers, port, self.command)
            if refusal:
                return self.respond(refusal[0], dict(error=refusal[1]))
            path = unquote(self.path.split("?")[0])
            if self.command == "OPTIONS":
                return self.respond(200, {})
            try:
                if self.command == "GET" and path == "/v1/agent/catalog" and hasattr(agent, "catalog"):
                    query = parse_qs(self.path.partition("?")[2], keep_blank_values=True, max_num_fields=4)
                    if (set(query) - {"camera", "include"} or len(query.get("camera", [None])) != 1
                            or query.get("include", ["hidden"]) != ["hidden"]):
                        raise ValueError
                    value, etag = agent.catalog.read(
                        camera=query.get("camera", [None])[0], include_hidden="include" in query)
                    self.catalog_etag = etag
                    for field in self.headers.get_all("If-None-Match", []):
                        if any(tag.strip().removeprefix("W/") in ("*", etag[2:])
                               for tag in field.split(",")):
                            return self.respond(304, None)
                    return self.respond(200, value)
                if self.command == "DELETE":
                    match = re.fullmatch(r"/v1/agent/skills/([a-f0-9]{32})", path)
                    if not match or self.headers.get("Content-Length", "0") != "0":
                        raise ValueError
                    result = agent.delete_skill(match[1], self.headers.get("X-RoboRun-Session"))
                    return self.respond(200, result)
                if self.throttle_thumbnail(path):
                    return self.respond(204, None)
                body = None
                if self.command == "POST":
                    if origin and (
                        self.headers.get_content_type() != "application/json"
                        or not (
                            path.startswith(("/v1/agent/", "/v1/runs/"))
                            or path == "/v1/stop"
                        )
                    ):
                        return self.respond(403, dict(error="Dashboard route required"))
                    raw = self.rfile.read(int(self.headers["Content-Length"]))
                    if path.startswith(("/v1/agent/catalog/", "/v1/agent/model")) and hasattr(agent, "catalog"):
                        body = agent.catalog.decode_request(raw)
                    else:
                        body = json.loads(raw)
                    if not isinstance(body, dict):
                        raise ValueError
                value = agent.route(
                    path,
                    body,
                    self.headers.get("X-RoboRun-Session"),
                    self.headers.get("X-RoboRun-Sim-Client"),
                )
            except request_error as exc:
                return self.respond(400, exc.payload)
            except ParameterBoundsError as exc:
                return self.respond(400, dict(error_code="invalid_proposal", error=str(exc),
                                              validation_error=str(exc)))
            except (
                ValueError,
                TypeError,
                KeyError,
                OverflowError,
                IndexError,
                AttributeError,
            ):
                return self.respond(400, dict(error_code="invalid_request",
                                              error="Check the request fields and use a current proposal."))
            except (RuntimeError, OSError):
                return self.respond(
                    503,
                    dict(
                        error="Station or model unavailable. Check connection and retry."
                    ),
                )
            self.respond(200, value)

        do_DELETE = do_POST = do_OPTIONS = do_GET

    return Handler
