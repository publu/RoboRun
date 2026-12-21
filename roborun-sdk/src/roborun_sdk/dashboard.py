"""Serve dashboard assets and optional read-only T701 telemetry."""

import argparse
import json
from http.client import HTTPConnection, HTTPException
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import mimetypes
import re
from urllib.parse import urlsplit, urlencode


def camera_handler(base):
    """Retain the shared handler's authorization, CORS and provenance headers."""
    class CameraHandler(base):
        def respond(self, code, value):
            if code == 503 and self.command == "GET":
                match = re.fullmatch(r"/v1/cameras/(top|front|right)[.]jpg", urlsplit(self.path).path)
                if match:
                    value = dict(error=f"{match[1]} camera unavailable. Check its status or select a streaming camera.")
            return super().respond(code, value)

    return CameraHandler


def main(argv=None):
    parser = argparse.ArgumentParser(
        prog="roborun dashboard",
        description="Serve the local dashboard. Choose signed-in Codex or a compatible model "
                    "in the browser. No local model server is required for Codex.",
    )
    parser.add_argument("--port", type=int, default=18130)
    parser.add_argument("--station")
    parser.add_argument("--t701", action="store_true", help="T701 camera and proposal review, no motor control")
    parser.add_argument("--t701-commissioned", action="store_true",
                        help="Enable local on-site review and explicit operator decisions")
    parser.add_argument("--station-url", help="Dedicated local commissioned API origin")
    parser.add_argument("--camera-socket", default="~/roborun/t701/.run/camera.sock")
    parser.add_argument("--runs-dir")
    parser.add_argument("--t701-read-only", action="store_true",
                        help="Expose T701 status and camera names only from local port 8120")
    parser.add_argument("--monitor-origin", help="Additional local dashboard origin for T701 status")
    args = parser.parse_args(argv)
    if args.monitor_origin and not re.fullmatch(
        r"http://(?:127[.]0[.]0[.]1|localhost):[0-9]{1,5}", args.monitor_origin
    ):
        parser.error("Expected a loopback dashboard origin")
    if args.t701_read_only:
        if args.port == 8120 or args.station:
            parser.error("Use a separate dashboard port without --station")
        args.station = f"http://127.0.0.1:{args.port}"
    if args.station and not re.fullmatch(
        r"http://(?:127\.0\.0\.1|localhost):[0-9]{1,5}", args.station
    ):
        parser.error("Expected a loopback HTTP origin with port")
    root = Path(__file__).with_name("viewer") / "dashboard"

    class Handler(BaseHTTPRequestHandler):
        def monitor(self, path):
            origins = self.headers.get_all("Origin") or []
            if origins and origins not in (["https://app.roborun.app"], [args.monitor_origin],
                                           [args.station], [f"http://localhost:{args.port}"]):
                return self.send_error(403)
            if not origins and self.headers.get("Sec-Fetch-Site", "none") not in ("none", "same-origin"):
                return self.send_error(403)
            conn = HTTPConnection("127.0.0.1", 8120, timeout=3)
            try:
                conn.request("GET", path)
                response = conn.getresponse()
                if response.status != 200:
                    return self.send_error(502)
                raw = json.loads(response.read(2_000_000))
                if path == "/v1/status":
                    if raw["simulated"] is not False or raw["profile"] != "t701_ht":
                        return self.send_error(409)
                    value = dict(profile=raw["profile"], simulated=False, arms={}, manipulator={})
                    for side, arm in raw["arms"].items():
                        value["arms"][side] = dict(
                            ok=arm.get("ok"), error=arm.get("error"), fault=arm.get("fault"),
                            can=dict(state=arm.get("can", {}).get("state")),
                            motors=[{k: m.get(k) for k in ("id", "fresh", "fault")}
                                    for m in arm.get("motors", [])])
                        value["manipulator"][side] = dict(
                            last_error=raw.get("manipulator", {}).get(side, {}).get("last_error"))
                elif path == "/v1/cameras":
                    value = dict(cameras=[dict(id=c["id"], label=c.get("label"))
                                          for c in raw["cameras"]])
                else:
                    value = dict(read_only=True)
                data = json.dumps(value, allow_nan=False).encode()
            except (OSError, HTTPException, ValueError, KeyError, AttributeError, TypeError):
                return self.send_error(502)
            finally:
                conn.close()
            self.send_response(200)
            if origins:
                self.send_header("Access-Control-Allow-Origin", origins[0])
                self.send_header("Access-Control-Allow-Private-Network", "true")
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if self.headers.get("Host") not in [
                f"{h}:{args.port}" for h in ("127.0.0.1", "localhost")
            ]:
                return self.send_error(421)
            if args.t701_read_only and self.path in (
                "/v1/status", "/v1/cameras", "/v1/capabilities"
            ):
                return self.monitor(self.path)
            url = urlsplit(self.path)
            if url.path == "/" and args.station and not url.query:
                self.send_response(302)
                self.send_header(
                    "Location", "/?" + urlencode(dict(station=args.station))
                )
                self.end_headers()
                return
            name = (
                "index.html"
                if url.path in ("/", "/index.html")
                else url.path.removeprefix("/ui/")
            )
            if (
                not re.fullmatch("[a-z-]+[.](html|css|js)", name)
                or not (root / name).is_file()
            ):
                return self.send_error(404)
            data = (root / name).read_bytes()
            self.send_response(200)
            self.send_header(
                "Content-Type", mimetypes.guess_type(name)[0] + "; charset=utf-8"
            )
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Frame-Options", "DENY")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

    if bool(args.station_url) != args.t701_commissioned or (args.t701 and args.t701_commissioned):
        parser.error("--station-url requires --t701-commissioned alone")
    if args.t701 or args.t701_commissioned:
        if args.port == 8120 or args.station or args.t701_read_only:
            parser.error("Use a dedicated dashboard port with --t701")
        from roborun_station.simulation import dashboard_handler
        from .t701_station import Station
        try:
            if args.t701_commissioned:
                from .t701_commissioned import Operator
                station = Operator(args.station_url, args.camera_socket)
                args.runs_dir = args.runs_dir or "~/.local/share/roborun/operator-runs"
                args.station = f"http://127.0.0.1:{args.port}"
            else:
                station = Station(args.camera_socket)
        except (ValueError, OSError, RuntimeError) as exc:
            parser.error(str(exc))
        Handler = camera_handler(dashboard_handler(station, args.port, args.runs_dir, Handler))
    with ThreadingHTTPServer(("127.0.0.1", args.port), Handler) as server:
        print(f"http://127.0.0.1:{args.port}/", flush=True)
        server.serve_forever()
