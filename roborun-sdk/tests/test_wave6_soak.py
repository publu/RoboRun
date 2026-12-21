"""200-cycle HTTP soak, Linux only. In a source checkout with EGL configured:

export ROBORUN_HOST_NETNS=$(readlink /proc/self/ns/net)
export ROBORUN_SOAK=1 ROBORUN_TEST_MUJOCO_STATION=1 MUJOCO_GL=egl
unshare -Urn sh -ec 'ip link set lo up; python -m pytest -s tests/test_wave6_soak.py'
"""
from collections import Counter, defaultdict
from contextlib import ExitStack
import gc
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
from pathlib import Path
import socket
import statistics
import threading
import time

import pytest

from test_dashboard_platform import API, action, answer, decision, platform, selection
from test_wave5_stress import SKILL, consent, delete


def resources():
    gc.collect()
    # Let completed request handlers and their kernel tasks exit.
    time.sleep(.05)
    proc = Path("/proc/self")
    children = sum(len(f.read_text().split()) for f in proc.glob("task/*/children"))
    return dict(rss_mib=int((proc/"statm").read_text().split()[1])*os.sysconf("SC_PAGE_SIZE")/2**20,
                fd=len(os.listdir(proc/"fd")), threads=len(os.listdir(proc/"task")),
                python_threads=threading.active_count(), children=children)


def check_growth(start, end):
    assert end["fd"] - start["fd"] <= 5
    assert end["threads"] <= start["threads"]
    assert end["python_threads"] <= start["python_threads"]
    assert end["children"] == start["children"] == 0


@pytest.fixture(autouse=True)
def isolated(tmp_path, monkeypatch):
    if os.environ.get("ROBORUN_SOAK") != "1":
        pytest.skip("requires a private Linux loopback namespace and EGL")
    assert os.getuid() == 0 and socket.if_nameindex() == [(1, "lo")]
    assert os.readlink("/proc/self/ns/net") != os.environ["ROBORUN_HOST_NETNS"]
    monkeypatch.setenv("HOME", str(tmp_path))
    before = resources()
    yield
    after = resources()
    print("teardown", before, after)
    # Driver helper threads can initialize on first EGL use. Only the
    # established warm population is comparable for native thread counts.
    assert after["python_threads"] <= before["python_threads"]
    assert after["children"] == 0 and after["fd"] - before["fd"] <= 5


def distribution(values):
    return dict(n=len(values), p50_ms=statistics.median(values),
                p95_ms=sorted(values)[math.ceil(.95*len(values))-1])


def test_dashboard_200_cycles(platform, monkeypatch):
    api = platform
    counts, catalog = Counter(), Counter()
    times = defaultdict(list)
    windows = defaultdict(list)
    samples = {}
    ports = {11434: "/api/tags", 8000: "/v1/models", 1234: "/v1/models"}

    class Models(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            port = self.server.server_port
            assert self.path == ports[port] and not self.headers.get("Authorization")
            catalog[port] += 1
            self.send_response(200)
            self.end_headers()
            self.wfile.write(b'{"models":[{"name":"local"}],"data":[{"id":"local"}]}')

    def timed(label, func, *args):
        start = time.perf_counter_ns()
        result = func(*args)
        elapsed = (time.perf_counter_ns()-start)/1e6
        if label == "pip":
            label = "pip-200" if result[1] else "pip-204"
        counts[label] += 1
        windows[20*((cycle+19)//20)].append(elapsed)
        if cycle > 20:
            times[label].append(elapsed)
        return result

    call = API.__call__

    def measure(self, path, body=None, code=200):
        label = path
        if path.startswith("cameras/"):
            label = "main" if "pip=" not in path else "pip"
        if path.startswith("runs/"):
            label = "replay" if path.endswith("/replay") else "run"
        if path == "agent/skills":
            label = "skills-list" if body is None else "skills-save"
        if path == "agent/ask":
            label = "invalid" if cycle % 5 == 0 else "valid"
        return timed(label, call, self, path, body, code)

    api.configure(2)
    api("agent/model", api.specs[0])
    monkeypatch.setattr(API, "__call__", measure)
    with ExitStack() as stack:
        for port in ports:
            http = stack.enter_context(ThreadingHTTPServer(("127.0.0.1", port), Models))
            thread = threading.Thread(target=http.serve_forever, args=(.02,))
            thread.start()
            stack.callback(thread.join)
            stack.callback(http.shutdown)

        last_pip = None
        for cycle in range(1, 201):
            api.peer.frames.clear()
            mode = cycle % 5
            # Retain the last thumbnail across 204s. Main captures must never be throttled.
            path = "cameras/top.jpg?pip=1&rtt_ms=" + ("1400" if cycle % 2 else "20")
            headers, image = api(path, code=(200, 204))
            assert headers["X-RoboRun-Pip-Interval-Ms"] == ("8000" if cycle % 2 else "250")
            if image:
                assert image.startswith(b"\xff\xd8")
                last_pip = image
            else:
                assert last_pip and "X-RoboRun-Frame-SHA256" not in headers
            assert api("cameras/"+api.camera+".jpg")[1].startswith(b"\xff\xd8")
            result = api("agent/decide", dict(camera=api.camera, queries=[
                dict(type="bool", id="fresh", question="camera_fresh")]))
            assert result["backend"] == "predicate" and not result["motor_access"]
            assert result["results"]["fresh"]["value"] is True
            if mode == 0:
                consent(api)
                api.peer.responses["first"] = dict(answer(action(mm=999)), answer="DO_NOT_RETAIN")
                r = api("agent/ask", dict(mode="task", camera=api.camera, instruction="Lift"))
                assert r["raw_omitted"] and r["error_code"] == "invalid_proposal"
                assert "DO_NOT_RETAIN" not in json.dumps(api("runs/"+r["id"])) + json.dumps(r)
            elif mode == 1:
                r = api.ask(action())
                assert api("agent/reject", decision(r))["state"] == "rejected"
            elif mode == 2:
                api.consent()
                api.peer.responses["first"] = answer(action())
                batch = api.compare()
                assert len(api.peer.frames) == 2 and api.peer.frames[0] == api.peer.frames[1]
                if cycle % 10 == 2:
                    with api.world.lock:
                        api.world.d.qpos[0] += 1e-6
                    result = api("agent/select", selection(batch), 400)
                    assert result["error_code"] == "revision_changed"
                    counts["drift"] += 1
                else:
                    r = api("agent/select", selection(batch))
                    assert api("agent/reject", decision(r))["state"] == "rejected"
                    counts["selected"] += 1
            else:
                # Alternate toward the middle of the measured lift travel.
                direction = -1 if api.world.d.qpos[2] > .025 else 1
                api.execute(api.ask(action(mm=direction*(30 if mode == 4 else 6))), stop=mode == 4)
            skill = api("agent/skills", SKILL)["skill"]
            assert api("agent/skills")["custom"] == [skill]
            assert timed("skills-delete", delete, api, skill["id"])["custom"] == []
            assert api("agent/evals")["models"]
            servers = api("agent/local-models")["servers"]
            assert {r["port"] for r in servers if r["reachable"] and r["models"] == ["local"]} == ports.keys()
            if cycle % 20 == 0:
                samples[cycle] = resources()
                print(cycle, samples[cycle], flush=True)
                assert len(api.world.records) <= 16
                check_growth(samples[20], samples[cycle])

    assert counts["pip-204"] and counts["pip-200"] and all(catalog[p] > 1 for p in ports)
    assert counts["drift"] == counts["selected"] == 20
    assert counts["agent/approve"] == 80 and counts["stop"] == 40
    latency = {k: distribution(v) for k, v in times.items()}
    latency["total"] = distribution([t for v in times.values() for t in v])
    print("SOAK", json.dumps(dict(samples=samples, counts=counts, catalog=catalog, latency=latency,
                                  windows={k: distribution(v) for k, v in windows.items()})))
    # The bounded replay cache fills during the first 40 cycles. Check both
    # total growth and the late window after the cache has turned over.
    rss = [s["rss_mib"] for s in samples.values()]
    assert max(rss)-rss[0] < 64 and max(rss[-4:])-min(rss[-4:]) < 16
