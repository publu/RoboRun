import json
import sys
from dataclasses import replace
from pathlib import Path
from unittest.mock import Mock, patch

import pytest

from roborun_sdk.vlm import Agent, ChatEndpoint, StopUnconfirmed

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "examples"))
from vlm_demo import Bench, Cart, mock, run
import vlm_records
sys.path.pop(0)


def preview(agent):
    return agent.ask("next", share_data=True)["preview"]


def test_image_consent_and_history():
    port = Cart()
    port.blurred_jpeg = Mock(wraps=port.blurred_jpeg)
    chat = Mock(side_effect=mock)
    agent = Agent(port, chat)
    for consent in ({}, {"share_data": True}, {"share_data": True, "share_image": "yes"}):
        with pytest.raises(PermissionError):
            agent.ask("look", camera="forward", **consent)
    with pytest.raises(ValueError):
        agent.ask("look", camera="head", share_data=True, share_image=True)
    assert not chat.called and not port.blurred_jpeg.called
    p = agent.ask("look", share_data=True, camera="forward", share_image=True)["preview"]
    assert chat.call_args.args[1].startswith(b"\xff\xd8")
    assert port.step == 0
    p["action"]["arguments"]["vx"] = .5
    result = agent.approve(p["approval_id"])
    assert result["after"]["telemetry"]["odometry"]["x_m"] == pytest.approx(.18)
    with pytest.raises(RuntimeError):
        agent.approve(p["approval_id"])
    preview(agent)
    context, image = chat.call_args.args
    assert image is None and context["history"][-1]["executed"] == result["executed"]
    assert context["history"][-1]["feedback"]["odometry"]["x_m"] == pytest.approx(.18)
    assert "approval_id" not in json.dumps(context)
    assert set(context["observation"]["tools"]) == {"drive"}
    assert "tactile" not in context["observation"]


@pytest.mark.parametrize("name", ["grasp", "arm", "gripper", "tactile", "approve", "clear_stop", "invoke_tool"])
def test_unsupported(name):
    port = Cart()
    agent = Agent(port, lambda *_: dict(answer="", proposal=dict(tool=name, arguments={})))
    with pytest.raises(ValueError, match="Unsupported"):
        preview(agent)
    assert port.step == 0


@pytest.mark.parametrize("bad", [True, "1", .6, float("nan"), None])
def test_limits(bad):
    port = Cart()
    agent = Agent(port, mock)
    action = preview(agent)["action"]
    action["arguments"]["vx"] = bad
    with pytest.raises(ValueError):
        agent.takeover(action, record=True)
    assert not port.step


def test_stale_and_absent_pad():
    for present in (True, False):
        agent = Agent(Bench(present), mock)
        result = agent.approve(preview(agent)["approval_id"])
        if present:
            assert result["after"]["tactile"] == dict(contact=None, status="stale", pad_status={"finger": "stale"})
        else:
            assert "tactile" not in result["after"]


@pytest.mark.parametrize("change", ["revision", "tools", "instance", "ready", "expired", "stop", "wrong"])
def test_invalidation(change, monkeypatch):
    port = Cart()
    agent = Agent(port, mock)
    token = preview(agent)["approval_id"]
    if change == "stop":
        agent.stop()
        assert port.halted
    elif change == "expired":
        monkeypatch.setattr("roborun_sdk.vlm.time.monotonic", lambda: 1e12)
    elif change == "wrong":
        token = "wrong"
    else:
        port.snapshot = Mock(return_value=replace(port.snapshot(), **{change: {} if change == "tools" else "changed"}))
    with pytest.raises((RuntimeError, PermissionError)):
        agent.approve(token)
    assert not port.step


def test_takeover():
    robot = Bench()
    agent = Agent(robot, mock)
    p = preview(agent)
    with pytest.raises(PermissionError):
        agent.takeover(p["action"])
    p = preview(agent)
    p["action"]["arguments"]["x"] = 14
    expert = agent.takeover(p["action"], record=True)
    assert expert["approval_id"] != p["approval_id"]
    agent.approve(expert["approval_id"])
    row, = agent.corrections()
    assert row["proposed"]["arguments"]["x"] == 20
    assert row["executed"]["arguments"]["x"] == 14


def test_ambiguous_dispatch():
    robot = Cart()
    robot.execute = Mock(side_effect=TimeoutError)
    agent = Agent(robot, mock)
    with pytest.raises(TimeoutError):
        agent.approve(preview(agent)["approval_id"])
    assert robot.halted and robot.execute.call_count == 1
    with pytest.raises(RuntimeError):
        preview(agent)


@pytest.mark.parametrize("protocol", ["openai", "anthropic"])
def test_wire(protocol):
    chat = ChatEndpoint("http://127.0.0.1:11434/v1/chat/completions", "vision", protocol=protocol)
    with patch("http.client.HTTPConnection") as connection:
        conn = connection.return_value
        response = conn.getresponse.return_value
        message = json.dumps(dict(answer="view", proposal=None))
        response.status = 200
        response.read.return_value = json.dumps(dict(choices=[dict(message=dict(content=message))],
                                                     content=[dict(text=message)]))
        agent = Agent(Cart(), chat)
        assert agent.ask("look", share_data=True, camera="forward", share_image=True)["answer"] == "view"
        content = json.loads(conn.request.call_args.args[2])["messages"][0]["content"]
        assert content[1]["type"] == ("image" if protocol == "anthropic" else "image_url")
        response.status = 302
        with pytest.raises(RuntimeError):
            agent.ask("again", share_data=True)
        assert conn.request.call_count == 2


def test_https():
    with pytest.raises(ValueError):
        ChatEndpoint("http://example.org/chat", "vision")


def test_stop_during_execution():
    import threading

    port = Cart()
    entered = threading.Event()

    def wait_for_stop(action, expected, stopped):
        entered.set()
        assert stopped.wait(2)

    port.execute = wait_for_stop
    agent = Agent(port, mock)
    token = preview(agent)["approval_id"]
    thread = threading.Thread(target=lambda: (entered.wait(2), agent.stop()))
    thread.start()
    result = agent.approve(token)
    thread.join()
    assert result["stopped"] and port.halted and not port.step


def test_unfamiliar_port():
    port = Cart()
    port.tools = {"tilt": dict(frame="mast", parameters={"angle": ["deg", -5, 5]})}
    port.advance = Mock()
    agent = Agent(port, lambda ctx, jpeg: dict(answer="Tilt", proposal=dict(
        tool=next(iter(ctx["observation"]["tools"])), arguments={"angle": 3})))
    agent.approve(preview(agent)["approval_id"])
    port.advance.assert_called_once_with(angle=3)


@pytest.mark.parametrize("protocol", ["openai", "anthropic"])
def test_echo_stays_in_local_replay(protocol):
    import base64

    port = Cart()
    encoded = base64.b64encode(port.blurred_jpeg("forward").jpeg).decode()
    url = "data:image/jpeg;base64," + encoded
    echo = json.dumps([encoded, url, {"type": "image", "source": {"data": encoded}}])
    agent = Agent(port, ChatEndpoint("https://example.org/chat", "vision", protocol=protocol))
    with patch("http.client.HTTPSConnection") as connection:
        conn = connection.return_value
        response = conn.getresponse.return_value
        response.status = 200
        message = json.dumps(dict(answer=echo, proposal=dict(
            tool="drive", arguments=dict(vx=.1, yaw_rate=0, duration=.5))))
        response.read.return_value = json.dumps(dict(choices=[dict(message=dict(content=message))],
                                                     content=[dict(text=message)]))
        reply = agent.ask("look", share_data=True, camera="forward", share_image=True)
        assert encoded in conn.request.call_args.args[2]
        agent.approve(reply["preview"]["approval_id"])
        agent.ask("position?", share_data=True)
        body = conn.request.call_args.args[2]
        assert encoded not in body and "data:image" not in body
        assert len(json.loads(body)["messages"][0]["content"]) == 1
        agent.ask("another view", camera="forward", share_image=True, share_data=True)
        assert encoded not in conn.request.call_args.args[2]
        assert agent.replay()[0]["answer"] == echo


@pytest.mark.parametrize("flags", [dict(fresh=False, age_s=999), dict(stale=True), dict(age_s=.5),
                                   dict(age_s=-1), dict(age_s=None), dict(valid=False), dict(status="offline")])
def test_bad_camera_status_never_reads_or_sends(flags):
    port = Cart()
    s = port.snapshot()
    s.sensors["forward"].update(flags)
    port.snapshot = Mock(return_value=s)
    port.blurred_jpeg = Mock()
    chat = Mock()
    with pytest.raises(ValueError):
        Agent(port, chat).ask("look", share_data=True, camera="forward", share_image=True)
    assert not chat.called and not port.blurred_jpeg.called


@pytest.mark.parametrize("fields", [None, dict(captured_at=None), dict(captured_at=0),
                                    dict(captured_at=float("nan")), dict(captured_at=1e12),
                                    dict(redacted=False), dict(camera="other"), dict(jpeg=b"\xff\xd8bad\xff\xd9")])
def test_missing_or_invalid_frame_evidence(fields):
    port = Cart()
    frame = port.blurred_jpeg("forward")
    port.blurred_jpeg = Mock(return_value=frame.jpeg if fields is None else replace(frame, **fields))
    chat = Mock()
    with pytest.raises(ValueError):
        Agent(port, chat).ask("look", share_data=True, camera="forward", share_image=True)
    assert not chat.called


@pytest.mark.parametrize("status", [None, False, {}, dict(state="stopped", confirmed=False),
                                    dict(state="stopping", confirmed=False), dict(confirmed=True),
                                    dict(state="not_confirmed", confirmed=True), TimeoutError()])
def test_unconfirmed_stop(status):
    port = Cart()
    agent = Agent(port, mock)
    token = preview(agent)["approval_id"]
    port.stop = Mock(side_effect=status) if isinstance(status, Exception) else Mock(return_value=status)
    with pytest.raises(StopUnconfirmed, match="physical emergency Stop") as exc:
        agent.stop()
    assert exc.value.status is (None if isinstance(status, Exception) else status)
    with pytest.raises(RuntimeError):
        agent.approve(token)
    assert not port.step


def test_stop_retains_confirmation():
    port = Cart()
    status = dict(state="stopped", confirmed=True, stopped_tasks=["one"])
    port.stop = Mock(return_value=status)
    assert Agent(port, mock).stop() == status


def test_endpoint_display_and_errors(monkeypatch, capsys):
    base = "https://example.org:8443"
    url = base + "/path?token=demo_marker"
    monkeypatch.setattr(sys, "argv", ["demo", "--chat-url", url, "--model", "vision"])
    monkeypatch.setattr("builtins.input", lambda _: "stop")
    run(Cart(), [])
    output = capsys.readouterr()
    assert base in output.out and "/path" not in output.out
    assert "demo_marker" not in output.out + output.err
    from urllib.parse import urlsplit
    endpoint = urlsplit(base)
    with_user = endpoint._replace(netloc="demo_marker@" + endpoint.netloc).geturl()
    for invalid in [url + "#demo_marker", with_user, "https://example.org:demo_marker"]:
        with pytest.raises(ValueError) as exc:
            ChatEndpoint(invalid, "vision")
        assert "demo_marker" not in str(exc.value)
    with patch("http.client.HTTPSConnection") as connection:
        connection.return_value.request.side_effect = OSError(url)
        with pytest.raises(RuntimeError) as exc:
            ChatEndpoint(url, "vision")({}, None)
        assert "demo_marker" not in str(exc.value)


def test_miss_requires_explicit_operator_label():
    agent = Agent(Bench(), mock)
    agent.approve(preview(agent)["approval_id"])
    for question in ("Where did the arm stop?", "Did it miss?"):
        answer = agent.ask(question, share_data=True)["answer"]
        assert "miss" not in answer and "Contact unknown" in answer
    answer = agent.ask("Why?", share_data=True, operator_outcome="miss")["answer"]
    assert "Operator reported a miss" in answer and "Contact unknown" in answer


def test_capture_order_is_strict_and_per_camera(monkeypatch):
    monkeypatch.setattr("roborun_sdk.vlm.time.monotonic", lambda: 100.)
    port = Cart()
    snapshot = port.snapshot()
    snapshot.sensors["rear"] = dict(blurred_jpeg=True)
    port.snapshot = Mock(return_value=snapshot)
    frame = port.blurred_jpeg("forward")
    chat = Mock(return_value=dict(answer="view", proposal=None))
    agent = Agent(port, chat)

    def look(camera, timestamp):
        port.blurred_jpeg = Mock(return_value=replace(frame, camera=camera, captured_at=timestamp))
        agent.ask("look", share_data=True, share_image=True, camera=camera)

    look("forward", 99.95)
    look("rear", 99.80)
    for timestamp in (99.80, 99.80, 99.95):
        with pytest.raises(ValueError, match="must increase"):
            look("forward", timestamp)
    look("forward", 99.96)
    assert chat.call_count == 3


def test_owner_stop_exception_retains_identity_and_status():
    port = Cart()
    status = dict(state="stopping", confirmed=False)
    failure = StopUnconfirmed(status)
    port.stop = Mock(side_effect=failure)
    agent = Agent(port, mock)
    token = preview(agent)["approval_id"]
    with pytest.raises(StopUnconfirmed) as caught:
        agent.stop()
    assert caught.value is failure and caught.value.status is status
    with pytest.raises(RuntimeError):
        agent.approve(token)


@pytest.mark.parametrize("authority", [
    "marker example.org", "marker%40example.org", "marker\texample.org", "marker\nexample.org",
    "marker\x00example.org", "marker_example.org", "marker..org", "-marker.org", "marker-.org",
    "marker\\example.org", "[::1]marker", "marker.org:", "marker.org:99999",
])
def test_invalid_authority_never_displayed(authority, monkeypatch, capsys):
    url = "https://" + authority + "/chat"
    with pytest.raises(ValueError) as exc:
        ChatEndpoint(url, "vision")
    assert "marker" not in str(exc.value)
    monkeypatch.setattr(sys, "argv", ["demo", "--chat-url", url, "--model", "vision"])
    with pytest.raises(SystemExit) as exit_info:
        run(Cart(), [])
    output = capsys.readouterr()
    assert exit_info.value.code == 2
    assert "marker" not in output.out + output.err and "Destination" not in output.out


def test_valid_ipv6_loopback_authority():
    assert ChatEndpoint("http://[::1]:11434/chat", "vision").origin == "http://[::1]:11434"


@pytest.fixture
def loopback_chat():
    from http.server import BaseHTTPRequestHandler, HTTPServer
    from threading import Thread

    requests = []

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_POST(self):
            body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            blocks = body["messages"][0]["content"]
            ctx = json.loads(blocks[0]["text"])
            requests.append((ctx, blocks))
            arm = "grasp" in ctx["observation"]["tools"]
            action = (dict(tool="grasp", arguments=dict(x=20, opening=10)) if arm else
                      dict(tool="drive", arguments=dict(vx=.2, yaw_rate=0, duration=1)))
            text = "untrusted model text"
            if ctx["question"].startswith("echo "):
                from urllib.parse import unquote_plus
                query = self.path.partition("?")[2]
                key, _, value = query.partition("&")[0].partition("=")
                text = {
                    "echo path": self.path,
                    "echo query": query,
                    "echo key": key,
                    "echo decoded key": unquote_plus(key),
                    "echo value": value,
                    "echo decoded value": unquote_plus(value),
                    "echo header": self.headers.get("x-api-key" if arm else "Authorization"),
                }[ctx["question"]]
            if len(blocks) > 1:
                text = json.dumps(blocks[1]) + " header-marker query-marker"
            answer = json.dumps(dict(answer=text, proposal=action))
            reply = (dict(content=[dict(type="text", text=answer)]) if arm else
                     dict(choices=[dict(message=dict(content=answer))]))
            data = json.dumps(reply).encode()
            self.send_response(200)
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

    with HTTPServer(("127.0.0.1", 0), Handler) as server:
        worker = Thread(target=server.serve_forever, args=(.02,), daemon=True)
        worker.start()
        try:
            yield f"http://127.0.0.1:{server.server_port}/chat?token=query-marker", requests
        finally:
            server.shutdown()
            worker.join()


def cli(name, commands, *options, code=0):
    import subprocess
    script = Path(__file__).resolve().parents[1] / "examples" / f"vlm_{name}.py"
    result = subprocess.run([sys.executable, str(script), *options], input="\n".join(commands) + "\n",
                            text=True, capture_output=True, timeout=15)
    assert result.returncode == code
    output = result.stdout + result.stderr
    assert "Traceback" not in output and "query-marker" not in output and "header-marker" not in output
    return output


@pytest.mark.parametrize("name,protocol,expert", [
    ("arm", "anthropic", dict(tool="grasp", arguments=dict(x=18, opening=12))),
    ("rover", "openai", dict(tool="drive", arguments=dict(vx=0, yaw_rate=.3, duration=.5))),
])
def test_interactive_http_cli(name, protocol, expert, loopback_chat, tmp_path, monkeypatch):
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setenv("VLM_KEY", "header-marker")
    url, calls = loopback_chat
    options = ["--chat-url", url, "--protocol", protocol, "--model", "vision"]
    path = tmp_path / "labels.json"
    output = cli(name, [
        "denied", "no",
        "skip review", "yes", "no", "approve original",
        "first", "yes", "yes", "review", "approve original", "miss",
        "why?", "yes", "no", "takeover", json.dumps(expert), "yes", "review", "approve original",
        "correct", "yes", "no", "takeover", json.dumps(expert), "yes", "review", "approve expert", "success",
        "replay", "cancel", "yes", "no", "review", "stop",
    ], *options, "--save-corrections", str(path))
    assert [c["question"] for c, _ in calls] == ["skip review", "first", "why?", "correct", "cancel"]
    assert [len(b) for _, b in calls] == [1, 2, 1, 1, 1]
    assert calls[1][1][1]["type"] == ("image" if name == "arm" else "image_url")
    assert [c["operator_outcome"] for c, _ in calls] == [None, None, "miss", None, "success"]
    assert "untrusted model text" not in json.dumps(calls[-1][0])
    assert [c["observation"]["telemetry"]["tick"] for c, _ in calls] == [0, 0, 1, 1, 2]
    if name == "arm":
        assert '"contact": "unknown"' in output
        assert calls[2][0]["observation"]["tactile"]["contact"] is None
    else:
        assert calls[2][0]["observation"]["telemetry"]["odometry"]["x_m"] == pytest.approx(.18)
    assert "echo withheld" in output
    assert output.count("Executed ") == 2 and "Stop stopped" in output
    assert '"measurement_source": "simulated"' in output and "physical_accuracy = None" in output
    assert path.stat().st_mode & 0o777 == 0o600
    data = path.read_text()
    for marker in ("query-marker", "header-marker", "untrusted model text", "image", "jpeg", "approval_id",
                   "http:", "why?", "base64", "/9j/"):
        assert marker not in data
    robot = Bench() if name == "arm" else Cart()
    row, = vlm_records.load_corrections(path, robot)
    assert row["executed"] == expert and row["outcome"] == "success" and row["expert"] is True
    output = cli(name, ["new", "yes", "no", "reuse 1", "yes", "review", "approve expert", "none", "stop"],
                 *options, "--load-corrections", str(path))
    assert "Loaded corrections" in output and "Expert preview" in output and output.count("Executed ") == 1
    assert calls[-1][0]["history"] == [] and calls[-1][0]["observation"]["telemetry"]["tick"] == 0
    assert path.read_text() == data
    path.write_text(data.replace("success", "abort"))
    assert "Invalid, untrusted" in cli(name, [], "--load-corrections", str(path), code=2)


def test_correction_validation(tmp_path, monkeypatch):
    monkeypatch.setenv("HOME", str(tmp_path))
    path = tmp_path / "labels"
    robot = Bench()
    session = Agent(robot, mock)
    action = preview(session)["action"]
    p = session.takeover(action, record=True)
    row = vlm_records.trial(session.approve(p["approval_id"]))
    vlm_records.save_corrections(path, [row], robot)
    with pytest.raises(FileExistsError):
        vlm_records.save_corrections(path, [row], robot)
    with pytest.raises(ValueError):
        vlm_records.load_corrections(path, Cart())
    path.chmod(0o644)
    with pytest.raises(ValueError):
        vlm_records.load_corrections(path, robot)
    path.chmod(0o600)
    for change in (dict(measurement_source="physical_measured"), dict(extra="unexpected"), dict(expert=1),
                   dict(outcome="maybe"), dict(after=dict(row["after"], contact=True)),
                   dict(before=dict(row["before"], tick=True)), dict(executed=dict(tool="stop", arguments={}))):
        payload = dict(format="vlm-demo-v1", corrections=[dict(row, **change)])
        path.write_bytes(vlm_records._encode(dict(payload=payload, tag=vlm_records._tag(payload))) + b"\n")
        with pytest.raises(ValueError):
            vlm_records.load_corrections(path, robot)
    path.write_bytes(b"{")
    with pytest.raises(ValueError):
        vlm_records.load_corrections(path, robot)


@pytest.mark.parametrize("port", [Bench, Cart])
def test_interactive_stop_unconfirmed(port, monkeypatch, capsys):
    robot = port()
    robot.stop = Mock(return_value=dict(state="stopping", confirmed=False))
    monkeypatch.setattr(sys, "argv", ["demo", "--interactive"])
    answers = iter(["look", "yes", "no", "review", "stop"])
    monkeypatch.setattr("builtins.input", lambda _: next(answers))
    with pytest.raises(SystemExit) as error:
        run(robot, [])
    assert error.value.code == 1 and "physical emergency Stop" in capsys.readouterr().err
    assert robot.stop.call_count == 1 and not robot.step


@pytest.mark.parametrize("name,label", [("arm", "slip"), ("rover", "abort")])
def test_offline_interactive_recording_denied(name, label, tmp_path):
    path = tmp_path / "not-recorded"
    output = cli(name, ["try", "yes", "no", "takeover", "{}", "no",
                        "again", "yes", "no", "review", "approve original", label, "replay", "stop"],
                 "--interactive", "--save-corrections", str(path))
    assert not path.exists() and output.count("Executed ") == 1
    assert f'"outcome": "{label}"' in output and "No corrections to save" in output


@pytest.mark.parametrize("pad", [None, {"unplugged": True, "contact": True, "age_s": 0}])
def test_unavailable_contact_interactive(pad, monkeypatch, capsys):
    robot = Bench()
    snapshot = robot.snapshot()
    raw = dict(ok=True, age_s=0, pads={"finger": pad} if pad else {})
    robot.snapshot = Mock(return_value=replace(snapshot, tactile=raw))
    monkeypatch.setattr(sys, "argv", ["demo", "--interactive"])
    answers = iter(["position", "yes", "no", "stop"])
    monkeypatch.setattr("builtins.input", lambda _: next(answers))
    run(robot, [])
    output = capsys.readouterr().out
    assert '"contact": "unknown"' in output and "reported a miss" not in output


@pytest.mark.parametrize("name,protocol", [("arm", "anthropic"), ("rover", "openai")])
@pytest.mark.parametrize("query,echoes", [
    ("private%2Fname=private%2Fvalue&mode=demo", ["path", "query", "key", "decoded key", "value", "decoded value"]),
    ("private-bare", ["path", "query", "key"]),
    ("token=query-marker", ["value", "header"]),
])
def test_cli_withholds_query_and_header_echoes(name, protocol, query, echoes, loopback_chat, monkeypatch, tmp_path):
    monkeypatch.setenv("HOME", str(tmp_path))
    saved = tmp_path / "expert.json"
    monkeypatch.setenv("VLM_KEY", "header-marker")
    url, calls = loopback_chat
    commands = []
    for echo in echoes:
        commands.extend(["echo " + echo, "yes", "no", ""])
    expert = (dict(tool="grasp", arguments=dict(x=18, opening=12)) if name == "arm" else
              dict(tool="drive", arguments=dict(vx=0, yaw_rate=.3, duration=.5)))
    commands[-1:] = ["takeover", json.dumps(expert), "yes", "review", "approve expert", "none"]
    commands.extend(["normal answer", "yes", "no", "stop"])
    output = cli(name, commands, "--chat-url", url.partition("?")[0] + "?" + query,
                 "--protocol", protocol, "--model", "vision", "--save-corrections", str(saved))
    record = saved.read_text()
    assert all(marker not in record for marker in ("private", "query-marker", "header-marker", "echo withheld"))
    assert len(calls) == len(echoes) + 1
    assert output.count("echo withheld") == len(echoes)
    assert "private" not in output and "untrusted model text" in output


# Offline unit tests only. These HTTP fixtures provide no live acceptance evidence.
def offline_response(raw):
    import http.client
    import io

    sock = Mock()
    sock.makefile.return_value = io.BytesIO(raw)
    response = http.client.HTTPResponse(sock)
    response.read = Mock(wraps=response.read)
    return response


@pytest.fixture
def offline_camera(monkeypatch):
    from email.message import Message
    from types import SimpleNamespace
    from roborun_sdk import Robot
    from roborun_sdk.vlm_live import LivePort

    robot = Robot()
    robot.capabilities = Mock(return_value={})
    robot.cameras = Mock(return_value={"cameras": [{"id": "front"}]})
    robot.state = Mock(return_value=dict(profile="rover", simulated=False, instance="offline",
                                         base=dict(x=0, y=0, yaw=0),
                                         cameras={"front": dict(state="streaming", age_s=.001)}))
    response = SimpleNamespace(headers=Message(), body=b"body")
    response.headers["Content-Type"] = "image/jpeg"

    def open_camera(*args, **kwargs):
        fields = b"".join(f"{k}: {v}\r\n".encode() for k, v in response.headers.raw_items())
        return offline_response(b"HTTP/1.1 200 OK\r\n" + fields + b"\r\n" + response.body)

    robot._open = Mock(side_effect=open_camera)
    robot.frame = Mock(side_effect=AssertionError("No preview fallback"))
    monkeypatch.setattr("time.monotonic_ns", lambda: 2_000_000_000)
    monkeypatch.setattr("time.monotonic", lambda: 2.)
    return LivePort(robot, "rover", "front"), response


@pytest.mark.parametrize("redaction,stamp,reason", [
    ([], ["1900000000"], "redaction"),
    (["false"], ["1900000000"], "redaction"),
    (["true", "false"], ["1900000000"], "redaction"),
    (["true"], [], "capture timestamp"),
    (["true"], ["1900000000", "1900000000"], "capture timestamp"),
    (["true"], ["NaN"], "capture timestamp"),
    (["true"], ["2000000001"], "future"),
    (["true"], ["1500000000"], "stale"),
    (["true"], ["1000000000"], "stale"),
])
def test_offline_live_port_withholds_unverified_bytes(offline_camera, redaction, stamp, reason):
    port, response = offline_camera
    for value in redaction:
        response.headers["X-RoboRun-Frame-Redacted"] = value
    for value in stamp:
        response.headers["X-RoboRun-Capture-Monotonic-Ns"] = value
    assert "blurred_jpeg" not in port.snapshot().sensors["front"]
    chat = Mock()
    with pytest.raises(ValueError, match=reason):
        Agent(port, chat).ask("look", camera="front", share_data=True, share_image=True)
    chat.assert_not_called()
    port.robot.frame.assert_not_called()


def test_offline_live_port_uses_exact_response_and_rechecks_each_turn(offline_camera):
    port, response = offline_camera
    response.headers["X-RoboRun-Frame-Redacted"] = "true"
    response.headers["X-RoboRun-Capture-Monotonic-Ns"] = "1900000000"
    jpeg = response.body = Cart().blurred_jpeg("forward").jpeg
    frame = port.blurred_jpeg("front")
    assert frame.redacted and frame.jpeg == jpeg and frame.captured_at == 1.9
    port.robot._open.assert_called_once_with("GET", "/v1/cameras/front.jpg?blur=1", direct=True)
    chat = Mock(return_value=dict(answer="offline", proposal=None))
    agent = Agent(port, chat)
    agent.ask("look", camera="front", share_data=True, share_image=True)
    assert chat.call_args.args[1] == jpeg
    del response.headers["X-RoboRun-Frame-Redacted"]
    with pytest.raises(ValueError, match="redaction"):
        agent.ask("again", camera="front", share_data=True, share_image=True)
    chat.assert_called_once()


# Offline raw HTTP unit tests only. No network, hardware or live acceptance.
@pytest.mark.parametrize("extra", [
    b"X-RoboRun-Frame-Redacted : false",
    b"X-RoboRun-Capture-Monotonic-Ns : 1",
    b"Invalid Field: x\r\nX-RoboRun-Frame-Redacted: false",
    b"Invalid Field: x\r\nX-RoboRun-Capture-Monotonic-Ns: 1900000000",
    b"X-Other: ok\r\n X-RoboRun-Frame-Redacted: false",
    b"X-Other: ok\r\n\tX-RoboRun-Capture-Monotonic-Ns: 1",
    b"content-TYPE: image/jpeg",
    b"Content-Type: text/plain",
    b"Invalid@: value",
    b"X-Other: bad\x00value",
    b"From discarded",
    None,
])
def test_offline_attested_frame_raw_headers(offline_camera, extra):
    port, _ = offline_camera
    raw = (b"HTTP/1.1 200 OK\r\nContent-Type: image/jpeg\r\n"
           b"x-roborun-frame-redacted: true\r\n"
           b"X-RoboRun-Capture-Monotonic-Ns: 1900000000\r\n")
    if extra is not None:
        raw += extra + b"\r\n"
    response = offline_response(raw + b"\r\nbody")
    port.robot._open = Mock(return_value=response)
    if extra is None:
        assert port.robot.attested_frame("front") == (b"body", 1.9)
    else:
        with pytest.raises(ValueError, match="Image withheld"):
            port.robot.attested_frame("front")
        response.read.assert_not_called()


@pytest.mark.parametrize("old,new", [
    (b"true\r\n", b"true\r"),
    (b"\r\nX-", b"\rX-"),
    (b"\r\n", b"\r"),
    (b"\r\n", b"\n"),
    (b"true\r\n", b"true\r\r\n"),
    (b"OK\r\n", b"OK\n"),
    (b"\r\n\r\n", b"\r\n\n"),
    (b"true", b"true\x0b"),
    (b"true", b"true\x7f"),
    (b"X-RoboRun", b"X-\xffRoboRun"),
    (b"X-RoboRun", b"\tX-RoboRun"),
    (b"200 OK", b"302 Found"),
])
def test_offline_wire_rejection_precedes_parser_and_body(offline_camera, old, new):
    port, _ = offline_camera
    raw = (b"HTTP/1.1 200 OK\r\nContent-Type: image/jpeg\r\n"
           b"X-RoboRun-Frame-Redacted: true\r\n"
           b"X-RoboRun-Capture-Monotonic-Ns: 1900000000\r\n\r\nbody")
    response = offline_response(raw.replace(old, new))
    port.robot._open = Mock(return_value=response)
    with patch.object(response, "begin", wraps=response.begin) as parse:
        with pytest.raises(ValueError, match="Image withheld"):
            port.robot.attested_frame("front")
        parse.assert_not_called()
    response.read.assert_not_called()


def test_offline_camera_direct_transport(offline_camera):
    import io
    from roborun_sdk import Robot
    from roborun_sdk.client import RobotUnavailable

    robot = Robot("http://localhost:8120", timeout=1.25)
    raw = (b"HTTP/1.0 200 OK\r\nContent-Type: image/jpeg\r\nContent-Length: 4\r\n"
           b"X-RoboRun-Frame-Redacted: true\r\n"
           b"X-RoboRun-Capture-Monotonic-Ns: 1900000000\r\n\r\nbody")
    with patch("http.client.HTTPConnection") as connect:
        conn = connect.return_value
        conn.sock.makefile.return_value = io.BytesIO(raw)
        assert robot.attested_frame("front") == (b"body", 1.9)
        connect.assert_called_once_with("127.0.0.1", 8120, timeout=1.25)
        conn.request.assert_called_once_with("GET", "/v1/cameras/front.jpg?blur=1",
                                             headers={"Connection": "close"})
        conn.getresponse.assert_not_called()
        conn.close.assert_called_once()
        conn.sock.makefile.return_value = Mock()
        conn.sock.makefile.return_value.readline.side_effect = TimeoutError
        with pytest.raises(RobotUnavailable, match="Image withheld"):
            robot.attested_frame("front")
