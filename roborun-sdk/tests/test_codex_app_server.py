"""Tiny stdio peer for testing the planner protocol without a login or network."""
import json
import os
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import pytest

from roborun_sdk.codex_app_server import CodexAppServer, DEFAULT_MODEL, PlannerError, PROVIDER
from roborun_sdk.dashboard_agent import Agent, DATA, omit_invalid
from roborun_sdk.t701_station import Station


@pytest.fixture
def peer(tmp_path, monkeypatch):
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setenv("PATH", str(tmp_path))
    monkeypatch.setenv("PRIVATE_ENV", "excluded")
    (tmp_path / ".codex").mkdir()
    (tmp_path / ".codex/config.toml").write_text("[mcp_servers.viewer]\n[mcp_servers.reader-2]\n")
    script = tmp_path / "codex"
    script.write_text("#!" + sys.executable + "\n" + r"""
import sys, os, json, time
from pathlib import Path
root = Path.home()
mode = (root/'mode').read_text() if (root/'mode').exists() else ''
def record(name, data):
    (root/name).write_text(json.dumps(data))
def send(**payload):
    print(json.dumps(payload), flush=True)
record('args', sys.argv[1:])
record('env', list(os.environ))
record('cwd', os.getcwd())
for line in sys.stdin:
    req = json.loads(line)
    method = req['method']
    data = req['params']
    if method == 'initialize':
        send(id=87, method='tool/call', params={})
        record('refusal', json.loads(sys.stdin.readline()))
        result = {}
    elif method == 'initialized':
        continue
    elif method == 'thread/start':
        record('thread', data)
        result = dict(thread=dict(id='t'), model='other' if mode=='wrong' else data['model'],
                      modelProvider='other' if mode=='redirect' else 'openai')
        if mode == 'omitted':
            del result['modelProvider']
        if mode == 'numeric':
            result['modelProvider'] = 1
    elif method == 'account/read':
        result = dict(account=None if mode=='out' else dict(type='chatgpt'))
    elif method == 'turn/start':
        record('turn', data)
        record('pid', os.getpid())
        if mode == 'hang':
            time.sleep(30)
        send(id=req['id'], result=dict(turn=dict(id='r')))
        send(method='item/completed', params=dict(item=dict(type='agentMessage',text='invalid text')))
        send(method='turn/completed', params=dict(turn=dict(id='r', status='completed')))
        continue
    else:
        raise AssertionError
    send(id=req['id'], result=result)
""")
    script.chmod(0o700)
    return tmp_path


def test_check_is_ephemeral_and_tool_free(peer):
    def read(name):
        return json.loads((peer / name).read_text())

    assert CodexAppServer().check() == dict(status="ready", selected_model=DEFAULT_MODEL,
                                           provider=PROVIDER, transport="stdio")
    assert not (peer / "turn").exists()
    assert not Path(read("cwd")).exists()
    assert read("refusal") == dict(id=87, error=dict(code=-32601, message="Tools unavailable"))
    assert set(read("env")) <= {"HOME", "LANG", "USER", "TMPDIR", "XDG_RUNTIME_DIR", "PATH", "LC_CTYPE"}
    args = read("args")
    assert args[:3] == ["app-server", "--listen", "stdio://"]
    assert all(flag == "-c" for flag in args[3::2])
    assert set(args[4::2]) == {
        'web_search="disabled"', 'model_reasoning_effort="low"',
        "mcp_servers.viewer.enabled=false", "mcp_servers.reader-2.enabled=false",
        *("features." + name + "=false" for name in (
            "shell_tool", "apps", "plugins", "multi_agent", "browser_use", "computer_use",
            "image_generation", "skill_search")),
    }
    thread = read("thread")
    assert thread["model"] == "gpt-6.3-astra" and thread["modelProvider"] == "openai"
    assert thread["cwd"] == read("cwd") and thread["ephemeral"]
    assert thread["sandbox"] == "read-only" and thread["approvalPolicy"] == "never"


@pytest.mark.parametrize("mode,error", [("wrong", "did not select"), ("out", "signed out"),
                                        ("redirect", "OpenAI provider")])
def test_no_fallback_or_image(peer, mode, error):
    (peer / "mode").write_text(mode)
    with pytest.raises(PlannerError, match=error):
        CodexAppServer().raw({}, b"\xff\xd8")
    assert not (peer / "turn").exists()


@pytest.mark.parametrize("mode", ["omitted", "numeric"])
@pytest.mark.parametrize("check", [True, False])
def test_explicit_provider_required(peer, mode, check):
    (peer / "mode").write_text(mode)
    planner = CodexAppServer()
    with pytest.raises(PlannerError, match="OpenAI provider"):
        if check:
            planner.check()
        else:
            planner.raw({"camera": "front"}, b"\xff\xd8")
    assert (peer / "thread").exists()
    assert not (peer / "turn").exists()


def test_invalid_configuration(peer):
    (peer / ".codex/config.toml").write_text("[")
    with pytest.raises(PlannerError, match="MCP"):
        CodexAppServer().check()
    assert not (peer / "args").exists()


def test_turn_and_omission(peer):
    text = CodexAppServer("editable").raw(dict(camera="front"), b"\xff\xd8")
    assert text == "invalid text"
    assert "invalid text" not in json.dumps(omit_invalid(dict(state="invalid", raw=text, answer=text)))
    turn = json.loads((peer / "turn").read_text())
    assert turn["effort"] == "low"
    assert turn["input"] == [dict(type="text", text=json.dumps(dict(camera="front"))),
                             dict(type="image", url="data:image/jpeg;base64,/9g=")]


def test_stop_cancels_peer_and_consent(peer):
    agent = Agent(Station(peer / "absent.sock"), peer)
    session = agent.route("/v1/agent/session", {}, None)["session"]
    cfg = dict(protocol="codex", model=DEFAULT_MODEL)
    agent.route("/v1/agent/model", cfg, session)
    status = agent.route("/v1/agent/model/check", {}, session)
    assert status["provider"] == PROVIDER and status["selected_model"] == DEFAULT_MODEL
    assert status["endpoint"] == "" and status["transport"] == "stdio"
    consent = dict(data=DATA, simulated=False, cameras=["front"], model=cfg)
    with pytest.raises(ValueError):
        agent.route("/v1/agent/consent", dict(consent, model={}), session)
    agent.route("/v1/agent/consent", consent, session)
    (peer / "mode").write_text("hang")
    with ThreadPoolExecutor() as pool:
        pending = pool.submit(agent.endpoint(agent.model, 5).raw, {}, b"\xff\xd8", cancel=agent.cancel)
        for _ in range(200):
            if (peer / "pid").exists():
                break
            time.sleep(.01)
        agent.route("/v1/stop", {}, session)
        with pytest.raises(InterruptedError):
            pending.result(timeout=3)
    assert not agent.consent
    with pytest.raises(ProcessLookupError):
        os.kill(int((peer / "pid").read_text()), 0)
