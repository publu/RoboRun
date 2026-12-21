"""Real loopback services. Opt into EGL tests in a private network namespace."""

import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time
from urllib.request import Request, urlopen
from urllib.error import HTTPError
import pytest

from roborun_sdk.dashboard_agent import parse, validate


def test_strict_action():
    tools = [
        dict(
            name="pivot_yaw",
            parameters=dict(angle=dict(type="number", min=-10, max=10)),
        )
    ]
    validate(tools, dict(tool="pivot_yaw", arguments=dict(angle=5)))
    for n in (True, "3", 11, float("nan")):
        with pytest.raises(ValueError):
            validate(tools, dict(tool="pivot_yaw", arguments=dict(angle=n)))
    with pytest.raises(ValueError):
        parse('{"tool":1,"tool":2}')


@pytest.fixture
def launch(tmp_path):
    if os.getenv("ROBORUN_TEST_MUJOCO_STATION") != "1":
        pytest.skip("requires isolated EGL and dedicated ports")
    children = []

    def start(*args):
        child = subprocess.Popen(
            [sys.executable, *args],
            env=dict(os.environ, HOME=str(tmp_path), MUJOCO_GL="egl"),
        )
        children.append(child)
        return child

    yield start
    for child in children:
        child.terminate()
        child.wait(timeout=10)


def wait(child, url):
    for _ in range(120):
        assert child.poll() is None
        try:
            with urlopen(url, timeout=2) as r:
                return r.read()
        except OSError:
            time.sleep(0.05)
    pytest.fail("Service unavailable")


def test_stock_ui(launch):
    child = launch(
        "-m", "roborun_sdk.cli", "dashboard", "--station", "http://127.0.0.1:18122"
    )
    root = "http://127.0.0.1:18130/"
    assets = Path(__file__).parents[1] / "src/roborun_sdk/viewer/dashboard"
    assert wait(child, root) == (assets / "index.html").read_bytes()
    for asset in assets.iterdir():
        assert urlopen(root + "ui/" + asset.name).read() == asset.read_bytes()
    with pytest.raises(HTTPError):
        urlopen(root + "ui/../cli.py")


def test_changed_profile(launch):
    child = launch(
        "-c",
        """
from types import SimpleNamespace
from roborun_sdk.sim_station import World,serve
world=World(SimpleNamespace(kind="rover",goal=(1,.3),obstacle=(2,-.3)),
            cameras={"mast_cam":"front"}, actions={"drive_ahead":"forward","pivot_yaw":"turn"},profile="cart")
serve(world,port=18122)
""",
    )
    root = "http://127.0.0.1:18122/v1/"
    caps = json.loads(wait(child, root + "capabilities"))
    assert caps["profile"] == "cart" and caps["sensors"] == ["odometry"]
    assert [t["name"] for t in caps["tools"]] == ["drive_ahead", "pivot_yaw"]
    assert caps["cameras"][0]["id"] == "mast_cam"
    origin = "https://app.roborun.app"
    for allowed in (origin, "http://127.0.0.1:18787", "http://localhost:34567"):
        preflight = Request(root + "agent/session", method="OPTIONS", headers={
            "Origin": allowed, "Access-Control-Request-Method": "POST",
            "Access-Control-Request-Headers": "content-type,x-roborun-session",
            "Access-Control-Request-Private-Network": "true",
        })
        with urlopen(preflight) as response:
            assert response.headers["Access-Control-Allow-Origin"] == allowed
            assert response.headers["Access-Control-Allow-Private-Network"] == "true"
            assert "X-RoboRun-Session" in response.headers["Access-Control-Allow-Headers"]
            exposed = response.headers["Access-Control-Expose-Headers"]
            assert "X-RoboRun-Frame-SHA256" in exposed
            assert "X-RoboRun-Physical-Accuracy-Eligible" in exposed
    for bad in ("null", "http://localhost:65536", "https://app.roborun.app.example.org"):
        with pytest.raises(HTTPError) as denied:
            urlopen(Request(root + "status", method="OPTIONS", headers={"Origin": bad}))
        assert denied.value.code == 403
        assert not denied.value.headers.get("Access-Control-Allow-Origin")
    headers = {"Origin": origin, "Content-Type": "application/json"}
    with urlopen(Request(root + "cameras/mast_cam.jpg", headers=headers)) as r:
        assert r.headers["Access-Control-Allow-Origin"] == origin
        assert (
            hashlib.sha256(r.read()).hexdigest() == r.headers["X-RoboRun-Frame-SHA256"]
        )
    with pytest.raises(HTTPError):
        urlopen(Request(root + "status", headers={"Origin": "https://example.org"}))

    def post(op, **body):
        result = json.load(
            urlopen(Request(root + "agent/" + op, json.dumps(body).encode(), headers))
        )
        assert result["simulated"] and not result["physical_accuracy_eligible"]
        return result

    headers["X-RoboRun-Session"] = post("session")["session"]
    config = dict(
        endpoint="http://127.0.0.1:18997/v1/chat/completions",
        protocol="openai",
        model="local",
    )
    with pytest.raises(HTTPError):
        post("model", **config, key="forbidden")
    post("model", **config)
    assert post("model/check")["status"] == "unavailable"
    with pytest.raises(HTTPError) as err:
        post("ask", instruction="Describe the scene")
    assert err.value.code == 400
    assert json.load(err.value)["error_code"] == "consent_missing"
    post("consent", cameras=["mast_cam"], data=["jpeg", "instruction", "tools"])
    with pytest.raises(HTTPError) as err:
        post("ask", instruction="Describe the scene")
    assert err.value.code == 400
    assert json.load(err.value)["error_code"] == "model_unavailable"
    post("session")
    with pytest.raises(HTTPError):
        post("approve", proposal_id="expired", revision=caps["revision"])


def test_residual_holdout_and_integrity(tmp_path):
    """The tail must never influence the fitted offsets."""
    pq = pytest.importorskip("pyarrow.parquet")
    import pyarrow as pa
    from roborun_sdk.sim_review import digest, policy, save, read

    root = tmp_path / "lerobot/data"
    root.mkdir(parents=True)
    path = root / "episode.parquet"
    pq.write_table(
        pa.table(
            {"observation.hold": [[0.0]] * 10, "action": [[1.0]] * 8 + [[-3.0]] * 2}
        ),
        path,
    )
    save(tmp_path / "export.json", dict(digest=digest(path), channels=["offset"]))
    result = policy(tmp_path, True)
    save(tmp_path / "train.json", result)
    assert result["frames"] == 8 and result["mse"] < 1e-6
    report = policy(tmp_path, False)
    assert report["simulated"] and not report["physical_accuracy_eligible"]
    assert report["baseline_mse"] == 9 and report["frames"] == 2
    assert report["mse"] == pytest.approx(16, abs=0.01)
    weights = tmp_path / "weights.json"
    save(weights, dict(read(weights), weights=[0]))
    with pytest.raises(ValueError):
        policy(tmp_path, False)


def test_description_discards_even_valid_tools():
    from roborun_sdk.dashboard_agent import request_mode, proposal_for_run

    action = dict(tool="reach", arguments={"mm": 100})
    parsed = dict(proposal=action)
    for request in (
        {"mode": "describe"},
        {"read_only": True},
        {"mode": "task", "read_only": True},
    ):
        run = dict(mode=request_mode(request))
        assert proposal_for_run(run, parsed) is None
        assert run["proposal_suppressed"] and parsed["proposal"] == action
    assert proposal_for_run(dict(mode=request_mode({})), parsed) == action
    with pytest.raises(ValueError):
        request_mode({"mode": "unknown"})


# PyAV 19 warns on the shared dataset writer's legacy proxies. Keep the
# exception local to this round-trip test and leave other warnings visible.
@pytest.mark.filterwarnings(
    r"ignore:VideoStream\.(width|height|pix_fmt|options) is deprecated; use VideoStream\.cctx\."
    r"(width|height|pix_fmt|options) instead$:DeprecationWarning:roborun_sdk.dataset$"
)
def test_sim_mp4_standalone(launch, tmp_path):
    """Export actual MuJoCo frames, then open the MP4 without any sidecars."""
    av = pytest.importorskip("av")
    pytest.importorskip("pyarrow")
    from roborun_sdk.dataset import append_episode
    from roborun_sdk.sim_video import tag_videos

    child = launch("-m", "roborun_sdk.cli", "sim", "arm", "--port", "18124")
    url = "http://127.0.0.1:18124/v1/cameras/front.jpg"
    frames = [(i, wait(child, url)) for i in range(4)]
    root = tmp_path / "dataset"
    append_episode(
        root,
        robot_type="mujoco_arm",
        robot="sim",
        profile="simulated",
        fps=20,
        features={"action": dict(names=["yaw", "reach"])},
        rows={"action": [[0.0, 0.0]] * 4},
        cameras={"observation.images.front": frames},
        prompt="Stationary camera",
    )
    (path,) = root.rglob("*.mp4")

    def pixels():
        with av.open(str(path)) as video:
            return [
                (f.time, hashlib.sha256(f.to_ndarray(format="rgb24").tobytes()).digest())
                for f in video.decode(video=0)
            ]

    before = pixels()
    tag_videos(root)
    tag_videos(root)
    assert len(before) == 4 and pixels() == before
    with av.open(str(path)) as video:
        assert video.metadata["simulated"] == "true"
        assert video.metadata["physical_accuracy_eligible"] == "false"
        assert (
            "simulated=true physical_accuracy_eligible=false"
            in video.metadata["comment"]
        )


def test_scene_markdown_cannot_relax_task_parsing():
    fenced = '```json\n{"proposal": null}\n```'
    assert parse(fenced, mode="describe") == {"proposal": None}
    with pytest.raises(ValueError):
        parse(fenced)


def test_alias_bounds_message():
    tools = [dict(name="pinch", parameters=dict(
        opening_mm=dict(type="number", min=20, max=100, unit="mm")))]
    with pytest.raises(ValueError) as error:
        validate(tools, dict(tool="pinch", arguments=dict(opening_mm=10)))
    assert str(error.value) == "pinch.opening_mm: 10 mm is outside [20, 100] mm"


def test_read_only_transport_warning():
    import shutil
    if not shutil.which("node"):
        pytest.skip("requires Node")
    js = Path(__file__).parents[1] / "src/roborun_sdk/viewer/dashboard/dashboard.js"
    source = js.read_text()
    helpers = "\n".join(line for line in source.splitlines()
                        if line.startswith(("const titleCase=", "const profileName=")))
    program = source[source.index("function hardwareStatus("):source.index("function disconnect(")]
    subprocess.run(["node", "-e", helpers + "\n" + program + """
const assert=require('node:assert/strict');
assert.equal(profileName('lab_slide'), 'Lab slide');
let output;
const write=()=>{};
const $=()=>({replaceChildren:row=>output=row});
const document={createElement:()=>({append(...parts){this.parts=parts}})};
hardwareStatus({simulated:false,arms:{right:{ok:true,can:{state:'OK'},
 motors:[{id:1,fresh:true,fault:0}]}},manipulator:{right:{last_error:'right: joint out of limits'}}});
assert.equal(output.parts[0].textContent,'Attention: right: joint out of limits');
assert.match(output.parts[2],/Transport .*CAN OK.*M1 fresh/);
"""], check=True)


def test_review_transport_and_schema(tmp_path):
    from roborun_sdk.dashboard_agent import Agent, schema
    from roborun_sdk.t701_station import Station, read_station

    station = Station(tmp_path / "absent.sock")
    agent = Agent(station, tmp_path)
    assert agent.flags == dict(simulated=False, physical_accuracy_eligible=False)
    assert agent.route("/v1/stop", {}, None)["confirmed"] is False
    for resource in ("plans", "stop", "status?anything", "../status"):
        with pytest.raises(ValueError):
            read_station(resource)
    with pytest.raises(ValueError):
        station.post("/v1/plans", {}, None)
    for host in ("localhost", "127.0.0.1", "[::1]"):
        with pytest.raises(ValueError):
            agent.endpoint(dict(endpoint=f"http://{host}:8120/v1/chat/completions",
                                model="local", protocol="openai"), 1)
    action = dict(tool="right_move_cartesian", arguments=dict(dx=0, dy=0, dz=.01))
    assert station.target(action, 1) == dict(action="move_cartesian", side="right",
        delta_m=[0, 0, .01], orientation="keep", clamp_table=False)
    for angle in (-.01, 2.11, "1", False, float("nan")):
        with pytest.raises(ValueError):
            validate(schema(station), dict(tool="left_gripper", arguments=dict(pos=angle)))


def test_review_consent_is_session_bound(tmp_path):
    from roborun_sdk.dashboard_agent import Agent, DATA
    from roborun_sdk.t701_station import Station

    agent = Agent(Station(tmp_path / "absent.sock"), tmp_path)
    session = agent.route("/v1/agent/session", {}, None)["session"]
    agent.route("/v1/agent/model", dict(endpoint="http://127.0.0.1:18080/v1/chat/completions",
                                       protocol="openai", model="local"), session)
    with pytest.raises(ValueError):
        agent.route("/v1/agent/consent", dict(cameras=["top"], data=DATA), session)
    agent.route("/v1/agent/disconnect", {}, session)
    with pytest.raises(ValueError):
        agent.route("/v1/agent/approve", {}, session)


def test_cartesian_field_errors_and_guidance():
    from roborun_sdk.t701_station import Station
    from roborun_sdk.dashboard_agent import schema, tool_guidance, ParameterBoundsError
    tools = schema(Station)
    hints = tool_guidance(tools)
    for tool in tools:
        assert tool["name"] in hints
        for key, spec in tool["parameters"].items():
            assert f"{key} ({spec['type']}, {spec['unit']})" in hints
    for args, problem in [
        (dict(dz=.01), "missing required arguments: dx, dy (required: dx, dy, dz)"),
        (dict(dx=0, dy=0, dz=.01, untrusted=1), "unexpected arguments"),
        (dict(dx=0, dy=0, dz="untrusted"), "dz: expected number in m"),
        (dict(dx=True, dy=0, dz=.01), "dx: expected number in m"),
    ]:
        with pytest.raises(ParameterBoundsError) as exc:
            validate(tools, dict(tool="right_move_cartesian", arguments=args))
        assert problem in str(exc.value)
        assert "untrusted" not in str(exc.value)


def test_review_geometry_and_binding(tmp_path):
    from roborun_sdk.t701_station import Station, gate
    from roborun_sdk.dashboard_agent import Agent
    station = Station(tmp_path / "broker")
    agent = Agent(station, tmp_path)
    arms = {s: dict(motors=[dict(id=1, encoder_rad=0)], tool_pos_m=[0, 0, .1])
            for s in ("left", "right")}
    arms["left"].update(low_z_mm=-15.44, table_z_mm=26.89)
    station.status = dict(instance="one", moving=False, arms=arms)
    station.motion_gate = gate(station.status, {})
    interlocks = " ".join(station.motion_gate["interlocks"])
    assert "-42.33" in interlocks and "low_z_mm" in interlocks
    preview = station.preview(dict(tool="right_move_cartesian", arguments=dict(dx=0, dy=0, dz=.01)))
    assert not preview["allowed"] and "unknown" in preview["summary"]
    for side in arms:
        revision = agent.revision()
        arms[side]["motors"][0]["encoder_rad"] = .01
        assert agent.revision() != revision


@pytest.mark.skipif(not sys.platform.startswith("linux"), reason="Linux socket path length")
def test_socket_length():
    from roborun_sdk.t701_station import Station
    Station("/" + "a" * 106)
    with pytest.raises(ValueError, match="AF_UNIX"):
        Station("/" + "a" * 107)


def test_invalid_run_omission_http(tmp_path):
    """Exercise real history serialization, including migration of pre-0.1.4 runs."""
    import threading
    from http.server import ThreadingHTTPServer
    from roborun_sdk.dashboard_agent import omit_invalid
    from roborun_sdk.t701_station import Station
    from roborun_station.simulation import dashboard_handler

    rid = "a" * 32
    folder = tmp_path / rid
    folder.mkdir()
    text = "unvalidated model material"
    old = dict(id=rid, created=1, profile="t701_ht", state="invalid", raw=text,
               parsed=dict(answer=text), answer=text, predicted_effect=text,
               validation_error="Expected a scene answer or one valid action within current limits.")
    path = folder / "run.json"
    path.write_text(json.dumps(old))
    expected = omit_invalid(dict(old))
    assert expected["raw_sha256"] == hashlib.sha256(text.encode()).hexdigest()
    with ThreadingHTTPServer(("127.0.0.1", 0), None) as server:
        server.RequestHandlerClass = dashboard_handler(Station(tmp_path / "broker"), server.server_port, tmp_path)
        worker = threading.Thread(target=server.serve_forever, daemon=True)
        worker.start()
        try:
            root = f"http://127.0.0.1:{server.server_port}/v1/runs"
            assert json.loads(path.read_text()) == expected
            for value in [path.read_bytes(), urlopen(root).read(), urlopen(root + "/" + rid).read()]:
                assert text.encode() not in value
                assert b'"raw"' not in value and b'"parsed"' not in value
        finally:
            server.shutdown()
            worker.join()


def test_operator_is_not_loaded_by_review():
    subprocess.run([sys.executable, "-c", """
import sys
from roborun_sdk.t701_station import Station
Station('broker')
assert 'roborun_sdk.t701_commissioned' not in sys.modules
"""], check=True)


@pytest.mark.parametrize("url", [
    "http://127.0.0.1:8120", "http://127.0.0.1:8135", "http://localhost:8121",
    "http://127.0.0.1:8121/v/demo/", "http://127.0.0.1:8121?next=8120",
])
def test_operator_origin(url):
    from roborun_sdk.t701_commissioned import operator_port
    with pytest.raises(ValueError):
        operator_port(url)


def test_bound_operator_plan():
    from roborun_sdk.t701_commissioned import bound
    arms = {s: dict(joints_rad=[0.] * 7) for s in ("right", "left")}
    run = dict(before=dict(instance="one", stop_epoch=2, arms=arms))
    plan = dict(executable=True, instance="one", stop_epoch=2, guard_reasons=[],
                observation=dict(arms={s: a["joints_rad"] for s, a in arms.items()}),
                created_at=1, expires_at=26)
    assert bound(plan, run, 2)
    assert not bound(plan, run, 26)
    for patch in [dict(instance="two"), dict(stop_epoch=3), dict(guard_reasons=["interlock"]),
                  dict(executable=False), dict(expires_at=27)]:
        assert not bound(dict(plan, **patch), run, 2)
