"""Offline policy tests. Status documents are test inputs, never motor authorizations."""
import json
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from http.server import ThreadingHTTPServer
from urllib.error import HTTPError
from urllib.request import urlopen

import pytest

from roborun_sdk.dashboard import camera_handler
from roborun_sdk.dashboard_agent import Agent
from roborun_sdk.t701_commissioned import Operator, commissioned_gate, guards, plan_scope
from roborun_sdk.t701_station import Station, REVIEW_ONLY, gate, camera_health, scoped_interlocks


@pytest.fixture
def sample():
    now = time.monotonic()
    arms = {}
    for side in ("left", "right"):
        q = [0.] * 6 + [1. if side == "left" else -1.]
        motors = [dict(id=i, fresh=True, fault=0, seen_at=now, encoder_rad=x, rad_s=0.)
                  for i, x in enumerate(q + [1.], 1)]
        arms[side] = dict(ok=True, motors=motors, joints_rad=q, can=dict(state="OK", tx_errors=0, rx_errors=0),
                          gripper_rad=1., low_z_mm=33.02, table_z_mm=0., tool_pos_m=[.1, .2, .3])
    return dict(profile="t701_ht", measurement_source="fixture", simulated=False, arms=arms,
                controller=True, moving=False, ready=True, monitor_ready=True, motion_enabled=False,
                calibrated=True, feedback_at=now, feedback_age_s=.01, task=None, stop_epoch=0,
                instance="fixture", operator_guards=[], manipulator={"left": {}, "right": {}},
                tactile=dict(ok=False, error="PaXini adapter not found"))


def test_review_and_commissioned_contract(sample, tmp_path):
    sample["arms"]["left"]["low_z_mm"] = -42.32
    sample["cameras"] = {"front": dict(state="failed", age_s=95, fps=0)}
    cards = dict(cameras=[dict(id=k, label=k, optics={"delivered": {}}) for k in Station.names])
    for cls in (Station, Operator):
        # Evaluate the status renderer only. No commissioned write transport is constructed.
        w = cls.__new__(cls)
        Station.__init__(w, "unused")
        w.source, w.active = "fixture", None
        w.read_station = {"status": sample, "cameras": cards}.__getitem__
        status = w.get("/v1/status")
        assert status["telemetry"]["gripper_rad"] == {"left": 1., "right": 1.}
        g = status["motion_gate"]
        assert g["advisories"] == ["PaXini unplugged · tactile tasks unavailable", "Front camera failed"]
        assert not g["tactile_ready"]
        assert "-42.32" in g["arm_interlocks"]["left"][0]
        assert g["arm_interlocks"]["right"] == []
        assert g["interlocks"] == g["global_interlocks"] + g["arm_interlocks"]["left"]
        assert g["motion_enabled"] is False and g["on_site_approval_required"] is True
        if cls is Station:
            assert status["review_connected"] and g["mode"] == "review_only"
            assert g["global_interlocks"] == [REVIEW_ONLY]
            agent = Agent(w, tmp_path)
            revision = agent.revision()
            sample.update(monitor_ready=False, ready=False)
            assert not w.get("/v1/status")["ok"]
            assert agent.revision() == revision  # scene Q&A survives, task token does not
            sample.update(monitor_ready=True, ready=True)
        else:
            assert "review_connected" not in status and g["mode"] == "commissioned"
            assert not g["global_interlocks"]


@pytest.mark.parametrize("tool", ["move_cartesian", "gripper"])
def test_validated_direct_steps_scope(sample, tool):
    sample["arms"]["left"]["low_z_mm"] = -42.32
    station = Station("unused")
    for side in ("left", "right"):
        args = dict(pos=1.) if tool == "gripper" else dict(dx=0, dy=0, dz=.01)
        step = station.target(dict(tool=f"{side}_{tool}", arguments=args), 1)
        target, tactile = plan_scope(dict(steps=[step]))
        assert target == side and not tactile
        reasons = guards(sample, target, requires_tactile=tactile)
        if side == "right":
            assert not reasons
        else:
            assert len(reasons) == 1 and "-42.32" in reasons[0]
    with pytest.raises(ValueError):
        station.target(dict(tool="right_gripper", arguments=dict(pos=1., tactile=True)), 1)


@pytest.mark.parametrize("target", [None, "both", "unexpected"])
def test_unscoped_checks_both_arms(sample, target):
    sample["arms"]["left"].pop("table_z_mm")
    sample["manipulator"]["right"]["last_error"] = "right: joint out of limits"
    reasons = guards(sample, target)
    assert "right: joint out of limits" in reasons
    assert any("left:" in r and "table_z_mm" in r for r in reasons)


@pytest.mark.parametrize("tactile", [
    None, {}, dict(ok=True), dict(ok=False, status="fresh"),
    dict(ok=True, status="stale"), dict(ok=True, status="fresh", stale=True),
])
def test_tactile_dependency(sample, tactile):
    sample["tactile"] = tactile
    g = commissioned_gate(sample, {})
    assert not g["interlocks"] and g["advisories"]
    assert guards(sample, "right") == []
    assert guards(sample, "right", requires_tactile=True) == ["Fresh tactile feedback required"]
    assert plan_scope(dict(steps=[dict(action="gripper", side="right", requires_tactile=True)])) == ("right", True)
    assert plan_scope(dict(steps=[dict(action="tactile_grasp", side="left")])) == (None, True)
    assert plan_scope(dict(rollout_id="a"*32)) == (None, True)
    sample["tactile"] = dict(ok=True, status="fresh")
    assert not guards(sample, "right", requires_tactile=True)


@pytest.mark.parametrize("fault", [
    "stale", "fault", "speed", "can", "motor age", "limits", "error", "low_z_mm", "missing motor",
])
def test_arm_limits_are_local(sample, fault):
    arm = sample["arms"]["right"]
    motor = arm["motors"][0]
    if fault == "stale":
        motor["fresh"] = False
    elif fault == "fault":
        motor["fault"] = 1
    elif fault == "speed":
        motor["rad_s"] = .035
    elif fault == "can":
        arm["can"]["tx_errors"] = 1
    elif fault == "motor age":
        motor["seen_at"] -= 1.
    elif fault == "limits":
        motor["encoder_rad"] = 9
    elif fault == "error":
        sample["manipulator"]["right"]["last_error"] = "right: joint out of limits"
    elif fault == "low_z_mm":
        arm.pop("low_z_mm")
    else:
        arm["motors"].pop()
    assert guards(sample, "right")
    assert not guards(sample, "left")
    assert guards(sample) == guards(sample, "right")
    sample["operator_guards"] = ["Station unavailable"]
    assert "Station unavailable" in guards(sample, "left")


@pytest.mark.parametrize("change", [
    dict(instance=None), dict(stop_epoch=False), dict(ready=False), dict(controller=False),
    dict(feedback_age_s=False), dict(feedback_age_s=.18), dict(feedback_at=0), dict(calibrated=False),
    dict(motion_enabled=True), dict(holding={"left": True}), dict(moving=True), dict(task={"id": "x"}),
    dict(measurement_source="unknown"), dict(operator_guards=None), dict(monitor_ready=False),
])
def test_global_guard_cannot_be_scoped_away(sample, change):
    sample.update(change)
    g = commissioned_gate(sample, {})
    assert g["global_interlocks"]
    assert all(scoped_interlocks(g, side) for side in ("left", "right", None))
    assert gate(sample, {})["motion_enabled"] is False


def test_native_veto_is_authoritative(sample):
    # Native operator_status may require tactile and both arms on every preview.
    # Native verify_pose independently rechecks both arms and the owner's vetoes.
    vetoes = ["Fresh tactile feedback required", "left joint warning or table discrepancy"]
    sample["operator_guards"] = vetoes
    assert guards(sample, "right") == vetoes
    assert commissioned_gate(sample, {})["operator_guards"] == vetoes


def test_failed_secondary_camera_http(tmp_path):
    from roborun_station.simulation import dashboard_handler

    station = Station("unused")
    station.camera_info["front"] = camera_health(dict(state="failed", fps=True, age_s=float("inf")))
    assert station.camera_info["front"] == {"state": "failed", "fps": None, "age_s": None}
    with ThreadingHTTPServer(("127.0.0.1", 0), None) as server:
        server.RequestHandlerClass = camera_handler(dashboard_handler(station, server.server_port, tmp_path))
        worker = threading.Thread(target=server.serve_forever, daemon=True)
        worker.start()
        try:
            with station.frame_locks["front"], pytest.raises(HTTPError) as exc:
                urlopen(f"http://127.0.0.1:{server.server_port}/v1/cameras/front.jpg", timeout=.5)
            assert exc.value.code == 503
            assert "front camera unavailable" in json.load(exc.value)["error"]
        finally:
            server.shutdown()
            worker.join()


def test_slow_secondary_cannot_hold_top_lock():
    station = Station("unused")
    started, release = threading.Event(), threading.Event()

    def capture(name):
        if name == "front":
            started.set()
            release.wait(timeout=3)
        raise RuntimeError(name)

    station._capture = capture  # exercise lock scheduling only, never supply synthetic pixels
    with ThreadPoolExecutor(max_workers=2) as pool:
        front = pool.submit(station.frame, "front")
        try:
            assert started.wait(timeout=1)
            top = pool.submit(station.frame, "top")
            with pytest.raises(RuntimeError, match="top"):
                top.result(timeout=.5)
            assert not front.done()
        finally:
            release.set()
        with pytest.raises(RuntimeError, match="front"):
            front.result(timeout=1)


def test_dashboard_checks_selected_arm_and_owner():
    import shutil
    import subprocess
    from pathlib import Path

    if not shutil.which("node"):
        pytest.skip("requires Node")
    js = Path(__file__).parents[1] / "src/roborun_sdk/viewer/dashboard/dashboard.js"
    body = js.read_text().split("function clearForPlan(")[1].split("function planState(")[0]
    subprocess.run(["node", "-e", "function clearForPlan(" + body + """
const assert=require('node:assert/strict');
const g={mode:'commissioned',motion_enabled:false,arm_interlocks:{left:['clearance'],right:[]},
         global_interlocks:[],operator_guards:[],interlocks:['clearance'],tactile_ready:false};
for(const action of ['move_cartesian','gripper']){
  const plan={steps:[{action,side:'right'}]};
  assert.equal(clearForPlan(g,plan),true);
  for(const side of ['left','both','unknown'])assert.equal(clearForPlan(g,{steps:[{action,side}]}),false);
  for(const patch of [{global_interlocks:['idle']},{operator_guards:['owner veto']},{motion_enabled:true},
                      {mode:'review_only'}])assert.equal(clearForPlan({...g,...patch},plan),false);
  assert.equal(clearForPlan(g,{...plan,requires_tactile:true}),false);
  assert.equal(clearForPlan(g,{...plan,rollout_id:'rollout'}),false);
}
"""], check=True)


def test_finished_task_attendance_never_renews():
    station = Operator.__new__(Operator)
    station.active = None
    station.finished_task = "finished"
    station.attended = 0
    assert station.attend({"task_id": "finished"}) == {"attended": False, "finished": True}
    with pytest.raises(ValueError):
        station.attend({"task_id": "other"})
    station.active = {"task_id": "new"}
    with pytest.raises(ValueError):
        station.attend({"task_id": "finished"})
    assert station.attended == 0
