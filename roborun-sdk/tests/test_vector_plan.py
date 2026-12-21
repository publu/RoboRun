import json
from pathlib import Path

import pytest
from roborun_sdk.vector_plan import validate_vector_plan, vector_digest


def fixture():
    return json.loads((Path(__file__).parent / "data/vector_plan_v1.json").read_text())


def test_roundtrip():
    for side in ("left", "right"):
        plan = dict(fixture(), side=side)
        assert validate_vector_plan(plan) == json.loads(json.dumps(plan))
        assert vector_digest(plan) == vector_digest(dict(reversed(list(plan.items()))))
    with pytest.raises(ValueError):
        validate_vector_plan(plan, image_size=(200, 240))


@pytest.mark.parametrize("section,index,key,value", [
    (None,0,"frame","world"), (None,0,"side","both"), (None,0,"id","é"),
    (None,0,"id","a"*65), (None,0,"job_id",""), (None,0,"duration_s",16),
    (None,0,"waypoints",[]), (None,0,"warnings",["exec(1)"]),
    (None,0,"warnings",["https://example.org"]), (None,0,"signature","x"),
    ("waypoints",0,"t_s",0.1), ("waypoints",1,"t_s",0),
    ("waypoints",0,"confidence",True), ("waypoints",1,"confidence",1.1),
    ("waypoints",1,"quat_xyzw",[1,1,0,0]), ("waypoints",0,"joints",[]),
    ("waypoints",1,"xyz_m",[0,0,float("nan")]), ("events",0,"gripper_open",-1),
    ("events",0,"t_s",2), ("trace",1,"uv_px",[0,0]), ("trace",2,"uv_px",None),
    ("trace",2,"t_s",0), ("trace",0,"valid",1), ("trace",0,"uv_px",[640,0]),
])
def test_invalid(section, index, key, value):
    plan = fixture()
    (plan[section][index] if section else plan)[key] = value
    with pytest.raises(ValueError):
        validate_vector_plan(plan)
