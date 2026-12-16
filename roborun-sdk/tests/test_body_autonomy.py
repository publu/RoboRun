"""Task lifecycle over real loopback HTTP; scripted planners here are test doubles."""
import threading
import time
from types import SimpleNamespace

import pytest

from roborun_sdk.body.autonomy import enable, function, InferenceRelay
from roborun_sdk.body.server import BodyRobot, serve
from roborun_sdk.client import Robot, RobotError


def until(predicate, seconds=2):
    end = time.monotonic()+seconds
    while time.monotonic()<end:
        result = predicate()
        if result: return result
        time.sleep(.001)
    raise AssertionError('Condition did not become true')


@pytest.fixture
def api(monkeypatch):
    from roborun_sdk.body import profiles
    monkeypatch.setattr(profiles, 'load', lambda _: dict(label='Test', robot=dict(kind='humanoid')))
    controller = SimpleNamespace(tools=[function('walk', 'test action', {})], actions=[], halt=threading.Event(),
                                 halt_started=threading.Event(), fault=False)
    controller.halt.set()
    def perform(name, args, cancelled):
        controller.actions.append(name)
        controller.last_cancelled = cancelled
        if name == 'halt':
            controller.halt_started.set()
            controller.halt.wait(2)
            return dict(confirmed=True)
        if controller.fault: raise RuntimeError('motor feedback lost')
        return dict(status='done')
    controller.perform = perform
    base = SimpleNamespace(state=lambda: dict(vx=0,vy=0,vyaw=0,estimated=False),stop=lambda: None)
    body = BodyRobot('test',base,SimpleNamespace(state=lambda:{}),jobs=None)
    body.http_events = []
    relay = InferenceRelay()
    autonomy = enable(body,controller,relay,seconds=2,max_calls=10)
    monkeypatch.setattr(autonomy,'observe',lambda:dict(observation_id=len(controller.actions)+1,state=dict(finite=True),jpeg_base64=''))
    server = serve(body,port=0);thread = threading.Thread(target=server.serve_forever,daemon=True);thread.start()
    client = Robot(autonomy.api)
    yield SimpleNamespace(body=body,controller=controller,relay=relay,client=client)
    controller.halt.set()
    if body.current: body.current[1].set()
    until(lambda: body.current is None)
    server.shutdown();server.server_close();thread.join(2)


def respond(api,name,arguments=None):
    pending = until(lambda:api.client.call('GET','/v1/autonomy/inference')['pending'])
    api.client.call('POST','/v1/autonomy/inference/'+pending['id'],dict(name=name,arguments=arguments or {}))
    return pending


def test_task_loop_uses_http_and_does_not_finish_before_measured_stop(api):
    task=api.client.start('walk')
    with pytest.raises(RobotError) as busy: api.client.start('another')
    assert busy.value.status==409
    respond(api,'walk')
    until(lambda:len(api.controller.actions)==1)
    api.controller.halt.clear()
    respond(api,'finish',dict(status='done',message='Observed the result'))
    assert api.controller.halt_started.wait(1)
    view=api.client.task(task['id'])
    assert view['status']=='running' and view['stage']=='stopping'
    api.controller.halt.set()
    result=until(lambda: (v if (v:=api.client.task(task['id']))['status']=='done' else None))
    assert result['final_stop']['confirmed']
    assert api.controller.actions==['walk','halt']
    assert api.controller.last_cancelled.is_set()  # Completed task leases cannot actuate later.
    assert any(e['path']=='/v1/body/action' and e['status']==200 for e in api.body.http_events)


def test_stop_during_inference_rejects_late_model_response(api):
    task=api.client.start('wait for vision')
    pending=until(lambda:api.client.call('GET','/v1/autonomy/inference')['pending'])
    api.client.call('POST','/v1/stop')
    until(lambda:api.client.task(task['id'])['status']=='stopped')
    with pytest.raises(RobotError) as stale:
        api.client.call('POST','/v1/autonomy/inference/'+pending['id'],dict(name='walk',arguments={}))
    assert stale.value.status==409
    assert api.controller.actions==['halt']


def test_actions_cannot_bypass_task_ownership(api):
    api.client.start('wait')
    with pytest.raises(RobotError) as refused:
        api.client.call('POST','/v1/body/action',dict(name='walk',arguments={}))
    assert refused.value.status==409 and not api.controller.actions


def test_policy_error_fails_task_and_stops_before_more_inference(api):
    api.controller.fault=True
    task=api.client.start('walk')
    respond(api,'walk')
    result=until(lambda: (v if (v:=api.client.task(task['id']))['status']=='failed' else None))
    assert result['final_stop']['confirmed']
    assert api.controller.actions==['walk','halt']
    assert api.controller.last_cancelled.is_set()


def test_existing_body_policy_actions_bound_commands_and_cancel():
    from roborun_sdk.body.actions import AdapterActions
    cancel = threading.Event()
    commands, stops = [], []
    def command(*twist):
        commands.append(twist); cancel.set()
    base = SimpleNamespace(command=command,stop=lambda:stops.append(True),state=lambda:dict(vx=0,vy=0,vyaw=0,estimated=False))
    head = SimpleNamespace(dof=0)
    actions = AdapterActions(base,head,dict(robot=dict(limits=dict(vx_m_s=[0,.2],vy_m_s=[0,0],vyaw_rad_s=[-.3,.3]))))
    args=dict(forward_m_s=.1,lateral_m_s=0,yaw_rad_s=0,duration_s=2)
    with pytest.raises(ValueError): actions.perform('drive',dict(args,forward_m_s=.4),cancel)
    assert not commands
    result=actions.perform('drive',args,cancel)
    assert result['status']=='stopped' and commands==[(.1,0,0)] and stops
    assert actions.perform('halt',{},cancel)['confirmed']


def test_task_deadline_stops_an_unanswered_model_request(api):
    api.body.autonomy.seconds=.08
    task=api.client.start('wait')
    result=until(lambda: (v if (v:=api.client.task(task['id']))['status']=='failed' else None))
    assert 'deadline' in result['message']
    assert result['final_stop']['confirmed']


def test_standard_robot_run_follows_the_body_task_stream(api):
    result = {}
    thread = threading.Thread(target=lambda: result.update(task=api.client.run('walk and inspect', timeout=2)),daemon=True)
    thread.start()
    respond(api,'walk')
    respond(api,'finish',dict(status='done',message='Observed the result'))
    thread.join(2)
    assert result['task']['status']=='done'
    assert result['task']['final_stop']['confirmed']
    assert any(e['path'].endswith('/live') and e['status']==200 for e in api.body.http_events)


def test_responses_planner_sends_current_image_and_cancels_wait():
    from roborun_sdk.body.autonomy import ResponsesPlanner
    received, release = threading.Event(),threading.Event()
    captured = {}
    def create(**kwargs):
        captured.update(kwargs);received.set();release.wait(2)
        return SimpleNamespace(status='completed',output=[SimpleNamespace(type='function_call',name='finish',
                                                                         arguments='{"status":"done","message":"seen"}')])
    planner=ResponsesPlanner(SimpleNamespace(responses=SimpleNamespace(create=create)),model='gpt-6.1-sol')
    cancelled=threading.Event();errors=[]
    def infer():
        try: planner.next(dict(prompt='look',history=[],observation=dict(jpeg_base64='image',state={}),tools=[]),
                          cancelled,time.monotonic()+2)
        except TimeoutError as error: errors.append(str(error))
    thread=threading.Thread(target=infer);thread.start();assert received.wait(1)
    cancelled.set();thread.join(.5);release.set()
    assert errors and not thread.is_alive()
    assert captured['model']=='gpt-6.1-sol' and captured['tool_choice']=='required'
    assert captured['input'][0]['content'][1]['image_url']=='data:image/jpeg;base64,image'
