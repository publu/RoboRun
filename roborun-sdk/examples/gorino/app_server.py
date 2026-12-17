"""Use the signed-in Codex app server as an image-to-JSON planner over private stdio."""
import json
from pathlib import Path
import queue
import subprocess
import tempfile
import threading
import time

from roborun_sdk.body.autonomy import INSTRUCTIONS


def object_schema(**fields):
    return dict(type='object', properties=fields, required=list(fields), additionalProperties=False)


def decision_schema(tools):
    choices = [object_schema(name=dict(type='string', enum=[t['name']]), arguments=t['parameters']) for t in tools]
    return object_schema(action=dict(anyOf=choices))


def infer(inputs, schema, instructions, model, cancelled, deadline):
    """One isolated inference. Terminating the process discards late replies and per-turn state."""
    with tempfile.TemporaryDirectory(dir=Path.cwd(), prefix='.gorino-inference-') as cwd:
        command = ['codex', 'app-server', '--disable', 'apps', '--disable', 'plugins',
                   '-c', 'web_search="disabled"', '-c', 'mcp_servers={}']
        if cancelled.is_set() or time.monotonic() >= deadline:
            raise TimeoutError('App-server inference cancelled or expired')
        proc = subprocess.Popen(command, cwd=cwd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                stderr=subprocess.DEVNULL, text=True, encoding='utf-8')
        messages = queue.Queue()

        def read():
            try:
                for line in proc.stdout:
                    messages.put(json.loads(line))
            finally:
                messages.put(None)

        reader = threading.Thread(target=read, daemon=True)
        reader.start()

        def send(method, params, number=None):
            message = dict(method=method, params=params)
            if number is not None:
                message['id'] = number
            proc.stdin.write(json.dumps(message)+'\n')
            proc.stdin.flush()

        def receive():
            while not cancelled.is_set() and time.monotonic() < deadline:
                try:
                    msg = messages.get(timeout=.05)
                except queue.Empty:
                    continue
                if msg is None:
                    raise RuntimeError('Codex app server closed before completing inference')
                if 'method' in msg and 'id' in msg:
                    raise RuntimeError('Planner requested an unsupported client operation')
                if 'error' in msg:
                    raise RuntimeError(str(msg['error'].get('message'))[:500])
                return msg
            raise TimeoutError('App-server inference cancelled or expired')

        def request(number, method, **params):
            send(method, params, number)
            while True:
                msg = receive()
                if msg.get('id') == number:
                    return msg['result']

        try:
            request(1, 'initialize', clientInfo=dict(name='gorino', version='1.0'),
                    capabilities=dict(experimentalApi=True))
            send('initialized', {})
            thread = request(2, 'thread/start', ephemeral=True, model=model, cwd=cwd,
                             approvalPolicy='never', sandbox='read-only', environments=[],
                             baseInstructions=instructions, config={'project_doc_max_bytes': 0})
            thread_id = thread['thread']['id']
            turn = request(3, 'turn/start', threadId=thread_id, input=inputs, effort='low', outputSchema=schema)
            turn_id = turn['turn']['id']
            reply = None
            while True:
                msg = receive()
                params = msg.get('params', {})
                if params.get('threadId') != thread_id:
                    continue
                item = params.get('item', {})
                if msg.get('method') == 'item/completed' and params.get('turnId') == turn_id:
                    if item.get('type') == 'agentMessage':
                        reply = item['text']
                if msg.get('method') == 'turn/completed' and params['turn']['id'] == turn_id:
                    if params['turn']['status'] != 'completed' or not reply:
                        raise RuntimeError(str(params['turn'].get('error') or 'Empty app-server reply')[:500])
                    return json.loads(reply)
        finally:
            proc.terminate()
            try:
                proc.wait(timeout=1)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
            reader.join(timeout=1)
            proc.stdin.close()
            proc.stdout.close()


class AppServerPlanner:
    name = 'codex-app-server'
    conversational = True

    def __init__(self, model=None):
        self.model = model

    def next(self, request, cancelled, deadline):
        observation = request['observation'].copy()
        jpeg = observation.pop('jpeg_base64')
        tools = request['tools']
        data = dict(prompt=request['prompt'], recent=request.get('recent', []), observation=observation, history=request['history'][-8:],
                    remaining_s=request['remaining_s'], turns_remaining=request['turns_remaining'],
                    actions={t['name']: t['description'] for t in tools})
        inputs = [dict(type='text', text=json.dumps(data)),
                  dict(type='image', url='data:image/jpeg;base64,'+jpeg)]
        result = infer(inputs, decision_schema(tools), INSTRUCTIONS + '''
Return the single next action as JSON. The recent tasks are conversational context only.
Resolve references such as "the other one" from that context. Do not repeat prior instructions.
For questions answer via finish, using only what you actually know or can observe. Never invoke external tools. Use measured action feedback
for movements that are invisible to the head camera. For open-ended follow, continue tracking
until interrupted or lost. If tracking is lost, end with failed and explain why.''',
                       self.model, cancelled, min(deadline, time.monotonic()+50))
        return result['action']
