"""Use the signed-in Codex app server as an image-to-JSON planner over private stdio."""
import base64
import io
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


class ClothingCheck:
    """Asynchronous visual veto. The local tracker alone owns the brake."""
    def __init__(self, before, after, model):
        self.cancelled = threading.Event()
        self.finished = threading.Event()
        self.confirmed = False
        self.deadline = time.monotonic()+15
        threading.Thread(target=self._check, args=(before, after, model),
                         name='gorino-clothing-check', daemon=True).start()

    def _check(self, before, after, model):
        from PIL import Image
        try:
            inputs = [dict(type='text', text='Compare the two masked fabric patches, original then current.')]
            for patch in (before, after):
                stream = io.BytesIO()
                image = Image.fromarray(patch)
                image.resize((image.width*5, image.height*5)).save(stream, format='PNG')
                encoded = base64.b64encode(stream.getvalue()).decode()
                inputs.append(dict(type='image',url='data:image/png;base64,'+encoded))
            result = infer(inputs, object_schema(consistent=dict(type='boolean')),
                           'Compare only the visible clothing color and material. Ignore black background, '
                           'lighting, pose and scale changes. Return false for a mismatch or unclear evidence. '
                           'Do not infer identity or use tools.', model, self.cancelled, self.deadline)
            self.confirmed = result.get('consistent') is True
        except Exception:
            self.confirmed = False
        finally:
            self.finished.set()

    def cancel(self):
        self.cancelled.set()

    def done(self):
        return self.finished.is_set() or time.monotonic() >= self.deadline

    def result(self):
        return self.confirmed and not self.cancelled.is_set() and time.monotonic() < self.deadline


class AppServerPlanner:
    name = 'codex-app-server'
    conversational = True

    def __init__(self, model=None):
        self.model = model

    def verify_clothing(self, before, after):
        return ClothingCheck(before, after, self.model)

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
until interrupted or lost. If tracking is lost, end with failed and explain why.
For multiple visible walkers choose follow_selected using the candidate_id from the current observation.
Match the requested clothing or screen position. Never pick arbitrarily. If the request is ambiguous,
ask which one via finish without moving. Report a lost lock honestly and never restart on a replacement.''',
                       self.model, cancelled, min(deadline, time.monotonic()+50))
        return result['action']
