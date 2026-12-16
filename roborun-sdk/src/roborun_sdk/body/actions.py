"""Bounded VLM actions over a body's existing resident locomotion adapters."""
import math
import time

from .autonomy import function


class AdapterActions:
    def __init__(self, base, head, profile):
        self.base, self.head, self.profile = base, head, profile
        limits = profile['robot']['limits']
        def bounds(key):
            low, high = limits[key]
            return dict(type='number', minimum=low, maximum=high)
        self.tools = [function('drive', 'Run the existing locomotion policy at a bounded twist, then stop and re-observe.',
                               dict(forward_m_s=bounds('vx_m_s'), lateral_m_s=bounds('vy_m_s'),
                                    yaw_rad_s=bounds('vyaw_rad_s'), duration_s=dict(type='number',minimum=.02,maximum=2)))]
        if head.dof:
            self.tools.append(function('look_direction','Move the head, then inspect the new view.',
                                        dict(pitch_rad=bounds('head_pitch_rad'),yaw_rad=bounds('head_yaw_rad'))))
        if callable(getattr(base,'supports_prompt',None)):
            self.tools.append(function('posture','Run a supported existing posture policy; do not repeat after a failure.',
                                        dict(prompt=dict(type='string',enum=['stand','gorilla','get up']))))

    def observe(self):
        frame = self.head.frame()
        state = dict(base=self.base.state(),head=self.head.state())
        return dict(jpeg=frame['jpeg'],acquired_at_s=time.monotonic(),state=state,
                    measured_in_simulation=False,physical_hardware=True,
                    camera='head',depth_available=self.head.depth() is not None)

    def _halt(self):
        self.base.stop()
        if self.head.dof:
            state = self.head.state()
            self.head.command(state['pitch'], state.get('yaw', 0))
        deadline = time.monotonic()+2
        while time.monotonic()<deadline:
            s = self.base.state()
            values = [float(s.get(k,0)) for k in ('vx','vy','vyaw')]
            if (all(k in s for k in ('vx','vy','vyaw')) and not s.get('estimated')
                    and all(math.isfinite(v) for v in values) and max(map(abs,values))<.01):
                return dict(confirmed=True,state='stopped')
            time.sleep(.02)
        return dict(confirmed=False,state='unknown' if s.get('estimated') else 'stopping')

    def perform(self,name,arguments,cancelled):
        if name=='halt':
            if arguments: raise ValueError('halt takes no arguments')
            return self._halt()
        if cancelled.is_set(): return dict(status='stopped')
        spec = next((t['parameters'] for t in self.tools if t['name']==name),None)
        if spec is None or set(arguments)!=set(spec['required']): raise ValueError('Invalid body action')
        for key,value in arguments.items():
            rule=spec['properties'][key]
            if rule['type']=='number':
                if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value):
                    raise ValueError(key+' must be finite')
                if not rule['minimum']<=value<=rule['maximum']: raise ValueError(key+' exceeds body limits')
            elif value not in rule['enum']: raise ValueError('Unsupported posture')
        try:
            if name=='drive':
                ready = getattr(self.base, 'policy_ready', None)
                if ready is not None and not ready():
                    raise RuntimeError('The resident locomotion policy is not running')
                end = time.monotonic()+arguments['duration_s']
                while time.monotonic()<end and not cancelled.is_set():
                    self.base.command(arguments['forward_m_s'],arguments['lateral_m_s'],arguments['yaw_rad_s'])
                    cancelled.wait(.02)
            elif name=='look_direction':
                self.head.command(arguments['pitch_rad'],arguments['yaw_rad'])
                cancelled.wait(.8)
            elif name=='posture':
                if not self.base.supports_prompt(arguments['prompt']): raise ValueError('Posture is not implemented')
                self.base.prompt_action(arguments['prompt'],cancelled)
        finally:
            self.base.stop()
        return dict(status='stopped' if cancelled.is_set() else 'done',feedback=self.base.state())
