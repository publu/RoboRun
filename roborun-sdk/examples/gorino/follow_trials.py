"""Isolated, repeatable RGB-D distractor trials on the resident MuJoCo controller."""
import argparse
import json
import time
from pathlib import Path

import numpy as np

from .pedestrian import pedestrian, passerby
from .runtime import Runtime

CASES = ('control', 'cross', 'pair', 'swap', 'blocked', 'return', 'lookalike', 'selected')


def scene(case, variant):
    sign = -1 if variant % 2 == 0 else 1
    color = ((.15,.88,.30), (.95,.12,.32), (.87,.7,.12), (.52,.16,.88))[variant % 4]

    def render(view, t):
        if case == 'swap' and t >= 2:
            passerby(view,t,sign*.12*(t-2),0,color)
            return
        hidden = (case == 'pair' and t >= 3.4) or (case == 'return' and 2 <= t < 2.9)
        if not hidden:
            pedestrian(view,t)
        if case == 'cross' and t >= 2:
            passerby(view,t,sign*(.85-.2*(t-2)),0,color)
        if case == 'pair' and t >= 2:
            passerby(view,t,sign*(.32+.06*max(t-3.4,0)),0,color)
        if case == 'blocked':
            passerby(view,t,sign*np.clip((4.-t)*.35,-.65,.65),-.38,color)
        if case == 'lookalike' and t >= 2:
            passerby(view,t,sign*.66,0,None)
        if case == 'selected':
            passerby(view,t,sign*.61,0,color)
    return render


def trial(assets, checkpoint, out, case, variant):
    folder = Path(out)/f'{case}-{variant}'
    folder.mkdir(parents=True,exist_ok=False)
    r = Runtime(assets,checkpoint,record=True,seed=variant,visual_fixture=scene(case,variant))
    try:
        while r.snapshot['t'] < .8:
            if r.failure:
                raise RuntimeError(r.failure)
            time.sleep(.01)
        obs = r.observe()
        visible = obs['follow_candidates']
        args = dict(duration_s=7.,standoff_m=.70,observation_id=obs['observation_id'])
        action = 'follow'
        if case in ('selected','blocked'):
            action = 'follow_selected'
            args['candidate_id'] = min(visible,key=lambda c:abs(c['normalized_center_x']-.46))['candidate_id']
        result = r.perform(action,args)
        stop = r.perform('halt',{})
        state = result.pop('state')
        row = dict(case=case,variant=variant,start=obs['simulation_time_s'],end=state['t'],
                   initial_candidates=visible,final_xy=state['xyz'][:2],heading_rad=state['heading_rad'],
                   stop=stop,**result)
        # Ground truth is consulted here only, after the action, for scoring.
        rows = [s for s in r.physics.history if s.get('follow',{}).get('lock')=='tracking']
        errors = []
        for sample in rows:
            t = sample['t']
            center = np.array([1.18+.042*t,.24*np.sin(.34*t)])
            errors.append(float(np.linalg.norm(center-sample['follow']['target_xy_m'])))
        row['peak_error_to_center_m'] = max(errors,default=None)
        expected_loss = case in ('swap','pair','lookalike')
        cutoff = 3.4 if case == 'pair' else 2.
        row['passed'] = bool(stop['confirmed'] and result['settled'] and errors and max(errors)<.30
                             and all(not s['fallen'] and not s['nonfoot_contacts'] for s in r.physics.history)
                             and ((expected_loss and result['status']=='failed' and result['lost']
                                   and cutoff-.1 <= rows[-1]['t'] <= cutoff+.12)
                                  or (not expected_loss and result['status']=='done'
                                      and result['tracking_samples'] >= 40 and row['final_xy'][0] > .25
                                      and (case not in ('blocked','return') or result['reacquisitions'] >= 1))))
        return row
    finally:
        r.close()
        r.save(folder)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--assets',required=True)
    p.add_argument('--checkpoint')
    p.add_argument('--out',required=True)
    p.add_argument('--case',choices=CASES,required=True)
    p.add_argument('--variant',type=int,choices=range(4),default=0)
    args = p.parse_args()
    row = trial(**vars(args))
    path = Path(args.out)/f'{args.case}-{args.variant}'/'result.json'
    path.write_text(json.dumps(row,indent=2,allow_nan=False)+'\n')
    print(json.dumps(row))
    return 0 if row['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
