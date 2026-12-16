"""Generate a reproducible synthetic human-motion retargeting clip; no camera or robot access."""
import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

from .model import GorinoModel
from .retarget import Retargeter


def pose(angle=0):
    p = {}
    for side, sign in [('left', 1), ('right', -1)]:
        shoulder = np.array([0., sign * .2, 1.4])
        hip = np.array([0., sign * .15, 1.])
        arm = np.array([0., .3 * sign * np.sin(angle if side == 'left' else 0),
                         -.3 * np.cos(angle if side == 'left' else 0)])
        for name, point in [('shoulder', shoulder), ('elbow', shoulder + arm), ('wrist', shoulder + 2 * arm),
                            ('hip', hip), ('knee', hip + [0, 0, -.4]), ('ankle', hip + [0, 0, -.8])]:
            p[f'{side}_{name}'] = list(point) + [1.]
    return p


def make(model, output):
    robot = GorinoModel(model)
    r = Retargeter(robot)
    out = Path(output)
    out.mkdir(parents=True, exist_ok=False)
    frames, rows = [], []
    for i in range(75):
        result = r.update(pose(1.3 * np.sin(np.pi * i / 74) ** 2), i / 30)
        rows.append(dict(t=i / 30, **result))
        if i % 3 == 0:
            image = Image.fromarray(robot.render(width=480, height=480))
            ImageDraw.Draw(image).text((12, 12), 'GORINO / SYNTHETIC MOTION / KINEMATIC PREVIEW', fill='white')
            frames.append(image)
    frames[0].save(out / 'mimic.gif', save_all=True, append_images=frames[1:], duration=100, loop=0)
    (out / 'frames.jsonl').write_text(''.join(json.dumps(row) + '\n' for row in rows))
    receipt = dict(source='synthetic_landmarks', frames=len(rows), accepted=sum(x['valid'] for x in rows),
                   joint_names=robot.names, maximum_joint_delta_rad=float(np.max(np.abs(np.diff([x['q_rad'] for x in rows], axis=0)))),
                   balanced=False, physical_motion=False, camera_tested=False)
    (out / 'receipt.json').write_text(json.dumps(receipt, indent=2))
    print(json.dumps(receipt))


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--model', required=True)
    p.add_argument('--out', required=True)
    args = p.parse_args()
    make(args.model, args.out)
