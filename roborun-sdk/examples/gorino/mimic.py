"""Track a single person from a webcam/video/Visio source and preview M3.2 joint motion.

Run from examples/: python -m gorino.mimic --help. No robot or hosted API is contacted.
"""
import argparse
import json
from pathlib import Path
import time

import numpy as np

from .model import GorinoModel
from .retarget import LANDMARKS, Retargeter


def frames(source, seconds):
    """RGB and monotonic capture timestamp; Visio retains its actual capture clock."""
    import cv2
    end = time.monotonic() + seconds
    if source.startswith(('visio:', 'mcap:')):
        from roborun_sdk.visio_camera import VisioCamera
        kind, address = source.split(':', 1)
        camera = VisioCamera(**({'port': address} if kind == 'visio' else {'mcap': address}))
        try:
            camera.open()
            while time.monotonic() < end:
                frame = camera.read()
                if frame is None:
                    time.sleep(.005)
                    continue
                if 0 <= time.monotonic() - frame['acquired_at_s'] <= .25:
                    yield frame['rgb'], frame['acquired_at_s']
        finally:
            camera.close()
    else:
        live = source.startswith('camera:')
        camera = cv2.VideoCapture(int(source[7:]) if live else source)
        try:
            if not camera.isOpened():
                raise RuntimeError(f'Cannot open {source}')
            fps = camera.get(cv2.CAP_PROP_FPS)
            if not live and (not np.isfinite(fps) or fps <= 0):
                raise ValueError('Recorded video must provide a valid frame rate')
            index = 0
            while time.monotonic() < end:
                ok, bgr = camera.read()
                if not ok:
                    break
                timestamp = time.monotonic() if live else index / fps
                if not live and timestamp >= seconds:
                    break
                yield cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), timestamp
                index += 1
        finally:
            camera.release()


def run(args):
    import mediapipe as mp
    from mediapipe.tasks import python
    from mediapipe.tasks.python import vision
    from PIL import Image
    robot = GorinoModel(args.model)
    retarget = Retargeter(robot)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=False)
    header = dict(schema='roborun.gorino-preview/1', joint_names=robot.names,
                  source=args.source, task=args.task, measured_robot=False, balanced=False,
                  note='Human-view retargeting preview; not robot demonstration data')
    (out / 'manifest.json').write_text(json.dumps(header, indent=2))
    opts = vision.PoseLandmarkerOptions(base_options=python.BaseOptions(model_asset_path=args.pose_model),
                                        running_mode=vision.RunningMode.VIDEO, num_poses=2)
    last_ms, valid, count = -1, 0, 0
    with vision.PoseLandmarker.create_from_options(opts) as detector, (out / 'frames.jsonl').open('w') as log:
        for rgb, timestamp in frames(args.source, args.seconds):
            ms = max(last_ms + 1, int(timestamp * 1000)); last_ms = ms
            result = detector.detect_for_video(mp.Image(image_format=mp.ImageFormat.SRGB, data=np.ascontiguousarray(rgb)), ms)
            landmarks = {}
            if len(result.pose_world_landmarks) == 1:
                points = result.pose_world_landmarks[0]
                landmarks = {n: [points[i].x, points[i].y, points[i].z,
                                 min(points[i].visibility, points[i].presence)] for n, i in LANDMARKS.items()}
            row = retarget.update(landmarks, timestamp)
            row.update(t=timestamp, landmarks=landmarks, people=len(result.pose_world_landmarks))
            log.write(json.dumps(row, allow_nan=False) + '\n'); log.flush()
            if row['valid']:
                valid += 1
            if count % 3 == 0:
                Image.fromarray(robot.render()).save(out / 'latest.png')
            count += 1
    print(json.dumps(dict(frames=count, accepted=valid, output=str(out), physical_motion=False)))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', required=True, help='Published M3.2 robot.xml')
    parser.add_argument('--pose-model', required=True, help='MediaPipe Pose Landmarker .task asset')
    parser.add_argument('--source', default='camera:0', help='camera:0, video path, visio:PORT or mcap:PATH')
    parser.add_argument('--out', required=True, help='A new output directory')
    parser.add_argument('--task', default='mimic the person')
    parser.add_argument('--seconds', type=float, default=30)
    args = parser.parse_args()
    if not 0 < args.seconds <= 600:
        parser.error('--seconds must be between 0 and 600')
    run(args)
