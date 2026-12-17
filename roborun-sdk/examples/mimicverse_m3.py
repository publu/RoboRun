"""MimicVerse M3 humanoid as a Roborun body, running on the robot itself.

Walking and postures are MimicVerse's own: this body drives their locomotion controller (m3 runtime, `--task
locomotion`, keyboard input) through a FIFO that the controller reads as its keyboard (UP/DOWN = forward speed in
0.1 m/s steps, LEFT/RIGHT = turn rate in 0.1 rad/s steps, x = zero, g = gorilla, v = stand/walk). Start the controller
with its stdin on that FIFO, e.g.  mkfifo ~/loco.keys; script -qfec "<their main.py command>" ~/loco.out < ~/loco.keys

Posture prompts are run here instead of planned: "get up", "gorilla" / "sit down" / "crouch", "stand" (see POSTURES).
"get up" runs M3_GETUP_CMD (your get-up / bring-up command; it must leave the controller running in gorilla).

    install:  cp mimicverse_m3.yaml ~/.config/roborun/bodies/
    run:      roborun up --profile mimicverse_m3 --body /path/to/mimicverse_m3.py:M3Body

Settings (environment): M3_KEYS_FIFO, M3_LOCO_OUT (the controller's console log), M3_CAMERA (default /dev/video11),
M3_GETUP_CMD, M3_JPEG_Q (default 50).
"""
from __future__ import annotations
import math, os, queue, re, subprocess, threading, time
from roborun_sdk.body import BaseAdapter, HeadAdapter
from roborun_sdk.body.jobs import BodyJobError

FIFO = os.path.expanduser(os.environ.get('M3_KEYS_FIFO', '~/loco.keys'))
CAMERA = os.environ.get('M3_CAMERA', '/dev/video11')
CAM_W, CAM_H = 640, 360
UP, DOWN, RIGHT, LEFT = '\x1b[A', '\x1b[B', '\x1b[C', '\x1b[D'
STEP_V, STEP_W = 0.1, 0.1
LOCO_OUT = os.path.expanduser(os.environ.get('M3_LOCO_OUT', '~/loco.out'))
GETUP_CMD = os.environ.get('M3_GETUP_CMD', '')
CONTROLLER = '[.]venv/bin/python -u src/main[.]py'
# Posture prompts handled on the robot by MimicVerse's own modes (the whole prompt must be one of these).
_P = r'^\s*(?:please\s+)?(?:the robot\s+|robot\s+)?(?P<what>%s)\s*(?:please)?[.!]*\s*$'
POSTURES = [
    ('getup', re.compile(_P % r'get\s+(?:back\s+)?up|get\s+off\s+the\s+(?:floor|ground)|recover', re.I)),
    ('stand', re.compile(_P % r'stand(?:\s+up)?(?:\s+straight)?|stand\s+mode|walk\s+mode|standing(?:\s+mode)?', re.I)),
    ('gorilla', re.compile(_P % r'(?:go\s+(?:to|into)\s+)?gorilla(?:\s+mode)?|sit(?:\s+down)?|crouch(?:\s+down)?|squat(?:\s+down)?|get\s+down|go\s+down', re.I)),
]


def _controller_running():
    return subprocess.run(['pgrep', '-f', CONTROLLER], stdout=subprocess.DEVNULL).returncode == 0


def _loco_tail(pos):
    try:
        with open(LOCO_OUT, 'rb') as f:
            f.seek(pos); return f.read().decode(errors='replace'), f.tell()
    except OSError:
        return '', pos


def _loco_size():
    try: return os.path.getsize(LOCO_OUT)
    except OSError: return 0


class Keys:
    """Writes keys to the controller FIFO from a background thread; never blocks the caller."""
    def __init__(self):
        self.q = queue.Queue()
        threading.Thread(target=self._run, daemon=True).start()
    def send(self, s):
        if s: self.q.put(s)
    def _run(self):
        while True:
            s = self.q.get()
            try:
                fd = os.open(FIFO, os.O_WRONLY | os.O_NONBLOCK)   # ENXIO when the controller is not running
                try: os.write(fd, s.encode())
                finally: os.close(fd)
            except OSError:
                pass


class M3Base(BaseAdapter):
    kind = 'legged'
    def policy_ready(self):
        return _controller_running() and os.path.exists(FIFO)
    def __init__(self, keys, limits, deadman_s=0.4):
        self.k, self.limits, self.deadman_s = keys, limits, deadman_s
        self.lock = threading.Lock()
        self.nv = self.nw = 0
        self.x = self.y = self.yaw = 0.; self.at = time.monotonic(); self.sent = 0.
        self.mode = None
        self.k.send('x')
        threading.Thread(target=self._watch, daemon=True).start()
    def _advance(self):
        now = time.monotonic(); dt, self.at = now - self.at, now
        v, w = self.nv * STEP_V, self.nw * STEP_W
        self.yaw += w * dt; self.x += v * math.cos(self.yaw) * dt; self.y += v * math.sin(self.yaw) * dt
    def _set(self, nv, nw):
        out = ''
        if nv == 0 and nw == 0:
            if self.nv or self.nw: out = 'x'
        else:
            out += (UP if nv > self.nv else DOWN) * abs(nv - self.nv)
            out += (LEFT if nw > self.nw else RIGHT) * abs(nw - self.nw)
        if out: self.k.send(out)
        self.nv, self.nw = nv, nw
    def command(self, vx, vy, vyaw):
        lo_v, hi_v = self.limits['vx_m_s']; lo_w, hi_w = self.limits['vyaw_rad_s']
        vx = min(hi_v, max(lo_v, float(vx))); vyaw = min(hi_w, max(lo_w, float(vyaw)))
        with self.lock:
            self._advance(); self.sent = time.monotonic()
            self._set(int(round(vx / STEP_V)), int(round(vyaw / STEP_W)))
    def stop(self):
        with self.lock:
            self._advance(); self.k.send('x'); self.nv = self.nw = 0
    def _watch(self):
        while True:
            time.sleep(0.1)
            with self.lock:
                if (self.nv or self.nw) and time.monotonic() - self.sent > self.deadman_s:
                    self._advance(); self.k.send('x'); self.nv = self.nw = 0
    # ---- posture prompts (MimicVerse modes), called by the local API before any hosted move
    def prompt_action(self, prompt, stop):
        if stop.is_set():
            raise BodyJobError('stopped', 'Stopped before the posture command')
        for name, rx in POSTURES:
            if rx.match(prompt or ''):
                return getattr(self, '_' + name)(stop)
        return None
    def supports_prompt(self, prompt):
        """Offline routing only: no controller I/O or motion."""
        return any(rx.fullmatch(prompt or '') for _, rx in POSTURES)
    def _bringup(self, stop):
        """Lying -> MimicVerse's controller running in gorilla, by M3_GETUP_CMD."""
        if not GETUP_CMD:
            raise RuntimeError('No get-up command: set M3_GETUP_CMD (it must leave the controller running in gorilla)')
        p = subprocess.Popen(['/bin/sh', '-c', GETUP_CMD], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        end = time.monotonic() + 150
        while p.poll() is None:
            if stop.is_set() or time.monotonic() > end:
                p.terminate()
                if stop.is_set():
                    raise BodyJobError('stopped', 'Get-up stopped')
                raise RuntimeError('Get-up took too long')
            time.sleep(0.5)
        if p.returncode != 0 or not _controller_running():
            raise RuntimeError(f'Get-up did not leave the controller running (exit {p.returncode})')
        self.mode = 'gorilla'
    def _mode_key(self, key, mode, stop, wait_s):
        if stop.is_set():
            raise BodyJobError('stopped', 'Stopped before switching posture')
        pos = _loco_size()
        self.mode = None
        try:
            self.k.send('x' + key)
            end, out = time.monotonic() + wait_s, ''
            while time.monotonic() < end:
                if stop.wait(0.1):
                    raise BodyJobError('stopped', 'Stopped while switching posture')
                more, pos = _loco_tail(pos); out += more
                if 'Torque disabled' in out or 'Traceback' in out or not _controller_running():
                    raise RuntimeError(f'MimicVerse controller failed switching to {mode}: see {LOCO_OUT}')
                if f'Locomotion: {mode}' in out and 'ready' in out.split(f'Locomotion: {mode}')[-1]:
                    if stop.is_set():
                        raise BodyJobError('stopped', 'Stopped while switching posture')
                    self.mode = mode
                    return
            raise RuntimeError(f'No controller confirmation of {mode} within {wait_s}s: see {LOCO_OUT}')
        finally:
            self.k.send('x')
    def _getup(self, stop):
        if _controller_running():
            return 'Already up (MimicVerse controller running in ' + (self.mode or 'its current mode') + ')'
        self._bringup(stop)
        return 'Got up into gorilla mode'
    def _gorilla(self, stop):
        if not _controller_running():
            self._bringup(stop); return 'Got up into gorilla mode'
        if self.mode == 'gorilla':
            return 'Already in gorilla mode'
        self._mode_key('g', 'gorilla', stop, 20)
        return 'Gorilla mode'
    def _stand(self, stop):
        if not _controller_running():
            self._bringup(stop)
        if self.mode == 'walk':
            return 'Already standing'
        self._mode_key('v', 'walk', stop, 25)
        return 'Standing (walk mode)'

    def state(self):
        with self.lock:
            self._advance()
            return dict(x=self.x, y=self.y, yaw=self.yaw, vx=self.nv * STEP_V, vy=0., vyaw=self.nw * STEP_W,
                        commanded=dict(vx=self.nv * STEP_V, vy=0., vyaw=self.nw * STEP_W), t=time.time(), estimated=True)


class Camera:
    """Keeps the latest JPEG of the head camera (NV12 from V4L2 via v4l2-ctl), restarting the stream as needed."""
    def __init__(self):
        self.jpeg, self.at, self.lock = None, 0., threading.Lock()
        threading.Thread(target=self._run, daemon=True).start()
    def _run(self):
        import cv2, numpy as np
        n = CAM_W * CAM_H * 3 // 2
        q = int(os.environ.get('M3_JPEG_Q', '50'))
        while True:
            p = subprocess.Popen(['v4l2-ctl', '-d', CAMERA, f'--set-fmt-video=width={CAM_W},height={CAM_H},pixelformat=NV12',
                                  '--stream-mmap', '--stream-count=0', '--stream-to=-'],
                                 stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
            try:
                k = 0
                while True:
                    f = p.stdout.read(n)
                    if len(f) < n: break
                    k += 1
                    if k % 3: continue                      # ~8 fps from a 25 fps sensor: enough to plan and to watch
                    img = cv2.cvtColor(np.frombuffer(f, np.uint8).reshape(CAM_H * 3 // 2, CAM_W), cv2.COLOR_YUV2BGR_NV12)
                    ok, j = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, q])
                    if ok:
                        with self.lock: self.jpeg, self.at = j.tobytes(), time.monotonic()
            except Exception:
                pass
            finally:
                p.kill()
            time.sleep(1)
    def get(self):
        with self.lock:
            return self.jpeg if time.monotonic() - self.at <= 0.5 else None


class M3Head(HeadAdapter):
    dof = 0
    def __init__(self, camera, cam): self.camera, self.cam = camera, cam
    def command(self, pitch, yaw): pass
    def state(self): return dict(pitch=float(self.camera.get('pitch_rad', 0.)), yaw=0.)
    def frame(self):
        for _ in range(30):
            j = self.cam.get()
            if j: return dict(jpeg=j)
            time.sleep(0.1)
        raise RuntimeError('no camera frame')


class M3Body:
    profile = 'mimicverse_m3'
    def __init__(self, profile, vlm_model=None, vlm_base_url=None, vlm_key_file=None):
        self.keys = Keys()
        self.base = M3Base(self.keys, profile['robot']['limits'], profile.get('motion', {}).get('deadman_s', 0.4))
        self.head = M3Head(profile['camera'], Camera())
        if vlm_model:
            self.base.autonomy_config = dict(model=vlm_model)
            if vlm_base_url: self.base.autonomy_config['base_url'] = vlm_base_url
            if vlm_key_file: self.base.autonomy_config['key_file'] = vlm_key_file
    def close(self):
        self.base.stop()
