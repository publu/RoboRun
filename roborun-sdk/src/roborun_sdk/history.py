"""Local history and telemetry reader: query prompts, motor heating, joint/tool positioning, and camera recordings
directly from this robot's local files (outside of sqlite) for app.roborun.app/history, roborun view, and Robot().

Reads from <runtime>/log/:
- tasks/<id>.json                                  task & policy records (prompt, status, provider/model, telemetry summary)
- video-motion/<id>/recording-*/recording.json     camera recording metadata
- video-motion/<id>/recording-*/telemetry.json     per-run heating & positioning time series (roborun-telemetry/1)
- video-motion/<id>/recording-*/joints.npz         fallback binary joint/temperature log (for older recordings)
- video-motion/<id>/recording-*/frames.jsonl + <cam>.mjpg  camera frames by index
- policy/<id>/telemetry.json, summary.json         policy telemetry & local RTT summary (when recording is off or policy run)
- telemetry/*.jsonl                                continuous hourly robot telemetry (heating, joints, speeds, events)

Standard library at import; numpy is imported lazily only when reading an older joints.npz without telemetry.json.
"""
from __future__ import annotations

import datetime
import gzip
import json
import math
import re
import time
from pathlib import Path

SAFE_ID = re.compile(r'^[A-Za-z0-9_-]{1,80}$')
SAFE_CAM = re.compile(r'^[a-z0-9_]{1,32}$')
REC_DIR_RE = re.compile(r'^recording-([A-Za-z0-9_-]+)-(\d+)$')


def active_runtime(runtime=None) -> Path:
    if runtime is not None:
        return Path(runtime)
    from . import robot
    from .policy.record import robot_runtime
    cfg = None
    try:
        raw = json.loads(robot.CONFIG.read_text())
        if isinstance(raw, dict):
            cfg = raw
    except (OSError, ValueError):
        pass
    return robot_runtime(cfg)


def _read_json(path: Path):
    try:
        data = json.loads(path.read_text())
        return data if isinstance(data, dict) else None
    except (OSError, ValueError):
        return None


def _recording_dirs_index(root: Path) -> dict[str, list[Path]]:
    """Map task_id -> [recording dirs, sorted by index] across video-motion/<clip_id>/recording-<task_id>-NN.
    Handles both policy runs (clip_id == task_id) and Roborun runtime tasks (clip_id != task_id)."""
    vm = root / 'log' / 'video-motion'
    out: dict[str, list[Path]] = {}
    if not vm.is_dir():
        return out
    try:
        for clip in vm.iterdir():
            if not clip.is_dir() or clip.name in ('sessions', '__pycache__') or clip.name.startswith('.'):
                continue
            try:
                for child in clip.iterdir():
                    if not child.is_dir():
                        continue
                    m = REC_DIR_RE.fullmatch(child.name)
                    if m:
                        out.setdefault(m.group(1), []).append(child)
            except OSError:
                continue
    except OSError:
        return out
    for tid in out:
        out[tid].sort(key=lambda p: p.name)
    return out


def _pick_recording_dir(dirs: list[Path]) -> Path | None:
    if not dirs:
        return None
    if len(dirs) == 1:
        return dirs[0]
    # Prefer the recording with the most camera frames (e.g. a task with a 100-frame attempt and a 1-frame retry)
    best, best_n = dirs[-1], -1
    for d in dirs:
        meta = _read_json(d / 'recording.json') or {}
        frames = meta.get('frames') if isinstance(meta.get('frames'), dict) else {}
        total = sum(int(v) for v in frames.values() if isinstance(v, (int, float)) and v > 0)
        if total >= best_n:
            best, best_n = d, total
    return best


def _find_recording_dir(root: Path, task_id: str, index: dict[str, list[Path]] | None = None) -> Path | None:
    if not SAFE_ID.fullmatch(task_id):
        return None
    if index is not None:
        return _pick_recording_dir(index.get(task_id) or [])
    # Fast path: policy runs put recording-<id>-01 directly under video-motion/<id>/
    vm = root / 'log' / 'video-motion' / task_id
    if vm.is_dir():
        dirs = sorted((p for p in vm.iterdir() if p.is_dir() and p.name.startswith('recording-')),
                      key=lambda p: p.name)
        if dirs:
            return _pick_recording_dir(dirs)
    # Full scan: ordinary Roborun runtime tasks store recording-<task_id>-NN under video-motion/<clip_id>/
    return _pick_recording_dir(_recording_dirs_index(root).get(task_id) or [])


def _recording_info(rec_dir: Path | None, task_id: str) -> dict:
    if rec_dir is None:
        return dict(available=False, cameras={}, total_frames=0, hz=10.0)
    meta = _read_json(rec_dir / 'recording.json') or {}
    raw_frames = meta.get('frames') if isinstance(meta.get('frames'), dict) else {}
    cams = {str(k): int(v) for k, v in raw_frames.items() if SAFE_CAM.fullmatch(str(k)) and isinstance(v, (int, float)) and v > 0}
    if not cams and (rec_dir / 'frames.jsonl').is_file():
        counts: dict[str, int] = {}
        try:
            for line in (rec_dir / 'frames.jsonl').read_text().splitlines():
                if not line.strip():
                    continue
                row = json.loads(line)
                c = str(row.get('cam') or '')
                if SAFE_CAM.fullmatch(c):
                    counts[c] = counts.get(c, 0) + 1
        except (OSError, ValueError):
            pass
        cams = counts
    hz = float(((meta.get('config') or {}).get('hz')) or 10.0)
    total = sum(cams.values())
    return dict(
        available=bool(cams),
        state=meta.get('state'),
        hz=hz,
        cameras=cams,
        total_frames=total,
        bytes=meta.get('bytes'),
        capped=meta.get('capped'),
        frame_url=f'/v1/history/{task_id}/frames/{{camera}}/{{frame}}.jpg' if cams else None,
    )


def _frames_timeline(rec_dir: Path | None) -> dict[str, list[float]]:
    """{camera: [relative_seconds, ...]} from frames.jsonl so the browser can sync video frames with charts."""
    if rec_dir is None:
        return {}
    path = rec_dir / 'frames.jsonl'
    if not path.is_file():
        return {}
    raw: dict[str, list[float]] = {}
    t0 = None
    try:
        for line in path.read_text().splitlines():
            if not line.strip():
                continue
            row = json.loads(line)
            c = str(row.get('cam') or '')
            if not SAFE_CAM.fullmatch(c):
                continue
            t = row.get('acq') if isinstance(row.get('acq'), (int, float)) else row.get('t')
            if not isinstance(t, (int, float)) or not math.isfinite(t):
                continue
            if t0 is None or t < t0:
                t0 = float(t)
            raw.setdefault(c, []).append(float(t))
    except (OSError, ValueError):
        return {}
    if t0 is None:
        return {}
    return {c: [round(max(0.0, t - t0), 3) for t in ts] for c, ts in raw.items()}


def _telemetry_from_npz(rec_dir: Path, task_id: str, prompt: str, provider, model, status, stop_reason, frames) -> dict | None:
    """Synthesize roborun-telemetry/1 from joints.npz (supports both policy 30 Hz layout and runtime 57-col layout)."""
    npz_path = rec_dir / 'joints.npz'
    if not npz_path.is_file():
        return None
    try:
        import numpy as np
        with np.load(npz_path, allow_pickle=False) as data:
            rows = data['rows']
            cols = [str(c) for c in data['columns'].tolist()]
            arm_joints = data['arm_joints'].tolist() if 'arm_joints' in data else None
            arm_names = [str(a) for a in data['arm_names'].tolist()] if 'arm_names' in data else None
    except Exception:
        return None
    if rows.ndim != 2 or len(rows) == 0 or ('t' not in cols and 't_tap' not in cols):
        return None
    idx = {c: i for i, c in enumerate(cols)}
    t_idx = idx.get('t')
    tap_idx = idx.get('t_tap')
    sides = [s for s in ('left', 'right') if f'{s}_q1' in idx]
    if not sides:
        return None
    # Determine actual DOF per arm from arm_joints metadata or finite columns
    dof: dict[str, int] = {}
    temp_count: dict[str, int] = {}
    name_to_dof = dict(zip(arm_names, arm_joints)) if (arm_names and arm_joints and len(arm_names) == len(arm_joints)) else {}
    for side in sides:
        max_q = 0
        while f'{side}_q{max_q + 1}' in idx:
            max_q += 1
        if side in name_to_dof and 1 <= int(name_to_dof[side]) <= max_q:
            n = int(name_to_dof[side])
        else:
            n = max_q
            while n > 0 and not np.isfinite(rows[:, idx[f'{side}_q{n}']]).any():
                n -= 1
        dof[side] = n
        nt = 0
        while f'{side}_T{nt + 1}' in idx:
            nt += 1
        while nt > 0 and not np.isfinite(rows[:, idx[f'{side}_T{nt}']]).any():
            nt -= 1
        temp_count[side] = nt

    poses = []
    for r in rows:
        tv = float(r[t_idx]) if (t_idx is not None and math.isfinite(float(r[t_idx]))) else None
        if tv is None and tap_idx is not None and math.isfinite(float(r[tap_idx])):
            tv = float(r[tap_idx])
        if tv is None:
            continue
        measured = {}
        for side in sides:
            n = dof[side]
            if n <= 0:
                continue
            q = [float(r[idx[f'{side}_q{j}']]) for j in range(1, n + 1)]
            cmd = [float(r[idx[f'{side}_c{j}']]) for j in range(1, n + 1)] if f'{side}_c1' in idx else q
            temps = [float(r[idx[f'{side}_T{j}']]) for j in range(1, temp_count[side] + 1)] if temp_count[side] else []
            entry = dict(positions_rad=q, commanded_rad=cmd)
            if f'{side}_jaw' in idx:
                entry['gripper'] = float(r[idx[f'{side}_jaw']])
            if f'{side}_jaw_cmd' in idx:
                entry['commanded_gripper'] = float(r[idx[f'{side}_jaw_cmd']])
            if temps:
                entry['motor_temps_c'] = temps
            measured[side] = entry
        if measured:
            poses.append((tv, measured))
    if not poses:
        return None
    poses.sort(key=lambda item: item[0])
    from .policy.record import telemetry_payload
    arm_models = {s: 'yam' for s in sides if dof.get(s) == 6}
    return telemetry_payload(poses, [s for s in sides if dof.get(s, 0) > 0], arm_models=arm_models, prompt=prompt,
                             task_id=task_id, provider=provider, model=model, status=status, stop_reason=stop_reason,
                             frames=frames)


def _npz_heating_quick(rec_dir: Path | None) -> dict | None:
    """Fast peak motor °C check from joints.npz for list_history() on Roborun runtime tasks without telemetry.json."""
    if rec_dir is None:
        return None
    npz_path = rec_dir / 'joints.npz'
    if not npz_path.is_file():
        return None
    try:
        import numpy as np
        with np.load(npz_path, allow_pickle=False) as data:
            rows = data['rows']
            cols = [str(c) for c in data['columns'].tolist()]
        if rows.ndim != 2 or len(rows) == 0:
            return None
        t_cols = [i for i, c in enumerate(cols) if re.fullmatch(r'(?:left|right)_T\d+', c)]
        if not t_cols:
            return None
        vals = rows[:, t_cols]
        finite = vals[np.isfinite(vals)]
        if finite.size == 0:
            return None
        hi = round(float(finite.max()), 1)
        state = 'hot' if hi >= 85.0 else ('warning' if hi >= 70.0 else 'ok')
        return dict(max_temp_c=hi, state=state)
    except Exception:
        return None


def _provider_of(rec: dict) -> str:
    pol = rec.get('policy')
    if isinstance(pol, dict) and pol.get('provider'):
        return str(pol['provider'])
    model = str(rec.get('model') or '')
    if ':' in model:
        return model.split(':', 1)[0]
    return 'roborun'


def _summary_item(rec: dict, root: Path, rec_index: dict[str, list[Path]] | None = None) -> dict:
    tid = str(rec.get('id') or '')
    kind = 'policy' if rec.get('kind') == 'policy' else 'task'
    provider = _provider_of(rec)
    rec_dir = _find_recording_dir(root, tid, index=rec_index)
    recording = _recording_info(rec_dir, tid)
    telem = rec.get('telemetry') if isinstance(rec.get('telemetry'), dict) else None
    if telem is None and rec_dir is not None:
        meta = _read_json(rec_dir / 'recording.json') or {}
        if isinstance(meta.get('telemetry'), dict):
            telem = meta['telemetry']
    heating = (telem or {}).get('heating') if isinstance(telem, dict) else None
    if heating is None:
        heating = _npz_heating_quick(rec_dir)
    positioning = (telem or {}).get('positioning') if isinstance(telem, dict) else None
    travel_mm = None
    if isinstance(positioning, dict) and isinstance(positioning.get('arms'), dict):
        vals = [a.get('travel_mm') for a in positioning['arms'].values()
                if isinstance(a, dict) and isinstance(a.get('travel_mm'), (int, float))]
        if vals:
            travel_mm = round(sum(vals), 1)
    return dict(
        id=tid,
        kind=kind,
        prompt=rec.get('prompt') or '',
        provider=provider,
        model=rec.get('model'),
        status=rec.get('status') or 'unknown',
        stop_reason=rec.get('stop_reason'),
        created=rec.get('created') or rec.get('created_at'),
        ended=rec.get('ended'),
        elapsed_s=rec.get('elapsed_s'),
        arm=rec.get('arm'),
        message=rec.get('final') or rec.get('message') or rec.get('phase') or '',
        outcome=rec.get('outcome'),
        error=rec.get('error'),
        safety=rec.get('safety'),
        heating=dict(max_temp_c=(heating or {}).get('max_temp_c'), state=(heating or {}).get('state')) if heating else None,
        positioning=dict(arms=list((positioning or {}).get('arms', {}).keys()), travel_mm=travel_mm) if positioning else None,
        recording=dict(available=recording['available'], cameras=recording['cameras'], total_frames=recording['total_frames'],
                       hz=recording['hz']),
    )


def list_history(runtime=None, *, limit: int = 50, kind: str | None = None, provider: str | None = None,
                 q: str | None = None) -> dict:
    """List local tasks and policy runs (newest first) with prompt, heating, positioning, and recording summaries."""
    root = active_runtime(runtime)
    try:
        from .policy.record import close_orphans
        close_orphans(root)
    except Exception:
        pass
    tasks_dir = root / 'log' / 'tasks'
    items = []
    limit = max(1, min(int(limit), 500))
    needle = (q or '').strip().lower()
    want_kind = (kind or '').strip().lower()
    want_provider = (provider or '').strip().lower()
    rec_index = _recording_dirs_index(root)
    if tasks_dir.is_dir():
        paths = sorted(tasks_dir.glob('*.json'), key=lambda p: p.stat().st_mtime, reverse=True)
        for path in paths:
            rec = _read_json(path)
            if rec is None or not rec.get('id'):
                continue
            item = _summary_item(rec, root, rec_index=rec_index)
            if want_kind and want_kind != 'all' and item['kind'] != want_kind:
                continue
            if want_provider and want_provider != 'all' and item['provider'].lower() != want_provider:
                continue
            if needle:
                hay = f"{item['prompt']} {item['model'] or ''} {item['provider']} {item['id']} {item['status']}".lower()
                if needle not in hay:
                    continue
            items.append(item)
            if len(items) >= limit:
                break
    return dict(tasks=items, total=len(items), runtime=str(root), source='local')


def task_detail(task_id: str, runtime=None) -> dict | None:
    """Full reviewable bundle for one task/policy run: prompt, heating, positioning series, and camera recording index."""
    if not isinstance(task_id, str) or not SAFE_ID.fullmatch(task_id):
        return None
    root = active_runtime(runtime)
    rec = _read_json(root / 'log' / 'tasks' / f'{task_id}.json')
    rec_dir = _find_recording_dir(root, task_id)
    if rec is None and rec_dir is None:
        return None
    rec = rec or dict(id=task_id, kind='task', prompt='', status='done')
    item = _summary_item(rec, root)
    recording = _recording_info(rec_dir, task_id)
    recording['frames_t_s'] = _frames_timeline(rec_dir)

    telem = None
    if rec_dir is not None:
        telem = _read_json(rec_dir / 'telemetry.json')
    if telem is None:
        telem = _read_json(root / 'log' / 'policy' / task_id / 'telemetry.json')
    if telem is None and rec_dir is not None:
        telem = _telemetry_from_npz(rec_dir, task_id, item['prompt'], item['provider'], item['model'],
                                    item['status'], item['stop_reason'], recording['cameras'])

    policy_timing = None
    pol_summary = _read_json(root / 'log' / 'policy' / task_id / 'summary.json')
    if isinstance(pol_summary, dict):
        policy_timing = {k: pol_summary.get(k) for k in (
            'requests', 'chunks_pushed', 'chunks_accepted', 'discarded_late', 'provider_errors', 'rtt_ms', 'arms', 'seconds'
        ) if k in pol_summary}
        req_path = root / 'log' / 'policy' / task_id / 'requests.jsonl'
        if req_path.is_file():
            gws, provs = [], []
            try:
                for line in req_path.read_text().splitlines()[-500:]:
                    row = json.loads(line)
                    if isinstance(row.get('gateway_ms'), (int, float)):
                        gws.append(float(row['gateway_ms']))
                    if isinstance(row.get('provider_ms'), (int, float)):
                        provs.append(float(row['provider_ms']))
            except (OSError, ValueError):
                pass
            if gws:
                policy_timing['gateway_ms_avg'] = round(sum(gws) / len(gws), 1)
            if provs:
                policy_timing['provider_ms_avg'] = round(sum(provs) / len(provs), 1)

    return dict(task=item, telemetry=telem, recording=recording, policy_timing=policy_timing, source='local')


def recording_frame(task_id: str, camera: str, frame_index: int, runtime=None) -> bytes | None:
    """Raw JPEG bytes of frame `frame_index` for `camera` in `task_id`'s local recording, or None."""
    if not SAFE_ID.fullmatch(str(task_id)) or not SAFE_CAM.fullmatch(str(camera)) or int(frame_index) < 0:
        return None
    root = active_runtime(runtime)
    rec_dir = _find_recording_dir(root, task_id)
    if rec_dir is None:
        return None
    frames_path = rec_dir / 'frames.jsonl'
    mjpg_path = rec_dir / f'{camera}.mjpg'
    if not frames_path.is_file() or not mjpg_path.is_file():
        return None
    want = int(frame_index)
    seen = 0
    try:
        for line in frames_path.read_text().splitlines():
            if not line.strip():
                continue
            row = json.loads(line)
            if row.get('cam') != camera:
                continue
            k = row.get('k')
            match = (k == want) if isinstance(k, int) else (seen == want)
            seen += 1
            if match:
                jpg = row.get('jpg')
                if not isinstance(jpg, list) or len(jpg) != 2:
                    return None
                offset, length = int(jpg[0]), int(jpg[1])
                if offset < 0 or length <= 0:
                    return None
                with open(mjpg_path, 'rb') as f:
                    f.seek(offset)
                    data = f.read(length)
                return data if len(data) == length else None
    except (OSError, ValueError, TypeError):
        return None
    return None


def _parse_ts(value) -> float | None:
    if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value):
        return float(value)
    if isinstance(value, str) and value:
        try:
            return datetime.datetime.fromisoformat(value.replace('Z', '+00:00')).timestamp()
        except ValueError:
            return None
    return None


def _iter_telemetry_lines(path: Path):
    if path.suffix == '.gz':
        with gzip.open(path, 'rt', encoding='utf-8', errors='replace') as f:
            for line in f:
                yield line
    else:
        with open(path, 'r', encoding='utf-8', errors='replace') as f:
            for line in f:
                yield line


def _read_telemetry_files(files: list[Path], cutoff: float | None):
    samples, events = [], []
    for path in files:
        try:
            if cutoff is not None and path.stat().st_mtime < cutoff - 7200:
                continue
            for line in _iter_telemetry_lines(path):
                if not line.strip():
                    continue
                row = json.loads(line)
                if not isinstance(row, dict):
                    continue
                ts = _parse_ts(row.get('ts') or row.get('t') or row.get('wall_s') or row.get('at'))
                if cutoff is not None and ts is not None and ts < cutoff:
                    continue
                if row.get('event') and not isinstance(row.get('measured'), dict):
                    events.append(dict(t=ts, event=row.get('event'),
                                       detail=row.get('label') or row.get('message') or row.get('reason')))
                    continue
                # Runtime telemetry puts {left: true, right: true} in `arms` and actual dicts in `measured`
                arms_raw = row.get('measured') if isinstance(row.get('measured'), dict) else row.get('arms')
                if not isinstance(arms_raw, dict):
                    continue
                arms_out = {}
                for side, a in arms_raw.items():
                    if not isinstance(a, dict):
                        continue
                    temps = a.get('motor_temps_c') or a.get('temperatures_c') or a.get('temps_c')
                    temps_ok = [round(float(v), 1) for v in temps if isinstance(v, (int, float)) and math.isfinite(v)] if isinstance(temps, list) else []
                    q = a.get('positions_rad') or a.get('q_rad') or a.get('q')
                    q_ok = [round(float(v), 4) for v in q if isinstance(v, (int, float)) and math.isfinite(v)] if isinstance(q, list) else []
                    arms_out[side] = dict(
                        max_temp_c=max(temps_ok) if temps_ok else None,
                        temps_c=temps_ok or None,
                        q_rad=q_ok or None,
                        gripper=round(float(a['gripper']), 4) if isinstance(a.get('gripper'), (int, float)) and math.isfinite(a['gripper']) else None,
                        thermal=(a.get('thermal') or {}).get('state') if isinstance(a.get('thermal'), dict) else None,
                    )
                if arms_out:
                    samples.append(dict(t=ts, arms=arms_out))
        except (OSError, ValueError):
            continue
    return samples, events


def recent_telemetry(runtime=None, *, hours: float = 24.0, limit: int = 500) -> dict:
    """Continuous local robot telemetry (heating & positioning) from <runtime>/log/telemetry/*.jsonl[.gz] and
    <runtime>/log/telemetry-current/*.jsonl over the last `hours` (0 = newest recorded window), plus recent task runs."""
    root = active_runtime(runtime)
    hours_f = float(hours)
    limit = max(10, min(int(limit), 2000))
    files: list[Path] = []
    for sub in ('telemetry', 'telemetry-current'):
        d = root / 'log' / sub
        if d.is_dir():
            files.extend(p for p in d.iterdir() if p.is_file() and (p.name.endswith('.jsonl') or p.name.endswith('.jsonl.gz')))
    files.sort(key=lambda p: p.stat().st_mtime)

    window_note = None
    if hours_f <= 0:
        # Newest ~24 files when asking for all recorded
        samples, events = _read_telemetry_files(files[-24:], None)
    else:
        hours_f = max(0.1, min(hours_f, 24.0 * 30.0))
        cutoff = time.time() - hours_f * 3600.0
        samples, events = _read_telemetry_files(files, cutoff)
        if not samples and files:
            # Robot hasn't logged in the last N hours: show the newest recorded window so history is still reviewable
            all_s, all_e = _read_telemetry_files(files[-24:], None)
            ts_vals = [s['t'] for s in all_s if isinstance(s.get('t'), (int, float))]
            if ts_vals:
                fb = max(ts_vals) - hours_f * 3600.0
                samples = [s for s in all_s if not isinstance(s.get('t'), (int, float)) or s['t'] >= fb]
                events = [e for e in all_e if not isinstance(e.get('t'), (int, float)) or e['t'] >= fb]
            else:
                samples, events = all_s, all_e
            if samples:
                window_note = 'showing newest recorded window'

    if len(samples) > limit:
        step = (len(samples) - 1) / float(limit - 1)
        samples = [samples[min(len(samples) - 1, int(round(i * step)))] for i in range(limit)]

    recent_runs = list_history(root, limit=30)['tasks']
    return dict(hours=hours_f, samples=samples, events=events[-100:], recent_runs=recent_runs,
                window_note=window_note, source='local')
