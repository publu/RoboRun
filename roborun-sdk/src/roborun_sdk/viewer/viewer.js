// This robot's own viewer: served by the page connector on this computer (http://127.0.0.1:8135/), read-only plus Stop.
// It reads the local robot API through /v/<key>/ (a key this page gets from /view/session, same origin only) and shows only what
// the robot's own cameras saw: live frames, recent tasks and their recordings.
const $ = (sel) => document.querySelector(sel);
const S = { base: '', humanoid: false, cams: [], tasks: [], selected: null, rec: null, telem: null, frame: 0, playing: null, live: {} };

function el(tag, attrs = {}, ...kids) {
  const node = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (v === undefined || v === null) continue;
    if (k === 'text') node.textContent = v; else node.setAttribute(k, v);
  }
  for (const kid of kids) if (kid !== null && kid !== undefined) node.append(kid);
  return node;
}

async function api(path, options = {}) {
  const reply = await fetch(S.base + path, { cache: 'no-store', ...options });
  let body = null;
  try { body = await reply.json(); } catch { body = null; }
  if (!reply.ok) {
    const err = body && body.error;
    throw new Error((err && (err.message || err)) || `HTTP ${reply.status}`);
  }
  return body;
}

function when(value) {
  if (!value) return '';
  const t = typeof value === 'number' ? new Date(value * 1000) : new Date(value);
  return isNaN(t) ? '' : t.toLocaleString();
}

function setState(text, tone) {
  const chip = $('#state');
  chip.textContent = text;
  chip.dataset.tone = tone || '';
}

// ---------------------------------------------------------------- live
function fact(dl, name, value) {
  if (value === undefined || value === null || value === '') return;
  dl.append(el('dt', { text: name }), el('dd', { text: String(value) }));
}

function odometry(state) {
  const b = (state && state.base) || {};
  const h = (state && state.head) || {};
  const n = (v, d = 2) => (typeof v === 'number' ? v.toFixed(d) : '?');
  const deg = (v) => (typeof v === 'number' ? Math.round(v * 180 / Math.PI) + '°' : '?');
  return { base: `x ${n(b.x)} m, y ${n(b.y)} m, heading ${deg(b.yaw)}`, head: `pitch ${deg(h.pitch)}, yaw ${deg(h.yaw)}` };
}

async function refreshStatus() {
  let st;
  try {
    st = await api('/v1/status');
  } catch (e) {
    setState('Not answering', 'bad');
    return;
  }
  setState(st.ready === false ? 'Starting' : 'Ready', st.ready === false ? '' : 'ok');
  const dl = $('#facts');
  dl.replaceChildren();
  fact(dl, 'Profile', st.label ? `${st.label} (${st.profile})` : st.profile);
  if (st.simulated || st.simulation) fact(dl, 'Simulation', st.scene || st.simulation || 'yes');
  if (st.arms && Object.keys(st.arms).length) {
    fact(dl, 'Arms', Object.entries(st.arms).map(([a, v]) => `${a} ${v && v.ok ? 'ok' : 'not ready'}`).join(', '));
  }
  if (st.overhead_camera && st.overhead_camera.message) fact(dl, 'Overhead camera', st.overhead_camera.message);
  if (st.dataset && st.dataset.message) fact(dl, 'Dataset', st.dataset.message);   // only while episodes were refused
  if (st.update && st.update.available) fact(dl, 'Update', `a newer Roborun is out: roborun upgrade`);
  const task = st.task;
  fact(dl, 'Now', task && task.id ? `${task.status || 'running'}: ${task.prompt || task.id}` : 'nothing running');
  if (S.humanoid) {
    const o = odometry(st);
    fact(dl, 'Base', o.base);
    fact(dl, 'Head', o.head);
  }
  const cams = S.humanoid ? ['head'] : Object.keys(st.cameras || {});
  if (cams.join() !== S.cams.join()) {
    S.cams = cams;
    const box = $('#cams');
    box.replaceChildren(...cams.map((c) => el('figure', { class: 'cam' },
      el('img', { id: `cam-${c}`, alt: `${c} camera, live` }), el('figcaption', { text: `${c} camera` }))));
    if (!cams.length) box.append(el('p', { class: 'muted', text: 'This robot has no cameras to show yet.' }));
  }
}

function refreshCamera(name) {
  if (document.hidden || S.live[name]) return;
  const img = document.getElementById(`cam-${name}`);
  if (!img) return;
  S.live[name] = true;
  const next = new Image();
  const done = () => { S.live[name] = false; };
  next.onload = () => { img.src = next.src; done(); };
  next.onerror = done;
  next.src = `${S.base}/v1/cameras/${encodeURIComponent(name)}.jpg?t=${Date.now()}`;
}

// ---------------------------------------------------------------- tasks
function describeTask(t) {
  if (S.humanoid) {
    const played = t.played || {};
    const bits = [t.stage && t.status === 'running' ? t.stage : null, played.played_s ? `played ${played.played_s.toFixed(1)} s` : null,
      t.error && t.error.message];
    return bits.filter(Boolean).join(' · ');
  }
  const moves = t.moves && !String(t.message || '').includes(`${t.moves} move`) ? `${t.moves} move${t.moves === 1 ? '' : 's'}` : null;
  return [t.message, moves].filter(Boolean).join(' · ');
}

async function refreshTasks() {
  let rows;
  try {
    rows = (await api('/v1/tasks?limit=30')).tasks || [];
  } catch (e) {
    try { rows = (await api('/v1/history?limit=30')).tasks || []; } catch { return; }
  }
  S.tasks = rows;
  const list = $('#tasks');
  if (!rows.length) {
    list.replaceChildren(el('li', { class: 'muted', text: 'No tasks yet. Tasks you start from the page, the local API or your own code show here.' }));
    return;
  }
  list.replaceChildren(...rows.map((t) => {
    const button = el('button', { type: 'button', 'aria-current': S.selected === t.id ? 'true' : 'false' },
      el('span', { class: 'top' }, el('span', { class: 'prompt', text: t.prompt || t.id }),
        el('span', { class: 'chip', 'data-tone': t.status, text: t.status })),
      el('span', { class: 'muted small', text: [when(t.created || t.created_at), describeTask(t)].filter(Boolean).join(' · ') }));
    button.addEventListener('click', () => select(t.id));
    return el('li', {}, button);
  }));
  const linked = (location.hash.match(/^#task=([A-Za-z0-9_-]+)$/) || [])[1];
  if (linked && !S.selected && rows.some((r) => r.id === linked)) return select(linked);    // a link to one task: #task=<id>
  if (S.selected) {
    const t = rows.find((r) => r.id === S.selected);
    if (t) showDetail(t, false);
  }
}

function outcomeText(outcome) {
  if (!outcome) return null;
  const parts = [];
  for (const [arm, v] of Object.entries(outcome.holding || {})) {
    if (v === null) parts.push(`${arm}: empty`);
    else if (v === 'unknown') parts.push(`${arm}: not checked`);
    else if (typeof v === 'object') parts.push(`${arm}: holding ${v.object || 'an object'}${v.verified ? ' (verified)' : ''}`);
  }
  for (const p of Array.isArray(outcome.placed) ? outcome.placed : []) {
    parts.push(`${p.arm || ''} placed ${p.object || 'it'}${p.destination ? ' at the ' + p.destination : ''}${p.verified ? ' (verified)' : ''}`.trim());
  }
  return parts.join('; ') || null;
}

function showDetail(t, fresh) {
  const box = $('#detail');
  box.hidden = false;
  $('#detail-h').textContent = t.prompt || 'Task';
  const dl = el('dl', { class: 'kv' });
  fact(dl, 'Status', t.status);
  fact(dl, 'Started', when(t.created || t.created_at));
  if (t.elapsed_s) fact(dl, 'Took', `${Math.round(t.elapsed_s)} s`);
  fact(dl, 'Message', t.message);
  fact(dl, 'Outcome', outcomeText(t.outcome));
  if (t.error_info) fact(dl, 'Error', `${t.error_info.code}${t.error_info.next ? ': ' + t.error_info.next : ''}`);
  else if (t.error) fact(dl, 'Error', typeof t.error === 'object' ? t.error.message : t.error);
  if (S.humanoid) {
    const p = t.played || {};
    if (p.odometry_start && p.odometry_end) {
      const a = p.odometry_start, b = p.odometry_end;
      fact(dl, 'Moved', `${Math.hypot((b.x || 0) - (a.x || 0), (b.y || 0) - (a.y || 0)).toFixed(2)} m in ${(p.played_s || 0).toFixed(1)} s`);
    }
    if (Array.isArray(t.deferred) && t.deferred.length) fact(dl, 'Left for a next move', t.deferred.join(', '));
  }
  $('#detail-body').replaceChildren(dl);
  if (fresh && !S.humanoid) loadRecording(t);
  if (S.humanoid) $('#player').hidden = true;
}

function select(id) {
  S.selected = id;
  try { history.replaceState(null, '', `#task=${id}`); } catch {}
  stopPlaying();
  const t = S.tasks.find((r) => r.id === id);
  for (const b of document.querySelectorAll('#tasks button')) b.setAttribute('aria-current', 'false');
  if (t) showDetail(t, true);
  refreshTasks();
}

// ---------------------------------------------------------------- recordings & telemetry (heating + positioning)
function drawSeries(canvas, tArr, lines, opts) {
  const dpr = Math.min(devicePixelRatio || 1, 2);
  const W = canvas.clientWidth || 520, H = canvas.clientHeight || 160;
  canvas.width = W * dpr; canvas.height = H * dpr;
  const g = canvas.getContext('2d');
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, W, H);
  const pad = { l: 38, r: 10, t: 10, b: 18 }, pw = W - pad.l - pad.r, ph = H - pad.t - pad.b;
  let ymin = opts.ymin ?? Infinity, ymax = opts.ymax ?? -Infinity;
  for (const s of lines) for (const v of s.data) if (typeof v === 'number' && isFinite(v)) {
    if (v < ymin) ymin = v; if (v > ymax) ymax = v;
  }
  if (!isFinite(ymin) || !isFinite(ymax)) {
    g.fillStyle = '#888'; g.font = '12px system-ui, sans-serif'; g.fillText(opts.empty || 'No samples', pad.l, H / 2);
    return;
  }
  if (ymax - ymin < 1e-3) { ymin -= 1; ymax += 1; }
  const tmax = Math.max(0.1, tArr.length ? tArr[tArr.length - 1] : 1);
  const xOf = (t) => pad.l + (t / tmax) * pw, yOf = (v) => pad.t + ph - ((v - ymin) / (ymax - ymin)) * ph;
  g.strokeStyle = 'rgba(128,128,128,0.22)'; g.lineWidth = 1; g.font = '10px ui-monospace, monospace'; g.fillStyle = '#888';
  for (let i = 0; i <= 3; i++) {
    const v = ymin + (ymax - ymin) * (i / 3), y = yOf(v);
    g.beginPath(); g.moveTo(pad.l, y); g.lineTo(W - pad.r, y); g.stroke();
    g.fillText(v.toFixed(opts.digits ?? 1), 3, y + 3);
  }
  const palette = ['#2d6cdf', '#1f8a4c', '#c97a16', '#c0362c', '#8250df', '#0e8a9c', '#bf3989'];
  lines.forEach((s, si) => {
    g.strokeStyle = palette[si % palette.length]; g.lineWidth = 1.6;
    g.beginPath(); let on = false;
    for (let i = 0; i < tArr.length && i < s.data.length; i++) {
      const v = s.data[i]; if (typeof v !== 'number' || !isFinite(v)) { on = false; continue; }
      const x = xOf(tArr[i]), y = yOf(v);
      if (!on) { g.moveTo(x, y); on = true; } else g.lineTo(x, y);
    }
    g.stroke();
  });
  if (opts.cursorT != null) {
    const cx = xOf(Math.max(0, Math.min(tmax, opts.cursorT)));
    g.strokeStyle = 'rgba(128,128,128,0.8)'; g.lineWidth = 1.2;
    g.beginPath(); g.moveTo(cx, pad.t); g.lineTo(cx, H - pad.b); g.stroke();
  }
}

function renderTelemetry(curT) {
  const box = $('#telem');
  if (!S.telem || !S.telem.series || !S.telem.series.t_s || !S.telem.series.t_s.length) {
    box.hidden = true; return;
  }
  box.hidden = false;
  const ser = S.telem.series, tArr = ser.t_s;
  const arm = $('#tm-arm').value || Object.keys(ser.arms || {})[0];
  const ad = (ser.arms || {})[arm] || {};
  let idx = 0;
  for (let i = 0; i < tArr.length; i++) if (tArr[i] <= curT) idx = i; else break;
  const temps = ad.temps_c || [];
  const nm = temps.reduce((m, r) => Math.max(m, Array.isArray(r) ? r.length : 0), 0);
  const hLines = Array.from({ length: nm }, (_, j) => ({ data: temps.map((r) => (Array.isArray(r) ? r[j] : null)) }));
  drawSeries($('#tm-heat'), tArr, hLines, { ymin: 20, cursorT: curT, digits: 0, empty: 'No motor temperature readings' });
  const tr = temps[idx];
  $('#tm-heat-read').textContent = Array.isArray(tr) && tr.some((v) => v != null)
    ? `t=${curT.toFixed(2)}s · ` + tr.map((v, i) => `M${i + 1}:${v == null ? '—' : v.toFixed(1) + '°C'}`).join(' ')
    : 'No temperature readings';
  const mode = $('#tm-mode').value;
  if (mode === 'tool') {
    const tool = ad.tool_mm || [];
    const pLines = [0, 1, 2].map((k) => ({ data: tool.map((r) => (Array.isArray(r) ? r[k] : null)) }));
    drawSeries($('#tm-pos'), tArr, pLines, { cursorT: curT, digits: 0, empty: 'No tool XYZ positioning' });
    const tp = tool[idx], g = ad.gripper && ad.gripper[idx];
    $('#tm-pos-read').textContent = Array.isArray(tp)
      ? `t=${curT.toFixed(2)}s · XYZ(mm) ${tp.join(', ')}${g != null ? ' · grip ' + Math.round(g * 100) + '%' : ''}`
      : 'No tool XYZ positioning';
  } else {
    const qs = ad.q_rad || [];
    const nj = qs.reduce((m, r) => Math.max(m, Array.isArray(r) ? r.length : 0), 0);
    const pLines = Array.from({ length: nj }, (_, j) => ({ data: qs.map((r) => (Array.isArray(r) ? r[j] : null)) }));
    drawSeries($('#tm-pos'), tArr, pLines, { cursorT: curT, digits: 2, empty: 'No joint samples' });
    const q = qs[idx], g = ad.gripper && ad.gripper[idx];
    $('#tm-pos-read').textContent = Array.isArray(q)
      ? `t=${curT.toFixed(2)}s · rad ${q.map((v) => (v == null ? '—' : v.toFixed(2))).join(', ')}${g != null ? ' · grip ' + Math.round(g * 100) + '%' : ''}`
      : 'No joint samples';
  }
}

async function loadRecording(t) {
  const player = $('#player');
  S.rec = null; S.telem = null;
  player.hidden = true; $('#telem').hidden = true;
  if (t.status === 'running') return;
  let hist = null;
  try { hist = await api(`/v1/history/${encodeURIComponent(t.id)}`); } catch {}
  if (hist && hist.telemetry && hist.telemetry.series) {
    S.telem = hist.telemetry;
    const arms = Object.keys(S.telem.series.arms || {});
    $('#tm-arm').replaceChildren(...arms.map((a) => el('option', { value: a, text: `${a} arm` })));
    const firstArm = arms[0];
    const hasTool = firstArm && ((S.telem.series.arms[firstArm] || {}).tool_mm || []).some((v) => Array.isArray(v));
    $('#tm-mode').value = hasTool ? 'tool' : 'joints';
    renderTelemetry(0);
  }
  let r = null;
  try {
    const rec = await api(`/v1/tasks/${encodeURIComponent(t.id)}/recording`);
    r = (rec.recordings || []).at(-1);
  } catch {}
  if ((!r || !r.cameras || !Object.keys(r.cameras).length) && hist && hist.recording && hist.recording.available) {
    r = hist.recording;
  }
  if (!r || !r.cameras || !Object.keys(r.cameras).length) {
    if (!S.telem) $('#detail-body').append(el('p', { class: 'muted small', text: 'No recording for this task.' }));
    return;
  }
  S.rec = r;
  const pick = $('#rec-cam');
  pick.replaceChildren(...Object.keys(r.cameras).map((c) => el('option', { value: c, text: `${c} (${r.cameras[c]} frames)` })));
  pick.value = Object.keys(r.cameras).includes('top') ? 'top' : Object.keys(r.cameras)[0];
  player.hidden = false;
  seekTo(0);
}

function frameCount() {
  return S.rec ? (S.rec.cameras[$('#rec-cam').value] || 0) : 0;
}

function seekTo(n) {
  if (!S.rec) return;
  const count = frameCount();
  S.frame = Math.max(0, Math.min(count - 1, n));
  const seek = $('#rec-seek');
  seek.max = String(Math.max(0, count - 1));
  seek.value = String(S.frame);
  const path = S.rec.frame_url.replace('{camera}', encodeURIComponent($('#rec-cam').value)).replace('{frame}', String(S.frame));
  $('#rec-img').src = S.base + path;
  const tSec = S.frame / (S.rec.hz || 10);
  $('#rec-pos').textContent = `${tSec.toFixed(1)} s / ${(count / (S.rec.hz || 10)).toFixed(1)} s`;
  if (S.telem) renderTelemetry(tSec);
}

function stopPlaying() {
  if (S.playing) clearInterval(S.playing);
  S.playing = null;
  $('#rec-play').textContent = 'Play';
}

function togglePlay() {
  if (S.playing) return stopPlaying();
  if (S.frame >= frameCount() - 1) seekTo(0);
  $('#rec-play').textContent = 'Pause';
  S.playing = setInterval(() => {
    if (S.frame >= frameCount() - 1) return stopPlaying();
    seekTo(S.frame + 1);
  }, 1000 / Math.min(30, (S.rec && S.rec.hz) || 10));
}

// ---------------------------------------------------------------- Stop
async function stop() {
  const said = $('#stop-said');
  said.hidden = false;
  said.textContent = 'Stopping…';
  try {
    const out = await api('/v1/stop', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: '{}' });
    said.textContent = out.message || 'Stop sent: the robot is holding where it is.';
  } catch (e) {
    said.textContent = `The Stop could not be confirmed (${e.message}). If anything still moves, support the arm or cut its power.`;
  }
}

// ---------------------------------------------------------------- start
function wire() {
  $('#stop').addEventListener('click', stop);
  $('#rec-play').addEventListener('click', togglePlay);
  $('#rec-seek').addEventListener('input', (e) => { stopPlaying(); seekTo(Number(e.target.value)); });
  $('#rec-cam').addEventListener('change', () => seekTo(S.frame));
  $('#tm-arm').addEventListener('change', () => renderTelemetry(S.rec ? S.frame / (S.rec.hz || 10) : 0));
  $('#tm-mode').addEventListener('change', () => renderTelemetry(S.rec ? S.frame / (S.rec.hz || 10) : 0));
}

async function start() {
  try {
    const session = await (await fetch('/view/session', { cache: 'no-store' })).json();
    S.base = `/v/${session.key}`;
    if (session.robot) $('#robot-name').textContent = session.robot;
  } catch (e) {
    setState('Not answering', 'bad');
    setTimeout(start, 3000);
    return;
  }
  try {
    await api('/v1/body');
    S.humanoid = true;
  } catch (e) {
    S.humanoid = false;
  }
  await refreshStatus();
  await refreshTasks();
  setInterval(refreshStatus, 2000);
  setInterval(refreshTasks, 4000);
  setInterval(() => S.cams.forEach(refreshCamera), 700);
}

wire();
start();
