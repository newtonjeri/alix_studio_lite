// Teach Guard (the user, 11 Dec 2026): the arm's joints while it is drag-taught, each green / yellow / red by its room
// to its limit (J4: the arm straight), the pose's room for a UGV offset of +-30 mm and +-1 deg, a sound alert while
// anything is red; then the recording checked along its whole length, and uploaded to a slot and run.
// Server: server/api_guard.py, motion/teach_guard.py. Its own page, with its own log-in (Lite's operator PIN).

const $ = (id) => document.getElementById(id);
let token = sessionStorage.getItem('guardToken');
let side = 'left';
let live = null;
let open = null;            // the recording shown in the report
let checkTimer = null;

async function call(method, path, body) {
  const headers = { Accept: 'application/json' };
  if (token) headers['X-Lite-Token'] = token;
  if (body !== undefined) headers['Content-Type'] = 'application/json';
  let r;
  try { r = await fetch(path, { method, headers, body: body === undefined ? undefined : JSON.stringify(body) }); }
  catch (_) { throw Object.assign(new Error('Lite cannot be reached. Is it still running?'), { code: 'offline' }); }
  const d = await r.json().catch(() => ({ error: 'Lite sent an answer this page cannot read.' }));
  if (d && d.error && !(d.id && d.state)) {
    if (d.code === 'login') showLogin();
    throw Object.assign(new Error(d.hint ? `${d.error} ${d.hint}` : d.error), { code: d.code });
  }
  return d;
}
const get = (p) => call('GET', p);
const post = (p, b = {}) => call('POST', p, b);
const say = (id, text, bad = false) => { const e = $(id); e.textContent = text || ''; e.classList.toggle('bad', !!bad); };
const esc = (s) => String(s ?? '').replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));

// ── log-in
function showLogin() { $('login').hidden = false; $('app').hidden = true; token = null; sessionStorage.removeItem('guardToken'); }
$('loginForm').addEventListener('submit', async (ev) => {
  ev.preventDefault();
  try {
    const r = await call('POST', '/api/auth/login', { pin: $('pin').value });
    token = r.token; sessionStorage.setItem('guardToken', token);
    $('pin').value = ''; say('loginMsg', '');
    begin();
  } catch (err) { say('loginMsg', err.message, true); }
});

// ── sound: a beep while anything is red, and the reason spoken when it turns red
let audio = null;
function unlockAudio() {
  if (!audio) { try { audio = new (window.AudioContext || window.webkitAudioContext)(); } catch (_) { audio = null; } }
  if (audio && audio.state === 'suspended') audio.resume();
}
document.addEventListener('pointerdown', unlockAudio);
function beep(freq = 880, secs = 0.16, vol = 0.25) {
  if (!audio) return;
  const o = audio.createOscillator(), g = audio.createGain();
  o.type = 'square'; o.frequency.value = freq;
  g.gain.setValueAtTime(vol, audio.currentTime);
  g.gain.exponentialRampToValueAtTime(0.0001, audio.currentTime + secs);
  o.connect(g).connect(audio.destination);
  o.start(); o.stop(audio.currentTime + secs);
}
let spokenAt = 0, spokenText = '';
function speak(text) {
  if (!('speechSynthesis' in window)) return;
  const now = Date.now();
  if (text === spokenText && now - spokenAt < 6000) return;
  if (now - spokenAt < 2500) return;
  spokenAt = now; spokenText = text;
  speechSynthesis.cancel();
  const u = new SpeechSynthesisUtterance(text); u.rate = 1.1;
  speechSynthesis.speak(u);
}
$('testSound').addEventListener('click', () => { unlockAudio(); beep(); setTimeout(() => beep(), 300); speak('Joint 4 too straight'); });
setInterval(() => {
  if (!$('soundOn').checked || !live || live.level !== 'red') return;
  beep(live.offRed && !live.jointRed ? 660 : 880);
}, 450);

function redWords(l) {
  const red = (l.joints || []).filter((x) => x.level === 'red');
  if (red.some((x) => x.sing != null && (x.j === 2 || x.j === 6))) return 'Wrist and shoulder in line. Turn the wrist';
  const j = red.map((x) => (x.j === 4 && Math.abs(x.deg) < 15 ? 'Joint 4 too straight'
    : x.sing != null ? `Joint ${x.j} near a singular pose` : `Joint ${x.j} near its limit`));
  if (j.length) return [...new Set(j)].slice(0, 2).join('. ');
  const jump = (l.offset?.rows || []).some((r) => r.level === 'red' && /jump/.test(r.why));
  return jump ? 'Offset cannot follow. Turn the wrist' : 'Offset out of reach';
}

// ── the arm now
const ZONE = { green: 'var(--green)', yellow: 'var(--yellow)', red: 'var(--red)' };
function zones(j) {
  const lo = j.lower, hi = j.upper, out = [['green', lo, hi]];
  out.push(['yellow', lo + 10, lo + 20], ['yellow', hi - 20, hi - 10]);
  if (j.j === 4) out.push(['yellow', -30, 30], ['yellow', 110, hi], ['yellow', lo, -110]);
  out.push(['red', lo, lo + 10], ['red', hi - 10, hi]);
  if (j.j === 4) out.push(['red', -15, 15]);
  return out;
}
const pct = (j, v) => `${Math.max(0, Math.min(100, (100 * (v - j.lower)) / (j.upper - j.lower)))}%`;

function drawJoints(l) {
  const box = $('joints');
  if (!l.joints) { box.textContent = 'No joint reading yet.'; return; }
  if (box.children.length !== l.joints.length) {
    box.textContent = '';
    for (const j of l.joints) {
      const row = document.createElement('div');
      row.className = 'joint';
      row.innerHTML = `<b>J${j.j}</b><div class="bar">${zones(j).map(([c, a, b]) =>
        `<div class="z" style="left:${pct(j, a)};width:calc(${pct(j, b)} - ${pct(j, a)});background:${ZONE[c]}"></div>`).join('')}
        <div class="seen" hidden></div><span class="lim" style="left:0">${j.lower.toFixed(0)}°</span>
        <span class="lim" style="right:0">${j.upper.toFixed(0)}°</span><div class="mark"></div></div><div class="val"></div>`;
      box.append(row);
    }
  }
  l.joints.forEach((j, k) => {
    const row = box.children[k];
    row.className = `joint ${j.level}`;
    row.querySelector('.mark').style.left = pct(j, j.deg);
    const seen = row.querySelector('.seen');
    if (l.seen) {
      seen.hidden = false;
      seen.style.left = pct(j, l.seen[0][k]);
      seen.style.width = `calc(${pct(j, l.seen[1][k])} - ${pct(j, l.seen[0][k])})`;
    } else seen.hidden = true;
    const used = l.seen ? ` · used ${l.seen[0][k].toFixed(0)}…${l.seen[1][k].toFixed(0)}°` : '';
    row.querySelector('.val').innerHTML = `${j.deg.toFixed(1)}° <small title="${esc(j.why)}">${esc(j.why || `${j.margin.toFixed(0)}° room`)}${used}</small>`;
  });
}

const COMPASS = ['front+left', 'front', 'front+right', 'left', null, 'right', 'rear+left', 'rear', 'rear+right'];
function cell(r, label) {
  if (!r) return '<div class="cell">–</div>';
  const t = r.ok ? `J${r.joint} ${r.margin.toFixed(0)}° room` : r.why;
  return `<div class="cell ${r.level}"><b>${esc(label)}</b>${esc(t)}</div>`;
}
function drawOffsets(l) {
  const o = l.offset;
  if (!o) { $('compass').innerHTML = ''; $('tilts').innerHTML = ''; return; }
  const by = Object.fromEntries(o.rows.map((r) => [r.name, r]));
  $('offTitle').textContent = `UGV ±${o.mm} mm, ±${o.tilt_deg}° (seen from above, front up)`;
  $('compass').innerHTML = COMPASS.map((n) => (n ? cell(by[n], `${n} ${o.mm} mm`) : '<div class="cell mid"><b>UGV</b>as taught</div>')).join('');
  $('tilts').innerHTML = cell(by['tilt anticlockwise'], `turn anticlockwise ${o.tilt_deg}°`) + cell(by['tilt clockwise'], `turn clockwise ${o.tilt_deg}°`);
  $('reachText').textContent = l.reach_mm == null ? '' : `Wrist ${l.reach_mm.toFixed(0)} mm inside the straight arm's reach.`;
}

const TITLE = { green: 'GOOD: keep going', yellow: 'CAREFUL: a joint is getting close', red: 'STOP HERE: move back', unknown: 'No reading' };
let lastLevel = 'unknown';
function drawLive(l) {
  live = l;
  l.jointRed = (l.joints || []).some((j) => j.level === 'red');
  l.offRed = l.offset && l.offset.level === 'red';
  $('modePill').textContent = `mode: ${l.mode === 'real' ? 'Real robot' : l.mode === 'hwsim' ? 'Hardware sim' : l.mode === 'visual' ? 'Visual sim' : l.mode}`;
  $('armPill').textContent = `${l.side.toUpperCase()}: ${l.connected ? 'connected' : 'not connected'}${l.estop && l.estop !== 'CLEAR' ? ` · ${l.estop}` : ''}`;
  $('srcText').textContent = l.source === 'arm' ? `pole ${Number(l.pole_mm).toFixed(0)} mm` :
    `${l.source}${l.take ? ` of ${l.take}` : ''} · pole ${Number(l.pole_mm).toFixed(0)} mm`;
  const b = $('banner');
  b.className = `banner ${l.level || 'unknown'}`;
  $('bannerTitle').textContent = l.error ? `Check failed: ${l.error}` : TITLE[l.level] || l.level;
  $('bannerWords').innerHTML = (l.words || []).slice(0, 4).map((w) => `<li>${esc(w)}</li>`).join('');
  drawJoints(l);
  drawOffsets(l);
  if (l.level === 'red' && $('soundOn').checked && (lastLevel !== 'red' || l.teaching)) speak(redWords(l));
  lastLevel = l.level;
  const secs = l.replay_s ?? l.teach_s;
  if (l.teaching && secs != null) $('teachTime').textContent = `${secs.toFixed(1)} s`;
  if (l.replay_done) say('teachMsg', 'The stand-in replay has ended: press STOP DRAG & save.');
  setTeaching(l.teaching || counting);
}

let polling = false;
async function poll() {
  if (polling) return;
  polling = true;
  while (token) {
    const t0 = performance.now();
    try { const n = settings(); drawLive(await get(`/api/guard/live?side=${side}&mm=${n.need_mm}&deg=${n.need_deg}`)); }
    catch (err) { if (err.code === 'login') break; $('bannerTitle').textContent = err.message; }
    await new Promise((r) => setTimeout(r, Math.max(60, 250 - (performance.now() - t0))));
  }
  polling = false;
}

// ── teaching
let counting = false;
function setTeaching(on) {
  $('startBtn').disabled = on;
  $('stopBtn').disabled = !on;
  $('cancelBtn').disabled = !on;
  document.querySelectorAll('#armSeg button').forEach((b) => { b.disabled = on; });
}
document.querySelectorAll('#armSeg button').forEach((b) => b.addEventListener('click', () => {
  side = b.dataset.side;
  document.querySelectorAll('#armSeg button').forEach((x) => x.classList.toggle('on', x === b));
  $('joints').textContent = '';
  loadFiles();
}));

$('startBtn').addEventListener('click', async () => {
  unlockAudio();
  const real = live && live.mode === 'real' && live.source === 'arm';
  if (real && !confirm(`Start drag teaching on the ${side.toUpperCase()} arm? It starts ${3} s after OK: hold the arm.`)) return;
  try {
    counting = true; setTeaching(true);
    const r = await post('/api/guard/teach/start', { side, confirmed: true });
    let left = r.countdown_s;
    say('teachMsg', r.practice ? r.text : `Drag teaching starts in ${left} s: hold the ${side.toUpperCase()} arm.`);
    const iv = setInterval(() => {
      left -= 1;
      if (left > 0) { beep(520, 0.08, 0.15); $('teachTime').textContent = `in ${left} s`; return; }
      clearInterval(iv); counting = false; beep(1040, 0.25, 0.2);
      say('teachMsg', r.practice ? r.text : 'Drag teaching: guide the arm. Watch the colours; it beeps while anything is red.');
    }, 1000);
    $('teachTime').textContent = `in ${left} s`;
  } catch (err) { counting = false; setTeaching(false); say('teachMsg', err.message, true); }
});

$('stopBtn').addEventListener('click', async () => {
  try {
    const r = await post('/api/guard/teach/stop', { side, name: $('fileName').value, ...settings() });
    say('teachMsg', `Saved ${r.saved} (${r.meta.seconds} s). Checking it…`);
    counting = false;
    await loadFiles();
    openReport(r.saved);
  } catch (err) { say('teachMsg', err.message, true); }
});
$('cancelBtn').addEventListener('click', async () => {
  try { await post('/api/guard/teach/cancel', { side }); counting = false; say('teachMsg', 'Cancelled: nothing was kept.'); }
  catch (err) { say('teachMsg', err.message, true); }
});

// ── recordings and their check
async function loadFiles() {
  try {
    const r = await get(`/api/guard/files?side=${side}`);
    $('folderText').textContent = r.folder;
    $('fileRows').innerHTML = r.files.map((f) => `<tr data-name="${esc(f.name)}" class="${open === f.name ? 'sel' : ''}">
      <td>${esc(f.name)}<br><span class="muted small">${esc(f.source || '')}</span></td>
      <td>${f.seconds ?? '?'} s</td><td>${f.pole_mm ?? '?'} mm</td><td>${esc(f.taught_at || '')}</td>
      <td>${f.verdict ? `<span class="tag ${f.verdict}">${f.verdict}</span>` : esc(f.check || '–')}</td>
      <td><button type="button" data-open>Open</button> <button type="button" data-recheck>Check again</button>
        <button type="button" data-save title="A copy, in a folder you choose; the original stays in Lite's folder">Save to PC</button></td></tr>`).join('')
      || '<tr><td colspan="6" class="muted">No recordings for this arm yet.</td></tr>';
  } catch (err) { $('fileRows').innerHTML = `<tr><td colspan="6">${esc(err.message)}</td></tr>`; }
}
$('fileRows').addEventListener('click', async (ev) => {
  const tr = ev.target.closest('tr[data-name]');
  if (!tr) return;
  if (ev.target.matches('[data-save]')) { saveToPc(tr.dataset.name, 'teachMsg'); return; }
  if (ev.target.matches('[data-recheck]')) {
    try { await post('/api/guard/check', { side, file: tr.dataset.name, ...settings() }); } catch (err) { say('runMsg', err.message, true); }
  }
  if (ev.target.matches('[data-open],[data-recheck]')) openReport(tr.dataset.name);
});
$('refreshFiles').addEventListener('click', loadFiles);
$('loadFile').addEventListener('change', async (ev) => {
  const f = ev.target.files[0];
  ev.target.value = '';
  if (!f) return;
  try {
    const r = await post('/api/guard/check', { side, name: f.name, content: await f.text(), pole_mm: Number($('loadPole').value), ...settings() });
    await loadFiles();
    openReport(r.file);
  } catch (err) { say('teachMsg', err.message, true); }
});

function openReport(name) {
  open = name;
  clearTimeout(checkTimer);
  $('report').hidden = false;
  $('repTitle').textContent = `Check of ${name}`;
  say('runMsg', '');
  clearReport();
  document.querySelectorAll('#fileRows tr').forEach((tr) => tr.classList.toggle('sel', tr.dataset.name === name));
  pollCheck(name);
}
function clearReport() {            // nothing of the file shown before stays while this one is checked
  $('repVerdict').className = 'verdict';
  $('repVerdict').textContent = 'Checking…';
  const cv = $('repStrip');
  cv.getContext('2d').clearRect(0, 0, cv.width, cv.height);
  for (const id of ['repAxis', 'repAdvice', 'repOffsets']) $(id).innerHTML = '';
}
async function pollCheck(name) {
  if (open !== name) return;
  let c;
  try { c = await get(`/api/guard/check?side=${side}&file=${encodeURIComponent(name)}`); }
  catch (err) { $('repVerdict').textContent = err.message; return; }
  if (c.state === 'running') {
    $('repVerdict').className = 'verdict';
    $('repVerdict').textContent = `Checking… ${c.done}/${c.total}${c.text ? ` (${c.text})` : ''}`;
    checkTimer = setTimeout(() => pollCheck(name), 1000);
    return;
  }
  if (c.state !== 'done') { clearReport(); $('repVerdict').textContent = c.error ? `The check failed: ${c.error}` : 'Not checked yet.'; return; }
  drawReport(c);
  loadFiles();
}

function drawReport(c) {
  const v = $('repVerdict');
  v.className = `verdict ${c.verdict}`;
  v.textContent = c.verdict === 'OK'
    ? `OK: every pose has room and the file follows a UGV offset of ±${c.offset_mm} mm and ±${c.tilt_deg}° (${c.seconds} s, pole ${c.pole_mm} mm).`
    : `RE-TEACH: red at ${c.red_s.map(([a, b]) => (a === b ? `${a} s` : `${a}–${b} s`)).join(', ')} (${c.seconds} s file, pole ${c.pole_mm} mm).`;
  const cv = $('repStrip'), w = cv.clientWidth || 900;
  cv.width = w;
  const g = cv.getContext('2d'), css = getComputedStyle(document.documentElement);
  const col = { green: css.getPropertyValue('--green'), yellow: css.getPropertyValue('--yellow'), red: css.getPropertyValue('--red') };
  const n = c.timeline.length;
  c.timeline.forEach((lv, k) => { g.fillStyle = col[lv]; g.fillRect(Math.floor((k * w) / n), 0, Math.ceil(w / n) + 1, cv.height); });
  const total = c.t[n - 1] || 1, stepS = total > 60 ? 10 : total > 20 ? 5 : 2;
  let ticks = '';
  for (let s = 0; s <= total; s += stepS) ticks += `<span style="left:${(100 * s) / total}%">${s} s</span>`;
  $('repAxis').innerHTML = ticks;
  $('repAdvice').innerHTML = (c.advice.length ? c.advice : ['Nothing to watch: every joint keeps 10° or more from its limit and J4 stays bent.'])
    .map((a) => `<li>${esc(a)}</li>`).join('');
  $('repOffsets').innerHTML = c.grid ? gridTable(c, 'mm') + gridTable(c, 'deg') : '';
}

// Each direction (rows) at each amount tested (columns): follows / cannot (and from which second), then the largest
// amount it follows with every smaller one too.
function gridTable(c, unit) {
  const rows = c.grid.filter((g) => g.unit === unit);
  if (!rows.length) return '';
  const vals = unit === 'mm' ? c.test_mm : c.test_deg, need = unit === 'mm' ? c.offset_mm : c.tilt_deg;
  const name = (n) => (unit === 'deg' ? n.replace('tilt ', 'turn ') : n);
  const head = vals.map((v) => `<th class="${v === need ? 'need' : ''}">${v} ${unit === 'mm' ? 'mm' : '°'}${v === need ? ' (required)' : ''}</th>`).join('');
  const body = rows.map((g) => `<tr><td>${esc(name(g.name))}</td>${vals.map((v) => {
    const x = g.cells.find((k) => k.value === v);
    if (!x) return '<td>–</td>';
    const tip = x.ok ? `follows all the way; smallest joint margin ${x.min_margin}°`
      : `from ${x.first.t_s} s: ${x.first.why}`;
    return `<td class="${x.ok ? 'cell-ok' : 'cell-no'}" title="${esc(tip)}">${x.ok ? 'follows' : `cannot · ${x.first.t_s} s`}</td>`;
  }).join('')}<td class="best">${g.max_ok == null ? 'none' : `±${g.max_ok} ${unit === 'mm' ? 'mm' : '°'}`}</td></tr>`).join('');
  return `<table class="files amounts"><thead><tr><th>${unit === 'mm' ? 'UGV moved' : 'UGV turned'}</th>${head}
    <th>Largest it follows</th></tr></thead><tbody>${body}</tbody></table>`;
}

// ── settings: the required offset (the live view, the verdict) and the other amounts tested (kept in this browser)
const SETTINGS_KEY = 'guardSettings';
function settings() {
  const n = (id, dflt) => { const v = Number($(id).value); return v > 0 ? v : dflt; };
  return { need_mm: n('needMm', 30), need_deg: n('needDeg', 1), test_mm: $('testMm').value, test_deg: $('testDeg').value };
}
try {
  const s = JSON.parse(localStorage.getItem(SETTINGS_KEY) || 'null');
  if (s) { $('needMm').value = s.need_mm; $('needDeg').value = s.need_deg; $('testMm').value = s.test_mm; $('testDeg').value = s.test_deg; }
} catch (_) { /* the defaults */ }
for (const id of ['needMm', 'needDeg', 'testMm', 'testDeg']) {
  $(id).addEventListener('change', () => localStorage.setItem(SETTINGS_KEY, JSON.stringify(settings())));
}

// ── a copy of a recording on this computer: the folder and the name chosen in the browser's own Save dialog
// (Chrome, Edge), else a download to the browser's Downloads folder. The original stays in Lite's folder.
// the name without Lite's time stamp, with the pole height (as the lab's file names: _pl100), which a .txt does not carry
const saveName = (name, pole) => {
  const base = name.replace(/^\d{8}_\d{6}_/, '').replace(/\.txt$/i, '');
  return `${base}${pole != null && !/_pl\d+/i.test(base) ? `_pl${Math.round(pole)}` : ''}.txt`;
};
async function saveToPc(name, msgId) {
  try {
    const f = await get(`/api/guard/file?side=${side}&file=${encodeURIComponent(name)}`);
    const blob = new Blob([f.content], { type: 'text/plain' });
    if (window.showSaveFilePicker) {
      let handle;
      try {
        handle = await window.showSaveFilePicker({ suggestedName: saveName(name, f.pole_mm), id: 'teach-guard',
          types: [{ description: 'Trajectory (.txt)', accept: { 'text/plain': ['.txt'] } }] });
      } catch (err) { if (err.name === 'AbortError') return; throw err; }
      const w = await handle.createWritable();
      await w.write(blob);
      await w.close();
      say(msgId, `Saved a copy as ${handle.name} in the folder you chose (pole ${f.pole_mm} mm). The original stays in Lite's folder.`);
      return;
    }
    const a = Object.assign(document.createElement('a'), { href: URL.createObjectURL(blob), download: saveName(name, f.pole_mm) });
    document.body.append(a); a.click(); a.remove();
    setTimeout(() => URL.revokeObjectURL(a.href), 5000);
    say(msgId, `Downloaded a copy as ${saveName(name, f.pole_mm)} (this browser cannot choose the folder: see its Downloads).`);
  } catch (err) { say(msgId, `Not saved: ${err.message}`, true); }
}
$('saveBtn').addEventListener('click', () => { if (open) saveToPc(open, 'runMsg'); });

// ── upload to a slot and run (Advanced Robot Controls' own routes)
async function waitJob(job) {
  let j = job;
  while (j && j.state === 'running') {
    say('runMsg', `${j.title}: ${j.stage || 'running'}…`);
    await new Promise((r) => setTimeout(r, 500));
    j = await get(`/api/jobs/${j.id}`);
  }
  return j;
}
$('runBtn').addEventListener('click', async () => {
  if (!open) return;
  const slot = Number($('slot').value);
  const real = live && live.mode === 'real';
  try {
    const f = await get(`/api/guard/file?side=${side}&file=${encodeURIComponent(open)}`);
    const body = { program_id: slot, name: f.name.replace(/^\d{8}_\d{6}_/, ''), content: f.content, pole_mm: f.pole_mm, hand: f.hand };
    let up;
    try { up = await post(`/api/robots/${side}/programs/upload`, body); }
    catch (err) {
      if (err.code !== 'replace' || !confirm(`${err.message}\nReplace it?`)) throw err;
      up = await post(`/api/robots/${side}/programs/upload`, { ...body, replace: true });
    }
    if (!up.unchanged) {
      const j = await waitJob(up);
      if (j.state !== 'done') throw new Error(`Upload ${j.state}: ${j.error || ''} ${j.hint || ''}`);
    }
    if (real && !confirm(`Run program ${slot} on the ${side.toUpperCase()} arm now? The arm moves (pole ${f.pole_mm} mm first).`)) {
      say('runMsg', `Uploaded to program ${slot}; not run.`); return;
    }
    const run = await post(`/api/robots/${side}/programs/run`, { program: String(slot), confirmed: true });
    const j = await waitJob(run);
    say('runMsg', j.state === 'done' ? `Program ${slot} ran to its end (${j.elapsed_s} s).` : `Run ${j.state}: ${j.error || ''} ${j.hint || ''}`, j.state !== 'done');
  } catch (err) { say('runMsg', err.message, true); }
});

function begin() {
  $('login').hidden = true;
  $('app').hidden = false;
  loadFiles();
  poll();
}
if (token) begin(); else showLogin();
