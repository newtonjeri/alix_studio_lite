// 06 Optimization (UI 2.32, the user, 10 Dec): a program on each arm run together, from its slot or uploaded from this
// PC first, with each arm's feed and the IMU recorded beside it; then, per arm (LEFT on the left half, RIGHT on the
// right), three plots on one clock: the file's joints (with the joints the arm reached), the IMU's rates, and the
// contact force on the hand. Server: server/api_optimize.py, server/optimize.py.

import { get, post, say } from './api.js';
import { HAND_CHOICES, confirmDialog, ctx, el, fitPlot, handPreset, jobLine, robotCall, stageDialog, tell, watchJob } from './ctx.js';

const ARMS = ['left', 'right'];
const S = (side) => side.toUpperCase();
const $ = (id) => document.getElementById(id);
const PLOT_CONFIG = { responsive: true, scrollZoom: true, displaylogo: false, modeBarButtonsToRemove: ['lasso2d', 'select2d'] };
// The force plot's two marks (the user, 10 Dec), from their own pushes on the still hand: a firm push by hand is
// 23-38 N (about 30 N). Marks to read the total force against, not limits: nothing warns or stops at them.
const FORCE_FIRM_N = 30;       // orange: about a firm push by hand
const FORCE_WARN_N = 40;       // red: firmer than any of the firm hand pushes
// The pushes on the still hand, RealMan's External Force Data (the change from rest, the sensor's axes).
const HAND_PUSHES = [
  ['Palm', 'Fx up', '+34 N', 'about 35 N'],
  ['Back of hand', 'Fx down', '−27 N', 'about 28 N'],
  ['Little-finger side', 'Fy down', '−30 N', 'about 30 N'],
  ['Thumb side', 'Fy up', '+23 N (peak +27)', 'about 23–28 N'],
  ['Fingertips', 'Fz down', '−33 N (peak −37)', 'about 34–38 N'],
];
const UPLOAD_SLOT = { left: 99, right: 99 };   // the slot a file from this PC is sent to, unless the operator sets another

let plotP = null;
function loadPlotly() {
  if (!plotP) {
    plotP = window.Plotly ? Promise.resolve() : new Promise((res, rej) => {
      const s = document.createElement('script');
      s.src = '/vendor/plotly.min.js'; s.onload = res; s.onerror = () => { plotP = null; rej(new Error('could not load the plot library')); };
      document.head.append(s);
    });
  }
  return plotP;
}

function palette() {
  const cs = getComputedStyle(document.documentElement), v = (n) => cs.getPropertyValue(n).trim();
  return { joints: ['--blue', '--orange', '--green', '--red', '--violet', '--cyan', '--muted'].map(v), ink: v('--muted'),
    line: v('--line'), blue: v('--blue'), green: v('--green'), orange: v('--orange'), violet: v('--violet'), red: v('--red') };
}

const state = { runs: [], shown: null, busy: false, programs: { left: [], right: [] }, data: null, exactHand: { left: null, right: null } };
const edit = { left: { regions: [], result: null }, right: { regions: [], result: null } };

// ── the page

function armCard(side) {
  const id = (k) => `liteOpt${S(side)}${k}`;
  const radio = (value, text, checked) => el('label', { class: 'lite-opt-choice' },
    el('input', { type: 'radio', name: id('Source'), value, checked, onchange: () => sourceShown(side) }), el('span', { text }));
  return el('div', { class: 'card lite-opt-arm', id: id('Card') },
    el('div', { class: 'lite-opt-arm-head' },
      el('h3', { text: `${S(side)} arm` }),
      el('label', { class: 'lite-opt-use' }, el('input', { type: 'checkbox', id: id('Use'), checked: true,
        onchange: () => $(id('Card')).classList.toggle('lite-opt-off', !$(id('Use')).checked) }), el('span', { text: 'Run this arm' }))),
    el('div', { class: 'lite-opt-source' }, radio('stored', 'Stored program in the controller', true),
      radio('upload', 'Upload a .txt from this PC', false)),
    el('div', { id: id('Stored'), class: 'lite-opt-fields' },
      el('div', { class: 'field' }, el('label', { for: id('Program'), text: 'Program' }),
        el('div', { class: 'lite-opt-row' }, el('select', { id: id('Program') }, el('option', { value: '', text: 'Refresh to list the programs' })),
          el('button', { class: 'btn light', type: 'button', text: '↻ Refresh', onclick: () => refreshPrograms(side) }))),
      el('div', { class: 'field' }, el('label', { for: id('Compare'), text: 'Its .txt to compare with (optional)' }),
        el('input', { id: id('Compare'), type: 'file', accept: '.txt' }))),
    el('div', { id: id('Upload'), class: 'lite-opt-fields', hidden: true },
      el('div', { class: 'field' }, el('label', { for: id('File'), text: '.txt to upload and run' }),
        el('input', { id: id('File'), type: 'file', accept: '.txt' })),
      el('div', { class: 'field' }, el('label', { for: id('Slot'), text: 'Into program ID (1 to 100)' }),
        el('input', { id: id('Slot'), type: 'number', min: '1', max: '100', step: '1', value: String(UPLOAD_SLOT[side]) }))),
    el('div', { id: id('Summary'), class: 'lite-opt-metrics' }),
    el('div', { id: id('Notes'), class: 'lite-opt-notes' }),
    el('div', { class: 'lite-opt-plot-title', text: 'Trajectory: the .txt’s joints (solid) and the joints the arm reached (dotted)' }),
    el('div', { id: id('PlotFile'), class: 'lite-opt-plot' }),
    el('div', { class: 'lite-opt-plot-title', text: 'IMU: the base’s rotation rates and rocking' }),
    el('div', { id: id('PlotImu'), class: 'lite-opt-plot' }),
    el('div', { class: 'lite-opt-plot-title lite-opt-title-row' },
      el('span', { text: 'Force: the contact force on the hand (the sensor’s offsets and the hand’s weight taken out)' }),
      el('button', { class: 'lite-opt-info', type: 'button', text: 'ⓘ', title: 'What the force plot shows',
        'aria-label': 'What the force plot shows', 'aria-expanded': 'false', 'aria-controls': id('ForceInfo'),
        onclick: (e) => { const box = $(id('ForceInfo')); box.hidden = !box.hidden; e.currentTarget.setAttribute('aria-expanded', String(!box.hidden)); } })),
    forceInfo(id('ForceInfo')),
    el('div', { id: id('PlotForce'), class: 'lite-opt-plot' }),
    el('div', { id: id('Edit'), class: 'lite-opt-edit', hidden: true },
      el('h4', { text: 'Edit the .txt' }),
      el('div', { class: 'mini-note', text: 'Drag across the IMU plot to choose a region of the run (the plots above are shaded). '
        + 'Then set what to do in it: Scale (100 % keeps the speed, 150 % slower, 50 % faster), Smooth (a moving mean over '
        + 'that many lines, odd, e.g. 51) and Trim (the idle pauses taken out). The region joins the rest of the file exactly.' }),
      el('div', { id: id('Regions'), class: 'lite-opt-regions' }),
      el('div', { class: 'lite-opt-actions' },
        el('button', { class: 'btn light', type: 'button', text: 'Clear regions', onclick: () => { edit[side].regions = []; regionsShown(side); } }),
        el('button', { id: id('Generate'), class: 'btn', type: 'button', text: 'Generate updated file', onclick: () => generate(side) })),
      el('div', { id: id('Result'), class: 'lite-opt-result', hidden: true },
        el('div', { id: id('ResultText'), class: 'lite-status' }),
        el('div', { class: 'lite-opt-plot-title', text: 'Updated .txt (solid) and the original (dotted), each on its own time' }),
        el('div', { id: id('PlotEdit'), class: 'lite-opt-plot' }),
        el('div', { class: 'lite-opt-actions lite-opt-stage' },
          el('label', { for: id('UpPole'), class: 'mini-note', text: 'Pole height (mm, 0 to 315)' }),
          el('input', { id: id('UpPole'), type: 'number', min: '0', max: '315', step: '1', class: 'lite-opt-slot' }),
          el('label', { for: id('UpHand'), class: 'mini-note', text: 'Hand pose' }),
          el('select', { id: id('UpHand') })),
        el('div', { class: 'mini-note', text: 'The pole height and hand pose this file runs with. They are saved with the program '
          + 'on Upload, and Lite stages them before each run of it (RUN BOTH below, Run Stored).' }),
        el('div', { class: 'lite-opt-actions' },
          el('button', { class: 'btn', type: 'button', text: '⇩ Save to PC', onclick: () => saveToPc(side) }),
          el('label', { for: id('UpSlot'), class: 'mini-note', text: 'Program ID' }),
          el('input', { id: id('UpSlot'), type: 'number', min: '1', max: '100', step: '1', class: 'lite-opt-slot' }),
          el('button', { class: 'btn green', type: 'button', text: '⇧ Upload to controller', onclick: () => uploadEdited(side) })))));
}

// The force plot's legend, explained under its ⓘ (the user, 10 Dec), with the only force figures Lite has.
function forceInfo(boxId) {
  const item = (swatch, name, text) => el('li', {}, el('span', { class: `lite-opt-swatch ${swatch}` }), el('b', { text: name }), ` ${text}`);
  return el('div', { id: boxId, class: 'lite-opt-infobox', hidden: true },
    el('h5', { text: 'Legend' }),
    el('ul', {},
      item('violet', 'total force', 'how hard the hand presses on something, in any direction. The sensor’s offsets and the hand’s own weight (7 to 9.5 N) are taken out, so a hand touching nothing reads about 0.'),
      item('red', 'Fx', 'the force along the sensor’s X, as on RealMan’s External Force Data page but from 0: a push on the palm makes it rise, on the back of the hand fall.'),
      item('green', 'Fy', 'along the sensor’s Y: a push from the thumb side makes it rise, from the little-finger side fall.'),
      item('blue', 'Fz', 'along the sensor’s Z: a push on the fingertips (towards the wrist) makes it fall.'),
      item('orange-dash', `${FORCE_FIRM_N} N firm push`, 'about a firm push by hand (the tests below).'),
      item('red-dash', `${FORCE_WARN_N} N`, 'firmer than any of the firm pushes by hand.'),
      item('dotted', 'from the hand’s motion', 'the part of the reading that comes from the hand speeding up or slowing down, not from touching. Already taken out. Hidden at first: click it in the legend.')),
    el('p', { class: 'mini-note', text: `The ${FORCE_FIRM_N} N and ${FORCE_WARN_N} N lines are for the total force. They are marks to check against, not limits: nothing warns or stops when the force crosses them.` }),
    el('h5', { text: 'Pushes by hand on the still hand (10 Dec)' }),
    el('table', { class: 'lite-opt-rtable' },
      el('thead', {}, el('tr', {}, ...['Push from', 'Moves', 'Change', 'Total'].map(c => el('th', { text: c })))),
      el('tbody', {}, ...HAND_PUSHES.map(r => el('tr', {}, ...r.map(c => el('td', { text: c })))))),
    el('p', { class: 'mini-note', text: 'Read on RealMan’s page as the change from rest: the rest values themselves drift several newtons within minutes.' }),
    el('h5', { text: 'Reading the numbers' }),
    el('ul', {},
      el('li', { text: 'Under about 2 N: the noise while the arm moves, not contact.' }),
      el('li', { text: 'A firm push by hand: 23 to 38 N, about 30 N.' }),
      el('li', { text: '27 Nov, RIGHT arm: up to 40 N late in Program 61, up to 95 N in Program 63.' }),
      el('li', { text: '72 to 80 N: the load during the lifts (23 Oct). 120 N: Lite’s stream cut, which reads the raw sensor, not this force.' }),
      el('li', { text: 'The size in newtons has not been checked yet with a known weight on the hand: compare runs with each other and with the pushes above.' })),
    el('h5', { text: 'Force for cleaning each toilet region' }),
    el('p', { text: 'No recommended cleaning force per region has been set in Lite yet. It is to be agreed for each region '
      + '(bowl, rim, seat, lid, floor…) and can then be shown here.' }));
}

function sourceShown(side) {
  const v = document.querySelector(`input[name="liteOpt${S(side)}Source"]:checked`)?.value || 'stored';
  $(`liteOpt${S(side)}Stored`).hidden = v !== 'stored';
  $(`liteOpt${S(side)}Upload`).hidden = v !== 'upload';
}

function buildView() {
  if ($('view-optimize')) return;
  const logs = $('view-logs');
  if (!logs) return;
  const sec = el('section', { id: 'view-optimize', class: 'view' },
    el('div', { class: 'section-head' },
      el('div', {}, el('h2', { text: 'Optimization' }),
        el('p', { text: 'Run a program on each arm together, from the controller or uploaded from this PC, with the IMU and the '
          + 'wrist force recorded. Then compare, for each arm, the .txt’s trajectory, the IMU and the contact force on one clock.' })),
      el('div', { class: 'lite-opt-top' },
        el('label', { for: 'liteOptRuns', class: 'mini-note', text: 'Runs' }),
        el('select', { id: 'liteOptRuns', onchange: (e) => e.target.value && showRun(e.target.value) },
          el('option', { value: '', text: 'Previous runs…' })),
        el('button', { class: 'btn light', type: 'button', text: '↻', title: 'Refresh the runs', onclick: () => refreshRuns() }),
        el('button', { id: 'liteOptRun', class: 'btn green', type: 'button', text: '▶ RUN', onclick: () => runBoth() }))),
    el('div', { id: 'liteOptStatus', class: 'lite-status', text: 'Choose a program for each arm, then RUN. Both arms start together.' }),
    el('div', { class: 'lite-opt-grid' }, ARMS.map(armCard)),
    runCard());
  logs.after(sec);
}

// RUN BOTH under the edited files (the user, 10 Dec): a stored program for each arm, both started together, each with
// the pole and hand saved with it staged first (api_optimize.post_run → Run Stored, robot_standin.run_stored).
function runCard() {
  return el('div', { class: 'card lite-opt-runup', id: 'liteOptRunUp' },
    el('h3', { text: 'Run the uploaded programs' }),
    el('div', { class: 'mini-note', text: 'Choose a program for each arm, then RUN BOTH. Both arms start together, each with the '
      + 'pole height and hand pose saved with its program, staged before it moves. The run is recorded and plotted above.' }),
    el('div', { class: 'lite-opt-grid' }, ARMS.map(side => el('div', { class: 'field' },
      el('label', { for: `liteOptPick${S(side)}`, text: `${S(side)} arm` }),
      el('select', { id: `liteOptPick${S(side)}`, onchange: () => pickShown(side) },
        el('option', { value: '', text: 'Refresh to list the programs' })),
      el('div', { id: `liteOptPick${S(side)}Stage`, class: 'mini-note' })))),
    el('div', { class: 'lite-opt-actions' },
      el('button', { class: 'btn light', type: 'button', text: '↻ Refresh', onclick: () => ARMS.forEach(s => refreshPrograms(s)) }),
      el('button', { id: 'liteOptRunBoth', class: 'btn green', type: 'button', text: '▶ RUN BOTH', onclick: () => runPicked() })),
    el('div', { id: 'liteOptRunUpStatus', class: 'lite-status', text: 'Choose a program for each arm, then RUN BOTH.' }));
}

function pickShown(side) {
  const v = $(`liteOptPick${S(side)}`).value, box = $(`liteOptPick${S(side)}Stage`);
  const p = state.programs[side].find(x => String(x.id) === v);
  box.classList.toggle('lite-opt-warn', !!(p && !p.stage));
  box.textContent = !v ? 'This arm does not run.'
    : p && p.stage ? `Staged before it runs: ${p.stage.text}.`
      : 'Lite does not know the pole and hand this program runs with: you are asked for them at RUN BOTH.';
}

function addNav() {
  if (document.querySelector('.navbtn[data-view="optimize"]')) return;
  const logs = document.querySelector('.navbtn[data-view="logs"]');
  if (!logs) return;
  logs.after(el('button', { class: 'navbtn', 'data-view': 'optimize', onclick: (e) => window.showView('optimize', e.currentTarget) },
    el('span', { class: 'navicon', text: '06' }), el('span', { text: 'Optimization' })));
}

// ── the controller's programs

async function refreshPrograms(side, quiet = false) {
  const sel = $(`liteOpt${S(side)}Program`);
  try {
    const d = await get(`/api/robots/${side}/programs`);
    state.programs[side] = d.programs || [];
    const was = sel.value;
    sel.replaceChildren(el('option', { value: '', text: d.programs.length ? 'Choose a program…' : 'No programs stored yet' }),
      ...d.programs.map(p => el('option', { value: String(p.id), text: `${p.id} · ${p.name || '(no name)'}` })));
    if (was && d.programs.some(p => String(p.id) === was)) sel.value = was;
    const pick = $(`liteOptPick${S(side)}`), had = pick.value;
    pick.replaceChildren(el('option', { value: '', text: 'Do not run this arm' }),
      ...d.programs.map(p => el('option', { value: String(p.id),
        text: `${p.id} · ${p.name || '(no name)'}${p.stage ? '' : '  (pole and hand not known)'}` })));
    if (had && d.programs.some(p => String(p.id) === had)) pick.value = had;
    pickShown(side);
  } catch (err) { if (!quiet) tell(err); }
}

// ── RUN

const status = (t) => { for (const k of ['liteOptStatus', 'liteOptRunUpStatus']) { const s = $(k); if (s) s.textContent = t; } };
const readText = (file) => file.text();

async function planOf(side) {
  if (!$(`liteOpt${S(side)}Use`).checked) return null;
  const src = document.querySelector(`input[name="liteOpt${S(side)}Source"]:checked`)?.value || 'stored';
  if (src === 'upload') {
    const f = $(`liteOpt${S(side)}File`).files[0];
    if (!f) throw new Error(`${S(side)}: choose the .txt to upload, or untick Run this arm.`);
    const slot = Number($(`liteOpt${S(side)}Slot`).value);
    if (!(slot >= 1 && slot <= 100 && Number.isInteger(slot))) throw new Error(`${S(side)}: the program ID is 1 to 100.`);
    return { side, upload: true, slot, file_name: f.name, file_content: await readText(f) };
  }
  const program = $(`liteOpt${S(side)}Program`).value;
  if (!program) throw new Error(`${S(side)}: choose a stored program (↻ Refresh lists them), or untick Run this arm.`);
  const cmp = $(`liteOpt${S(side)}Compare`).files[0];
  return { side, program, ...(cmp ? { file_name: cmp.name, file_content: await readText(cmp) } : {}) };
}

async function uploadFirst(p) {
  const stage = await stageDialog({ title: `${S(p.side)}: ${p.file_name}`, arm: p.side,
    body: `It is sent to the ${S(p.side)} controller as program ${p.slot} and run from there. What was it taught with?` });
  if (!stage) throw Object.assign(new Error('Cancelled: nothing was sent to the robot.'), { code: 'cancelled' });
  status(`${S(p.side)}: sending ${p.file_name} as program ${p.slot}…`);
  const up = await robotCall(`/api/robots/${p.side}/programs/upload`, { program_id: p.slot, name: p.file_name,
    content: p.file_content, pole_mm: stage.pole_mm, hand: stage.hand }, { what: `Uploading ${p.file_name}`, replacing: `program ${p.slot}` });
  if (!up.unchanged) {
    const j = await watchJob(up, (v) => status(`${S(p.side)}: ${jobLine(v)}`));
    if (j.state !== 'done') throw Object.assign(new Error(`${S(p.side)}: ${j.error || 'the upload did not finish'}`), { hint: j.hint });
  }
  return { program: p.slot, file_name: p.file_name, file_content: p.file_content };
}

const runBoth = () => runWith(async () => {
  const plans = (await Promise.all(ARMS.map(planOf))).filter(Boolean);
  if (!plans.length) throw new Error('Tick Run this arm for the LEFT arm, the RIGHT arm or both.');
  const sides = {};
  for (const p of plans) sides[p.side] = p.upload ? await uploadFirst(p) : { program: p.program, file_name: p.file_name, file_content: p.file_content };
  return sides;
});

// RUN BOTH: the programs chosen under the edited files (their own pole and hand staged by the run itself).
const runPicked = () => runWith(async () => {
  const sides = {};
  for (const side of ARMS) {
    const v = $(`liteOptPick${S(side)}`).value;
    if (v) sides[side] = { program: v };
  }
  if (!Object.keys(sides).length) throw new Error('Choose a program for the LEFT arm, the RIGHT arm or both (↻ Refresh lists them).');
  return sides;
});

async function runWith(pick) {
  if (state.busy) return;
  state.busy = true;
  const btns = ['liteOptRun', 'liteOptRunBoth'].map($).filter(Boolean);
  for (const b of btns) b.disabled = true;
  try {
    const sides = await pick();
    const body = { sides, pid: ctx.pid };
    const what = 'Running ' + Object.keys(sides).map(s => `${S(s)} program ${sides[s].program}`).join(' and ');
    let job = null;
    for (let tries = 0; tries < 4 && !job; tries++) {
      try {
        status('Starting…');
        job = await robotCall('/api/optimize/run', body, { what });
      } catch (err) {
        if (err.code === 'imu') {
          const yes = await confirmDialog({ title: 'The IMU is not connected', body: `${err.message} ${err.hint || ''}`.trim(),
            ok: 'Run without the IMU', danger: false });
          if (!yes) throw Object.assign(new Error('Cancelled: nothing was sent to the robot.'), { code: 'cancelled' });
          body.imu_absent_ok = true;
        } else if (/^stage_(left|right)$/.test(err.code || '')) {
          const side = err.code.slice(6);
          const st = await stageDialog({ title: `${S(side)}: program ${sides[side].program}`, arm: side, body: err.message });
          if (!st) throw Object.assign(new Error('Cancelled: nothing was sent to the robot.'), { code: 'cancelled' });
          Object.assign(sides[side], { pole_mm: st.pole_mm, hand: st.hand });
        } else throw err;
      }
    }
    if (!job) throw new Error('The run could not be started.');
    const end = await watchJob(job, (v) => status(jobLine(v)));
    status(end.state === 'done' ? 'Done. The plots are below.' : `${end.error || 'The run stopped.'} ${end.hint || ''}`.trim());
    if (end.state !== 'done') window.toast(end.error || 'The Optimization run stopped.', 'error');
    await refreshRuns();
    if (job.run) await showRun(job.run);
  } catch (err) {
    status(say(err));
    tell(err);
  } finally {
    state.busy = false;
    for (const b of btns) b.disabled = false;
  }
}

// ── runs and their plots

const runLabel = (r) => {
  const arms = Object.entries(r.sides || {}).map(([s, v]) => `${S(s)} ${v.program_id}${v.name ? ' ' + v.name : ''}`).join(' + ');
  return `${r.started_local || r.id} · ${arms}${r.state && r.state !== 'done' ? ` (${r.state})` : ''}`;
};

async function refreshRuns() {
  try {
    const d = await get('/api/optimize/runs');
    state.runs = d.runs || [];
    const sel = $('liteOptRuns');
    sel.replaceChildren(el('option', { value: '', text: state.runs.length ? 'Previous runs…' : 'No runs yet' }),
      ...state.runs.map(r => el('option', { value: r.id, text: runLabel(r) })));
    if (state.shown) sel.value = state.shown;
  } catch (err) { tell(err); }
}

const metric = (k, v) => el('div', { class: 'lite-metric' }, el('div', { class: 'k', text: k }), el('div', { class: 'v', text: v }));

async function showRun(id) {
  state.shown = id;
  if ($('liteOptRuns')) $('liteOptRuns').value = id;
  status('Loading the run (a run opened for the first time takes about half a minute)…');
  try {
    const [d] = await Promise.all([get(`/api/optimize/runs/${id}`), loadPlotly()]);
    if (state.shown !== id) return;
    state.data = d;
    for (const side of ARMS) { edit[side] = { regions: [], result: null }; await drawArm(side, d); }
    const r = d.meta || {};
    status(`Run ${r.started_local || id}${r.state && r.state !== 'done' ? ` (${r.state})` : ''}.${(d.notes || []).length ? ' ' + d.notes.join(' ') : ''}`);
  } catch (err) { status(say(err)); tell(err); }
}

const axis = (pal, title, extra = {}) => ({ title: { text: title, font: { size: 11 } }, color: pal.ink, gridcolor: pal.line, zeroline: false, ...extra });

function layout(pal, ytitle, range) {
  return { margin: { l: 52, r: 10, t: 8, b: 34 }, paper_bgcolor: 'transparent', plot_bgcolor: 'transparent', font: { color: pal.ink, size: 11 },
    showlegend: true, legend: { orientation: 'h', y: 1.02, yanchor: 'bottom', x: 0, font: { size: 10 } },
    xaxis: axis(pal, 's from the run’s start', range ? { range } : {}), yaxis: axis(pal, ytitle), hovermode: 'x unified' };
}

// The plot before goes with its own drawing (purge), then the new one is drawn whole: clearing the box and then
// Plotly.react drew into the old, removed drawing, so every run shown after the first was blank (10 Dec).
async function plot(div, data, lay) {
  window.Plotly.purge(div);
  delete div._liteSel; delete div._liteZoom;            // purge drops their listeners: added again when drawn
  div.replaceChildren();
  if (!data.length) { div.append(el('div', { class: 'lite-opt-empty', text: lay })); return; }
  await window.Plotly.newPlot(div, data, lay, PLOT_CONFIG);
  fitPlot(div);
}

// The three plots of one arm share their time axis: a zoom on one zooms the others.
function linkZoom(divs) {
  for (const d of divs) {
    if (d._liteZoom && d.removeListener) d.removeListener('plotly_relayout', d._liteZoom);   // drawn again: one listener
    d._liteZoom = (ev) => {
      if (d.dataset.liteSync) return;
      const r = ev['xaxis.range'] || [ev['xaxis.range[0]'], ev['xaxis.range[1]']];
      const a = r[0], b = r[1], auto = ev['xaxis.autorange'];
      if (a == null && !auto) return;
      for (const o of divs) {
        if (o === d || !o._fullLayout) continue;
        o.dataset.liteSync = '1';
        window.Plotly.relayout(o, auto ? { 'xaxis.autorange': true } : { 'xaxis.range': [a, b] })
          .finally(() => { delete o.dataset.liteSync; });
      }
    };
    d.on('plotly_relayout', d._liteZoom);
  }
}

async function drawArm(side, d) {
  const pal = palette();
  const a = (d.arms || {})[side];
  const id = (k) => $(`liteOpt${S(side)}${k}`);
  const m = (d.meta && d.meta.sides && d.meta.sides[side]) || null;
  const divs = [id('PlotFile'), id('PlotImu'), id('PlotForce')];
  if (!a) {
    id('Summary').replaceChildren();
    id('Notes').replaceChildren(el('div', { class: 'mini-note', text: `The ${S(side)} arm did not run in this one.` }));
    for (const div of divs) { if (window.Plotly) window.Plotly.purge(div); div.replaceChildren(); delete div._liteSel; }
    id('Edit').hidden = true;
    return;
  }
  const f = a.force, mt = a.match, i = d.imu;
  id('Summary').replaceChildren(
    metric('Program', m ? `${m.program_id}${m.program_name ? ' · ' + m.program_name : ''}` : '—'),
    metric('Pole, hand', (m && m.stage_text) || (m && m.stage && m.stage.pole_mm != null ? `pole ${m.stage.pole_mm} mm` : '—')),
    metric('Peak contact force', f ? `${f.peak_n} N` : '—'),
    metric('Hand’s weight (fitted)', f ? `${f.hand_weight_n} N` : '—'),
    metric('Follows the .txt', mt ? `${mt.median_deg}° median, ${mt.p95_deg}° p95` : '—'),
    metric('IMU peak rocking', i ? `${i.peak_rock} °/s` : '—'));
  id('Notes').replaceChildren(...(a.notes || []).map(n => el('div', { class: 'mini-note', text: n })));
  const end = Math.max(a.feed ? a.feed.t[a.feed.t.length - 1] : 0, a.file ? a.file.t[a.file.t.length - 1] : 0);
  const range = end > 0 ? [Math.min(0, a.file ? a.file.t[0] : 0), end] : null;

  const tr = [];
  for (let j = 1; j <= 7; j++) {
    const c = pal.joints[j - 1];
    if (a.file) tr.push({ x: a.file.t, y: a.file[`j${j}`], name: `J${j}`, legendgroup: `j${j}`, mode: 'lines', line: { color: c, width: 1.6 } });
    if (a.feed) tr.push({ x: a.feed.t, y: a.feed[`j${j}`], name: `J${j} reached`, legendgroup: `j${j}`, showlegend: !a.file, mode: 'lines',
      line: { color: c, width: 1, dash: 'dot' } });
  }
  await plot(divs[0], tr, tr.length ? layout(pal, 'deg', range) : 'No trajectory: no .txt and no feed for this arm.');

  const im = i ? [
    { x: i.t, y: i.roll, name: 'roll rate', mode: 'lines', line: { color: pal.blue, width: 1 } },
    { x: i.t, y: i.pitch, name: 'pitch rate', mode: 'lines', line: { color: pal.orange, width: 1 } },
    { x: i.t, y: i.yaw, name: 'yaw rate', mode: 'lines', line: { color: pal.green, width: 1 } },
    { x: i.t, y: i.rock, name: 'rocking', mode: 'lines', line: { color: pal.red, width: 1.6 } },
  ] : [];
  await plot(divs[1], im, im.length ? { ...layout(pal, '°/s', range), dragmode: 'select', selectdirection: 'h' }
    : ((d.notes || []).find(n => /IMU/.test(n)) || 'The IMU was not recorded with this run.'));
  if (im.length && !divs[1]._liteSel) {
    divs[1]._liteSel = true;
    divs[1].on('plotly_selected', (ev) => {
      const x = ev && ev.range && ev.range.x;
      if (!x) return;
      edit[side].regions.push({ t0: Math.min(x[0], x[1]), t1: Math.max(x[0], x[1]), scale_pct: 100, smooth_window: '', trim: false });
      edit[side].regions.sort((a, b) => a.t0 - b.t0);
      window.Plotly.restyle(divs[1], { selectedpoints: [null] });
      window.Plotly.relayout(divs[1], { selections: [] }).catch(() => {});
      regionsShown(side);
    });
  }

  const mark = (n, colour, name) => ({ x: [f.t[0], f.t[f.t.length - 1]], y: [n, n], name, mode: 'lines', hoverinfo: 'skip',
    line: { color: colour, width: 1.6, dash: 'dash' } });
  const fo = f ? [
    { x: f.t, y: f.size, name: 'total force', mode: 'lines', line: { color: pal.violet, width: 2 } },
    ...(f.fx ? [                                         // the sensor's own axes, coloured as RealMan's page colours them
      { x: f.t, y: f.fx, name: 'Fx', mode: 'lines', line: { color: pal.red, width: 1 } },
      { x: f.t, y: f.fy, name: 'Fy', mode: 'lines', line: { color: pal.green, width: 1 } },
      { x: f.t, y: f.fz, name: 'Fz', mode: 'lines', line: { color: pal.blue, width: 1 } },
    ] : []),
    mark(FORCE_FIRM_N, pal.orange, `${FORCE_FIRM_N} N firm push`),
    mark(FORCE_WARN_N, pal.red, `${FORCE_WARN_N} N`),
    { x: f.t, y: f.inertia, name: 'from the hand’s motion', mode: 'lines', line: { color: pal.ink, width: 0.8, dash: 'dot' }, visible: 'legendonly' },
  ] : [];
  await plot(divs[2], fo, fo.length ? layout(pal, 'N', range) : 'No force: the wrist sensor’s feed was not recorded for this arm.');
  linkZoom(divs.filter(x => x._fullLayout));
  id('Edit').hidden = !(a.file && a.file.placed && i);
  id('Result').hidden = true;
  id('UpSlot').value = m && m.program_id ? String(m.program_id) : '';
  stageFields(side, m && m.stage);
  regionsShown(side);
}

// ── Phase 2: regions on the IMU plot, edited, saved to the PC or uploaded

function lineOf(side, t) {
  const mt = state.data && state.data.arms[side] && state.data.arms[side].match;
  return mt ? Math.round((t - mt.start_s) / 0.005) + 1 : null;
}

function regionsShown(side) {
  const box = $(`liteOpt${S(side)}Regions`);
  if (!box) return;
  const rs = edit[side].regions;
  const pal = palette();
  const n = state.data && state.data.arms[side] && state.data.arms[side].match ? state.data.arms[side].match.lines : null;
  const field = (r, k, attrs) => el('input', { ...attrs, value: r[k] === '' ? '' : String(r[k]),
    oninput: (e) => { r[k] = attrs.type === 'checkbox' ? e.target.checked : e.target.value; } });
  box.replaceChildren(rs.length ? el('table', { class: 'lite-opt-rtable' },
    el('thead', {}, el('tr', {}, ['Region', 'Lines of the .txt', 'Scale %', 'Smooth (lines)', 'Trim', ''].map(c => el('th', { text: c })))),
    el('tbody', {}, ...rs.map((r, k) => {
      const a = Math.max(1, lineOf(side, r.t0)), b = Math.min(n || Infinity, lineOf(side, r.t1));
      const trim = el('input', { type: 'checkbox', checked: r.trim, onchange: (e) => { r.trim = e.target.checked; } });
      return el('tr', {},
        el('td', { text: `${k + 1}: ${r.t0.toFixed(2)}–${r.t1.toFixed(2)} s` }),
        el('td', { text: b >= a ? `${a}–${b}` : 'outside the .txt' }),
        el('td', {}, field(r, 'scale_pct', { type: 'number', min: '10', max: '1000', step: '5', class: 'lite-opt-num' })),
        el('td', {}, field(r, 'smooth_window', { type: 'number', min: '0', step: '2', placeholder: 'off', class: 'lite-opt-num' })),
        el('td', {}, trim),
        el('td', {}, el('button', { class: 'btn light', type: 'button', text: '✕', title: 'Remove this region',
          onclick: () => { rs.splice(k, 1); regionsShown(side); } })));
    })))
    : el('div', { class: 'mini-note', text: 'No region yet.' }));
  const shapes = rs.map(r => ({ type: 'rect', xref: 'x', yref: 'paper', x0: r.t0, x1: r.t1, y0: 0, y1: 1,
    fillcolor: pal.orange, opacity: 0.18, line: { width: 0 }, layer: 'below' }));
  for (const k of ['PlotFile', 'PlotImu', 'PlotForce']) {
    const div = $(`liteOpt${S(side)}${k}`);
    if (div && div._fullLayout) window.Plotly.relayout(div, { shapes });
  }
}

async function generate(side) {
  const rs = edit[side].regions;
  if (!rs.length) { window.toast('Drag across the IMU plot to choose a region first.', 'warn'); return; }
  const btn = $(`liteOpt${S(side)}Generate`);
  btn.disabled = true;
  try {
    const regions = rs.map(r => ({ t0: r.t0, t1: r.t1, scale_pct: Number(r.scale_pct) || 100,
      smooth_window: r.smooth_window === '' ? null : Number(r.smooth_window), trim: !!r.trim }));
    const e = await post(`/api/optimize/runs/${state.shown}/edit`, { side, regions });
    edit[side].result = e;
    const res = $(`liteOpt${S(side)}Result`);
    res.hidden = false;
    $(`liteOpt${S(side)}ResultText`).textContent = `${e.name}: ${e.lines} lines, ${e.seconds.toFixed(3)} s `
      + `(was ${e.lines_in} lines, ${e.seconds_in.toFixed(3)} s). `
      + e.regions.map((r, k) => `Region ${k + 1}, lines ${r.line0}–${r.line1}: ${r.done.join(', ')} (${r.lines_in} → ${r.lines_out} lines).`).join(' ')
      + (e.limits ? ` Limits (shown, not enforced): ${e.limits}.` : ' Every limit passes.');
    const pal = palette(), tr = [];
    for (let j = 1; j <= 7; j++) {
      const c = pal.joints[j - 1];
      tr.push({ x: e.preview.after.t, y: e.preview.after[`j${j}`], name: `J${j}`, legendgroup: `j${j}`, mode: 'lines', line: { color: c, width: 1.6 } });
      tr.push({ x: e.preview.before.t, y: e.preview.before[`j${j}`], name: `J${j} original`, legendgroup: `j${j}`, showlegend: false,
        mode: 'lines', line: { color: c, width: 1, dash: 'dot' } });
    }
    const lay = layout(pal, 'deg', null);
    lay.xaxis.title.text = 's from the file’s start';
    await plot($(`liteOpt${S(side)}PlotEdit`), tr, lay);
  } catch (err) { tell(err); } finally { btn.disabled = false; }
}

function saveToPc(side) {
  const e = edit[side].result;
  if (!e) return;
  const a = el('a', { href: URL.createObjectURL(new Blob([e.content], { type: 'text/plain' })), download: e.name });
  document.body.append(a); a.click(); a.remove();
  setTimeout(() => URL.revokeObjectURL(a.href), 4000);
  window.toast(`${e.name} saved to the PC's Downloads.`, 'good');
}

async function uploadEdited(side) {
  const e = edit[side].result;
  if (!e) return;
  const slot = Number($(`liteOpt${S(side)}UpSlot`).value);
  if (!(Number.isInteger(slot) && slot >= 1 && slot <= 100)) { window.toast('The program ID is 1 to 100.', 'warn'); return; }
  const stage = stageOf(side);
  if (!stage) return;
  try {
    const up = await robotCall(`/api/robots/${side}/programs/upload`, { program_id: slot, name: e.name, content: e.content,
      pole_mm: stage.pole_mm, hand: stage.hand }, { what: `Uploading ${e.name}`, replacing: `program ${slot}` });
    if (up.unchanged) { window.toast(`Program ${slot} already holds ${e.name}.`, 'good'); return; }
    const j = await watchJob(up, (v) => status(`${S(side)}: ${jobLine(v)}`));
    if (j.state === 'done') {
      status(`${S(side)}: ${e.name} uploaded as program ${slot}, with pole ${stage.pole_mm} mm and hand ${handText(stage.hand)} saved with it.`);
      window.toast(`${e.name} uploaded to ${S(side)} program ${slot}.`, 'good');
      await refreshPrograms(side, true);
      const pick = $(`liteOptPick${S(side)}`);
      if (pick && [...pick.options].some(o => o.value === String(slot))) { pick.value = String(slot); pickShown(side); }
    }
    else { status(`${S(side)}: ${j.error || 'the upload did not finish'}`); window.toast(j.error || 'The upload did not finish.', 'error'); }
  } catch (err) { tell(err); }
}

// The pole and hand fields before the upload: prefilled with the ones the run was staged with; the operator's to change.
function stageFields(side, st) {
  const pole = $(`liteOpt${S(side)}UpPole`), hand = $(`liteOpt${S(side)}UpHand`);
  if (!pole || !hand) return;
  const h = st && Array.isArray(st.hand) ? st.hand : null;
  const exact = h && !handPreset(h) ? h : null;
  state.exactHand[side] = exact;
  hand.replaceChildren(el('option', { value: '', text: 'Choose…' }),
    exact ? el('option', { value: 'SETUP', text: `As the run had it (${exact.map(c => (c == null ? 'held' : c)).join(', ')})` }) : null,
    ...HAND_CHOICES.map(([v, n]) => el('option', { value: v, text: n })));
  hand.value = exact ? 'SETUP' : (h && handPreset(h)) || '';
  pole.value = st && st.pole_mm != null ? String(st.pole_mm) : '';
}

function stageOf(side) {
  const pole = $(`liteOpt${S(side)}UpPole`), hand = $(`liteOpt${S(side)}UpHand`);
  const p = Number(pole.value);
  if (pole.value === '' || !(p >= 0 && p <= 315)) { window.toast(`${S(side)}: enter the pole height, 0 to 315 mm.  What to do: type the pole height this file runs with, above Upload to controller.`, 'warn'); pole.focus(); return null; }
  if (!hand.value) { window.toast(`${S(side)}: choose the hand pose.  What to do: pick the hand pose this file runs with, above Upload to controller.`, 'warn'); hand.focus(); return null; }
  return { pole_mm: p, hand: hand.value === 'SETUP' ? state.exactHand[side] : hand.value };
}

const handText = (h) => (Array.isArray(h) ? h.map(c => (c == null ? 'held' : c)).join(', ') : h);

// ── install

export function installOptimize() {
  buildView();
  addNav();
  const show = window.showView;
  if (typeof show === 'function' && !show.liteOptimize) {
    const wrapped = function showView(v, btn) {
      const out = show.apply(this, arguments);
      if (v === 'optimize') {
        for (const side of ARMS) if (!state.programs[side].length) refreshPrograms(side, true);
        refreshRuns().then(() => { if (!state.shown && state.runs[0]) showRun(state.runs[0].id); });
      }
      return out;
    };
    wrapped.liteOptimize = true;
    window.showView = wrapped;
  }
}
