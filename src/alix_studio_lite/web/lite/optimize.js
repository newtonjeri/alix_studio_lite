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
const UPLOAD_SLOT = { left: 91, right: 91 };   // the first slot the files from this PC are sent to (then 92, 93…), unless set

// The three sections an Optimization run is made for (the user, 11 Dec), chosen at each run and kept with it.
const SECTIONS = ['S1 · Before opening the lid', 'S2 · Before opening the seat', 'S3 · After opening the seat'];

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

const state = { runs: [], shown: null, busy: false, programs: { left: [], right: [] }, data: null, exactHand: { left: null, right: null },
  up: { left: [], right: [] } };
const edit = { left: { regions: [], results: [] }, right: { regions: [], results: [] } };

// The IMU plot's scale, the same on every run so before and after compare (the user, 11 Dec): ± this many °/s; 0 is
// automatic. Kept on this PC.
const IMU_SCALE_KEY = 'liteOptImuScale';
function imuScale() {
  const v = Number(localStorage.getItem(IMU_SCALE_KEY) ?? 10);
  return Number.isFinite(v) && v >= 0 ? v : 10;
}
const imuRange = () => (imuScale() > 0 ? { range: [-imuScale(), imuScale()], autorange: false } : { autorange: true });
function imuScaleChosen(e) {
  const v = Number(e.target.value);
  if (!(Number.isFinite(v) && v >= 0 && v <= 200)) { e.target.value = String(imuScale()); window.toast('The IMU scale is 0 to 200 °/s (0: automatic).', 'warn'); return; }
  localStorage.setItem(IMU_SCALE_KEY, String(v));
  const r = imuRange();
  for (const side of ARMS) {
    const d = $(`liteOpt${S(side)}PlotImu`);
    if (d && d._fullLayout) window.Plotly.relayout(d, r.autorange ? { 'yaxis.autorange': true } : { 'yaxis.range': r.range, 'yaxis.autorange': false });
  }
}

// ── the page

function armCard(side) {
  const id = (k) => `liteOpt${S(side)}${k}`;
  const radio = (value, text, checked) => el('label', { class: 'lite-opt-choice' },
    el('input', { type: 'radio', name: id('Source'), value, checked, onchange: () => sourceShown(side) }), el('span', { text }));
  return el('div', { class: 'lite-opt-arm lite-opt-pick', id: id('Card') },
    el('div', { class: 'lite-opt-arm-head' },
      el('h3', { text: `${S(side)} arm` }),
      el('label', { class: 'lite-opt-use' }, el('input', { type: 'checkbox', id: id('Use'), checked: true,
        onchange: () => $(id('Card')).classList.toggle('lite-opt-off', !$(id('Use')).checked) }), el('span', { text: 'Run this arm' }))),
    el('div', { class: 'lite-opt-source' }, radio('stored', 'Stored program in the controller', true),
      radio('upload', 'Upload a .txt from this PC', false)),
    el('div', { id: id('Stored'), class: 'lite-opt-fields' },
      el('div', { class: 'mini-note', text: 'This arm runs its programs one after another, each with its own pole and hand '
        + 'staged first. Both arms start their first program together.' }),
      el('div', { class: 'lite-opt-prow lite-opt-phead' }, el('span', {}), el('span', {}), el('span', { text: 'Program' }),
        el('span', {}), el('span', {})),
      el('div', { id: id('List'), class: 'lite-opt-list' }),
      el('div', { class: 'lite-opt-actions' },
        el('button', { class: 'btn light', type: 'button', text: '＋ Add program', onclick: () => addRow(side) }),
        el('button', { class: 'btn light', type: 'button', text: '↻ Refresh', onclick: () => refreshPrograms(side) }))),
    el('div', { id: id('Upload'), class: 'lite-opt-fields', hidden: true },
      el('div', { class: 'field' }, el('label', { for: id('Files'), text: '.txt files to upload, then run in this order' }),
        el('input', { id: id('Files'), type: 'file', accept: '.txt', multiple: true, onchange: () => upRows(side) })),
      el('div', { id: id('UpTable'), class: 'lite-opt-regions' }),
      el('div', { class: 'lite-opt-actions' },
        el('button', { id: id('UploadOnly'), class: 'btn light', type: 'button', text: '⇧ Upload only',
          title: 'Send the files to their program numbers now, without running. The arm then lists them as stored programs.',
          onclick: () => uploadOnly(side) }))));
}

// Step 3, one arm's results: its numbers, notes and the three plots on one clock.
function armResults(side) {
  const id = (k) => `liteOpt${S(side)}${k}`;
  return el('div', { class: 'lite-opt-arm lite-opt-res', id: id('Res') },
    el('h3', { text: `${S(side)} arm` }),
    el('div', { id: id('Summary'), class: 'lite-opt-metrics' }),
    el('div', { id: id('Notes'), class: 'lite-opt-notes' }),
    el('div', { class: 'lite-opt-plot-title', text: 'Trajectory: the .txt’s joints (thick lines) and the joints the arm reached (thin lines)' }),
    el('div', { id: id('PlotFile'), class: 'lite-opt-plot' }),
    el('div', { class: 'lite-opt-plot-title', text: 'IMU: the base’s rotation rates and rocking' }),
    imuLegend(),
    el('div', { id: id('PlotImu'), class: 'lite-opt-plot' }),
    el('div', { id: id('Shakes'), class: 'lite-opt-shakes' }),
    el('div', { class: 'lite-opt-plot-title lite-opt-title-row' },
      el('span', { text: 'Force: the contact force on the hand (the sensor’s offsets and the hand’s weight taken out)' }),
      el('button', { class: 'lite-opt-info', type: 'button', text: 'ⓘ', title: 'What the force plot shows',
        'aria-label': 'What the force plot shows', 'aria-expanded': 'false', 'aria-controls': id('ForceInfo'),
        onclick: (e) => { const box = $(id('ForceInfo')); box.hidden = !box.hidden; e.currentTarget.setAttribute('aria-expanded', String(!box.hidden)); } })),
    forceInfo(id('ForceInfo')),
    forceLegend(),
    el('div', { id: id('PlotForce'), class: 'lite-opt-plot' }));
}

// Step 4, one arm's edit: regions, Generate, the updated file and its upload.
function armEdit(side) {
  const id = (k) => `liteOpt${S(side)}${k}`;
  return el('div', { id: id('Edit'), class: 'lite-opt-edit', hidden: true },
      el('h4', { text: `${S(side)} arm: edit the .txt` }),
      el('div', { class: 'mini-note', text: 'Drag across the IMU plot to choose a region of the run (the plots above are shaded). '
        + 'Then set what to do in it: Scale (100 % keeps the speed, 150 % slower, 50 % faster), Smooth (a moving mean over '
        + 'that many lines, odd, e.g. 51), Trim (the idle pauses taken out) and S profile (the path kept, the speed eased in and '
        + 'out: it starts at Ends % of the taught speed, rises in an S over Ramp % of the region to 100 %, and falls the same way '
        + 'at the end, so the acceleration and deceleration are gentler; choose the region\u2019s edges where the arm is nearly '
        + 'still). The region joins the rest of the file exactly.' }),
      el('div', { id: id('Regions'), class: 'lite-opt-regions' }),
      el('div', { class: 'lite-opt-actions' },
        el('button', { class: 'btn light', type: 'button', text: 'Clear regions', onclick: () => { edit[side].regions = []; regionsShown(side); } }),
        el('button', { id: id('Generate'), class: 'btn', type: 'button', text: 'Generate updated file', onclick: () => generate(side) })),
      el('div', { id: id('Results'), class: 'lite-opt-results' }));
}

// Simple legends, always shown above the IMU and force plots (the user, 12 Dec: "there is no legend for imu").
const legendRow = (items) => el('div', { class: 'lite-opt-legend' }, ...items.map(([sw, name, text]) =>
  el('span', {}, el('span', { class: `lite-opt-swatch ${sw}` }), el('b', { text: name }), text ? ` ${text}` : '')));
const imuLegend = () => legendRow([
  ['red thick', 'Rocking:', 'how much the base tilts (roll and pitch together). The one to watch.'],
  ['blue', 'Roll:', 'side to side'], ['orange', 'Pitch:', 'front to back'], ['green', 'Yaw:', 'turning'],
  ['red-dash', 'Shake bar:', '5 × the run’s still noise. Rocking above it is a shake.'],
  ['shade', 'Numbered:', 'the biggest shakes, listed under the plot.']]);
const forceLegend = () => legendRow([
  ['violet thick', 'Total force:', 'how hard the hand presses. The one to watch.'],
  ['red', 'Fx:', 'palm / back of hand'], ['green', 'Fy:', 'thumb / little-finger side'], ['blue', 'Fz:', 'along the fingers'],
  ['orange-dash', `${FORCE_FIRM_N} N:`, 'a firm push by hand'], ['red-dash', `${FORCE_WARN_N} N:`, 'firmer than a hand push'],
  ['none', 'Under about 2 N:', 'noise, not contact.']]);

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

const step = (n, title, ...kids) => el('div', { class: 'card lite-opt-step' },
  el('div', { class: 'lite-opt-step-h' }, el('span', { class: 'lite-opt-step-n', text: String(n) }), el('h3', { text: title })), ...kids);

// The page (the user, 12 Dec: "re organize this optimization page"): a top bar (section, the last 3 runs, Reset), then
// four steps: choose the programs, run both together, the results, edit and upload. It opens empty every time.
function buildView() {
  if ($('view-optimize')) return;
  const logs = $('view-logs');
  if (!logs) return;
  const sec = el('section', { id: 'view-optimize', class: 'view' },
    el('div', { class: 'section-head lite-opt-head' },
      el('h2', { text: 'Optimization' }),
      el('div', { class: 'lite-opt-top' },
        el('label', { for: 'liteOptSection', class: 'mini-note', text: 'Section' }),
        sectionSelect('liteOptSection'),
        el('span', { class: 'mini-note', text: 'Recent' }),
        el('span', { id: 'liteOptRecent', class: 'lite-opt-recent' }),
        el('label', { for: 'liteOptImuScale', class: 'mini-note', text: 'IMU scale ± °/s' }),
        el('input', { id: 'liteOptImuScale', type: 'number', min: '0', max: '200', step: '1', class: 'lite-opt-slot',
          value: String(imuScale()), title: 'The IMU plot’s scale on every run, so before and after compare. 0: automatic.',
          onchange: imuScaleChosen }),
        el('button', { id: 'liteOptPicture', class: 'btn light', type: 'button', text: '⇩ Save as picture',
          title: 'The run shown, both arms side by side, as one PNG to share', onclick: () => savePicture() }),
        el('button', { id: 'liteOptReset', class: 'btn light', type: 'button', text: '↺ Reset',
          title: 'Clear the plots, results and regions (the runs stay saved in the logs)', onclick: () => resetPage() }))),
    el('div', { id: 'liteOptSecHelp', class: 'mini-note lite-opt-sechelp',     // an id: kept by ng.js's help hiding
      text: 'Section = which cleaning part this run is for (S1 before lid · S2 before seat · S3 after seat). Saved with the run; '
        + 'Lite refills that section’s programs next time. It does not change the motion.' }),
    el('div', { id: 'liteOptStatus', class: 'lite-status', text: 'Choose a program for each arm, then Run both.' }),
    step(1, 'Choose each arm’s programs', el('div', { class: 'lite-opt-grid' }, ARMS.map(armCard))),
    step(2, 'Run both together',
      el('div', { class: 'lite-opt-actions' },
        el('button', { id: 'liteOptRun', class: 'btn green', type: 'button', text: '▶ Run both', onclick: () => runBoth() }),
        el('span', { id: 'liteOptSyncHelp', class: 'mini-note',
          text: 'Synced start: both arms go to their start first, then both programs begin together.' }))),
    step(3, 'Results',
      el('div', { id: 'liteOptResEmpty', class: 'mini-note', text: 'Empty until you run, or open one of the Recent runs above.' }),
      el('div', { id: 'liteOptRunSum', class: 'lite-opt-metrics', hidden: true }),
      el('div', { id: 'liteOptAllBox', class: 'lite-opt-actions', hidden: true },
        el('button', { class: 'btn', type: 'button', text: '＋ Make all shake regions (both arms)',
          title: 'A region around every numbered shake, on both arms, each with S profile on', onclick: () => makeAllRegions(ARMS) })),
      el('div', { id: 'liteOptResGrid', class: 'lite-opt-grid', hidden: true }, ARMS.map(armResults))),
    el('div', { class: 'card lite-opt-step lite-opt-step4' },
      el('div', { class: 'lite-opt-step-h' }, el('span', { class: 'lite-opt-step-n', text: '4' }), el('h3', { text: 'Edit and upload' })),
      el('div', { class: 'mini-note lite-opt-editnone', text: 'Opens when a result is shown.' }),
      el('div', { class: 'lite-opt-grid' }, ARMS.map(armEdit))));
  logs.after(sec);
}

// Reset (the user, 12 Dec): the page as it opens, empty; the runs stay saved in the logs.
function resetPage() {
  state.shown = null; state.data = null;
  for (const side of ARMS) {
    edit[side] = { regions: [], results: [] };
    for (const k of ['PlotFile', 'PlotImu', 'PlotForce']) {
      const d = $(`liteOpt${S(side)}${k}`);
      if (d) { if (window.Plotly) window.Plotly.purge(d); d.replaceChildren(); delete d._liteSel; delete d._liteBase; }
    }
    for (const k of ['Summary', 'Notes', 'Shakes', 'Regions', 'Results']) { const b = $(`liteOpt${S(side)}${k}`); if (b) b.replaceChildren(); }
    $(`liteOpt${S(side)}Edit`).hidden = true;
  }
  resultsShown(false);
  recentShown();
  status('Choose a program for each arm, then Run both.');
}

function resultsShown(on) {
  $('liteOptResEmpty').hidden = on; $('liteOptResGrid').hidden = !on; $('liteOptRunSum').hidden = !on;
  if (!on) $('liteOptAllBox').hidden = true;
}

function sectionSelect(id) {
  return el('select', { id, class: 'lite-opt-section', title: 'The section this run is for: its programs are filled in, and kept with the run',
    onchange: (e) => sectionChosen(e.target.value, id === 'liteOptPickSection' ? 'Pick' : '') },
    el('option', { value: '', text: 'Choose…' }), ...SECTIONS.map(v => el('option', { value: v, text: v })));
}

// Each section's programs, remembered (the user, 11 Dec: "how i map this things belongs to section 02?"): every RUN
// keeps the programs it ran for its section; choosing the section again fills both arms' lists with them. Kept in this
// browser, per project.
const SECTION_KEY = () => `liteOptSections:${ctx.pid || 'none'}`;
function sectionsKept() {
  try { return JSON.parse(localStorage.getItem(SECTION_KEY()) || '{}') || {}; } catch (_) { return {}; }
}
function keepSection(section, sides) {
  if (!section) return;
  const all = sectionsKept();
  all[section] = Object.fromEntries(ARMS.map(s => [s, sides[s] ? sides[s].programs.map(p => String(p.program)) : []]));
  try { localStorage.setItem(SECTION_KEY(), JSON.stringify(all)); } catch (_) { /* private window: not kept */ }
}
function sectionChosen(section, where) {
  const kept = section ? sectionsKept()[section] : null;
  const other = $(where === 'Pick' ? 'liteOptSection' : 'liteOptPickSection');
  if (other) other.value = section;                   // both cards on the same section
  if (!kept) {
    if (section) status(`${section}: no programs kept for it yet. Choose each arm's programs; RUN keeps them for ${section.split(' ')[0]}.`);
    return;
  }
  for (const side of ARMS) {
    const ids = kept[side] || [];
    for (const [listId, compare] of [[`liteOpt${S(side)}List`, true], [`liteOptPick${S(side)}List`, false]]) {
      const list = $(listId);
      if (!list) continue;
      list.replaceChildren();
      for (const id of ids.length ? ids : ['']) addRow(side, id, listId, compare);
    }
    const use = $(`liteOpt${S(side)}Use`), stored = document.querySelector(`input[name="liteOpt${S(side)}Source"][value="stored"]`);
    if (stored) { stored.checked = true; sourceShown(side); }
    if (use) { use.checked = ids.length > 0; $(`liteOpt${S(side)}Card`).classList.toggle('lite-opt-off', !use.checked); }
  }
  const say = ARMS.map(s => `${S(s)} ${(kept[s] || []).join(', ') || '—'}`).join(' · ');
  status(`${section}: its programs filled in (${say}). Check them, then RUN.`);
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
  try {
    const d = await get(`/api/robots/${side}/programs`);
    state.programs[side] = d.programs || [];
    for (const [k, compare] of [[`liteOpt${S(side)}List`, true], [`liteOptPick${S(side)}List`, false]]) {
      const list = $(k);
      if (!list) continue;
      if (!list.children.length) addRow(side, '', k, compare);
      for (const sel of list.querySelectorAll('select.lite-opt-prog')) fillProgramSelect(side, sel, sel.value);
    }
  } catch (err) { if (!quiet) tell(err); }
}

// Rows put in order by dragging their ⠿ handle (the user, 11 Dec: "add drag icon i just change the order"): the row is
// made draggable only while its handle is held, so the fields in it stay usable. ``onMove(from, to)``: the rows' indexes.
function grip(row) {
  return el('span', { class: 'lite-opt-grip', text: '⠿', title: 'Drag to change the order', 'aria-label': 'Drag to change the order',
    onmousedown: () => { row.draggable = true; }, onmouseup: () => { row.draggable = false; } });
}

function sortable(box, onMove) {
  if (!box || box._liteSort) return;
  box._liteSort = true;
  let from = null;
  const rows = () => [...box.children].filter(r => r.dataset.drag != null);
  box.addEventListener('dragstart', (e) => {
    const r = e.target.closest && e.target.closest('[data-drag]');
    if (!r || r.parentElement !== box) return;
    from = rows().indexOf(r);
    r.classList.add('lite-opt-dragging');
    e.dataTransfer.effectAllowed = 'move';
    e.dataTransfer.setData('text/plain', String(from));
  });
  box.addEventListener('dragover', (e) => {
    if (from == null) return;
    e.preventDefault();
    const r = e.target.closest && e.target.closest('[data-drag]');
    rows().forEach(x => x.classList.toggle('lite-opt-dropat', x === r));
  });
  box.addEventListener('drop', (e) => {
    if (from == null) return;
    e.preventDefault();
    const all = rows(), r = e.target.closest && e.target.closest('[data-drag]');
    const to = r && r.parentElement === box ? all.indexOf(r) : all.length - 1;
    if (to >= 0 && to !== from) onMove(from, to);
  });
  box.addEventListener('dragend', () => {
    for (const x of box.querySelectorAll('.lite-opt-dragging, .lite-opt-dropat, [draggable="true"]')) {
      x.classList.remove('lite-opt-dragging', 'lite-opt-dropat');
      x.draggable = false;
    }
    from = null;
  });
}

function moveRow(list, from, to) {
  const rows = [...list.children], node = rows[from];
  if (to > from) rows[to].after(node); else rows[to].before(node);
  numberRows(list);
}

// A section's programs on one arm (the user, 11 Dec): one row each, run in this order.
function fillProgramSelect(side, sel, value) {
  const ps = state.programs[side];
  sel.replaceChildren(el('option', { value: '', text: ps.length ? 'Choose a program…' : 'Refresh to list the programs' }),
    ...ps.map(p => el('option', { value: String(p.id),
      text: `${p.id} · ${p.name || '(no name)'}${p.stage ? ' · ' + p.stage.text : '  (pole and hand not known)'}` })));
  if (value && ps.some(p => String(p.id) === String(value))) sel.value = String(value);
}

function addRow(side, value = '', listId = `liteOpt${S(side)}List`, compare = true) {
  const list = $(listId);
  const sel = el('select', { class: 'lite-opt-prog', 'aria-label': `${S(side)} program` });
  fillProgramSelect(side, sel, value);
  const row = el('div', { class: 'lite-opt-prow', 'data-drag': '' });
  row.append(grip(row), el('span', { class: 'lite-opt-pnum' }), sel,
    compare ? cmpField() : el('span', {}),
    el('button', { class: 'btn light', type: 'button', text: '✕', title: 'Remove this program',
      onclick: () => { row.remove(); numberRows(list); } }));
  if (!compare) row.classList.add('lite-opt-prow-short');
  sortable(list, (a, b) => moveRow(list, a, b));
  list.append(row);
  numberRows(list);
  return row;
}

// A stored program's .txt to compare with (the user, 12 Dec: "why there is choose button here?"): hidden behind a small
// link, as it is needed only for a program Lite did not upload itself (Lite keeps a copy of every file it sends).
function cmpField() {
  const input = el('input', { type: 'file', accept: '.txt', class: 'lite-opt-cmp', hidden: true,
    'aria-label': 'Its .txt to compare with (only for a program Lite did not upload)' });
  const link = el('button', { class: 'lite-opt-cmplink', type: 'button', text: '＋ Compare file',
    title: 'Only for a program Lite did not upload itself (pendant, RealMan software, older Lite): its .txt, so the plots '
      + 'and Edit have the file. Programs Lite uploaded need nothing here.',
    onclick: () => { input.hidden = false; link.hidden = true; input.click(); } });
  return el('span', { class: 'lite-opt-cmpbox' }, link, input);
}

function numberRows(list) {
  [...list.children].forEach((r, k) => { r.querySelector('.lite-opt-pnum').textContent = `${k + 1}.`; });
}

// Several .txt files from this PC: one row each, with its program number, pole height and hand pose (saved with it).
function upRows(side) {
  const files = [...$(`liteOpt${S(side)}Files`).files];
  state.up[side] = files.map((f, k) => ({ file: f, slot: String(Math.min(100, UPLOAD_SLOT[side] + k)), pole: '', hand: '' }));
  drawUpRows(side);
}

function drawUpRows(side) {
  const rows = state.up[side], box = $(`liteOpt${S(side)}UpTable`);
  const field = (r, k, attrs) => el('input', { ...attrs, value: r[k], oninput: (e) => { r[k] = e.target.value; } });
  box.replaceChildren(rows.length ? el('table', { class: 'lite-opt-rtable' },
    el('thead', {}, el('tr', {}, ['', '', 'File', 'Program no.', 'Pole (mm)', 'Hand pose', ''].map(c => el('th', { text: c })))),
    el('tbody', {}, ...rows.map((r, k) => {
      const hand = el('select', { 'aria-label': `Hand pose for ${r.file.name}`, onchange: (e) => { r.hand = e.target.value; } },
        el('option', { value: '', text: 'Choose…' }), ...HAND_CHOICES.map(([v, n]) => el('option', { value: v, text: n })));
      hand.value = r.hand;
      const tr = el('tr', { 'data-drag': '' });
      tr.append(el('td', {}, grip(tr)),
        el('td', { text: `${k + 1}.` }),
        el('td', { text: r.file.name }),
        el('td', {}, field(r, 'slot', { type: 'number', min: '1', max: '100', step: '1', class: 'lite-opt-slot' })),
        el('td', {}, field(r, 'pole', { type: 'number', min: '0', max: '315', step: '1', class: 'lite-opt-slot' })),
        el('td', {}, hand),
        el('td', {}, el('button', { class: 'btn light', type: 'button', text: '✕', title: 'Leave this file out',
          onclick: () => { rows.splice(k, 1); drawUpRows(side); } })));
      return tr;
    }))) : el('div', { class: 'mini-note', text: 'Choose the .txt files: each gets a row for its program number, pole height and hand pose.' }));
  const body = box.querySelector('tbody');                 // a file keeps its own program number, pole and hand when moved
  sortable(body, (a, b) => { rows.splice(b, 0, rows.splice(a, 1)[0]); drawUpRows(side); });
  if (rows.length > 1) box.append(el('div', { class: 'mini-note', text: 'Drag ⠿ to change the order: the files run top to bottom.' }));
}

// ── RUN

const status = (t) => { const s = $('liteOptStatus'); if (s) s.textContent = t; };
const readText = (file) => file.text();

const fill = (msg) => Object.assign(new Error(msg), { hint: 'What to do: fill it in on the arm\u2019s card, then press RUN again.' });

async function planOf(side) {
  if (!$(`liteOpt${S(side)}Use`).checked) return null;
  const src = document.querySelector(`input[name="liteOpt${S(side)}Source"]:checked`)?.value || 'stored';
  const items = [];
  if (src === 'upload') {
    const rows = state.up[side];
    if (!rows.length) throw fill(`${S(side)}: choose the .txt files to upload, or untick Run this arm.`);
    for (const [k, r] of rows.entries()) {
      const slot = Number(r.slot), p = Number(r.pole), w = `${S(side)} file ${k + 1} (${r.file.name})`;
      if (!(Number.isInteger(slot) && slot >= 1 && slot <= 100)) throw fill(`${w}: the program number is 1 to 100.`);
      if (r.pole === '' || !(p >= 0 && p <= 315)) throw fill(`${w}: enter the pole height, 0 to 315 mm.`);
      if (!r.hand) throw fill(`${w}: choose the hand pose.`);
      items.push({ upload: true, slot, file_name: r.file.name, file_content: await readText(r.file), pole_mm: p, hand: r.hand });
    }
    const slots = items.map(x => x.slot);
    if (new Set(slots).size !== slots.length) throw fill(`${S(side)}: two files have the same program number.`);
    return { side, items };
  }
  for (const [k, row] of [...$(`liteOpt${S(side)}List`).children].entries()) {
    const program = row.querySelector('select').value;
    if (!program) throw fill(`${S(side)}: choose program ${k + 1} (↻ Refresh lists them), or remove its row.`);
    const cmp = row.querySelector('input[type=file]').files[0];
    items.push({ program, ...(cmp ? { file_name: cmp.name, file_content: await readText(cmp) } : {}) });
  }
  if (!items.length) throw fill(`${S(side)}: add a program (＋ Add program), or untick Run this arm.`);
  return { side, items };
}

async function uploadFirst(side, it) {
  status(`${S(side)}: sending ${it.file_name} as program ${it.slot}…`);
  const up = await robotCall(`/api/robots/${side}/programs/upload`, { program_id: it.slot, name: it.file_name,
    content: it.file_content, pole_mm: it.pole_mm, hand: it.hand }, { what: `Uploading ${it.file_name}`, replacing: `program ${it.slot}` });
  if (!up.unchanged) {
    const j = await watchJob(up, (v) => status(`${S(side)}: ${jobLine(v)}`));
    if (j.state !== 'done') throw Object.assign(new Error(`${S(side)}: ${j.error || 'the upload did not finish'}`), { hint: j.hint });
  }
  return { program: it.slot, file_name: it.file_name, file_content: it.file_content };
}

// Upload only (the user, 12 Dec): this arm's files sent to their programs, nothing run; the arm then on Stored with
// them in order, so Run both runs them without sending them again.
async function uploadOnly(side) {
  if (state.busy) return;
  const use = $(`liteOpt${S(side)}Use`), btn = $(`liteOpt${S(side)}UploadOnly`);
  state.busy = true; btn.disabled = true;
  const was = use.checked;
  try {
    use.checked = true;                                   // planOf reads only ticked arms
    const plan = await planOf(side);
    const slots = [];
    for (const it of plan.items) slots.push((await uploadFirst(side, it)).program);
    await refreshPrograms(side, true);
    const stored = document.querySelector(`input[name="liteOpt${S(side)}Source"][value="stored"]`);
    stored.checked = true; sourceShown(side);
    const list = $(`liteOpt${S(side)}List`);
    list.replaceChildren();
    for (const k of slots) addRow(side, String(k));
    status(`${S(side)}: uploaded as program${slots.length > 1 ? 's' : ''} ${slots.join(', ')}, each with its pole and hand. Nothing ran. Step 1 now lists them; press Run both when ready.`);
    window.toast(`${S(side)}: ${slots.length} file${slots.length > 1 ? 's' : ''} uploaded (programs ${slots.join(', ')}).`, 'good');
  } catch (err) {
    use.checked = was;
    status(say(err)); tell(err);
  } finally { state.busy = false; btn.disabled = false; }
}

const runBoth = () => runWith(async () => {
  const plans = (await Promise.all(ARMS.map(planOf))).filter(Boolean);
  if (!plans.length) throw new Error('Tick Run this arm for the LEFT arm, the RIGHT arm or both.');
  const sides = {};
  for (const p of plans) {                              // every upload done before anything moves
    const programs = [];
    for (const it of p.items) programs.push(it.upload ? await uploadFirst(p.side, it) : it);
    sides[p.side] = { programs };
  }
  return sides;
});

async function runWith(pick, sectionId = 'liteOptSection') {   // eslint-disable-line default-param-last
  if (state.busy) return;
  state.busy = true;
  const btns = ['liteOptRun'].map($).filter(Boolean);
  for (const b of btns) b.disabled = true;
  try {
    const sides = await pick();
    const section = ($(sectionId) && $(sectionId).value) || null;
    keepSection(section, sides);                        // this section's programs, for the next time it is chosen
    const body = { sides, pid: ctx.pid, section };
    const list = (s) => sides[s].programs.map(p => p.program).join(', ');
    const what = 'Running ' + Object.keys(sides).map(s => `${S(s)} program${sides[s].programs.length > 1 ? 's' : ''} ${list(s)}`).join(' and ')
      + (section ? ` (${section})` : '');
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
        } else if (/^stage_(left|right)(_\d+)?$/.test(err.code || '')) {
          const [, side, k] = /^stage_(left|right)(?:_(\d+))?$/.exec(err.code);
          const it = sides[side].programs[Number(k || 0)];
          const st = await stageDialog({ title: `${S(side)}: program ${it.program}`, arm: side, body: err.message });
          if (!st) throw Object.assign(new Error('Cancelled: nothing was sent to the robot.'), { code: 'cancelled' });
          Object.assign(it, { pole_mm: st.pole_mm, hand: st.hand });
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
  const arms = Object.entries(r.sides || {}).map(([s, v]) => (v.programs && v.programs.length > 1
    ? `${S(s)} ${v.programs.join(', ')}` : `${S(s)} ${v.program_id}${v.name ? ' ' + v.name : ''}`)).join(' + ');
  return `${r.started_local || r.id}${r.section ? ' · ' + r.section : ''} · ${arms}${r.state && r.state !== 'done' ? ` (${r.state})` : ''}`;
};

const RECENT_N = 3;   // the user, 12 Dec: "show last 2 or 3 records only"

async function refreshRuns() {
  try {
    const d = await get('/api/optimize/runs');
    state.runs = d.runs || [];
    recentShown();
  } catch (err) { tell(err); }
}

function recentShown() {
  const box = $('liteOptRecent');
  if (!box) return;
  const short = (r) => `${(r.started_local || r.id).slice(11, 16) || r.id}${r.section ? ' ' + r.section.split(' ')[0] : ''}${r.state && r.state !== 'done' ? ' ⚠' : ''}`;
  box.replaceChildren(...(state.runs.length ? state.runs.slice(0, RECENT_N).map(r => el('button', {
    class: `btn light lite-opt-chip${r.id === state.shown ? ' on' : ''}`, type: 'button', text: short(r), title: runLabel(r),
    onclick: () => showRun(r.id) })) : [el('span', { class: 'mini-note', text: 'none yet' })]));
}

// Save as picture (the user, 11 Dec: "the whole page at single view, easy to share"): the run shown as one PNG, LEFT and
// RIGHT side by side, each with its summary, notes, the three plots and any updated file's preview. Drawn on a canvas
// from the page's own text and Plotly's own picture of each plot, so no capture library is needed.
async function savePicture() {
  if (!state.shown) { window.toast('Run, or open a Recent run first: the picture is of the run shown.  What to do: pick a run, then press Save as picture.', 'warn'); return; }
  const btn = $('liteOptPicture');
  btn.disabled = true;
  try {
    const css = getComputedStyle(document.body);
    const bg = css.getPropertyValue('--bg').trim() || css.backgroundColor, ink = css.getPropertyValue('--ink').trim() || css.color;
    const muted = css.getPropertyValue('--muted').trim() || ink;
    const W = 1100, PAD = 28, GAP = 36, R = 2;              // one column's width, and 2× for a sharp picture
    const font = (px, bold) => `${bold ? '600 ' : ''}${px}px system-ui, -apple-system, 'Segoe UI', Roboto, sans-serif`;
    const lines = (g, text, width) => {                    // the text wrapped to ``width``
      const out = [];
      for (const para of String(text).split('\n')) {
        let cur = '';
        for (const w of para.split(/\s+/)) {
          const t = cur ? `${cur} ${w}` : w;
          if (g.measureText(t).width > width && cur) { out.push(cur); cur = w; } else cur = t;
        }
        out.push(cur);
      }
      return out;
    };
    const image = (src) => new Promise((ok, no) => { const im = new Image(); im.onload = () => ok(im); im.onerror = no; im.src = src; });

    async function column(side) {                          // one arm, drawn on a canvas of its own
      const c = document.createElement('canvas'), g = c.getContext('2d');
      c.width = W * R; c.height = 30000;
      g.scale(R, R);
      let y = 0;
      const text = (t, px, colour, bold, gapAfter = 6) => {
        g.font = font(px, bold); g.fillStyle = colour;
        for (const l of lines(g, t, W)) { y += px * 1.3; g.fillText(l, 0, y); }
        y += gapAfter;
      };
      const res = $(`liteOpt${S(side)}Res`), ed = $(`liteOpt${S(side)}Edit`);
      const card = { querySelectorAll: (q) => [...res.querySelectorAll(q), ...(ed.hidden ? [] : ed.querySelectorAll(q))] };
      text(`${S(side)} arm`, 22, ink, true, 10);
      const tiles = [...card.querySelectorAll(`#liteOpt${S(side)}Summary .lite-metric`)];
      for (const t of tiles) {
        g.font = font(13, false); const k = t.querySelector('.k').textContent;
        text(k, 13, muted, false, 0);
        text(t.querySelector('.v').textContent, 15, ink, true, 6);
      }
      for (const n of card.querySelectorAll(`#liteOpt${S(side)}Notes .mini-note`)) text(n.textContent, 13, muted, false, 2);
      y += 8;
      const plots = [...card.querySelectorAll('.lite-opt-plot')].filter(d => d._fullLayout && !d.closest('[hidden]'));
      for (const d of plots) {
        let t = d.previousElementSibling;                 // the plot's title (the force plot's ⓘ box sits between)
        while (t && !t.classList.contains('lite-opt-plot-title') && !t.classList.contains('lite-opt-plot')) t = t.previousElementSibling;
        const title = t && t.classList.contains('lite-opt-plot-title') ? t.textContent.replace('ⓘ', '').trim() : '';
        const res = d.closest('.lite-opt-result');
        if (res) {                                         // an updated file: its name and what was done
          const h = res.querySelector('h5'); if (h) text(h.textContent, 16, ink, true, 2);
          const st = res.querySelector('.lite-status'); if (st) text(st.textContent, 13, ink, false, 4);
        }
        if (title) text(title, 14, ink, true, 4);
        const h = Math.max(260, Math.round(d.getBoundingClientRect().height) || 320);
        const im = await image(await window.Plotly.toImage(d, { format: 'png', width: W, height: h, scale: R }));
        g.drawImage(im, 0, y, W, h);
        y += h + 14;
      }
      return { c, h: y };
    }

    const sides = ARMS.filter(s => ((state.data && state.data.arms) || {})[s]);
    const cols = [];
    for (const s of sides) cols.push(await column(s));
    const shownRun = state.runs.find(r => r.id === state.shown), runText = shownRun ? runLabel(shownRun) : state.shown;
    const headH = 86, H = headH + Math.max(...cols.map(x => x.h)) + PAD;
    const out = document.createElement('canvas'), g = out.getContext('2d');
    out.width = (PAD * 2 + W * cols.length + GAP * (cols.length - 1)) * R; out.height = H * R;
    g.scale(R, R);
    g.fillStyle = bg; g.fillRect(0, 0, out.width, out.height);
    g.fillStyle = ink; g.font = font(26, true); g.fillText('ALIX Studio Lite · Optimization', PAD, PAD + 22);
    g.fillStyle = muted; g.font = font(15, false);
    g.fillText(`${runText}   ·   saved ${new Date().toLocaleString()}`, PAD, PAD + 50);
    cols.forEach((x, k) => g.drawImage(x.c, 0, 0, W * R, x.h * R, PAD + k * (W + GAP), headH, W, x.h));
    const blob = await new Promise(ok => out.toBlob(ok, 'image/png'));
    const name = `optimization_${String(state.shown).replace(/[^\w.-]+/g, '_')}.png`;
    const a = el('a', { href: URL.createObjectURL(blob), download: name });
    document.body.append(a); a.click(); a.remove();
    setTimeout(() => URL.revokeObjectURL(a.href), 4000);
    window.toast(`${name} saved to the PC's Downloads.`, 'good');
  } catch (err) { tell(err); } finally { btn.disabled = false; }
}

const metric = (k, v) => el('div', { class: 'lite-metric' }, el('div', { class: 'k', text: k }), el('div', { class: 'v', text: v }));

async function showRun(id) {
  state.shown = id;
  recentShown();
  status('Loading the run (a run opened for the first time takes about half a minute)…');
  try {
    const [d] = await Promise.all([get(`/api/optimize/runs/${id}`), loadPlotly()]);
    if (state.shown !== id) return;
    state.data = d;
    resultsShown(true);
    for (const side of ARMS) { edit[side] = { regions: [], results: [] }; await drawArm(side, d); }
    runSummary(d);
    const r = d.meta || {};
    status(`Run ${r.started_local || id}${r.state && r.state !== 'done' ? ` (${r.state})` : ''}.${(d.notes || []).length ? ' ' + d.notes.join(' ') : ''}`);
  } catch (err) { status(say(err)); tell(err); }
}

// The run's own numbers above both arms: how far apart the arms' programs began to play (the synced start), the section.
function runSummary(d) {
  const box = $('liteOptRunSum'), a = d.arms || {};
  const start = (s) => { const f = ((a[s] || {}).files || [])[0]; return f && f.match ? f.match.start_s : null; };
  const t = ARMS.map(start);
  const tiles = [];
  if (t.every(v => v != null)) tiles.push(metric('Programs began to play', `${Math.abs(t[0] - t[1]).toFixed(2)} s apart`
    + (Math.abs(t[0] - t[1]) > 0.05 ? ` (${t[0] < t[1] ? 'RIGHT' : 'LEFT'} later)` : '')));
  const m = d.meta || {};
  if (m.section) tiles.push(metric('Section', m.section));
  tiles.push(metric('Start', m.sync ? (m.sync.ready && m.sync.ready.length === Object.keys(m.sides || {}).length ? 'synced'
    : 'partly synced (a first point not known)') : 'not synced (run before 12 Dec)'));
  box.replaceChildren(...tiles);
  const sk = d.imu && d.imu.shake;
  $('liteOptAllBox').hidden = !(sk && sk.top.length && ARMS.some(s => filesOf(a[s]).some(x => x.file && x.file.placed)));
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
  const f = a.force, i = d.imu, files = filesOf(a);
  const rows = m ? (m.programs || [m]) : [];
  const fmatch = files.filter(x => x.match);
  id('Summary').replaceChildren(
    metric(rows.length > 1 ? 'Programs, in order' : 'Program', rows.length
      ? rows.map(r => `${r.program_id}${r.program_name ? ' · ' + r.program_name : ''}`).join(' → ') : '—'),
    metric('Pole, hand', rows.length ? rows.map(r => r.stage_text || (r.stage && r.stage.pole_mm != null ? `pole ${r.stage.pole_mm} mm` : '—')).join(' → ') : '—'),
    metric('Peak contact force', f ? `${f.peak_n} N` : '—'),
    metric('Hand’s weight (fitted)', f ? `${f.hand_weight_n} N` : '—'),
    metric('Follows the .txt', fmatch.length ? fmatch.map(x => `${fmatch.length > 1 ? x.program_id + ': ' : ''}${x.match.median_deg}° median, ${x.match.p95_deg}° p95`).join('; ') : '—'),
    metric('IMU peak rocking', i ? `${i.peak_rock} °/s` : '—'));
  id('Notes').replaceChildren(...(a.notes || []).map(n => el('div', { class: 'mini-note', text: n })));
  const end = Math.max(a.feed ? a.feed.t[a.feed.t.length - 1] : 0, ...files.map(x => x.file.t[x.file.t.length - 1]));
  const range = end > 0 ? [Math.min(0, ...files.map(x => x.file.t[0])), end] : null;

  const tr = [];
  for (let j = 1; j <= 7; j++) {
    const c = pal.joints[j - 1];
    files.forEach((x, n) => tr.push({ x: x.file.t, y: x.file[`j${j}`], name: `J${j}`, legendgroup: `j${j}`, showlegend: n === 0,
      mode: 'lines', line: { color: c, width: 2.6 } }));
    if (a.feed) tr.push({ x: a.feed.t, y: a.feed[`j${j}`], name: `J${j} reached`, legendgroup: `j${j}`, showlegend: !files.length, mode: 'lines',
      line: { color: c, width: 1.1 }, opacity: files.length ? 0.85 : 1 });
  }
  const lay0 = layout(pal, 'deg', range);
  if (files.length > 1) {                                // each program's start named on the plot
    lay0.annotations = fmatch.map(x => ({ x: x.match.start_s, y: 1, yref: 'paper', yanchor: 'bottom', xanchor: 'left', showarrow: false,
      text: `▶ ${x.program_id}`, font: { size: 10, color: pal.ink } }));
    lay0.shapes = fmatch.map(x => ({ type: 'line', xref: 'x', yref: 'paper', x0: x.match.start_s, x1: x.match.start_s, y0: 0, y1: 1,
      line: { color: pal.line, width: 1, dash: 'dot' } }));
    lay0.margin = { ...lay0.margin, t: 22 };
  }
  await plot(divs[0], tr, tr.length ? lay0 : 'No trajectory: no .txt and no feed for this arm.');
  divs[0]._liteBase = lay0.shapes || [];                 // kept under the regions' shading (regionsShown)

  const im = i ? [
    { x: i.t, y: i.roll, name: 'roll rate', mode: 'lines', line: { color: pal.blue, width: 1 } },
    { x: i.t, y: i.pitch, name: 'pitch rate', mode: 'lines', line: { color: pal.orange, width: 1 } },
    { x: i.t, y: i.yaw, name: 'yaw rate', mode: 'lines', line: { color: pal.green, width: 1 } },
    { x: i.t, y: i.rock, name: 'rocking', mode: 'lines', line: { color: pal.red, width: 1.6 } },
  ] : [];
  const sk = i && i.shake;
  if (sk) {
    const tEnd = i.t[i.t.length - 1];
    im.push({ x: [i.t[0], tEnd], y: [sk.bar, sk.bar], name: 'shake bar', mode: 'lines', hoverinfo: 'skip',
      line: { color: pal.red, width: 1.4, dash: 'dash' } });
    if (sk.top.length) im.push({ x: sk.top.map(p => p.t), y: sk.top.map(p => p.peak), name: 'biggest shakes', mode: 'markers+text',
      text: sk.top.map(p => String(p.n)), textposition: 'top center', textfont: { size: 12, color: pal.ink },
      marker: { size: 9, color: pal.red },
      hovertemplate: sk.top.map(p => `shake ${p.n}: ${p.peak} °/s at %{x:.2f} s<extra></extra>`) });
  }
  const layImu = layout(pal, '°/s', range);
  Object.assign(layImu.yaxis, imuRange());                // one scale for every run (the IMU scale field at the top)
  await plot(divs[1], im, im.length ? { ...layImu, dragmode: 'select', selectdirection: 'h' }
    : ((d.notes || []).find(n => /IMU/.test(n)) || 'The IMU was not recorded with this run.'));
  if (im.length && !divs[1]._liteSel) {
    divs[1]._liteSel = true;
    divs[1].on('plotly_selected', (ev) => {
      const x = ev && ev.range && ev.range.x;
      if (!x) return;
      edit[side].regions.push({ t0: Math.min(x[0], x[1]), t1: Math.max(x[0], x[1]), scale_pct: 100, smooth_window: '', trim: false, s_profile: false, s_ramp_pct: S_RAMP, s_edge_pct: S_ENDS });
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
  const shade = sk ? sk.top.map(p => ({ type: 'rect', xref: 'x', yref: 'paper', x0: p.t0 - 0.05, x1: p.t1 + 0.05, y0: 0, y1: 1,
    fillcolor: pal.red, opacity: 0.12, line: { width: 0 }, layer: 'below' })) : [];
  divs[0]._liteBase = [...(divs[0]._liteBase || []), ...shade];
  divs[1]._liteBase = shade; divs[2]._liteBase = shade;
  shakesShown(side, sk, files.some(x => x.file.placed));
  linkZoom(divs.filter(x => x._fullLayout));
  id('Edit').hidden = !(files.some(x => x.file.placed) && i);
  id('Results').replaceChildren();
  regionsShown(side);
}

// ── Phase 2: regions on the IMU plot, edited, saved to the PC or uploaded

// An arm's files on the run's clock: every program's (UI 2.33), or the one file of an older run.
const filesOf = (a) => (a && (a.files || (a.file ? [{ file: a.file, match: a.match, index: 0 }] : []))) || [];

function fileAt(side, t) {
  const a = state.data && state.data.arms[side];
  return filesOf(a).find(x => x.match && t >= x.match.start_s && t <= x.match.start_s + 0.005 * (x.match.lines - 1)) || null;
}

function regionsShown(side) {
  const box = $(`liteOpt${S(side)}Regions`);
  if (!box) return;
  const rs = edit[side].regions;
  const pal = palette();
  const many = filesOf(state.data && state.data.arms[side]).length > 1;
  const field = (r, k, attrs) => el('input', { ...attrs, value: r[k] === '' ? '' : String(r[k]),
    oninput: (e) => { r[k] = attrs.type === 'checkbox' ? e.target.checked : e.target.value; } });
  box.replaceChildren(rs.length ? el('table', { class: 'lite-opt-rtable' },
    el('thead', {}, el('tr', {}, ['Region', 'Lines of the .txt', 'Scale %', 'Smooth (lines)', 'Trim', 'S profile: on · Ramp % · Ends %', ''].map(c => el('th', { text: c })))),
    el('tbody', {}, ...rs.map((r, k) => {
      const fa = fileAt(side, (r.t0 + r.t1) / 2), mt = fa && fa.match;
      const a = mt ? Math.max(1, Math.round((r.t0 - mt.start_s) / 0.005) + 1) : 0;
      const b = mt ? Math.min(mt.lines, Math.round((r.t1 - mt.start_s) / 0.005) + 1) : -1;
      const trim = el('input', { type: 'checkbox', checked: r.trim, onchange: (e) => { r.trim = e.target.checked; } });
      return el('tr', {},
        el('td', { text: `${k + 1}: ${r.t0.toFixed(2)}–${r.t1.toFixed(2)} s` }),
        el('td', { text: b >= a ? `${many ? `program ${fa.program_id}: ` : ''}${a}–${b}` : 'outside the .txt' }),
        el('td', {}, field(r, 'scale_pct', { type: 'number', min: '10', max: '1000', step: '5', class: 'lite-opt-num' })),
        el('td', {}, field(r, 'smooth_window', { type: 'number', min: '0', step: '2', placeholder: 'off', class: 'lite-opt-num' })),
        el('td', {}, trim),
        el('td', { class: 'lite-opt-scell' }, sProfile(r)),
        el('td', {}, el('button', { class: 'btn light', type: 'button', text: '✕', title: 'Remove this region',
          onclick: () => { rs.splice(k, 1); regionsShown(side); } })));
    })))
    : el('div', { class: 'mini-note', text: 'No region yet.' }));
  const shapes = rs.map(r => ({ type: 'rect', xref: 'x', yref: 'paper', x0: r.t0, x1: r.t1, y0: 0, y1: 1,
    fillcolor: pal.orange, opacity: 0.18, line: { width: 0 }, layer: 'below' }));
  for (const k of ['PlotFile', 'PlotImu', 'PlotForce']) {
    const div = $(`liteOpt${S(side)}${k}`);
    if (div && div._fullLayout) window.Plotly.relayout(div, { shapes: [...(div._liteBase || []), ...shapes] });
  }
}

// The biggest shakes, under the IMU plot: each with Make region, the shake's stretch widened to where the arm is nearly
// still before and after it (so an S profile there makes no speed jump), on the program's .txt that ran then.
const STILL_DEG_S = 3;          // a joint slower than this counts as nearly still (the file's own speed)
const STILL_SEARCH_S = 6;       // how far before and after a shake the still moments are looked for

function shakesShown(side, sk, placed) {
  const box = $(`liteOpt${S(side)}Shakes`);
  if (!box) return;
  if (!sk || !sk.top.length) { box.replaceChildren(sk ? el('div', { class: 'mini-note', text: 'No shake above the bar in this run.' }) : ''); return; }
  box.replaceChildren(placed ? el('div', { class: 'lite-opt-actions' },
      el('button', { class: 'btn light', type: 'button', text: `＋ Make all ${sk.top.length} regions (${S(side)})`,
        title: 'A region around every shake below, each with S profile on', onclick: () => makeAllRegions([side]) })) : '',
    el('div', { class: 'lite-opt-shakes-h', text: `Biggest shakes (bar ${sk.bar} °/s = ${sk.bar_x} × the still noise ${sk.floor} °/s; the IMU is the whole robot’s, so both arms show the same shakes)` }),
    ...sk.top.map(p => el('div', { class: 'lite-opt-shake' },
      el('span', { class: 'lite-opt-shake-n', text: String(p.n) }),
      el('span', { text: `${p.peak} °/s at ${p.t.toFixed(1)} s` }),
      el('span', { class: 'mini-note', text: `shaking ${p.t0.toFixed(1)}–${p.t1.toFixed(1)} s` }),
      placed ? el('button', { class: 'btn light', type: 'button', text: 'Make region', onclick: () => shakeRegion(side, p) }) : null)));
}

function shakeRegion(side, p, quiet = false) {
  const fa = fileAt(side, p.t);
  if (!fa && quiet) return 'outside';
  if (!fa) { window.toast(`${S(side)}: shake ${p.n} at ${p.t.toFixed(1)} s is outside every program’s .txt of this arm (it may come from the other arm).`, 'warn'); return; }
  const f = fa.file, t = f.t, n = t.length, sp = new Array(n).fill(0);
  for (let k = 1; k < n; k++) {
    const dt = Math.max(1e-3, t[k] - t[k - 1]);
    let v = 0;
    for (let j = 1; j <= 7; j++) if (f[`j${j}`]) v = Math.max(v, Math.abs(f[`j${j}`][k] - f[`j${j}`][k - 1]) / dt);
    sp[k] = v;
  }
  const still = (k) => { let v = 0, c = 0; for (let q = Math.max(1, k - 3); q <= Math.min(n - 1, k + 3); q++) { v += sp[q]; c++; } return v / c < STILL_DEG_S; };
  const at = (x) => { let k = 0; while (k < n - 1 && t[k] < x) k++; return k; };
  let a = at(p.t0), b = at(p.t1), found0 = false, found1 = false;
  for (let k = a; k >= 0 && t[k] >= p.t0 - STILL_SEARCH_S; k--) if (still(k)) { a = k; found0 = true; break; }
  for (let k = b; k < n && t[k] <= p.t1 + STILL_SEARCH_S; k++) if (still(k)) { b = k; found1 = true; break; }
  if (!found0) a = Math.max(0, at(p.t0)); if (!found1) b = Math.min(n - 1, at(p.t1));
  const r = { t0: t[a], t1: t[b], scale_pct: 100, smooth_window: '', trim: false, s_profile: true, s_ramp_pct: S_RAMP, s_edge_pct: S_ENDS };
  const rs = edit[side].regions;
  if (rs.some(o => r.t0 <= o.t1 && o.t0 <= r.t1)) { if (quiet) return 'overlap'; window.toast(`${S(side)}: shake ${p.n}’s region overlaps a region already chosen. Remove that one first.`, 'warn'); return; }
  rs.push(r); rs.sort((x, y) => x.t0 - y.t0);
  if (quiet) return found0 && found1 ? 'made' : 'made-edge';
  regionsShown(side);
  window.toast(`${S(side)}: region ${r.t0.toFixed(2)}–${r.t1.toFixed(2)} s made around shake ${p.n}, S profile on`
    + (found0 && found1 ? ' (from where the arm is nearly still before to after it).' : '. The arm was not still near one edge: the S profile will warn there; drag the region yourself if needed.'), found0 && found1 ? 'good' : 'warn');
  const ed = $(`liteOpt${S(side)}Regions`); if (ed) ed.scrollIntoView({ block: 'nearest', behavior: 'smooth' });
}

// Make all regions (the user, 12 Dec: "add one option for both charts add all regions"): a region around every one of the
// biggest shakes, on each arm given, where the shake falls in that arm's .txt; a shake whose stretch is already in a
// region (two shakes close together widen to the same still points) is counted as covered.
function makeAllRegions(sides) {
  const sk = state.data && state.data.imu && state.data.imu.shake;
  const parts = [];
  let edge = 0;
  for (const side of sides) {
    const a = ((state.data && state.data.arms) || {})[side];
    if (!a || !filesOf(a).some(x => x.file && x.file.placed) || !sk) continue;
    const n = { made: 0, outside: 0, overlap: 0 };
    for (const p of sk.top) {
      const v = shakeRegion(side, p, true);
      if (v === 'made-edge') { n.made++; edge++; } else if (v) n[v]++;
    }
    regionsShown(side);
    parts.push(`${S(side)}: ${n.made} made` + (n.overlap ? `, ${n.overlap} already in a region` : '')
      + (n.outside ? `, ${n.outside} outside its .txt` : ''));
  }
  if (!parts.length) { window.toast('No run with shakes on a placed .txt is shown.', 'warn'); return; }
  window.toast(`${parts.join(' · ')}. Each has S profile on (Ramp ${S_RAMP} %, Ends ${S_ENDS} %): check them in step 4, then Generate.`
    + (edge ? ` ${edge} region(s) end where the arm still moves: the S profile warns there.` : ''), edge ? 'warn' : 'good');
  const ed = document.querySelector('.lite-opt-step4'); if (ed) ed.scrollIntoView({ block: 'start', behavior: 'smooth' });
}

// S profile (the user, 12 Dec): ease the region in and out. On, the ramp (% of the region at each end) and the speed at
// the region's two ends (% of the taught speed); the ramp's numbers are shown as the speed steps it gives.
const S_RAMP = 15, S_ENDS = 30;   // the defaults (the user, 12 Dec: 25 / 10 made the regions very slow)
function sProfile(r) {
  const num = (k, min, max, label) => el('input', { type: 'number', min, max, step: '5', class: 'lite-opt-num lite-opt-snum',
    value: String(r[k]), disabled: !r.s_profile, title: label, 'aria-label': label, oninput: (e) => { r[k] = e.target.value; show(); } });
  const ramp = num('s_ramp_pct', '5', '50', 'S profile ramp: % of the region at each end');
  const ends = num('s_edge_pct', '5', '100', 'S profile: speed at the region\u2019s ends, % of the taught speed');
  const steps = el('div', { class: 'mini-note lite-opt-ssteps' });
  function show() {
    const e = Math.min(100, Math.max(5, Number(r.s_edge_pct) || S_ENDS)), rp = Math.min(50, Math.max(1, Number(r.s_ramp_pct) || S_RAMP));
    const v = [0, 0.15, 0.3, 0.5, 0.7, 0.85, 1].map(x => Math.round(e + (100 - e) * (0.5 - 0.5 * Math.cos(Math.PI * x))));
    let sum = 0;                                     // the region's time factor: the mean of 1 / speed (as the server does)
    for (let k = 0; k < 400; k++) {
      const x = (k + 0.5) / 400, d = Math.min(1, Math.min(x, 1 - x) / (rp / 100));
      sum += 1 / (e / 100 + (1 - e / 100) * (0.5 - 0.5 * Math.cos(Math.PI * d)));
    }
    const f = sum / 400, extra = (r.t1 - r.t0) * (f - 1);
    steps.textContent = r.s_profile ? `speed %: ${v.join(', ')} … 100 … ${v.slice().reverse().join(', ')}  ·  region ≈ ${f.toFixed(2)}× longer (+${extra.toFixed(1)} s)` : '';
  }
  const on = el('input', { type: 'checkbox', checked: !!r.s_profile, 'aria-label': 'S profile on',
    onchange: (e) => { r.s_profile = e.target.checked; ramp.disabled = ends.disabled = !r.s_profile; show(); } });
  show();
  return el('div', {}, el('div', { class: 'lite-opt-srow' }, on, ramp, ends), steps);
}

// Generate: one updated file for each program the regions lie in (the user, 11 Dec: regions in programs 92 and 93 of a
// section), each in a card of its own with its preview, its pole and hand, its program number, Save to PC and Upload.
async function generate(side) {
  const rs = edit[side].regions;
  if (!rs.length) { window.toast('Drag across the IMU plot to choose a region first.', 'warn'); return; }
  const groups = new Map();                              // program index → its regions, in the order chosen
  for (const r of rs) {
    const fa = fileAt(side, (r.t0 + r.t1) / 2);
    if (!fa) {
      window.toast(`${S(side)}: region ${rs.indexOf(r) + 1} lies outside every program’s .txt.  What to do: remove it, or drag it where a program’s thick lines are drawn.`, 'warn');
      return;
    }
    if (!groups.has(fa.index)) groups.set(fa.index, []);
    groups.get(fa.index).push(r);
  }
  const btn = $(`liteOpt${S(side)}Generate`), box = $(`liteOpt${S(side)}Results`);
  btn.disabled = true;
  box.replaceChildren();
  edit[side].results = [];
  try {
    for (const [index, list] of groups) {
      const regions = list.map(r => ({ t0: r.t0, t1: r.t1, scale_pct: Number(r.scale_pct) || 100,
        smooth_window: r.smooth_window === '' ? null : Number(r.smooth_window), trim: !!r.trim,
        s_profile: !!r.s_profile, s_ramp_pct: Number(r.s_ramp_pct) || S_RAMP, s_edge_pct: Number(r.s_edge_pct) || S_ENDS }));
      const e = await post(`/api/optimize/runs/${state.shown}/edit`, { side, regions, index });
      edit[side].results.push(e);
      const card = resultCard(side, e, groups.size > 1);
      box.append(card);
      await drawPreview(card.querySelector('.lite-opt-plot'), e);
    }
  } catch (err) { tell(err); } finally { btn.disabled = false; }
}

function resultCard(side, e, many) {
  const pole = el('input', { type: 'number', min: '0', max: '315', step: '1', class: 'lite-opt-slot', 'aria-label': 'Pole height (mm)' });
  const hand = el('select', { 'aria-label': 'Hand pose' });
  const slot = el('input', { type: 'number', min: '1', max: '100', step: '1', class: 'lite-opt-slot', 'aria-label': 'Program ID',
    value: e.program_id ? String(e.program_id) : '' });
  const card = el('div', { class: 'lite-opt-result' },
    many ? el('h5', { text: `Program ${e.program_id}` }) : null,
    el('div', { class: 'lite-status', text: `${e.name}: ${e.lines} lines, ${e.seconds.toFixed(3)} s `
      + `(was ${e.lines_in} lines, ${e.seconds_in.toFixed(3)} s). `
      + e.regions.map((r, k) => `Region ${k + 1}, lines ${r.line0}–${r.line1}: ${r.done.join(', ')} (${r.lines_in} → ${r.lines_out} lines).`).join(' ')
      + (e.limits ? ` Limits (shown, not enforced): ${e.limits}.` : ' Every limit passes.') }),
    el('div', { class: 'lite-opt-plot-title', text: 'Updated .txt (thick lines) and the original (thin, faint lines), each on its own time' }),
    el('div', { class: 'lite-opt-plot' }),
    el('div', { class: 'lite-opt-actions lite-opt-stage' },
      el('span', { class: 'mini-note', text: 'Pole height (mm, 0 to 315)' }), pole, el('span', { class: 'mini-note', text: 'Hand pose' }), hand),
    el('div', { class: 'mini-note', text: 'The pole height and hand pose this file runs with. They are saved with the program '
      + 'on Upload, and Lite stages them before each run of it (Run both, Run Stored).' }),
    el('div', { class: 'lite-opt-actions' },
      el('button', { class: 'btn', type: 'button', text: '⇩ Save to PC', onclick: () => saveToPc(e) }),
      el('span', { class: 'mini-note', text: 'Program ID' }), slot,
      el('button', { class: 'btn green', type: 'button', text: '⇧ Upload to controller', onclick: () => uploadEdited(side, e, card) })));
  card._f = { pole, hand, slot, exact: null };
  stageFields(card, e.stage);
  return card;
}

async function drawPreview(div, e) {
  const pal = palette(), tr = [];
  for (let j = 1; j <= 7; j++) {
    const c = pal.joints[j - 1];
    tr.push({ x: e.preview.after.t, y: e.preview.after[`j${j}`], name: `J${j}`, legendgroup: `j${j}`, mode: 'lines', line: { color: c, width: 2.4 } });
    tr.push({ x: e.preview.before.t, y: e.preview.before[`j${j}`], name: `J${j} original`, legendgroup: `j${j}`, showlegend: false,
      mode: 'lines', line: { color: c, width: 1.1 }, opacity: 0.5 });
  }
  const lay = layout(pal, 'deg', null);
  lay.xaxis.title.text = 's from the file’s start';
  await plot(div, tr, lay);
}

function saveToPc(e) {
  const a = el('a', { href: URL.createObjectURL(new Blob([e.content], { type: 'text/plain' })), download: e.name });
  document.body.append(a); a.click(); a.remove();
  setTimeout(() => URL.revokeObjectURL(a.href), 4000);
  window.toast(`${e.name} saved to the PC's Downloads.`, 'good');
}

async function uploadEdited(side, e, card) {
  const slot = Number(card._f.slot.value);
  if (!(Number.isInteger(slot) && slot >= 1 && slot <= 100)) { window.toast('The program ID is 1 to 100.', 'warn'); return; }
  const stage = stageOf(side, card);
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
      intoStep1(side, e.program_id, slot);
    }
    else { status(`${S(side)}: ${j.error || 'the upload did not finish'}`); window.toast(j.error || 'The upload did not finish.', 'error'); }
  } catch (err) { tell(err); }
}

// The uploaded program into step 1 (the user, 12 Dec: no second run card): the arm on Stored, its list the programs
// the run shown ran, with the edited one's row now on the program it was uploaded to; the next Run both uses it.
function intoStep1(side, fromPid, slot) {
  const ran = (((state.data || {}).meta || {}).sides || {})[side];
  const ids = (ran && ran.programs ? ran.programs.map(p => String(p.program_id)) : []);
  const k = ids.indexOf(String(fromPid));
  if (k >= 0) ids[k] = String(slot); else if (!ids.includes(String(slot))) ids.push(String(slot));
  const stored = document.querySelector(`input[name="liteOpt${S(side)}Source"][value="stored"]`);
  if (stored) { stored.checked = true; sourceShown(side); }
  const list = $(`liteOpt${S(side)}List`);
  list.replaceChildren();
  for (const id of ids) addRow(side, id);
  const use = $(`liteOpt${S(side)}Use`);
  if (use && !use.checked) { use.checked = true; $(`liteOpt${S(side)}Card`).classList.remove('lite-opt-off'); }
  window.toast(`${S(side)}: step 1 now runs ${ids.join(', ')} (program ${slot} is the updated file).`, 'good');
}

// A result card's pole and hand fields: prefilled with the ones its program ran with; the operator's to change.
function stageFields(card, st) {
  const { pole, hand } = card._f;
  const h = st && Array.isArray(st.hand) ? st.hand : null;
  const exact = h && !handPreset(h) ? h : null;
  card._f.exact = exact;
  hand.replaceChildren(el('option', { value: '', text: 'Choose…' }),
    exact ? el('option', { value: 'SETUP', text: `As the run had it (${exact.map(c => (c == null ? 'held' : c)).join(', ')})` }) : null,
    ...HAND_CHOICES.map(([v, n]) => el('option', { value: v, text: n })));
  hand.value = exact ? 'SETUP' : (h && handPreset(h)) || '';
  pole.value = st && st.pole_mm != null ? String(st.pole_mm) : '';
}

function stageOf(side, card) {
  const { pole, hand, exact } = card._f;
  const p = Number(pole.value);
  if (pole.value === '' || !(p >= 0 && p <= 315)) { window.toast(`${S(side)}: enter the pole height, 0 to 315 mm.  What to do: type the pole height this file runs with, above Upload to controller.`, 'warn'); pole.focus(); return null; }
  if (!hand.value) { window.toast(`${S(side)}: choose the hand pose.  What to do: pick the hand pose this file runs with, above Upload to controller.`, 'warn'); hand.focus(); return null; }
  return { pole_mm: p, hand: hand.value === 'SETUP' ? exact : hand.value };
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
        refreshRuns();                                   // the page opens empty (the user, 12 Dec): a Recent run on a click
      }
      return out;
    };
    wrapped.liteOptimize = true;
    window.showView = wrapped;
  }
}
