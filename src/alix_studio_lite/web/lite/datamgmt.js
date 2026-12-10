// Data Management (the owner, 16 Oct: "a data management tab similar to what we have the controller to
// help us display, the saved projects ... with selecter buttons for left and right arms ... accessible via
// a button at the top ribbon"; "will list all that information in the attached screenshot per arm, with the
// same columns sorting features"): what each arm's controller stores, laid out as RealMan's own web page
// lays it out (its Data Management: Tracks List, Graphical Program, Script Program, Model Warehouse,
// Global Points; the Graphical Program's columns Name, Num, Create Time, Edit Time, File Size, Default
// Speed, sorted by Num, Create Time or Edit Time; a search and pages). Read from the arm's controller when the
// window opens, when the other arm is chosen and on Refresh (GET /api/robots/<arm>/data), never while the arm moves.
// What RealMan's API cannot give is said: the programs' own create and edit times (Lite's record of when it sent a
// program stands in), the script programs and the model warehouse, and the tracks list on these 3rd-generation
// controllers. The one change made here is a delete (the owner, 21 Oct: "Add a delete feature for anything stored on
// the controller"): a column after the last, with no name, whose bin shows on the row the pointer is on; a program,
// a global point or a track is deleted from the controller after the question every delete asks
// (POST /api/robots/<arm>/stored/delete), and the list read again.

import { get, post, say } from './api.js';
import { confirmDialog, ctx, deleteButton, deleteStored, el, fmtT } from './ctx.js';

const $ = (id) => document.getElementById(id);
const ARMS = ['left', 'right'];
const TABS = [['tracks', 'Tracks List'], ['programs', 'Graphical Program'], ['script', 'Script Program'], ['models', 'Model Warehouse'],
  ['points', 'Global Points']];
const data = { left: null, right: null };               // the last read of each arm: the server's answer
const failed = { left: null, right: null };             // the last refusal (busy, not connected)
let box = null, side = 'left', tab = 'programs', q = '', size = 20, loading = 0;
// UI 2.15 (the user, 2 Dec: "split the data management into a table for the left and one for the right arm"): both
// arms side by side, each with its own table, status and pages; `side` is the arm being painted (or acted on).
const pages = { left: 1, right: 1 };
// in the split view the widest columns are left out: their values are in the row's hover text
const SPLIT_HIDE = { programs: ['created', 'edited', 'size'], points: ['work', 'tool', 'time'], tracks: [] };
const sorts = { programs: { key: 'num', dir: 1 }, points: { key: null, dir: 1 }, tracks: { key: null, dir: 1 } };

const dash = '—';
const chosen = { left: new Set(), right: new Set() };    // UI 2.14: the programs ticked to download, per arm
const kb = (b) => (b == null ? dash : `${(Number(b) / 1024).toFixed(3)} KB`);
const deg = (r) => (Number(r) * 180) / Math.PI;
const words = (s) => String(s || '').toLowerCase().split(/\s+/).filter(Boolean);
const fits = (text, ws) => { const t = String(text || '').toLowerCase(); return ws.every(w => t.includes(w)); };

// Each tab's columns: [key, title, value(row) for its cell and its sort, sortable].
const COLUMNS = {
  programs: [
    ['sel', '', null, false],                                                                     // UI 2.14: chosen to download
    ['name', 'Name', (r) => r.name || '', false],
    ['num', 'Num', (r) => r.num, true],
    ['created', 'Create Time', (r) => (r.lite && r.lite.sent) || '', true],
    ['edited', 'Edit Time', (r) => (r.lite && r.lite.sent) || '', true],
    ['size', 'File Size', (r) => r.bytes, false],
    ['time', 'Execution Time', (r) => (r.lite && r.lite.seconds != null ? r.lite.seconds : ''), true],   // Lite's record (the owner, 20 Oct)
    ['pole', 'Pole (mm)', (r) => (r.stage ? r.stage.pole_mm : ''), true],                          // UI 2.1: its saved pole and hand
    ['hand', 'Hand (6 channels)', (r) => (r.stage ? r.stage.hand.join(',') : ''), false],
    ['speed', 'Default Speed', (r) => r.speed, false],
    ['del', '', null, false]],
  points: [
    ['name', 'Name', (r) => r.name, true],
    ['joints', 'Joints J1–J7 (deg)', (r) => (r.joints || []).join(','), false],
    ['pose', 'Pose X Y Z (mm) · RX RY RZ (deg)', (r) => (r.pose || []).join(','), false],
    ['work', 'Work Frame', (r) => r.work_frame, false],
    ['tool', 'Tool Frame', (r) => r.tool_frame, false],
    ['time', 'Time', (r) => r.time || '', true],
    ['del', '', null, false]],
  tracks: [
    ['name', 'Name', (r) => r.name, true],
    ['points', 'Points', (r) => r.points, false],
    ['created', 'Create Time', (r) => r.created || '', true],
    ['del', '', null, false]],
};

// The bin of a row: what it deletes, said in the question (a program: what Lite knows of it; the IO's own).
function binCell(t, r, side) {                         // `side`: the arm of this row's table (UI 2.15: both are shown)
  const ARM = side.toUpperCase(), d = data[side] || {};
  let label, go;
  if (t === 'programs') {
    const what = `program ${r.num}${r.name ? ` (${r.name})` : ''}`;
    label = `Delete ${what} from the ${ARM} controller`;
    go = () => deleteStored(side, 'program', r.num, { what,
      more: (r.lite ? `Lite sent it${r.lite.project_file || r.lite.file ? `: ${r.lite.project_file || r.lite.file}` : ''}; the file stays in Lite. ` : '')
        + (d.default_program === r.num ? 'Its IO starts this program: the IO will have none to start. ' : '')
        + 'A sequence (S2) that runs it will not find it.' });
  } else if (t === 'points') {
    label = `Delete global point ${r.name} from the ${ARM} controller`;
    go = () => deleteStored(side, 'point', r.name, { what: `global point “${r.name}”`,
      more: 'A start pose or a sequence step (S2) that uses it will not find it.' });
  } else {
    label = `Delete track ${r.name} from the ${ARM} controller`;
    go = () => deleteStored(side, 'track', r.name, { what: `track “${r.name}”` });
  }
  return el('td', { class: 'lite-del-cell' }, deleteButton(label, async () => { if (await go()) read(side); }));
}

function cell(t, r, key) {
  if (key === 'del') return binCell(t, r, side);
  if (t === 'programs') {
    if (key === 'name') {
      const d = data[side];
      return el('td', { class: 'lite-dm-name' }, el('b', { text: r.name || dash }),
        d && d.default_program === r.num ? el('span', { class: 'lite-dm-badge', text: 'IO default' }) : null,
        r.lite ? el('small', { text: `Sent by Lite${r.lite.project_file ? `: ${r.lite.project_file}` : r.lite.file ? `: ${r.lite.file}` : ''}`
          + `${r.lite.region ? ` (${r.lite.region})` : ''}${r.lite.lines ? ` · ${Number(r.lite.lines).toLocaleString()} lines` : ''}` }) : null);
    }
    if (key === 'num') return el('td', { text: String(r.num) });
    if (key === 'created' || key === 'edited') return el('td', { text: (r.lite && r.lite.sent) || dash, title: r.lite ? 'When Lite sent it (Lite’s record)' : '' });
    if (key === 'size') return el('td', { text: kb(r.bytes) });
    if (key === 'time') {
      const s = r.lite ? r.lite.seconds : null;
      return el('td', { class: 'lite-dm-num', text: s != null ? fmtT(s) : dash,
        title: s != null ? 'Its execution time, (lines - 1) x 5 ms; a tuned file\'s is its optimisation\'s result (Lite\'s record)' : '' });
    }
    if (key === 'speed') return el('td', { text: r.speed == null ? dash : String(r.speed) });
    if (key === 'pole') {
      return el('td', { class: 'lite-dm-num', text: r.stage ? `${Number(r.stage.pole_mm).toFixed(1)}` : dash,
        title: r.stage ? `The pole a run of this program stages first (${r.stage.how})` : 'Not known: Lite did not send it and has no file of it' });
    }
    if (key === 'hand') {
      return el('td', { class: 'lite-dm-hand', title: r.stage ? `${r.stage.hand_text || ''} (${r.stage.how})` : 'Not known' },
        r.stage ? el('span', { class: 'lite-dm-num', text: r.stage.hand.map((v) => (v == null ? 'hold' : String(v))).join(', ') }) : dash,
        r.stage && r.stage.hand_text ? el('small', { text: r.stage.hand_text }) : null);
    }
  }
  if (t === 'points') {
    if (key === 'name') return el('td', {}, el('b', { text: r.name }));
    if (key === 'joints') return el('td', { class: 'lite-dm-num', text: (r.joints || []).map(v => Number(v).toFixed(2)).join(', ') });
    if (key === 'pose') {
      const p = r.pose || [];
      return el('td', { class: 'lite-dm-num', text: p.length < 6 ? dash
        : `${p.slice(0, 3).map(v => (Number(v) * 1000).toFixed(1)).join(', ')} · ${p.slice(3, 6).map(v => deg(v).toFixed(2)).join(', ')}` });
    }
    if (key === 'work') return el('td', { text: r.work_frame || dash });
    if (key === 'tool') return el('td', { text: r.tool_frame || dash });
    if (key === 'time') return el('td', { text: r.time || dash });
  }
  if (t === 'tracks') {
    if (key === 'name') return el('td', {}, el('b', { text: r.name }));
    if (key === 'points') return el('td', { text: r.points == null ? dash : Number(r.points).toLocaleString() });
    if (key === 'created') return el('td', { text: r.created || dash });
  }
  return el('td', { text: dash });
}

function rowsOf(t) {
  const d = data[side];
  if (!d) return null;
  if (t === 'programs') return d.programs || [];
  if (t === 'points') return d.points || [];
  if (t === 'tracks') return d.tracks && d.tracks.available ? d.tracks.list : null;
  return null;
}

function sorted(t, rows) {
  const s = sorts[t];
  if (!s || !s.key) return rows;
  const col = COLUMNS[t].find(c => c[0] === s.key);
  const v = col[2];
  return [...rows].sort((a, b) => {
    const x = v(a), y = v(b);
    const blank = (z) => z === '' || z == null;
    if (blank(x) !== blank(y)) return blank(x) ? 1 : -1;          // what is not known goes last, either way
    return (typeof x === 'number' && typeof y === 'number' ? x - y : String(x).localeCompare(String(y), undefined, { numeric: true })) * s.dir;
  });
}

// ── painting

function paintStatus() {
  const d = data[side], why = failed[side];
  const s = $(`liteDmStatus_${side}`);
  if (!s) return;
  const ARM = side.toUpperCase();
  if (reading[side]) { s.className = 'lite-status'; s.textContent = `Reading the ${ARM} controller…`; return; }
  if (why) {
    s.className = 'lite-status warn';
    s.textContent = `${say(why)}${d ? ` Shown: as read at ${d.read}.` : ''}`;
    return;
  }
  if (!d) { s.className = 'lite-status'; s.textContent = ''; return; }
  s.className = 'lite-status ok';
  // UI 2.16 (the user, 2 Dec: "why is the green box text printed? no need"): one short line; the rest on hover
  s.textContent = d.linked
    ? `${d.ip || ARM} · read ${String(d.read || '').slice(11, 16)} · ${d.programs.length} programs · ${(d.points || []).length} global points`
      + `${d.default_program ? ` · IO starts ${d.default_program}` : ''}`
    : d.note;
  s.title = d.linked && d.kept ? `Kept in the project (${d.kept.folder}): ${d.kept.programs} program file(s)`
    + `${d.kept.not_kept.length ? `; not kept, their points not on this computer: ${d.kept.not_kept.join(', ')}` : ''}.` : '';
}

function paintTabs() {
  for (const [id] of TABS) {
    const b = $(`liteDmTab_${id}`);
    b.classList.toggle('active', id === tab);
    b.setAttribute('aria-selected', String(id === tab));
  }
}

function paintTable() {
  const keep = side;
  for (const arm of ARMS) { side = arm; paintArm(arm); }
  side = keep;
  paintDownload();
  const note = $('liteDmNote');
  note.textContent = tab === 'programs' ? 'Create Time, Edit Time and File Size are in each row\'s hover text. Create and Edit Time: when Lite '
    + 'sent the program (Lite’s record); RealMan’s API does not give the controller’s own times. Names as RealMan’s API gives them '
    + '(31 characters at most).' : '';
}

function paintArm(arm) {
  const area = $(`liteDmTable_${arm}`), pager = $(`liteDmPager_${arm}`);
  paintStatus();
  let page = pages[arm];
  const d = data[side];
  const rows = rowsOf(tab);
  if (rows == null) {
    pager.replaceChildren();
    let text;
    if (!d) text = reading[arm] ? 'Reading…' : failed[arm] ? say(failed[arm]) : 'Nothing read yet: Refresh reads the controller.';
    else if (tab === 'tracks') text = d.tracks ? d.tracks.why : 'Not read.';
    else if (tab === 'script' || tab === 'models') text = `${d.not_in_api[tab]}${d.ip ? ` Its address: ${d.ip}.` : ''}`;
    else if (tab === 'points') text = d.linked ? 'Not read.' : 'The stand-in robot has no controller, so no global points.';
    area.replaceChildren(el('div', { class: 'lite-dm-empty', text }));
    return;
  }
  const ws = words(q);
  const shown = sorted(tab, rows.filter(r => fits(r.name, ws)));
  const npages = Math.max(1, Math.ceil(shown.length / size));
  page = pages[arm] = Math.min(Math.max(1, page), npages);
  const part = shown.slice((page - 1) * size, page * size);
  const cols = COLUMNS[tab].filter(([key]) => !SPLIT_HIDE[tab].includes(key));
  const head = el('tr', {}, cols.map(([key, title, , sortable]) => {
    if (key === 'del') return el('th', { scope: 'col', class: 'lite-del-cell', 'aria-label': 'Delete' });   // a column with no name
    if (key === 'sel') {                                   // every program shown on this page ticked, or none
      const all = part.length && part.every((r) => chosen[arm].has(r.num));
      return el('th', { scope: 'col', class: 'lite-dm-sel' }, el('input', { type: 'checkbox', checked: !!all, 'aria-label': 'Choose every program on this page',
        onchange: (e) => { for (const r of part) { if (e.target.checked) chosen[arm].add(r.num); else chosen[arm].delete(r.num); } paintTable(); } }));
    }
    if (!sortable) return el('th', { scope: 'col', text: title });
    const s = sorts[tab];
    const dir = s.key === key ? (s.dir > 0 ? 'ascending' : 'descending') : 'none';
    return el('th', { scope: 'col', 'aria-sort': dir },
      el('button', { type: 'button', class: `lite-dm-sort${s.key === key ? (s.dir > 0 ? ' asc' : ' desc') : ''}`, text: title,
        title: `Sort by ${title}`, onclick: () => { sorts[tab] = { key, dir: s.key === key ? -s.dir : 1 }; pages.left = pages.right = 1; paintTable(); } }));
  }));
  area.replaceChildren(el('table', { class: 'lite-table lite-dm-table' }, el('thead', {}, head),
    el('tbody', {}, part.length ? part.map(r => el('tr', { class: 'lite-del-row', 'data-chosen': tab === 'programs' && chosen[arm].has(r.num) ? '1' : '0',
      title: tab === 'programs' ? `Program ${r.num}${r.lite && r.lite.sent ? ` · sent by Lite ${r.lite.sent}` : ''} · ${kb(r.bytes)}`
        : tab === 'points' ? `${r.name} · work frame ${r.work_frame || dash} · tool frame ${r.tool_frame || dash}${r.time ? ` · ${r.time}` : ''}` : '' },
      cols.map(([key]) => (key === 'sel' ? el('td', { class: 'lite-dm-sel' }, el('input', { type: 'checkbox', checked: chosen[arm].has(r.num),
        'aria-label': `Choose ${arm} program ${r.num} to download`,
        onchange: (e) => { if (e.target.checked) chosen[arm].add(r.num); else chosen[arm].delete(r.num); paintTable(); } }))
        : cell(tab, r, key)))))
      : el('tr', {}, el('td', { colspan: String(cols.length), class: 'lite-dm-none', text: rows.length ? 'Nothing matches the search.' : 'None stored.' })))));
  // pages, as the controller's web page has them
  const go = (n) => { pages[arm] = n; paintTable(); };
  const btn = (text, n, on = false, dis = false) => el('button', { type: 'button', class: `btn light lite-dm-page${on ? ' active' : ''}`, text,
    disabled: dis, 'aria-current': on ? 'page' : false, onclick: () => go(n) });
  const nums = [];
  for (let n = 1; n <= npages; n += 1) {
    if (n === 1 || n === npages || Math.abs(n - page) <= 2) nums.push(btn(String(n), n, n === page));
    else if (nums.length && nums[nums.length - 1].tagName !== 'SPAN') nums.push(el('span', { class: 'lite-dm-gap', text: '…' }));
  }
  const goto = el('input', { type: 'number', min: '1', max: String(npages), value: String(page), 'aria-label': 'Go to page',
    onchange: (e) => go(Math.round(Number(e.target.value) || 1)) });
  pager.replaceChildren(el('span', { text: `Total ${shown.length}` }),
    el('select', { 'aria-label': 'Rows per page', onchange: (e) => { size = Number(e.target.value); pages.left = pages.right = 1; paintTable(); } },
      [10, 20, 50, 100].map(n => el('option', { value: String(n), text: `${n}/page`, selected: n === size }))),
    btn('Previous', page - 1, false, page <= 1), ...nums, btn('Next', page + 1, false, page >= npages),
    el('label', { class: 'lite-dm-goto' }, 'Go to ', goto));
}

function paint() { paintTabs(); paintStatus(); paintTable(); }

// ── reading

const reading = { left: false, right: false };
async function read(s = side) {
  const my = ++loading;
  failed[s] = null;
  reading[s] = true;
  paint();
  try {
    const d = await get(`/api/robots/${s}/data${ctx.pid ? `?pid=${encodeURIComponent(ctx.pid)}` : ''}`);
    data[s] = d;
    // every list Lite offers (S2's programs and points, the start poses, S1's Program ID) follows this read
    // (the owner, 17 Oct: "so the application and the controller stay in sync at all times")
    if (d.linked) document.dispatchEvent(new CustomEvent('lite:controller', { detail: { side: s } }));
  } catch (err) {
    failed[s] = err;
  } finally {
    if (my === loading) loading = 0;
    reading[s] = false;
  }
  paint();
}

function build() {
  const close = () => { box.classList.remove('show'); document.body.style.overflow = ''; };
  box = el('div', { class: 'modal lite-viewer lite-dm', id: 'liteDataMgmt' },
    el('div', { class: 'modal-card lite-viewer-card lite-dm-card', role: 'dialog', 'aria-modal': 'true', 'aria-label': 'Data Management' },
      el('div', { class: 'section-head' },
        el('div', {}, el('div', { class: 'eyebrow', text: 'Each arm’s controller' }),
          el('h3', { text: 'Data Management' }),
          el('p', { class: 'mini-note', text: 'What each arm’s controller stores, as RealMan’s own web page lists it. Both arms side by side. Read when this '
            + 'window opens and on Refresh, never while the arm moves. The bin at the end of a row (it shows '
            + 'on the row the pointer is on) deletes it from the controller, after a question.' })),
        el('div', { class: 'cta-row' }, el('button', { class: 'btn light', type: 'button', text: 'Close', onclick: close }))),
      el('div', { class: 'lite-dm-bar' },
        el('button', { class: 'btn outline', type: 'button', text: '↻ Refresh both', onclick: () => ARMS.forEach((s) => read(s)) }),
        el('button', { id: 'liteDmKeep', class: 'btn outline', type: 'button', text: 'Save programs to the project',
          title: 'Copy every program both arms hold that Lite sent into the project (controller_exports/<arm>/), to push with the logs',
          onclick: () => keepPrograms() }),
        el('button', { id: 'liteDmDlSel', class: 'btn light', type: 'button', text: '⬇ Download selected',
          title: 'The ticked programs of both arms as one .zip: their .txt files and a list with each pole and hand',
          onclick: () => downloadPrograms(false) }),
        el('button', { id: 'liteDmDlAll', class: 'btn light', type: 'button', text: '⬇ Download all',
          title: 'Every program of both arms as one .zip: their .txt files and a list with each pole and hand',
          onclick: () => downloadPrograms(true) }),
        ),
      el('div', { id: 'liteDmKept', class: 'mini-note' }),
      el('div', { class: 'lite-dm-tabsrow' },
        el('div', { class: 'lite-tabs lite-dm-tabs', role: 'tablist', 'aria-label': 'Stored data' },
          TABS.map(([id, name]) => el('button', { id: `liteDmTab_${id}`, class: 'lite-tab', type: 'button', role: 'tab', text: name,
            onclick: () => { tab = id; pages.left = pages.right = 1; paint(); } }))),
        el('input', { id: 'liteDmSearch', type: 'search', class: 'lite-dm-search', placeholder: 'Search by name', 'aria-label': 'Search by name',
          oninput: (e) => { q = e.target.value; pages.left = pages.right = 1; paintTable(); } })),
      el('div', { class: 'lite-dm-split', role: 'tabpanel' }, ARMS.map((a) => el('div', { class: `lite-dm-armcol ${a}` },
        el('div', { class: 'lite-dm-armhead' }, el('span', { class: `badge ${a === 'left' ? 'blue' : 'orange'}`, text: `${a.toUpperCase()} ARM` }),
          el('button', { class: 'btn light', type: 'button', text: '↻', title: `Read the ${a.toUpperCase()} controller again`, 'aria-label': `Refresh the ${a} arm`,
            onclick: () => read(a) }),
          el('div', { id: `liteDmStatus_${a}`, class: 'lite-status lite-grow' })),
        el('div', { id: `liteDmTable_${a}`, class: 'lite-dm-tablebox' }),
        el('div', { id: `liteDmPager_${a}`, class: 'lite-dm-pager' })))),
      el('div', { id: 'liteDmNote', class: 'mini-note' })));
  document.body.append(box);
  document.addEventListener('keydown', (e) => {
    if (e.key === 'Escape' && box.classList.contains('show') && !document.querySelector('.lite-confirm, .lite-picker-panel')) close();
  });
}

// The controllers' programs backed up in the project (the user, 4 Nov: "get the files from the data management so that
// they can be pushed in the repo"). RealMan's API gives no program's points back, so each program is kept from the
// bytes Lite sent it (POST /api/robots/<arm>/stored/keep); one Lite did not send is listed by its name only.
function paintKept(m) {
  const box = $('liteDmKept');
  if (!box) return;
  if (!m) { box.textContent = ''; return; }
  const where = m.repo_folder || m.folder;
  const files = (m.programs || []).map(r => `${r.slot} ${r.name}`).join(', ');
  const not = (m.not_kept || []).map(r => `${r.slot} ${r.name} (${r.why})`).join('; ');
  box.dataset[side] = `${side.toUpperCase()}: ${(m.programs || []).length} program file(s) saved in ${where}`
    + `${files ? `: ${files}` : ''}.${not ? ` Not saved: ${not}.` : ''}`;
  box.textContent = `${[box.dataset.left, box.dataset.right].filter(Boolean).join(' ')} Push the repository to back them up.`;
}

async function keepPrograms() {
  if (!ctx.pid) { window.toast('Open a project first: the programs are kept in its folder.', 'warn'); return; }
  const said = [];
  for (const s of ARMS) {
    try {
      const m = await post(`/api/robots/${s}/stored/keep`, { pid: ctx.pid });
      side = s; paintKept(m);
      said.push(`${s.toUpperCase()} ${(m.programs || []).length}`);
    } catch (err) {
      said.push(`${s.toUpperCase()} not saved (${say(err)})`);
    }
  }
  side = 'left';
  const bad = said.some((x) => x.includes('not saved'));
  window.toast(`Program files saved in the project: ${said.join(', ')}.`, bad ? 'warn' : 'good');
}

// UI 2.14 (the user, 2 Dec: "can I download all or selected program files?"): the ticked programs of both arms, or
// every one, as one .zip (GET /api/library/programs/download): LEFT/ and RIGHT/ with each program's .txt this computer
// has, programs.csv with each one's pole and hand, README.txt naming any it could not include (RealMan's API cannot
// read a program's points back, so a program uploaded from elsewhere is included only when its file is here).
function paintDownload() {
  const n = chosen.left.size + chosen.right.size;
  const b = $('liteDmDlSel');
  if (b) {
    b.textContent = n ? `⬇ Download selected (${n})` : '⬇ Download selected';
    b.disabled = !n;
    b.title = n ? `LEFT ${[...chosen.left].sort((x, y) => x - y).join(', ') || 'none'} · RIGHT ${[...chosen.right].sort((x, y) => x - y).join(', ') || 'none'}`
      : 'Tick programs in the list first (both arms can be ticked).';
  }
}

async function downloadPrograms(every) {
  const qs = new URLSearchParams();
  if (ctx.pid) qs.set('pid', ctx.pid);
  if (every) qs.set('all', '1');
  else for (const s of ARMS) if (chosen[s].size) qs.set(s, [...chosen[s]].join(','));
  try {
    // UI 2.16 (the user, 2 Dec: "I downloaded one file and there is no value inside"): what the .zip would hold is
    // asked first; a program uploaded from elsewhere, with no file of it on this computer, cannot be in it
    const c = await get(`/api/library/programs/download?${qs}&check=1`);
    const miss = (c.missing || []).length;
    if (!c.included) {
      const yes = await confirmDialog({ title: `None of the ${c.total} chosen program${c.total === 1 ? '' : 's'} can be downloaded`,
        body: 'Their files are not on this computer: they were uploaded to the controller from elsewhere (the teach pendant, its web '
          + 'page or another computer), and RealMan\'s API cannot read a program\'s points back from a controller. Upload the same '
          + '.txt files in the Trajectory Viewer (Your files): Lite then finds them by their names and includes them.',
        list: (c.missing || []).slice(0, 12), ok: 'Download the list only (.csv)', cancelText: 'Cancel', danger: false });
      if (!yes) return;
    }
    const blob = await get(`/api/library/programs/download?${qs}`, { raw: true });
    const url = URL.createObjectURL(blob);
    const stamp = new Date().toISOString().slice(0, 19).replace(/[-:T]/g, '');
    const a = Object.assign(document.createElement('a'), { href: url, download: `alix_programs_${stamp}.zip` });
    document.body.appendChild(a); a.click(); a.remove();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
    const text = `Downloaded: ${c.included} of ${c.total} program file${c.total === 1 ? '' : 's'} in the .zip, with programs.csv (each pole and hand)`
      + (miss ? `. Not included (no file of theirs on this computer): ${c.missing.join(', ')}.` : '.');
    if (miss) window.toast(text, 'warn');
    else window.toast(text, 'good');
  } catch (err) {
    window.toast(`Could not download the programs: ${say(err)}`, 'error');
  }
}

// UI 2.28: after a Connect, the open window reads the connected arm again
document.addEventListener('lite:controller', (e) => {
  const d = e.detail || {};
  if (d.from === 'connect' && box && box.classList.contains('show') && d.side) read(d.side);
});

export function openDataManagement() {
  if (!box) build();
  box.classList.add('show');
  document.body.style.overflow = 'hidden';
  paint();
  for (const s of ARMS) read(s);
}

// The top bar's button (beside Projects; its label gives way to "Data" when the bar is narrow) and the
// Operator Journey's entry.
export function installDataManagement() {
  const projects = document.querySelector('.topbar .project-manager-btn');
  if (projects && !$('liteDataBtn')) {
    projects.after(el('button', { id: 'liteDataBtn', class: 'lite-data-btn', type: 'button', onclick: openDataManagement,
      title: 'What each arm’s controller stores: programs, global points, tracks (display only)', 'aria-label': 'Data Management' },
    el('span', { class: 'lite-label' }, 'Data', el('span', { class: 'lite-long', text: ' Management' }))));
  }
  const logs = document.querySelector('.navbtn[data-view="logs"]');
  if (logs && !document.querySelector('.lite-data-nav')) {
    logs.after(el('button', { class: 'navbtn lite-data-nav', type: 'button', onclick: openDataManagement },
      el('span', { class: 'navicon', text: '≡' }), el('span', { text: 'Data Management' })));
  }
}
