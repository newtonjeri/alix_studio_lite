// ALIX Studio Lite EASY (a copy of UI 2.31 at /easy/index.html; the normal Lite at / is untouched).
// Phase 1 for non-technical operators (8 Dec 2026):
//   1. one traffic light in the top bar: green "Robot ready", orange "Needs attention" with a Fix button, red "Stop"
//   2. plain words on buttons, tabs and headings (Practice / Live, Saved position, Robot program no. ...)
//   3. every error message ends with what to do next
// Nothing here talks to the robot except the Fix buttons, which press the same buttons Robot & mode has.

import { post } from './api.js';
import { confirmDialog, el } from './ctx.js';

export const EASY_VERSION = '1.0';

// ---------- 1. the traffic light ----------
const ARM = (s) => (s === 'left' ? 'LEFT arm' : 'RIGHT arm');
const both = (sides) => sides.map(ARM).join(' and ');
const MODE_WORDS = { visual: 'Practice in 3D (the robot does not move)', hwsim: 'Practice on the robot (the arms stay still)',
  real: 'LIVE: the robot moves' };

function openPanel() { document.dispatchEvent(new CustomEvent('lite:open-robot-panel')); }

async function recover(sides) {
  const bad = [];
  for (const s of sides) await post(`/api/robots/${s}/recover`, {}).catch((e) => bad.push(`${ARM(s)}: ${e.message}`));
  window.toast(bad.length ? `Not reset: ${bad.join(' · ')}` : 'Reset done. The robot is ready again.', bad.length ? 'warn' : 'good');
}

async function connect(sides) {
  window.toast('Connecting to the robot…', 'good');
  const bad = [];
  await Promise.all(sides.map((s) => post(`/api/robots/${s}/connect`, {}).catch((e) => bad.push(`${ARM(s)}: ${e.message}`))));
  window.toast(bad.length ? `Could not connect: ${bad.join(' · ')} Check the robot is switched on and its cable is in.`
    : 'Connected to the robot.', bad.length ? 'warn' : 'good');
  document.dispatchEvent(new CustomEvent('lite:mode'));
}

async function enableJoints(sides) {
  const yes = await confirmDialog({ title: 'Switch the joints back on?', ok: 'Yes, switch them on',
    list: ['Nobody is touching the arm.', 'The red E-stop button is within reach.'] });
  if (!yes) return;
  const bad = [];
  for (const s of sides) await post(`/api/robots/${s}/enable-joints`, { confirmed: true }).catch((e) => bad.push(`${ARM(s)}: ${e.message}`));
  window.toast(bad.length ? `Not switched on: ${bad.join(' · ')} Call the engineer.` : 'All joints are on again.', bad.length ? 'warn' : 'good');
}

// what the robot needs, most urgent first: {level: red|orange|green, text, fix?: {label, run}}
export function judge(st) {
  if (!st) return { level: 'orange', text: 'Waiting for the robot…' };
  if (st.backend === 'stand-in') {
    return { level: 'red', text: 'Opened without the real robot. Close this window and the terminal, then open ALIX Studio Lite Easy from the desktop icon.' };
  }
  const arms = st.arms || {};
  const sides = ['left', 'right'];
  const pressed = sides.filter((s) => arms[s] && arms[s].estop === 'PRESSED');
  if (pressed.length) return { level: 'red', text: `E-stop pressed on the ${both(pressed)}. Make the area safe, then turn the red button to release it.` };
  const off = sides.filter((s) => !arms[s] || !arms[s].connected);
  if (off.length) return { level: 'orange', text: `The ${both(off)} ${off.length > 1 ? 'are' : 'is'} not connected.`, fix: { label: 'Connect', run: () => connect(off) } };
  const reset = sides.filter((s) => arms[s].estop === 'RECOVERING' || arms[s].stopped);
  if (reset.length) return { level: 'orange', text: `The ${both(reset)} stopped and ${reset.length > 1 ? 'need' : 'needs'} a reset.`, fix: { label: 'Reset', run: () => recover(reset) } };
  const fb = (s) => (arms[s].link && arms[s].link.feedback) || {};
  const silent = sides.filter((s) => fb(s).stale);
  if (silent.length) return { level: 'orange', text: `The ${both(silent)} ${silent.length > 1 ? 'are' : 'is'} not answering.`, fix: { label: 'Check', run: openPanel } };
  const jointsOff = sides.filter((s) => { const j = fb(s).joints_en; return j && ((j.disabled || []).length || (j.faulted || []).length); });
  if (jointsOff.length) {
    const which = jointsOff.map((s) => { const j = fb(s).joints_en; return `${ARM(s)} joint ${[...(j.disabled || []), ...(j.faulted || [])].map((n) => `J${n}`).join(', ')}`; });
    return { level: 'orange', text: `A joint is switched off (${which.join('; ')}).`, fix: { label: 'Switch on', run: () => enableJoints(jointsOff) } };
  }
  if (st.motion_block) {
    const dev = st.motion_block_kind === 'device';
    return { level: dev ? 'orange' : 'red', text: dev ? `A hand or pole is not answering: ${st.motion_block}` : st.motion_block, fix: { label: 'Check', run: openPanel } };
  }
  const errs = sides.filter((s) => Array.isArray(fb(s).errors) && fb(s).errors.length);
  if (errs.length) return { level: 'orange', text: `The ${both(errs)} reported an error.`, fix: { label: 'See', run: openPanel } };
  return { level: 'green', text: `Robot ready · ${MODE_WORDS[st.mode] || 'choose Practice or Live'}`, live: st.mode === 'real' };
}

let light = null;
function lightBox() {
  if (light && light.isConnected) return light;
  const bar = document.querySelector('.topbar');
  if (!bar) return null;
  light = el('div', { class: 'easy-light', role: 'status', 'aria-live': 'polite' },
    el('span', { class: 'easy-light-dot' }), el('span', { class: 'easy-light-text' }),
    el('button', { class: 'easy-light-fix', type: 'button', hidden: true }));
  const pill = bar.querySelector('.mode-pill');
  if (pill) pill.before(light); else bar.append(light);
  return light;
}

let busy = false;
function showLight(st) {
  const box = lightBox();
  if (!box) return;
  const j = judge(st);
  const key = `${j.level}|${j.live ? 1 : 0}|${j.text}|${j.fix ? j.fix.label : ''}|${busy}`;
  if (box.dataset.key === key) return;                 // the same as on screen: nothing is touched
  box.dataset.key = key;
  box.dataset.level = j.level;
  box.classList.toggle('live', !!j.live);
  box.querySelector('.easy-light-text').textContent = j.text;
  const b = box.querySelector('.easy-light-fix');
  b.hidden = !j.fix;
  if (j.fix) {
    b.textContent = busy ? 'Working…' : j.fix.label;
    b.disabled = busy;
    b.onclick = async () => {
      busy = true; b.disabled = true; b.textContent = 'Working…';
      try { await j.fix.run(); } finally { busy = false; }
    };
  }
}

// ---------- 2. plain words ----------
// Only on short labels (buttons, tabs, headings, table heads, options, chips), never on data or in typed text.
const WORDS = [
  [/\bHardware sim(ulation)?\b/g, 'Practice (robot still)'],
  [/\bHARDWARE SIM(ULATION)?\b/g, 'PRACTICE (ROBOT STILL)'],
  [/\bVisual sim(ulation)?\b/g, 'Practice in 3D'],
  [/\bVISUAL SIM(ULATION)?\b/g, 'PRACTICE IN 3D'],
  [/\bReal robot\b/g, 'Live robot'],
  [/\bREAL ROBOT\b/g, 'LIVE ROBOT'],
  [/\bReal Machine Mode\b/g, 'Live Mode'],
  [/\bREAL MACHINE MODE\b/g, 'LIVE MODE'],
  [/\bGlobal Points\b/g, 'Saved positions'],
  [/\bGlobal Point\b/g, 'Saved position'],
  [/\bGLOBAL POINTS\b/g, 'SAVED POSITIONS'],
  [/\bGLOBAL POINT\b/g, 'SAVED POSITION'],
  [/\bglobal points\b/g, 'saved positions'],
  [/\bglobal point\b/g, 'saved position'],
  [/\bProgram ID\b/g, 'Robot program no.'],
  [/\bPROGRAM ID\b/g, 'ROBOT PROGRAM NO.'],
  [/\bRECOVER ALL\b/g, 'RESET ALL'],
  [/\bRecover all\b/g, 'Reset all'],
  [/\bDrag & Teach\b/g, 'Teach by hand'],
  [/\bDRAG & TEACH\b/g, 'TEACH BY HAND'],
  [/\bTrajectory Viewer\b/g, 'Robot files'],
  [/\bTRAJECTORY VIEWER\b/g, 'ROBOT FILES'],
  [/\bS1 Merge\b/g, 'Join recordings'],
  [/\bS2 Sequence\b/g, 'Cleaning order'],
];
const KEEP_AS_IS = new Set(['Upload to controller', 'PENDING']);   // the page's code reads these words back
const LABELS = 'button, .navbtn, label, h1, h2, h3, h4, th, option, legend, summary, [role="tab"], .chip, .tab, .badge, .mode-pill';

function plain(node) {
  const v = node.nodeValue;
  if (!v || !v.trim() || KEEP_AS_IS.has(v.trim())) return;
  let out = v;
  for (const [re, to] of WORDS) out = out.replace(re, to);
  if (out !== v) node.nodeValue = out;
}

const SKIP = '.js-plotly-plot, svg, canvas, .lite-plot-cursor, .lite-drag-sel, .easy-light, input, textarea, [contenteditable="true"], pre, code';

function plainHost(h) {
  if (h.closest(SKIP)) return;
  for (const n of h.childNodes) if (n.nodeType === 3) plain(n);
  for (const n of h.querySelectorAll('span, b, strong, i, em, small')) for (const t of n.childNodes) if (t.nodeType === 3) plain(t);
}

// a part of the page: its own label (or the label it sits in) and the labels inside it
function plainWords(scope = document.body) {
  if (!scope || scope.nodeType !== 1) return;
  const own = scope.closest(LABELS);
  if (own) plainHost(own);
  for (const h of scope.querySelectorAll(LABELS)) plainHost(h);
}

// EASY 1.0.3 (10 Dec): only what changed is looked at. Before, every change anywhere (the top bar's status ~2x a
// second) re-read the whole page: about 90 freezes a minute, 5-13 s of every minute, and buttons such as the
// Project Manager's Open answered late.
const pendingWords = new Set();
let wordsQueued = false;
function watchWords() {
  plainWords();
  new MutationObserver((list) => {
    for (const m of list) {
      if (m.type === 'childList') {
        for (const n of m.addedNodes) {
          const e = n.nodeType === 1 ? n : n.parentElement;
          if (e && !e.closest(SKIP)) pendingWords.add(e);
        }
      } else {
        const e = m.target.nodeType === 1 ? m.target : m.target.parentElement;
        if (e && !e.closest(SKIP) && e.closest(LABELS)) pendingWords.add(e);
      }
    }
    if (!pendingWords.size || wordsQueued) return;
    wordsQueued = true;
    requestAnimationFrame(() => {
      wordsQueued = false;
      const todo = [...pendingWords];
      pendingWords.clear();
      for (const e of todo) if (e.isConnected) plainWords(e);
    });
  }).observe(document.body, { childList: true, subtree: true, characterData: true });
}

// ---------- 3. every error says what to do ----------
const NEXT = [
  [/camera is still loading/i, 'Wait until CAM in the top bar is green (about half a minute after Lite opens), then press the button again.'],
  [/e-?stop|RECOVERING/i, 'Release the red E-stop button, then press Reset in the top bar.'],
  [/cannot reach its server|not answering|offline/i, 'Lite has stopped. Close the window and open ALIX Studio Lite Easy again from the desktop icon.'],
  [/not connected|connect it|no connection|cannot be reached|timed? ?out/i, 'Press Connect in the top bar. If it still fails, check the robot is switched on and its cable is in.'],
  [/stand-?in/i, 'Close Lite and open it again from the desktop icon.'],
  [/joint.*(enable|off)|not enabled/i, 'Press "Switch on" in the top bar.'],
  [/hand|pole|RS485|BLOCKED/i, 'Check the hand and pole cables, then press Check in the top bar. If it repeats, call the engineer.'],
  [/collision|collide/i, 'The arms would touch something. Ask the engineer to adjust this step.'],
  [/confirm/i, 'Read the questions, tick each box, then press the button again.'],
  [/camera|D435/i, 'Check the camera on the right wrist is plugged in, then try again.'],
];
function withNext(msg) {
  if (typeof msg !== 'string' || /What to do:/.test(msg)) return msg;
  const hit = NEXT.find(([re]) => re.test(msg));
  return `${msg}  What to do: ${hit ? hit[1] : 'try again. If it happens again, call the engineer and tell them this message.'}`;
}
function wrapToast() {
  const orig = window.toast;
  if (typeof orig !== 'function' || orig.easy) return false;
  const wrapped = function (msg, level, ...rest) {
    const lv = level || (orig.levelOf ? orig.levelOf(msg) : null);
    const bad = lv === 'error' || lv === 'warn';
    return orig.call(this, bad ? withNext(msg) : msg, level, ...rest);
  };
  wrapped.easy = true;
  wrapped.levelOf = orig.levelOf;
  window.toast = wrapped;
  return true;
}

// ---------- install ----------
export function installEasy() {
  document.documentElement.classList.add('easy');
  if (!document.querySelector('link[data-easy]')) {
    document.head.append(el('link', { rel: 'stylesheet', href: 'lite/easy.css', 'data-easy': '' }));
  }
  document.title = `ALIX Studio Lite Easy ${EASY_VERSION}`;
  document.addEventListener('lite:status', (e) => showLight(e.detail));
  showLight(null);
  watchWords();
  if (!wrapToast()) {                                    // the page defines toast late: try again until it is there
    const t = setInterval(() => { if (wrapToast()) clearInterval(t); }, 300);
    setTimeout(() => clearInterval(t), 15000);
  }
}
