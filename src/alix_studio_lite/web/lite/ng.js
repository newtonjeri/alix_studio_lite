// ASL NG — UI 2.0 (1 Dec 2026). The new-generation look and the trimmed workflow, on top of the designer's page
// (which stays byte for byte as it is, tests/test_lite_ui.py):
// - the theme: lite/theme.css, loaded last; its palettes are in lite/tokens.css .
//   one look since UI 2.6: macOS (section 6), on the base NG palette (section 4); light and dark;
// - the UI version beside the ASL name in the top bar, read from the server (/api/lite/hello: the package's
//   __version__), and in the window's title;
// - a red STAND-IN chip in the top bar while Lite runs without the arms (started without --robot realman):
//   nothing a button does reaches a controller then;
// - removed from the operator's view: Home (the journey starts at 01 Setup & Safety), the guided tour, Setup's
//   decorative reference pictures, and Advanced's parts that were never connected (its own DRAG TEACH tab, the
//   runner and SDK paths with Validate, Multi Upload, Multi Run, Load Sequence, Run Both .TXT). theme.css hides
//   them (html.ng-trim); the page's file keeps them;
// - Advanced's TELEMETRY tab shows each arm's live readings (it showed a template text): run mode, E-stop, pole,
//   hand, each joint's angle, temperature, current and voltage, and the arm's error codes, from the status the top
//   bar already reads (status.js's lite:status event: nothing more is asked of the controllers).

import { el } from './ctx.js';
import { post } from './api.js';
import { jointTrouble } from './robotpanel.js';

// The look (UI 2.6, the user, 2 Dec: "we can fix D, remove the remaining themes"): macOS only. The Theme menu and
// themes A iOS, B Aurora and C Classic are gone; the light / dark switch stays. A browser that kept another choice
// gets macOS too.
let version = null;

function applyLook() {
  const root = document.documentElement;
  root.classList.add('ng');
  root.dataset.ngSkin = 'macos';
  try { localStorage.removeItem('aslNgSkin'); localStorage.removeItem('aslNgTheme'); } catch (_) { /* private window */ }
}

function loadTheme() {
  if (document.getElementById('ngThemeCss')) return;
  const link = el('link', { id: 'ngThemeCss', rel: 'stylesheet', href: 'lite/theme.css' });
  const after = document.querySelector('link[href="lite/lite.css"]');
  if (after) after.after(link); else document.head.append(link);
}

// ---------- the UI version ----------
async function showVersion() {
  try {
    const r = await fetch('/api/lite/hello', { cache: 'no-store' });
    const d = await r.json();
    version = d && d.version ? String(d.version) : null;
  } catch (_) { version = null; }
  const h1 = document.querySelector('.topbar .brand h1');
  if (!h1 || !version) return;
  let chip = document.getElementById('ngVersion');
  if (!chip) {
    chip = el('span', { id: 'ngVersion', class: 'ng-version' });
    h1.append(chip);
  }
  chip.textContent = `v${version}`;
  chip.title = `ASL UI version ${version} (macOS look; the moon button switches light / dark)`;
  if (!document.title.includes(`v${version}`)) document.title = `ASL v${version} – Guided Dual-Arm Cleaning`;
}

// ---------- the stand-in warning ----------
function standinChip() {
  let chip = document.getElementById('ngStandin');
  if (chip) return chip;
  const pill = document.querySelector('.topbar .mode-pill');
  if (!pill) return null;
  chip = el('span', { id: 'ngStandin', class: 'ng-standin', hidden: true, role: 'status',
    title: 'Lite is running without the robot (the stand-in): no command reaches the arms and the readings are not '
      + 'real. Close Lite and start it with  tools/run_robot.sh  (or  tools/run_lite.sh --robot realman).' },
  el('span', { class: 'ng-blink' }), 'STAND-IN', el('span', { class: 'ng-standin-long', text: '· NO ROBOT' }));
  pill.before(chip);
  return chip;
}

// ---------- UI 2.8: a joint not enabled, in the top bar (as the pendant's beep) ----------
function jointChip(st) {
  let chip = document.getElementById('ngJoints');
  const pill = document.querySelector('.topbar .mode-pill');
  if (!chip && pill) {
    chip = el('button', { id: 'ngJoints', class: 'ng-standin ng-joints', type: 'button', hidden: true, role: 'alert',
      onclick: () => document.dispatchEvent(new Event('lite:open-robot-panel')) });
    pill.before(chip);
  }
  if (!chip) return;
  const bad = ['left', 'right'].map((side) => {
    const t = jointTrouble(st && st.arms && st.arms[side] && st.arms[side].link ? st.arms[side].link.feedback : null);
    return t ? `${side === 'left' ? 'L' : 'R'} ${t.text}` : null;
  }).filter(Boolean);
  chip.hidden = !bad.length;
  if (bad.length) {
    const text = bad.join(' · ');
    if (chip.dataset.text !== text) {
      chip.dataset.text = text;
      chip.replaceChildren(el('span', { class: 'ng-blink' }), text);
      chip.title = `${text}. Click to open Robot & mode and enable the joints.`;
    }
  }
}

// ---------- UI 2.29: RECOVER ALL in the top bar, while an arm waits for Recover ----------
let recovering = false;
function recoverChip(st) {
  let chip = document.getElementById('ngRecover');
  const pill = document.querySelector('.topbar .mode-pill');
  if (!chip && pill) {
    chip = el('button', { id: 'ngRecover', class: 'btn orange ng-recover', type: 'button', hidden: true,
      onclick: async () => {
        if (recovering) return;
        recovering = true;
        const sides = (chip.dataset.sides || '').split(',').filter(Boolean), said = [];
        for (const side of sides) {
          try { await post(`/api/robots/${side}/recover`, {}); said.push(`${side.toUpperCase()} recovered`); } catch (err) {
            said.push(`${side.toUpperCase()} not recovered: ${err.message}`);
          }
        }
        recovering = false;
        if (said.some((x) => x.includes('not recovered'))) window.toast(said.join(' · '), 'warn');
        else window.toast(`${said.join(' · ')}.`, 'good');
        document.dispatchEvent(new CustomEvent('lite:mode'));
      } });
    pill.before(chip);
  }
  if (!chip) return;
  const arms = (st && st.arms) || {};
  const sides = ['left', 'right'].filter((s) => arms[s] && arms[s].connected && (arms[s].estop === 'RECOVERING' || arms[s].stopped));
  chip.hidden = !sides.length;
  chip.dataset.sides = sides.join(',');
  chip.textContent = sides.length ? `RECOVER ALL (${sides.map((s) => s.toUpperCase()).join(' + ')})` : '';
}

// ---------- Home and the tour ----------
function leaveHome() {
  const home = document.getElementById('view-home');
  if (!home || !home.classList.contains('active')) return;
  const btn = document.querySelector('.navbtn[data-view="setup"]');
  if (!btn || btn.classList.contains('locked') || typeof window.showView !== 'function') return;
  window.showView('setup', btn);
}

// ---------- live telemetry ----------
const HAND = ['Little', 'Ring', 'Middle', 'Index', 'Thumb bend', 'Thumb rot.'];
const num = (v, d = 1) => (v == null || Number.isNaN(Number(v)) ? '—' : Number(v).toFixed(d));

function telemetryHost(side) {
  const pane = document.getElementById(`rcArmPane-${side}-telemetry`);
  if (!pane) return null;
  let host = document.getElementById(`ngTele-${side}`);
  if (!host) {
    for (const c of pane.children) c.style.display = 'none';      // the template's text log and its Clear
    host = el('div', { id: `ngTele-${side}`, class: 'ng-tele' });
    pane.append(host);
  }
  return host;
}

function chip(text, level) {
  return el('span', { class: `ng-tele-chip${level ? ' ' + level : ''}`, text });
}

function renderTelemetry(st) {
  for (const side of ['left', 'right']) {
    const host = telemetryHost(side);
    if (!host) continue;
    const arm = st && st.arms ? st.arms[side] : null;
    const link = arm ? arm.link : null;
    const fb = link ? link.feedback || {} : null;
    const head = el('div', { class: 'ng-tele-head' });
    const kids = [head];
    if (!arm) {
      head.append(chip('No reading yet'));
    } else {
      head.append(
        chip(arm.connected ? 'Connected' : 'Not connected', arm.connected ? 'good' : 'bad'),
        chip(`E-stop: ${arm.estop || '—'}`, arm.estop === 'CLEAR' ? 'good' : 'bad'),
        chip(`Run mode: ${(fb && fb.run_mode) || arm.controller_mode || '—'}`),
        chip(`Pole: ${num(fb && fb.pole_mm != null ? fb.pole_mm : arm.pole_mm, 0)} mm`));
      if (fb) head.append(chip(fb.stale ? 'Reading: stale' : `Reading: ${num(fb.age_s, 2)} s old`, fb.stale ? 'warn' : 'good'));
    }
    if (!link) {
      kids.push(el('div', { class: 'ng-tele-note', text: st && st.backend === 'stand-in'
        ? 'The stand-in robot has no controller, so there is no live telemetry. Start Lite with tools/run_robot.sh to read the arms.'
        : 'This arm is not linked to its controller: open Robot & mode and Connect it.' }));
    } else {
      const j = fb.joints_deg || [];
      const t = fb.temps_c || [], i = fb.currents_a || [], v = fb.voltages_v || [];
      const rows = [el('tr', {}, el('th', { text: 'Joint' }), el('th', { text: 'Angle °' }), el('th', { text: 'Temp °C' }),
        el('th', { text: 'Current A' }), el('th', { text: 'Voltage V' }))];
      for (let k = 0; k < 7; k += 1) {
        rows.push(el('tr', {}, el('td', { text: `J${k + 1}` }), el('td', { text: num(j[k], 2) }), el('td', { text: num(t[k], 1) }),
          el('td', { text: num(i[k], 2) }), el('td', { text: num(v[k], 1) })));
      }
      kids.push(el('table', {}, ...rows));
      const hand = fb.hand || arm.hand || [];
      kids.push(el('table', {},
        el('tr', {}, el('th', { text: 'Hand' }), ...HAND.map((h) => el('th', { text: h }))),
        el('tr', {}, el('td', { text: '0–1000' }), ...HAND.map((_, k) => el('td', { text: num(hand[k], 0) })))));
      if (fb.controller) {
        kids.push(el('div', { class: 'ng-tele-note',
          text: `Controller: ${num(fb.controller.voltage_v, 1)} V · ${num(fb.controller.current_a, 2)} A`
            + (fb.controller.temperature_c != null ? ` · ${num(fb.controller.temperature_c, 1)} °C` : '') }));
      }
      const errs = Array.isArray(fb.errors) ? fb.errors : [];
      kids.push(errs.length
        ? el('div', { class: 'ng-tele-errors', text: `Error codes: ${errs.join(', ')}  (Robot & mode decodes and clears them)` })
        : el('div', { class: 'ng-tele-note', text: fb.errors ? 'No error codes.' : 'Error codes: not read.' }));
    }
    host.replaceChildren(...kids);
  }
}

// ---------- UI 2.23: the long explanation paragraphs hidden ----------
// (the user, 2 Dec: "remove this kind of unwanted paragraphs all over the UI", about S2's 600-character help text): a
// paragraph, note or hint of HELP_MIN characters or more that only explains (a static text: no id, not a status, a
// warning box, an alert or a question being asked) is hidden, wherever and whenever it is drawn. Short subtitles stay.
const HELP_MIN = 90;
const HELP_IDS = new Set(['liteS1SimNote']);              // explanations that carry an id
const HELP_SEL = 'p, .mini-note, .notice, .lite-s1-hint, .single-image-source-note';
const KEEP = '.lite-confirm, .lite-send, .statusbar, [role="alert"], [role="status"], .lite-standin-warn, .lite-arm-joints, '
  + '.lite-status, .toast, #toast, .lite-arm-live, .lite-arm-devices, .lite-alerts, .audit-result';
let helpTimer = 0;
function hideHelp() {
  helpTimer = 0;
  for (const e of document.querySelectorAll(HELP_SEL)) {
    if (e.dataset.liteHelp !== undefined) continue;
    if ((e.id && !HELP_IDS.has(e.id)) || e.closest(KEEP)) continue;
    const text = e.textContent.trim();
    if (text.length < HELP_MIN || /safety|e-stop|danger/i.test(text)) continue;
    e.dataset.liteHelp = '';
    e.title = '';
  }
}
function watchHelp() {
  hideHelp();
  new MutationObserver(() => { if (!helpTimer) helpTimer = setTimeout(hideHelp, 400); })
    .observe(document.body, { childList: true, subtree: true });
}

// ---------- install ----------
export function installNg() {
  const root = document.documentElement;
  root.classList.add('ng-trim');
  applyLook();
  loadTheme();

  window.startOperatorTour = function startOperatorTour() { /* the guided tour is removed in UI 2.0 */ };

  const home = document.getElementById('view-home');
  if (home) new MutationObserver(leaveHome).observe(home, { attributes: true, attributeFilter: ['class'] });
  setTimeout(leaveHome, 0);

  standinChip();
  document.addEventListener('lite:status', (e) => {
    const st = e.detail || {};
    const c = standinChip();
    if (c) c.hidden = st.backend !== 'stand-in';
    renderTelemetry(st);
    jointChip(st);
    recoverChip(st);
  });

  showVersion();
  watchHelp();
}
