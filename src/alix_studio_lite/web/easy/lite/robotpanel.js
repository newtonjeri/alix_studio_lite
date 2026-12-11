// Robot & mode (decision D30), opened from the status pill in the top bar: Visual sim / Hardware
// sim / Real robot, the connection of each arm, each arm's E-stop (IO3) with Recover (R4), and
// its pole and hand as read back. With ``--robot realman`` the arms' own feedback, live, and what
// Lite is commanding on each controller. Lite always starts in Visual sim; Real needs a confirmation; an
// E-stop blocks motion on both arms. An engineer can make the stand-in's pole or hand fail to
// arrive, to see that nothing runs when staging fails.

import { get, post } from './api.js';
import { confirmDialog, ctx, el, tell } from './ctx.js';

const MODES = [
  ['visual', 'Visual sim', 'The 3D robot moves. No robot commands are sent.'],
  ['hwsim', 'Hardware sim', 'Nothing moves. The controllers run programs in their SIM mode (the arms stay still); the pole and the hand are emulated.'],
  ['real', 'Real robot', 'The arms, the pole and the hand move. Keep the area clear and the E-stop buttons within reach.'],
];
const ESTOP = { CLEAR: 'Clear', ENGAGED: 'E-STOP PRESSED', RECOVERING: 'Released: press Recover', UNKNOWN: 'Unknown: motion blocked',
  NOT_CONFIGURED: 'E-stop input not in E-stop mode: motion blocked', NOT_CONNECTED: 'Not connected' };
const DEVICE_NAMES = { pole: 'Pole', hand: 'Hand' };

let box = null, timer = null;
const errSaid = { left: '', right: '' };          // each controller's errors as last read or cleared here
// UI 2.1: a Connect under way (its button shows it and the panel waits for it: the panel used to be redrawn every
// second meanwhile, so the first press seemed to do nothing and was pressed again), and the pointer held down on the
// panel (a redraw between press and release swallowed the click)
const connecting = { left: false, right: false };
let pressing = false;
// UI 2.1: each arm's power (rm_get_arm_power_state), read when the panel opens and after a switch, never every second
const power = { left: null, right: null };
const CAMERA = { good: 'Connected', weak: 'Loading', none: 'Not connected' };

async function readPower(side) {
  try { power[side] = await get(`/api/robots/${side}/power`); } catch (_) { power[side] = null; }
}

async function switchPower(side, on) {
  const S = side.toUpperCase();
  const yes = await confirmDialog({
    title: `Switch the ${S} arm's power ${on ? 'ON' : 'OFF'}?`,
    body: on ? `The ${S} arm's joints are powered up, as with the teach pendant's power button. Nothing moves.`
      : `The ${S} arm's joints lose power and their brakes hold the arm where it is, as with the teach pendant's power `
        + 'button. The controller stays on and connected. Switch it on again before any move.',
    ok: on ? 'Power ON' : 'Power OFF', danger: !on,
    list: on ? ['The work area around the arm is clear of people.'] : ['The arm is not holding anything that can fall.', 'Nothing is running on this arm.'] });
  if (!yes) return;
  power[side] = { ...(power[side] || {}), busy: true };
  render().catch(() => {});
  try { power[side] = await post(`/api/robots/${side}/power`, { on, confirmed: true }); } catch (err) { tell(err); await readPower(side); }
  render().catch(tell);
  changed();
}

function powerLine(side, a) {
  if (!a.connected) return null;
  const p = power[side];
  const state = !p ? 'not read' : p.busy ? 'switching…' : !p.readable ? 'not readable' : p.on ? 'ON' : 'OFF';
  return el('div', { class: 'lite-arm-power' },
    el('span', { class: `lite-power-state ${p && p.readable && !p.busy ? (p.on ? 'on' : 'off') : ''}`, text: `Arm power: ${state}` }),
    el('button', { class: 'btn light', type: 'button', text: 'Read', disabled: !!(p && p.busy),
      onclick: async () => { await readPower(side); render().catch(tell); } }),
    el('button', { class: 'btn green', type: 'button', text: 'Power ON', disabled: !!(p && (p.busy || p.on === true)),
      onclick: () => switchPower(side, true) }),
    el('button', { class: 'btn red', type: 'button', text: 'Power OFF', disabled: !!(p && (p.busy || p.on === false)),
      onclick: () => switchPower(side, false) }));
}

// UI 2.8 (the user, 2 Dec: the LEFT arm beeped and its pendant said "J6 not enabled" while Lite said all was good):
// each joint's enable and error flag, read with the arm's feedback once a second (robot_link._joint_enable), said on
// the arm's card in red with the pendant's Enable, here "Enable joints" (confirmed first)
const jointsList = (js) => js.map((j) => `J${j}`).join(', ');

export function jointTrouble(f) {
  const jen = f && f.joints_en;
  if (!jen) return null;
  const off = jen.disabled || [], bad = jen.faulted || [];
  if (!off.length && !bad.length) return null;
  return { off, bad, text: [off.length ? `${jointsList(off)} NOT enabled` : '', bad.length ? `${jointsList(bad)} in error` : '']
    .filter(Boolean).join(' · ') };
}

async function enableJoints(side, t) {
  const S = side.toUpperCase();
  const yes = await confirmDialog({
    title: `Enable the ${S} arm's ${jointsList([...new Set([...t.off, ...t.bad])])}?`,
    body: `As the teach pendant's Clear Error and Enable buttons: each joint's error is cleared, then the joint is enabled `
      + 'and holds where it is. Nothing else moves.',
    ok: 'Enable joints',
    list: ['The work area around the arm is clear of people.', 'You know why the joint was disabled (a collision, an overload, power off).'] });
  if (!yes) return;
  try {
    const out = await post(`/api/robots/${side}/enable-joints`, { confirmed: true });
    tell(out.disabled && out.disabled.length ? `${S}: ${jointsList(out.disabled)} still NOT enabled. Check the teach pendant's Joint Status.`
      : `${S}: all joints enabled.`);
  } catch (err) { tell(err); }
  render().catch(tell);
  changed();
}

function jointLine(side, a) {
  if (!a.link) return null;
  const f = a.link.feedback || {};
  const t = jointTrouble(f);
  if (!t) {
    const n = f.joints_en && f.joints_en.enabled ? f.joints_en.enabled.length : null;
    return el('div', { class: 'lite-arm-joints ok' }, el('span', { class: 'lite-dot on' }),
      el('span', { text: f.joints_en ? `Joints: all ${n} enabled, no joint errors` : 'Joints: enable state not read' }));
  }
  return el('div', { class: 'lite-arm-joints bad', role: 'alert' },
    el('div', {}, el('b', { text: `${side.toUpperCase()} arm: ${t.text}.` }),
      el('small', { text: ' The arm cannot move until every joint is enabled (the pendant shows "Enable" for it, and the arm may beep).' })),
    el('button', { class: 'btn red', type: 'button', text: 'Enable joints', onclick: () => enableJoints(side, t) }));
}

function cameraLine(camera) {
  const c = camera || { level: 'none', text: 'not looked at yet' };
  return el('div', { class: 'lite-arm-camera' },
    el('span', { class: `lite-dot ${c.level === 'good' ? 'on' : ''}` }),
    el('span', { text: `Wrist camera (D435): ${CAMERA[c.level] || c.level}` }),
    el('small', { text: ` · ${c.text}` }));
}

// A linked arm's controller errors, read and cleared as its web GUI's Clear Error buttons do (the owner,
// 16 Oct: "Lite should be able to clear errors of any kind"). Nothing moves; STOP's hold still needs Recover.
async function errors(side, clear) {
  errSaid[side] = clear ? 'Clearing…' : 'Reading…';
  render();
  try {
    const e = clear ? await post(`/api/robots/${side}/clear-errors`, {}) : await get(`/api/robots/${side}/errors`);
    errSaid[side] = (clear ? (e.clean ? 'Errors cleared: ' : 'Cleared what can be cleared; still: ') : 'Errors: ')
      + (e.clean ? 'none' : e.text) + '.' + (!e.clean && e.advice ? ` ${e.advice[0].toUpperCase()}${e.advice.slice(1)}.` : '');
  } catch (err) { errSaid[side] = ''; tell(err); }
  render();
}

// The live feedback of a linked arm (robot_link.py): the arm, the pole and the hand, and IO3.
function liveRows(link) {
  const f = link.feedback || {};
  const deg = (q) => (q ? q.map((v) => `${Number(v).toFixed(1)}°`).join(' ') : 'not read');
  const n = `IO${(f.io3 && f.io3.io) || link.estop_io || 3}`;
  const io = f.io3 && f.io3.emulated ? 'emulated (no IO)'
    : f.io3 && f.io3.mode != null ? `${n} mode ${f.io3.mode}, level ${f.io3.level} (${f.io3.pressed ? 'pressed' : 'released'})` : `${n} not read`;
  const silent = (name) => (link.devices?.[name]?.ok === false ? 'NOT ANSWERING' : null);
  return el('div', { class: 'lite-arm-live' },
    el('small', { text: `${link.emulated ? 'Emulated controller' : 'Controller'} ${link.ip}:${link.port} · `
      + (f.busy ? `now: ${f.busy} (only the E-stop is read meanwhile)` : `updated ${f.age_s ?? '?'} s ago`) }),
    el('small', { text: `Arm ${deg(f.joints_deg)} · errors ${f.errors ? (f.errors.length ? f.errors.join(', ') : 'none') : 'not read'}`
      + ` · joints ${jointTrouble(f)?.text || (f.joints_en ? 'all enabled' : 'not read')} · run mode ${f.run_mode || 'not read'}` }),
    el('small', { text: `Pole ${silent('pole') || (f.pole_mm != null ? `${f.pole_mm} mm` : 'not read')}`
      + (f.pole_err ? ` (its driver reports ${f.pole_err.name}${f.pole_err.limit ? ', past its limit' : ''})` : '') + ' · hand '
      + `${silent('hand') || (f.hand ? f.hand.join(', ') : 'not read')} · E-stop ${io}` }));
}

// Each device of a linked arm on its own (the user, 6 Nov): which one does not answer, and why; the Connection page
// asks them all again (Test connection).
function deviceLine(side, a) {
  const devs = a.devices || {};
  const bad = Object.entries(devs).filter(([, d]) => d && d.ok === false);
  if (!a.link) return null;
  return el('div', { class: 'lite-arm-devices' },
    bad.length
      ? bad.map(([name, d]) => el('div', { class: 'fail', text: `${side.toUpperCase()} ${(DEVICE_NAMES[name] || name).toLowerCase()} does not answer: ${d.why || 'no reply'}. Motion is blocked until it answers.` }))
      : el('span', { text: `Pole ${devs.pole?.ok ? 'answers' : 'not judged yet'} · Hand ${devs.hand?.ok ? 'answers' : 'not judged yet'}` }),
    el('button', { class: 'btn light', type: 'button', text: 'Connection…', onclick: () => document.dispatchEvent(new Event('lite:open-connection')) }));
}

async function render() {
  const st = await get('/api/robots/status');
  lastArms = st.arms || {};
  const body = box.querySelector('.lite-robot-body');
  const linked = Object.values(st.arms).some((a) => a.link);
  const modes = el('div', { class: 'lite-mode-choice', role: 'radiogroup', 'aria-label': 'Run mode' },
    MODES.map(([id, name, help]) => {
      return el('button', {
        class: `lite-mode-btn${st.mode === id ? ' active' : ''}`, 'data-mode': id, role: 'radio', 'aria-checked': String(st.mode === id),
        onclick: () => setMode(id),
      }, el('b', { text: name }), el('small', { text: help }));
    }));
  const arms = el('div', { class: 'lite-arm-rows' }, ['left', 'right'].map((side) => {
    const a = st.arms[side];
    const ip = a.connected ? el('small', { text: ` ${a.ip}` })
      : el('input', { class: 'lite-ip', value: a.ip, 'aria-label': `${side} controller address`, inputmode: 'decimal' });
    return el('div', { class: `lite-arm-row ${side}` },
      el('div', {}, el('span', { class: `badge ${side === 'left' ? 'blue' : 'orange'}`, text: `${side.toUpperCase()} RM75` }), ip),
      el('div', { class: 'lite-arm-state' }, el('span', { class: `lite-dot ${a.connected ? 'on' : ''}` }),
        connecting[side] ? 'Connecting…' : a.connected ? (a.link ? 'Connected' : 'Stand-in only (no arm data)') : 'Not connected'),
      el('div', { class: `lite-estop ${a.estop}`, title: `E-stop input ${a.estop_io || 'IO3'}` },
        a.stopped ? 'Stopped by STOP: press Recover' : `E-stop: ${ESTOP[a.estop] || a.estop}`),
      a.connected && !a.link ? el('small', { class: 'lite-arm-readback', text: `Pole ${a.pole_mm} mm · hand ${a.hand.join(', ')}`
        + (a.faults && a.faults.length ? ` · test fault: ${a.faults.join(' and ')} will not arrive` : '') }) : null,
      el('div', { class: 'cta-row' },
        a.estop === 'RECOVERING' ? el('button', { class: 'btn orange', text: 'Recover', onclick: () => act(`/api/robots/${side}/recover`) }) : null,
        a.connected
          ? el('button', { class: 'btn light', text: 'Disconnect', onclick: () => act(`/api/robots/${side}/disconnect`) })
          : el('button', { class: 'btn', text: connecting[side] ? 'Connecting…' : 'Connect', disabled: connecting[side],
            onclick: (e) => connectSides({ [side]: e.target.closest('.lite-arm-row').querySelector('.lite-ip')?.value.trim() }) }),
        a.link ? el('button', { class: 'btn light', text: 'Read errors', onclick: () => errors(side, false) }) : null,
        a.link ? el('button', { class: 'btn light', text: 'Clear errors', onclick: () => errors(side, true) }) : null),
      a.link && errSaid[side] ? el('small', { class: 'lite-arm-errors', text: errSaid[side] }) : null,
      deviceLine(side, a),
      jointLine(side, a),
      powerLine(side, a),
      side === 'right' ? cameraLine(st.camera) : null,
      a.link ? liveRows({ ...a.link, devices: a.devices }) : null);
  }));
  // both arms at once (the owner, 14 Oct); each still uses the address in its own row
  const sides = ['left', 'right'];
  const all = el('div', { class: 'cta-row lite-arms-all' },
    el('button', { class: 'btn', text: sides.some(s => connecting[s]) ? 'Connecting…' : 'Connect all',
      disabled: sides.every(s => st.arms[s].connected) || sides.some(s => connecting[s]), onclick: () => connectAll(body) }),
    el('button', { class: 'btn light', text: 'Disconnect all', disabled: !sides.some(s => st.arms[s].connected), onclick: disconnectAll }),
    // UI 2.29 (the user, 2 Dec: "after the E-stop is released, one button to recover all; now each arm is recovered one by
    // one"): RECOVER ALL, shown while either arm waits for Recover (its E-stop released, or held after STOP)
    sides.some(needsRecover) ? el('button', { class: 'btn orange lite-recover-all', text: `RECOVER ALL (${sides.filter(needsRecover).map(s => s.toUpperCase()).join(' + ')})`,
      onclick: () => recoverAll(sides.filter(needsRecover)) }) : null);
  const note = el('div', { class: `statusbar ${st.motion_block ? 'warn' : 'ok'}` },
    st.motion_block || `${st.label}.` + (linked ? ' In Real the arms, the poles and the hands move (the pole and the hand at 50 % speed); in Hardware sim the controllers run in their SIM mode.'
      : ' The stand-in: every robot screen works and nothing moves.'));
  // UI 2.6 (the user, 2 Dec: "arm data not received after click Connect all"): Lite started without --robot realman
  // only connects its stand-in, so it says so first, with the command that starts it with the arms
  const standin = st.backend === 'stand-in' ? el('div', { class: 'statusbar warn lite-standin-warn' },
    el('b', { text: 'Lite is running WITHOUT the real arms (stand-in). ' }),
    'Connect all only connects the stand-in: no data comes from the arms and nothing moves. Close Lite (Ctrl+C in its terminal) and start it with ',
    el('code', { text: 'bash tools/run_robot.sh' }), '.') : null;
  body.replaceChildren(...[standin, modes, all, arms, note].filter(Boolean));
  if (robotControlUnlocked) {
    body.append(el('details', { class: 'advanced' }, el('summary', { text: 'Engineer: E-stop test (stand-in robot)' }),
      el('div', { class: 'advanced-body cta-row' }, ['left', 'right'].filter(side => !st.arms[side].link).flatMap(side => [
        el('button', { class: 'btn outline', text: `Press ${side.toUpperCase()} E-stop`, onclick: () => act(`/api/robots/${side}/estop-test`, { pressed: true }) }),
        el('button', { class: 'btn outline', text: `Release ${side.toUpperCase()}`, onclick: () => act(`/api/robots/${side}/estop-test`, { pressed: false }) }),
      ]))));
    if (st.backend === 'stand-in') {
      body.append(el('details', { class: 'advanced' }, el('summary', { text: 'Engineer: staging failure test (stand-in robot)' }),
        el('div', { class: 'advanced-body' },
          el('p', { class: 'mini-note', text: 'A failing pole stops short; a failing hand closes only half way. Every run, playback '
            + 'and move to a start then ends at the read-back, before the arm moves.' }),
          el('div', { class: 'lite-fault-grid' }, ['left', 'right'].flatMap(side => ['pole', 'hand'].map(part => {
            const on = (st.arms[side].faults || []).includes(part);
            return el('label', { class: 'checkrow' },
              el('input', { type: 'checkbox', checked: on, onchange: (e) => act(`/api/robots/${side}/fault`, { [part]: e.target.checked }) }),
              el('span', { text: `${side.toUpperCase()} ${part} fails to arrive` }));
          }))))));
    }
  }
}

const changed = () => document.dispatchEvent(new CustomEvent('lite:mode'));

async function act(url, body = {}) {
  try { await post(url, body); } catch (err) { tell(err); }
  render().catch(tell);
  changed();
}

// Both arms at once (UI 2.1: each arm's link is its own process), so a refusal names its arm and the other still
// connects; the buttons say "Connecting…" until both have answered, and one press is enough.
const needsRecover = (side) => { const a = lastArms[side]; return !!a && a.connected && (a.estop === 'RECOVERING' || !!a.stopped); };
let lastArms = {};

// Both arms recovered with one press, one after the other (each its own Recover, R4): an arm that is refused (its E-stop
// pressed again, a fault) is said, and the other is still recovered.
async function recoverAll(sides) {
  const said = [];
  for (const side of sides) {
    try { await post(`/api/robots/${side}/recover`, {}); said.push(`${side.toUpperCase()} recovered`); } catch (err) {
      said.push(`${side.toUpperCase()} not recovered: ${err.message}`);
    }
  }
  const bad = said.some((x) => x.includes('not recovered'));
  if (bad) window.toast(said.join(' · '), 'warn');
  else window.toast(`${said.join(' · ')}.`, 'good');
  render().catch(tell);
  changed();
}

async function connectSides(ips) {
  const sides = Object.keys(ips).filter((s) => ips[s] !== undefined && !connecting[s]);
  if (!sides.length) return;
  for (const s of sides) connecting[s] = true;
  render().catch(() => {});
  const linked = [];
  await Promise.all(sides.map(async (side) => {
    try {
      const a = await post(`/api/robots/${side}/connect`, { ip: ips[side] || undefined });
      if (a && a.link) linked.push(side);
      await readPower(side);
    } catch (err) { tell(err); }
    finally { connecting[side] = false; }
  }));
  render().catch(tell);
  changed();
  if (linked.length) readControllers(linked).catch(() => {});
}

// UI 2.28 (the user, 2 Dec: "when I connect the real robot, the controller's programs and everything related refresh
// automatically"): after a Connect to the real arms, each connected controller is read completely (its programs and
// global points), then every list made from it follows (lite:controller): S2's programs and points, S1's slots, the
// start poses, the Trajectory Viewer and Data Management when open.
async function readControllers(sides) {
  const q = ctx.pid ? `?pid=${encodeURIComponent(ctx.pid)}&refresh=1` : '?refresh=1';
  const d = await get(`/api/library/programs${q}`);
  for (const side of sides) document.dispatchEvent(new CustomEvent('lite:controller', { detail: { side, from: 'connect' } }));
  const said = sides.map((s) => `${s.toUpperCase()} ${((d.arms || {})[s]?.programs || []).length} programs`);
  window.toast(`Connected: read from the controller${sides.length > 1 ? 's' : ''}: ${said.join(', ')}. Every list follows.`, 'good');
}

async function connectAll(body) {
  // an arm connected already shows no address field: it is left as it is
  const ips = Object.fromEntries(['left', 'right'].map(s => [s, body.querySelector(`.lite-arm-row.${s} .lite-ip`)?.value.trim()]));
  await connectSides(ips);
}

async function disconnectAll() {
  for (const side of ['left', 'right']) await post(`/api/robots/${side}/disconnect`, {}).catch(() => {});
  render().catch(tell);
  changed();
}

async function setMode(mode) {
  try {
    await post('/api/robots/mode', { mode });
  } catch (err) {
    if (err.code === 'confirm') {
      const yes = await confirmDialog({ title: 'Switch to the real robot?', body: 'From now on, Real Test, moves and playback move the physical arms.',
        ok: 'Yes, use the real robot', list: ['The work area is clear of people.', 'Both red E-stop buttons are within reach.'] });
      if (yes) await post('/api/robots/mode', { mode, confirmed: true }).catch(tell);
    } else tell(err);
  }
  render().catch(tell);
  changed();
}

function live() {                                    // the feedback, once a second while the panel is open
  clearInterval(timer);
  timer = setInterval(() => {
    if (!box?.classList.contains('show')) { clearInterval(timer); return; }
    if (box.contains(document.activeElement) && document.activeElement.tagName === 'INPUT') return;
    if (pressing) return;                              // a press under way on the panel: its click must land
    render().catch(() => {});
  }, 1000);
}

export function openRobotPanel() {
  if (!box) {
    box = el('div', { class: 'modal lite-robot-panel', onclick: (e) => { if (e.target === box) close(); } },
      el('div', { class: 'modal-card accessible-modal' },
        el('div', { class: 'section-head' }, el('div', {}, el('h3', { text: 'Robot & mode' }),
          el('p', { class: 'mini-note', text: 'Choose where the region steps run, and connect the arms.' })),
        el('button', { class: 'btn light', text: '✕', 'aria-label': 'Close', onclick: () => close() })),
        el('div', { class: 'lite-robot-body' })));
    box.addEventListener('pointerdown', () => { pressing = true; });
    document.addEventListener('pointerup', () => { setTimeout(() => { pressing = false; }, 250); });
    document.body.append(box);
  }
  box.classList.add('show');
  render().catch(tell);
  Promise.all(['left', 'right'].map(readPower)).then(() => render().catch(() => {}));
  live();
}

function close() { box?.classList.remove('show'); }

export function installRobotPanel() {
  const pill = document.querySelector('.topbar .mode-pill');
  if (pill) {
    pill.setAttribute('role', 'button');
    pill.tabIndex = 0;
    pill.addEventListener('click', openRobotPanel);
    pill.addEventListener('keydown', (e) => { if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); openRobotPanel(); } });
  }
  document.addEventListener('lite:open-robot-panel', openRobotPanel);
  document.addEventListener('keydown', (e) => { if (e.key === 'Escape' && box?.classList.contains('show')) close(); });
}
