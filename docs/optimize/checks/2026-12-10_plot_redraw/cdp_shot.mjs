// Drive headless Chrome over the DevTools protocol: log in to Lite, run page steps, save screenshots + console errors.
// usage: node cdp_shot.mjs <base-url> <out-dir> <steps.json>
// steps: [{"eval": "js"}, {"wait": ms}, {"shot": "name"}, {"click": "button text"}]
import { spawn } from 'node:child_process';
import { writeFileSync, readFileSync, mkdirSync } from 'node:fs';

const [base, out, stepsFile] = process.argv.slice(2);
const steps = JSON.parse(readFileSync(stepsFile, 'utf8'));
mkdirSync(out, { recursive: true });
const PORT = 9333;
const chrome = spawn('/usr/bin/google-chrome', ['--headless=new', '--disable-gpu', '--no-first-run', `--remote-debugging-port=${PORT}`,
  `--user-data-dir=${out}/profile`, '--window-size=1600,1000', 'about:blank'], { stdio: 'ignore' });
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
let ws, id = 0;
const pending = new Map(), errors = [];
try {
  let targets;
  for (let i = 0; i < 50; i++) {
    try { targets = await (await fetch(`http://127.0.0.1:${PORT}/json/list`)).json(); if (targets.some((t) => t.type === 'page')) break; } catch {}
    await sleep(200);
  }
  ws = new WebSocket(targets.find((t) => t.type === 'page').webSocketDebuggerUrl);
  await new Promise((r) => ws.addEventListener('open', r));
  ws.addEventListener('message', (ev) => {
    const m = JSON.parse(ev.data);
    if (m.id && pending.has(m.id)) { pending.get(m.id)(m); pending.delete(m.id); return; }
    if (m.method === 'Runtime.exceptionThrown') errors.push('EXCEPTION ' + (m.params.exceptionDetails.exception?.description || m.params.exceptionDetails.text).slice(0, 400));
    if (m.method === 'Runtime.consoleAPICalled' && ['error', 'warning'].includes(m.params.type))
      errors.push(m.params.type.toUpperCase() + ' ' + m.params.args.map((a) => a.value ?? a.description ?? '').join(' ').slice(0, 400));
    if (m.method === 'Log.entryAdded' && ['error', 'warning'].includes(m.params.entry.level))
      errors.push('LOG ' + m.params.entry.level + ' ' + m.params.entry.text.slice(0, 300) + ' ' + (m.params.entry.url || ''));
  });
  const send = (method, params = {}) => new Promise((r) => { const i = ++id; pending.set(i, r); ws.send(JSON.stringify({ id: i, method, params })); });
  const evaluate = async (expr) => {
    const r = await send('Runtime.evaluate', { expression: expr, awaitPromise: true, returnByValue: true });
    if (r.result?.exceptionDetails) return 'EVAL ERROR: ' + (r.result.exceptionDetails.exception?.description || r.result.exceptionDetails.text);
    return r.result?.result?.value;
  };
  await send('Runtime.enable'); await send('Log.enable'); await send('Page.enable');
  await send('Page.navigate', { url: base });
  await sleep(2500);
  // log in as the operator (PIN 1234) through the page's own form
  const login = await evaluate(`(async () => {
    const pin = document.querySelector('input[type=password]');
    if (!pin) return 'no PIN field';
    pin.focus(); pin.value = '1234'; pin.dispatchEvent(new Event('input', { bubbles: true }));
    const b = [...document.querySelectorAll('button')].find((x) => /open asl/i.test(x.textContent));
    if (!b) return 'no Open ASL button';
    b.click(); await new Promise((r) => setTimeout(r, 2500));
    return 'clicked; pin field still there: ' + !!document.querySelector('input[type=password]');
  })()`);
  console.log('login:', login);
  for (const s of steps) {
    if (s.wait) await sleep(s.wait);
    if (s.eval) console.log('eval:', JSON.stringify(await evaluate(s.eval)).slice(0, 1500));
    if (s.click) console.log('click:', await evaluate(`(() => { const b = [...document.querySelectorAll('button')].find((x) => x.offsetParent && x.textContent.trim().includes(${JSON.stringify(s.click)})); if (!b) return 'not found'; b.click(); return 'clicked'; })()`));
    if (s.shot) {
      const r = await send('Page.captureScreenshot', { format: 'png', captureBeyondViewport: !!s.full });
      writeFileSync(`${out}/${s.shot}.png`, Buffer.from(r.result.data, 'base64'));
      console.log('shot:', `${out}/${s.shot}.png`);
    }
  }
  writeFileSync(`${out}/errors.txt`, errors.join('\n'));
  console.log(`console errors/warnings: ${errors.length}`);
  for (const e of errors.slice(0, 15)) console.log('  ' + e);
} finally {
  try { ws?.close(); } catch {}
  chrome.kill('SIGTERM');
}
