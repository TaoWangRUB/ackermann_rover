// Drives the Control Center page in headless Chrome over CDP for the page proof
// of the multi-rover Control Center (tasks 8.5 page part and 8.6). Run by
// page_proof.sh; it only clicks, reads the DOM and records the page's network
// traffic. The verdicts are made afterwards by page_proof_verdicts.py from
// these files and the stack's records.
//
// usage: node page_proof.mjs <cdp port> <page url> <single|multi|m7|m8> <out dir>
//        (CC_CONTAINER: the proof stack's Control Center container, for M9)
//
// Writes into <out dir>: network.jsonl (every request and socket the page
// opened, CDP Network events), states.json (DOM readings), marks.json (host
// epoch times of the steps, ms) and the screenshots.
import { execFileSync } from 'node:child_process';
import { appendFileSync, writeFileSync } from 'node:fs';

const [cdpPort, base, scenario, out] = process.argv.slice(2);
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

const target = await (await fetch(`http://127.0.0.1:${cdpPort}/json/new?about:blank`, { method: 'PUT' })).json();
const ws = new WebSocket(target.webSocketDebuggerUrl);
await new Promise((r) => { ws.onopen = r; });
let nextId = 0;
const pending = new Map();
const netLog = `${out}/network.jsonl`;
writeFileSync(netLog, '');
const net = (entry) => appendFileSync(netLog, `${JSON.stringify({ t: Date.now(), ...entry })}\n`);
ws.onmessage = (e) => {
  const msg = JSON.parse(e.data);
  if (msg.id && pending.has(msg.id)) { pending.get(msg.id)(msg); pending.delete(msg.id); return; }
  const p = msg.params || {};
  if (msg.method === 'Network.requestWillBeSent') {
    net({ kind: 'request', method: p.request.method, url: p.request.url, postData: p.request.postData, type: p.type });
  } else if (msg.method === 'Network.responseReceived') {
    net({ kind: 'response', url: p.response.url, status: p.response.status });
  } else if (msg.method === 'Network.webSocketCreated') {
    net({ kind: 'ws-created', url: p.url, requestId: p.requestId });
  } else if (msg.method === 'Network.webSocketHandshakeResponseReceived') {
    net({ kind: 'ws-handshake', requestId: p.requestId, status: p.response.status });
  } else if (msg.method === 'Network.webSocketClosed') {
    net({ kind: 'ws-closed', requestId: p.requestId });
  }
};
const cdp = (method, params = {}) => new Promise((resolve) => {
  const id = ++nextId;
  pending.set(id, resolve);
  ws.send(JSON.stringify({ id, method, params }));
});
const evaluate = async (expression) => {
  const r = await cdp('Runtime.evaluate', { expression, returnByValue: true, awaitPromise: true });
  if (r.result?.exceptionDetails) throw new Error(JSON.stringify(r.result.exceptionDetails).slice(0, 400));
  return r.result?.result?.value;
};
const shot = async (name) => {
  const r = await cdp('Page.captureScreenshot', { format: 'png', captureBeyondViewport: true });
  writeFileSync(`${out}/${name}.png`, Buffer.from(r.result.data, 'base64'));
};
const go = async (path) => { await cdp('Page.navigate', { url: `${base}${path}` }); };
const marks = {};
const mark = (name) => { marks[name] = Date.now(); };
const states = {};

await cdp('Network.enable');
await cdp('Page.enable');
await cdp('Runtime.enable');
await cdp('Emulation.setDeviceMetricsOverride', { width: 1400, height: 1000, deviceScaleFactor: 1, mobile: false });

const state = () => evaluate(`(() => ({
  at: Date.now(),
  search: location.search,
  roverbar: !!document.querySelector('.roverbar'),
  chips: [...document.querySelectorAll('.rover-chip')].map((c) => ({
    name: c.querySelector('.rover-chip-name')?.textContent,
    state: c.querySelector('.rover-chip-state')?.textContent,
    selected: c.classList.contains('is-selected'),
  })),
  cardTitles: [...document.querySelectorAll('.card-title')].map((h) => h.textContent),
  vitals: [...document.querySelectorAll('.vital')].map((v) => v.textContent),
  topButtons: [...document.querySelectorAll('.topbar-actions button')].map((b) => b.textContent),
  driveChecked: document.querySelector('#drive-enable')?.checked ?? null,
  driveDisabled: document.querySelector('#drive-enable')?.disabled ?? null,
  speed: document.querySelector('#drive-speed')?.value ?? null,
  steering: document.querySelector('#drive-steering')?.value ?? null,
  toasts: [...document.querySelectorAll('.toast')].map((t) => ({ text: t.querySelector('span')?.textContent, className: t.className })),
  text: document.body.innerText,
}))()`);
const read = async (name) => { states[name] = await state(); return states[name]; };
const waitFor = async (expression, timeoutMs) => {
  const until = Date.now() + timeoutMs;
  while (Date.now() < until) {
    // Right after a navigate the new document may have no body yet: an
    // error there means "not yet", not a failed run.
    if (await evaluate(expression).catch(() => false)) return true;
    await sleep(250);
  }
  return false;
};
const clickChip = (name, which) => evaluate(`(() => {
  const chip = [...document.querySelectorAll('.rover-chip')].find((c) => c.querySelector('.rover-chip-name').textContent === ${JSON.stringify(name)});
  chip.querySelector(${JSON.stringify(which)}).click();
  return true;
})()`);
const clickButton = (text) => evaluate(`(() => {
  const b = [...document.querySelectorAll('button')].find((x) => x.textContent.trim() === ${JSON.stringify(text)} && !x.disabled);
  if (!b) return false;
  b.click();
  return true;
})()`);
// A range input as React sees a user move it.
const setRange = (id, value) => evaluate(`(() => {
  const el = document.getElementById(${JSON.stringify(id)});
  Object.getOwnPropertyDescriptor(HTMLInputElement.prototype, 'value').set.call(el, ${JSON.stringify(String(value))});
  el.dispatchEvent(new Event('input', { bubbles: true }));
  el.dispatchEvent(new Event('change', { bubbles: true }));
  return el.value;
})()`);
const notes = [];
// Every toast the page shows, with the time it appeared (a MutationObserver,
// installed again after each page load).
const installToastLog = () => evaluate(`(() => {
  window.__toastLog = window.__toastLog || [];
  const box = document.querySelector('.toasts');
  if (!box || box.__logged) return !!box;
  box.__logged = true;
  const seen = new WeakSet();
  const scan = () => {
    for (const el of box.querySelectorAll('.toast')) {
      if (seen.has(el)) continue;
      seen.add(el);
      window.__toastLog.push({ t: Date.now(), text: el.querySelector('span')?.textContent || '' });
    }
  };
  new MutationObserver(scan).observe(box, { childList: true });
  scan();
  return true;
})()`);
const toastLog = async (name) => { states[name] = { ...(await state()), toastLog: await evaluate('window.__toastLog || []') }; };
const loadRover = async (id) => {
  await go(`/?rover=${id}`);
  await waitFor(`document.body.innerText.includes('LIVE')`, 15000);
  await sleep(1000);
  await installToastLog();
};
const chipStates = () => evaluate(`[...document.querySelectorAll('.rover-chip-state')].map((s) => s.textContent)`);

if (scenario === 'single') {
  mark('load');
  await go('/');
  await waitFor(`document.body.innerText.includes('LIVE')`, 15000);
  await sleep(1000);
  await read('single');
  await shot('single');
  mark('end');
} else if (scenario === 'multi') {
  // M1
  mark('m1');
  await go('/');
  await waitFor(`document.querySelectorAll('.rover-chip').length > 0`, 15000);
  await sleep(3000);
  await read('m1');
  await shot('multi_choose');
  // M2
  mark('m2_alfa');
  await go('/?rover=alfa');
  await waitFor(`document.body.innerText.includes('LIVE')`, 15000);
  await sleep(1500);
  await read('m2_alfa');
  await shot('multi_alfa');
  mark('m2_bravo');
  await go('/?rover=bravo');
  await waitFor(`document.body.innerText.includes('LIVE')`, 15000);
  await sleep(1500);
  await read('m2_bravo');
  await shot('multi_bravo');
  // M3
  mark('m3');
  await go('/?rover=sim');
  await sleep(4000);
  await read('m3');
  await shot('multi_sim_no_data');
  // M4: arm alfa through the page (two clicks), drive, switch to bravo.
  mark('m4_load');
  await go('/?rover=alfa');
  await waitFor(`document.body.innerText.includes('LIVE')`, 15000);
  await sleep(1000);
  mark('m4_arm');
  const armFirst = await clickButton('Arm');
  await sleep(300);
  const armSecond = await clickButton('Click again to arm');
  notes.push(`arm through the page: first click ${armFirst}, confirm click ${armSecond}`);
  if (!armFirst || !armSecond) {
    // The page offers Arm only once a drive mode is active, and a fake rover
    // never reports one: arm alfa with one POST from outside the page (not in
    // the page's network log), as the lead's brief allows.
    const res = await fetch(`${base}/api/command`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ cmd_type: 'arm', params: {}, issued_by: 'page_proof', rover: 'alfa' }),
    });
    notes.push(`page offered no Arm; armed by POST /api/command rover alfa: HTTP ${res.status} ${await res.text()}`);
  }
  const driveReady = await waitFor(`!!document.querySelector('#drive-enable') && !document.querySelector('#drive-enable').disabled`, 10000);
  notes.push(`drive switch enabled after arming: ${driveReady}`);
  await read('m4_armed');
  mark('m4_drive_on');
  await evaluate(`document.querySelector('#drive-enable').click()`);
  await sleep(300);
  notes.push(`speed slider set to ${await setRange('drive-speed', 1.0)}, steering to ${await setRange('drive-steering', 0.3)}`);
  await sleep(2200);
  await read('m4_driving');
  mark('m4_click');
  await clickChip('Bravo', '.rover-chip-select');
  await sleep(3000);
  await read('m4_after_switch');
  await shot('after_switch');
  mark('m4_after');
  // Disarm alfa again, through the page.
  await go('/?rover=alfa');
  await waitFor(`document.body.innerText.includes('LIVE')`, 15000);
  await sleep(1000);
  mark('m4_disarm');
  notes.push(`disarm through the page: ${await clickButton('Disarm Alfa')}`);
  await waitFor(`document.body.innerText.includes('DISARMED')`, 8000);
  await sleep(2000);
  await read('m4_disarmed');
  // M5: alfa selected, E-STOP on bravo's chip.
  mark('m5');
  await clickChip('Bravo', '.estop-chip');
  await waitFor(`[...document.querySelectorAll('.toast')].some((t) => t.textContent.includes('E-STOP confirmed') || t.textContent.includes('NOT confirmed'))`, 9000);
  await sleep(500);
  await read('m5');
  await shot('after_chip_estop');
  mark('m5_end');
  await sleep(1500);
  // M9: the private Control Center container stopped, then started again.
  const cc = process.env.CC_CONTAINER;
  mark('m9_stop');
  execFileSync('docker', ['stop', cc], { stdio: 'ignore' });
  mark('m9_stopped');
  await sleep(1000);
  const downSamples = [];
  const until = Date.now() + 5000;
  while (Date.now() < until) {
    downSamples.push({ t: Date.now(), chips: await chipStates() });
    await sleep(500);
  }
  states.m9_down_samples = downSamples;
  await read('m9_down');
  await shot('m9_while_down');
  mark('m9_start');
  execFileSync('docker', ['start', cc], { stdio: 'ignore' });
  mark('m9_started');
  const upSamples = [];
  const upUntil = Date.now() + 30000;
  while (Date.now() < upUntil) {
    const chips = await chipStates();
    upSamples.push({ t: Date.now(), chips });
    if (chips.length && chips.every((c) => c !== 'No fleet link')) break;
    await sleep(500);
  }
  states.m9_up_samples = upSamples;
  await sleep(500);
  await read('m9_after');
  await shot('m9_after_restart');
  mark('end');
} else if (scenario === 'm7') {
  // M7: an E-STOP whose answer comes 3 s later, and a switch to bravo before it.
  for (const [variant, press] of [['top', 'E-STOP Alfa'], ['chip', null]]) {
    await loadRover('alfa');
    mark(`m7_${variant}_press`);
    if (press) await clickButton(press); else await clickChip('Alfa', '.estop-chip');
    await sleep(400);
    mark(`m7_${variant}_switch`);
    await clickChip('Bravo', '.rover-chip-select');
    await sleep(1500);
    await shot(`m7_${variant}_after_switch`);
    await sleep(5000);
    await toastLog(`m7_${variant}`);
    await shot(`m7_${variant}_answer`);
    mark(`m7_${variant}_end`);
    await sleep(1000);
  }
  mark('end');
} else if (scenario === 'm8') {
  // M8: an E-STOP that is never answered, a switch, then newer toasts.
  await loadRover('alfa');
  mark('m8_press');
  await clickButton('E-STOP Alfa');
  await sleep(400);
  mark('m8_switch');
  await clickChip('Bravo', '.rover-chip-select');
  const sticky = await waitFor(`[...document.querySelectorAll('.toast')].some((t) => t.textContent.startsWith('Alfa: E-STOP NOT confirmed'))`, 9000);
  mark('m8_sticky');
  notes.push(`sticky toast seen by the driver: ${sticky}`);
  // Newer toasts: chip E-STOPs of the other rovers, each answered with a 'sent' toast.
  for (const name of ['Bravo', 'Sim', 'Bravo', 'Sim', 'Bravo']) {
    await clickChip(name, '.estop-chip');
    await sleep(300);
  }
  await sleep(1500);
  await toastLog('m8_after_newer');
  await shot('m8_sticky_after_newer');
  mark('m8_newer_done');
  await sleep(6000);
  await toastLog('m8_end');
  mark('end');
}

writeFileSync(`${out}/states.json`, JSON.stringify(states, null, 2));
writeFileSync(`${out}/marks.json`, JSON.stringify({ marks, notes }, null, 2));
await fetch(`http://127.0.0.1:${cdpPort}/json/close/${target.id}`);
ws.close();
console.log(`page_proof ${scenario}: done; ${notes.join('; ')}`);
