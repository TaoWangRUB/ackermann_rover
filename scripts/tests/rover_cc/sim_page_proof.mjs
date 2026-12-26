// Drives the multi-rover Control Center page in headless Chrome over CDP for
// the page-driven simulator proof (tasks 8.3 and 8.6): rover `sim` is a running
// simulator session, rover `fake` a fake rover of the private proof stack. Run
// by sim_rover_proof.sh --via-page; it only clicks, reads the DOM and records.
// The verdicts are made afterwards by sim_page_verdicts.py.
//
// usage: node sim_page_proof.mjs <cdp port> <Control Center url> <out dir>
//
// Steps, as an operator would do them:
//   bar     load the page with no rover in the address, wait (<= 120 s) until
//           fake's chip is fresh, press fake's chip E-STOP, watch 8 s without
//           navigating (the stack's fake never answers it); then, still
//           without navigating, until the "NOT confirmed" toast has been on
//           screen 7.5 s (longer than a plain toast's 7 s; at most 16 s after
//           the press)
//   fresh   load ?rover=sim, wait (<= 120 s) until Sim's and fake's chips are
//           fresh and the vitals say LINK LIVE
//   arm     the Drive readiness card's Arm, then its "Click again to arm"
//           (waits <= 60 s for an enabled Arm there). Never clicks an Activate
//           button: if the card asks for a mode or offers no Arm, it records
//           the card and arms with ONE REST POST (not from the page) so that
//           the later steps still run.
//   drive   Manual drive on, speed 0.5 m/s, steering 0, held 6 s
//   switch  with drive on, a click on fake's chip; then 6 s for the odometry
//   estop   fake still selected: Sim's chip E-STOP; 9 s for the answer
//
// Writes into <out dir>: network.jsonl (CDP Network events of the page),
// states.json (DOM readings), marks.json (host epoch ms of each step, notes,
// REST set-up commands), samples.json (sim's /api/status and /api/ego read by
// this script every 250 ms from outside the page), api_rovers.json and the
// screenshots. Files are written even when a step throws.
import { appendFileSync, writeFileSync } from 'node:fs';

const [cdpPort, base, out] = process.argv.slice(2);
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const NOT_FRESH = ['No data', 'No telemetry', 'Armed? No telemetry', 'No fleet link'];

const rovers = (await (await fetch(`${base}/api/rovers`)).json()).rovers || [];
writeFileSync(`${out}/api_rovers.json`, JSON.stringify(rovers, null, 2));
const nameOf = (id) => (rovers.find((r) => r.id === id) || {}).name || id;
const SIM = nameOf('sim');
const FAKE = nameOf('fake');

// ── CDP ──────────────────────────────────────────────────────────────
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
const waitFor = async (expression, timeoutMs) => {
  const until = Date.now() + timeoutMs;
  while (Date.now() < until) {
    // Right after a navigate the new document may have no body yet.
    if (await evaluate(expression).catch(() => false)) return true;
    await sleep(250);
  }
  return false;
};

await cdp('Network.enable');
await cdp('Page.enable');
await cdp('Runtime.enable');
await cdp('Emulation.setDeviceMetricsOverride', { width: 1400, height: 1000, deviceScaleFactor: 1, mobile: false });

const marks = {};
const mark = (name) => { marks[name] = Date.now(); };
const states = {};
const notes = [];
const restCommands = [];

const state = () => evaluate(`(() => ({
  at: Date.now(),
  search: location.search,
  cardTitles: [...document.querySelectorAll('.card-title')].map((h) => h.textContent),
  chips: [...document.querySelectorAll('.rover-chip')].map((c) => ({
    name: c.querySelector('.rover-chip-name')?.textContent,
    state: c.querySelector('.rover-chip-state')?.textContent,
    selected: c.classList.contains('is-selected'),
  })),
  vitals: [...document.querySelectorAll('.vital')].map((v) => v.textContent),
  readiness: document.querySelector('section.card.ready')?.innerText ?? null,
  driveChecked: document.querySelector('#drive-enable')?.checked ?? null,
  driveDisabled: document.querySelector('#drive-enable')?.disabled ?? null,
  speed: document.querySelector('#drive-speed')?.value ?? null,
  steering: document.querySelector('#drive-steering')?.value ?? null,
  toasts: [...document.querySelectorAll('.toast')].map((t) => ({ text: t.querySelector('span')?.textContent, className: t.className })),
  toastLog: window.__toastLog || [],
}))()`);
const read = async (name) => { states[name] = await state(); return states[name]; };
const clickChip = (name, which) => evaluate(`(() => {
  const chip = [...document.querySelectorAll('.rover-chip')].find((c) => c.querySelector('.rover-chip-name')?.textContent === ${JSON.stringify(name)});
  const el = chip && chip.querySelector(${JSON.stringify(which)});
  if (!el) return false;
  el.click();
  return true;
})()`);
// A button of the Drive readiness card, by its text, only when enabled.
const readinessButton = (text, click) => evaluate(`(() => {
  const card = document.querySelector('section.card.ready');
  const b = card && [...card.querySelectorAll('button')].find((x) => x.textContent.trim() === ${JSON.stringify(text)} && !x.disabled);
  if (!b) return false;
  if (${click ? 'true' : 'false'}) b.click();
  return true;
})()`);
const readinessActivate = () => evaluate(`(() => {
  const card = document.querySelector('section.card.ready');
  return card ? [...card.querySelectorAll('button')].map((x) => x.textContent.trim()).filter((t) => t.startsWith('Activate')) : [];
})()`);
// A range input as React sees a user move it.
const setRange = (id, value) => evaluate(`(() => {
  const el = document.getElementById(${JSON.stringify(id)});
  Object.getOwnPropertyDescriptor(HTMLInputElement.prototype, 'value').set.call(el, ${JSON.stringify(String(value))});
  el.dispatchEvent(new Event('input', { bubbles: true }));
  el.dispatchEvent(new Event('change', { bubbles: true }));
  return el.value;
})()`);
// Every toast the page shows, with the time it appeared. The toast box lives
// above the rover page, so it survives a switch of rover.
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
      window.__toastLog.push({ t: Date.now(), text: el.querySelector('span')?.textContent || '', className: el.className });
    }
  };
  new MutationObserver(scan).observe(box, { childList: true });
  scan();
  return true;
})()`);

// ── sim's status and odometry, read from outside the page ────────────
const samples = [];
let sampling = true;
const getJson = async (path) => {
  try {
    const r = await fetch(`${base}${path}`, { signal: AbortSignal.timeout(2000) });
    return r.ok ? await r.json() : null;
  } catch {
    return null;
  }
};
const sampler = (async () => {
  while (sampling) {
    const t = Date.now();
    const [st, ego] = await Promise.all([getJson('/api/status?rover=sim'), getJson('/api/ego?rover=sim')]);
    const h = st?.health || {};
    const px4 = h.data?.px4 || {};
    const p = ego?.odomPose || {};
    samples.push({
      t,
      // protobuf's JSON leaves out false booleans: absent is false when the answer came
      armed: st ? !!px4.armed : null,
      connected: st ? !!px4.connected : null,
      stale: st ? (h.stale ?? null) : null,
      pose: p.valid ? [p.x, p.y] : null,
      vx: ego?.odom?.vx ?? null,
    });
    await sleep(Math.max(0, 250 - (Date.now() - t)));
  }
})();

let failure = null;
try {
  // bar E-STOP with no rover selected (the stack's fake never answers it)
  mark('bar_load');
  await go('/');
  await waitFor(`!!document.querySelector('.toasts')`, 15000);
  await installToastLog();
  const fakeFresh = `(() => {
    const chip = [...document.querySelectorAll('.rover-chip')].find((c) => c.querySelector('.rover-chip-name')?.textContent === ${JSON.stringify(FAKE)});
    const s = chip?.querySelector('.rover-chip-state')?.textContent;
    return !!s && !${JSON.stringify(NOT_FRESH)}.includes(s);
  })()`;
  if (await waitFor(fakeFresh, 120000)) mark('bar_fresh');
  await read('bar_before');
  mark('bar_press');
  notes.push(`no rover selected: click on ${FAKE}'s chip E-STOP: ${await clickChip(FAKE, '.estop-chip')}`);
  await sleep(Math.max(0, marks.bar_press + 8000 - Date.now()));
  await read('bar_estop');
  await shot('no_selection_sticky');
  // Sticky: still there once it has been on screen longer than a plain
  // toast's 7 s (App.jsx useToasts), at most until 16 s after the press.
  const notConf = `${FAKE}: E-STOP NOT confirmed`;
  const firstSeen = () => evaluate(`((window.__toastLog || []).find((x) => x.t >= ${marks.bar_press} && x.text.startsWith(${JSON.stringify(notConf)})) || {}).t || null`);
  const shownAt = await firstSeen();
  if (shownAt) await sleep(Math.max(0, Math.min(shownAt + 7500, marks.bar_press + 16000) - Date.now()));
  await read('bar_estop_later');
  mark('bar_end');

  // fresh
  mark('load');
  await go('/?rover=sim');
  await waitFor(`!!document.querySelector('.toasts')`, 15000);
  await installToastLog();
  const freshExpr = `(() => {
    const chip = (n) => [...document.querySelectorAll('.rover-chip')].find((c) => c.querySelector('.rover-chip-name')?.textContent === n);
    const fresh = (n) => { const s = chip(n)?.querySelector('.rover-chip-state')?.textContent; return !!s && !${JSON.stringify(NOT_FRESH)}.includes(s); };
    const live = [...document.querySelectorAll('.vital')].some((v) => v.textContent === 'LinkLIVE');
    return fresh(${JSON.stringify(SIM)}) && fresh(${JSON.stringify(FAKE)}) && live;
  })()`;
  if (await waitFor(freshExpr, 120000)) mark('fresh');
  await sleep(1000);
  await read('fresh');
  await shot('sim_fresh');

  // arm, through the Drive readiness card
  mark('arm_wait');
  const activateSeen = new Set();
  const armUntil = Date.now() + 60000;
  let offered = false;
  while (Date.now() < armUntil) {
    if (await readinessButton('Arm', false).catch(() => false)) { offered = true; break; }
    for (const a of await readinessActivate().catch(() => [])) activateSeen.add(a);
    await sleep(500);
  }
  await read('readiness_before_arm');
  await shot('readiness_before_arm');
  notes.push(`Activate buttons the card showed while waiting for Arm (never clicked): ${JSON.stringify([...activateSeen])}`);
  if (offered) {
    mark('arm_click');
    await readinessButton('Arm', true);
    await sleep(300);
    const asks = await readinessButton('Click again to arm', false);
    notes.push(`after the first click the card asks "Click again to arm": ${asks}`);
    mark('arm_confirm');
    notes.push(`confirm click: ${await readinessButton('Click again to arm', true)}`);
    states.armed_via = 'page';
  } else {
    await shot('arm_not_offered');
    mark('arm_confirm');
    const res = await fetch(`${base}/api/command`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ cmd_type: 'arm', params: {}, issued_by: 'sim_page_proof', rover: 'sim' }),
    });
    const body = await res.text();
    let cmdId = null;
    try { cmdId = JSON.parse(body).cmd_id || null; } catch { /* recorded as text */ }
    restCommands.push({ t: marks.arm_confirm, cmd_type: 'arm', rover: 'sim', http: res.status, body, cmd_id: cmdId });
    notes.push(`the page offered no Arm within 60 s: armed by one REST POST, HTTP ${res.status} ${body}`);
    states.armed_via = 'rest';
  }
  const driveReady = await waitFor(`!!document.querySelector('#drive-enable') && !document.querySelector('#drive-enable').disabled`, 15000);
  notes.push(`drive switch enabled after arming: ${driveReady}`);
  await read('armed');
  await shot('sim_armed');

  // drive: on, 0.5 m/s, steering 0, held 6 s
  mark('drive_on');
  await evaluate(`document.querySelector('#drive-enable').click()`);
  await sleep(300);
  const speedSet = await setRange('drive-speed', 0.5);
  const steerSet = await setRange('drive-steering', 0);
  mark('speed_set');
  notes.push(`speed slider set to ${speedSet}, steering to ${steerSet}`);
  await sleep(4000);
  await read('driving');
  await shot('sim_driving');
  await sleep(Math.max(0, marks.speed_set + 6000 - Date.now()));

  // switch, drive still on
  await read('before_switch');
  mark('switch_click');
  notes.push(`click on ${FAKE}'s chip: ${await clickChip(FAKE, '.rover-chip-select')}`);
  await sleep(1500);
  await read('after_switch');
  await shot('fake_after_switch');
  await sleep(Math.max(0, marks.switch_click + 6000 - Date.now()));

  // chip E-STOP of sim, fake selected
  await installToastLog();
  mark('estop_press');
  notes.push(`click on ${SIM}'s chip E-STOP: ${await clickChip(SIM, '.estop-chip')}`);
  await waitFor(`(window.__toastLog || []).some((x) => x.t >= ${marks.estop_press} && (x.text.startsWith(${JSON.stringify(`${SIM}: E-STOP confirmed`)}) || x.text.startsWith(${JSON.stringify(`${SIM}: E-STOP NOT confirmed`)})))`, 9000);
  await sleep(500);
  await shot('after_chip_estop');
  await sleep(Math.max(0, marks.estop_press + 9000 - Date.now()));
  await read('after_estop');
  await sleep(1500);
  mark('end');
} catch (err) {
  failure = String(err?.stack || err);
  notes.push(`step failed: ${failure}`);
  await shot('failure').catch(() => {});
} finally {
  sampling = false;
  await sampler;
  states.final = await state().catch(() => null);
  writeFileSync(`${out}/states.json`, JSON.stringify(states, null, 2));
  writeFileSync(`${out}/marks.json`, JSON.stringify({ marks, notes, restCommands, names: { sim: SIM, fake: FAKE } }, null, 2));
  writeFileSync(`${out}/samples.json`, JSON.stringify(samples));
  await fetch(`http://127.0.0.1:${cdpPort}/json/close/${target.id}`).catch(() => {});
  ws.close();
}
console.log(`sim_page_proof: ${failure ? 'FAILED' : 'done'}; ${notes.join('; ')}`);
process.exit(failure ? 1 : 0);
