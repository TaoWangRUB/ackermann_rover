// Drives ONE Control Center page in headless Chrome over CDP while the private
// proof stack (scripts/multi_rover_proof_stack.sh) restarts with other rover
// lists, for the proof that an open page follows a changed rover list
// (control-center spec, scenario "An open page follows a changed rover list").
// Run by relist_proof.sh; the verdicts are made afterwards by
// relist_proof_verdicts.py from the files written here.
//
// usage: node relist_proof.mjs <cdp port> <page url> <stack script> <evid dir>
//        (PROOF_PROJECT: the stack's compose project, for the witness probe)
//
// Phases, the page never reloaded or navigated after the first load:
//   p1  single (one fake rover, no rovers: list)
//   p2  multi [alfa]; then the Alfa chip is clicked (?rover=alfa)
//   p3  stack down 15 s (outage), then multi [alfa, bravo]; then Bravo clicked
//   p4  multi [alfa] (bravo no longer listed)
//   p5  single
// Each phase has its own stack directory (evid/stack_pN): `up` clears its
// records directory, so one per phase keeps every witness record.
//
// Writes into <evid dir>: dom.jsonl (DOM reading every 1 s), mode_log.json
// (every change of the page's mode, from a MutationObserver in the page),
// req_log.json (every fetch and socket of the page with its mode then),
// network.jsonl (CDP: requests with wallTime, sockets, frame navigations),
// marks.json (host epoch ms of each step), notes.json, screenshots, and the
// stack logs.
import { spawn } from 'node:child_process';
import { appendFileSync, createWriteStream, writeFileSync } from 'node:fs';

const [cdpPort, base, stackScript, evid] = process.argv.slice(2);
const project = process.env.PROOF_PROJECT || 'mrrelist';
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

const marks = {};
const mark = (name) => { marks[name] = Date.now(); writeFileSync(`${evid}/marks.json`, JSON.stringify(marks, null, 1)); };
const notes = [];
const note = (text) => { notes.push({ t: Date.now(), text }); writeFileSync(`${evid}/notes.json`, JSON.stringify(notes, null, 1)); };

// ── CDP ──────────────────────────────────────────────────────────────
const target = await (await fetch(`http://127.0.0.1:${cdpPort}/json/new?about:blank`, { method: 'PUT' })).json();
const ws = new WebSocket(target.webSocketDebuggerUrl);
await new Promise((r) => { ws.onopen = r; });
let nextId = 0;
const pending = new Map();
const netLog = `${evid}/network.jsonl`;
writeFileSync(netLog, '');
const net = (entry) => appendFileSync(netLog, `${JSON.stringify({ t: Date.now(), ...entry })}\n`);
const wsUrls = new Map();
ws.onmessage = (e) => {
  const msg = JSON.parse(e.data);
  if (msg.id && pending.has(msg.id)) { pending.get(msg.id)(msg); pending.delete(msg.id); return; }
  const p = msg.params || {};
  if (msg.method === 'Network.requestWillBeSent') {
    net({ kind: 'request', wallMs: Math.round(p.wallTime * 1000), method: p.request.method, url: p.request.url, type: p.type, postData: p.request.postData });
  } else if (msg.method === 'Network.responseReceived') {
    net({ kind: 'response', url: p.response.url, status: p.response.status, type: p.type });
  } else if (msg.method === 'Network.loadingFailed') {
    net({ kind: 'failed', requestId: p.requestId, errorText: p.errorText, type: p.type });
  } else if (msg.method === 'Network.webSocketCreated') {
    wsUrls.set(p.requestId, p.url);
    net({ kind: 'ws-created', url: p.url, requestId: p.requestId });
  } else if (msg.method === 'Network.webSocketWillSendHandshakeRequest') {
    net({ kind: 'ws-request', wallMs: Math.round(p.wallTime * 1000), url: wsUrls.get(p.requestId) || null, requestId: p.requestId });
  } else if (msg.method === 'Network.webSocketHandshakeResponseReceived') {
    net({ kind: 'ws-handshake', requestId: p.requestId, url: wsUrls.get(p.requestId) || null, status: p.response.status });
  } else if (msg.method === 'Network.webSocketClosed') {
    net({ kind: 'ws-closed', requestId: p.requestId, url: wsUrls.get(p.requestId) || null });
  } else if (msg.method === 'Page.frameNavigated') {
    net({ kind: 'frame-navigated', url: p.frame.url, parentId: p.frame.parentId || null });
  } else if (msg.method === 'Page.navigatedWithinDocument') {
    net({ kind: 'navigated-within-document', url: p.url });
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
  writeFileSync(`${evid}/${name}.png`, Buffer.from(r.result.data, 'base64'));
};

await cdp('Network.enable');
await cdp('Page.enable');
await cdp('Runtime.enable');
await cdp('Emulation.setDeviceMetricsOverride', { width: 1400, height: 1000, deviceScaleFactor: 1, mobile: false });

// The page's mode, read the same way in the observer and the 1 s readings.
const READ_MODE = `(() => {
  const body = document.body;
  const text = body ? body.textContent : '';
  const vital = (label) => {
    const v = [...document.querySelectorAll('.vital')].find((x) => x.querySelector('.label')?.textContent === label);
    return v ? v.querySelector('.vital-value')?.textContent ?? null : null;
  };
  return {
    bar: !!document.querySelector('.roverbar'),
    chips: [...document.querySelectorAll('.rover-chip')].map((c) => c.querySelector('.rover-chip-name')?.textContent),
    selectedChip: [...document.querySelectorAll('.rover-chip.is-selected')].map((c) => c.querySelector('.rover-chip-name')?.textContent),
    roverVital: vital('Rover'),
    link: vital('Link'),
    driveCard: !!document.querySelector('#drive-enable'),
    noRoverChosen: text.includes('No rover chosen'),
    cannotReach: text.includes('Cannot reach the Control Center'),
    connecting: text.includes('Connecting to the Control Center'),
    search: location.search,
  };
})()`;

// Every change of the mode, timed in the page (survives nothing: the page is
// never reloaded, and a reload would show as a second document).
await cdp('Page.addScriptToEvaluateOnNewDocument', {
  source: `(() => {
    window.__modeLog = [];
    let last = '';
    const check = () => {
      const m = ${READ_MODE};
      delete m.link;
      const key = JSON.stringify(m);
      if (key !== last) { last = key; window.__modeLog.push({ t: Date.now(), ...m }); }
    };
    const start = () => { new MutationObserver(check).observe(document.documentElement, { childList: true, subtree: true, characterData: true, attributes: true, attributeFilter: ['class'] }); check(); };
    if (document.documentElement) start(); else document.addEventListener('DOMContentLoaded', start);
  })();`,
});

// Every fetch and WebSocket the page opens, with the page's mode at that
// moment (rover bar in the DOM or not): React mounts a new page's DOM before
// its effects send, so this says which page sent each request exactly, where
// a time boundary from the MutationObserver can be off by a millisecond or two.
await cdp('Page.addScriptToEvaluateOnNewDocument', {
  source: `(() => {
    window.__reqLog = [];
    const entry = (kind, url) => ({ t: Date.now(), kind, url: new URL(String(url), location.href).href, bar: !!document.querySelector('.roverbar') });
    const realFetch = window.fetch;
    window.fetch = function (input, init) {
      window.__reqLog.push(entry('fetch', typeof input === 'string' || input instanceof URL ? input : input.url));
      return realFetch.apply(this, arguments);
    };
    const RealWebSocket = window.WebSocket;
    window.WebSocket = class extends RealWebSocket {
      constructor(url, protocols) {
        window.__reqLog.push(entry('websocket', url));
        if (protocols === undefined) super(url); else super(url, protocols);
      }
    };
  })();`,
});

const domLog = createWriteStream(`${evid}/dom.jsonl`);
let sampling = true;
const sampler = (async () => {
  while (sampling) {
    const t = Date.now();
    try {
      const m = await evaluate(READ_MODE);
      domLog.write(`${JSON.stringify({ t, ...m })}\n`);
    } catch (err) {
      domLog.write(`${JSON.stringify({ t, error: String(err).slice(0, 200) })}\n`);
    }
    await sleep(Math.max(0, 1000 - (Date.now() - t)));
  }
})();

const waitFor = async (expression, timeoutMs) => {
  const until = Date.now() + timeoutMs;
  while (Date.now() < until) {
    if (await evaluate(expression).catch(() => false)) return true;
    await sleep(200);
  }
  return false;
};
const mode = () => evaluate(READ_MODE);
const clickChip = (name) => evaluate(`(() => {
  const chip = [...document.querySelectorAll('.rover-chip')].find((c) => c.querySelector('.rover-chip-name').textContent === ${JSON.stringify(name)});
  if (!chip) return false;
  chip.querySelector('.rover-chip-select').click();
  return true;
})()`);

// ── the stack ────────────────────────────────────────────────────────
const run = (args, logName) => new Promise((resolve) => {
  const child = spawn(args[0], args.slice(1), { stdio: ['ignore', 'pipe', 'pipe'] });
  const out = createWriteStream(`${evid}/${logName}.log`);
  child.stdout.pipe(out, { end: false });
  child.stderr.pipe(out, { end: false });
  child.on('close', (code) => { out.end(); resolve(code); });
});
const stack = async (op, phase, ...opts) => {
  mark(`${phase}_${op}_start`);
  const ui = op === 'up' && process.env.UI_DIR ? ['--ui-dir', process.env.UI_DIR] : [];
  const code = await run([stackScript, op, '--dir', `${evid}/stack_${phase}`, ...opts, ...ui], `stack_${phase}_${op}`);
  mark(`${phase}_${op}_done`);
  if (code !== 0) throw new Error(`stack ${op} ${phase} ${opts.join(' ')} exited ${code}`);
};
// One message on the shared broker on a command topic of no rover, so that the
// witness of each phase shows it records (V5 needs a live witness).
const probe = async (phase) => {
  const code = await run(['docker', 'exec', `${project}-shared-1`, 'mosquitto_pub', '-p', '1883', '-q', '1',
    '-t', 'rover/probe/cmd/witness_probe', '-m', `probe ${phase}`], `probe_${phase}`);
  note(`witness probe ${phase}: exit ${code}`);
};
const expectOrNote = (ok, what) => { note(`${ok ? 'OK' : 'NOT SEEN'}: ${what}`); return ok; };
const hold = async (sinceMs, ms) => { const left = sinceMs + ms - Date.now(); if (left > 0) await sleep(left); };
// Each phase stays at least this long after its stack is up, so the 15 s after
// the new list answers (V5's window) is covered by a running witness.
const MIN_PHASE_MS = 22000;

let failed = null;
try {
  // P1 single
  await stack('up', 'p1', '--single');
  mark('p1_load');
  await cdp('Page.navigate', { url: `${base}/` });
  expectOrNote(await waitFor(`(${READ_MODE}).driveCard && document.body.textContent.includes('LIVE')`, 30000), 'p1 single page live');
  await probe('p1');
  await sleep(3000);
  await shot('p1_single');
  await hold(marks.p1_up_done, MIN_PHASE_MS);

  // P2 single -> multi [alfa]
  mark('p2_change');
  await stack('down', 'p1');
  await stack('up', 'p2', '--rovers', 'alfa');
  expectOrNote(await waitFor(`(${READ_MODE}).chips.join(',') === 'Alfa'`, 40000), 'p2 bar with Alfa');
  await shot('p2_switched');
  await probe('p2');
  mark('p2_click_alfa');
  note(`p2 click Alfa: ${await clickChip('Alfa')}`);
  expectOrNote(await waitFor(`location.search.includes('rover=alfa') && (${READ_MODE}).roverVital === 'Alfa' && document.body.textContent.includes('LIVE')`, 20000), 'p2 alfa selected and live');
  await sleep(2000);
  await shot('p2_alfa_selected');
  await hold(marks.p2_up_done, MIN_PHASE_MS);

  // P3 outage 15 s, then multi [alfa, bravo]
  mark('p3_change');
  await stack('down', 'p2');
  mark('outage_start');
  await sleep(15000);
  mark('outage_end');
  await shot('p3_during_outage');
  await stack('up', 'p3', '--rovers', 'alfa,bravo');
  expectOrNote(await waitFor(`(${READ_MODE}).chips.join(',') === 'Alfa,Bravo'`, 40000), 'p3 two chips');
  await sleep(1500);
  await shot('p3_switched');
  await probe('p3');
  await hold(marks.p3_up_done, MIN_PHASE_MS);
  mark('p3_click_bravo');
  note(`p3 click Bravo: ${await clickChip('Bravo')}`);
  expectOrNote(await waitFor(`location.search.includes('rover=bravo') && (${READ_MODE}).roverVital === 'Bravo' && document.body.textContent.includes('LIVE')`, 20000), 'p3 bravo selected and live');
  await sleep(2000);
  await shot('p3_bravo_selected');

  // P4 [alfa, bravo] -> [alfa], bravo selected
  mark('p4_change');
  await stack('down', 'p3');
  await stack('up', 'p4', '--rovers', 'alfa');
  expectOrNote(await waitFor(`(() => { const m = ${READ_MODE}; return m.chips.join(',') === 'Alfa' && m.noRoverChosen; })()`, 40000), 'p4 one chip and no rover chosen');
  await sleep(1500);
  await shot('p4_switched');
  await probe('p4');
  await hold(marks.p4_up_done, MIN_PHASE_MS);

  // P5 multi -> single
  mark('p5_change');
  await stack('down', 'p4');
  await stack('up', 'p5', '--single');
  expectOrNote(await waitFor(`(() => { const m = ${READ_MODE}; return !m.bar && m.driveCard; })()`, 40000), 'p5 single page');
  await sleep(1500);
  await shot('p5_single');
  await probe('p5');
  await hold(marks.p5_up_done, MIN_PHASE_MS);
  mark('p5_end');
  await stack('down', 'p5');
} catch (err) {
  failed = String(err);
  note(`RUN FAILED: ${failed}`);
}

sampling = false;
await sampler;
domLog.end();
writeFileSync(`${evid}/mode_log.json`, JSON.stringify(await evaluate('window.__modeLog || null').catch(() => null), null, 1));
writeFileSync(`${evid}/req_log.json`, JSON.stringify(await evaluate('window.__reqLog || null').catch(() => null), null, 1));
writeFileSync(`${evid}/final_mode.json`, JSON.stringify(await mode().catch(() => null), null, 1));
ws.close();
if (failed) { console.error(failed); process.exit(1); }
