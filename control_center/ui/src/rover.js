// Which rover the page talks about, in one place.
//
// A Control Center serves one rover (single-rover mode, as before) or several
// (multi-rover mode). GET /api/rovers says which:
//   {"multi": true, "rovers": [{"id": "arcanine", "name": "Arcanine"}]}
//   {"multi": false, "rovers": []}
// In multi-rover mode every rover-scoped request and socket carries
// `rover=<id>` in its query, and a command body carries "rover": "<id>". In
// single-rover mode nothing carries a rover. The contract is in
// openspec/changes/add-multi-rover-control-center/design.md (D7, D8).
//
// A scope says where a request goes:
//   SINGLE                     single-rover mode: no rover anywhere
//   roverScope(id, name)       multi-rover mode, rover `id`
//   NOWHERE                    multi-rover mode, no rover chosen: nothing that
//                              concerns a rover may be sent

export const SINGLE = Object.freeze({ multi: false, rover: null, name: null });
export const NOWHERE = Object.freeze({ multi: true, rover: null, name: null });

export function roverScope(id, name = null) {
  return Object.freeze({ multi: true, rover: id || null, name: name || id || null });
}

// Shown wherever the page would have to send without a rover.
export const NO_ROVER = 'No rover chosen: choose a rover in the bar at the top. Until then this page sends nothing.';

// Paths that do not concern one rover; every other path does (fail-safe: a
// path added later gets the rover, or is not sent without one). The command
// endpoint names its rover in the body, not in the address.
export const UNSCOPED_PATHS = Object.freeze([
  '/api/rovers',
  '/ws/fleet',
  '/api/ekf_origin/default',
  '/api/command',
]);

// The rover-scoped endpoints of the contract (D7), for the tests and readers.
export const ROVER_SCOPED_PATHS = Object.freeze([
  '/api/status',
  '/api/health/history',
  '/api/command/history',
  '/api/ego',
  '/api/ego_costmap',
  '/api/ego_semantic_map',
  '/api/hw_mode',
  '/ws/health',
  '/ws/alerts',
  '/ws/cmd_ack',
  '/ws/ego',
  '/ws/ego_costmap',
  '/ws/ego_semantic_map',
]);

// Whether anything about a rover may be sent in this scope.
export function canSend(scope) {
  if (!scope) return false;
  if (!scope.multi) return true;
  return typeof scope.rover === 'string' && scope.rover !== '';
}

// The path of a relative or absolute URL, without query and fragment.
export function pathOf(url) {
  const withoutOrigin = String(url).replace(/^[a-z][a-z0-9+.-]*:\/\/[^/?#]*/i, '');
  const path = withoutOrigin.split(/[?#]/, 1)[0];
  return path === '' ? '/' : path;
}

// `url` with rover=<id> added to its query (? or &), the fragment kept.
export function addRover(url, id) {
  if (typeof id !== 'string' || id === '') throw new Error('addRover: a rover id is required');
  const text = String(url);
  const hashAt = text.indexOf('#');
  const base = hashAt < 0 ? text : text.slice(0, hashAt);
  const hash = hashAt < 0 ? '' : text.slice(hashAt);
  if (/[?&]rover=/.test(base)) throw new Error(`addRover: ${text} already names a rover`);
  let sep = '?';
  if (base.includes('?')) sep = base.endsWith('?') || base.endsWith('&') ? '' : '&';
  return `${base}${sep}rover=${encodeURIComponent(id)}${hash}`;
}

// The URL to request in this scope, or null when nothing may be sent.
export function scopedUrl(url, scope) {
  if (!scope) return null;
  if (!scope.multi) return url;
  if (UNSCOPED_PATHS.includes(pathOf(url))) return url;
  if (!canSend(scope)) return null;
  return addRover(url, scope.rover);
}

// A command body for this scope, or null when nothing may be sent. The rover
// goes last, so a single-rover body stays exactly as before.
export function commandBody(body, scope) {
  if (!canSend(scope)) return null;
  if (!scope.multi) return body;
  return { ...body, rover: scope.rover };
}

// Whether a record from the server (an ACK, a command history entry) belongs
// to this scope. In multi-rover mode each record names its rover.
export function belongsToScope(record, scope) {
  if (!record || !scope) return false;
  if (!scope.multi) return true;
  return canSend(scope) && record.rover === scope.rover;
}

// ── GET /api/rovers ─────────────────────────────────────────────────

// The answer of GET /api/rovers, checked; null if it is not one the page
// understands (the page then does not guess a mode).
export function parseRoversAnswer(answer) {
  if (!answer || typeof answer !== 'object' || typeof answer.multi !== 'boolean') return null;
  if (!Array.isArray(answer.rovers)) return null;
  if (!answer.multi) return answer.rovers.length === 0 ? { multi: false, rovers: [] } : null;
  if (answer.rovers.length === 0) return null;
  const seen = new Set();
  const rovers = [];
  for (const rover of answer.rovers) {
    if (!rover || typeof rover.id !== 'string' || rover.id === '' || seen.has(rover.id)) return null;
    seen.add(rover.id);
    const name = typeof rover.name === 'string' && rover.name !== '' ? rover.name : rover.id;
    rovers.push({ id: rover.id, name });
  }
  return { multi: true, rovers };
}

// ── The selected rover in the page address (?rover=<id>) ────────────

// The rover the address names, or null.
export function roverInSearch(search) {
  const value = new URLSearchParams(search || '').get('rover');
  return value === null || value === '' ? null : value;
}

// The selected rover: one the address names and the Control Center lists.
// unknown: an id the address names that is not listed (shown, never used).
export function selectionFromSearch(search, rovers) {
  const wanted = roverInSearch(search);
  const rover = wanted === null ? null : (rovers || []).find((r) => r.id === wanted) || null;
  return { rover, unknown: wanted !== null && !rover ? wanted : null };
}

// The address query that selects `id`, other parameters (e.g. theme) kept.
export function searchSelecting(search, id) {
  const params = new URLSearchParams(search || '');
  params.set('rover', id);
  return `?${params.toString()}`;
}

// ── Rover bar ───────────────────────────────────────────────────────

const READINESS_WORDS = {
  READY: { text: 'Ready', tone: 'ok' },
  CHECK: { text: 'Check needed', tone: 'warn' },
  STARTING: { text: 'Starting up', tone: 'accent' },
  RECOVERING: { text: 'Please wait', tone: 'accent' },
};

// One chip: a listed rover and its entry of the /ws/fleet snapshot (or none).
export function chipView(rover, entry, selectedId = null) {
  const base = { id: rover.id, name: rover.name || rover.id, selected: rover.id === selectedId };
  if (!entry) {
    return { ...base, hasData: false, fresh: false, armed: false, state: { text: 'No data', tone: 'idle' } };
  }
  const fresh = entry.fresh === true;
  const armed = entry.armed === true;
  let state;
  if (!fresh) {
    // Armed is worth showing from old data: the motor may still be live.
    state = armed ? { text: 'Armed? No telemetry', tone: 'crit' } : { text: 'No telemetry', tone: 'crit' };
  } else if (armed) {
    state = { text: 'Armed', tone: 'warn' };
  } else {
    const readiness = typeof entry.readiness === 'string' ? entry.readiness : '';
    state = READINESS_WORDS[readiness] || (readiness ? { text: readiness, tone: 'idle' } : { text: 'Disarmed', tone: 'idle' });
  }
  return { ...base, hasData: true, fresh, armed, state };
}

// The chips of the bar: one per listed rover, in the listed order. Entries of
// the snapshot for rovers that are not listed are ignored.
export function fleetChips(rovers, snapshot, selectedId = null) {
  const entries = Array.isArray(snapshot?.rovers) ? snapshot.rovers : [];
  return (rovers || []).map((rover) => chipView(rover, entries.find((e) => e && e.id === rover.id), selectedId));
}

// A health message (or /api/health/history answer) with nothing in it.
export function hasNoData(health) {
  return health == null || (typeof health === 'object' && Object.keys(health).length === 0);
}

// ── Drive binding ───────────────────────────────────────────────────
//
// The drive loop is bound to the scope captured when drive is enabled. A
// message names that rover, never the one selected when it is sent. When the
// page switches rover (or the drive card goes away) while drive is on, the
// loop stops and one last zero drive goes to the captured rover.
//
// driveStep(state, event) -> { state, sends: [{ target, body }] }
// events:
//   { type: 'enable', scope }      capture scope (nothing if no rover chosen)
//   { type: 'tick', speed, steering }
//   { type: 'zero' }               the zero button
//   { type: 'disable', canDrive }  switched off; a zero only while drive is allowed (as before)
//   { type: 'select', scope }      the page now shows `scope`: off + zero if it is another rover
//   { type: 'end' }                the drive card goes away: off + zero

export const DRIVE_IDLE = Object.freeze({ enabled: false, target: null });

export function driveCommand(speed, steering) {
  return { cmd_type: 'drive', params: { speed_ms: speed, steering }, issued_by: 'dashboard' };
}

const driveSend = (target, speed, steering) => ({ target, body: commandBody(driveCommand(speed, steering), target) });
const sameRover = (a, b) => !!a && !!b && a.multi === b.multi && a.rover === b.rover;

export function driveStep(state, event) {
  const current = state || DRIVE_IDLE;
  const none = { state: current, sends: [] };
  switch (event?.type) {
    case 'enable':
      if (current.enabled) return none;
      if (!canSend(event.scope)) return { state: DRIVE_IDLE, sends: [] };
      return { state: Object.freeze({ enabled: true, target: event.scope }), sends: [] };
    case 'tick':
      if (!current.enabled) return none;
      return { state: current, sends: [driveSend(current.target, event.speed, event.steering)] };
    case 'zero':
      if (!current.enabled) return none;
      return { state: current, sends: [driveSend(current.target, 0, 0)] };
    case 'disable':
      if (!current.enabled) return none;
      return { state: DRIVE_IDLE, sends: event.canDrive ? [driveSend(current.target, 0, 0)] : [] };
    case 'select':
      if (!current.enabled || sameRover(current.target, event.scope)) return none;
      return { state: DRIVE_IDLE, sends: [driveSend(current.target, 0, 0)] };
    case 'end':
      if (!current.enabled) return none;
      return { state: DRIVE_IDLE, sends: [driveSend(current.target, 0, 0)] };
    default:
      return none;
  }
}

// ── E-STOP from a chip: its answer ──────────────────────────────────
//
// The page reads the ACK stream of the selected rover only. For an E-STOP sent
// from the chip of another rover it reads that rover's command history
// (GET /api/command/history?rover=<id>) until the E-STOP has an answer.

// The Control Center gives up on an ACK after ack_timeout_s (5 s); one poll
// period on top, so its own "ACK timeout" record is normally read first.
export const ESTOP_TIMEOUT_MS = 7000;
export const ESTOP_POLL_MS = 500;

const NO_ANSWER = 'no answer from the rover';
const failedText = (why) => `E-STOP NOT confirmed: ${why}. If the motor may still be live, cut its power.`;

// { state: 'pending' | 'confirmed' | 'failed', text }
//   history: the answer of the history request (null when it could not be read)
//   rover: the chip's rover (multi-rover mode: a record of another rover is
//          ignored, as in belongsToScope); null in single-rover mode
export function estopOutcome({ history, cmdId, rover = null, nowMs, sentAtMs, timeoutMs = ESTOP_TIMEOUT_MS }) {
  const records = Array.isArray(history) ? history : [];
  const record = records.find((r) => r
    && (r.cmd_id ?? r.cmdId) === cmdId
    && (rover === null || r.rover === rover));
  const status = record ? (record.ack_status ?? record.ackStatus ?? '') : '';
  const message = record ? String(record.message ?? '') : '';
  if (status === 'ACK_ACCEPTED' || status === 'ACK_COMPLETED') {
    return { state: 'confirmed', text: message ? `E-STOP confirmed: ${message}` : 'E-STOP confirmed' };
  }
  if (status === 'ACK_REJECTED' || status === 'ACK_FAILED') {
    return { state: 'failed', text: failedText(message === '' || message === 'ACK timeout' ? NO_ANSWER : message) };
  }
  // No record yet, still SENT, or a status that ends nothing: wait, up to the timeout.
  if (nowMs - sentAtMs >= timeoutMs) {
    return { state: 'failed', text: failedText(Array.isArray(history) ? NO_ANSWER : 'no answer from the Control Center') };
  }
  return { state: 'pending', text: '' };
}
