// Tests of the rover addressing of the page (src/rover.js). Run from ui/: node --test
//
// The contract with the server is design.md D7 of
// openspec/changes/archive/2026-12-19-add-multi-rover-control-center; the scenarios named below
// are from its specs (control-center, command-system).

import assert from 'node:assert/strict';
import { describe, test } from 'node:test';

import {
  DRIVE_IDLE, NOWHERE, ROVER_SCOPED_PATHS, SINGLE, UNSCOPED_PATHS,
  addRover, belongsToScope, canSend, chipView, commandBody, driveCommand, driveStep, fleetChips,
  hasNoData, parseRoversAnswer, pathOf, roverInSearch, roverListChanged, roverScope, scopedUrl,
  searchSelecting, selectionFromSearch,
} from '../src/rover.js';

const A = roverScope('a', 'Arcanine');
const B = roverScope('b', 'Bulbasaur');
const ROVERS = [{ id: 'a', name: 'Arcanine' }, { id: 'b', name: 'Bulbasaur' }];

describe('addRover', () => {
  test('relative URL without a query', () => {
    assert.equal(addRover('/api/ego', 'a'), '/api/ego?rover=a');
  });
  test('relative URL with a query', () => {
    assert.equal(addRover('/api/status?x=1', 'a'), '/api/status?x=1&rover=a');
  });
  test('a trailing ? or & gets no second separator', () => {
    assert.equal(addRover('/api/status?', 'a'), '/api/status?rover=a');
    assert.equal(addRover('/api/status?x=1&', 'a'), '/api/status?x=1&rover=a');
  });
  test('absolute WebSocket URL, with and without a query', () => {
    assert.equal(addRover('ws://host:8080/ws/health', 'a'), 'ws://host:8080/ws/health?rover=a');
    assert.equal(addRover('wss://host/ws/ego?x=1', 'a'), 'wss://host/ws/ego?x=1&rover=a');
  });
  test('the fragment stays at the end', () => {
    assert.equal(addRover('/api/ego?x=1#top', 'a'), '/api/ego?x=1&rover=a#top');
  });
  test('the id is encoded', () => {
    assert.equal(addRover('/api/ego', 'a b&c=d'), '/api/ego?rover=a%20b%26c%3Dd');
  });
  test('a URL that already names a rover is a programming error', () => {
    assert.throws(() => addRover('/api/ego?rover=b', 'a'));
    assert.throws(() => addRover('/api/ego?x=1&rover=b', 'a'));
  });
  test('an empty id is refused', () => {
    assert.throws(() => addRover('/api/ego', ''));
    assert.throws(() => addRover('/api/ego', null));
  });
});

describe('pathOf', () => {
  test('relative and absolute URLs', () => {
    assert.equal(pathOf('/api/ego?rover=a'), '/api/ego');
    assert.equal(pathOf('ws://host:8080/ws/fleet'), '/ws/fleet');
    assert.equal(pathOf('https://host/api/rovers#x'), '/api/rovers');
    assert.equal(pathOf('http://host'), '/');
  });
});

describe('scopedUrl: rover-scoped requests name their rover', () => {
  test('single-rover mode: every URL as before, also when a rover is around', () => {
    for (const path of [...ROVER_SCOPED_PATHS, ...UNSCOPED_PATHS]) {
      assert.equal(scopedUrl(path, SINGLE), path);
    }
    assert.equal(scopedUrl('/api/ego', { multi: false, rover: 'a' }), '/api/ego');
  });
  test('Selecting a rover: every rover-scoped path of the contract carries rover=b', () => {
    for (const path of ROVER_SCOPED_PATHS) {
      assert.equal(scopedUrl(path, B), `${path}?rover=b`, path);
    }
  });
  test('the contract list of rover-scoped paths (D7) is complete', () => {
    assert.deepEqual([...ROVER_SCOPED_PATHS].sort(), [
      '/api/command/history', '/api/ego', '/api/ego_costmap', '/api/ego_semantic_map', '/api/health/history',
      '/api/hw_mode', '/api/status', '/ws/alerts', '/ws/cmd_ack', '/ws/ego', '/ws/ego_costmap',
      '/ws/ego_semantic_map', '/ws/health',
    ]);
  });
  test('the WebSocket address the page opens carries the rover', () => {
    assert.equal(scopedUrl('ws://cc:8080/ws/health', A), 'ws://cc:8080/ws/health?rover=a');
  });
  test('unscoped paths carry no rover in multi-rover mode', () => {
    for (const path of UNSCOPED_PATHS) assert.equal(scopedUrl(path, A), path);
    assert.equal(scopedUrl('/api/ekf_origin/default', A), '/api/ekf_origin/default');
  });
  test('a path that is not listed counts as rover-scoped (fail-safe)', () => {
    assert.equal(scopedUrl('/api/something_new', A), '/api/something_new?rover=a');
    assert.equal(scopedUrl('/api/something_new', NOWHERE), null);
  });
  test('no rover selected: nothing rover-scoped is sent', () => {
    for (const path of ROVER_SCOPED_PATHS) assert.equal(scopedUrl(path, NOWHERE), null, path);
    assert.equal(scopedUrl('/api/rovers', NOWHERE), '/api/rovers');
    assert.equal(scopedUrl('/ws/fleet', NOWHERE), '/ws/fleet');
  });
  test('no scope at all: nothing is sent', () => {
    assert.equal(scopedUrl('/api/ego', null), null);
    assert.equal(scopedUrl('/api/ego', undefined), null);
  });
});

describe('commandBody: every command names one rover', () => {
  const body = { cmd_type: 'arm', params: {}, issued_by: 'dashboard' };
  test('single-rover mode: the body as before, byte for byte', () => {
    const out = commandBody(body, SINGLE);
    assert.equal(JSON.stringify(out), JSON.stringify(body));
    assert.equal('rover' in out, false);
  });
  test('multi-rover mode: the rover as a string, last', () => {
    const out = commandBody(body, A);
    assert.equal(out.rover, 'a');
    assert.equal(typeof out.rover, 'string');
    assert.equal(JSON.stringify(out), '{"cmd_type":"arm","params":{},"issued_by":"dashboard","rover":"a"}');
    assert.equal('rover' in body, false, 'the input is not changed');
  });
  test('no rover selected: no body, nothing to send', () => {
    assert.equal(commandBody(body, NOWHERE), null);
    assert.equal(commandBody(body, roverScope('')), null);
    assert.equal(commandBody(body, null), null);
  });
  test('applying the same scope twice changes nothing', () => {
    assert.deepEqual(commandBody(commandBody(body, A), A), commandBody(body, A));
  });
  test('a body never names a list of rovers', () => {
    assert.equal(canSend({ multi: true, rover: ['a', 'b'] }), false);
    assert.equal(commandBody(body, { multi: true, rover: ['a', 'b'] }), null);
  });
});

describe('E-STOP from the bar', () => {
  test('GIVEN a selected, WHEN the E-STOP on b\'s chip is pressed: one E-STOP for b, none for a, selection stays a', () => {
    // The chip builds its body from its own rover, not from the selection.
    const search = '?rover=a';
    const selected = selectionFromSearch(search, ROVERS).rover;
    const chip = chipView(ROVERS[1], { id: 'b', fresh: true, armed: true }, selected.id);
    const sent = [commandBody({ cmd_type: 'estop', params: {}, issued_by: 'dashboard' }, roverScope(chip.id, chip.name))];
    assert.equal(sent.length, 1);
    assert.equal(sent[0].rover, 'b');
    assert.equal(sent.filter((s) => s.rover === 'a').length, 0);
    assert.equal(selectionFromSearch(search, ROVERS).rover.id, 'a');
    assert.equal(chip.selected, false);
  });
});

describe('belongsToScope: ACKs and history of the rover shown', () => {
  test('single-rover mode: every record, none carries a rover', () => {
    assert.equal(belongsToScope({ cmd_id: 'x' }, SINGLE), true);
  });
  test('multi-rover mode: only records of the scope\'s rover', () => {
    assert.equal(belongsToScope({ cmd_id: 'x', rover: 'a' }, A), true);
    assert.equal(belongsToScope({ cmd_id: 'x', rover: 'b' }, A), false);
    assert.equal(belongsToScope({ cmd_id: 'x' }, A), false);
    assert.equal(belongsToScope({ cmd_id: 'x', rover: 'a' }, NOWHERE), false);
  });
  test('no record', () => {
    assert.equal(belongsToScope(null, SINGLE), false);
  });
});

describe('parseRoversAnswer', () => {
  test('single-rover mode', () => {
    assert.deepEqual(parseRoversAnswer({ multi: false, rovers: [] }), { multi: false, rovers: [] });
  });
  test('multi-rover mode, name defaults to the id', () => {
    assert.deepEqual(parseRoversAnswer({ multi: true, rovers: [{ id: 'arcanine', name: 'Arcanine' }, { id: 'bulbasaur' }] }), {
      multi: true, rovers: [{ id: 'arcanine', name: 'Arcanine' }, { id: 'bulbasaur', name: 'bulbasaur' }],
    });
  });
  test('answers the page does not understand: no guessed mode', () => {
    for (const answer of [
      null, undefined, 'x', {}, { rovers: [] }, { multi: 'yes', rovers: [] }, { multi: true },
      { multi: true, rovers: [] }, { multi: false, rovers: [{ id: 'a' }] },
      { multi: true, rovers: [{ id: '' }] }, { multi: true, rovers: [{ name: 'A' }] },
      { multi: true, rovers: [{ id: 'a' }, { id: 'a' }] }, { multi: true, rovers: [null] },
    ]) {
      assert.equal(parseRoversAnswer(answer), null, JSON.stringify(answer));
    }
  });
});

describe('roverListChanged (an open page follows a changed rover list)', () => {
  const single = parseRoversAnswer({ multi: false, rovers: [] });
  const alfa = parseRoversAnswer({ multi: true, rovers: [{ id: 'alfa', name: 'Alfa' }] });
  const alfaBravo = parseRoversAnswer({ multi: true, rovers: [{ id: 'alfa', name: 'Alfa' }, { id: 'bravo', name: 'Bravo' }] });
  test('the same answer again: nothing to follow', () => {
    assert.equal(roverListChanged(single, parseRoversAnswer({ multi: false, rovers: [] })), false);
    assert.equal(roverListChanged(alfaBravo, parseRoversAnswer({
      multi: true, rovers: [{ id: 'alfa', name: 'Alfa' }, { id: 'bravo', name: 'Bravo' }],
    })), false);
  });
  test('single <-> multi', () => {
    assert.equal(roverListChanged(single, alfa), true);
    assert.equal(roverListChanged(alfa, single), true);
  });
  test('a rover added or removed', () => {
    assert.equal(roverListChanged(alfa, alfaBravo), true);
    assert.equal(roverListChanged(alfaBravo, alfa), true);
  });
  test('the same ids in another order', () => {
    const bravoAlfa = parseRoversAnswer({ multi: true, rovers: [{ id: 'bravo', name: 'Bravo' }, { id: 'alfa', name: 'Alfa' }] });
    assert.equal(roverListChanged(alfaBravo, bravoAlfa), true);
  });
  test('a rover renamed, or replaced by another id', () => {
    assert.equal(roverListChanged(alfa, parseRoversAnswer({ multi: true, rovers: [{ id: 'alfa', name: 'Alpha' }] })), true);
    assert.equal(roverListChanged(alfa, parseRoversAnswer({ multi: true, rovers: [{ id: 'charlie', name: 'Alfa' }] })), true);
  });
  test('the name defaults to the id on both sides: no change', () => {
    const plain = parseRoversAnswer({ multi: true, rovers: [{ id: 'alfa' }] });
    assert.equal(roverListChanged(plain, parseRoversAnswer({ multi: true, rovers: [{ id: 'alfa', name: 'alfa' }] })), false);
  });
  test('an answer the page does not understand is never followed', () => {
    assert.equal(roverListChanged(alfa, parseRoversAnswer({ multi: true, rovers: [] })), false);
    assert.equal(roverListChanged(alfa, null), false);
    assert.equal(roverListChanged(null, null), false);
  });
  test('nothing shown yet and a valid answer: follow', () => {
    assert.equal(roverListChanged(null, single), true);
    assert.equal(roverListChanged(null, alfa), true);
  });
});

describe('the selected rover in the address', () => {
  test('read from ?rover=<id>', () => {
    assert.equal(roverInSearch('?rover=b'), 'b');
    assert.equal(roverInSearch('?theme=dark&rover=a%20b'), 'a b');
    assert.equal(roverInSearch(''), null);
    assert.equal(roverInSearch('?rover='), null);
  });
  test('only a listed rover is selected; another id is reported as unknown', () => {
    assert.deepEqual(selectionFromSearch('?rover=b', ROVERS), { rover: ROVERS[1], unknown: null });
    assert.deepEqual(selectionFromSearch('?rover=zubat', ROVERS), { rover: null, unknown: 'zubat' });
    assert.deepEqual(selectionFromSearch('', ROVERS), { rover: null, unknown: null });
  });
  test('Selecting a rover: the address reads ?rover=b, other parameters kept', () => {
    assert.equal(searchSelecting('', 'b'), '?rover=b');
    assert.equal(searchSelecting('?rover=a', 'b'), '?rover=b');
    assert.equal(searchSelecting('?theme=dark&rover=a', 'b'), '?theme=dark&rover=b');
  });
  test('Two operators at once: each tab reads its own address', () => {
    const tab1 = selectionFromSearch('?rover=a', ROVERS).rover;
    const tab2 = selectionFromSearch('?rover=b', ROVERS).rover;
    assert.equal(scopedUrl('/ws/health', roverScope(tab1.id)), '/ws/health?rover=a');
    assert.equal(scopedUrl('/ws/health', roverScope(tab2.id)), '/ws/health?rover=b');
  });
});

describe('chips of the rover bar', () => {
  const arc = ROVERS[0];
  test('no fleet entry yet: no data', () => {
    const chip = chipView(arc, undefined);
    assert.equal(chip.name, 'Arcanine');
    assert.equal(chip.hasData, false);
    assert.deepEqual(chip.state, { text: 'No data', tone: 'idle' });
  });
  test('stale: no telemetry; armed and stale is still shown', () => {
    assert.deepEqual(chipView(arc, { id: 'a', fresh: false, armed: false }).state, { text: 'No telemetry', tone: 'crit' });
    assert.deepEqual(chipView(arc, { id: 'a', fresh: false, armed: true }).state, { text: 'Armed? No telemetry', tone: 'crit' });
  });
  test('fresh and armed', () => {
    const chip = chipView(arc, { id: 'a', fresh: true, armed: true, readiness: 'READY' });
    assert.equal(chip.armed, true);
    assert.equal(chip.fresh, true);
    assert.deepEqual(chip.state, { text: 'Armed', tone: 'warn' });
  });
  test('fresh and disarmed: the readiness state in plain words', () => {
    const word = (readiness) => chipView(arc, { id: 'a', fresh: true, armed: false, readiness }).state;
    assert.deepEqual(word('READY'), { text: 'Ready', tone: 'ok' });
    assert.deepEqual(word('CHECK'), { text: 'Check needed', tone: 'warn' });
    assert.deepEqual(word('STARTING'), { text: 'Starting up', tone: 'accent' });
    assert.deepEqual(word('RECOVERING'), { text: 'Please wait', tone: 'accent' });
    assert.deepEqual(word(''), { text: 'Disarmed', tone: 'idle' });
    assert.deepEqual(word(undefined), { text: 'Disarmed', tone: 'idle' });
    assert.deepEqual(word('NEW_STATE'), { text: 'NEW_STATE', tone: 'idle' });
  });
  test('the name falls back to the id', () => {
    assert.equal(chipView({ id: 'onix' }, null).name, 'onix');
  });
  test('one chip per listed rover, in order; unlisted entries ignored; the selected one marked', () => {
    const chips = fleetChips(ROVERS, {
      rovers: [
        { id: 'zubat', name: 'Zubat', fresh: true, armed: true, readiness: 'READY' },
        { id: 'b', name: 'Bulbasaur', fresh: true, armed: true, readiness: 'READY' },
      ],
    }, 'a');
    assert.deepEqual(chips.map((c) => c.id), ['a', 'b']);
    assert.equal(chips[0].selected, true);
    assert.equal(chips[0].hasData, false);
    assert.equal(chips[1].armed, true);
  });
  test('Rover arms: b armed, a as before', () => {
    const before = fleetChips(ROVERS, { rovers: [{ id: 'a', fresh: true, armed: false, readiness: 'READY' }, { id: 'b', fresh: true, armed: false, readiness: 'READY' }] });
    const after = fleetChips(ROVERS, { rovers: [{ id: 'a', fresh: true, armed: false, readiness: 'READY' }, { id: 'b', fresh: true, armed: true, readiness: 'READY' }] });
    assert.deepEqual(after[0], before[0]);
    assert.equal(after[1].armed, true);
  });
  test('no snapshot yet: every listed rover without data', () => {
    assert.deepEqual(fleetChips(ROVERS, null).map((c) => c.state.text), ['No data', 'No data']);
  });
});

describe('Old data is never shown under the new name: no data yet', () => {
  test('the empty answers of a rover that sent nothing', () => {
    assert.equal(hasNoData(null), true);
    assert.equal(hasNoData(undefined), true);
    assert.equal(hasNoData({}), true);
    assert.equal(hasNoData({ seq: 1 }), false);
  });
});

describe('drive binding', () => {
  const run = (events, start = DRIVE_IDLE) => {
    let state = start;
    const sent = [];
    for (const event of events) {
      const out = driveStep(state, event);
      state = out.state;
      sent.push(...out.sends);
    }
    return { state, sent };
  };

  test('a drive message names the rover captured at enable', () => {
    const { sent } = run([{ type: 'enable', scope: A }, { type: 'tick', speed: 0.5, steering: 0.1 }]);
    assert.equal(sent.length, 1);
    assert.deepEqual(sent[0].body, { cmd_type: 'drive', params: { speed_ms: 0.5, steering: 0.1 }, issued_by: 'dashboard', rover: 'a' });
    assert.equal(sent[0].target, A);
  });

  test('Switch while driving: a final zero to a, none after, none to b, drive off until enabled again', () => {
    const { state, sent } = run([
      { type: 'enable', scope: A },
      { type: 'tick', speed: 1, steering: 0 },
      { type: 'tick', speed: 1, steering: 0.2 },
      { type: 'select', scope: B },
      { type: 'tick', speed: 1, steering: 0.2 },
      { type: 'zero' },
      { type: 'end' },
    ]);
    const rovers = sent.map((s) => s.body.rover);
    assert.deepEqual(rovers, ['a', 'a', 'a']);
    assert.deepEqual(sent[2].body.params, { speed_ms: 0, steering: 0 }, 'the last message to a is a zero');
    assert.equal(rovers.includes('b'), false);
    assert.equal(state.enabled, false);
    // Drive for b only after the operator enables it again, and then for b.
    const again = run([{ type: 'enable', scope: B }, { type: 'tick', speed: 0.3, steering: 0 }], state);
    assert.deepEqual(again.sent.map((s) => s.body.rover), ['b']);
  });

  test('the switch done by a remount: the drive card goes away while driving a', () => {
    const { state, sent } = run([{ type: 'enable', scope: A }, { type: 'tick', speed: 1, steering: 0 }, { type: 'end' }]);
    assert.deepEqual(sent.map((s) => [s.body.rover, s.body.params.speed_ms]), [['a', 1], ['a', 0]]);
    assert.equal(state.enabled, false);
  });

  test('selecting the same rover again does not stop drive', () => {
    const { state, sent } = run([{ type: 'enable', scope: A }, { type: 'select', scope: roverScope('a', 'Arcanine') }]);
    assert.equal(state.enabled, true);
    assert.equal(sent.length, 0);
  });

  test('no rover selected: drive cannot be enabled, nothing is sent', () => {
    const { state, sent } = run([{ type: 'enable', scope: NOWHERE }, { type: 'tick', speed: 1, steering: 0 }, { type: 'end' }]);
    assert.equal(state.enabled, false);
    assert.equal(sent.length, 0);
  });

  test('enabling twice keeps the first capture', () => {
    const { sent } = run([{ type: 'enable', scope: A }, { type: 'enable', scope: B }, { type: 'tick', speed: 1, steering: 0 }]);
    assert.deepEqual(sent.map((s) => s.body.rover), ['a']);
  });

  test('switched off: a zero while drive is allowed, none when it is not (as before)', () => {
    assert.equal(run([{ type: 'enable', scope: A }, { type: 'disable', canDrive: true }]).sent.length, 1);
    assert.equal(run([{ type: 'enable', scope: A }, { type: 'disable', canDrive: false }]).sent.length, 0);
    assert.equal(run([{ type: 'disable', canDrive: true }]).sent.length, 0, 'nothing when drive was never on');
  });

  test('single-rover mode: the drive body as before, no rover', () => {
    const { sent } = run([{ type: 'enable', scope: SINGLE }, { type: 'tick', speed: 0.4, steering: -0.5 }, { type: 'zero' }, { type: 'end' }]);
    assert.equal(sent.length, 3);
    for (const s of sent) assert.equal('rover' in s.body, false);
    assert.equal(JSON.stringify(sent[0].body), JSON.stringify(driveCommand(0.4, -0.5)));
    assert.equal(JSON.stringify(sent[0].body), '{"cmd_type":"drive","params":{"speed_ms":0.4,"steering":-0.5},"issued_by":"dashboard"}');
  });

  test('ticks, zero and end while off send nothing', () => {
    assert.equal(run([{ type: 'tick', speed: 1, steering: 0 }, { type: 'zero' }, { type: 'end' }, { type: 'select', scope: B }]).sent.length, 0);
  });
});
