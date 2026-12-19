// Tests of the answer rule for a disarm or an E-STOP (src/rover.js
// stopAnswerOutcome), the toast trim (addToast) and the chips while /ws/fleet
// is closed (fleetChips linkUp). Run from ui/: node --test
//
// The rover answers a disarm or an E-STOP only with ACK_COMPLETED once PX4
// reports disarmed, or ACK_FAILED (src/rover_monitor/src/telemetry_publisher.cpp,
// start_disarm / on_disarm_timer); the CC writes "ACK timeout" after
// ack_timeout_s (control_center/cc/ack_tracker.py).

import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { describe, test } from 'node:test';

import {
  LOOSE_TOAST_CAP, STOP_ANSWER_POLL_MS, STOP_ANSWER_TIMEOUT_MS, STOP_COMMANDS, addToast, fleetChips,
  stopAnswerOutcome,
} from '../src/rover.js';

const SENT_AT = 2_000_000;
const rec = (fields) => ({ cmd_id: 'c1', cmd_type: 'disarm', ack_status: 'SENT', message: 'Command sent', rover: 'a', ...fields });
const answer = (cmdType, history, at = 1000) => stopAnswerOutcome({
  cmdType, history, cmdId: 'c1', rover: 'a', nowMs: SENT_AT + at, sentAtMs: SENT_AT,
});
const CUT = '. If the motor may still be live, cut its power.';

describe('the answer rule for a disarm or an E-STOP', () => {
  for (const cmdType of ['disarm', 'estop']) {
    const name = STOP_COMMANDS[cmdType];
    test(`${cmdType}: ACK_ACCEPTED, ACK_RECEIVED and SENT are still waiting`, () => {
      for (const status of ['ACK_ACCEPTED', 'ACK_RECEIVED', 'SENT']) {
        assert.deepEqual(answer(cmdType, [rec({ ack_status: status })]), { state: 'pending', text: '' }, status);
      }
    });
    test(`${cmdType}: ACK_COMPLETED is confirmed, named ${name}`, () => {
      assert.deepEqual(answer(cmdType, [rec({ ack_status: 'ACK_COMPLETED', message: 'PX4 confirmed disarmed' })]),
        { state: 'confirmed', text: `${name} confirmed: PX4 confirmed disarmed` });
    });
    test(`${cmdType}: ACK_FAILED is failed, with the rover's reason`, () => {
      assert.deepEqual(answer(cmdType, [rec({ ack_status: 'ACK_FAILED', message: 'PX4 still armed after 3 s' })]),
        { state: 'failed', text: `${name} NOT confirmed: PX4 still armed after 3 s${CUT}` });
    });
    test(`${cmdType}: ACK_REJECTED is failed`, () => {
      assert.equal(answer(cmdType, [rec({ ack_status: 'ACK_REJECTED', message: 'no' })]).state, 'failed');
    });
    test(`${cmdType}: the CC's "ACK timeout" is failed, no answer from the rover`, () => {
      assert.deepEqual(answer(cmdType, [rec({ ack_status: 'ACK_FAILED', message: 'ACK timeout' })]),
        { state: 'failed', text: `${name} NOT confirmed: no answer from the rover${CUT}` });
    });
    test(`${cmdType}: the page's own timeout is failed, no answer`, () => {
      assert.equal(answer(cmdType, [rec({ ack_status: 'ACK_ACCEPTED' })], STOP_ANSWER_TIMEOUT_MS - 1).state, 'pending');
      assert.deepEqual(answer(cmdType, [rec({ ack_status: 'ACK_ACCEPTED' })], STOP_ANSWER_TIMEOUT_MS),
        { state: 'failed', text: `${name} NOT confirmed: no answer from the rover${CUT}` });
      assert.deepEqual(answer(cmdType, null, STOP_ANSWER_TIMEOUT_MS),
        { state: 'failed', text: `${name} NOT confirmed: no answer from the Control Center${CUT}` });
    });
  }

  test('the page waits longer than the CC (ack_timeout_s in config/control_center.yaml) plus a poll', () => {
    const config = readFileSync(new URL('../../config/control_center.yaml', import.meta.url), 'utf8');
    const match = /^\s*ack_timeout_s:\s*([0-9.]+)/m.exec(config);
    assert.ok(match, 'ack_timeout_s is in the config');
    const ccMs = Number(match[1]) * 1000;
    assert.ok(STOP_ANSWER_TIMEOUT_MS >= ccMs + 2 * STOP_ANSWER_POLL_MS,
      `${STOP_ANSWER_TIMEOUT_MS} ms vs CC ${ccMs} ms + two polls of ${STOP_ANSWER_POLL_MS} ms`);
  });

  test('a record of another rover is ignored', () => {
    assert.equal(answer('disarm', [rec({ rover: 'b', ack_status: 'ACK_COMPLETED' })]).state, 'pending');
  });
});

describe('toast trim', () => {
  const toast = (n, sticky = false) => ({ id: `t${n}`, text: `toast ${n}`, tone: sticky ? 'crit' : 'ok', sticky });
  const run = (toasts, multi) => toasts.reduce((list, t) => addToast(list, t, { multi }), []);

  test('single-rover mode: the last four, sticky ones included (as before)', () => {
    const list = run([toast(1, true), toast(2), toast(3), toast(4), toast(5)], false);
    assert.deepEqual(list.map((t) => t.id), ['t2', 't3', 't4', 't5']);
  });

  test('multi-rover mode: a sticky toast stays after many newer ones', () => {
    const list = run([toast(1, true), toast(2), toast(3), toast(4), toast(5), toast(6), toast(7)], true);
    assert.deepEqual(list.map((t) => t.id), ['t1', 't4', 't5', 't6', 't7']);
    assert.equal(list.filter((t) => !t.sticky).length, LOOSE_TOAST_CAP);
  });

  test('multi-rover mode: several sticky toasts all stay, in order', () => {
    const list = run([toast(1, true), toast(2), toast(3, true), toast(4), toast(5), toast(6), toast(7), toast(8, true)], true);
    assert.deepEqual(list.map((t) => t.id), ['t1', 't3', 't4', 't5', 't6', 't7', 't8']);
  });

  test('multi-rover mode: up to four loose toasts are all kept', () => {
    assert.deepEqual(run([toast(1), toast(2), toast(3), toast(4)], true).map((t) => t.id), ['t1', 't2', 't3', 't4']);
  });
});

describe('chips while /ws/fleet is closed and after it reopens', () => {
  const rovers = [{ id: 'a', name: 'Alfa' }, { id: 'b', name: 'Bravo' }];
  const snapshot = { rovers: [
    { id: 'a', fresh: true, armed: true, readiness: 'READY' },
    { id: 'b', fresh: true, armed: false, readiness: 'READY' },
  ] };
  const CLAIMS = /Ready|Armed|Disarmed/;

  test('open: the fleet state', () => {
    assert.deepEqual(fleetChips(rovers, snapshot, 'a').map((c) => c.state.text), ['Armed', 'Ready']);
  });

  test('closed: no chip claims Ready, Armed or Disarmed, also with an old snapshot passed', () => {
    for (const old of [null, snapshot]) {
      const chips = fleetChips(rovers, old, 'a', { linkUp: false });
      assert.deepEqual(chips.map((c) => c.state.text), ['No fleet link', 'No fleet link']);
      for (const chip of chips) {
        assert.equal(CLAIMS.test(chip.state.text), false);
        assert.equal(chip.armed, null);
        assert.equal(chip.fresh, null);
      }
      assert.deepEqual(chips.map((c) => [c.id, c.name, c.selected]), [['a', 'Alfa', true], ['b', 'Bravo', false]]);
    }
  });

  test('reopened: the first snapshot restores the chips', () => {
    const closed = fleetChips(rovers, null, 'a', { linkUp: false });
    const reopened = fleetChips(rovers, snapshot, 'a', { linkUp: true });
    assert.notDeepEqual(closed, reopened);
    assert.deepEqual(reopened, fleetChips(rovers, snapshot, 'a'));
  });
});
