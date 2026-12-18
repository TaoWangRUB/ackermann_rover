// Tests of the answer to an E-STOP sent from the chip of a rover the page does
// not show (src/rover.js estopOutcome). Run from ui/: node --test
//
// The records are those of GET /api/command/history?rover=<id>, as the
// Control Center's ACK tracker writes them (control_center/cc/ack_tracker.py).

import assert from 'node:assert/strict';
import { describe, test } from 'node:test';

import { ESTOP_POLL_MS, ESTOP_TIMEOUT_MS, estopOutcome } from '../src/rover.js';

const SENT_AT = 1_000_000;
const record = (fields) => ({ cmd_id: 'c1', cmd_type: 'estop', ack_status: 'SENT', message: 'Command sent', rover: 'b', ...fields });
const outcome = (history, { at = 1000, rover = 'b', cmdId = 'c1' } = {}) => estopOutcome({
  history, cmdId, rover, nowMs: SENT_AT + at, sentAtMs: SENT_AT,
});
const CUT_POWER = '. If the motor may still be live, cut its power.';

describe('estopOutcome', () => {
  test('the wait: 7 s (the CC gives up after 5 s), polled every 500 ms', () => {
    assert.equal(ESTOP_TIMEOUT_MS, 7000);
    assert.equal(ESTOP_POLL_MS, 500);
  });

  test('ACK_COMPLETED: confirmed, with the rover\'s message', () => {
    assert.deepEqual(outcome([record({ ack_status: 'ACK_COMPLETED', message: 'PX4 disarmed' })]),
      { state: 'confirmed', text: 'E-STOP confirmed: PX4 disarmed' });
  });

  test('ACK_ACCEPTED is not a confirmation: still waiting (the rover answers only COMPLETED or FAILED)', () => {
    assert.deepEqual(outcome([record({ ack_status: 'ACK_ACCEPTED', message: '' })]),
      { state: 'pending', text: '' });
  });

  test('ACK_COMPLETED without a message: just the word', () => {
    assert.deepEqual(outcome([record({ ack_status: 'ACK_COMPLETED', message: '' })]),
      { state: 'confirmed', text: 'E-STOP confirmed' });
  });

  test('ACK_REJECTED: failed, with the reason', () => {
    assert.deepEqual(outcome([record({ ack_status: 'ACK_REJECTED', message: 'PX4 not connected' })]),
      { state: 'failed', text: `E-STOP NOT confirmed: PX4 not connected${CUT_POWER}` });
  });

  test('ACK_FAILED with "ACK timeout": failed, no answer from the rover', () => {
    assert.deepEqual(outcome([record({ ack_status: 'ACK_FAILED', message: 'ACK timeout' })]),
      { state: 'failed', text: `E-STOP NOT confirmed: no answer from the rover${CUT_POWER}` });
  });

  test('ACK_FAILED with a reason: failed, with the reason', () => {
    assert.equal(outcome([record({ ack_status: 'ACK_FAILED', message: 'still armed after 3 s' })]).text,
      `E-STOP NOT confirmed: still armed after 3 s${CUT_POWER}`);
  });

  test('a terminal answer counts also before the timeout', () => {
    assert.equal(outcome([record({ ack_status: 'ACK_REJECTED', message: 'x' })], { at: 10 }).state, 'failed');
    assert.equal(outcome([record({ ack_status: 'ACK_COMPLETED' })], { at: 10 }).state, 'confirmed');
  });

  test('still SENT before the timeout: pending', () => {
    assert.deepEqual(outcome([record({})], { at: ESTOP_TIMEOUT_MS - 1 }), { state: 'pending', text: '' });
  });

  test('still SENT after the timeout: failed, no answer from the rover', () => {
    assert.deepEqual(outcome([record({})], { at: ESTOP_TIMEOUT_MS }),
      { state: 'failed', text: `E-STOP NOT confirmed: no answer from the rover${CUT_POWER}` });
  });

  test('no record yet: pending, then failed after the timeout', () => {
    assert.equal(outcome([], { at: 100 }).state, 'pending');
    assert.equal(outcome([], { at: ESTOP_TIMEOUT_MS + 1 }).state, 'failed');
  });

  test('a status that ends nothing (in progress, unknown) waits like SENT', () => {
    assert.equal(outcome([record({ ack_status: 'ACK_IN_PROGRESS' })]).state, 'pending');
    assert.equal(outcome([record({ ack_status: 'UNKNOWN(9)' })], { at: ESTOP_TIMEOUT_MS }).state, 'failed');
  });

  test('a record of another rover is ignored, also with the same cmd_id', () => {
    const history = [record({ rover: 'a', ack_status: 'ACK_COMPLETED' })];
    assert.equal(outcome(history).state, 'pending');
    assert.equal(outcome(history, { at: ESTOP_TIMEOUT_MS }).state, 'failed');
  });

  test('a record without a rover is ignored in multi-rover mode', () => {
    const { rover, ...noRover } = record({ ack_status: 'ACK_COMPLETED' });
    assert.equal(rover, 'b');
    assert.equal(outcome([noRover]).state, 'pending');
  });

  test('single-rover mode (rover null): records carry no rover and count', () => {
    const { rover, ...noRover } = record({ ack_status: 'ACK_COMPLETED' });
    assert.equal(rover, 'b');
    assert.equal(outcome([noRover], { rover: null }).state, 'confirmed');
  });

  test('another command\'s record is ignored', () => {
    assert.equal(outcome([record({ cmd_id: 'c2', ack_status: 'ACK_COMPLETED' })]).state, 'pending');
  });

  test('the newest record of the command decides (the tracker keeps one per cmd_id, newest first)', () => {
    assert.equal(outcome([record({ ack_status: 'ACK_COMPLETED' }), record({})]).state, 'confirmed');
  });

  test('camelCase records are read too', () => {
    assert.equal(outcome([{ cmdId: 'c1', ackStatus: 'ACK_COMPLETED', message: '', rover: 'b' }]).state, 'confirmed');
  });

  test('history not readable: pending, then failed naming the Control Center', () => {
    assert.equal(outcome(null, { at: 100 }).state, 'pending');
    assert.deepEqual(outcome(null, { at: ESTOP_TIMEOUT_MS }),
      { state: 'failed', text: `E-STOP NOT confirmed: no answer from the Control Center${CUT_POWER}` });
    assert.equal(outcome({ error: 'rover not listed' }, { at: ESTOP_TIMEOUT_MS }).state, 'failed');
  });
});
