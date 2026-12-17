// Tests of the Restart card logic (src/restart.js). Run from ui/: node --test
//
// The health messages come from control_center/tests/health_samples.py, stored
// as the JSON the page receives, with the backend gate's answer to a restart.

import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { describe, test } from 'node:test';

import {
  ARMED, RESTART_CHOICES, buildRestartView, confirmText, restartDisabledReason,
} from '../src/restart.js';

const samples = JSON.parse(
  readFileSync(new URL('../../tests/fixtures/health_samples.json', import.meta.url), 'utf8'),
);

const LIVE = { live: true, everLive: true, ageS: 0 };
const LOST = { live: false, everLive: true, ageS: 12 };
const NEVER = { live: false, everLive: false, ageS: null };

const health = (name) => structuredClone(samples[name].health);
const withSupervisor = (state) => {
  const message = health('ready');
  if (state === undefined) delete message.readiness.supervisorState;
  else message.readiness.supervisorState = state;
  return message;
};

describe('the choices', () => {
  test('the scopes of the rover supervisor, in this order, never the monitor', () => {
    assert.deepEqual(RESTART_CHOICES.map((c) => c.scope),
      ['all', 'tracking_camera', 'depth_camera', 'slam', 'navigation', 'px4_link']);
    assert.deepEqual(RESTART_CHOICES.map((c) => c.label),
      ['Everything', 'Cameras', 'Depth camera', 'Mapping', 'Navigation', 'Flight controller link']);
  });

  test('the confirm text says how long, whether the map starts again, and no arming', () => {
    const confirm = Object.fromEntries(RESTART_CHOICES.map((c) => [c.scope, confirmText(c)]));
    assert.match(confirm.all, /about 8 minutes\. Starts a new map\./);
    assert.match(confirm.tracking_camera, /about 8 minutes\. Starts a new map\./);
    assert.match(confirm.depth_camera, /About 1 minute\. Map and navigation keep running\./);
    assert.match(confirm.slam, /about 7 minutes\. Starts a new map\./);
    assert.match(confirm.navigation, /about 5 minutes\./);
    assert.match(confirm.px4_link, /About 2 minutes\./);
    for (const [scope, text] of Object.entries(confirm)) {
      assert.match(text, /cannot be armed until it is back/, scope);
      assert.doesNotMatch(text, /systemctl|\.service|rover-|XRCE|DDS|SLAM/, scope);
    }
    for (const scope of ['depth_camera', 'navigation', 'px4_link']) {
      assert.doesNotMatch(confirm[scope], /new map/, scope);
    }
  });
});

describe('when the buttons are enabled', () => {
  test('a disarmed rover with a supervisor that watches, telemetry live', () => {
    for (const name of ['ready', 'network_home', 'check_battery_dark', 'check_px4_link', 'starting']) {
      const view = buildRestartView({ health: health(name), link: LIVE });
      assert.equal(view.disabledReason, '', name);
      assert.equal(view.canRestart, true, name);
      assert.equal(view.choices.length, 6, name);
    }
    assert.equal(restartDisabledReason({ health: withSupervisor('gave_up'), link: LIVE }), '');
  });

  test('telemetry not live: disabled, whatever the last message said', () => {
    for (const link of [LOST, NEVER, null]) {
      const view = buildRestartView({ health: health('ready'), link });
      assert.equal(view.canRestart, false);
      assert.equal(view.disabledReason, 'Available once telemetry from the rover is live.');
    }
    assert.equal(buildRestartView({ health: null, link: NEVER }).canRestart, false);
  });

  test('armed: disabled with the backend gate\'s own words', () => {
    for (const name of ['armed_in_manual', 'armed_with_warning', 'network_armed', 'legacy_armed']) {
      const view = buildRestartView({ health: health(name), link: LIVE });
      assert.equal(view.canRestart, false, name);
      assert.equal(view.disabledReason, ARMED, name);
      assert.equal(samples[name].restart.reason, ARMED, name);
    }
  });

  test('whatever the backend gate refuses, the page disables', () => {
    for (const [name, sample] of Object.entries(samples)) {
      if (sample.restart.allowed) continue;
      assert.equal(buildRestartView({ health: health(name), link: LIVE }).canRestart, false, name);
    }
  });

  test('no supervisor (simulator, tmux mode, older rover software): disabled with the reason', () => {
    for (const message of [withSupervisor('off'), withSupervisor(undefined), withSupervisor(''),
      health('legacy_ready'), health('empty_readiness')]) {
      const reason = restartDisabledReason({ health: message, link: LIVE });
      assert.match(reason, /no supervisor running/);
    }
  });

  test('a supervisor that cannot take a request now: disabled with the reason', () => {
    assert.match(restartDisabledReason({ health: withSupervisor('dry-run'), link: LIVE }), /only watches/);
    assert.match(restartDisabledReason({ health: withSupervisor('paused'), link: LIVE }), /paused/);
    for (const name of ['recovering', 'check_with_recovery']) {
      assert.match(restartDisabledReason({ health: health(name), link: LIVE }), /restarting a part right now/, name);
    }
  });
});
