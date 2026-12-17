// Tests of the colour exposure logic of the Cameras card (src/camera_exposure.js).
// Run from ui/: node --test
//
// The health messages come from control_center/tests/health_samples.py, stored
// as the JSON the page receives, with the backend gate's answer to exposure
// 120, gain 64 (tests.health_samples.EXPOSURE_PARAMS).

import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { describe, test } from 'node:test';

import {
  ARMED, AUTO_EXPOSURE, buildExposureView, colorExposureOf, exposureCommand, exposureMs,
} from '../src/camera_exposure.js';

const samples = JSON.parse(
  readFileSync(new URL('../../tests/fixtures/health_samples.json', import.meta.url), 'utf8'),
);

const LIVE = { live: true, everLive: true, ageS: 0 };
const LOST = { live: false, everLive: true, ageS: 12 };

const health = (name) => structuredClone(samples[name].health);
const depthCam = (message) => message.cameras.find((cam) => cam.cameraId === 'd435i');
const view = (name, link = LIVE) => {
  const message = health(name);
  return buildExposureView({ health: message, link, cam: depthCam(message) });
};
// The page's request as the gate's fixture answer was made for.
const SENT = { exposureText: '120', gainText: '64' };

describe('what the entry shows', () => {
  test('the driver values, the exposure in milliseconds, the limits', () => {
    const v = view('ready');
    assert.equal(v.exposure, 80);
    assert.equal(v.gain, 32);
    assert.equal(v.exposureText, '8.0 ms');
    assert.deepEqual(v.limits, { exposure: { min: 1, max: 333 }, gain: { min: 0, max: 128 } });
    assert.equal(v.limitsText, 'Exposure 1 to 333 (0.1 ms to 33.3 ms), gain 0 to 128.');
  });

  test('zeros proto3 JSON leaves out are zeros', () => {
    const message = health('exposure_gain_zero');
    assert.equal(depthCam(message).colorExposure.gain, undefined);
    assert.equal(colorExposureOf(depthCam(message)).gain, 0);
    assert.equal(colorExposureOf(depthCam(message)).gainMin, 0);
    assert.equal(view('exposure_gain_zero').gain, 0);
  });

  test('nothing for a camera without reported settings', () => {
    for (const name of ['legacy_ready', 'starting']) {
      assert.equal(view(name), null, name);
    }
    const message = health('ready');
    const tracking = message.cameras.find((cam) => cam.cameraId === 't265');
    assert.equal(buildExposureView({ health: message, link: LIVE, cam: tracking }), null);
  });

  test('milliseconds with one decimal', () => {
    assert.equal(exposureMs(1), '0.1 ms');
    assert.equal(exposureMs(333), '33.3 ms');
    assert.equal(exposureMs(undefined), '0.0 ms');
  });
});

describe('when the fields are enabled, as the gate decides', () => {
  test('every sample the page can show agrees with the backend gate', () => {
    let compared = 0;
    for (const [name, sample] of Object.entries(samples)) {
      const v = view(name);
      const gate = sample.set_camera_exposure;
      if (v === null) {
        // Nothing to set: the gate refuses too.
        assert.equal(gate.allowed, false, name);
        continue;
      }
      const command = exposureCommand(SENT, v);
      const pageAllows = v.canSet && !command.error;
      assert.equal(pageAllows, gate.allowed, `${name}: ${gate.reason}`);
      if (!gate.allowed && v.disabledReason) assert.equal(v.disabledReason, gate.reason, name);
      compared += 1;
    }
    assert.ok(compared >= 10, `only ${compared} samples compared`);
  });

  test('armed, lost telemetry and auto exposure disable them with the reason', () => {
    assert.equal(view('network_armed').disabledReason, ARMED);
    assert.equal(view('network_armed').canSet, false);
    assert.match(view('ready', LOST).disabledReason, /telemetry from the rover is live/);
    assert.equal(view('exposure_auto').disabledReason, AUTO_EXPOSURE);
    assert.equal(view('ready').disabledReason, '');
    assert.equal(view('ready').canSet, true);
  });
});

describe('the command', () => {
  test('two whole numbers within the limits', () => {
    assert.deepEqual(exposureCommand(SENT, view('ready')), { params: { exposure: 120, gain: 64 } });
    assert.deepEqual(exposureCommand({ exposureText: ' 333 ', gainText: '0' }, view('ready')),
      { params: { exposure: 333, gain: 0 } });
    assert.deepEqual(exposureCommand({ exposureText: '1', gainText: '128' }, view('ready')),
      { params: { exposure: 1, gain: 128 } });
  });

  test('outside the limits or not a whole number: the first wrong field', () => {
    const v = view('ready');
    const error = (exposureText, gainText) => exposureCommand({ exposureText, gainText }, v).error;
    assert.equal(error('334', '64'), 'Exposure must be between 1 and 333.');
    assert.equal(error('0', '64'), 'Exposure must be between 1 and 333.');
    assert.equal(error('120', '129'), 'Gain must be between 0 and 128.');
    assert.equal(error('120', '-1'), 'Gain must be between 0 and 128.');
    for (const text of ['', '12.5', '1e2', 'abc', '0x10', '+5']) {
      assert.equal(error(text, '64'), 'Exposure must be a whole number.', text);
      assert.equal(error('120', text), 'Gain must be a whole number.', text);
    }
    assert.equal(error('400', 'x'), 'Exposure must be between 1 and 333.');
  });

  test('the values the camera has already are not sent again', () => {
    assert.equal(exposureCommand({ exposureText: '80', gainText: '32' }, view('ready')).error,
      'These are the values the camera has.');
  });

  test('never auto exposure, never anything but exposure and gain', () => {
    const { params } = exposureCommand(SENT, view('ready'));
    assert.deepEqual(Object.keys(params).sort(), ['exposure', 'gain']);
    assert.equal(exposureCommand(SENT, null).error, 'The rover reports no colour camera settings.');
  });
});
