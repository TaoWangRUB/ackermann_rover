// Colour exposure and gain of the depth camera (Cameras card): what the page
// shows and when it may set them.
//
// Plain functions without React, so the rules run under `node --test`
// (ui/test/camera_exposure.test.js).
//
// The rover reports what the camera driver has (CamStatus.color_exposure,
// proto3 JSON colorExposure: exposure, gain, autoExposure and the limits the
// page may set). Exposure counts 100 microseconds (librealsense, D400 colour
// sensor: 80 = 8 ms); gain has no unit. The limits are the camera's own range
// with the exposure capped at one frame period of the colour stream, so a
// longer exposure cannot lower the frame rate.
//
// Auto exposure is never offered: it would change the picture RTAB-Map sees
// while it maps. The backend's gate (cc/camera_exposure.py) and the rover
// check the same again; the rover's answer comes back as a toast.

// Same words as the backend's refusals.
export const ARMED = 'Disarm before changing the camera exposure: the rover changes no camera '
  + 'setting while it is armed.';
export const AUTO_EXPOSURE = 'The colour camera runs with auto exposure, which this page does not change.';
const NOT_LIVE = 'Available once telemetry from the rover is live.';

// proto3 JSON leaves zero values out.
const int = (value) => (Number.isFinite(value) ? value : 0);

// "8.0 ms" for 80.
export function exposureMs(exposure) {
  return `${(int(exposure) / 10).toFixed(1)} ms`;
}

// The camera's colour settings with every field present, or null when the
// rover reports none for it.
export function colorExposureOf(cam) {
  const color = cam?.colorExposure;
  if (!color || typeof color !== 'object') return null;
  return {
    exposure: int(color.exposure),
    gain: int(color.gain),
    autoExposure: !!color.autoExposure,
    exposureMin: int(color.exposureMin),
    exposureMax: int(color.exposureMax),
    gainMin: int(color.gainMin),
    gainMax: int(color.gainMax),
  };
}

// Why the fields are disabled, or '' when they are not. Same order as the
// backend's gate after the values: telemetry, armed, auto exposure.
export function exposureDisabledReason({ health, link, color }) {
  if (!link?.live) return NOT_LIVE;
  if (health?.px4?.armed) return ARMED;
  if (color?.autoExposure) return AUTO_EXPOSURE;
  return '';
}

// What the depth camera's entry shows: null when the rover reports no colour
// settings for it (driver not running, older rover software), else
// { exposure, gain, exposureText, limits, limitsText, canSet, disabledReason }.
export function buildExposureView({ health, link, cam }) {
  const color = colorExposureOf(cam);
  if (!color) return null;
  const disabledReason = exposureDisabledReason({ health, link, color });
  return {
    exposure: color.exposure,
    gain: color.gain,
    exposureText: exposureMs(color.exposure),
    limits: {
      exposure: { min: color.exposureMin, max: color.exposureMax },
      gain: { min: color.gainMin, max: color.gainMax },
    },
    limitsText: `Exposure ${color.exposureMin} to ${color.exposureMax} `
      + `(${exposureMs(color.exposureMin)} to ${exposureMs(color.exposureMax)}), `
      + `gain ${color.gainMin} to ${color.gainMax}.`,
    canSet: disabledReason === '',
    disabledReason,
  };
}

// One field's text as a whole number within [min, max]: { value } or { error }.
function parseField(label, text, { min, max }) {
  const trimmed = String(text ?? '').trim();
  if (!/^-?\d+$/.test(trimmed)) return { error: `${label} must be a whole number.` };
  const value = Number(trimmed);
  if (value < min || value > max) return { error: `${label} must be between ${min} and ${max}.` };
  return { value };
}

// The two fields as the command's params: { params: { exposure, gain } } or
// { error } naming the first field that is wrong. Unchanged values are an
// error too, so Apply does nothing by accident.
export function exposureCommand({ exposureText, gainText }, view) {
  if (!view) return { error: 'The rover reports no colour camera settings.' };
  const exposure = parseField('Exposure', exposureText, view.limits.exposure);
  if (exposure.error) return { error: exposure.error };
  const gain = parseField('Gain', gainText, view.limits.gain);
  if (gain.error) return { error: gain.error };
  if (exposure.value === view.exposure && gain.value === view.gain) {
    return { error: 'These are the values the camera has.' };
  }
  return { params: { exposure: exposure.value, gain: gain.value } };
}
