// Restart card: what the operator may restart from the page, and when.
//
// Plain functions without React, so the rules run under `node --test`
// (ui/test/restart.test.js).
//
// The rover's supervisor carries a restart out (design D8 of
// add-appliance-mode); the page only asks for it, after a confirm step. The
// health monitor and the rover's container are never restarted from the
// page: the monitor carries this page's telemetry and the Disarm command.
//
// A button is enabled while telemetry is live, the rover is disarmed (the
// backend's gate refuses the same, cc/safety_gate.py) and the rover reports a
// supervisor that can act. The rover checks again and answers a refusal with
// a rejected command, which the page shows as a toast.
//
// Times are upper bounds from the supervisor's settle table
// (scripts/rover_units/supervisor_policy.py). A restart of mapping starts a
// new map (ROVER_RTABMAP_DELETE_DB is true by default).

const NEW_MAP = 'Starts a new map.';

// Restart.scope, in the order shown.
export const RESTART_CHOICES = [
  {
    scope: 'all',
    label: 'Everything',
    text: 'Cameras, mapping, navigation, the link to the flight controller, the recorder.',
    takes: `Up to about 8 minutes. ${NEW_MAP}`,
  },
  {
    scope: 'tracking_camera',
    label: 'Cameras',
    text: 'Both cameras, and with them mapping and navigation.',
    takes: `Up to about 8 minutes. ${NEW_MAP}`,
  },
  {
    scope: 'depth_camera',
    label: 'Depth camera',
    text: 'Only the depth camera.',
    takes: 'About 1 minute. Map and navigation keep running.',
  },
  {
    scope: 'slam',
    label: 'Mapping',
    text: 'Mapping and navigation.',
    takes: `Up to about 7 minutes. ${NEW_MAP}`,
  },
  {
    scope: 'navigation',
    label: 'Navigation',
    text: 'Navigation only.',
    takes: 'Up to about 5 minutes.',
  },
  {
    scope: 'px4_link',
    label: 'Flight controller link',
    text: 'The link to the flight controller and the drive mode.',
    takes: 'About 2 minutes.',
  },
];

const NOT_LIVE = 'Available once telemetry from the rover is live.';
// Same words as the backend's refusal.
export const ARMED = 'Disarm before restarting: the rover restarts nothing while it is armed.';
const NO_SUPERVISOR = 'This rover has no supervisor running (simulator, or a rover started by hand): '
  + 'restart it on its computer.';
const DRY_RUN = 'The rover\'s supervisor only watches here (dry-run): nothing can be restarted from the page.';
const PAUSED = 'The rover\'s supervisor is paused (someone is working on the rover by hand).';
const ACTING = 'The rover is restarting a part right now. Wait until it is done.';
const NO_ARM = 'The rover cannot be armed until it is back.';

// The confirm text of a choice.
export function confirmText(choice) {
  return `${choice.text} ${choice.takes} ${NO_ARM}`;
}

// Why the buttons are disabled, or '' when they are not. Same order as the
// backend's gate (telemetry, then armed), then what the rover says about its
// supervisor (Readiness.supervisor_state, proto3 JSON supervisorState).
export function restartDisabledReason({ health, link }) {
  if (!link?.live) return NOT_LIVE;
  if (health?.px4?.armed) return ARMED;
  const supervisor = health?.readiness?.supervisorState || '';
  switch (supervisor) {
    case 'watching':
    case 'gave_up':
      return '';
    case 'acting':
      return ACTING;
    case 'paused':
      return PAUSED;
    case 'dry-run':
      return DRY_RUN;
    default:
      // "off", or no state at all (older rover software).
      return NO_SUPERVISOR;
  }
}

// What the "Restart" card shows: { choices, canRestart, disabledReason }.
export function buildRestartView({ health, link }) {
  const disabledReason = restartDisabledReason({ health, link });
  return {
    choices: RESTART_CHOICES.map((choice) => ({ ...choice, confirm: confirmText(choice) })),
    canRestart: disabledReason === '',
    disabledReason,
  };
}
