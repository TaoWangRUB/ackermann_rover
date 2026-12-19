#!/usr/bin/env python3
"""Rules of the rover supervisor: which symptom, lasting how long, leads to
which action, how often, and when nothing is done at all.

Pure logic. No subprocess, no clock, no file: supervisor.py hands in the time
(seconds on a clock that never jumps), the latest line of health_feed.py, the
unit states from `systemctl show`, and gets back at most one action with its
steps, the text for the state file and the lines for the journal. That is what
lets scripts/rover_units/tests run a whole hour of rover time in a second.

    policy = Policy(mode='active')          # or 'dry-run'
    d = policy.decide(now, snapshot, units, target_active=True)
    d.action     # Action to carry out, or None (always None in dry-run)
    d.intent     # what was decided, also in dry-run
    d.logs       # lines for the journal, for a developer
    d.state      # fields of the state file, see render_state()
    policy.action_done(now, ok)             # when the last step has run

    # A restart the operator asked for on the page (restart.request), right
    # after decide() in the same tick; refused or turned into an action.
    req = parse_restart_request(text, wall)
    d = policy.request(now, req, busy=False, paused=False)

To change the ladder, edit the tables below (UNITS, LADDER, UNIT_ROWS and the
thresholds); the engine further down does not need to be touched. The design
is openspec/changes/add-appliance-mode/design.md, section D4.

Rules the engine applies to every row:

- Never while armed. A symptom is not even counted while armed, so after
  disarming it has to last its full time again before anything is done. When
  the flight controller cannot be heard and the last word from it was "armed",
  nothing is done until it reports disarmed. An action that was already
  running when the rover got armed goes no further than its current step
  until it is disarmed (supervisor.py, from State.hold).
- One action at a time. After an action, the part and everything it affects
  are left alone for the part's settle time.
- Only a unit that is `active` is judged by its health. `activating` means it
  is waiting at its own gate (unit_gate.sh, wait_for.sh) or systemd is already
  retrying it; a queued job means systemd has not got to it yet.
- All actions on one part share one count. A row acts only while the count of
  the last hour is below its limit; then the part is given up on until it has
  been good for 10 minutes or the rover is switched off and on.
- A symptom has to be seen without a gap for its whole time. Anything unknown
  (no feed line, stale health, a missing field) is not a symptom.

Python 3.6 or later, standard library only: the host's own Python, which is
3.8 on the Xavier and 3.6 on a Jetson with L4T 32 (Ubuntu 18.04). So no
`from __future__ import annotations` and nothing the library got after 3.6.
"""

from collections import OrderedDict
from typing import Any, Callable, Dict, List, NamedTuple, Optional, Tuple

# ── Thresholds ───────────────────────────────────────────────────────────
TARGET = 'rover-stack.target'
SELF_UNIT = 'rover-supervisor.service'
# Units of the target the supervisor never looks at. rover-lidar is optional
# and nothing in the stack uses its scan: restarting it is systemd's own
# business (Restart= in the unit). Any action here would put a "restarting"
# blocker in the readiness (rover_monitor) and take the one action slot from
# a part the rover needs, for a part it does not.
UNSUPERVISED = ('rover-lidar.service',)

# A feed line older than this is no information. The feed prints one a second.
FEED_FRESH_S = 5.0
# /monitor/health comes at 2 Hz; older than this counts as "no health line".
HEALTH_STALE_S = 3.0
# Age of the map -> odom transform. A healthy stack reads slightly negative
# (-92 ms measured on the rover 2026-11-22: RTAB-Map dates it a little ahead),
# so a negative age is fresh. Only the aggregator's "not available" value,
# exactly -1.0, or an age beyond the limit means there is no fresh transform.
TF_STALE_MS = 5000.0
TF_NOT_AVAILABLE_MS = -1.0
# The mode node repeats /px4_modes/announce every 5 s: three missed in a row.
ANNOUNCE_STALE_S = 15.0
# PX4 nav_state range of the external modes (RoverManual registers as 23).
EXTERNAL_MODES = range(23, 31)
# Camera ids as rover-monitor.service names them (depth_camera:=d435i).
DEPTH_CAMERA_ID = 'd435i'
TRACKING_CAMERA_ID = 't265'

WINDOW_S = 3600.0        # "per hour"
GOOD_RESET_S = 600.0     # a part given up on is watched again after this long good
MAX_TICK_GAP_S = 10.0    # a longer gap between two decisions is a gap in the evidence
NOTE_AFTER_S = 5.0       # a symptom is mentioned in the journal once it lasted this long
SHOW_ACTION_S = 5.0      # the state file shows an action at least this long
SUMMARY_PERIOD_S = 600.0
FIRST_SUMMARY_S = 60.0

BLOCKING_STEP_S = 300.0  # limit for a `systemctl stop` (four units, each up to 60 s)
QUICK_STEP_S = 30.0      # limit for a --no-block command


# ── Units ────────────────────────────────────────────────────────────────
class Unit(NamedTuple):
    """One systemd unit of rover-stack.target and what the supervisor needs to
    know about it. The order of UNITS is the order in which parts are
    considered when several show a symptom at once: what others depend on
    comes first."""
    name: str
    part: str                 # id in the state file
    label: str                # plain words, shown to the operator
    settle_s: float           # after an action: time until the part and all it
                              # affects are ready again, with some margin
    affects: Tuple[str, ...] = ()   # parts left alone during the settle time
    requires: Tuple[str, ...] = ()  # units that must be active before this one is started
    pause_s: float = 0.0      # > 0: never `restart`. Stop it together with the
                              # units of `affects`, wait this long, start them all


_CONTAINER = 'rover-container.service'
_XRCE = 'rover-xrce.service'
# Parts whose state is only known through the monitor.
_SEEN_THROUGH_MONITOR = ('px4_link', 'drive_mode', 'depth_camera', 'tracking_camera',
                         'slam', 'navigation')

# Settle times from the typical times to ready: T265 30 s, D435i 20 s, PX4 link
# 20 s, mode node 30 s, SLAM up to 150 s, Nav2 up to 240 s, monitor 20 s.
UNITS = (
    Unit(_CONTAINER, 'container', 'the rover software', 60.0,
         affects=('base', 'monitor', 'px4_link', 'drive_mode', 'tracking_camera',
                  'depth_camera', 'slam', 'navigation', 'recorder')),
    Unit('rover-base.service', 'base', 'the robot description', 60.0,
         requires=(_CONTAINER,)),
    # Everything else is judged through the monitor, so all of it waits.
    Unit('rover-monitor.service', 'monitor', 'the health monitor', 60.0,
         affects=_SEEN_THROUGH_MONITOR, requires=(_CONTAINER,)),
    # rover-px4-bringup Requires= rover-xrce, so systemd restarts it too:
    # 20 s for the link, 30 s for the mode node, margin.
    Unit(_XRCE, 'px4_link', 'the link to the flight controller', 90.0,
         affects=('drive_mode',), requires=(_CONTAINER,)),
    Unit('rover-mavlink.service', 'mavlink', 'the USB link to the flight controller', 30.0),
    Unit('rover-px4-hw-monitor.service', 'px4_hw_monitor',
         'the flight controller monitor', 30.0),
    Unit('rover-px4-bringup.service', 'drive_mode', 'the drive mode', 60.0,
         requires=(_CONTAINER, _XRCE)),
    # The T265 needs about 20 s between stop and start, and starting it
    # re-enumerates the USB hub it shares with the D435i. rover-d435i and
    # rover-slam are PartOf= rover-t265, rover-nav2 is PartOf= rover-slam: the
    # stop takes all four down and the start step brings all four back.
    # 20 + 30 + 20 + 150 + 240 s, margin.
    Unit('rover-t265.service', 'tracking_camera', 'the tracking camera', 480.0,
         affects=('depth_camera', 'slam', 'navigation'), requires=(_CONTAINER,),
         pause_s=20.0),
    Unit('rover-d435i.service', 'depth_camera', 'the depth camera', 60.0,
         affects=('slam', 'navigation'), requires=(_CONTAINER,)),
    # rover-nav2 is PartOf= rover-slam and restarts with it: 150 + 240 s, margin.
    Unit('rover-slam.service', 'slam', 'mapping', 420.0,
         affects=('navigation',), requires=(_CONTAINER,)),
    Unit('rover-nav2.service', 'navigation', 'navigation', 270.0,
         requires=(_CONTAINER,)),
    Unit('rover-recorder.service', 'recorder', 'the recorder', 30.0,
         requires=(_CONTAINER,)),
)


# ── What one tick knows ──────────────────────────────────────────────────
class UnitState(NamedTuple):
    """`systemctl show -p LoadState,ActiveState,SubState,Result,Job` of a unit."""
    load: str = 'loaded'
    active: str = 'active'
    sub: str = 'running'
    result: str = 'success'
    job: str = ''


class Snapshot(NamedTuple):
    """A line of health_feed.py and when it arrived (same clock as `now`)."""
    received: float
    line: Dict[str, Any]


def _num(value):
    # type: (Any) -> Optional[float]
    """A finite number, or None for anything else."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    number = float(value)
    if number != number or number in (float('inf'), float('-inf')):
        return None
    return number


def _flag(value):
    # type: (Any) -> Optional[bool]
    return value if isinstance(value, bool) else None


def _dict(value):
    # type: (Any) -> Dict[str, Any]
    return value if isinstance(value, dict) else {}


def unit_class(state):
    # type: (Optional[UnitState]) -> str
    """What the supervisor may do with a unit in this state:

    active    running; judged by its health
    failed    systemd gave up on it
    inactive  stopped and nothing queued for it
    busy      on its way (activating, deactivating, a job queued): left alone
    missing   not installed or masked: not the supervisor's business
    """
    if state is None or state.load != 'loaded':
        return 'missing'
    if state.job not in ('', '0'):
        return 'busy'
    if state.active in ('active', 'failed', 'inactive'):
        return state.active
    return 'busy'


class View(object):
    """One tick's inputs behind accessors that answer True, False or None.

    None means "not known": no fresh feed line, health too old, or the field
    is missing or has the wrong type. A rule never acts on None.
    """

    def __init__(self, now, snap, units):
        # type: (float, Optional[Snapshot], Optional[Dict[str, UnitState]]) -> None
        self.now = now
        self.units = units or {}
        self.feed_age = None    # type: Optional[float]
        line = {}               # type: Dict[str, Any]
        if snap is not None:
            self.feed_age = max(0.0, now - snap.received)
            line = _dict(snap.line)
        self.feed_fresh = self.feed_age is not None and self.feed_age <= FEED_FRESH_S
        # What the feed measures itself (health arrival, mode announce).
        self.line = line if self.feed_fresh else {}
        age = _num(self.line.get('health_age'))
        self.health_age = None if age is None else age + (self.feed_age or 0.0)
        self.health_fresh = self.health_age is not None and self.health_age <= HEALTH_STALE_S
        # What /monitor/health says: only while it keeps arriving.
        self.health = self.line if self.health_fresh else {}

    def unit(self, name):
        # type: (str) -> Optional[UnitState]
        return self.units.get(name)

    def unit_class(self, name):
        # type: (str) -> str
        return unit_class(self.units.get(name))

    @property
    def px4_connected(self):
        # type: () -> Optional[bool]
        return _flag(_dict(self.health.get('px4')).get('connected'))

    @property
    def _px4_status(self):
        # type: () -> Dict[str, Any]
        """PX4's own word (armed, nav_state), only while it is current.

        Without the link the monitor reports a default "not armed", and a
        newer monitor also says when its vehicle status went old while other
        PX4 data still arrives (status_valid). Neither is PX4's word.
        """
        px4 = _dict(self.health.get('px4'))
        if px4.get('connected') is not True or px4.get('status_valid') is False:
            return {}
        return px4

    @property
    def px4_armed(self):
        # type: () -> Optional[bool]
        return _flag(self._px4_status.get('armed'))

    @property
    def nav_state(self):
        # type: () -> Optional[float]
        return _num(self._px4_status.get('nav_state'))

    def cam(self, camera_id):
        # type: (str) -> Dict[str, Any]
        return _dict(_dict(self.health.get('cams')).get(camera_id))

    @property
    def nav2_available(self):
        # type: () -> Optional[bool]
        nav2 = _dict(self.health.get('nav2'))
        if nav2.get('stale') is not False:
            # The monitor's telemetry part did not report: says nothing about Nav2.
            return None
        return _flag(nav2.get('available'))

    @property
    def too_dark(self):
        # type: () -> bool
        codes = _dict(self.health.get('readiness')).get('codes')
        return isinstance(codes, list) and 'TOO_DARK' in codes

    @property
    def announce_age(self):
        # type: () -> Optional[float]
        age = _num(self.line.get('announce_age'))
        return None if age is None else age + (self.feed_age or 0.0)


# ── Symptoms and their opposites ─────────────────────────────────────────
# Each takes a View and answers True (yes), False (no) or None (not known).
# A row's `symptom` starts its clock; its `good` is what "good again" and
# "good for 10 minutes" mean. They are not each other's negation: a T265
# without a pose is neither.

def health_arrives(view):
    # type: (View) -> Optional[bool]
    if not view.feed_fresh:
        return None     # the feed itself is silent: says nothing about the monitor
    return view.health_fresh


def no_health_line(view):
    # type: (View) -> Optional[bool]
    arrives = health_arrives(view)
    return None if arrives is None else not arrives


def px4_connected(view):
    # type: (View) -> Optional[bool]
    return view.px4_connected


def px4_not_connected(view):
    # type: (View) -> Optional[bool]
    connected = view.px4_connected
    return None if connected is None else not connected


def mode_announced(view):
    # type: (View) -> Optional[bool]
    if view.px4_connected is not True:
        return None     # without PX4 the mode node has nothing to register with
    age = view.announce_age
    return age is not None and age <= ANNOUNCE_STALE_S


def no_mode_announced(view):
    # type: (View) -> Optional[bool]
    announced = mode_announced(view)
    if announced is None:
        return None
    if announced:
        return False
    # PX4 runs an external mode right now, so a mode node is alive and
    # answering PX4: then the feed's own subscription is the suspect, and a
    # restart of the mode node would only risk its External Mode slot.
    nav_state = view.nav_state
    if nav_state is not None and int(nav_state) in EXTERNAL_MODES:
        return False
    return True


def frames_arrive(view):
    # type: (View) -> Optional[bool]
    cam = view.cam(DEPTH_CAMERA_ID)
    connected, fps = _flag(cam.get('connected')), _num(cam.get('fps'))
    if connected is None or fps is None:
        return None
    # Exactly zero, never a rate: the monitor under-reads on the loaded Xavier
    # (7 fps shown while the driver publishes 30, measured 2026-11-22).
    return connected and fps != 0.0


def no_frames(view):
    # type: (View) -> Optional[bool]
    arrive = frames_arrive(view)
    return None if arrive is None else not arrive


def imu_arrives(view):
    # type: (View) -> Optional[bool]
    # The T265's frame rate is always 0 (fisheye stream off), so its IMU, not
    # its frames. The monitor's IMU flag says that /t265/imu messages arrived
    # in the last two seconds (it used to say only that the topic had a
    # publisher, which a driver that stopped sending kept true: 2026-12-17,
    # and 2026-12-18 on the Nano for 16 h). A T265 that sends nothing now
    # shows here, with or without light.
    return _flag(view.cam(TRACKING_CAMERA_ID).get('imu'))


def no_imu(view):
    # type: (View) -> Optional[bool]
    imu = imu_arrives(view)
    return None if imu is None else not imu


def _dark(view):
    # type: (View) -> Optional[bool]
    """TOO_DARK among the readiness codes; None when the codes are not a list."""
    codes = _dict(view.health.get('readiness')).get('codes')
    if not isinstance(codes, list):
        return None
    return 'TOO_DARK' in codes


def odom_delivered(view):
    # type: (View) -> Optional[bool]
    """The T265's odometry arrives (the monitor's flag for /t265/odom)."""
    return _flag(view.cam(TRACKING_CAMERA_ID).get('odom'))


def odom_arrives(view):
    # type: (View) -> Optional[bool]
    """Good for the odometry row: odometry arrives, or it is too dark for a
    pose, where this row has nothing to say."""
    odom = odom_delivered(view)
    if odom is None or odom:
        return odom
    return _dark(view)


def no_odom(view):
    # type: (View) -> Optional[bool]
    """The T265 runs and sends no odometry, in enough light.

    In the dark the T265 sends IMU data but no pose, and a restart does not
    help (the readiness strip tells the operator), so TOO_DARK is never this
    symptom. But "no pose" is not always the dark room: on 2026-12-17 the
    rover's T265 stopped sending odometry in normal room light while its IMU
    publisher stayed, SLAM and Nav2 stalled at their gates, and a restart of
    the camera group cured it. A T265 that stops sending altogether, IMU
    included, is the IMU row's (the monitor's IMU flag counts messages, not
    publishers); this row is for the odometry alone stopping. The row only
    counts once the T265 delivered odometry after its (re)start (Row.once):
    until then the pose may still be coming, and in the dark it only comes
    with the D435i's projector, which starts after the T265.
    """
    odom = odom_delivered(view)
    if odom is None:
        return None
    if odom:
        return False
    dark = _dark(view)
    return None if dark is None else not dark


def map_transform_fresh(view):
    # type: (View) -> Optional[bool]
    valid = _flag(view.health.get('tf_valid'))   # newer monitors say it outright
    if valid is False:
        return False
    age = _num(view.health.get('tf_age_ms'))
    if age is None:
        return valid    # True without an age is still "fresh"; else not known
    if valid is None and age == TF_NOT_AVAILABLE_MS:
        return False
    return age <= TF_STALE_MS


def slam_inputs_good(view):
    # type: (View) -> bool
    """Colour and depth images, a pose from the T265, and light."""
    return (frames_arrive(view) is True
            and _num(view.cam(DEPTH_CAMERA_ID).get('depth_fps')) != 0.0
            and _flag(view.cam(TRACKING_CAMERA_ID).get('odom')) is True
            and not view.too_dark)


def no_map_transform(view):
    # type: (View) -> Optional[bool]
    fresh = map_transform_fresh(view)
    if fresh is None:
        return None
    # Without images, without a pose or in the dark a new SLAM start gains nothing.
    return (not fresh) and slam_inputs_good(view)


def nav2_available(view):
    # type: (View) -> Optional[bool]
    return view.nav2_available


def nav2_not_available(view):
    # type: (View) -> Optional[bool]
    available = view.nav2_available
    if available is None:
        return None
    slam_good = (view.unit_class('rover-slam.service') == 'active'
                 and map_transform_fresh(view) is True)
    return (not available) and slam_good


# ── The ladder ───────────────────────────────────────────────────────────
class Row(NamedTuple):
    """A part that runs without delivering. The action is a restart of the
    part's unit (see UNITS for which unit, and for the T265's stop / pause /
    start); `limit` is actions per hour on the part, of any row.

    A part may have several rows; the first one due acts. The part is good
    when the `good` of every row is True.

    `once`: when set, the symptom is only counted after `once` was True while
    the unit was active, since the unit last became active, since the
    supervisor's last action on the part (or a part that affects it), since
    the supervisor started, and since the last gap between two decisions.
    For a symptom that is normal while the part is still starting.
    """
    part: str
    what: str
    symptom: Callable[[View], Optional[bool]]
    good: Callable[[View], Optional[bool]]
    for_s: float
    limit: int
    once: Optional[Callable[[View], Optional[bool]]] = None


LADDER = (
    Row('monitor', 'no health line', no_health_line, health_arrives, 30.0, 3),
    Row('px4_link', 'flight controller not connected', px4_not_connected, px4_connected, 30.0, 3),
    Row('drive_mode', 'no mode announced, PX4 connected', no_mode_announced, mode_announced, 60.0, 2),
    Row('depth_camera', 'no frames', no_frames, frames_arrive, 45.0, 2),
    Row('tracking_camera', 'no IMU data', no_imu, imu_arrives, 45.0, 2),
    Row('tracking_camera', 'no odometry, not too dark', no_odom, odom_arrives, 45.0, 2,
        once=odom_delivered),
    Row('slam', 'no fresh map to odom transform, inputs good',
        no_map_transform, map_transform_fresh, 90.0, 2),
    Row('navigation', 'Nav2 not available, SLAM good', nav2_not_available, nav2_available, 180.0, 2),
)


class UnitRow(NamedTuple):
    """A unit of the target that does not run, whatever part it is.

    failed    systemd gave up (start limit): reset-failed, then start
    inactive  stopped with nothing queued: start. A unit a developer stopped
              by hand looks the same, which is what the pause file is for.
    """
    state: str
    for_s: float
    limit: int


UNIT_ROWS = (
    UnitRow('failed', 10.0, 3),
    UnitRow('inactive', 30.0, 3),
)


# ── What comes out ───────────────────────────────────────────────────────
class Step(NamedTuple):
    """kind 'systemctl': run it with `args`, give it `seconds` at most.
    kind 'wait': do nothing for `seconds`.
    kind 'feed': start the health feed again."""
    kind: str
    args: Tuple[str, ...] = ()
    seconds: float = 0.0

    def text(self):
        # type: () -> str
        if self.kind == 'systemctl':
            return 'systemctl ' + ' '.join(self.args)
        if self.kind == 'wait':
            return 'wait %.0f s' % self.seconds
        return 'restart the health feed'


class Action(NamedTuple):
    part: str
    unit: str
    text: str                  # for the operator: "restarting the depth camera (try 1 of 2)"
    why: str                   # for the developer
    steps: Tuple[Step, ...]
    settle_s: float
    affects: Tuple[str, ...]


class State(NamedTuple):
    """The supervisor's state as the state file shows it."""
    state: str = 'watching'    # watching | acting | gave_up | paused | dry-run
    acting_on: str = ''
    action: str = ''
    gave_up: Tuple[str, ...] = ()
    waiting: Tuple[str, ...] = ()
    # Why nothing is done: armed | was_armed | target_inactive | units_unknown.
    # supervisor.py also holds the next step of an action that is already
    # running (the T265's start after its pause) while this is set or paused.
    hold: str = ''


class Decision(NamedTuple):
    action: Optional[Action]
    intent: Optional[Action]
    logs: List[str]
    state: State


def render_state(state, updated, mode):
    # type: (State, int, str) -> str
    """The text of /dev/shm/rover_units/supervisor.state (design.md D4).

    Always the same keys in the same order; an empty value means "none".
    `updated` is wall-clock seconds: rover_monitor takes a file older than
    15 s for "no supervisor". `hold` is an addition to D4.
    """
    lines = [
        'updated=%d' % updated,
        'mode=%s' % mode,
        'state=%s' % state.state,
        'acting_on=%s' % state.acting_on,
        'action=%s' % state.action,
        'gave_up=%s' % ','.join(state.gave_up),
        'waiting=%s' % ','.join(state.waiting),
        'hold=%s' % state.hold,
    ]
    return '\n'.join(lines) + '\n'


# ── Restarts asked for from the page ─────────────────────────────────────
# rover_monitor writes /dev/shm/rover_units/restart.request when the operator
# presses a button of the Control Center's Restart card (design.md D8):
#
#     id=<cmd_id>
#     scope=<one key of RESTART_SCOPES>
#     requested=<epoch s>
#
# Nothing from the file reaches a command line except through this table.
REQUEST_MAX_AGE_S = 60.0     # older, or further in the future: not carried out
REQUEST_ID_MAX_BYTES = 128

# scope -> part: the action the supervisor itself takes on that part.
#   tracking_camera  both cameras, mapping and navigation: the T265 group's
#                    stop / 20 s pause / start (rover-d435i and rover-slam are
#                    PartOf= rover-t265, rover-nav2 PartOf= rover-slam)
#   slam             mapping and navigation: a restart of rover-slam, rover-nav2
#                    follows through PartOf=
#   navigation       navigation only: a restart of rover-nav2
# Each with a `reset-failed` of the units it starts right before the start
# (Policy._request_steps): an operator's restart is not refused by systemd's
# start rate limit.
# No PX4 unit is PartOf=, Requires= or BindsTo= any of these, so none of them
# touches the link to the flight controller or the drive mode. The container,
# the health monitor and the PX4 units are never restarted from the page.
RESTART_SCOPES = OrderedDict([
    ('tracking_camera', 'tracking_camera'),
    ('slam', 'slam'),
    ('navigation', 'navigation'),
])

_REQUEST_KEYS = ('id', 'scope', 'requested')


class RestartRequest(NamedTuple):
    """restart.request as parse_restart_request() understood it."""
    id: str = ''
    scope: str = ''
    age: Optional[float] = None     # seconds since `requested`
    error: str = ''                 # why it is not carried out; empty when it may be


def _clean(text, limit):
    # type: (Any, int) -> str
    """One line of printable text, at most `limit` bytes, for the journal."""
    out = ' '.join(''.join(c if c.isprintable() else ' ' for c in str(text)).split())
    while len(out.encode('utf-8')) > limit:
        out = out[:-1]
    return out


def parse_restart_request(text, wall):
    # type: (str, float) -> RestartRequest
    """Strict: exactly the three keys, each once, every other line empty; a
    scope of the table; a time. `wall` is the epoch now."""
    fields = {}     # type: Dict[str, str]
    for line in text.splitlines():
        line = line.strip()
        if not line:
            continue
        key, sep, value = line.partition('=')
        key = key.strip()
        if not sep:
            return RestartRequest(error='a line without "="')
        if key not in _REQUEST_KEYS:
            return RestartRequest(_clean(fields.get('id', ''), REQUEST_ID_MAX_BYTES),
                                  error='unknown key "%s"' % _clean(key, 32))
        if key in fields:
            return RestartRequest(error='"%s" twice' % key)
        fields[key] = value.strip()
    rid = _clean(fields.get('id', ''), REQUEST_ID_MAX_BYTES)
    missing = [k for k in _REQUEST_KEYS if not fields.get(k)]
    if missing:
        return RestartRequest(rid, error='no %s' % ', no '.join(missing))
    scope = fields['scope']
    if scope not in RESTART_SCOPES:
        return RestartRequest(rid, error='unknown scope "%s"' % _clean(scope, 32))
    try:
        when = float(fields['requested'])
    except ValueError:
        when = float('nan')
    if when != when or when in (float('inf'), float('-inf')) or when < 0:
        return RestartRequest(rid, scope, error='requested=%s is not a time'
                              % _clean(fields['requested'], 32))
    return RestartRequest(rid, scope, wall - when)


# ── The engine ───────────────────────────────────────────────────────────
class _Sym(NamedTuple):
    key: str          # 'failed' | 'inactive' | 'health' (a part's first row) | 'health:<n>'
    active: bool
    what: str
    for_s: float
    limit: int


def _is_health(key):
    # type: (str) -> bool
    return key == 'health' or key.startswith('health:')


def _row_keys(ladder):
    # type: (Any) -> Dict[str, Tuple[Tuple[str, Row], ...]]
    """part -> ((key, row), ...) in the ladder's order: the first row of a
    part is 'health', the next 'health:1' and so on."""
    rows = OrderedDict()    # type: OrderedDict[str, List[Tuple[str, Row]]]
    for row in ladder:
        mine = rows.setdefault(row.part, [])
        mine.append(('health' if not mine else 'health:%d' % len(mine), row))
    return dict((part, tuple(keyed)) for part, keyed in rows.items())


class _Obs(object):
    """What one tick says about one part."""
    __slots__ = ('spec', 'cls', 'good', 'syms')

    def __init__(self, spec, cls, good, syms):
        # type: (Unit, str, Optional[bool], List[_Sym]) -> None
        self.spec = spec
        self.cls = cls
        self.good = good
        self.syms = syms


_SITUATIONS = {
    'paused': 'paused by the pause file: not acting, not counting symptoms',
    'armed': 'armed: not acting, not counting symptoms',
    'was_armed': ('the rover was armed when the flight controller was last heard and '
                  'cannot be heard now: doing nothing until it reports disarmed'),
    'target_inactive': '%s is not active: not acting' % TARGET,
    'units_unknown': 'cannot read the unit states: not acting',
    '': 'watching (symptoms are counted from now)',
}


class Policy(object):
    def __init__(self, mode='active', history=None, units=UNITS, ladder=LADDER,
                 unit_rows=UNIT_ROWS):
        # type: (str, Optional[Dict[str, Any]], Any, Any, Any) -> None
        if mode not in ('active', 'dry-run'):
            raise ValueError("mode must be 'active' or 'dry-run', not %r" % (mode,))
        self.mode = mode
        self._specs = OrderedDict((u.name, u) for u in units)
        self._by_part = dict((u.part, u) for u in units)
        self._rows = _row_keys(ladder)
        self._unit_rows = tuple(unit_rows)
        # No settle time ends later than this after now; a stored one that
        # does is not believed (see _expire).
        self._max_hold = max([u.settle_s for u in units] + [60.0]) + 60.0

        # History that outlives a supervisor restart (see history()).
        self.attempts = {}      # type: Dict[str, List[float]]
        self.gave_up = {}       # type: Dict[str, float]
        self.hold_until = {}    # type: Dict[str, float]
        self.armed = None       # type: Optional[bool]
        self.dirty = False

        self._since = {}        # type: Dict[Tuple[str, str], float]
        self._noted = {}        # type: Dict[Tuple[str, str], str]  key -> what
        # (part, key) of rows with `once` whose condition held (see Row).
        self._once = set()      # type: set
        self._blocked = set()   # type: set
        self._good_since = {}   # type: Dict[str, float]
        self._current = None    # type: Optional[Action]
        self._last = None       # type: Optional[Dict[str, Any]]
        self._situation = None  # type: Optional[str]
        self._last_tick = None  # type: Optional[float]
        self._next_summary = None   # type: Optional[float]
        # What the last decide() saw, for request() in the same tick.
        self._last_obs = OrderedDict()  # type: OrderedDict[str, _Obs]
        self._last_hold = ''
        if history:
            self._load(history)

    # ── history ──────────────────────────────────────────────────────────
    def history(self):
        # type: () -> Dict[str, Any]
        """What must survive a restart of the supervisor itself, so that a
        supervisor that crashes cannot spend the limits twice. Times are on
        the caller's clock; supervisor.py stores the boot id next to them."""
        return {
            'attempts': dict((p, list(ts)) for p, ts in self.attempts.items() if ts),
            'gave_up': dict(self.gave_up),
            'hold_until': dict(self.hold_until),
            'armed': self.armed,
        }

    def _load(self, history):
        # type: (Dict[str, Any]) -> None
        for part, times in _dict(history.get('attempts')).items():
            if isinstance(part, str) and isinstance(times, list):
                good = [t for t in (_num(x) for x in times) if t is not None]
                if good:
                    self.attempts[part] = sorted(good)
        for name in ('gave_up', 'hold_until'):
            target = getattr(self, name)
            for part, when in _dict(history.get(name)).items():
                if isinstance(part, str) and _num(when) is not None:
                    target[part] = float(when)
        self.armed = _flag(history.get('armed'))

    def _expire(self, now):
        # type: (float) -> None
        for part in list(self.attempts):
            # An attempt "in the future" is from another clock: do not trust it.
            kept = [t for t in self.attempts[part] if now - WINDOW_S < t <= now + 1.0]
            if len(kept) != len(self.attempts[part]):
                self.dirty = True
                if kept:
                    self.attempts[part] = kept
                else:
                    del self.attempts[part]
        for part in list(self.hold_until):
            # Ended, or further ahead than any settle time: from another clock.
            if not now < self.hold_until[part] <= now + self._max_hold:
                del self.hold_until[part]
                self.dirty = True

    # ── one tick ─────────────────────────────────────────────────────────
    def decide(self, now, snap, units, target_active=True, busy=False, paused=False):
        # type: (float, Optional[Snapshot], Optional[Dict[str, UnitState]], bool, bool, bool) -> Decision
        """`units` holds the units of the target, None when they cannot be
        read. `busy`: the last action is still being carried out."""
        logs = []   # type: List[str]
        self._expire(now)
        if self._last_tick is not None and now - self._last_tick > MAX_TICK_GAP_S:
            logs.append('no decision for %.0f s: symptoms are counted from now'
                        % (now - self._last_tick))
            self._forget()
        self._last_tick = now

        view = View(now, snap, units)
        hold = self._hold(view, units, target_active)
        situation = 'paused' if paused else hold
        if situation != self._situation:
            if self._situation is not None or situation:
                logs.append(_SITUATIONS[situation])
            self._situation = situation
            self._forget_symptoms()
        counting = not situation

        obs = self._observe(view)
        self._last_obs, self._last_hold = obs, hold
        self._track_good(now, obs, logs)
        intent = None   # type: Optional[Action]
        if counting:
            self._track_symptoms(now, view, obs, logs)
            if not busy and self._current is None:
                intent = self._pick(now, view, obs, logs)
        if self._next_summary is None:
            self._next_summary = now + FIRST_SUMMARY_S
        elif now >= self._next_summary:
            self._next_summary = now + SUMMARY_PERIOD_S
            logs.append(self._summary(view, obs, situation))
        state = self._state(now, obs, paused, hold, busy)
        return Decision(intent if self.mode == 'active' else None, intent, logs, state)

    def action_done(self, now, ok=True, detail=''):
        # type: (float, bool, str) -> List[str]
        """The last step of the action has run (or, in dry-run, would have).
        From here the part and all it affects are left alone for the settle
        time. A failed step changes nothing in that: the try is used."""
        action = self._current
        if action is None:
            return []
        self._current = None
        until = now + action.settle_s
        held = (action.part,) + tuple(action.affects)
        for part in held:
            self.hold_until[part] = max(self.hold_until.get(part, 0.0), until)
        self.dirty = True
        if self._last is not None:
            self._last['ended'] = now
        lead = '%s: ' % action.part
        if self.mode != 'active':
            lead = 'DRY-RUN ' + lead + 'would be '
        result = 'done' if ok else 'FAILED (%s)' % (detail or 'see above')
        return ['%s%s; leaving %s alone for %.0f s'
                % (lead, result, ', '.join(held), action.settle_s)]

    def request(self, now, req, busy=False, paused=False):
        # type: (float, RestartRequest, bool, bool) -> Decision
        """A restart the operator asked for. Call it right after decide() of
        the same tick, with the same `busy` and `paused`. Refused, never kept
        for later, unless everything is quiet: active mode, no pause, nothing
        that holds actions, no action running. Taken, it is an action like any
        other (its steps hold while armed, action_done() applies the settle
        time) but uses none of the part's tries and leaves `gave_up` alone.
        It may run during another part's settle time."""
        logs = []   # type: List[str]
        name = 'restart request %s (scope %s)' % (req.id or '(no id)', req.scope or '-')
        why = self._refusal(now, req, busy, paused)
        action = None   # type: Optional[Action]
        if not why:
            action, why = self._request_action(req)
        if action is None:
            logs.append('%s refused: %s' % (name, why))
        else:
            self._take(action)
            logs.append('%s taken -> %s: %s' % (name, action.text,
                                                '; '.join(s.text() for s in action.steps)))
        state = self._state(now, self._last_obs, paused, self._last_hold,
                            busy or action is not None)
        return Decision(action, action, logs, state)

    def _refusal(self, now, req, busy, paused):
        # type: (float, RestartRequest, bool, bool) -> str
        if req.error:
            return req.error
        if req.age is None or abs(req.age) > REQUEST_MAX_AGE_S:
            return ('written %s s ago, more than %.0f s (a clock jump or a late start)'
                    % ('?' if req.age is None else '%.0f' % req.age, REQUEST_MAX_AGE_S))
        if self.mode != 'active':
            return 'the supervisor runs in mode %s and restarts nothing' % self.mode
        if self._last_tick != now:
            return 'no decision in this tick'
        if paused:
            return 'paused by the pause file'
        if self._last_hold:
            return _SITUATIONS[self._last_hold]
        if busy or self._current is not None:
            return 'an action is running (%s)' % (
                self._current.text if self._current is not None else 'its last step')
        return ''

    def _request_action(self, req):
        # type: (RestartRequest) -> Tuple[Optional[Action], str]
        obs = self._last_obs
        part = RESTART_SCOPES[req.scope]
        text = 'restarting %s (asked from the page)'
        why = 'operator request %s, scope %s' % (req.id or '(no id)', req.scope)
        o = obs.get(part)
        if o is None:
            return None, 'its unit (%s) is not installed here' % self._by_part[part].name
        steps = self._request_steps(o, obs)
        return Action(part, o.spec.name, text % o.spec.label, why, steps, o.spec.settle_s,
                      o.spec.affects), ''

    @staticmethod
    def _request_steps(o, obs):
        # type: (_Obs, 'OrderedDict[str, _Obs]') -> Tuple[Step, ...]
        """The supervisor's own action on the part (the T265's stop / pause /
        start for its group, else a restart; a unit that failed gets a start
        instead), with a `reset-failed` of every unit it starts right before
        the start. reset-failed also sets systemd's start rate limit counter
        to zero, failed or not (systemctl(1)). On the rover on 2026-12-17 a
        page restart of navigation stopped Nav2 and systemd refused the start
        ("Start request repeated too quickly", start-limit-hit: four starts
        within its hour were used), and Nav2 stayed down. The operator asked
        for this start; the limit is for the automatic loops, whose actions
        keep it. The units of `affects` start with the part (PartOf=) for
        every scope of RESTART_SCOPES."""
        unit = o.spec.name
        started = (unit,) + tuple(obs[p].spec.name for p in o.spec.affects if p in obs)
        reset = Step('systemctl', ('reset-failed',) + started, QUICK_STEP_S)
        if o.spec.pause_s > 0:
            return (Step('systemctl', ('stop',) + started, BLOCKING_STEP_S),
                    Step('wait', (), o.spec.pause_s),
                    reset,
                    Step('systemctl', ('start', '--no-block') + started, QUICK_STEP_S))
        verb = 'start' if o.cls == 'failed' else 'restart'
        return (reset, Step('systemctl', (verb, '--no-block', unit), QUICK_STEP_S))

    def _take(self, action):
        # type: (Action) -> None
        """As _begin(), without counting a try."""
        self._current = action
        self._last = {'part': action.part, 'text': action.text, 'ended': None,
                      'good_logged': False}
        self._restart_clocks((action.part,) + tuple(action.affects))

    def _restart_clocks(self, touched):
        # type: (Tuple[str, ...]) -> None
        """What was seen before an action says nothing about the parts after
        it: their symptom clocks start again, and a row with `once` waits for
        its condition again."""
        for key in list(self._since):
            if key[0] in touched:
                del self._since[key]
                self._noted.pop(key, None)
                self._blocked.discard(key)
        self._once = set(k for k in self._once if k[0] not in touched)

    # ── inputs ───────────────────────────────────────────────────────────
    def _hold(self, view, units, target_active):
        # type: (View, Optional[Dict[str, UnitState]], bool) -> str
        armed = view.px4_armed      # None unless PX4 itself says so right now
        if armed is not None:
            if self.armed != armed:
                self.armed = armed
                self.dirty = True
            if armed:
                return 'armed'
        elif self.armed:
            return 'was_armed'
        if units is None:
            return 'units_unknown'
        if not target_active:
            return 'target_inactive'
        return ''

    def _spec(self, name):
        # type: (str) -> Unit
        spec = self._specs.get(name)
        if spec is None:
            # A unit of the target this table does not know: the unit rows
            # still apply to it.
            short = name[:-len('.service')] if name.endswith('.service') else name
            if short.startswith('rover-'):
                short = short[len('rover-'):]
            # rover_monitor accepts only [a-z0-9_], at most 32, as a part id.
            # (ord(c) < 128, not c.isascii(): that is Python 3.7.)
            part = ''.join(c if ord(c) < 128 and (c.islower() or c.isdigit()) else '_'
                           for c in short.lower())[:32]
            spec = Unit(name, part or 'unit', short, 60.0)
        return spec

    def _observe(self, view):
        # type: (View) -> 'OrderedDict[str, _Obs]'
        names = [n for n in self._specs if n in view.units]
        names += sorted(n for n in view.units if n not in self._specs
                        and n != SELF_UNIT and n not in UNSUPERVISED)
        obs = OrderedDict()     # type: OrderedDict[str, _Obs]
        for name in names:
            cls = view.unit_class(name)
            if cls == 'missing':
                continue
            spec = self._spec(name)
            rows = self._rows.get(spec.part, ())
            syms = [_Sym(ur.state, cls == ur.state, 'unit %s' % ur.state, ur.for_s, ur.limit)
                    for ur in self._unit_rows]
            if cls != 'active':
                good = False    # type: Optional[bool]
                for key, _ in rows:
                    self._once.discard((spec.part, key))
            elif not rows:
                good = True
            else:
                goods = []
                for key, row in rows:
                    goods.append(row.good(view))
                    if row.once is not None and row.once(view) is True:
                        self._once.add((spec.part, key))
                    counts = row.once is None or (spec.part, key) in self._once
                    syms.append(_Sym(key, counts and row.symptom(view) is True, row.what,
                                     row.for_s, row.limit))
                good = (False if any(g is False for g in goods) else
                        None if any(g is None for g in goods) else True)
            obs[spec.part] = _Obs(spec, cls, good, syms)
        return obs

    # ── bookkeeping ──────────────────────────────────────────────────────
    def _forget_symptoms(self):
        # type: () -> None
        self._since.clear()
        self._noted.clear()
        self._blocked.clear()

    def _forget(self):
        # type: () -> None
        self._forget_symptoms()
        self._good_since.clear()
        # A gap may hide a restart of the unit.
        self._once.clear()

    def _track_good(self, now, obs, logs):
        # type: (float, 'OrderedDict[str, _Obs]', List[str]) -> None
        for part, o in obs.items():
            if o.good is True:
                self._good_since.setdefault(part, now)
            else:
                self._good_since.pop(part, None)
        for part in list(self.gave_up):
            since = self._good_since.get(part)
            if since is not None and now - since >= GOOD_RESET_S:
                del self.gave_up[part]
                self.dirty = True
                logs.append('%s: good for %.0f min, watching it again'
                            % (part, GOOD_RESET_S / 60.0))
        last = self._last
        if (last is not None and last['ended'] is not None and not last['good_logged']
                and self.mode == 'active' and part_good(obs, last['part'])):
            last['good_logged'] = True
            logs.append('%s: good again %.0f s after the action'
                        % (last['part'], now - last['ended']))

    def _track_symptoms(self, now, view, obs, logs):
        # type: (float, View, 'OrderedDict[str, _Obs]', List[str]) -> None
        seen = set()
        for part, o in obs.items():
            for sym in o.syms:
                key = (part, sym.key)
                if not sym.active:
                    continue
                seen.add(key)
                since = self._since.setdefault(key, now)
                if key not in self._noted and now - since >= min(NOTE_AFTER_S, sym.for_s):
                    self._noted[key] = sym.what
                    logs.append('%s: %s; acting when it has lasted %.0f s'
                                % (part, self._describe(view, o, sym), sym.for_s))
        for key in list(self._since):
            if key not in seen:
                since = self._since.pop(key)
                self._blocked.discard(key)
                if key in self._noted:
                    what = self._noted.pop(key)
                    logs.append('%s: "%s" ended after %.0f s' % (key[0], what, now - since))

    @staticmethod
    def _describe(view, o, sym):
        # type: (View, _Obs, _Sym) -> str
        state = view.unit(o.spec.name)
        if _is_health(sym.key):
            return '%s (%s is active)' % (sym.what, o.spec.name)
        return '%s is %s (%s, result %s)' % (
            o.spec.name, sym.key, state.sub if state else '?', state.result if state else '?')

    def _used(self, part):
        # type: (str) -> int
        return len(self.attempts.get(part, ()))

    # ── choosing ─────────────────────────────────────────────────────────
    def _pick(self, now, view, obs, logs):
        # type: (float, View, 'OrderedDict[str, _Obs]', List[str]) -> Optional[Action]
        for part, o in obs.items():
            for sym in o.syms:
                key = (part, sym.key)
                since = self._since.get(key)
                if since is None or now - since < sym.for_s:
                    continue
                # Due. From here on only reasons to leave this part alone.
                if self.hold_until.get(part, 0.0) > now or part in self.gave_up:
                    break
                missing = [r for r in o.spec.requires
                           if view.unit_class(r) not in ('active', 'missing')]
                if missing:
                    if key not in self._blocked:
                        self._blocked.add(key)
                        logs.append('%s: %s, but %s is not active: waiting for that first'
                                    % (part, self._describe(view, o, sym), ', '.join(missing)))
                    break
                lasted = now - since
                if self._used(part) >= sym.limit:
                    self.gave_up[part] = now
                    self.dirty = True
                    logs.append(
                        '%s: %s for %.0f s, and %d of %d tries in the last hour are used: '
                        'gave up (until it has been good for %.0f min, or the next boot)'
                        % (part, self._describe(view, o, sym), lasted, self._used(part),
                           sym.limit, GOOD_RESET_S / 60.0))
                    break
                return self._begin(now, view, obs, o, sym, lasted, logs)
        return None

    def _steps(self, o, sym, obs):
        # type: (_Obs, _Sym, 'OrderedDict[str, _Obs]') -> Tuple[Step, ...]
        unit = o.spec.name
        steps = []      # type: List[Step]
        if sym.key == 'failed':
            steps.append(Step('systemctl', ('reset-failed', unit), QUICK_STEP_S))
        if o.spec.pause_s > 0:
            # PartOf= carries a stop to everything that hangs on this unit,
            # but not a start: both steps name them all, so that what was
            # stopped is what is started, whatever state it was in.
            group = (unit,) + tuple(obs[p].spec.name for p in o.spec.affects if p in obs)
            steps.append(Step('systemctl', ('stop',) + group, BLOCKING_STEP_S))
            steps.append(Step('wait', (), o.spec.pause_s))
            steps.append(Step('systemctl', ('start', '--no-block') + group, QUICK_STEP_S))
        elif _is_health(sym.key):
            steps.append(Step('systemctl', ('restart', '--no-block', unit), QUICK_STEP_S))
        else:
            steps.append(Step('systemctl', ('start', '--no-block', unit), QUICK_STEP_S))
        if o.spec.part == 'monitor':
            # Should the feed have gone deaf rather than the monitor silent,
            # this cures it too.
            steps.append(Step('feed'))
        return tuple(steps)

    def _begin(self, now, view, obs, o, sym, lasted, logs):
        # type: (float, View, 'OrderedDict[str, _Obs]', _Obs, _Sym, float, List[str]) -> Action
        part = o.spec.part
        number = self._used(part) + 1
        verb = 'restarting %s' if _is_health(sym.key) else 'starting %s again'
        text = (verb % o.spec.label) + ' (try %d of %d)' % (number, sym.limit)
        steps = self._steps(o, sym, obs)
        why = '%s for %.0f s' % (self._describe(view, o, sym), lasted)
        action = Action(part, o.spec.name, text, why, steps, o.spec.settle_s, o.spec.affects)
        self.attempts.setdefault(part, []).append(now)
        self.dirty = True
        self._current = action
        self._last = {'part': part, 'text': text, 'ended': None, 'good_logged': False}
        self._restart_clocks((part,) + tuple(o.spec.affects))
        lead = '' if self.mode == 'active' else 'DRY-RUN '
        arrow = '->' if self.mode == 'active' else '-> would be'
        logs.append('%s%s: %s %s %s: %s' % (lead, part, why, arrow, text,
                                              '; '.join(s.text() for s in steps)))
        if self.mode != 'active':
            logs.extend(self.action_done(now))
        return action

    # ── reporting ────────────────────────────────────────────────────────
    def _state(self, now, obs, paused, hold, busy):
        # type: (float, 'OrderedDict[str, _Obs]', bool, str, bool) -> State
        gave_up = tuple(p for p in self._ordered_parts(obs) if p in self.gave_up)
        if paused:
            return State('paused', gave_up=gave_up, hold=hold)
        if self.mode != 'active':
            # Nothing is being done, so nothing for the readiness verdict.
            return State('dry-run', hold=hold)
        acting_on, text = '', ''
        last = self._last
        if last is not None:
            showing = busy or self._current is not None or last['ended'] is None
            if not showing:
                settling = now < self.hold_until.get(last['part'], 0.0)
                showing = (now - last['ended'] < SHOW_ACTION_S
                           or (settling and not part_good(obs, last['part'])))
            if showing:
                acting_on, text = last['part'], last['text']
        waiting = []
        for part, o in obs.items():
            if part == acting_on or part in self.gave_up or o.good is True:
                continue
            held = self.hold_until.get(part, 0.0) > now
            stuck = (o.cls in ('failed', 'inactive')
                     and any(self._class_of(obs, r) not in ('active', 'missing')
                             for r in o.spec.requires))
            if held or stuck:
                waiting.append(part)
        name = 'acting' if acting_on else ('gave_up' if gave_up else 'watching')
        return State(name, acting_on, text, gave_up, tuple(waiting), hold)

    def _class_of(self, obs, unit_name):
        # type: ('OrderedDict[str, _Obs]', str) -> str
        for o in obs.values():
            if o.spec.name == unit_name:
                return o.cls
        return 'missing'

    def _ordered_parts(self, obs):
        # type: ('OrderedDict[str, _Obs]') -> List[str]
        parts = list(obs)
        parts += sorted(p for p in self.gave_up if p not in obs)
        return parts

    def _summary(self, view, obs, situation):
        # type: (View, 'OrderedDict[str, _Obs]', str) -> str
        good, rest = [], []
        for part, o in obs.items():
            if o.good is True:
                good.append(part)
            elif part in self.gave_up:
                rest.append('%s (gave up)' % part)
            elif o.cls != 'active':
                state = view.unit(o.spec.name)
                rest.append('%s (%s %s)' % (part, o.spec.name,
                                            state.active if state else o.cls))
            elif o.good is None:
                rest.append('%s (not known)' % part)
            else:
                rest.append('%s (not good)' % part)
        health = 'health %.1f s old' % view.health_age if view.health_age is not None else (
            'no health yet' if view.feed_fresh else 'no feed')
        return 'status: %s, %s; good: %s; not good: %s' % (
            situation or 'watching', health, ' '.join(good) or '-', ', '.join(rest) or '-')


def part_good(obs, part):
    # type: ('OrderedDict[str, _Obs]', str) -> bool
    o = obs.get(part)
    return o is not None and o.good is True
