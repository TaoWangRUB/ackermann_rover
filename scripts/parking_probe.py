#!/usr/bin/env python3
"""Recorder, reverse probe and evaluation of bay parking in the simulator (openspec change
add-bay-parking, tasks 1.3 (a), 6.4 and 7.1). Started by parking_probe.sh, which gives it a simulator
session's environment; see there for the commands.

  record  OUT             only subscribes: writes what the runner's samples.csv does not hold as JSON
                          lines (below) until SIGINT / SIGTERM.
  reverse OUT             drives the simulated rover with /cmd_vel: reverse at 0.30 m/s, then a yaw
                          rate step to a 0.45 m radius for a quarter turn, then stop; records too.
  report  OUT             tables and VERDICT lines from a recording (no ROS). Exit code 0 every
                          verdict PASS, 1 a FAIL, 3 none FAIL but something not measured. PASS
                          needs the data for it: log lines up to the end of the drive, for every
                          part the plan's line of the tree, poses and odometry over the part.

One JSON object per line, k = kind, t = Gazebo's time (s). Speeds m/s forward positive, yaw rates
rad/s to the left positive, poses in the course frame:
  truth x y yaw roll pitch   Gazebo's pose of base_link
  odom v w                   the odometry the controller server reads (ODOM_TOPIC)
  nav, smooth, cmd v w       /cmd_vel_nav, /cmd_vel_smoothed, /cmd_vel
  sp_v v, sp_w w             PX4's rover speed and rate setpoints (/fmu/in/rover_*_setpoint)
  px4 v w                    PX4's own speed and yaw rate (/fmu/out/vehicle_odometry)
  steer a                    mean angle of the front wheels (/joint_states)
  look x y                   Regulated Pure Pursuit's look-ahead point in base_link (ParkPath only)
  plan poses                 the path of /lane_plan (into or out of the bay, or the lanes)
  mon action polygon         /collision_monitor_state, when it changes
  log text                   the lines of the parking nodes and "collision ahead" from /rosout
  costmap lethal unknown     at each "collision ahead": the local costmap within 0.6 m of the rover
                             (cell centres; unknown: how many), and pose, where the stack believes it is
  mark text                  the reverse probe's steps
"""
import argparse
import bisect
import json
import math
import os
import re
import signal
import sys
import threading
import time

RADIUS_M = 0.45          # the parking path's arcs (BayPathParams radius_m)
SPEED = 0.30             # ParkPath desired_linear_vel
# What tells the two states apart, from artifacts/ai/open-tasks-sim/wp2 (eight runs with Regulated
# Pure Pursuit as it is; the desk model for the yaw rate at the measured speed): halfway between.
# Not limits of a scenario; those stay with run_scenario.sh.
ARC_CURVATURE_MAX = 2.45     # 1/m: 2.7 measured before, 2.22 is the path's
ARC_OFFSET_MAX = 0.013       # m towards the inside: 0.019 .. 0.024 before, 0.007 expected
END_HEADING_MAX_DEG = 7.0    # 12.7 .. 17.0 before, about 1 expected
YAW_RATE_BAND = 0.10         # sent / (curvature * measured speed): 1 with ParkPathController; before,
#                              1.54 to 1.64 in the median on the arc of five recorded runs
# Nav2's odom is remapped to this one in nav2_bringup.launch.py; nothing publishes /odom, the name
# in Nav2's parameter files.
ODOM_TOPIC = '/t265/odom_base'
CMD_DELAY_S = 0.06       # from a look-ahead point to its yaw rate on /cmd_vel (smoother, monitor); the
#                          ratio judged moves by about 0.01 between 0 and 0.12 s
REVERSE_RADIUS_SLACK_M = 0.0225   # the least clearance of the eight ways out (exit_cause_output.txt, R2)

# The rover's outline from base_link (nav2_params.yaml footprint; the self-test compares them).
OUTLINE_FRONT_M, OUTLINE_REAR_M = 0.237, 0.066
# A topic covers a part when its samples span this share of it and no gap is longer than this.
COVERED_SHARE, COVERED_GAP_S = 0.80, 0.5
# The line the tree logs in the same tick as it publishes the plan into a bay or out of one.
PLAN_LINE = re.compile(r'(BayParkingPath: bay \S+|BayExit:) from \((-?[\d.]+), (-?[\d.]+), ')

KEEP_LOG = re.compile(r'collision ahead|BayGoal|BayExit|BayParkingPath|ParkedInBay|OncomingLaneFree|'
                      r'BayPathBlocked|Robot to |Reached the goal|Passing new path|Received a goal')


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


# ── evaluation (no ROS) ─────────────────────────────────────────────────────────────────────

def load(path):
    """The records of the last session in the file (time runs backwards where a new one starts)."""
    out = []
    with open(path) as f:
        for line in f:
            try:
                r = json.loads(line)
            except ValueError:
                continue        # the line being written when the recorder was stopped
            if out and r['t'] < out[-1]['t'] - 5.0:
                out = []
            out.append(r)
    return out


class Series:
    def __init__(self, records, kind):
        self.r = sorted((r for r in records if r['k'] == kind), key=lambda r: r['t'])
        self.t = [r['t'] for r in self.r]

    def between(self, a, b):
        return self.r[bisect.bisect_left(self.t, a):bisect.bisect_right(self.t, b)]

    def before(self, t, max_age=math.inf):
        i = bisect.bisect_right(self.t, t) - 1
        return self.r[i] if i >= 0 and t - self.t[i] <= max_age else None


def motion(truth, t, half=0.10):
    """Forward speed and yaw rate at t: straight lines fitted to the true poses within +-half s."""
    pts = truth.between(t - half, t + half)
    if len(pts) < 4 or pts[-1]['t'] - pts[0]['t'] < half:
        return None
    tm = sum(p['t'] for p in pts) / len(pts)
    yaws = [pts[0]['yaw'] + wrap(p['yaw'] - pts[0]['yaw']) for p in pts]
    den = sum((p['t'] - tm) ** 2 for p in pts)

    def slope(v):
        m = sum(v) / len(v)
        return sum((p['t'] - tm) * (x - m) for p, x in zip(pts, v)) / den
    vx, vy, w = slope([p['x'] for p in pts]), slope([p['y'] for p in pts]), slope(yaws)
    y = sum(yaws) / len(yaws)
    return vx * math.cos(y) + vy * math.sin(y), w


def path_error(plan, pose, direction):
    """Offset of a pose from the plan's nearest pose, positive to the left of the way it drives,
    and the heading error (deg)."""
    p = min(plan, key=lambda q: math.hypot(q[0] - pose['x'], q[1] - pose['y']))
    left = -(pose['x'] - p[0]) * math.sin(p[2]) + (pose['y'] - p[1]) * math.cos(p[2])
    return direction * left, math.degrees(wrap(pose['yaw'] - p[2]))


def covers(series, a, b):
    """Whether a topic was recorded over [a, b] (COVERED_SHARE, COVERED_GAP_S), and its samples there."""
    t = [r['t'] for r in series.between(a, b)]
    gap = max(q - p for p, q in zip([a] + t, t + [b]))
    return bool(t) and t[-1] - t[0] >= COVERED_SHARE * (b - a) and gap <= COVERED_GAP_S, len(t)


def plan_line(log, plan):
    """The tree's log line about a plan, and 'in' or 'out' (of a bay): written at the same time and from
    the plan's first pose. (None, None) without one."""
    for r in log.between(plan['t'] - 1.0, plan['t'] + 1.0) if plan and plan['poses'] else ():
        m = PLAN_LINE.search(r['text'])
        # The line has three decimals, the plan four.
        if m and math.hypot(float(m[2]) - plan['poses'][0][0], float(m[3]) - plan['poses'][0][1]) < 0.002:
            return r, 'out' if m[1].startswith('BayExit') else 'in'
    return None, None


def driven_segments(poses, direction):
    """The pieces (pose, next pose) of a plan that are driven in this direction: one of its two parts
    where it has a cusp. Beside a cusp the other part's poses lie as near and head elsewhere."""
    return [(p, q) for p, q in zip(poses, poses[1:])
            if direction * ((q[0] - p[0]) * math.cos(p[2]) + (q[1] - p[1]) * math.sin(p[2])) > 0]


def outline_error(segments, pose):
    """A pose against the nearest point of the path, between its poses too: offset of base_link to the
    left of the path's heading (m), heading error (rad), and how far the outline is moved
    sideways by both (m): the larger of its front's and its rear's."""
    best = None
    for p, q in segments:
        dx, dy = q[0] - p[0], q[1] - p[1]
        u = min(max(((pose['x'] - p[0]) * dx + (pose['y'] - p[1]) * dy) / (dx * dx + dy * dy), 0.0), 1.0)
        ex, ey = pose['x'] - p[0] - u * dx, pose['y'] - p[1] - u * dy
        if best is None or math.hypot(ex, ey) < best[0]:
            best = math.hypot(ex, ey), ex, ey, p[2] + u * wrap(q[2] - p[2])
    _, ex, ey, yaw = best
    left, heading = -ex * math.sin(yaw) + ey * math.cos(yaw), wrap(pose['yaw'] - yaw)
    return left, heading, max(abs(left + a * math.sin(heading)) for a in (OUTLINE_FRONT_M, -OUTLINE_REAR_M))


def park_parts(rec):
    """The parts ParkPath drove, (first, last, direction): runs of look-ahead points (only that
    controller publishes them) without a gap over 0.5 s, cut where the commanded direction turns."""
    look, nav = Series(rec, 'look'), Series(rec, 'nav')
    parts = []
    for r in look.r:
        c = nav.before(r['t'] + 0.05, 0.5)
        d = 0 if c is None or c['v'] == 0 else (1 if c['v'] > 0 else -1)
        if parts and r['t'] - parts[-1][1] <= 0.5 and d in (0, parts[-1][2]):
            parts[-1][1] = r['t']
        elif d:
            parts.append([r['t'], r['t'], d])
    return [tuple(p) for p in parts if p[1] - p[0] > 0.2]


def standstill(truth, t0, t1):
    """The first pose between t0 and t1 from which the rover stands (less than 2 mm in 0.2 s), None
    when it drives on (out of a bay, FollowLane takes over at once)."""
    for p in truth.between(t0, t1):
        later = truth.between(p['t'] + 0.2, t1 + 0.5)
        if later and math.hypot(later[0]['x'] - p['x'], later[0]['y'] - p['y']) < 0.002:
            return p
    return None


def median(v):
    v = sorted(v)
    return v[len(v) // 2] if v else None


def f(v, n=3, sign=False):
    return '-' if v is None else f'{v:{"+" if sign else ""}.{n}f}'


def judge_way_out(truth, plan, line, i, a, b, d, end):
    """The verdict on one part of a way out: how far the rover's outline can have moved sideways, from the
    part's start until the rover stands, against the clearance the plan's line names."""
    until = end['t'] + 0.2 if end else b     # standstill() lets 2 mm in these 0.2 s pass
    segments = driven_segments(plan['poses'], d)
    errors = [outline_error(segments, p) for p in truth.between(a, until)] if segments else []
    ok, n = covers(truth, a, until)
    room = re.search(r'clearance (\d+\.\d+) m\)', line['text'])
    offset, heading, outline = (max((abs(e[j]) for e in errors), default=None) for j in range(3))
    why = [text for wrong, text in (
        (not segments, 'its plan has no such part'), (not room, "no clearance in the plan's line"),
        (not ok, 'the poses from Gazebo do not cover it'),
        (not end, 'the rover was not seen to stand after it')) if wrong]
    if room and outline is not None and outline >= float(room[1]):
        verdict = 'FAIL'         # seen, whatever else is missing
    else:
        verdict = 'INCONCLUSIVE' if why else 'PASS'
    return 'way_out_outline', verdict, (
        f"part {i} ({'forward' if d > 0 else 'reverse'}): the outline moved sideways by up to {f(outline)} m, it has "
        f"{room[1] if room else '-'} m (base_link {f(offset)} m beside the path at most, heading "
        f"{f(None if heading is None else math.degrees(heading), 1)} deg off it at most; {n} poses until standstill)" +
        ('; ' + ', '.join(why) if why else ''))


def report_parking(rec):
    """Lines and verdicts [(name, 'PASS' | 'FAIL' | 'INCONCLUSIVE', text)] of a parking run."""
    S = {k: Series(rec, k) for k in ('truth', 'odom', 'nav', 'smooth', 'cmd', 'look', 'plan', 'log',
                                     'mon', 'costmap', 'sp_w', 'px4', 'steer')}
    lines, verdicts = [], []
    parts = park_parts(rec)
    ways_out = {}            # time of a way out's plan -> (the plan, [(part, direction)])
    without_odom = []
    for r in S['log'].r:
        if re.search(r'BayExit: from|OncomingLaneFree|ParkedInBay|BayPathBlocked|no path|no manoeuvre',
                     r['text']):
            lines.append(f"t {r['t']:.2f} {r['text']}")
    lines.append('part  t start  dir  s     speed min..max  | on the arc: curvature asked / driven median, '
                 'tightest; yaw rate asked/(k*0.30), on /cmd_vel/(k*v) | offset from the path min..max m, heading at '
                 'the end deg | run-on m, deg | monitor slowed to')
    for i, (a, b, d) in enumerate(parts):
        rows = []
        for r in S['look'].between(a, b):
            dist2 = r['x'] ** 2 + r['y'] ** 2
            m, odom = motion(S['truth'], r['t']), S['odom'].before(r['t'], 0.3)
            nav = next(iter(S['nav'].between(r['t'] - 0.001, r['t'] + 0.15)), None)
            cmd = S['cmd'].before(r['t'] + CMD_DELAY_S, 0.2)
            if m is None or nav is None:
                continue
            # Near the end the look-ahead point is the path's end itself: not the arc's curvature.
            k = 2.0 * r['y'] / dist2 if dist2 > 0.15 ** 2 else None
            rows.append({'t': r['t'], 'v': m[0], 'w': m[1], 'k': k, 'odom': odom and odom['v'],
                         'nav': nav['w'], 'cmd': cmd and cmd['w']})
        plan = S['plan'].before(a + 0.5)
        line, way = plan_line(S['log'], plan)
        # At most to the next part's start: what stands after that is not this part's end.
        end = standstill(S['truth'], b, min([b + 3.0] + [p[0] for p in parts[i + 1:i + 2]]))
        stop = S['truth'].before(b)
        moving = [abs(r['v']) for r in rows if r['t'] > a + 1.0]
        arc = [r for r in rows if r['k'] is not None and abs(r['k']) > 0.5 / RADIUS_M and abs(r['v']) > 0.1]
        driven = [r['w'] / r['v'] for r in arc]
        # Three samples in a row (0.3 s at 10 Hz) as tight as this: no single noisy one counts.
        tight = max((min(abs(x) for x in driven[j:j + 3]) for j in range(len(driven) - 2)), default=None)
        full = median([r['nav'] / (d * SPEED * r['k']) for r in arc])
        # What reaches PX4, behind the collision monitor, against the speed the controller read.
        real = median([r['cmd'] / (r['odom'] * r['k']) for r in arc
                       if r['cmd'] is not None and r['odom'] is not None and abs(r['odom']) > 0.05])
        offs = [path_error(plan['poses'], p, d) for p in S['truth'].between(a, b)] if plan else []
        heading = None
        if plan and end:
            heading = path_error(plan['poses'], end, d)[1]
        run = (None if not end or not stop else
               (math.hypot(end['x'] - stop['x'], end['y'] - stop['y']),
                math.degrees(wrap(end['yaw'] - stop['yaw']))))
        # A zero command from before the part's first other one is left over from the stop before it, not
        # the monitor's.
        cmds = S['cmd'].between(a, b)
        cmds = cmds[next((j for j, c in enumerate(cmds) if c['v'] != 0), 0):]
        slowed = [abs(c['v']) / abs(s['v']) for c in cmds
                  for s in [S['smooth'].before(c['t'], 0.2)] if s and abs(s['v']) > 0.05]
        lines.append(f"{i:4d}  {a:7.2f}  {'fwd' if d > 0 else 'rev'}  {b - a:4.1f}  "
                     f"{f(min(moving, default=None))}..{f(max(moving, default=None))} | "
                     f"{f(median([r['k'] for r in arc]), 2)} / {f(median(driven), 2)}, {f(tight, 2)}; "
                     f"{f(full, 2)}, {f(real, 2)} ({len(arc)} samples) | "
                     f"{f(min((o[0] for o in offs), default=None), 3, True)}.."
                     f"{f(max((o[0] for o in offs), default=None), 3, True)}, {f(heading, 1, True)} | "
                     f"{f(run and run[0])}, {f(run and run[1], 1, True)} | {f(min(slowed, default=None), 2)}")
        odom_ok, odom_n = covers(S['odom'], a, b)
        if not odom_ok:
            without_odom.append(f'{i} ({odom_n} samples in {b - a:.1f} s)')
        if way is None:
            verdicts.append(('plan_line', 'INCONCLUSIVE', f"part {i} ({'forward' if d > 0 else 'reverse'}): no line of "
                             'BayParkingPath or BayExit about the plan it follows: way in or way out, and what '
                             'clearance, not known'))
        first = S['truth'].before(a + 0.1)
        turn = abs(wrap(stop['yaw'] - first['yaw'])) if first and stop and first['t'] >= a - 0.5 else None
        if d > 0 and turn is None:
            verdicts.append(('arc', 'INCONCLUSIVE', f"part {i} (forward): no pose of the rover from Gazebo"))
        elif d > 0 and turn > math.radians(45):   # the arc into the bay; the way onto the lane turns back
            name = f'part {i} (forward, {math.degrees(turn):.0f} deg)'
            side = -math.copysign(1.0, median([r['k'] for r in arc]) or 1.0) if arc else 0
            inward = max((-side * o[0] for o in offs), default=None)

            def judge(what, value, ok, text):
                verdicts.append((what, 'INCONCLUSIVE' if value is None else 'PASS' if ok else 'FAIL',
                                 f'{name}: {text}'))
            cmd_ok, cmd_n = covers(S['cmd'], a, b)
            known = real if odom_ok and cmd_ok else None
            judge('yaw_rate_belongs_to_speed', known, known is not None and abs(known - 1) <= YAW_RATE_BAND,
                  f'sent {f(known, 2)} of curvature * measured speed (1 +- {YAW_RATE_BAND}); {odom_n} samples of '
                  f'{ODOM_TOPIC} and {cmd_n} of /cmd_vel in {b - a:.1f} s' +
                  ('' if known is not None else ': not over the whole part, or none on the arc'))
            truth_ok, truth_n = covers(S['truth'], a, b)

            def judge_poses(what, value, ok, text):   # a value over the limit was seen: FAIL all the same
                judge(what, None if ok and not truth_ok else value, ok, text + (
                    '' if truth_ok else f'; {truth_n} poses from Gazebo in {b - a:.1f} s, not over the whole part'))
            judge_poses('arc_curvature', tight, tight is not None and tight <= ARC_CURVATURE_MAX,
                        f'tightest driven {f(tight, 2)} 1/m (at most {ARC_CURVATURE_MAX}; path {1 / RADIUS_M:.2f})')
            judge_poses('arc_offset', inward, inward is not None and inward <= ARC_OFFSET_MAX,
                        f'{f(inward)} m inside the arc (at most {ARC_OFFSET_MAX})')
            judge('end_heading', heading, heading is not None and abs(heading) <= END_HEADING_MAX_DEG,
                  f'{f(heading, 1, True)} deg at standstill (at most {END_HEADING_MAX_DEG:g})')
        if way == 'out':
            ways_out.setdefault(plan['t'], (plan, []))[1].append((i, d))
            verdicts.append(judge_way_out(S['truth'], plan, line, i, a, b, d, end))
    for plan, driven in ways_out.values():
        for d, word in ((-1, 'reverse'), (1, 'forward')):
            if driven_segments(plan['poses'], d) and d not in [x[1] for x in driven]:
                verdicts.append(('way_out_outline', 'INCONCLUSIVE',
                                 f'the way out of part {driven[0][0]} has a {word} part too, which is not in the '
                                 'recording (not driven, or for less than 0.2 s)'))
    if without_odom:
        verdicts.append(('odometry', 'INCONCLUSIVE',
                         f'{ODOM_TOPIC} not over the whole of part ' + ', '.join(without_odom)))
    if not parts:
        verdicts.append(('parts', 'INCONCLUSIVE', 'no part driven by ParkPath in the recording (no look-ahead point)'))
    hits = [r for r in S['log'].r if 'collision ahead' in r['text']]
    if parts:
        # The recorder's own remarks are no sign that /rosout reached it.
        heard = [r['t'] for r in S['log'].r if not r['text'].startswith('[recorder]')]
        missing = ('no log line at all in the recording (/rosout did not reach it)' if not heard else
                   f'no log line after t {heard[-1]:.2f}, ParkPath drove until {parts[-1][1]:.2f}'
                   if heard[-1] < parts[-1][1] - 0.1 else None)
        verdicts.append(('collision_check_stops', 'FAIL' if hits else 'INCONCLUSIVE' if missing else 'PASS',
                         missing if missing and not hits else f'{len(hits)} times "detected collision ahead"'))
    for c in S['costmap'].r:
        near = sorted((math.hypot(x - c['pose'][0], y - c['pose'][1]), x, y) for x, y in c['lethal'])[:4]
        look, plan = S['look'].before(c['t'], 1.0), S['plan'].before(c['t'])
        lines.append(f"collision ahead at t {c['t']:.2f}: rover believed at ({c['pose'][0]:.3f}, {c['pose'][1]:.3f}, "
                     f"{math.degrees(c['pose'][2]):.1f} deg), {len(c['lethal'])} obstacle and {c['unknown']} unseen "
                     f"cells within 0.6 m, nearest " + ', '.join(f'({x:.2f}, {y:.2f})' for _, x, y in near) +
                     (f"; look-ahead point ({look['x']:.3f}, {look['y']:.3f})" if look else '') +
                     ('' if not plan else '; {:+.3f} m, {:+.1f} deg off the path'.format(*path_error(
                         plan['poses'], dict(zip(('x', 'y', 'yaw'), c['pose'])), 1))))
    return lines, verdicts


def report_reverse(rec):
    """The reverse probe: delay of the turn, radius, run-on."""
    truth, steer = Series(rec, 'truth'), Series(rec, 'steer')
    marks = {r['text'].split(':')[0]: r for r in rec if r['k'] == 'mark'}
    lines, verdicts = [], []
    if any(m not in marks for m in ('step', 'stop')):
        why = marks['abort']['text'] if 'abort' in marks else 'no step or no stop in the recording'
        return lines, [('reverse', 'INCONCLUSIVE', why)]
    t0, t1 = marks['step']['t'], marks['stop']['t']
    asked = json.loads(marks['step']['text'].split(':', 1)[1])
    rows = [(r['t'],) + m for r in truth.between(t0, t1 - 0.1) for m in [motion(truth, r['t'])] if m]
    if len(rows) < 10:
        return lines, [('reverse', 'INCONCLUSIVE', 'too few true poses between step and stop')]
    late = [r for r in rows if r[0] > t0 + 0.6 * (t1 - t0)]
    v, w = median([r[1] for r in late]), median([r[2] for r in late])
    radius = abs(v / w) if abs(w) > 1e-3 else math.inf

    def after(share):
        t = next((r[0] for r in rows if r[2] * math.copysign(1, w) >= share * abs(w)), None)
        return None if t is None else t - t0
    a, s, e = truth.before(t0), truth.before(t1), truth.before(t1 + 2.0)
    lines.append(f"asked {asked['v']:+.2f} m/s and {asked['w']:+.3f} rad/s (radius {abs(asked['v'] / asked['w']):.3f} m)")
    lines.append(f'last 40 % of the turn: {v:+.3f} m/s, {w:+.3f} rad/s, radius {radius:.3f} m')
    lines.append(f'turn after the step: 10 % of it after {f(after(0.1), 2)} s, 50 % after {f(after(0.5), 2)} s, 90 % '
                 f'after {f(after(0.9), 2)} s')
    angles = [r['a'] for r in steer.between(t0 + 0.6 * (t1 - t0), t1)]
    lines.append(f"front wheels in that time: {f(None if not angles else math.degrees(median(angles)), 1, True)} deg "
                 f'(atan(0.174 / {RADIUS_M}) = {math.degrees(math.atan(0.174 / RADIUS_M)):.1f})')
    run = math.hypot(e['x'] - s['x'], e['y'] - s['y'])
    lines.append(f"run-on after the stop: {run:.3f} m, {math.degrees(wrap(e['yaw'] - s['yaw'])):+.1f} deg")
    lines.append('path from the step (m along, m to the left of the heading there, deg turned): ' + ' '.join(
        '({:+.3f}, {:+.3f}, {:+.0f})'.format(
            (p['x'] - a['x']) * math.cos(a['yaw']) + (p['y'] - a['y']) * math.sin(a['yaw']),
            -(p['x'] - a['x']) * math.sin(a['yaw']) + (p['y'] - a['y']) * math.cos(a['yaw']),
            math.degrees(wrap(p['yaw'] - a['yaw'])))
        for k in range(9) for p in [truth.before(t0 + k * (t1 - t0) / 8)]))
    verdicts.append(('reverse_radius', 'PASS' if radius <= RADIUS_M + REVERSE_RADIUS_SLACK_M else 'FAIL',
                     f'{radius:.3f} m driven (at most {RADIUS_M + REVERSE_RADIUS_SLACK_M:.4f}: the path\'s {RADIUS_M} '
                     f'and the least clearance of the ways out)'))
    tilt = max(math.degrees(max(abs(r['roll']), abs(r['pitch']))) for r in truth.r)
    verdicts.append(('upright', 'PASS' if tilt <= 5.0 else 'FAIL', f'roll and pitch at most {tilt:.1f} deg (5)'))
    return lines, verdicts


def report(path):
    rec = load(path)
    if any(r['k'] == 'mark' for r in rec):
        lines, verdicts = report_reverse(rec)
    else:
        lines, verdicts = report_parking(rec)
    counts = {}
    for r in rec:
        counts[r['k']] = counts.get(r['k'], 0) + 1
    print(f'{path}: ' + (', '.join(f'{k} {n}' for k, n in sorted(counts.items())) or 'empty'))
    print('\n'.join(lines))
    for name, verdict, text in verdicts:
        print(f"VERDICT {name}: {'NOT MEASURED' if verdict == 'INCONCLUSIVE' else verdict}: {text}")
    kinds = {v[1] for v in verdicts}
    return 1 if 'FAIL' in kinds else 3 if 'INCONCLUSIVE' in kinds or not verdicts else 0


# ── recording (ROS and Gazebo, subscriptions only) ──────────────────────────────────────────

class Recorder:
    def __init__(self, out, session):
        import rclpy
        from course_map.course import load_course
        from driving_scenarios.truth import GazeboTruth
        from geometry_msgs.msg import PointStamped, TwistStamped
        from map_msgs.msg import OccupancyGridUpdate
        from nav2_msgs.msg import CollisionMonitorState
        from nav_msgs.msg import OccupancyGrid, Odometry, Path
        from px4_msgs.msg import RoverRateSetpoint, RoverSpeedSetpoint, VehicleOdometry
        from rcl_interfaces.msg import Log
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.parameter import Parameter
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
        from rclpy.signals import SignalHandlerOptions
        from sensor_msgs.msg import JointState
        from tf2_ros import Buffer, TransformListener

        self._file = open(out, 'a', buffering=1)
        self._lock = threading.Lock()
        self._rclpy = rclpy
        self._ctx = rclpy.context.Context()
        rclpy.init(context=self._ctx, signal_handler_options=SignalHandlerOptions.NO)
        n = self.node = rclpy.create_node('parking_probe_recorder', context=self._ctx, parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self._grid = None        # the local costmap: header frame, x0, y0, res, nx, ny, data
        self._mon = None
        self._truth_t = -1.0
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)

        def sub(typ, topic, cb, qos=qos_profile_sensor_data):
            # PX4's topics carry the message's version when it has one.
            ver = getattr(typ, 'MESSAGE_VERSION', 0) if topic.startswith('/fmu/') else 0
            for name in ([f'{topic}_v{ver}', topic] if ver else [topic]):
                n.create_subscription(typ, name, cb, qos)

        def twist(kind):
            return lambda m: self.write(kind, v=m.twist.linear.x, w=m.twist.angular.z)
        for topic, kind in (('/cmd_vel_nav', 'nav'), ('/cmd_vel_smoothed', 'smooth'), ('/cmd_vel', 'cmd')):
            sub(TwistStamped, topic, twist(kind))
        sub(Odometry, ODOM_TOPIC, lambda m: self.write('odom', v=m.twist.twist.linear.x, w=m.twist.twist.angular.z))
        sub(RoverSpeedSetpoint, '/fmu/in/rover_speed_setpoint', lambda m: self.write('sp_v', v=m.speed_body_x))
        sub(RoverRateSetpoint, '/fmu/in/rover_rate_setpoint', lambda m: self.write('sp_w', w=-m.yaw_rate_setpoint))
        sub(VehicleOdometry, '/fmu/out/vehicle_odometry', self._on_px4)
        sub(JointState, '/joint_states', self._on_joints)
        sub(PointStamped, '/lookahead_point', lambda m: self.write('look', x=m.point.x, y=m.point.y))
        sub(Path, '/lane_plan', self._on_plan, latched)
        sub(CollisionMonitorState, '/collision_monitor_state', self._on_monitor)
        sub(OccupancyGrid, '/local_costmap/costmap', self._on_grid, latched)
        sub(OccupancyGridUpdate, '/local_costmap/costmap_updates', self._on_update,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        sub(Log, '/rosout', self._on_log, QoSProfile(depth=1000, reliability=ReliabilityPolicy.RELIABLE))
        self._tf = Buffer()
        self._listener = TransformListener(self._tf, n, spin_thread=False)
        self._executor = SingleThreadedExecutor(context=self._ctx)
        self._executor.add_node(n)

        wp = load_course(session['COURSE_FILE']).sim_world_pose
        self.truth = GazeboTruth(session.get('WORLD', 'warehouse'),
                                 (wp.x, wp.y, wp.yaw) if wp is not None else (0.0, 0.0, 0.0))
        self._run = True
        self._threads = [threading.Thread(target=t, daemon=True) for t in (self._spin, self._poses)]
        for t in self._threads:
            t.start()

    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def write(self, k, t=None, **values):
        t = self.now() if t is None else t
        if t <= 0.0:
            return               # no /clock yet
        line = json.dumps({'k': k, 't': round(t, 4),
                           **{n: round(v, 5) if isinstance(v, float) else v for n, v in values.items()}})
        with self._lock:
            if not self._file.closed:
                self._file.write(line + '\n')

    def _spin(self):
        while self._run and self._ctx.ok():
            try:
                self._executor.spin_once(timeout_sec=0.05)
            except Exception as e:   # noqa: BLE001 - one bad message must not end the recording
                if self._run and self._ctx.ok():
                    print(f'recorder: {e}', file=sys.stderr, flush=True)

    def _poses(self):
        while self._run:
            p = self.truth.latest()
            if p is not None and abs(p.sim_t - self._truth_t) >= 0.018:   # 50 Hz of sim time
                self._truth_t = p.sim_t
                self.write('truth', t=p.sim_t, x=p.x, y=p.y, yaw=p.yaw, roll=p.roll, pitch=p.pitch)
            time.sleep(0.005)

    def _on_px4(self, m):
        w, x, y, z = (float(v) for v in m.q)
        vx, vy, vz = (float(v) for v in m.velocity)
        if m.velocity_frame == m.VELOCITY_FRAME_BODY_FRD:
            v = vx
        else:                    # the world's velocity along the body's forward axis
            v = vx * (1 - 2 * (y * y + z * z)) + vy * 2 * (x * y + w * z) + vz * 2 * (x * z - w * y)
        self.write('px4', v=v, w=-float(m.angular_velocity[2]))

    def _on_joints(self, m):
        a = [p for n, p in zip(m.name, m.position) if 'steer' in n]
        if a:
            self.write('steer', a=sum(a) / len(a))

    def _on_plan(self, m):
        def yaw(q):
            return 2.0 * math.atan2(q.z, q.w)
        self.write('plan', poses=[[round(p.pose.position.x, 4), round(p.pose.position.y, 4),
                                   round(yaw(p.pose.orientation), 4)] for p in m.poses])

    def _on_monitor(self, m):
        s = (int(m.action_type), m.polygon_name)
        if s != self._mon:
            self._mon = s
            self.write('mon', action=s[0], polygon=s[1])

    def _on_grid(self, m):
        i = m.info
        self._grid = {'frame': m.header.frame_id, 'x0': i.origin.position.x, 'y0': i.origin.position.y,
                      'res': i.resolution, 'nx': i.width, 'ny': i.height, 'data': list(m.data)}

    def _on_update(self, m):
        g = self._grid
        if g is None or m.x + m.width > g['nx'] or m.y + m.height > g['ny']:
            return
        for j in range(m.height):
            at = (m.y + j) * g['nx'] + m.x
            g['data'][at:at + m.width] = m.data[j * m.width:(j + 1) * m.width]

    def _on_log(self, m):
        if not KEEP_LOG.search(m.msg):
            return
        self.write('log', text=f'[{m.name}] {m.msg}')
        if 'collision ahead' in m.msg and self._grid is not None:
            self._costmap()

    def _costmap(self, reach=0.6):
        from rclpy.time import Time
        g = self._grid

        def pose(parent, child):
            t = self._tf.lookup_transform(parent, child, Time()).transform
            return t.translation.x, t.translation.y, 2.0 * math.atan2(t.rotation.z, t.rotation.w)
        try:
            gx, gy, gyaw = pose('course', g['frame'])
            here = pose('course', 'ackermann/base_link')
        except Exception as e:   # noqa: BLE001 - no transform yet
            self.write('log', text=f'[recorder] no costmap record: {e}')
            return
        c, s = math.cos(gyaw), math.sin(gyaw)
        lethal, unknown = [], 0
        for j in range(g['ny']):
            for i in range(g['nx']):
                value = g['data'][j * g['nx'] + i]
                if value not in (100, -1):
                    continue
                px, py = g['x0'] + (i + 0.5) * g['res'], g['y0'] + (j + 0.5) * g['res']
                x, y = gx + c * px - s * py, gy + s * px + c * py
                if math.hypot(x - here[0], y - here[1]) <= reach:
                    if value == 100:
                        lethal.append([round(x, 3), round(y, 3)])
                    else:
                        unknown += 1
        self.write('costmap', lethal=lethal, unknown=unknown, pose=[round(v, 4) for v in here])

    def close(self):
        self._run = False
        for t in self._threads:
            t.join(timeout=2.0)
        self.truth.close()
        self._executor.shutdown(timeout_sec=1.0)
        self.node.destroy_node()
        if self._ctx.ok():
            self._rclpy.shutdown(context=self._ctx)
        with self._lock:
            self._file.close()


def record(out, session, stop):
    r = Recorder(out, session)
    print(f'recording to {out}', flush=True)
    while not stop.is_set():
        stop.wait(0.2)
    r.close()
    print('recorder stopped', flush=True)
    return 0


# ── the reverse probe (drives the simulated rover) ──────────────────────────────────────────

class Abort(RuntimeError):
    pass


class Reverse:
    """From the hall's start place (-2.30, -2.20, 0 deg): 0.80 m straight back, then a quarter turn
    of 0.45 m radius to (about) (-3.7, -1.7). The room it may use is 0.7 m or more from every
    wall, pillar and crate of hall.yaml."""
    START = (-2.30, -2.20, 0.0)
    ROOM = (-4.5, -1.8, -2.7, -1.1)     # x and y of base_link: outside it the probe stops
    TILT_DEG = 5.0                      # as the scenario runner before and after a run

    def __init__(self, recorder, rover, stop):
        from geometry_msgs.msg import TwistStamped
        self.rec, self.rover, self.stop = recorder, rover, stop
        self._twist = TwistStamped
        self._pub = rover.node.create_publisher(TwistStamped, '/cmd_vel', 10)
        self._seen = (None, time.monotonic())

    def pose(self):
        p = self.rec.truth.latest()
        if p is None:
            raise Abort("no pose of the rover from Gazebo")
        if p.sim_t != self._seen[0]:
            self._seen = (p.sim_t, time.monotonic())
        elif time.monotonic() - self._seen[1] > 2.0:
            raise Abort("Gazebo's poses stopped")
        return p

    def check(self, armed=True):
        p = self.pose()
        if self.stop.is_set():
            raise Abort('stopped by a signal')
        tilt = math.degrees(max(abs(p.roll), abs(p.pitch)))
        if tilt > self.TILT_DEG:
            raise Abort(f'the rover tilts {tilt:.1f} deg')
        x0, x1, y0, y1 = self.ROOM
        if not (x0 <= p.x <= x1 and y0 <= p.y <= y1):
            raise Abort(f'the rover left the room of the probe: ({p.x:.2f}, {p.y:.2f})')
        s = self.rover.px4()
        if armed and (s is None or s.arming_state != 2 or s.failsafe):
            raise Abort('PX4 disarmed or took a failsafe action')
        return p

    def drive(self, v, w, until, limit_s):
        """Commands (v, w) at 20 Hz until until(pose) or limit_s of sim time; the last pose."""
        t0 = self.pose().sim_t
        while True:
            p = self.check()
            if until is not None and until(p):
                return p
            if p.sim_t - t0 > limit_s:
                if until is not None:
                    raise Abort(f'not there after {limit_s:g} s at {v:+.2f} m/s, {w:+.2f} rad/s')
                return p
            m = self._twist()
            m.header.stamp = self.rover.node.get_clock().now().to_msg()
            m.header.frame_id = 'ackermann/base_link'
            m.twist.linear.x, m.twist.angular.z = float(v), float(w)
            self._pub.publish(m)
            time.sleep(0.02)

    def arm(self):
        t0, sent = self.pose().sim_t, -math.inf
        while True:
            p = self.check(armed=False)
            s = self.rover.px4()
            if s is not None and s.arming_state == 2:
                return
            if p.sim_t - t0 > 10.0:
                raise Abort('PX4 did not arm within 10 s')
            if p.sim_t - sent >= 2.0:
                self.rover.send_arm()
                sent = p.sim_t
            time.sleep(0.05)

    def disarm(self):
        """Zero speed and disarm, repeated until PX4 says disarmed (30 s of wall time at most)."""
        end = time.monotonic() + 30.0
        while time.monotonic() < end:
            self.rover.send_disarm()
            time.sleep(0.5)
            s = self.rover.px4()
            if s is not None and s.arming_state == 1:
                return True
        return False

    def run(self):
        end = time.monotonic() + 20.0
        while (self.rec.truth.latest() is None or self.rover.px4() is None) and time.monotonic() < end:
            time.sleep(0.1)
        p = self.check(armed=False)
        x, y, yaw = self.START
        if math.hypot(p.x - x, p.y - y) > 0.10 or abs(wrap(p.yaw - yaw)) > math.radians(5):
            raise Abort(f'the rover is not at the start place (-2.30, -2.20, 0 deg) but at ({p.x:.2f}, {p.y:.2f}, '
                        f'{math.degrees(p.yaw):.0f} deg): use a fresh hall session')
        s = self.rover.px4()
        if s is None or s.arming_state != 1:
            raise Abort('PX4 is not disarmed at the start')
        if self.rover.other_goal_running():
            raise Abort('a navigation goal is running')
        self.arm()
        self.rec.write('mark', text='slow: 0.15 m/s back for 1 s')
        a = self.pose()
        self.drive(-0.15, 0.0, None, 1.0)
        b = self.drive(0.0, 0.0, None, 1.5)
        along = (b.x - a.x) * math.cos(a.yaw) + (b.y - a.y) * math.sin(a.yaw)
        across = -(b.x - a.x) * math.sin(a.yaw) + (b.y - a.y) * math.cos(a.yaw)
        # 0.15 m asked: more than twice that, forward, or sideways is unexpected.
        if not -0.30 <= along <= 0.01 or abs(across) > 0.05:
            raise Abort(f'the slow command moved the rover {along:+.3f} m along and {across:+.3f} m across')
        print(f'slow command: moved {along:+.3f} m along, {across:+.3f} m across', flush=True)
        self.rec.write('mark', text='straight: 0.30 m/s back')
        self.drive(-SPEED, 0.0, lambda q: math.hypot(q.x - b.x, q.y - b.y) >= 0.80, 8.0)
        w = -SPEED / RADIUS_M        # backwards and to the right: the tail swings to +y
        q0 = self.pose()
        self.rec.write('mark', text='step:' + json.dumps({'v': -SPEED, 'w': w}))
        self.drive(-SPEED, w, lambda q: abs(wrap(q.yaw - q0.yaw)) >= math.radians(90), 8.0)
        self.rec.write('mark', text='stop: 0 m/s')
        self.drive(0.0, 0.0, None, 2.5)


def reverse(out, session, stop):
    from driving_scenarios.rover import RosRover
    if session.get('DRIVE_MODE') != 'speed_rate' or session.get('COURSE_NAME') != 'hall':
        print('NOT RUN: needs a hall session in drive mode speed_rate, this one is '
              f"{session.get('COURSE_NAME')}, {session.get('DRIVE_MODE')}")
        return 3
    rec, rover = Recorder(out, session), RosRover(node_name='parking_probe_reverse')
    probe, code = Reverse(rec, rover, stop), 0
    try:
        probe.run()
    except Abort as e:
        rec.write('mark', text=f'abort: {e}')
        print(f'ABORTED: {e}', flush=True)
        code = 2
    finally:
        disarmed = probe.disarm()
        p = rec.truth.latest()
        print(f"PX4 {'disarmed' if disarmed else 'NOT CONFIRMED DISARMED'}; roll and pitch at the end " +
              ('unknown' if p is None else f'{math.degrees(p.roll):.1f}, {math.degrees(p.pitch):.1f} deg'), flush=True)
        rover.close()
        rec.close()
    return code if disarmed else 2


def session_env(path):
    out = {}
    with open(path) as fh:
        for line in fh:
            m = re.match(r'([A-Z][A-Z0-9_]*)=(.*)$', line.strip())
            if m:
                out[m.group(1)] = m.group(2).strip("'\"")
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('command', choices=('record', 'reverse', 'report'))
    ap.add_argument('out')
    ap.add_argument('--session-env')
    args = ap.parse_args()
    if args.command == 'report':
        return report(args.out)
    # A simulator session's environment and nothing else: domain 0 is the real rover's.
    if (not os.environ.get('SIM_SESSION') or os.environ.get('ROS_DOMAIN_ID', '0') in ('', '0') or
            os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST' or not args.session_env):
        print('NOT RUN: not in a simulator session\'s environment (use parking_probe.sh)')
        return 3
    session = session_env(args.session_env)
    stop = threading.Event()
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: stop.set())
    return (record if args.command == 'record' else reverse)(args.out, session, stop)


if __name__ == '__main__':
    sys.exit(main())
