#!/usr/bin/env python3
"""parking_probe.py's evaluation on made-up recordings with a known answer (no ROS, no simulator).

Usage: python3 scripts/tests/parking/test_parking_probe.py   (or through pytest; exit 0 = passed)

The recordings: a rover that drives exactly the curvature it is given in the test along a straight and
a 90 deg arc of 0.45 m radius to the right, with the commands of (a) Regulated Pure Pursuit as it is
(0.30 * k whatever the speed) and a rover that cuts the arc, (b) the yaw rate at the measured speed and a
rover on the path; a way out driven backwards; a turn in reverse with a set delay, radius and run-on.
"""
import importlib.util
import json
import math
import os
import re
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location('parking_probe', os.path.join(HERE, '..', '..', 'parking_probe.py'))
pp = importlib.util.module_from_spec(spec)
spec.loader.exec_module(pp)

R = 0.45
DT = 0.02


def path(straight=0.4, arc_deg=90.0, step=0.02):
    """From the origin along +x, then a right-hand arc: poses [x, y, yaw]."""
    out = [[i * step, 0.0, 0.0] for i in range(int(straight / step))]
    n = int(math.radians(arc_deg) * R / step)
    for i in range(n + 1):
        a = math.radians(arc_deg) * i / n
        out.append([straight + R * math.sin(a), -R * (1 - math.cos(a)), -a])
    return out


def look_ahead(plan, x, y, yaw, dist=0.20):
    near = min(range(len(plan)), key=lambda i: math.hypot(plan[i][0] - x, plan[i][1] - y))
    p = next((q for q in plan[near:] if math.hypot(q[0] - x, q[1] - y) >= dist), plan[-1])
    dx, dy = p[0] - x, p[1] - y
    return dx * math.cos(yaw) + dy * math.sin(yaw), -dx * math.sin(yaw) + dy * math.cos(yaw)


def forward_run(driven_factor, at_measured_speed, collisions=0, t0=100.0, monitor=1.0):
    """The rover follows the path's curvature times driven_factor; 0.30 m/s on the straight, 0.15 on
    the arc; ends when the path's length is driven. monitor: the collision monitor's ratio."""
    plan = path()
    rec = [{'k': 'plan', 't': t0 - 1.0, 'poses': plan}]
    x = y = yaw = s = 0.0
    t, n = t0, 0
    length = 0.4 + math.radians(90) * R
    while s < length:
        arc = s >= 0.4
        v = 0.15 if arc else 0.30
        k = -driven_factor / R if arc else 0.0
        rec.append({'k': 'truth', 't': t, 'x': x, 'y': y, 'yaw': yaw, 'roll': 0.0, 'pitch': 0.0})
        rec.append({'k': 'odom', 't': t, 'v': v, 'w': v * k})
        if n % 5 == 0:
            lx, ly = look_ahead(plan, x, y, yaw)
            asked = 2 * ly / (lx * lx + ly * ly)
            rec.append({'k': 'look', 't': t, 'x': lx, 'y': ly})
            w = asked * (v if at_measured_speed else 0.30)
            rec.append({'k': 'nav', 't': t + 0.001, 'v': 0.30, 'w': w})
            rec.append({'k': 'cmd', 't': t + 0.04, 'v': 0.30 * monitor, 'w': w * monitor})
        yaw += v * k * DT
        x += v * math.cos(yaw) * DT
        y += v * math.sin(yaw) * DT
        s += v * DT
        t += DT
        n += 1
    for i in range(50):
        rec.append({'k': 'truth', 't': t + i * DT, 'x': x, 'y': y, 'yaw': yaw, 'roll': 0.0, 'pitch': 0.0})
    for i in range(collisions):
        rec.append({'k': 'log', 't': t0 + 2 + i, 'text': '[controller_server] detected collision ahead!'})
    if collisions:
        rec.append({'k': 'costmap', 't': t0 + 2.0, 'pose': [0.4, 0.0, 0.0], 'unknown': 3,
                    'lethal': [[0.7, 0.1], [0.6, 0.0]]})
    return rec


def verdicts(rec, reverse=False):
    lines, v = (pp.report_reverse if reverse else pp.report_parking)(rec)
    return '\n'.join(lines), {name: (verdict, text) for name, verdict, text in v}


def test_a_rover_on_the_path_passes():
    text, v = verdicts(forward_run(1.0, True))
    assert {k: x[0] for k, x in v.items()} == {
        'yaw_rate_belongs_to_speed': 'PASS', 'arc_curvature': 'PASS', 'arc_offset': 'PASS',
        'end_heading': 'PASS', 'collision_check_stops': 'PASS'}, v
    assert 'tightest driven 2.22 1/m' in v['arc_curvature'][1], v
    assert 'sent 1.00 of' in v['yaw_rate_belongs_to_speed'][1], v


def test_a_rover_that_cuts_the_arc_fails_with_the_numbers():
    # 1.25 times the path's curvature: 2.78 1/m, inside the arc, heading off at the end by a quarter
    # of 90 deg; the yaw rate sent is that of 0.30 m/s at 0.15 m/s: twice.
    text, v = verdicts(forward_run(1.25, False, collisions=2))
    assert all(v[k][0] == 'FAIL' for k in ('yaw_rate_belongs_to_speed', 'arc_curvature', 'arc_offset',
                                           'end_heading', 'collision_check_stops')), v
    assert 'tightest driven 2.78 1/m' in v['arc_curvature'][1], v
    assert 'sent 2.00 of' in v['yaw_rate_belongs_to_speed'][1], v
    assert '2 times' in v['collision_check_stops'][1], v
    assert '2 obstacle and 3 unseen cells within 0.6 m, nearest (0.60, 0.00), (0.70, 0.10)' in text, text


def test_a_way_out_is_judged_against_its_own_clearance():
    # Backwards along the same path, 0.015 m beside it: inside 0.022 m, outside 0.012 m.
    plan = path()[::-1]
    for clearance, expected in (('0.022', 'PASS'), ('0.012', 'FAIL')):
        rec = [{'k': 'plan', 't': 9.5, 'poses': plan},
               {'k': 'log', 't': 9.4, 'text': '[bt_navigator] BayExit: from (0, 0, 0 deg) out of bay A2 ... '
                f'(1.6 m, radius 0.45 m, clearance {clearance} m); over the line'}]
        for i, p in enumerate(plan):
            t = 10.0 + i * 0.1
            x, y = p[0] - 0.015 * math.sin(p[2]), p[1] + 0.015 * math.cos(p[2])
            for j in range(5):
                rec.append({'k': 'truth', 't': t + j * DT, 'x': x, 'y': y, 'yaw': p[2], 'roll': 0, 'pitch': 0})
            rec.append({'k': 'odom', 't': t, 'v': -0.2, 'w': 0.0})
            rec.append({'k': 'nav', 't': t, 'v': -0.30, 'w': 0.3})
            rec.append({'k': 'look', 't': t, 'x': -0.19, 'y': 0.02})
        _, v = verdicts(rec)
        assert v['way_out_offset'][0] == expected, v
        assert '0.015 m beside the path' in v['way_out_offset'][1], v


def reverse_run(radius, delay, run_on, t0=50.0):
    rec = [{'k': 'mark', 't': t0, 'text': 'step:' + json.dumps({'v': -0.30, 'w': -0.30 / R})}]
    x = y = yaw = 0.0
    t = t0 - 1.0
    stop, left = t0 + 3.0, run_on
    while t < stop + 2.0:
        v = -0.30
        if t > stop:
            v = -0.30 if left > 0 else 0.0
            left -= 0.30 * DT
        w = -abs(v) / radius if t > t0 + delay else 0.0
        rec.append({'k': 'truth', 't': t, 'x': x, 'y': y, 'yaw': yaw, 'roll': 0.01, 'pitch': 0.0})
        yaw += w * DT
        x += v * math.cos(yaw) * DT
        y += v * math.sin(yaw) * DT
        t += DT
    rec.append({'k': 'mark', 't': stop, 'text': 'stop: 0 m/s'})
    return rec


def test_reverse_gives_radius_delay_and_run_on():
    text, v = verdicts(reverse_run(0.46, 0.30, 0.060), reverse=True)
    assert v['reverse_radius'][0] == 'PASS' and v['reverse_radius'][1].startswith('0.460 m'), v
    # 0.060 m, and up to two more samples of 6 mm (stop and pose are not at the same instant).
    assert 0.055 <= float(text.split('run-on after the stop: ')[1].split(' m')[0]) <= 0.075, text
    half = float(text.split('50 % after ')[1].split(' s')[0])
    assert abs(half - 0.30) <= 0.03, text
    text, v = verdicts(reverse_run(0.60, 0.10, 0.060), reverse=True)
    assert v['reverse_radius'][0] == 'FAIL', v


def test_what_was_not_measured_is_not_a_pass():
    assert verdicts([])[1]['parts'][0] == 'INCONCLUSIVE'
    assert verdicts([{'k': 'mark', 't': 1.0, 'text': 'abort: the rover tilts 9 deg'}], True)[1]['reverse'] == \
        ('INCONCLUSIVE', 'abort: the rover tilts 9 deg')


def exit_code(rec):
    with tempfile.TemporaryDirectory() as d:
        name = os.path.join(d, 'r.jsonl')
        with open(name, 'w') as fh:
            fh.write('\n'.join(json.dumps(r) for r in sorted(rec, key=lambda r: r['t'])))
        return pp.report(name)


def test_a_recording_without_odometry_is_not_measured():
    # The 14 recordings of 2026-12-28: a run that is good in everything else, and exit code 0.
    good = forward_run(1.0, True)
    assert exit_code(good) == 0
    rec = [r for r in good if r['k'] != 'odom']
    text, v = verdicts(rec)
    # Curvature, offset and heading come from Gazebo's pose; the yaw rate needs the speed the
    # controller read.
    assert {k: x[0] for k, x in v.items()} == {
        'yaw_rate_belongs_to_speed': 'INCONCLUSIVE', 'arc_curvature': 'PASS', 'arc_offset': 'PASS',
        'end_heading': 'PASS', 'odometry': 'INCONCLUSIVE', 'collision_check_stops': 'PASS'}, v
    assert exit_code(rec) == 3
    # The same where no arc into a bay was driven at all (park_parallel's short last part).
    short = [r for r in rec if r['t'] < 101.0 or r['k'] == 'plan']
    assert set(verdicts(short)[1]) == {'odometry', 'collision_check_stops'}
    assert exit_code(short) == 3


def test_a_recording_without_poses_or_drive_commands_is_not_measured():
    for kind, missing in (('truth', 'arc'), ('cmd', 'yaw_rate_belongs_to_speed')):
        rec = [r for r in forward_run(1.0, True) if r['k'] != kind]
        assert verdicts(rec)[1][missing][0] == 'INCONCLUSIVE', kind
        assert exit_code(rec) == 3, kind


def test_the_yaw_rate_is_judged_behind_the_collision_monitor():
    # park_beside_parked, 2026-12-28: right at the controller, half of it after the monitor.
    _, v = verdicts(forward_run(1.0, True, monitor=0.5))
    assert v['yaw_rate_belongs_to_speed'][0] == 'FAIL', v
    assert 'sent 0.50 of' in v['yaw_rate_belongs_to_speed'][1], v


def test_the_odometry_topic_is_the_one_nav2_gets():
    launch = os.path.join(HERE, '..', '..', '..', 'src', 'ackermann_nav2_bringup', 'launch', 'nav2_bringup.launch.py')
    with open(launch) as fh:
        assert re.findall(r"\('odom', '([^']+)'\)", fh.read()) == [pp.ODOM_TOPIC]


def test_file_last_session_and_exit_code():
    good, bad = forward_run(1.0, True, t0=20.0), forward_run(1.25, False, t0=100.0)
    with tempfile.TemporaryDirectory() as d:
        name = os.path.join(d, 'r.jsonl')
        with open(name, 'w') as fh:     # an earlier session's records first, and a cut last line
            fh.write('\n'.join(json.dumps(r) for r in bad + good) + '\n{"k": "tru')
        assert min(r['t'] for r in pp.load(name)) == 19.0
        assert pp.report(name) == 0
        with open(name, 'w') as fh:
            fh.write('\n'.join(json.dumps(r) for r in bad))
        assert pp.report(name) == 1
        with open(name, 'w') as fh:
            fh.write('')
        assert pp.report(name) == 3


if __name__ == '__main__':
    failed = 0
    for name, test in sorted(globals().items()):
        if name.startswith('test_') and callable(test):
            try:
                test()
                print(f'PASS {name}')
            except AssertionError as e:
                failed += 1
                print(f'FAIL {name}: {e}')
    sys.exit(1 if failed else 0)
