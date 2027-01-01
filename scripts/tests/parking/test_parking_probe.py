#!/usr/bin/env python3
"""parking_probe.py's evaluation on made-up recordings with a known answer (no ROS, no simulator).

Usage: python3 scripts/tests/parking/test_parking_probe.py   (or through pytest; exit 0 = passed)

The recordings: a rover that drives exactly the curvature it is given in the test along a straight and
a 90 deg arc of 0.45 m radius to the right, with the commands of (a) Regulated Pure Pursuit as it is
(0.30 * k whatever the speed) and a rover that cuts the arc, (b) the yaw rate at the measured speed and a
rover on the path; a way out driven backwards, in one part and with a cusp; a turn in reverse with a
set delay, radius and run-on. Then the same recordings with a topic, a line or a stretch of it taken
out: never PASS.
"""
import importlib.util
import json
import math
import os
import re
import subprocess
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


def log(t, text, node='bt_navigator'):
    return {'k': 'log', 't': t, 'text': f'[{node}] {text}'}


def way_in_line(t, plan):
    x, y, yaw = plan[0]
    return log(t, f'BayParkingPath: bay A2 from ({x:.3f}, {y:.3f}, {math.degrees(yaw):.1f} deg): forward: straight '
               "0.400, right 90.0 deg (1.107 m, radius 0.45 m, clearance 0.016 m); computed in 0.2 s")


def forward_run(driven_factor, at_measured_speed, collisions=0, t0=100.0, monitor=1.0):
    """The rover follows the path's curvature times driven_factor; 0.30 m/s on the straight, 0.15 on
    the arc; ends when the path's length is driven. monitor: the collision monitor's ratio."""
    plan = path()
    rec = [{'k': 'plan', 't': t0 - 1.0, 'poses': plan}, way_in_line(t0 - 1.0, plan)]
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
    rec.append(log(t, 'Reached the goal!', 'controller_server'))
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


def exit_plan(cusp=False):
    """A way out: the path in, backwards; with a cusp the last 0.30 m of it forward again on a left-hand
    arc (its poses near the cusp lie as near to the reverse part's and head elsewhere)."""
    plan = path()[::-1]
    if cusp:
        plan = plan[:-15]
        x, y, yaw = plan[-1]
        for i in range(1, 16):
            a = i * 0.02 / R
            left, ahead = R * (1 - math.cos(a)), R * math.sin(a)
            plan.append([x + ahead * math.cos(yaw) - left * math.sin(yaw),
                         y + ahead * math.sin(yaw) + left * math.cos(yaw), yaw + a])
    return plan


def way_out_run(plan, offset=0.0, heading_deg=0.0, forward_offset=None, forward_heading_deg=None, run_on=0.0,
                clearance='0.022'):
    """The plan of a way out driven at 0.20 m/s, the rover beside it by offset (to the left of its heading)
    and turned against it; other errors on the forward part after the cusp. run_on: this much to the
    left while it rolls out after the last look-ahead point of a part."""
    x, y, yaw = plan[0]
    rec = [{'k': 'plan', 't': 9.5, 'poses': plan},
           log(9.5, f'BayExit: from ({x:.3f}, {y:.3f}, {math.degrees(yaw):.1f} deg) out of bay A2 to (0.000, 0.000, '
               '0.0 deg), the way in from there driven backwards: forward: straight 0.400, right 90.0 deg (1.107 m, '
               'radius 0.45 m, '
               f"clearance {clearance} m); room to the obstacles' cells 0.527 m, path as without obstacles")]
    halves = {}
    for p, q in zip(plan, plan[1:]):
        d = 1 if (q[0] - p[0]) * math.cos(p[2]) + (q[1] - p[1]) * math.sin(p[2]) > 0 else -1
        halves.setdefault(d, [p]).append(q)
    t = 10.0

    def truth(p, off, head):
        rec.append({'k': 'truth', 't': t, 'x': p[0] - off * math.sin(p[2]), 'y': p[1] + off * math.cos(p[2]),
                    'yaw': p[2] + math.radians(head), 'roll': 0.0, 'pitch': 0.0})
    for d, poses in halves.items():      # in the order they are driven
        off, head = offset, heading_deg
        if d > 0:
            off = offset if forward_offset is None else forward_offset
            head = heading_deg if forward_heading_deg is None else forward_heading_deg
        for i, p in enumerate(poses):
            q = poses[min(i + 1, len(poses) - 1)]
            for j in range(5):
                truth([p[0] + 0.2 * j * (q[0] - p[0]), p[1] + 0.2 * j * (q[1] - p[1]),
                       p[2] + 0.2 * j * (q[2] - p[2])], off, head)
                if j == 0:
                    rec.append({'k': 'odom', 't': t, 'v': 0.2 * d, 'w': 0.0})
                    rec.append({'k': 'nav', 't': t, 'v': 0.30 * d, 'w': 0.3})
                    rec.append({'k': 'cmd', 't': t, 'v': 0.30 * d, 'w': 0.3})
                    rec.append({'k': 'look', 't': t, 'x': 0.19 * d, 'y': 0.02})
                t += DT
        rec.append(log(t, 'Reached the goal!', 'controller_server'))
        for i in range(60):              # rolls out in 0.4 s, then stands for 0.8 s
            truth(poses[-1], off + run_on * min(i / 20, 1.0), head)
            t += DT
    return rec


def way_out(rec):
    """The way out's verdicts [(verdict, text)], one for each part."""
    return [(v, text) for name, v, text in pp.report_parking(rec)[1] if name == 'way_out_outline']


def test_a_way_out_is_judged_against_its_own_clearance():
    # Backwards along the same path, 0.015 m beside it: inside 0.022 m, outside 0.012 m.
    for clearance, expected, code in (('0.022', 'PASS', 0), ('0.012', 'FAIL', 1)):
        rec = way_out_run(exit_plan(), 0.015, clearance=clearance)
        (verdict, text), = way_out(rec)
        assert verdict == expected, text
        assert 'sideways by up to 0.015 m, it has ' + clearance in text and 'base_link 0.015 m beside' in text, text
        assert exit_code(rec) == code, text


def test_a_way_out_counts_the_heading_error_at_the_outlines_ends():
    # 5 deg off the path: the front (0.237 m ahead) stands 0.0207 m to one side, the rear (0.066 m behind)
    # 0.0058 m to the other. With 0.010 m beside the path to the same side as the front: 0.031 m; to the
    # other side the two take from each other at the front (0.011 m) and add up at the rear (0.016 m).
    for offset, outline, expected in ((0.010, 0.031, 'FAIL'), (-0.010, 0.016, 'PASS')):
        (verdict, text), = way_out(way_out_run(exit_plan(), offset, 5.0))
        assert verdict == expected, text
        assert f'sideways by up to {outline:.3f} m' in text, text
        assert 'base_link 0.010 m beside the path at most, heading 5.0 deg off it' in text, text


def test_a_way_out_is_judged_over_its_forward_part_too():
    plan = exit_plan(cusp=True)
    good = way_out(way_out_run(plan))
    assert [v for v, _ in good] == ['PASS', 'PASS'], good
    assert 'part 0 (reverse)' in good[0][1] and 'part 1 (forward)' in good[1][1], good
    # On the path: the other part's poses beside the cusp are not taken for it.
    assert all('up to 0.000 m' in text and 'heading 0.0 deg' in text for _, text in good), good
    rec = way_out_run(plan, forward_offset=0.030)
    assert [v for v, _ in way_out(rec)] == ['PASS', 'FAIL'], way_out(rec)
    assert exit_code(rec) == 1
    # The forward part is missing from the recording.
    cut = max(r['t'] for r in rec if r['k'] == 'look' and r['x'] < 0) + 1.5
    rec = [r for r in rec if r['t'] < cut and (r['k'] != 'look' or r['x'] < 0)]
    assert [v for v, _ in way_out(rec)] == ['PASS', 'INCONCLUSIVE'], way_out(rec)
    assert exit_code(rec) == 3


def test_a_way_out_is_judged_until_the_rover_stands():
    rec = way_out_run(exit_plan(), 0.005, run_on=0.020)
    (verdict, text), = way_out(rec)
    assert verdict == 'FAIL' and 'sideways by up to 0.025 m' in text, text
    # Poses end with the last look-ahead point, or miss a second in between: seen inside, not shown.
    good = way_out_run(exit_plan(), 0.005)
    assert exit_code(good) == 0
    end = max(r['t'] for r in good if r['k'] == 'look')
    for gone in ((end, math.inf), (12.0, 13.0)):
        rec = [r for r in good if r['k'] != 'truth' or not gone[0] < r['t'] < gone[1]]
        assert way_out(rec)[0][0] == 'INCONCLUSIVE', way_out(rec)
        assert exit_code(rec) == 3


def test_the_outline_is_nav2s_footprint():
    params = os.path.join(HERE, '..', '..', '..', 'src', 'ackermann_nav2_bringup', 'config', 'nav2_params.yaml')
    with open(params) as fh:
        footprints = re.findall(r'^\s*footprint: "(.*)"', fh.read(), re.M)
    assert len(footprints) == 2, footprints
    for text in footprints:
        ahead = [x for x, _ in json.loads(text)]
        assert (max(ahead), min(ahead)) == (pp.OUTLINE_FRONT_M, -pp.OUTLINE_REAR_M), text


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
    short = [r for r in rec if r['t'] < 101.0] + [log(101.0, 'Reached the goal!', 'controller_server')]
    assert set(verdicts(short)[1]) == {'odometry', 'collision_check_stops'}
    assert exit_code(short) == 3


def test_odometry_over_a_piece_of_the_part_is_not_enough():
    # 0.2 s on the arc, where every sample gives the right ratio; the first 4.5 of 6 s; all but a hole
    # of 0.6 s; a hole of 0.4 s is none.
    good = forward_run(1.0, True)
    last = max(r['t'] for r in good if r['k'] == 'look')
    for kept, expected in ((lambda t: 103.0 < t < 103.2, 'INCONCLUSIVE'),
                           (lambda t: t < last - 1.5, 'INCONCLUSIVE'),
                           (lambda t: not 103.0 < t < 103.6, 'INCONCLUSIVE'),
                           (lambda t: not 103.0 < t < 103.4, 'PASS')):
        rec = [r for r in good if r['k'] != 'odom' or kept(r['t'])]
        _, v = verdicts(rec)
        assert v['yaw_rate_belongs_to_speed'][0] == expected, v
        assert (v['odometry'][0] if 'odometry' in v else 'PASS') == expected, v
        assert exit_code(rec) == (0 if expected == 'PASS' else 3), v
        n = sum(r['k'] == 'odom' for r in rec)
        said = int(re.search(r'(\d+) samples of ' + pp.ODOM_TOPIC, v['yaw_rate_belongs_to_speed'][1])[1])
        assert n - 5 <= said <= n, v     # the part ends with its last look-ahead point


def test_poses_or_drive_commands_over_a_piece_of_the_part_are_not_enough():
    for kind, names in (('truth', ('arc_curvature', 'arc_offset')), ('cmd', ('yaw_rate_belongs_to_speed',))):
        rec = [r for r in forward_run(1.0, True) if r['k'] != kind or not 101.5 < r['t'] < 102.5]
        _, v = verdicts(rec)
        assert all(v[n][0] == 'INCONCLUSIVE' for n in names), v
        assert exit_code(rec) == 3, kind


def test_no_collision_stop_needs_the_log():
    good = forward_run(1.0, True)
    # No line at all (the recorder's own remark is none), and /rosout lost while the rover drove.
    without = [r for r in good if r['k'] != 'log']
    for rec in (without, without + [log(101.0, 'no costmap record: no transform', 'recorder')]):
        _, v = verdicts(rec)
        assert v['collision_check_stops'][0] == 'INCONCLUSIVE', v
        assert 'no log line at all' in v['collision_check_stops'][1], v
        assert exit_code(rec) == 3
    rec = [r for r in good if r['k'] != 'log' or r['t'] < 101.0]
    assert verdicts(rec)[1]['collision_check_stops'][0] == 'INCONCLUSIVE'
    assert exit_code(rec) == 3
    # A stop that was seen stays a FAIL.
    assert verdicts(rec + [log(101.5, 'detected collision ahead!')])[1]['collision_check_stops'][0] == 'FAIL'


def test_a_part_without_its_plans_line_is_named():
    # A way out past its clearance whose line is lost: no verdict and exit code 0 until 2026-12-29.
    rec = way_out_run(exit_plan(), 0.030)
    assert exit_code(rec) == 1
    rec = [r for r in rec if r['k'] != 'log' or 'BayExit' not in r['text']]
    _, v = verdicts(rec)
    assert v['plan_line'][0] == 'INCONCLUSIVE' and 'part 0 (reverse)' in v['plan_line'][1], v
    assert exit_code(rec) == 3
    # The line of the way in just before it is not this plan's.
    rec.append(way_in_line(9.0, path()))
    assert verdicts(rec)[1]['plan_line'][0] == 'INCONCLUSIVE'
    # A way in without its line.
    rec = [r for r in forward_run(1.0, True) if 'BayParkingPath' not in r.get('text', '')]
    _, v = verdicts(rec)
    assert v['plan_line'][0] == 'INCONCLUSIVE' and 'part 0 (forward)' in v['plan_line'][1], v
    assert exit_code(rec) == 3


def slowed_to(rec):
    row = next(line for line in pp.report_parking(rec)[0] if line.startswith('   0 '))
    return row.split('|')[-1].strip()


def test_a_leftover_zero_command_is_not_the_monitor():
    good = forward_run(1.0, True) + [{'k': 'smooth', 't': 99.99 + i * 0.05, 'v': 0.30, 'w': 0.0} for i in range(140)]
    leftover = {'k': 'cmd', 't': 100.005, 'v': 0.0, 'w': 0.0}
    assert slowed_to(good + [leftover]) == '1.00'
    # A stop by the monitor while it drives counts, and so does one that never lets it start.
    assert slowed_to(good + [leftover, {'k': 'cmd', 't': 102.0, 'v': 0.0, 'w': 0.0}]) == '0.00'
    assert slowed_to([dict(r, v=0.0) if r['k'] == 'cmd' else r for r in good]) == '0.00'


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


def test_the_container_is_called_in_local_dds_mode():
    """in_session as it stands in parking_probe.sh, where .env.local (read by dc.sh) says tailscale."""
    with open(os.path.join(HERE, '..', '..', 'parking_probe.sh')) as fh:
        in_session = re.search(r'^in_session\(\) \{.*?^\}', fh.read(), re.M | re.S).group(0)
    with tempfile.TemporaryDirectory() as d:
        os.mkdir(os.path.join(d, 'lib'))
        with open(os.path.join(d, 'lib', 'dc.sh'), 'w') as fh:
            fh.write('export ROS_DDS_MODE=tailscale\ndcomp() { env | grep ^ROS_DDS_MODE=; }\n')
        r = subprocess.run(['bash', '-euc', f'SCRIPT_DIR={d} NAME=n DOMAIN=78 CT_OUT=o\n{in_session}\nin_session record'],
                           capture_output=True, text=True)
    assert r.stdout == 'ROS_DDS_MODE=local\n', r.stdout + r.stderr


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
