"""The evaluations of the global course start probes (scripts/global_start/gs_eval.py) on made-up data
whose answer is known.

Run in the dev container with the workspace sourced (or anywhere: no ROS is used):
  python3 -m pytest scripts/tests/global_start"""

import math
import os
import random
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'global_start'))
import gs_eval as ev  # noqa: E402

A = (1.2, -0.7, math.radians(37.0))     # a made-up course <- map


def in_map(course_pose):
    """The map pose of a course pose, under the alignment A."""
    c, s = math.cos(A[2]), math.sin(A[2])
    dx, dy = course_pose[0] - A[0], course_pose[1] - A[1]
    return (c * dx + s * dy, -s * dx + c * dy, ev.wrap(course_pose[2] - A[2]))


def off_by(true, along, across, yaw_deg):
    return ev.compose(true, (along, across, math.radians(yaw_deg)))


def update(t, est=None, loop=0, prox=0, inliers=40):
    return {'t': t, 'ref': 100 + int(t), 'loop': loop, 'prox': prox, 'inliers': inliers,
            'base': None if est is None else in_map(est), 'odom_map': [0, 0, 0]}


TRUE = (2.0, 1.0, math.radians(150.0))


def trial(updates, truth=TRUE, **kw):
    return {'pose': 'p', 'trial': 1, 'truth': truth, 'truth_end': truth, 'tilt_deg': 0.1, 'window_s': 60.0,
            'startup_s': 4.0, 'updates': updates, **kw}


# -- one trial of a known error --------------------------------------------------------------------

def test_a_trial_of_a_known_error():
    est = off_by(TRUE, 0.12, -0.05, 4.0)
    r = ev.evaluate_trial(trial([update(0, off_by(TRUE, 3, 3, 90)), update(1, off_by(TRUE, 3, 3, 90)),
                                 update(2.5, est, loop=17)]), A)
    assert r['valid'] and r['found'] and not r['false_places']   # updates without a match do not count
    f = r['first']
    assert (f['t'], f['node'], f['kind'], f['inliers'], f['inside']) == (2.5, 17, 'loop', 40, True)
    assert (f['along_m'], f['across_m'], f['yaw_deg']) == pytest.approx((0.12, -0.05, 4.0), abs=1e-9)


@pytest.mark.parametrize('along, across, yaw, right', [
    (0.49, 0.0, 0.0, True), (0.51, 0.0, 0.0, False), (0.36, 0.36, 0.0, False), (0.0, 0.0, 24.9, True),
    (0.0, 0.0, -25.1, False), (0.0, 0.0, 180.0, False)])
def test_inside_half_a_metre_and_25_deg(along, across, yaw, right):
    r = ev.evaluate_trial(trial([update(1, off_by(TRUE, along, across, yaw), prox=5)]), A)
    assert r['matched_anywhere'] and r['found'] is right and r['first']['inside'] is right and bool(r['false_places']) is not right


def test_a_false_place_after_a_right_one_counts():
    r = ev.evaluate_trial(trial([update(1, TRUE, loop=5), update(2, off_by(TRUE, 2, 0, 0), loop=9)]), A)
    assert r['first']['inside'] and [m['node'] for m in r['false_places']] == [9]
    assert r['spread_m'] == pytest.approx(2.0)


def test_not_found_and_found_too_late():
    assert not ev.evaluate_trial(trial([update(1), update(59)]), A)['found']
    assert not ev.evaluate_trial(trial([update(1), update(61, TRUE, loop=4)]), A)['found']


@pytest.mark.parametrize('change, why', [
    ({'updates': []}, 'no /info'), ({'tilt_deg': 6.0}, 'leans'), ({'error': 'RTAB-Map ended'}, 'ended'),
    ({'truth_end': (2.02, 1.0, TRUE[2])}, 'moved'),
    ({'updates': [{**update(1, TRUE), 'landmark': 19}]}, 'marker'),
    ({'updates': [update(1), {**update(2), 'odom_map': [0.6, 0, 0]}]}, 'without a match')])
def test_a_trial_that_shows_nothing_is_not_counted(change, why):
    rec = {**trial([update(1, TRUE, loop=4)]), **change}
    r = ev.evaluate_trial(rec, A)
    assert not r['valid'] and why in r['why_invalid']
    res = ev.evaluate_trials([rec], A)
    assert (res['valid'], res['invalid'], res['found']) == (0, 1, 0)


def test_verdict():
    good = trial([update(1, TRUE, loop=4)])
    bad = trial([update(1, off_by(TRUE, 0, 0, 180), loop=4)])
    none = trial([update(1)])
    assert ev.verdict_false_places(ev.evaluate_trials([good] * 40 + [none] * 20, A))[0] == 'PASS'
    assert ev.verdict_false_places(ev.evaluate_trials([good] * 59, A))[0] == 'INCONCLUSIVE'
    assert ev.verdict_false_places(ev.evaluate_trials([good] * 59 + [bad], A))[0] == 'FAIL'
    res = ev.evaluate_trials([good, none, bad], A)
    # Found is inside the bar; the wrong match shows as a first match anywhere.
    assert (res['found'], res['matched_anywhere'], res['false_trials'], res['poses']['p']['found']) == (1, 2, 1, 1)
    assert '| p | 1 of 3 | 2 of 3 |' in ev.table(res)


def test_a_match_without_a_pose_makes_the_trial_invalid():
    """It may be a false place nobody can see: the trial is not one without a false place."""
    poseless = {**trial([update(1, TRUE, loop=4), update(2, loop=9), update(3, prox=8)]), 'pose': 'q'}
    r = ev.evaluate_trial(poseless, A)
    assert not r['valid'] and '2 updates name a matched node without a pose' in r['why_invalid'] and r['matches'] == 1
    good = trial([update(1, TRUE, loop=4)])
    res = ev.evaluate_trials([good, poseless], A)
    assert (res['valid'], res['invalid'], res['matches_without_pose']) == (1, 1, 2)
    assert ev.verdict_false_places(res, 2)[0] == 'INCONCLUSIVE'
    assert 'Updates that name a matched node without a pose: 2 ' in ev.table(res)
    assert 'without a pose' not in ev.table(ev.evaluate_trials([good], A))
    # A false place beside it stays a FAIL.
    bad = trial([update(1, off_by(TRUE, 2, 0, 0), loop=4), update(2, loop=9)])
    assert ev.verdict_false_places(ev.evaluate_trials([bad], A))[0] == 'FAIL'


@pytest.mark.parametrize('change, why', [
    ({'error': 'RTAB-Map ended by itself (exit -11)'}, 'ended by itself'),
    ({'updates': [update(1, off_by(TRUE, 8.8, 0, 180), loop=29), {**update(2), 'odom_map': [0.6, 0, 0]}]}, 'without a match'),
    ({'tilt_deg': 6.0}, 'leans')])
def test_a_false_place_in_a_trial_that_is_not_counted_is_a_fail(change, why):
    bad = {**trial([update(1, off_by(TRUE, 8.8, 0, 180), loop=29)]), 'pose': 'q', 'trial': 4, **change}
    res = ev.evaluate_trials([trial([update(1, TRUE, loop=4)])] * 60 + [bad], A)
    assert (res['valid'], res['invalid'], res['false_trials']) == (60, 1, 1)
    verdict, text = ev.verdict_false_places(res)
    assert verdict == 'FAIL' and '1 of 61 trials' in text and 'q trial 4 (8.80 m, 180 deg off; else not counted: ' in text and why in text
    row = next(line for line in ev.table(res).splitlines() if line.startswith('| q |'))
    assert row.startswith('| q | 0 of 0 | 0 of 0 |') and row.endswith('| 1 (1 in invalid trials) | 1 |')
    assert ev.verdict_false_places(ev.evaluate_trials([bad], A))[0] == 'FAIL'      # not "0 false places"


def test_the_way_to_the_first_match():
    path = [[t, 2.0 + 0.3 * t, 1.0, 0.0] for t in range(7)]
    rec = trial([update(0), update(2.5, (2.75, 1.0, 0.0), loop=3)], truth=(2.0, 1.0, 0.0), truth_at=path,
                truth_end=(3.8, 1.0, 0.0))
    r = ev.evaluate_trial(rec, A)
    assert r['valid'] and r['driven_m'] == pytest.approx(0.75)
    assert r['first']['along_m'] == pytest.approx(0.0, abs=1e-9)


# -- alignment -------------------------------------------------------------------------------------

def loop_poses(n=40):
    """Poses round an oval, 0.5 m apart or so."""
    out = []
    for i in range(n):
        a = 2 * math.pi * i / n
        out.append((3.0 * math.cos(a), 2.0 * math.sin(a), ev.wrap(a + math.pi / 2)))
    return out


def test_fit_finds_a_known_transform():
    course = loop_poses()
    fit = ev.rigid_fit([in_map(p) for p in course], course)
    assert fit == pytest.approx(A, abs=1e-9)
    with pytest.raises(ValueError):
        ev.rigid_fit([(1, 1)] * 5, [(2, 2)] * 5)


def samples_and_graph(offset_across=0.0):
    """A drive round the oval with 20 Hz samples and one node between two of them each 0.5 s; the
    stack's own position is off to the left of the truth by offset_across."""
    samples, graph = [], []
    for i in range(1000):
        a = 2 * math.pi * i / 1000
        x, y, yaw = 3.0 * math.cos(a), 2.0 * math.sin(a), ev.wrap(math.atan2(2.0 * math.cos(a), -3.0 * math.sin(a)))
        samples.append({'t': 0.05 * i, 'x': x, 'y': y, 'yaw': yaw, 'state': 'confirmed', 'act': 'a',
                        'est': (x - math.sin(yaw) * offset_across, y + math.cos(yaw) * offset_across)})
    for k, i in enumerate(range(0, 990, 10)):
        a, b = samples[i], samples[i + 1]
        mid = ((a['x'] + b['x']) / 2, (a['y'] + b['y']) / 2, ev.wrap(a['yaw'] + ev.wrap(b['yaw'] - a['yaw']) / 2))
        graph.append((k + 1, a['t'] + 0.025, in_map(mid)))
    return samples, graph


def test_alignment_of_a_perfect_map():
    samples, graph = samples_and_graph()
    a = ev.alignment(ev.pair_nodes(graph, samples))
    assert ev.transform_of(a) == pytest.approx(A, abs=1e-6)
    assert a['nodes'] == 99 and a['residual_max_m'] < 1e-6
    assert a['truth_error']['position_max_m'] < 1e-6 and a['truth_error']['yaw_max_deg'] < 1e-4


def test_alignment_residual_of_one_bent_node():
    samples, graph = samples_and_graph()
    node, stamp, p = graph[30]
    graph[30] = (node, stamp, (p[0] + 0.30, p[1], p[2]))
    a = ev.alignment(ev.pair_nodes(graph, samples))
    assert a['residual_max_m'] == pytest.approx(0.30, abs=0.01)
    assert a['residual_rms_m'] == pytest.approx(0.30 / math.sqrt(99), abs=0.005)
    assert a['truth_error']['position_max_node'] == node


def test_alignment_error_against_the_truth():
    # The stack stands 1 degree turned and 5 cm off: the fit follows the stack, the truth shows it.
    samples, graph = samples_and_graph()
    turn = (0.05, 0.0, math.radians(1.0))
    for s in samples:
        s['est'] = ev.compose(turn, (*s['est'], 0.0))[:2]
    a = ev.alignment(ev.pair_nodes(graph, samples))
    assert a['residual_max_m'] < 1e-6
    assert a['against_true_fit']['yaw_deg'] == pytest.approx(1.0, abs=1e-6)
    assert a['against_true_fit']['position_m'] == pytest.approx(0.05, abs=1e-3)
    assert a['truth_error']['yaw_rms_deg'] == pytest.approx(1.0, abs=1e-6)


def test_only_confirmed_nodes_inside_the_samples_count():
    samples, graph = samples_and_graph()
    for s in samples[:200]:
        s['state'] = 'unconfirmed'
    del samples[400:420]                       # a gap of 1 s in the samples
    pairs = ev.pair_nodes(graph + [(500, 1e4, (0, 0, 0))], samples)
    nodes = {p['node'] for p in pairs}
    assert not nodes & set(range(1, 21))       # stamps before 10 s
    assert not nodes & {41, 42} and {40, 43} <= nodes and 500 not in nodes


def test_read_samples_and_graph(tmp_path):
    p = tmp_path / 'samples.csv'
    p.write_text('t,act,x,y,yaw_deg,state,est_along,est_across,goal\n'
                 '1.0,lap,2.0,1.0,90.0,confirmed,0.10,0.20,executing\n'
                 '1.1,lap,2.0,1.0,90.0,unknown,,,\n')
    a, b = ev.read_samples(str(p))
    assert a['est'] == pytest.approx((1.8, 1.1)) and b['est'] is None and b['state'] == 'unknown'
    g = tmp_path / 'poses.txt'
    g.write_text('#timestamp x y z qx qy qz qw id\n5.5 1 2 0 0 0 0.7071068 0.7071068 7\n0 3 3 0 0 0 0 1 -12\n')
    (node, stamp, pose), = ev.read_graph(str(g))
    assert (node, stamp) == (7, 5.5) and pose == pytest.approx((1, 2, math.pi / 2))


# -- before the first match, load, carried, recordings ---------------------------------------------

def test_before_the_first_match():
    # map -> odom from an earlier session puts the rover 2 m ahead of where it is.
    odom_base = (0.5, 0.0, 0.0)
    est_map = in_map(off_by(TRUE, 2.0, 0.0, 0.0))
    c, s = math.cos(est_map[2]), math.sin(est_map[2])
    mo = [est_map[0] - c * 0.5, est_map[1] - s * 0.5, est_map[2]]
    rec = trial([update(0), update(1), update(5, TRUE, loop=3)], odom_base=odom_base,
                tf_map_odom=[[0.2, *mo], [1.2, *mo], [5.1, 0, 0, 0]])
    b = ev.before_match(rec, A)
    assert b['matched'] and b['map_to_odom_sent'] and b['messages'] == 2 and b['updates_before_match'] == 2
    assert b['error_along_m'] == pytest.approx(2.0) and not b['would_be_right'] and b['changed_m'] == 0.0
    assert not ev.before_match(trial([update(0)], odom_base=odom_base, tf_map_odom=[]), A)['map_to_odom_sent']


def test_load():
    s = [{'t': 10.0 + i, 'procs': {'rtabmap': {'cpu_s': 5.0 + 0.5 * i + (0.3 if i >= 5 else 0.0), 'rss_mb': 400 + i}}}
         for i in range(11)]
    s[3]['procs']['late'] = {'cpu_s': 1.0, 'rss_mb': 10}
    r = ev.load(s)
    assert r['rtabmap']['cpu_mean_pct'] == pytest.approx(53.0)
    assert r['rtabmap']['cpu_max_pct'] == pytest.approx(80.0) and r['rtabmap']['rss_max_mb'] == 410
    assert r['late']['cpu_mean_pct'] is None
    log = ('[rtabmap-12] [INFO] [1798287516.087] [rtabmap]: rtabmap (1): Rate=1.00s, Limit=0.000s, Conversion=0.0023s, '
           'RTAB-Map=0.0276s, Maps update=0.0001s pub=0.0006s delay=0.0580s (local map=3, WM=1)\nother RTAB-Map=9s\n')
    assert ev.update_times_ms(log) == pytest.approx([27.6])


LOG = '''[course_localizer-9] [INFO] [1000.500] [course_localizer]: prior from place start: x=-2.300 y=-2.200 yaw=0.00 deg
[course_localizer-9] [INFO] [1003.750] [course_localizer]: course position confirmed: lines
[course_localizer-9] [WARN] [1050.000] [course_localizer]: course position unknown: lines disagree
'''


def test_carried():
    events = ev.localizer_events(LOG)
    assert [e['event'] for e in events] == ['prior', 'confirmed', 'unknown']
    samples = [{'t': 0.1 * i, 'x': 0.03 * i, 'y': 0.0, 'yaw': 0.0, 'act': 'go' if i >= 10 else 'before',
                'state': 'confirmed' if i < 60 else 'unknown', 'est': (0.03 * i + 2.4, 0.0)} for i in range(80)]
    r = ev.carried(samples, events, 'go')
    assert r['confirmed'] and r['time_to_confirmation_s'] == pytest.approx(3.25)
    assert r['confirmed_at_goal'] and r['take_back_m'] == pytest.approx(1.5) and r['driven_m'] == pytest.approx(2.07)
    assert r['position_error_while_confirmed_m'] == pytest.approx(2.4) and not r['confirmed_again']
    again = ev.localizer_events(LOG + '[INFO] [1060.0] [course_localizer]: prior from initial pose: x=1 y=1 yaw=0 deg\n')
    assert not ev.carried(samples, again, 'go', last_prior=True)['confirmed']
    none = ev.carried([], ev.localizer_events(LOG.splitlines()[0]), 'go')
    assert not none['confirmed'] and none['driven_m'] is None and none['take_back_m'] is None


def test_carried_says_whether_the_wrong_position_was_given():
    start = ev.localizer_events(LOG)
    assert ev.carried([], start, 'go')['prior_given'] and not ev.carried([], start[1:], 'go')['prior_given']
    # The position told later is missing: the start's own prior and its confirmation are not it.
    told = ev.carried([], start, 'go', last_prior=True)
    assert not told['prior_given'] and not told['confirmed']


DB = '/workspace/.rtabmap/kept/hall_a.db'
SAVING = '[rtabmap-11] rtabmap: Saving database/long-term memory... (located at %s)\r\n' % DB
SAVED = '[rtabmap-11] rtabmap: Saving database/long-term memory...done! (located at %s, 119 MB)\r\n' % DB
FINISHED = '[INFO] [rtabmap-11]: process has finished cleanly [pid 3022819]\r\n'
# log/scenario_checks/grip/session_S1_logs/sim.log: killed 5 s after its SIGTERM, still writing.
KILLED = ("[ERROR] [rtabmap-11]: process[rtabmap-11] failed to terminate '10.0' seconds after receiving 'SIGTERM', escalating to 'SIGKILL'\r\n"
          "[ERROR] [rtabmap-11]: process has died [pid 3022819, exit code -9, cmd '/opt/ros/jazzy/lib/rtabmap_slam/rtabmap --ros-args'].\r\n")


@pytest.mark.parametrize('log, why', [
    (SAVING + SAVED + FINISHED, ''), (SAVING + KILLED, 'exit code -9] (killed'), (SAVING + SAVED + KILLED, 'exit code -9'),
    (SAVING, 'no "Saving database ... done!"'), (FINISHED, 'no "Saving database ... done!"'), (SAVED, 'how RTAB-Map ended'), ('', 'no "Saving'),
    ((SAVING + SAVED + FINISHED).replace('hall_a', 'other'), 'hall_a.db')])
def test_the_end_of_a_mapping_session(log, why):
    got = ev.unclean_end('[INFO] [rtabmap-11]: process started with pid [3022819]\r\n' + log, DB)
    assert (got == '') if not why else why in got


def test_consecutive_matches_against_the_odometry():
    odom = [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (2.0, 0.0, math.radians(10))]
    maps = [ev.compose((5.0, 5.0, 1.0), o) for o in odom]
    maps[2] = ev.compose(maps[2], (0.0, 0.3, math.radians(2)))
    r = ev.consecutive([{'t': i, 'map': m, 'odom': o} for i, (m, o) in enumerate(zip(maps, odom))])
    assert (r[0]['off_m'], r[0]['off_deg'], r[0]['odom_m']) == pytest.approx((0.0, 0.0, 1.0), abs=1e-9)
    assert (r[1]['off_m'], r[1]['off_deg']) == pytest.approx((0.3, 2.0), abs=1e-6)


def test_a_recording_localized_in_another(tmp_path):
    log = ('Processed 1/3 nodes [id=32 map=1 opt_graph=1]... 791ms\n'
           'Processed 2/3 nodes [id=33 map=1 opt_graph=38]... 454ms Loop on 2 [0]\n'
           'Processed 3/3 nodes [id=34 map=1 opt_graph=38]... 454ms Prox on 3 [0]\n')
    assert ev.reprocess_matches(log) == [(32, None), (33, 2), (34, 3)]
    g = tmp_path / 'x.g2o'
    g.write_text('PARAMS_SE3OFFSET 0 0 0 0 0 0 0 1\nVERTEX_SE3:QUAT 33 1 2 0 0 0 0 1\nEDGE_SE3:QUAT 33 34 0 0\n')
    assert ev.read_g2o(str(g)) == {33: (1.0, 2.0, 0.0)}
    odom = {32: (0, 0, 0), 33: (1.0, 0, 0), 34: (2.0, 0, 0)}
    r = ev.recording(log, {32: (0, 0, 0), 33: (5.0, 5.0, 0.0), 34: (6.0, 5.6, 0.0)}, odom, [100.0, 101.5, 102.5])
    assert (r['updates'], r['matches'], r['first_match_s'], r['steps_outside_the_bar']) == (3, 2, 1.5, 1)
    assert r['off_max_m'] == pytest.approx(0.6)
    with pytest.raises(ValueError):
        ev.recording(log, {}, odom, [1.0])


def test_percentile():
    v = [random.Random(1).random() for _ in range(1)]
    assert ev.percentile(v, 95) == v[0] and ev.percentile([], 50) is None
    assert ev.percentile([4, 1, 3, 2], 50) == 2.5
