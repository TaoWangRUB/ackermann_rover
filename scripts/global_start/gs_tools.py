#!/usr/bin/env python3
"""The parts of the global course start measurements (openspec change add-global-course-start) that need
the dev container but no running simulator. scripts/global_start/run.py calls them:

  gs_tools.py align --db KEPT.db --samples samples.csv --out DIR      2.2: alignment.json, one VERDICT line
  gs_tools.py cut --db KEPT.db --samples samples.csv --out-db NEW.db  2.4: a map of one half of the loop
  gs_tools.py carried-setup --case NAME --out DIR                     2.11: scenario file and session options
  gs_tools.py recording --map A.db --other B.db --out DIR             2.10: B localized in A, offline
"""

import argparse
import json
import math
import os
import shutil
import sqlite3
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import gs_eval as ev  # noqa: E402

# Nodes a fit needs before it says anything about a map: with fewer than 20 a drive of 0.2 m per node
# (rtabmap_linear_update) has covered less than one straight (5 m would be 25).
MIN_NODES = 20
# One half of the loop: the drive from the start until it leaves the east half circle, which ends where the
# top straight begins (hall.yaml: at x 2.5, on the side y > 0).
CUT_X_M = 2.5

# 2.11 (tasks.md): where the session believes the rover starts, where it stands, and a lane goal far
# enough ahead of the believed place that the rover has to drive (m of route in the comment).
# hall route graph (course_map route_graph.py): node 214 (-1.119, 2.2) heading 180 deg, node 169
# (1.45, -2.2) heading 0 deg.
CASES = {
    'start_one_a': {'believed': {'place': 'start'}, 'stands': {'place': 'check_one_a'}, 'goal': {'place': 'goal_bays'}},
    'start_blind': {'believed': {'place': 'start'}, 'stands': {'place': 'check_blind'}, 'goal': {'place': 'goal_bays'}},
    'next_bay': {'believed': {'place': 'park_P1'}, 'stands': {'place': 'park_P2'}, 'goal': {'place': 'start'}, 'bay_parking': True},
    'opposite': {'believed': {'pose': [-1.1194, 2.2, 180.0]}, 'stands': {'pose': [1.45, -2.2, 0.0]}, 'goal': {'place': 'start'}},
    # Stands at goal_cross and knows it; then it is told stop_J2 and gets the goal 3 s later.
    'cross_half_metre': {'believed': {'place': 'goal_cross'}, 'told': {'place': 'stop_J2'}, 'stands': {'place': 'goal_cross'},
                         'goal': {'place': 'goal_bays'}, 'wait_s': 3.0},
}
GOAL_TIMEOUT_S = 180       # sim s, the scenario files' safety stop for a goal across the hall (lane_keep_lap)


def export_graph(db, work):
    """The optimised graph of a database, from a copy: the kept file is not opened."""
    copy = os.path.join(work, 'copy.db')
    shutil.copyfile(db, copy)
    subprocess.run(['rtabmap-export', '--poses', '--poses_format', '11', '--opt', '2', '--output_dir', work, '--output', 'graph', copy],
                   check=True, capture_output=True, text=True)
    os.remove(copy)
    return ev.read_graph(os.path.join(work, 'graph_poses.txt'))


def align(a):
    with tempfile.TemporaryDirectory(prefix='global_start_') as work:
        graph = export_graph(a.db, work)
    samples = [s for path in a.samples for s in ev.read_samples(path)]
    pairs = ev.pair_nodes(graph, samples)
    if len(pairs) < MIN_NODES:
        print(f'VERDICT alignment: INCONCLUSIVE: only {len(pairs)} of {len(graph)} nodes with a confirmed position (at least {MIN_NODES})')
        return 3
    r = {'db': a.db, 'samples': a.samples, 'nodes_in_graph': len(graph), **ev.alignment(pairs)}
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, 'alignment.json'), 'w', encoding='utf-8') as f:
        json.dump(r, f, indent=1)
    t, e, d = r['course_from_map'], r['truth_error'], r['against_true_fit']
    print(f'course <- map: x {t["x"]:.4f} m, y {t["y"]:.4f} m, yaw {t["yaw_deg"]:.3f} deg from {r["nodes"]} of {len(graph)} nodes')
    print(f'residual: RMS {r["residual_rms_m"]:.3f} m, max {r["residual_max_m"]:.3f} m')
    print(f'against Gazebo at the nodes: RMS {e["position_rms_m"]:.3f} m, max {e["position_max_m"]:.3f} m (node {e["position_max_node"]}), '
          f'yaw RMS {e["yaw_rms_deg"]:.2f} deg, max {e["yaw_max_deg"]:.2f} deg')
    print(f'against the fit on the true positions: {d["position_m"]:.3f} m at the middle of the map, {d["yaw_deg"]:+.3f} deg')
    # The probes judge a place within 0.5 m and 25 deg: a map bent as far as that cannot be judged with.
    ok = e['position_max_m'] < ev.PLACE_M / 2 and e['yaw_max_deg'] < ev.PLACE_DEG / 2
    print(f'VERDICT alignment: {"MEASURED" if ok else "FAIL"}: worst node {e["position_max_m"]:.3f} m and {e["yaw_max_deg"]:.1f} deg off; '
          f'the probes need less than half of their bar ({ev.PLACE_M / 2} m, {ev.PLACE_DEG / 2} deg)')
    return 0 if ok else 1


def stamps_of(db):
    c = sqlite3.connect(f'file:{db}?mode=ro', uri=True)
    try:
        return [r for r in c.execute('SELECT id, stamp FROM Node ORDER BY id')]
    finally:
        c.close()


def half_loop_end(samples):
    """Sim time at which the drive left the east half circle for the top straight, or None."""
    on_arc = False
    for s in samples:
        on_arc = on_arc or s['x'] > CUT_X_M
        if on_arc and s['y'] > 0.0 and s['x'] <= CUT_X_M:
            return s['t']
    return None


def cut(a):
    samples = [s for path in a.samples for s in ev.read_samples(path)]
    with tempfile.TemporaryDirectory(prefix='global_start_') as work:
        copy = os.path.join(work, 'copy.db')
        shutil.copyfile(a.db, copy)
        end = half_loop_end(samples)
        keep = [n for n, t in stamps_of(copy) if end is not None and t < end]
        if not keep:
            print('VERDICT cut: NOT RUN: the drive did not go round the east half circle, or no node before its end')
            return 3
        if os.path.exists(a.out_db):
            print(f'VERDICT cut: NOT RUN: {a.out_db} exists')
            return 3
        r = subprocess.run(['rtabmap-reprocess', '-stop', str(keep[-1]), copy, os.path.join(work, 'cut.db')], capture_output=True, text=True)
        if r.returncode or not os.path.exists(os.path.join(work, 'cut.db')):
            print(r.stdout[-1000:] + r.stderr[-1000:])
            print('VERDICT cut: NOT RUN: rtabmap-reprocess failed')
            return 3
        shutil.copyfile(os.path.join(work, 'cut.db'), a.out_db)
    print(f'VERDICT cut: PASS: {len(stamps_of(a.out_db))} nodes, the drive up to the end of the east half circle')
    return 0


def _course_pose(lay, spec):
    if 'place' in spec:
        return next(tuple(p.pose) for p in lay.places if p.name == spec['place'])
    x, y, yaw = spec['pose']
    return x, y, math.radians(yaw)


def carried_setup(case, out):
    """Writes carried_<case>.yaml into out; returns {scenario, session: [options], last_prior, goal_act}."""
    import yaml
    import gs_hall
    c = CASES[case]
    lay = gs_hall.layout('hall')
    x, y, yaw = _course_pose(lay, c['stands'])
    w = lay.course.sim_world_pose
    wx, wy, wyaw = ev.compose((w.x, w.y, w.yaw), (x, y, yaw))
    b = c['believed']
    start = f'place:{b["place"]}' if 'place' in b else 'pose:' + ','.join(f'{v:g}' for v in b['pose'])
    name = f'carried_{case}'
    story = []
    if 'told' in c:
        story += [{'act': 'told_a_wrong_place', 'action': {'set_position': {'position': c['told']}}},
                  {'act': 'wait', 'action': {'wait': c['wait_s']}}]
    story.append({'act': 'goal', 'action': {'acquire_position': c['goal']}, 'timeout_s': GOAL_TIMEOUT_S, 'expect': {'goal': 'aborted'}})
    scenario = {
        'format': 1, 'name': name, 'description': 'Made by scripts/global_start/gs_tools.py for add-global-course-start 2.11: the '
        'rover stands somewhere else than its start position says, and gets a lane goal.',
        'course': 'hall', 'session': {'lane_controller': 'frenet', 'course_markers': 'off', 'speed_profile': 'rover',
                                      'bay_parking': bool(c.get('bay_parking'))},
        'init': {'position': {'course': {'x': round(x, 4), 'y': round(y, 4), 'yaw_deg': round(math.degrees(yaw), 3)}}, 'otherwise': 'fail'},
        'story': story, 'expect': {'tilt_deg': 5}}
    os.makedirs(out, exist_ok=True)
    path = os.path.join(out, name + '.yaml')
    with open(path, 'w', encoding='utf-8') as f:
        yaml.safe_dump(scenario, f, sort_keys=False)
    options = ['--rover-speed', '--course-markers', 'off', '--marker-plates', 'off', '--start', 'none',
               f'--spawn={wx:.4f},{wy:.4f},{math.degrees(wyaw):.3f}', '--course-start', start]
    if c.get('bay_parking'):
        options.append('--bay-parking')
    return {'scenario': name + '.yaml', 'session': options, 'last_prior': 'told' in c, 'goal_act': 'goal'}


def recording(a):
    os.makedirs(a.out, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='global_start_') as work:
        shutil.copyfile(a.map, os.path.join(work, 'map.db'))
        shutil.copyfile(a.other, os.path.join(work, 'other.db'))
        # The notes' recipe (tasks.md 2.10): RGBD/OptimizeMaxError 5; the rest as in the map's database.
        # Only the first database gives parameters (rtabmap-reprocess --help).
        r = subprocess.run(['rtabmap-reprocess', '-loc_null', '-p', '--Mem/IncrementalMemory', 'false', '--Mem/InitWMWithAllNodes', 'true',
                            '--RGBD/OptimizeMaxError', a.optimize_max_error, f'{work}/map.db;{work}/other.db', f'{work}/out.db'],
                           capture_output=True, text=True)
        with open(os.path.join(a.out, 'reprocess.log'), 'w', encoding='utf-8') as f:
            f.write(r.stdout + r.stderr)
        loc, odom = (os.path.join(work, f'out_session_0_{k}.g2o') for k in ('loc', 'odom'))
        if r.returncode or not os.path.exists(loc):
            print(f'VERDICT recording: NOT RUN: rtabmap-reprocess failed ({a.out}/reprocess.log)')
            return 3
        res = ev.recording(r.stdout, ev.read_g2o(loc), ev.read_g2o(odom), [t for _, t in stamps_of(os.path.join(work, 'other.db'))])
    res.update(map=a.map, other=a.other, optimize_max_error=a.optimize_max_error)
    with open(os.path.join(a.out, 'result.json'), 'w', encoding='utf-8') as f:
        json.dump(res, f, indent=1)

    def n(v, unit):
        return '-' if v is None else f'{v:.2f} {unit}'
    print(f'matches: {res["matches"]} of {res["updates"]} updates over {res["duration_s"]:.1f} s; first after {n(res["first_match_s"], "s")}')
    print(f'consecutive matches against the odometry between them: median {n(res["off_median_m"], "m")}, {n(res["off_median_deg"], "deg")}; '
          f'largest {n(res["off_max_m"], "m")}, {n(res["off_max_deg"], "deg")}; {res["steps_outside_the_bar"]} beyond {ev.PLACE_M} m or {ev.PLACE_DEG} deg')
    print('VERDICT recording: MEASURED (no true pose: agreement with the odometry, not correctness)')
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='command', required=True)
    p = sub.add_parser('align')
    p.add_argument('--db', required=True)
    p.add_argument('--samples', action='append', required=True)
    p.add_argument('--out', required=True)
    p = sub.add_parser('cut')
    p.add_argument('--db', required=True)
    p.add_argument('--samples', action='append', required=True)
    p.add_argument('--out-db', required=True)
    p = sub.add_parser('carried-setup')
    p.add_argument('--case', choices=sorted(CASES), required=True)
    p.add_argument('--out', required=True)
    p = sub.add_parser('recording')
    p.add_argument('--map', required=True)
    p.add_argument('--other', required=True)
    p.add_argument('--out', required=True)
    p.add_argument('--optimize-max-error', default='5')
    a = ap.parse_args(argv)
    if a.command == 'carried-setup':
        print(json.dumps(carried_setup(a.case, a.out)))
        return 0
    return {'align': align, 'cut': cut, 'recording': recording}[a.command](a)


if __name__ == '__main__':
    sys.exit(main())
