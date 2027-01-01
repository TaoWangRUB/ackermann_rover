#!/usr/bin/env python3
"""The evaluations of the global course start probes (openspec change add-global-course-start,
tasks 1.4 and 2.1 to 2.11): pure functions on recorded data, no ROS and no simulator. Unit tests on
made-up data with known answers: scripts/tests/global_start/test_gs_eval.py.

Poses are (x, y, yaw) in m and rad. "course" is the course frame, "map" RTAB-Map's. A trial record is
what gs_probe.py writes, one JSON object per trial:
  pose, trial      name of the pose and the trial's number (from 1)
  truth            Gazebo's base_link in the course at the start of the trial, truth_end at its end
  tilt_deg         largest roll or pitch at the start and the end
  window_s         how long the trial waited for a match, sim s
  startup_s        wall s from RTAB-Map's start to its first /info (null: none came)
  updates          every /info: t (sim s since the first one), ref, loop (matched node, 0 none),
                   prox (matched node by proximity, 0 none), landmark (a marker in view, 0 none),
                   inliers, base [x, y, yaw] = RTAB-Map's
                   base_link in the map after the update, odom_map [x, y, yaw] = map -> odom
  truth_at         optional [[t, x, y, yaw], ...]: the truth while the rover was moved (2.6)
"""

import csv
import json
import math
import re
from typing import Dict, List, Optional, Sequence, Tuple

Pose = Tuple[float, float, float]

# The place is right when base_link is inside both: design.md's bar for a prior ("inside 0.5 m and
# 25 deg", tasks.md 2.3).
PLACE_M = 0.5
PLACE_DEG = 25.0
# O3 (lead, 2026-12-28): no false place in 60 standing trials; a cold start may take 60 s.
TRIALS_WANTED = 60
WINDOW_S = 60.0
# A standing trial counts only when the rover stood: the runner's limit for "standing"
# (drive_and_stop.yaml moved_m 0.01) and its upright check (tilt_deg 5).
MOVED_M = 0.01
TILT_DEG = 5.0
# map -> odom moving by more than a right place may be off, in an update that names no match, means the
# position came from something the record does not show (seen on 2026-12-28 with a database made with
# markers: RTAB-Map took RGBD/MarkerDetection from the database and corrected on a marker).
JUMP_M = PLACE_M


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def compose(a: Sequence[float], b: Sequence[float]) -> Pose:
    """a * b: the pose b, given in a's frame, in the frame a is given in."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2])


def error_at_base(est: Sequence[float], true: Sequence[float]) -> Tuple[float, float, float]:
    """(along, across, yaw) of the estimate against the truth, in the true base_link: + ahead of it,
    + left of it (m), + turned left (deg)."""
    dx, dy = est[0] - true[0], est[1] - true[1]
    c, s = math.cos(true[2]), math.sin(true[2])
    return c * dx + s * dy, -s * dx + c * dy, math.degrees(wrap(est[2] - true[2]))


def inside(err: Sequence[float]) -> bool:
    return math.hypot(err[0], err[1]) <= PLACE_M and abs(err[2]) <= PLACE_DEG


def percentile(values: Sequence[float], p: float) -> Optional[float]:
    """Linear between the sorted values; None without one."""
    v = sorted(values)
    if not v:
        return None
    k = (len(v) - 1) * p / 100.0
    lo = int(math.floor(k))
    hi = min(lo + 1, len(v) - 1)
    return v[lo] + (v[hi] - v[lo]) * (k - lo)


def rms(values: Sequence[float]) -> float:
    return math.sqrt(sum(v * v for v in values) / len(values))


# -- 2.2 alignment ---------------------------------------------------------------------------------

def rigid_fit(source: Sequence[Sequence[float]], target: Sequence[Sequence[float]]) -> Pose:
    """The transform T (target <- source) that puts the source points on the target points with the
    least squared distance: rotation from the summed cross and dot products about the means."""
    if len(source) != len(target) or len(source) < 2:
        raise ValueError('a fit needs at least two pairs of points')
    n = len(source)
    sx, sy = sum(p[0] for p in source) / n, sum(p[1] for p in source) / n
    tx, ty = sum(p[0] for p in target) / n, sum(p[1] for p in target) / n
    dot = cross = 0.0
    for p, q in zip(source, target):
        ax, ay, bx, by = p[0] - sx, p[1] - sy, q[0] - tx, q[1] - ty
        dot += ax * bx + ay * by
        cross += ax * by - ay * bx
    if math.hypot(dot, cross) < 1e-9:
        raise ValueError('the points do not say a direction (all in one place)')
    yaw = math.atan2(cross, dot)
    c, s = math.cos(yaw), math.sin(yaw)
    return tx - (c * sx - s * sy), ty - (s * sx + c * sy), yaw


def read_samples(path: str) -> List[dict]:
    """samples.csv of a scenario run (driving_scenarios report.py): t, truth (x, y, yaw rad), state and
    the stack's own course position est (x, y; None without one), rebuilt from its error in the
    true base_link."""
    out = []
    with open(path, encoding='utf-8', newline='') as f:
        for r in csv.DictReader(f):
            x, y, yaw = float(r['x']), float(r['y']), math.radians(float(r['yaw_deg']))
            est = None
            if r['est_along'] and r['est_across']:
                a, b = float(r['est_along']), float(r['est_across'])
                est = (x + math.cos(yaw) * a - math.sin(yaw) * b, y + math.sin(yaw) * a + math.cos(yaw) * b)
            out.append({'t': float(r['t']), 'x': x, 'y': y, 'yaw': yaw, 'state': r['state'], 'est': est,
                        'act': r.get('act', ''), 'goal': r.get('goal', '')})
    return out


def read_graph(path: str) -> List[Tuple[int, float, Pose]]:
    """[(node id, stamp, pose in the map)] from `rtabmap-export --poses --poses_format 11 --opt 2`.
    Landmarks (negative ids, no stamp) are left out."""
    out = []
    with open(path, encoding='utf-8') as f:
        for line in f:
            if line.startswith('#') or not line.strip():
                continue
            v = [float(x) for x in line.split()]
            if v[8] <= 0:
                continue
            qx, qy, qz, qw = v[4:8]
            out.append((int(v[8]), v[0], (v[1], v[2], math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)))))
    return out


# Two samples are 0.05 s apart (runner SAMPLE_PERIOD_S); a node between samples farther apart than
# four of them has no known pose.
SAMPLE_GAP_S = 0.2


def pair_nodes(graph, samples) -> List[dict]:
    """The nodes whose stamp lies between two samples that were both confirmed: node, pose in the
    map, the stack's course position and the truth, both interpolated at the node's stamp."""
    pairs, i = [], 0
    samples = sorted(samples, key=lambda s: s['t'])
    for node, stamp, pose in sorted(graph, key=lambda g: g[1]):
        while i + 1 < len(samples) and samples[i + 1]['t'] < stamp:
            i += 1
        if i + 1 >= len(samples):
            break
        a, b = samples[i], samples[i + 1]
        if not a['t'] <= stamp <= b['t'] or b['t'] - a['t'] > SAMPLE_GAP_S:
            continue
        if a['state'] != 'confirmed' or b['state'] != 'confirmed' or a['est'] is None or b['est'] is None:
            continue
        k = (stamp - a['t']) / (b['t'] - a['t']) if b['t'] > a['t'] else 0.0
        pairs.append({
            'node': node, 'map': pose,
            'est': tuple(a['est'][j] + k * (b['est'][j] - a['est'][j]) for j in (0, 1)),
            'truth': (a['x'] + k * (b['x'] - a['x']), a['y'] + k * (b['y'] - a['y']),
                      wrap(a['yaw'] + k * wrap(b['yaw'] - a['yaw'])))})
    return pairs


def alignment(pairs: Sequence[dict]) -> dict:
    """course <- map fitted on the stack's own confirmed positions, its residuals, and its error
    against the truth: at every node (the map pose put into the course, against Gazebo) and as a
    transform (against the fit on the true positions, at the middle of the nodes)."""
    maps = [p['map'] for p in pairs]
    fit = rigid_fit(maps, [p['est'] for p in pairs])
    res = [math.hypot(q[0] - p['est'][0], q[1] - p['est'][1]) for p in pairs for q in [compose(fit, p['map'])]]
    errs = [error_at_base(compose(fit, p['map']), p['truth']) for p in pairs]
    dist = [math.hypot(e[0], e[1]) for e in errs]
    true_fit = rigid_fit(maps, [p['truth'] for p in pairs])
    n = len(pairs)
    mid = (sum(m[0] for m in maps) / n, sum(m[1] for m in maps) / n, 0.0)
    a, b = compose(fit, mid), compose(true_fit, mid)
    worst = max(range(n), key=lambda i: dist[i])
    return {
        'course_from_map': {'x': fit[0], 'y': fit[1], 'yaw_deg': math.degrees(fit[2])},
        'nodes': n,
        'residual_rms_m': rms(res), 'residual_max_m': max(res),
        'truth_error': {'position_rms_m': rms(dist), 'position_max_m': dist[worst],
                        'position_max_node': pairs[worst]['node'],
                        'yaw_rms_deg': rms([e[2] for e in errs]), 'yaw_max_deg': max(abs(e[2]) for e in errs)},
        'against_true_fit': {'position_m': math.hypot(a[0] - b[0], a[1] - b[1]),
                             'yaw_deg': math.degrees(wrap(fit[2] - true_fit[2]))},
    }


def transform_of(align: dict) -> Pose:
    t = align['course_from_map']
    return t['x'], t['y'], math.radians(t['yaw_deg'])


# -- 2.3, 2.4, 2.6 cold start ----------------------------------------------------------------------

def truth_when(rec: dict, t: float) -> Pose:
    """The truth at t: the trial's own for a standing rover, else interpolated from truth_at."""
    path = rec.get('truth_at')
    if not path:
        return tuple(rec['truth'])
    if t <= path[0][0]:
        return tuple(path[0][1:4])
    for a, b in zip(path, path[1:]):
        if t <= b[0]:
            k = (t - a[0]) / (b[0] - a[0]) if b[0] > a[0] else 1.0
            return (a[1] + k * (b[1] - a[1]), a[2] + k * (b[2] - a[2]), wrap(a[3] + k * wrap(b[3] - a[3])))
    return tuple(path[-1][1:4])


def driven_until(rec: dict, t: float) -> float:
    """Path of the true base_link from the start of the trial to t."""
    path = rec.get('truth_at') or []
    d, last = 0.0, None
    for p in path:
        if last is not None:
            if p[0] > t:
                q = truth_when(rec, t)
                return d + math.hypot(q[0] - last[1], q[1] - last[2])
            d += math.hypot(p[1] - last[1], p[2] - last[2])
        last = p
    return d


def unexplained(updates: Sequence[dict]) -> str:
    """Why the record cannot say where the position came from; '' when it can."""
    if any(u.get('landmark') for u in updates):
        return 'RTAB-Map used a marker (made with markers? the probes need a map and a hall without)'
    last = None
    for u in updates:
        now = u.get('odom_map')
        if now is not None:
            if last is not None and not (u['loop'] or u['prox']) and math.hypot(now[0] - last[0], now[1] - last[1]) > JUMP_M:
                return f'map -> odom jumped at {u["t"]:.1f} s without a match'
            last = now
    return ''


def evaluate_trial(rec: dict, course_from_map: Pose) -> dict:
    """One trial: valid or not and why; the first match within the window, at whatever place
    (matched_anywhere); found: that first match is inside the bar; every false place."""
    out = {'pose': rec['pose'], 'trial': rec['trial'], 'startup_s': rec.get('startup_s'), 'valid': True,
           'why_invalid': '', 'found': False, 'matched_anywhere': False, 'false_places': []}
    moved = math.hypot(rec['truth_end'][0] - rec['truth'][0], rec['truth_end'][1] - rec['truth'][1])
    if rec.get('error'):
        out.update(valid=False, why_invalid=rec['error'])
    elif not rec['updates']:
        out.update(valid=False, why_invalid='RTAB-Map sent no /info')
    elif rec['tilt_deg'] > TILT_DEG:
        out.update(valid=False, why_invalid=f'the rover leans {rec["tilt_deg"]:.1f} deg')
    elif not rec.get('truth_at') and moved > MOVED_M:
        out.update(valid=False, why_invalid=f'the rover moved {moved:.3f} m while it should stand')
    elif unexplained(rec['updates']):
        out.update(valid=False, why_invalid=unexplained(rec['updates']))
    # A match nobody can judge: it may be a false place.
    out['matches_without_pose'] = sum(1 for u in rec['updates'] if (u['loop'] or u['prox']) and u['base'] is None)
    if out['valid'] and out['matches_without_pose']:
        out.update(valid=False, why_invalid=f'{out["matches_without_pose"]} updates name a matched node without a pose')
    matches = []
    for u in rec['updates']:
        if (u['loop'] or u['prox']) and u['base'] is not None:
            err = error_at_base(compose(course_from_map, u['base']), truth_when(rec, u['t']))
            matches.append({'t': u['t'], 'ref': u.get('ref'), 'node': u['loop'] or u['prox'],
                            'kind': 'loop' if u['loop'] else 'proximity', 'inliers': u.get('inliers'),
                            'along_m': err[0], 'across_m': err[1], 'yaw_deg': err[2], 'inside': inside(err)})
    # Every match counts for false places, whenever it came: a gate would have seen it.
    out['false_places'] = [m for m in matches if not m['inside']]
    out['matches'] = len(matches)
    first = matches[0] if matches and matches[0]['t'] <= rec['window_s'] else None
    if first:
        out.update(matched_anywhere=True, found=first['inside'], first=first, driven_m=driven_until(rec, first['t']))
    # Agreement of the matches with each other (for the gate's N): spread round the first one.
    if len(matches) > 1:
        out['spread_m'] = max(math.hypot(m['along_m'] - matches[0]['along_m'], m['across_m'] - matches[0]['across_m'])
                              for m in matches)
    return out


def evaluate_trials(records: Sequence[dict], course_from_map: Pose) -> dict:
    """All trials, and per pose. Only a valid trial counts as a trial, as found and as matched; a false
    place counts in every trial (false_trials), for no reason to leave a trial out undoes it."""
    trials = [evaluate_trial(r, course_from_map) for r in records]
    poses: Dict[str, dict] = {}
    for t in trials:
        p = poses.setdefault(t['pose'], {'trials': 0, 'invalid': 0, 'found': 0, 'matched_anywhere': 0,
                                         'false_places': 0, 'false_places_in_invalid': 0, 'times_s': [],
                                         'along_m': [], 'across_m': [], 'yaw_deg': [], 'driven_m': []})
        p['false_places'] += 1 if t['false_places'] else 0
        if not t['valid']:
            p['invalid'] += 1
            p['false_places_in_invalid'] += 1 if t['false_places'] else 0
            continue
        p['trials'] += 1
        p['found'] += 1 if t['found'] else 0
        if t['matched_anywhere']:
            p['matched_anywhere'] += 1
            p['times_s'].append(t['first']['t'])
            p['driven_m'].append(t['driven_m'])
            for k in ('along_m', 'across_m', 'yaw_deg'):
                p[k].append(t['first'][k])
    valid = [t for t in trials if t['valid']]
    return {'trials': trials, 'poses': poses, 'valid': len(valid), 'invalid': len(trials) - len(valid),
            'found': sum(t['found'] for t in valid), 'matched_anywhere': sum(t['matched_anywhere'] for t in valid),
            'false_trials': sum(1 for t in trials if t['false_places']),
            'matches_without_pose': sum(t['matches_without_pose'] for t in trials)}


def false_place_text(t: dict) -> str:
    """A trial with a false place, for the verdict: which, how far off, and why it was not counted if so."""
    m = max(t['false_places'], key=lambda f: math.hypot(f['along_m'], f['across_m']))
    return (f'{t["pose"]} trial {t["trial"]} ({math.hypot(m["along_m"], m["across_m"]):.2f} m, {abs(m["yaw_deg"]):.0f} deg off'
            + ('' if t['valid'] else f'; else not counted: {t["why_invalid"]}') + ')')


def verdict_false_places(res: dict, wanted: int = TRIALS_WANTED, pose_set: Optional[str] = None) -> Tuple[str, str]:
    """O3's bar: one false place in any trial, valid or not, is a FAIL at once; PASS needs the wanted
    number of valid trials without one, and for the set cold a match in one of them at least: without any,
    nothing could be false. (For half_map no match is the right outcome.)"""
    if res['false_trials']:
        return 'FAIL', (f'{res["false_trials"]} of {len(res["trials"])} trials gave a false place ({res["valid"]} valid): '
                        + ', '.join(false_place_text(t) for t in res['trials'] if t['false_places']))
    if res['valid'] < wanted:
        return 'INCONCLUSIVE', (f'0 false places, but only {res["valid"]} valid trials of {wanted}, '
                                f'{res["matched_anywhere"]} of them with a match')
    return ('INCONCLUSIVE' if pose_set == 'cold' and not res['matched_anywhere'] else 'PASS',
            f'0 false places in {res["valid"]} trials, {res["matched_anywhere"]} of them with a match')


def largest(values: Sequence[float]) -> Optional[float]:
    return max(values, key=abs) if values else None


def _f(v, fmt='{:.2f}') -> str:
    return '-' if v is None else fmt.format(v)


def table(res: dict) -> str:
    """The report per pose: found (the first match inside the bar) and matched anywhere, n of the valid
    trials; of the first match, wherever it was, the time and the largest errors; false places in all trials."""
    lines = [f'| pose | found inside {PLACE_M} m, {PLACE_DEG:.0f} deg | first match anywhere | time to first match s (median, max) | along m | '
             'across m | yaw deg | moved m (max) | false places | invalid |', '|---|---|---|---|---|---|---|---|---|---|']
    for name, p in res['poses'].items():
        extra = p['false_places_in_invalid']
        lines.append(f'| {name} | {p["found"]} of {p["trials"]} | {p["matched_anywhere"]} of {p["trials"]} | {_f(percentile(p["times_s"], 50), "{:.1f}")}, '
                     f'{_f(largest(p["times_s"]), "{:.1f}")} | {_f(largest(p["along_m"]), "{:+.3f}")} | '
                     f'{_f(largest(p["across_m"]), "{:+.3f}")} | {_f(largest(p["yaw_deg"]), "{:+.1f}")} | '
                     f'{_f(largest(p["driven_m"]))} | {p["false_places"]}{f" ({extra} in invalid trials)" if extra else ""} | '
                     f'{p["invalid"]} |')
    if res['matches_without_pose']:
        lines += ['', f'Updates that name a matched node without a pose: {res["matches_without_pose"]} (their trials are invalid)']
    return '\n'.join(lines)


# -- 2.5 before the first match --------------------------------------------------------------------

def before_match(rec: dict, course_from_map: Pose) -> dict:
    """What RTAB-Map said about the place before it matched anything: map -> odom on /tf (first one,
    how many, how far it moved) and where that puts the rover against the truth."""
    first_match = next((u['t'] for u in rec['updates'] if u['loop'] or u['prox']), math.inf)
    tf = [x for x in rec.get('tf_map_odom', []) if x[0] < first_match]
    out = {'unexplained': unexplained(rec['updates']), 'updates_before_match': sum(1 for u in rec['updates'] if u['t'] < first_match),
           'matched': first_match < math.inf, 'map_to_odom_sent': bool(tf), 'messages': len(tf)}
    if tf:
        last = tf[-1]
        est = compose(course_from_map, compose(last[1:4], rec['odom_base']))
        err = error_at_base(est, rec['truth'])
        out.update(first_t=tf[0][0], map_to_odom=[last[1], last[2], math.degrees(last[3])],
                   changed_m=max(math.hypot(x[1] - tf[0][1], x[2] - tf[0][2]) for x in tf),
                   error_along_m=err[0], error_across_m=err[1], error_yaw_deg=err[2], would_be_right=inside(err))
    return out


# -- 2.7 load --------------------------------------------------------------------------------------

UPDATE = re.compile(r'\]: rtabmap \(\d+\): Rate=.*?RTAB-Map=([0-9.]+)s')


def update_times_ms(log: str) -> List[float]:
    """RTAB-Map's own time per update from its log lines."""
    return [1000.0 * float(m.group(1)) for m in UPDATE.finditer(log)]


def load(samples: Sequence[dict]) -> Dict[str, dict]:
    """samples: [{t (wall s), procs: {label: {cpu_s, rss_mb}}}]. Per process: mean CPU in per cent of
    one core over the time it was seen, the busiest second-to-second reading, memory at most."""
    out = {}
    for label in sorted({k for s in samples for k in s['procs']}):
        seen = [(s['t'], s['procs'][label]) for s in samples if label in s['procs']]
        r = {'samples': len(seen), 'rss_max_mb': max(p['rss_mb'] for _, p in seen), 'cpu_mean_pct': None, 'cpu_max_pct': None}
        if len(seen) > 1 and seen[-1][0] > seen[0][0]:
            r['cpu_mean_pct'] = 100.0 * (seen[-1][1]['cpu_s'] - seen[0][1]['cpu_s']) / (seen[-1][0] - seen[0][0])
            r['cpu_max_pct'] = max(100.0 * (b[1]['cpu_s'] - a[1]['cpu_s']) / (b[0] - a[0])
                                   for a, b in zip(seen, seen[1:]) if b[0] > a[0])
        out[label] = r
    return out


# -- the end of a mapping session ------------------------------------------------------------------

# What a session's sim.log ends with (seen in log/scenario_checks/*/sim*.log): RTAB-Map's own line once the
# database is written, then ros2 launch's line on how the process ended.
SAVED = re.compile(r'\[rtabmap-\d+\] rtabmap: Saving database/long-term memory\.\.\.done! \(located at (\S+), (\d+) MB\)')
ENDED = re.compile(r'\[rtabmap-\d+\]: process has (finished cleanly|died \[pid \d+, exit code -?\d+)')


def unclean_end(log: str, db: str) -> str:
    """Why a session's log does not show that RTAB-Map wrote db and ended by itself; '' when it does."""
    ends = [m.group(1) for m in ENDED.finditer(log)]
    died = next((e for e in ends if e != 'finished cleanly'), '')
    if died:
        return f'RTAB-Map {died}]' + (' (killed while it still wrote?)' if died.endswith(' -9') else '')
    if db not in [m.group(1) for m in SAVED.finditer(log)]:
        return f'the log has no "Saving database ... done!" of RTAB-Map for {db}'
    return '' if ends else 'the log does not say how RTAB-Map ended'


# -- 2.11 carried ----------------------------------------------------------------------------------

LOCALIZER = re.compile(r'\[(\d+\.\d+)\] \[course_localizer\]: (prior from (?P<prior>[^:]+):|course position '
                       r'(?P<state>confirmed|unconfirmed|unknown): (?P<detail>.*))')


def localizer_events(log: str) -> List[dict]:
    """The localizer's log lines about its position: [{t (wall s), event, text}]."""
    return [{'t': float(m.group(1)), 'event': 'prior' if m.group('prior') else m.group('state'),
             'text': m.group('prior') or m.group('detail')} for m in LOCALIZER.finditer(log)]


def carried(samples: Sequence[dict], events: Sequence[dict], goal_act: str, last_prior: bool = False) -> dict:
    """A rover that stands somewhere else than its start position says. Time from the prior to the
    (wrong) confirmation, wall s, from the log; from the samples of the goal's act: the way driven until the
    confirmation was taken back, the way driven in all, whether it was confirmed again, and the
    largest error of the stack's position while it was called confirmed. last_prior: the wrong position
    is the last one given (a scenario's set_position), not the session's start. prior_given: the log has
    the wrong position at all (with last_prior: a second one after the start's)."""
    priors = [e for e in events if e['event'] == 'prior']
    prior = (priors[-1] if last_prior else priors[0]) if len(priors) > int(last_prior) else None
    out = {'prior_given': prior is not None, 'confirmed': False, 'time_to_confirmation_s': None}
    conf = next((e for e in events if e['event'] == 'confirmed' and prior and e['t'] >= prior['t']), None)
    if conf:
        out.update(confirmed=True, time_to_confirmation_s=conf['t'] - prior['t'])
    act = [s for s in samples if s['act'] == goal_act]
    d, last, back = 0.0, None, None
    was_confirmed, confirmed_again, wrong = False, False, None
    for s in act:
        if last is not None:
            d += math.hypot(s['x'] - last['x'], s['y'] - last['y'])
        if s['state'] == 'confirmed':
            confirmed_again = confirmed_again or back is not None
            was_confirmed = True
            if s['est'] is not None:
                e = math.hypot(s['est'][0] - s['x'], s['est'][1] - s['y'])
                wrong = e if wrong is None else max(wrong, e)
        elif was_confirmed and back is None:
            back = d
        last = s
    out.update(goal_samples=len(act), confirmed_at_goal=bool(act) and act[0]['state'] == 'confirmed',
               take_back_m=back, driven_m=d if act else None, confirmed_again=confirmed_again,
               position_error_while_confirmed_m=wrong)
    return out


# -- 2.10 recordings without a truth ---------------------------------------------------------------

def consecutive(matches: Sequence[dict]) -> List[dict]:
    """matches: [{t, map: pose in the map, odom: pose of the odometry}], in time order. Between two
    neighbours: how far the motion the map says disagrees with the motion the odometry says."""
    out = []
    for a, b in zip(matches, matches[1:]):
        def motion(p, q):
            c, s = math.cos(p[2]), math.sin(p[2])
            dx, dy = q[0] - p[0], q[1] - p[1]
            return c * dx + s * dy, -s * dx + c * dy, wrap(q[2] - p[2])
        m, o = motion(a['map'], b['map']), motion(a['odom'], b['odom'])
        out.append({'t': b['t'], 'dt': b['t'] - a['t'], 'odom_m': math.hypot(o[0], o[1]),
                    'off_m': math.hypot(m[0] - o[0], m[1] - o[1]), 'off_deg': abs(math.degrees(wrap(m[2] - o[2])))})
    return out


PROCESSED = re.compile(r'Processed \d+/\d+ nodes \[id=(\d+) .*?\]\.\.\. \d+ms(?: (Loop|Prox)\S* on (\d+))?')


def reprocess_matches(log: str) -> List[Tuple[int, Optional[int]]]:
    """rtabmap-reprocess's lines, one per update: [(node, matched node or None)]."""
    return [(int(m.group(1)), int(m.group(3)) if m.group(3) else None) for m in PROCESSED.finditer(log)]


def read_g2o(path: str) -> Dict[int, Pose]:
    """{node: pose} of a file rtabmap-reprocess -p writes (odometry or localization)."""
    out = {}
    with open(path, encoding='utf-8') as f:
        for line in f:
            if line.startswith('VERTEX_SE3:QUAT '):
                v = line.split()[1:]
                x, y, _, qx, qy, qz, qw = (float(a) for a in v[1:8])
                out[int(v[0])] = (x, y, math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)))
    return out


def recording(log: str, loc: Dict[int, Pose], odom: Dict[int, Pose], stamps: Sequence[float]) -> dict:
    """Localization of one recording in the map of another. stamps: those of the recording's nodes in
    order (rtabmap-reprocess numbers them on, one update per node)."""
    updates = reprocess_matches(log)
    if len(updates) != len(stamps):
        raise ValueError(f'{len(updates)} updates for {len(stamps)} nodes')
    matches = [{'t': t - stamps[0], 'node': n, 'matched': m, 'map': loc[n], 'odom': odom[n]}
               for (n, m), t in zip(updates, stamps) if m is not None and n in loc and n in odom]
    steps = consecutive(matches)
    return {'updates': len(updates), 'matches': len(matches), 'first_match_s': matches[0]['t'] if matches else None,
            'duration_s': stamps[-1] - stamps[0], 'steps': steps,
            'off_median_m': percentile([s['off_m'] for s in steps], 50), 'off_max_m': largest([s['off_m'] for s in steps]),
            'off_median_deg': percentile([s['off_deg'] for s in steps], 50), 'off_max_deg': largest([s['off_deg'] for s in steps]),
            'steps_outside_the_bar': sum(1 for s in steps if s['off_m'] > PLACE_M or s['off_deg'] > PLACE_DEG)}


def read_records(path: str) -> List[dict]:
    with open(path, encoding='utf-8') as f:
        return [json.loads(line) for line in f if line.strip()]
