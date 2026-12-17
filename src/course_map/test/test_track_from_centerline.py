"""track_from_centerline.py on the Monza centre line (openspec add-race-track task 1.5): fit, closure,
attribution, the file being what the tool makes. The fixture is the TUM racetrack-database file (fixtures/Monza_NOTICE.txt)."""

import importlib.util
import math
import os
import re

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.join(HERE, '..')
CSV = os.path.join(HERE, 'fixtures', 'Monza.csv')
MONZA = os.path.join(PKG, 'config', 'courses', 'race_monza.yaml')
TOOL = os.path.join(PKG, 'scripts', 'track_from_centerline.py')

from course_map import geometry as geo  # noqa: E402
from course_map.course import load_course  # noqa: E402


def header():
    with open(MONZA, encoding='utf-8') as f:
        return ''.join(line for line in f if line.startswith('#'))


@pytest.fixture(scope='module')
def monza():
    return geo.build(load_course(MONZA))


def test_monza_fit_within_10_cm(monza):
    """Every point of the scaled CSV is within 0.10 m of the course centre line (frame from the header)."""
    m = re.search(r'\(\(x, y\) / 20 - \(([-\d.]+), ([-\d.]+)\)\), h = ([-\d.]+) rad', header())
    ox, oy, h = (float(v) for v in m.groups())
    xy = np.loadtxt(CSV, delimiter=',', comments='#')[:, :2] / 20.0 - (ox, oy)
    c, s = math.cos(h), math.sin(h)
    pts = xy @ np.array([[c, -s], [s, c]])           # R(-h) applied to each row
    line = np.array([(x, y) for x, y, _ in geo.sample(monza.refs['track'].segs, 0.01)])
    err = np.array([np.min(np.hypot(line[:, 0] - x, line[:, 1] - y)) for x, y in pts])
    print(f'Monza fit: max {err.max() * 100:.2f} cm, p95 {np.percentile(err, 95) * 100:.2f} cm over {len(err)} points')
    assert err.max() <= 0.10


def test_race_monza_loads_and_closes(monza):
    road = monza.course.roads[0]
    assert road.one_lane and road.closed and monza.course.style.lane_width_m == pytest.approx(0.325)
    ref = monza.refs[road.id]
    x, y, h = ref.segs[-1].end()
    assert math.hypot(x - road.start.x, y - road.start.y) <= 0.001
    assert abs(geo.wrap(h - road.start.yaw)) <= math.radians(0.01)
    radii = [p.radius for p in road.pieces if p.kind == 'arc']
    assert all(r >= geo.MIN_RADIUS_M for r in radii)
    assert min(p.min_radius for p in monza.pieces) >= geo.MIN_RADIUS_M
    print(f'race_monza: {ref.length:.1f} m, {len(road.pieces)} pieces, smallest radius {min(radii):.3f} m, '
          f'{len(monza.course.markers) // 2} marker pairs, {monza.stats["barriers"]} barriers, '
          f'least clearance {monza.stats["min_clearance_to_barriers_m"]:.3f} m')
    assert ref.length == pytest.approx(289.5, abs=1.0)    # Monza at 1:20 (design.md section 1)


def test_race_monza_attribution_header():
    h = header()
    assert '(c) OpenStreetMap contributors, ODbL 1.0, https://www.openstreetmap.org/copyright' in h
    assert 'TUMFTM racetrack-database (LGPL-3.0)' in h and 'ODbL 1.0.' in h and 'SIMULATOR ONLY' in h
    assert os.path.isfile(os.path.join(HERE, 'fixtures', 'Monza_NOTICE.txt'))


NUMBER = re.compile(r'-?\d+(?:\.\d+)?')


def assert_same_course(made_path, kept_path):
    """The same text once the numbers are masked, the same bytes on every line outside the header and the
    piece list (settings, markers, places), and the same centre line within 1 mm at every station (1 mm: the
    closure limit of test_race_monza_loads_and_closes and the step of the marker positions in the file)."""
    made, kept = (open(p, encoding='utf-8').read() for p in (made_path, kept_path))
    assert NUMBER.sub('N', made) == NUMBER.sub('N', kept)

    def rest(text):
        return [ln for ln in text.splitlines() if not ln.startswith('#') and 'kind:' not in ln]

    assert rest(made) == rest(kept)
    a, b = (geo.RefLine(load_course(p).roads[0]) for p in (made_path, kept_path))
    worst = max(math.hypot(a.pose(s)[0] - b.pose(s)[0], a.pose(s)[1] - b.pose(s)[1])
                for s in np.arange(0.0, min(a.length, b.length), 0.05))
    print(f'tool output against the file: lap {a.length:.6f} m against {b.length:.6f} m, '
          f'centre lines apart by at most {worst * 1000:.3f} mm')
    assert abs(a.length - b.length) <= 0.001 and worst <= 0.001


def test_race_monza_is_what_the_tool_makes(tmp_path):
    """The file in the repo is the tool's output for the fixture (assert_same_course). Takes about a minute:
    the fit.
    Not byte for byte: the last digits of the fit follow the environment. Measured 2026-12-17, the host
    (numpy 2.4.6) against the dev container (numpy 1.26.4), log/scenario_checks/monza/p3/: 35 of the 46 piece
    lines differ, the radius of a near-straight arc by up to 2 cm in 8084 m, the lap by 0.23 mm, the centre
    lines by 0.23 mm at most, no marker and no place; two runs in the container give the same bytes. The
    file in the repo is the container's (the build and test environment, AGENTS.md)."""
    spec = importlib.util.spec_from_file_location('track_from_centerline', TOOL)
    tool = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(tool)
    out = tmp_path / 'race_monza.yaml'
    offset = next(p.offset for p in load_course(MONZA).places if p.name == 'finish')
    tool.main([CSV, str(out), '--name', 'race_monza', '--finish-offset', f'{offset:g}'])
    assert_same_course(str(out), MONZA)


def test_the_finish_place_lies_on_the_race_line():
    """finish is the goal of race_lap_monza: the route's path is the race line (race_monza_race_line.csv, made
    by tools/raceline_map.py), so the place lies on it (as race_original's, test_race_track.py)."""
    with open(MONZA.replace('.yaml', '_race_line.csv'), encoding='utf-8') as fh:
        rows = [line.split(',') for line in fh if line.strip() and not line.startswith(('#', 's_m'))]
    s_m, d_m = [float(r[0]) for r in rows], [float(r[1]) for r in rows]
    assert max(abs(d) for d in d_m) <= 0.10 + 1e-6   # the user's limit of 2026-12-14: at most 0.10 m beside the centre
    (place,) = [p for p in load_course(MONZA).places if p.name == 'finish']
    i = max(k for k, s in enumerate(s_m) if s <= place.s)
    d = d_m[i] + (d_m[i + 1] - d_m[i]) * (place.s - s_m[i]) / (s_m[i + 1] - s_m[i])
    assert abs(place.offset - d) <= 0.005, (place.offset, d)


def csv_straights():
    """The design's straights, as evidence/analyse.py (artifacts/ai/race-track/evidence): curvature per point
    dh/ds, moving average over 30 m at full scale (periodic), |curvature| < 1/600 per metre at full scale.
    Returns the CSV points (full scale), the cumulative station, the lap length and the straight mask."""
    xy = np.loadtxt(CSV, delimiter=',', comments='#')[:, :2]
    d = np.diff(np.vstack([xy, xy[:1]]), axis=0)
    ds = np.hypot(d[:, 0], d[:, 1])
    hp = np.arctan2(d[:, 1], d[:, 0])
    kap = np.angle(np.exp(1j * (np.roll(hp, -1) - hp))) / ds
    m = int(round(30 / ds.mean()))
    ks = np.convolve(np.concatenate([kap[-m:], kap, kap[:m]]), np.ones(m) / m, 'same')[m:-m]
    return xy, np.concatenate([[0.0], np.cumsum(ds)[:-1]]), ds.sum(), np.abs(ks) < 1 / 600.0


def test_the_csv_straights_stay_straight():
    """Every CSV point inside a straight of the centre line and at least 30 m (full scale) from both ends of
    that run lies on a course piece of radius >= 30 m (a straight piece counts as infinite)."""
    xy, st, lap, straight = csv_straights()
    n = len(xy)
    margin = 30.0                                     # full scale metres: the smoothing length of the design
    inside = np.zeros(n, bool)
    for i in range(n):
        if not straight[i]:
            continue
        a = b = 0.0                                   # run length behind / ahead of point i (periodic)
        j = i
        while straight[(j - 1) % n] and a < lap:
            a += (st[j % n] - st[(j - 1) % n]) % lap
            j -= 1
        j = i
        while straight[(j + 1) % n] and b < lap:
            b += (st[(j + 1) % n] - st[j % n]) % lap
            j += 1
        inside[i] = a >= margin and b >= margin
    m = re.search(r'\(\(x, y\) / 20 - \(([-\d.]+), ([-\d.]+)\)\), h = ([-\d.]+) rad', header())
    ox, oy, h = (float(v) for v in m.groups())
    c, s_ = math.cos(h), math.sin(h)
    pts = (xy / 20.0 - (ox, oy)) @ np.array([[c, -s_], [s_, c]])
    course = load_course(MONZA)          # the pieces only: this test does not need the world checks
    ref = geo.RefLine(course.roads[0])
    stations = np.arange(0.0, ref.length, 0.02)
    line = np.array([ref.pose(s)[:2] for s in stations])
    rmin, where = math.inf, None
    for i in np.nonzero(inside)[0]:
        s = stations[int(np.argmin(np.hypot(line[:, 0] - pts[i, 0], line[:, 1] - pts[i, 1])))]
        p = course.roads[0].pieces[ref.index(s)]
        r = math.inf if p.kind == 'straight' else p.radius
        if r < rmin:
            rmin, where = r, (i, s)
    print(f'straights: {int(inside.sum())} CSV points checked, smallest piece radius {rmin:.2f} m (at CSV point/station {where})')
    assert inside.sum() > 0
    assert rmin >= 30.0


def test_main_straight_is_the_start_finish_straight():
    """The longest run of pieces of radius >= 30 m begins at the course frame's origin and is at least 55 m:
    the design's 58.7 m less the 1.5 m smoothing length at each end (the straight before the Ascari chicane is
    50.5 m, so it cannot pass for it)."""
    pieces = load_course(MONZA).roads[0].pieces
    n = len(pieces)
    near = [p.kind == 'straight' or p.radius >= 30.0 for p in pieces]
    best, first = 0.0, None
    for i in range(n):
        if near[i] and not near[i - 1]:
            j, tot = i, 0.0
            while near[j % n] and j - i < n:
                tot += pieces[j % n].length
                j += 1
            if tot > best:
                best, first = tot, i
    print(f'main straight: {best:.2f} m from piece {first}')
    assert first == 0
    assert best >= 55.0


def test_race_monza_barriers_and_the_boxes_left_out(monza):
    """The boxes the generator leaves out (geometry.track_barriers: closer than CLEARANCE_M to another piece's
    edge line): on race_monza the two on the right of the main straight's last 3 m, where the first
    chicane's second half comes back to 0.3 m from them (measured 2026-12-17: nearest stations 58.20 and
    60.45, the chicane begins at s 60.68); on race_original none, so its world is the one before the rule."""
    left_out = []
    boxes = geo.track_barriers(monza.course, monza.refs, monza.course.style.lane_width_m, left_out)
    stations = [round(float(np.argmin([math.hypot(x - a, y - b) for a, b, _ in
                                       geo.sample(monza.refs['track'].segs, 0.05)])) * 0.05, 1)
                for _, _, x, y in left_out]
    print(f'barriers {len(boxes)} (stats {monza.stats["barriers"]}), least clearance '
          f'{monza.stats["min_clearance_to_barriers_m"]:.3f} m, {len(left_out)} boxes left out by the own-edge rule: '
          f'{[(side, round(x, 2), round(y, 2)) for _, side, x, y in left_out]} at about s {stations}')
    assert len(boxes) == monza.stats['barriers'] == 283
    assert [side for _, side, _, _ in left_out] == ['right', 'right']
    assert stations == pytest.approx([58.2, 60.4], abs=0.11)
    original = load_course(os.path.join(PKG, 'config', 'courses', 'race_original.yaml'))
    none = []
    kept = geo.track_barriers(original, {r.id: geo.RefLine(r) for r in original.roads},
                              original.style.lane_width_m, none)
    assert none == [] and len(kept) == 226
