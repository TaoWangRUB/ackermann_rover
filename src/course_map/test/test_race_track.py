"""Race tracks (openspec change add-race-track): one-lane roads, sim.track, course race_original."""

import copy
import math
import os
import re
import xml.etree.ElementTree as ET

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.join(HERE, '..')
RACE = os.path.join(PKG, 'config', 'courses', 'race_original.yaml')
COURSES = {'race_original': RACE, 'race_monza': os.path.join(PKG, 'config', 'courses', 'race_monza.yaml')}
SHELL = os.path.normpath(os.path.join(PKG, '..', 'description_robot', 'worlds', 'warehouse.sdf'))

from course_map import geometry as geo  # noqa: E402
from course_map import route_graph  # noqa: E402
from course_map.course import CourseError, load_course, parse_course  # noqa: E402

# Braking-zone marker pairs and their viewpoints (race_original.yaml).
BRAKING_PAIRS = {'start': [1, 2], 'view_t1': [3, 4], 'view_chicane': [11, 12], 'view_hairpin': [17, 18]}
PAIR_STATIONS = [12, 40, 68, 89, 105, 119, 137, 155, 180, 206, 230, 245, 4]


def race_dict():
    with open(RACE, encoding='utf-8') as f:
        return yaml.safe_load(f)


@pytest.fixture(scope='module', params=sorted(COURSES))
def race(request):
    """Both race courses (task 1.3 is for race_original and race_monza)."""
    return geo.build(load_course(COURSES[request.param]))


@pytest.fixture(scope='module')
def original():
    return geo.build(load_course(RACE))


def small_track(**road):
    """A 2 x 4 m oval of one lane (r 1.0), a track world, two markers outside it."""
    r = {'id': 'oval', 'lanes': 'one', 'start': {'x': 0.0, 'y': 0.0, 'yaw_deg': 0.0}, 'closed': True,
         'pieces': [{'kind': 'straight', 'length_m': 4.0}, {'kind': 'arc', 'radius_m': 1.0, 'angle_deg': 180.0},
                    {'kind': 'straight', 'length_m': 4.0}, {'kind': 'arc', 'radius_m': 1.0, 'angle_deg': 180.0}]}
    r.update(road)
    return {'format': 2, 'name': 'oval', 'frame_id': 'course',
            'style': {'lane_width_m': 0.325, 'line_width_m': 0.03},
            'sim': {'world_pose': {'x': 0.0, 'y': 0.0, 'yaw_deg': 0.0}, 'track': {'seed': 1}},
            'markers': {'dictionary': 'DICT_APRILTAG_36h11', 'size_m': 0.2, 'max_range_m': 2.0,
                        'list': [{'id': 1, 'x': 2.0, 'y': -0.625, 'z': 0.25, 'facing_deg': 180.0},
                                 {'id': 2, 'x': 2.0, 'y': 2.625, 'z': 0.25, 'facing_deg': 0.0}]},
            'roads': [r],
            'places': [{'name': 'a', 'road': 'oval', 'lane': 'forward', 's': 1.0}]}


# ---------------------------------------------------------------------------
# Task 1.1: lanes: one parsed; junction, parking, backward place refused
# ---------------------------------------------------------------------------

def test_lanes_one_parsed_and_two_is_the_default():
    c = parse_course(small_track())
    assert c.roads[0].lanes == 'one' and c.roads[0].one_lane
    d = small_track()
    del d['roads'][0]['lanes']
    d['sim'].pop('track')
    assert parse_course(d).roads[0].lanes == 'two'


def test_lanes_value_checked():
    with pytest.raises(CourseError, match=r'road oval.lanes: must be one of'):
        parse_course(small_track(lanes='three'))


def test_one_lane_refuses_junction():
    d = small_track()
    d['roads'].append({'id': 'side', 'start': {'x': 2.0, 'y': -2.0, 'yaw_deg': 90.0},
                       'pieces': [{'kind': 'straight', 'length_m': 2.0}]})
    d['junctions'] = [{'id': 'J', 'through': 'oval', 'side': 'side', 'side_end': 'end'}]
    with pytest.raises(CourseError, match=r'junction J.through: road oval has one lane'):
        parse_course(d)


def test_one_lane_refuses_parking():
    d = small_track()
    d['parking'] = [{'id': 'P', 'road': 'oval', 'side': 'right', 's': 1.0, 'kind': 'parallel', 'count': 1,
                     'width': 0.65, 'depth': 0.32}]
    with pytest.raises(CourseError, match=r'parking P.road: road oval has one lane'):
        parse_course(d)


def test_one_lane_refuses_backward_place():
    d = small_track()
    d['places'].append({'name': 'b', 'road': 'oval', 'lane': 'backward', 's': 1.0})
    with pytest.raises(CourseError, match=r'place b.lane: road oval has one lane'):
        parse_course(d)


def test_hall_and_track_exclusive():
    d = small_track()
    d['sim']['hall'] = {'x_min': -1, 'x_max': 6, 'y_min': -2, 'y_max': 4}
    with pytest.raises(CourseError, match='a hall or a track, not both'):
        parse_course(d)


def test_one_lane_geometry():
    lay = geo.build(parse_course(small_track()))
    lanes = [p for p in lay.pieces if p.kind == 'lane']
    assert [p.direction for p in lanes] == ['forward']
    assert lanes[0].width == pytest.approx(0.65)
    assert lanes[0].opposite is None
    # Edge lines only, at +-lane_width_m; no centre line.
    assert sorted(p.type for p in lay.paint) == ['edge', 'edge']
    x, y, _ = geo.chain_at(next(p for p in lay.paint if p.id == 'oval/edge_left/0').segs, 1.0)
    assert (x, y) == pytest.approx((1.0, 0.325), abs=1e-9)
    # A place sits on the centre line.
    pl = lay.places[0]
    assert pl.pose[:2] == pytest.approx((1.0, 0.0), abs=1e-9)
    assert pl.lane == 'oval/F0' and pl.s_lane == pytest.approx(1.0)


def test_one_lane_radius_is_the_centre_line():
    # One lane on the centre line: a 0.6 m arc is allowed (0.585 m minimum), 0.55 m is not.
    ok = small_track(pieces=[{'kind': 'straight', 'length_m': 4.0}, {'kind': 'arc', 'radius_m': 0.6, 'angle_deg': 180.0},
                             {'kind': 'straight', 'length_m': 4.0}, {'kind': 'arc', 'radius_m': 0.6, 'angle_deg': 180.0}])
    ok['markers']['list'] = [{'id': 1, 'x': 2.0, 'y': -0.625, 'z': 0.25, 'facing_deg': 180.0},
                             {'id': 2, 'x': 2.0, 'y': 1.825, 'z': 0.25, 'facing_deg': 0.0}]
    ok['sim'].pop('track')
    geo.build(parse_course(ok))
    bad = copy.deepcopy(ok)
    for p in bad['roads'][0]['pieces'][1::2]:
        p['radius_m'] = 0.55
    with pytest.raises(CourseError, match=r'inner lane radius of 0.550 m, below the minimum 0.585'):
        geo.build(parse_course(bad))


# ---------------------------------------------------------------------------
# Task 1.2: race_original loads; closure; radii
# ---------------------------------------------------------------------------

def test_race_original_loads_and_closes(original):
    race = original
    c = race.course
    road = c.roads[0]
    assert road.one_lane and road.closed
    ref = race.refs[road.id]
    assert ref.length == pytest.approx(257.8, abs=0.05)
    x, y, h = ref.segs[-1].end()
    assert math.hypot(x - road.start.x, y - road.start.y) <= 0.001
    assert abs(geo.wrap(h - road.start.yaw)) <= math.radians(0.01)
    radii = [p.radius for p in road.pieces if p.kind == 'arc']
    assert min(radii) == pytest.approx(1.0) and all(r >= geo.MIN_RADIUS_M for r in radii)
    assert min(p.min_radius for p in race.pieces) >= geo.MIN_RADIUS_M
    assert c.style.lane_width_m == pytest.approx(0.325)   # a 0.65 m track
    assert c.track is not None and c.track.barrier_height_m == pytest.approx(0.30)


# ---------------------------------------------------------------------------
# Task 1.3: barriers at least 0.3 m from every lane and line (generator check)
# ---------------------------------------------------------------------------

def test_race_barriers_clear_the_track(race):
    assert race.barriers and race.stats['barriers'] == len(race.barriers)
    assert race.stats['min_clearance_to_barriers_m'] >= geo.CLEARANCE_M
    # Independent recomputation for the lane (half width 0.325 m) at 0.1 m steps.
    lane = race.pieces[0]
    polys = [b.polygon() for b in race.barriers]
    least = math.inf
    for x, y, _ in geo.sample(lane.segs, 0.1):
        for poly in polys:
            if abs(poly[0][0] - x) < 3.0 and abs(poly[0][1] - y) < 3.0:
                least = min(least, geo._poly_signed_dist(x, y, poly) - lane.width / 2.0)
    assert least >= geo.CLEARANCE_M
    # Heights and the hairpin: no inner barrier where its curve would be tighter than 0.3 m.
    assert all(b.height == pytest.approx(0.30) for b in race.barriers)
    assert max(b.length for b in race.barriers) <= 5.0 + 1e-9


def test_barrier_too_close_refused():
    d = small_track()
    d['sim']['track']['barrier_gap_m'] = 0.1
    with pytest.raises(CourseError, match=r'from barrier .* needs 0.3 m'):
        geo.build(parse_course(d))


# ---------------------------------------------------------------------------
# Task 1.4: lane map has one lane per race road, its centre the road centre
# ---------------------------------------------------------------------------

def test_race_lane_map_one_lane_on_the_centre(race):
    lm = geo.lane_map(race)
    lanes = [p for p in lm['pieces'] if p['kind'] == 'lane']
    assert len(lanes) == len(lm['roads']) == 1
    assert lm['roads'][0]['lanes'] == 'one'
    assert lanes[0]['successors'] == [lanes[0]['id']]          # a closed loop
    ref = race.refs['track']
    worst = 0.0
    for x, y in lanes[0]['centre'][::25]:
        # distance to the road centre line: the nearest of its samples (2 cm apart)
        worst = max(worst, min(math.hypot(x - a, y - b) for a, b, _ in geo.sample(ref.segs, 0.02)
                               if abs(a - x) < 0.1 and abs(b - y) < 0.1))
    assert worst <= 0.001
    assert [ln['type'] for ln in lm['lines']] == ['edge', 'edge']
    # The route graph is one directed cycle round the track: every node starts one edge and ends one.
    g = route_graph.route_graph(lm)
    nodes = [f['properties']['id'] for f in g['features'] if f['geometry']['type'] == 'Point']
    edges = [f['properties'] for f in g['features'] if 'startid' in f['properties']]
    assert len(edges) == len(nodes) > 1000
    assert sorted(e['startid'] for e in edges) == sorted(nodes) == sorted(e['endid'] for e in edges)


# ---------------------------------------------------------------------------
# Markers: each pair seen from its viewpoint (design aid of course_sim_check's marker_pairs)
# ---------------------------------------------------------------------------

def pair_station(ref, m, d):
    """Station s of a marker's pair: where ref.pose(s, d) is nearest the marker (refined to 0.1 mm)."""
    near = min((math.hypot(x - m.x, y - m.y), s) for s in [i * 0.01 for i in range(int(ref.length / 0.01))]
               for x, y, _ in [ref.pose(s, d)])[1]
    return min((math.hypot(x - m.x, y - m.y), s) for s in [near + i * 1e-4 for i in range(-100, 101)]
               for x, y, _ in [ref.pose(s % ref.length, d)])[1] % ref.length


def test_race_marker_pairs_visible(race):
    c = race.course
    ref = race.refs['track']
    # Pairs: ids 2k+1 (left) and 2k+2 (right) at the station s_k, 0.3 m beyond the edge lines.
    assert len(c.markers) % 2 == 0
    stations = [pair_station(ref, c.markers[2 * k], 0.625) for k in range(len(c.markers) // 2)]
    if c.name == 'race_original':
        assert stations == pytest.approx(PAIR_STATIONS, abs=0.001)
    assert len(stations) >= 12
    places = {p.name: p.pose for p in race.places}
    views = {}      # place name -> ids of the pair it looks at (the place is 1.2 m before the pair)
    for p in race.places:
        if p.name == 'start' or p.name.startswith('view_'):
            k = min(range(len(stations)), key=lambda i: abs(stations[i] - (p.s_lane + 1.2)))
            assert abs(stations[k] - (p.s_lane + 1.2)) < 0.01, p.name
            views[p.name] = [2 * k + 1, 2 * k + 2]
    if c.name == 'race_original':
        assert views == BRAKING_PAIRS
    if c.name == 'race_monza':    # 16 pairs; the start and the four corners of 3.0 m or less (tasks 1.5)
        assert len(stations) == 16
        assert sorted(views) == ['start', 'view_brake_1', 'view_brake_2', 'view_brake_3', 'view_brake_4']
    assert views
    for view, ids in views.items():
        seen = sorted(i for i, _ in geo.visible_markers(c, *places[view]))
        assert seen == ids, (view, seen)
        assert geo.localisable(c, geo.visible_markers(c, *places[view]))
    # Every pair from 1.5 m before it on the lane (with 0.25 m markers the stretch where both are in view
    # ends about 1.2 m before the pair); the pair stands 0.3 m beyond the edge lines.
    for k, s in enumerate(stations):
        for m, d in ((2 * k + 1, 0.625), (2 * k + 2, -0.625)):
            mk = next(x for x in c.markers if x.id == m)
            assert (mk.x, mk.y) == pytest.approx(ref.pose(s, d)[:2], abs=0.001)
        seen = sorted(i for i, _ in geo.visible_markers(c, *ref.pose(s - 1.5)))
        assert seen == [2 * k + 1, 2 * k + 2], (k, s, seen)
        # The stretch where both are in view, on the lane centre and 0.10 m to either side: at least the
        # 0.99 m between two RTAB-Map updates at 10 m/s with a tenth to spare.
        for d in (0.0, 0.10, -0.10):
            run = best = 0
            for i in range(451):
                ids = {m for m, _ in geo.visible_markers(c, *ref.pose((s - i * 0.01) % ref.length, d))}
                run = run + 1 if {2 * k + 1, 2 * k + 2} <= ids else 0
                best = max(best, run)
            assert (best - 1) * 0.01 >= 1.1, (k, s, d, (best - 1) * 0.01)


# ---------------------------------------------------------------------------
# Task 1.3: the track world (needs OpenCV)
# ---------------------------------------------------------------------------

@pytest.fixture(scope='module')
def race_world(tmp_path_factory, race):
    pytest.importorskip('cv2')
    from course_map import generate as gen
    out = tmp_path_factory.mktemp('race')
    files = gen.generate(COURSES[race.course.name], str(out), SHELL)
    return out, files


def test_race_world_generated(race, race_world):
    import cv2
    out, files = race_world
    root = ET.parse(files['world']).getroot()
    world = root.find('world')
    assert world.get('name') == 'warehouse'
    names = [m.get('name') for m in world.findall('model')]
    assert 'course_track' in names
    assert sum(n.startswith('course_marker_') for n in names) == len(race.course.markers)
    track = next(m for m in world.findall('model') if m.get('name') == 'course_track')
    cols = [c.get('name') for c in track.iter('collision')]
    assert sum(n.startswith('barrier_') for n in cols) == len(race.barriers)
    assert 'floor_collision' in cols
    # No texture wider (or taller) than 8192 px.
    tex = [f for f in os.listdir(out) if f.endswith(('.png', '.jpg')) and f != 'preview.png']
    assert any(f.startswith('tile_') for f in tex) and 'barriers.png' in tex
    for f in tex:
        img = cv2.imread(os.path.join(out, f))
        assert max(img.shape[:2]) <= 8192, f
    # Every visual's mesh and texture exists beside the world.
    text = open(files['world'], encoding='utf-8').read()
    for ref in set(re.findall(r'<uri>([^<]+)</uri>', text) + re.findall(r'<albedo_map>([^<]+)</albedo_map>', text)):
        assert os.path.isfile(os.path.join(out, ref)), ref


def test_race_tile_paint_where_the_lines_are(race, race_world):
    """The edge line's pixel in a floor tile is white, the floor beside it grey."""
    import cv2
    from course_map import hall
    out, _ = race_world
    T = race.course.track.tile_m
    hx, hy, hh = race.refs['track'].pose(10.0, 0.325)   # left edge line on the main straight (s 10)
    x, y = hx, hy
    ix, iy = int(math.floor(x / T)), int(math.floor(y / T))
    img = cv2.cvtColor(cv2.imread(os.path.join(out, f'tile_{ix}_{iy}.jpg')), cv2.COLOR_BGR2RGB)
    from types import SimpleNamespace
    grid = hall.FloorGrid(SimpleNamespace(x_min=ix * T, x_max=(ix + 1) * T, y_min=iy * T, y_max=(iy + 1) * T,
                                          floor_px_per_m=race.course.track.floor_px_per_m))
    r, c = grid.pixel(x, y)
    assert img[r, c].min() > 200
    r, c = grid.pixel(x - 0.1 * math.sin(hh), y + 0.1 * math.cos(hh))     # 0.1 m further left
    assert img[r, c].max() < 150


def test_route_graph_follows_the_race_line_only_when_given():
    """The race line (SIMULATOR ONLY) moves the closed piece's nodes; the lane map stays."""
    import math as m
    from course_map import geometry as geo2
    from course_map import route_graph as rg2
    from course_map.course import load_course as load2
    root = os.path.join(os.path.dirname(__file__), '..', 'config', 'courses')
    course = load2(os.path.join(root, 'race_original.yaml'))
    lanes = geo2.lane_map(geo2.build(course))
    line = rg2.read_race_line(os.path.join(root, 'race_original_race_line.csv'))
    plain = rg2.route_graph(lanes)
    raced = rg2.route_graph(lanes, race_line=line)
    assert rg2.dumps(plain) == rg2.dumps(rg2.route_graph(lanes, race_line=None))
    pts_a = [f['geometry']['coordinates'] for f in plain['features'] if f['geometry']['type'] == 'Point']
    pts_b = [f['geometry']['coordinates'] for f in raced['features'] if f['geometry']['type'] == 'Point']
    assert len(pts_a) > 900 and abs(len(pts_a) - len(pts_b)) <= 2
    # Every race node lies on the race line (within half a chord, 0.05 m, of one of its samples,
    # 0.1 m apart) and near the lane centre's graph (the race line's offset, at most 0.10 m, plus
    # half the node spacing).
    worst = 0.0
    for x, y in pts_b:
        d = min(m.hypot(x - a, y - b) for a, b in line)
        worst = max(worst, d)
    assert worst < 0.06   # chords 0.1 m: at most half a chord from a sample
    off = max(min(m.hypot(x - a[0], y - a[1]) for a in pts_a) for x, y in pts_b)
    assert 0.02 < off < 0.25   # up to the offset plus half the node spacing


def test_race_goal_places_with_an_offset_lie_on_the_race_line():
    """finish and pit_board are goals of race scenarios: the route's path is the race line, so they lie on it."""
    with open(RACE.replace('.yaml', '_race_line.csv'), encoding='utf-8') as fh:
        rows = [line.split(',') for line in fh if line.strip() and not line.startswith(('#', 's_m'))]
    s_m, d_m = [float(r[0]) for r in rows], [float(r[1]) for r in rows]
    places = {p['name']: p for p in race_dict()['places'] if 'offset' in p}
    assert set(places) == {'finish', 'pit_board'}
    for name, p in places.items():
        i = max(k for k, s in enumerate(s_m) if s <= p['s'])
        d = d_m[i] + (d_m[i + 1] - d_m[i]) * (p['s'] - s_m[i]) / (s_m[i + 1] - s_m[i])
        assert abs(p['offset'] - d) <= 0.005, (name, p['offset'], d)
