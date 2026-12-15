"""Route graph for Nav2's route server, made from the lane map.

Nodes lie along the centre line of every lane and junction connector in the
driving direction, at most NODE_SPACING_M apart; consecutive nodes are joined
by directed edges. Where a piece ends and its successors begin there is one
shared node, so a route can only follow the traffic direction. Edges and
nodes are in the course frame (the route server's route_frame is the course
frame, so the route moves with the course placement).

Needs neither ROS nor numpy: it works on the dict of course_map.geometry.lane_map
(or the lane_map.json read back).
"""

import json
import math
from typing import Dict, List, Optional, Tuple

NODE_SPACING_M = 0.25   # largest distance between two nodes of a piece
JOIN_TOLERANCE_M = 0.02  # a piece must end this close to where its successor starts


class RouteGraphError(ValueError):
    pass


def _resample(poly: List[List[float]], max_step: float) -> List[Tuple[float, float]]:
    """Points along the polyline, first and last included, equally spaced by
    arc length with a step of at most max_step."""
    seg = [math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(poly, poly[1:])]
    total = sum(seg)
    n = max(1, math.ceil(total / max_step - 1e-9))
    out = [(float(poly[0][0]), float(poly[0][1]))]
    i, acc = 0, 0.0
    for k in range(1, n):
        target = total * k / n
        while i < len(seg) - 1 and acc + seg[i] < target:
            acc += seg[i]
            i += 1
        t = 0.0 if seg[i] == 0 else (target - acc) / seg[i]
        t = min(max(t, 0.0), 1.0)
        a, b = poly[i], poly[i + 1]
        out.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
    out.append((float(poly[-1][0]), float(poly[-1][1])))
    return out


class _Joiner:
    """Union-find over piece ends: 'piece:start' and 'piece:end' that are the same place."""

    def __init__(self):
        self.parent = {}

    def find(self, a):
        self.parent.setdefault(a, a)
        while self.parent[a] != a:
            self.parent[a] = self.parent[self.parent[a]]
            a = self.parent[a]
        return a

    def union(self, a, b):
        self.parent[self.find(a)] = self.find(b)


def read_race_line(path: str) -> List[List[float]]:
    """[x, y] points of an offline race line CSV ('#' comment lines, a header row, columns
    s_m,d_m,x_m,y_m,...; SIMULATOR ONLY)."""
    pts = []
    with open(path, encoding='utf-8') as f:
        rows = [ln.strip() for ln in f if ln.strip() and not ln.startswith('#')]
    head = rows[0].split(',')
    ix, iy = head.index('x_m'), head.index('y_m')
    for ln in rows[1:]:
        c = ln.split(',')
        pts.append([float(c[ix]), float(c[iy])])
    if len(pts) < 3:
        raise RouteGraphError(f'{path}: fewer than 3 race line points')
    return pts


def _closed_race_poly(race_line: List[List[float]]) -> List[List[float]]:
    """The race line as a polyline that starts and ends at the same point (between its last and
    first sample, where the lap closes)."""
    a, b = race_line[-1], race_line[0]
    p0 = [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])]
    return [p0] + [list(p) for p in race_line] + [list(p0)]


def route_graph(lane_map: dict, max_step: float = NODE_SPACING_M,
                race_line: Optional[List[List[float]]] = None) -> dict:
    """GeoJSON (as a dict) for nav2_route's GeoJsonGraphFileLoader.

    race_line (SIMULATOR ONLY, default None = off): the points of an offline race line
    (read_race_line). The nodes of the one closed piece (a piece that is its own successor) lie
    on it instead of on the piece's centre; every other piece and the lane map stay as they are.

    Node ids and edge ids count from 0. Edge properties carry the piece id
    ('piece'), its kind and the piece's index along it, for people reading the
    file; the route server ignores them.
    """
    frame = lane_map['frame_id']
    pieces = {p['id']: p for p in lane_map['pieces']}
    if not pieces:
        raise RouteGraphError('lane map has no pieces')
    joiner = _Joiner()
    for p in pieces.values():
        joiner.find(p['id'] + ':start')
        joiner.find(p['id'] + ':end')
        for s in p['successors']:
            if s not in pieces:
                raise RouteGraphError(f'{p["id"]}: unknown successor {s}')
            a, b = p['centre'][-1], pieces[s]['centre'][0]
            d = math.hypot(a[0] - b[0], a[1] - b[1])
            if d > JOIN_TOLERANCE_M:
                raise RouteGraphError(f'{p["id"]} ends {d:.3f} m from the start of its successor {s}')
            joiner.union(p['id'] + ':end', s + ':start')

    node_of: Dict[str, int] = {}     # joined end -> node id
    coords: List[Tuple[float, float]] = []

    def node(key, xy):
        root = joiner.find(key)
        if root not in node_of:
            node_of[root] = len(coords)
            coords.append(xy)
        return node_of[root]

    race_piece = None
    if race_line is not None:
        closed = sorted(pid for pid, p in pieces.items() if pid in p['successors'])
        if len(closed) != 1:
            raise RouteGraphError(f'a race line needs exactly one closed piece, the lane map has {closed}')
        race_piece = closed[0]
        c0 = pieces[race_piece]['centre'][0]
        gap = min(math.hypot(q[0] - c0[0], q[1] - c0[1]) for q in race_line)
        if gap > 0.5:
            raise RouteGraphError(f'the race line is {gap:.2f} m from the start of {race_piece}: another course?')

    edges = []   # (start, end, piece id, kind, index)
    for pid in sorted(pieces):
        p = pieces[pid]
        pts = _resample(_closed_race_poly(race_line) if pid == race_piece else p['centre'], max_step)
        ids = []
        for k, xy in enumerate(pts):
            if k == 0:
                ids.append(node(pid + ':start', xy))
            elif k == len(pts) - 1:
                ids.append(node(pid + ':end', xy))
            else:
                ids.append(len(coords))
                coords.append(xy)
        for k, (a, b) in enumerate(zip(ids, ids[1:])):
            edges.append((a, b, pid, p['kind'], k))

    feats = []
    for i, (x, y) in enumerate(coords):
        feats.append({'type': 'Feature', 'properties': {'id': i, 'frame': frame},
                      'geometry': {'type': 'Point', 'coordinates': [round(x, 4), round(y, 4)]}})
    for i, (a, b, pid, kind, k) in enumerate(edges):
        feats.append({'type': 'Feature',
                      'properties': {'id': len(coords) + i, 'startid': a, 'endid': b,
                                     'metadata': {'piece': pid, 'kind': kind, 'index': k}},
                      'geometry': {'type': 'MultiLineString',
                                   'coordinates': [[list(map(lambda v: round(v, 4), coords[a])),
                                                    list(map(lambda v: round(v, 4), coords[b]))]]}})
    return {'type': 'FeatureCollection', 'name': 'route_graph_' + str(lane_map.get('course', '')),
            'generator': 'course_map', 'features': feats}


def dumps(graph: dict) -> str:
    """One feature per line (readable, small diffs)."""
    head = {k: v for k, v in graph.items() if k != 'features'}
    s = json.dumps(head)[:-1]
    s += ', "features": [\n' + ',\n'.join(json.dumps(f, separators=(', ', ': ')) for f in graph['features'])
    return s + '\n]}\n'
