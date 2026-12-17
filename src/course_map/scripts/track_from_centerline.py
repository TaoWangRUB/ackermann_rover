#!/usr/bin/env python3
"""track_from_centerline.py CSV OUT.yaml [options]: a race circuit's centre line -> course file (SIMULATOR ONLY).

Input: a TUM racetrack-database CSV (x_m, y_m, w_tr_right_m, w_tr_left_m; github.com/TUMFTM/racetrack-database,
LGPL-3.0, centre lines from OpenStreetMap data, ODbL 1.0). Output: a format 2 course in the style of
config/courses/race_original.yaml (openspec change add-race-track, design.md sections 1 and 3): the centre
line scaled 1:20 and fitted by arcs (a straight of the circuit comes out as an arc of a large radius: the
split never gives a heading change of exactly 0), the loop closed exactly after rounding, the start at the
beginning of the longest straight, marker pairs, the ODbL attribution header. The same input gives the same
bytes in one environment; the fit's last digits follow the numpy build (test_track_from_centerline.py).
Needs numpy only; the checks of the result are those of course_map.geometry.build.
"""
import argparse
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from course_map import geometry as geo  # noqa: E402
from course_map.course import Marker, load_course, parse_course  # noqa: E402

# Scale of the circuit: true 1:20 (proposal.md, user 2026-12-13).
SCALE = 20.0
# lane_width_m 0.325 = a 0.65 m track, edge lines 0.325 m either side (proposal.md, user decisions;
# race_original.yaml style block).
LANE_WIDTH_M = 0.325
# A piece with at least this radius counts as straight, everywhere in this tool: 600 m at full scale / 20 (the
# design's definition of a straight, design.md section 1, evidence/analyse.py: curvature radius > 600 m).
NEAR_STRAIGHT_RADIUS_M = 600.0 / SCALE
# The fit's own constants (HEADING_TOL_DEG, SHORT_PIECE_M, PENALTY_WEIGHT, CLOSURE_WEIGHT) are the values of
# the prototype fit3.py (artifacts/ai/race-track/evidence, not in git). They are not derived: they are kept
# because the result meets what counts, and that is tested on the output (test_track_from_centerline.py: every
# CSV point within 0.10 m, the loop closed, the circuit's straights straight).
# Heading tolerance of the Douglas-Peucker split of the heading-over-station curve (design.md section 1,
# prototype fit3.py argument 4 deg).
HEADING_TOL_DEG = 4.0
# A short bend of at most this heading change between two near-straight pieces is not a corner: it is merged
# into the longer neighbour (heading change kept, spread over the longer arc) and the fit repeated. It is the
# Douglas-Peucker tolerance above: a bend that small is below what the split itself resolves. Without it the fit
# leaves e.g. an 11 m radius piece on Monza's start / finish straight, a braking point the real straight has not.
KINK_MAX_DEG = HEADING_TOL_DEG
# A piece whose radius is within this fraction below NEAR_STRAIGHT_RADIUS_M is a bend the design's straight
# (a 30 m moving average of the curvature) cannot tell from a straight; the refit lengthens it to the threshold
# radius (same heading change, longer arc). 10 % = 27 to 30 m; Monza's piece after the Curva Grande (s 95.8 of
# race_monza) has 29.77 m (measured); the band's width is a choice that covers it. The step runs only in the refit
# after a merge of short bends (Monza has one); a centre line without such a merge keeps a piece like that.
NEAR_STRAIGHT_BAND = 0.10
# Weight of that floor: a curvature excess of 1e-4 per metre (0.3 % of the radius at 30 m) costs 0.2, like 20 cm of fit error.
FLOOR_WEIGHT = 2000.0
# The floor aims 1 % above the threshold: the penalty is soft and stopped at 29.99998 m (measured) without it.
FLOOR_MARGIN = 1.01
# Smallest radius the fit aims at (design.md section 1: radius >= 0.65 m; geometry.MIN_RADIUS_M 0.585 m is
# the hard limit the course checker enforces).
RADIUS_MIN_M = 0.65
# A piece shorter than this is penalised and a fit with the radius below RADIUS_MIN_M is penalised, both
# with the weight of fit3.py (20); closure weight 50 per metre as fit3.py (1 mm = 0.05).
SHORT_PIECE_M = 0.2
PENALTY_WEIGHT = 20.0
CLOSURE_WEIGHT = 50.0
# The refit after a merge needs a stiffer closure: at 50 it stopped with 0.074 deg of heading closure (measured), which
# the snap then turned into 13 cm of fit error; at 1000 the heading closure is 0.0002 deg (measured, same input).
REFIT_CLOSURE_WEIGHT = 1000.0
# Marker pairs (race_original.yaml markers comment): size, range, offset beyond the edge line, view distance,
# spacing, braking zone lead; z as the original.
MARKER_SIZE_M = 0.25
MARKER_RANGE_M = 2.5
MARKER_BEYOND_EDGE_M = 0.3       # race_markers.py BEYOND_EDGE_M
MARKER_VIEW_BACK_M = 1.2         # race_markers.py VIEW_MARGIN: facing of the pair towards a rover 1.2 m before
MARKER_Z_M = 0.25
MARKER_SPACING_M = 25.0          # "every 25 m or so"
BRAKING_LEAD_M = 20.0            # "about 20 m before T1, the chicane and the hairpin"
BRAKING_REACH_M = 10.0           # "about": the pair may move this far to a place where it is valid (a choice)
# A corner is a braking zone when its smallest radius is at most this: race_original's braking-zone corners
# have 3.0, 1.5 and 1.0 m, its unmarked T4 5 m. Corner speed sqrt(3 m/s^2 x 3 m) = 3 m/s against 10 m/s top.
BRAKING_RADIUS_M = 3.0
# A pair is accepted where both markers are in view over at least this much track on the lane centre and
# 0.10 m either side (test_race_marker_pairs_visible), looking from 1.5 m before it.
PAIR_RUN_M = 1.1
PAIR_VIEW_D_M = 1.5
# Lap start: the place start sees the first pair (s 12) from 1.2 m before it (s 10.8); the finish place is
# 7.0 and the last pair 3 m before it (race_original.yaml places).
START_PAIR_S = 12.0
FINISH_S = 7.0
FINISH_PAIR_S = 4.0
# sim.track as race_original.yaml (barrier height 0.30 m, gap 0.5 m beyond the edge line).
TRACK = {'seed': 5, 'barrier_height_m': 0.30, 'barrier_gap_m': 0.5}
# Another part of the track this close to a marker blocks it: barrier face 0.825 m from the centre line
# plus the marker gap 0.10 m and the plate's half width 0.19 m (geometry._check_markers) = 1.11 m, taken as 1.2;
# the checker has the last word.
FOREIGN_TRACK_M = 1.2


# ---------------------------------------------------------------------------
# Fit
# ---------------------------------------------------------------------------

def load_csv(path):
    a = np.loadtxt(path, delimiter=',', comments='#')
    return a[:, :2]


def initial_pieces(xy):
    """Douglas-Peucker of the heading over the station (as fit3.py): pieces (length, heading change) and the
    start pose. Heading change over a piece is constant curvature, i.e. an arc."""
    P = np.vstack([xy, xy[:1]])
    d = np.diff(P, axis=0)
    ds = np.hypot(d[:, 0], d[:, 1])
    s = np.concatenate([[0.0], np.cumsum(ds)])
    h = np.unwrap(np.arctan2(d[:, 1], d[:, 0]))
    sh = (s[:-1] + s[1:]) / 2.0
    tol = math.radians(HEADING_TOL_DEG)
    out = [0]

    def split(lo, hi):
        x, y = sh[lo:hi + 1], h[lo:hi + 1]
        e = np.abs(y - (y[0] + (y[-1] - y[0]) * (x - x[0]) / (x[-1] - x[0])))
        i = int(np.argmax(e))
        if e[i] > tol and hi - lo > 2:
            split(lo, lo + i)
            split(lo + i, hi)
        else:
            out.append(hi)
    split(0, len(sh) - 1)
    idx = sorted(set(out))
    vs = np.append(sh[idx], sh[0] + s[-1])
    vh = np.append(h[idx], h[idx[0]] + round((h[-1] - h[0]) / (2 * math.pi)) * 2 * math.pi)
    start = np.array([np.interp(sh[0], s, P[:, 0]), np.interp(sh[0], s, P[:, 1]), vh[0]])
    return np.diff(vs), np.diff(vh), start, s[-1]


def integrate(start, lens, dhs):
    """Piece start poses (n, 3) and the end pose; exact arcs."""
    x, y, h = start
    poses = []
    for l, dh in zip(lens, dhs):
        poses.append((x, y, h))
        if abs(dh) < 1e-12:
            x, y = x + l * math.cos(h), y + l * math.sin(h)
        else:
            k = dh / l
            x, y = x + (math.sin(h + dh) - math.sin(h)) / k, y - (math.cos(h + dh) - math.cos(h)) / k
        h += dh
    return np.array(poses), (x, y, h)


def distances(xy, start, lens, dhs):
    """Signed distance (left positive) from every point to the nearest piece (arcs and segments, exact)."""
    poses, _ = integrate(start, lens, dhs)
    x, y, h = poses[:, 0:1], poses[:, 1:2], poses[:, 2:3]
    l, dh = np.asarray(lens)[:, None], np.asarray(dhs)[:, None]
    flat = np.abs(dh) < 1e-12
    k = np.where(flat, 1.0, dh / l)                 # signed curvature (1.0 stands in on a straight)
    sg = np.sign(k)
    c, s = np.cos(h), np.sin(h)
    px, py = xy[None, :, 0], xy[None, :, 1]
    dx, dy = px - x, py - y
    # straight: along / left of the segment
    along, left = c * dx + s * dy, -s * dx + c * dy
    d_st = np.hypot(along - np.clip(along, 0.0, l), left)
    sg_st = np.where(left < 0, -d_st, d_st)
    # arc: centre r to the left of the start pose (r signed)
    cx, cy = x - s / k, y + c / k
    sweep = np.mod(sg * (np.arctan2(py - cy, px - cx) - np.arctan2(y - cy, x - cx)), 2 * math.pi)
    lateral = sg * (np.abs(1.0 / k) - np.hypot(px - cx, py - cy))
    ex, ey = x + (np.sin(h + dh) - np.sin(h)) / k, y - (np.cos(h + dh) - np.cos(h)) / k
    near = np.minimum(np.hypot(px - ex, py - ey), np.hypot(dx, dy))
    sg_arc = np.where(sweep <= np.abs(dh), lateral, np.where(lateral < 0, -near, near))
    val = np.where(flat, sg_st, sg_arc)
    i = np.argmin(np.abs(val), axis=0)
    return val[i, np.arange(len(xy))]


def merge_kinks(lens, dhs):
    """Merge every arc with a radius below NEAR_STRAIGHT_RADIUS_M and a heading change of at most KINK_MAX_DEG
    whose two neighbours are near-straight into the longer neighbour; returns the new pieces and how many."""
    lens, dhs, count = list(lens), list(dhs), 0
    while True:
        n = len(lens)
        r = [math.inf if abs(d) < 1e-12 else l / abs(d) for l, d in zip(lens, dhs)]
        for i in range(n):
            if (r[i] < NEAR_STRAIGHT_RADIUS_M and abs(dhs[i]) <= math.radians(KINK_MAX_DEG)
                    and r[i - 1] >= NEAR_STRAIGHT_RADIUS_M and r[(i + 1) % n] >= NEAR_STRAIGHT_RADIUS_M):
                j = i - 1 if lens[i - 1] >= lens[(i + 1) % n] else (i + 1) % n
                lens[j] += lens[i]
                dhs[j] += dhs[i]
                del lens[i], dhs[i]
                count += 1
                break
        else:
            return np.array(lens), np.array(dhs), count


def lm(fun, x, iters=40):
    """Levenberg-Marquardt with a forward-difference Jacobian."""
    lam, r = 1e-3, fun(x)
    f = r @ r
    slow = 0
    for _ in range(iters):
        J = np.empty((len(r), len(x)))
        for j in range(len(x)):
            e = np.zeros(len(x))
            e[j] = 1e-6
            J[:, j] = (fun(x + e) - r) / 1e-6
        A, g = J.T @ J, J.T @ r
        for _ in range(12):
            step = np.linalg.solve(A + lam * np.diag(np.diag(A) + 1e-9), -g)
            r2 = fun(x + step)
            f2 = r2 @ r2
            if f2 < f:
                slow = slow + 1 if f - f2 < 1e-4 * f else 0
                x, r, f, lam = x + step, r2, f2, lam / 3.0
                break
            lam *= 4.0
        else:
            break
        if np.max(np.abs(step)) < 1e-7 or slow >= 3:     # converged: three steps of under 0.01 % gain
            break
    return x


class Fit:
    """Pieces (length, heading change; heading change fixed 0 on a straight) and the start pose."""

    def __init__(self, xy, lens, dhs, start, turn, closure_weight=CLOSURE_WEIGHT, floor=()):
        self.xy, self.turn, self.closure_weight = xy, turn, closure_weight
        self.floor = list(floor)       # indices of pieces that must keep a radius of at least NEAR_STRAIGHT_RADIUS_M
        self.lens, self.dhs, self.start = np.array(lens, float), np.array(dhs, float), np.array(start, float)
        self.straight = np.abs(self.dhs) < 1e-12

    def unpack(self, x):
        n = len(self.lens)
        m = ~self.straight
        dhs = np.zeros(n)
        dhs[m] = x[3 + n:]
        return x[:3], x[3:3 + n], dhs

    def pack(self):
        return np.concatenate([self.start, self.lens, self.dhs[~self.straight]])

    def residual(self, x):
        start, lens, dhs = self.unpack(x)
        _, end = integrate(start, lens, dhs)
        pen = []
        for l, dh in zip(lens, dhs):
            pen.append(PENALTY_WEIGHT * max(0.0, abs(dh) / max(l, 1e-3) - 1.0 / RADIUS_MIN_M))
            pen.append(PENALTY_WEIGHT * max(0.0, SHORT_PIECE_M - l))
        w = self.closure_weight
        for i in self.floor:      # same penalty form as the minimum radius above
            pen.append(FLOOR_WEIGHT * max(0.0, abs(dhs[i]) / max(lens[i], 1e-3) - 1.0 / (NEAR_STRAIGHT_RADIUS_M * FLOOR_MARGIN)))
        close = [w * (end[0] - start[0]), w * (end[1] - start[1]), w * (end[2] - start[2] - self.turn)]
        return np.concatenate([distances(self.xy, start, lens, dhs), close, pen])

    def run(self, iters=40):
        x = lm(self.residual, self.pack(), iters)
        self.start, self.lens, self.dhs = (v.copy() for v in self.unpack(x))

    def max_error(self):
        return float(np.max(np.abs(distances(self.xy, self.start, self.lens, self.dhs))))


# ---------------------------------------------------------------------------
# Course pieces: rounding and the closure snap
# ---------------------------------------------------------------------------

def radius_of(piece):
    return math.inf if piece[0] == 'straight' else piece[2]


def to_pieces(lens, dhs):
    """(kind, length, radius, angle_rad) in the yaml's precision (6 decimals; the angle in degrees)."""
    out = []
    for l, dh in zip(lens, dhs):
        if abs(dh) < 1e-12:
            out.append(['straight', round(l, 6), 0.0, 0.0])
        else:
            out.append(['arc', 0.0, round(l / abs(dh), 6), math.radians(round(math.degrees(dh), 6))])
    return out


def piece_end(pcs, start):
    x, y, h = start
    for kind, l, r, a in pcs:
        if kind == 'straight':
            x, y = x + l * math.cos(h), y + l * math.sin(h)
        else:
            k = math.copysign(1.0 / r, a)
            x, y = x + (math.sin(h + a) - math.sin(h)) / k, y - (math.cos(h + a) - math.cos(h)) / k
            h += a
    return x, y, h


def closure_error(pcs, start, turn):
    x, y, h = piece_end(pcs, start)
    return math.hypot(x - start[0], y - start[1]), abs(h - start[2] - turn)


def snap(pcs, start, turn):
    """Adjust the longest near-straight piece's length and the last arc's radius and angle (Newton, three unknowns, three
    closure equations) so that the loop closes to numerical precision; then round those three numbers."""
    # The longest near-straight piece takes the length (a straight: its length; an arc: its radius, angle kept)
    # and the last corner arc the radius and angle: a heading change is never moved to a tighter piece.
    plen = [p[1] if p[0] == 'straight' else p[2] * abs(p[3]) for p in pcs]
    a = max((i for i, p in enumerate(pcs) if radius_of(p) >= NEAR_STRAIGHT_RADIUS_M), key=lambda i: plen[i])
    b = max(i for i, p in enumerate(pcs) if p[0] == 'arc' and p[2] < NEAR_STRAIGHT_RADIUS_M)
    slot = 1 if pcs[a][0] == 'straight' else 2

    def F(u):
        q = [list(p) for p in pcs]
        q[a][slot], q[b][2], q[b][3] = u
        x, y, h = piece_end(q, start)
        return np.array([x - start[0], y - start[1], h - start[2] - turn])
    u = np.array([pcs[a][slot], pcs[b][2], pcs[b][3]])
    for _ in range(30):
        f = F(u)
        if np.max(np.abs(f)) < 1e-13:
            break
        J = np.empty((3, 3))
        for j in range(3):
            e = np.zeros(3)
            e[j] = 1e-7
            J[:, j] = (F(u + e) - f) / 1e-7
        u = u - np.linalg.solve(J, f)
    pcs[a][slot], pcs[b][2], pcs[b][3] = round(u[0], 6), round(u[1], 6), math.radians(round(math.degrees(u[2]), 6))
    return pcs


# ---------------------------------------------------------------------------
# Markers
# ---------------------------------------------------------------------------

class PairFinder:
    def __init__(self, ref, length, centre_samples, barriers, plate_m):
        self.plate_half = plate_m / 2.0
        self.ref, self.length = ref, length
        self.barriers = [b.polygon() for b in barriers]
        self.bar_c = np.array([(b.x, b.y) for b in barriers])
        self.cs = np.array(centre_samples)
        w = LANE_WIDTH_M + MARKER_BEYOND_EDGE_M
        self.d = (w, -w)

    def markers(self, s, first_id=1):
        """The pair at station s: left marker then right, facing the camera 1.2 m before s on the lane."""
        vx, vy, vh = self.ref.pose((s - MARKER_VIEW_BACK_M) % self.length)
        cx, cy, _ = geo.camera_pose(vx, vy, vh)
        out = []
        for k, d in enumerate(self.d):
            mx, my, _ = self.ref.pose(s % self.length, d)
            facing = math.atan2(cy - my, cx - mx)
            out.append(Marker(first_id + k, round(mx, 3), round(my, 3), MARKER_Z_M, math.radians(round(math.degrees(facing), 1))))
        return out

    def valid(self, s):
        """Both markers in view from 1.5 m before s and over PAIR_RUN_M of track at d 0, +-0.1 m (the test
        test_race_marker_pairs_visible), and no other part of the track beside them."""
        pair = self.markers(s)
        c = type('C', (), {'size_m': MARKER_SIZE_M, 'max_range_m': MARKER_RANGE_M, 'markers': pair, 'hall': None})
        for back in (PAIR_VIEW_D_M, MARKER_VIEW_BACK_M):      # 1.5 m before, and from the view place 1.2 m before
            if sorted(i for i, _ in geo.visible_markers(c, *self.ref.pose((s - back) % self.length))) != [1, 2]:
                return False
        for m in pair:
            dist = np.hypot(self.cs[:, 0] - m.x, self.cs[:, 1] - m.y)
            far = np.abs((self.cs[:, 2] - s + self.length / 2) % self.length - self.length / 2) > 4.0
            if dist[far].min() < FOREIGN_TRACK_M:
                return False
        half = self.plate_half
        for m in pair:
            # the checker's rule (geometry._check_markers): the whole plate PLATE_GAP_M from every barrier
            near = np.hypot(self.bar_c[:, 0] - m.x, self.bar_c[:, 1] - m.y) < 2.0 + half
            for i in np.nonzero(near)[0]:
                for px, py in geo._plate_points(m, half):
                    if geo._poly_signed_dist(px, py, self.barriers[i]) < geo.PLATE_GAP_M:
                        return False
            if any(geo._poly_signed_dist(m.x, m.y, self.barriers[i]) < geo.MARKER_GAP_M for i in np.nonzero(near)[0]):
                return False
        for d in (0.0, 0.10, -0.10):
            run = best = 0
            for i in range(int(round(4.5 / 0.01)) + 1):
                ids = {m for m, _ in geo.visible_markers(c, *self.ref.pose((s - i * 0.01) % self.length, d))}
                run = run + 1 if ids == {1, 2} else 0
                best = max(best, run)
            if (best - 1) * 0.01 < PAIR_RUN_M:
                return False
        return True

    def near(self, target, reach, lo=None, hi=None):
        """The valid station nearest to target within +-reach (0.5 m steps), else None."""
        for k in range(int(reach / 0.5) + 1):
            for s in ((target,) if k == 0 else (target - 0.5 * k, target + 0.5 * k)):
                if (lo is None or s > lo) and (hi is None or s < hi) and self.valid(s):
                    return s
        return None


def corners(ref, pieces):
    """Runs of consecutive pieces with a radius below NEAR_STRAIGHT_RADIUS_M: (entry station, smallest radius)."""
    out, s, cur = [], 0.0, None
    for p in pieces:
        if radius_of(p) < NEAR_STRAIGHT_RADIUS_M:
            cur = [s, radius_of(p)] if cur is None else [cur[0], min(cur[1], radius_of(p))]
        elif cur is not None:
            out.append(tuple(cur))
            cur = None
        s += p[1] if p[0] == 'straight' else p[2] * abs(p[3])
    if cur is not None:
        out.append(tuple(cur))
    return out


def choose_pairs(finder, pieces, length, log):
    """Pair stations in lap order (from the pair that the start sees): braking zones, the start and finish
    pairs, then equal steps of at most MARKER_SPACING_M between them."""
    stations = {}
    for s in (START_PAIR_S, FINISH_PAIR_S):
        if not finder.valid(s):
            raise SystemExit(f'the pair at s {s} (start / finish) is not in view on this course')
        stations[s] = 'fixed'
    for entry, rmin in corners(finder.ref, pieces):
        if rmin <= BRAKING_RADIUS_M and entry > 1.0:
            # a pair between BRAKING_LEAD_M + BRAKING_REACH_M and the view distance before the entry already serves
            # the corner (not cyclic: a corner that close after s 0 does not see the pairs at the lap's end)
            if any(entry - BRAKING_LEAD_M - BRAKING_REACH_M <= s <= entry - PAIR_VIEW_D_M for s in stations):
                log(f'braking zone at s {entry:.2f} (r {rmin:.3f} m): served by a pair already there')
                continue
            s = finder.near(entry - BRAKING_LEAD_M, BRAKING_REACH_M, hi=entry - PAIR_VIEW_D_M)
            log(f'braking zone at s {entry:.2f} (r {rmin:.3f} m): pair at {s}')
            if s is not None:
                stations[round(s, 2)] = 'brake'

    def order(s):
        return (s - START_PAIR_S) % length
    skip = set()
    while True:
        lap = sorted(stations, key=order)
        gaps = [((order(b) - order(a) if i < len(lap) - 1 else length - order(a)), a)
                for i, (a, b) in enumerate(zip(lap, lap[1:] + lap[:1]))]
        big = [(g, a) for g, a in gaps if g > MARKER_SPACING_M + 1e-9 and a not in skip]
        if not big:
            break
        g, a = max(big)
        n = math.ceil(g / MARKER_SPACING_M)
        s = finder.near((a + g / n) % length, g / n / 3.0)
        if s is None:
            s = finder.near((a + g / 2) % length, g / 2 - 1.0)
        if s is None:
            log(f'no marker pair possible in the gap of {g:.1f} m after s {a}')
            skip.add(a)
        else:
            stations[round(s, 2)] = 'fill'
    return sorted(stations, key=order), stations


# ---------------------------------------------------------------------------
# Output
# ---------------------------------------------------------------------------

def num(v, nd=6):
    t = f'{round(v, nd) + 0.0:.{nd}f}'.rstrip('0')
    return t + '0' if t.endswith('.') else t


def write_yaml(path, name, cmdline, frame, pieces, markers, pair_s, kinds, length, stats, finish_offset=0.0):
    L = []
    w = L.append
    w('# Centre line derived from TUMFTM racetrack-database (LGPL-3.0), https://github.com/TUMFTM/racetrack-database,')
    w('# itself from OpenStreetMap data,')
    w('# (c) OpenStreetMap contributors, ODbL 1.0, https://www.openstreetmap.org/copyright. This file is made')
    w('# available under the ODbL 1.0.')
    w(f'# Race track "{name}": a real circuit at 1:{SCALE:g} (openspec change add-race-track, design.md section 1).')
    w('# SIMULATOR ONLY. Generated, not edited: ' + cmdline)
    w(f'# {length:.1f} m, one lane {2 * LANE_WIDTH_M:.2f} m wide (edge lines {LANE_WIDTH_M} m either side of the centre line, line')
    w(f'# centres), no centre line, barriers 0.30 m high {TRACK["barrier_gap_m"]} m beyond each edge line (sim.track).')
    w(f'# Fit: {len(pieces)} pieces, largest distance from a CSV point to the centre line {stats["max"] * 100:.1f} cm,')
    w(f'# 95th percentile {stats["p95"] * 100:.1f} cm, smallest radius {stats["rmin"]:.3f} m (the minimum is 0.585 m).')
    w('# Course frame: origin at the start of the main straight (the longest run of pieces of radius >= 30 m), x along it. A CSV point (x, y)')
    w(f'# is at course frame (u, v) = R(-h) * ((x, y) / {SCALE:g} - ({num(frame[0], 9)}, {num(frame[1], 9)})), h = {num(frame[2], 9)} rad,')
    w('# R(a) the rotation by a; the driving direction is the CSV point order.')
    w('format: 2')
    w(f'name: {name}')
    w('frame_id: course')
    w('')
    w('style:')
    w(f'  lane_width_m: {LANE_WIDTH_M}     # centre line to edge line (line centres): a 0.65 m track')
    w('  line_width_m: 0.03')
    w('')
    w('sim:')
    w('  world_pose: {x: 2.0, y: -3.0, yaw_deg: 10.0}')
    w('  start: start')
    w('  track:')
    w(f'    seed: {TRACK["seed"]}')
    w(f'    barrier_height_m: {TRACK["barrier_height_m"]:.2f}   # 6 m at scale: camera features and the 0.146 m depth-scan plane')
    w(f'    barrier_gap_m: {TRACK["barrier_gap_m"]}       # edge line centre to the barrier face')
    w('')
    w('markers:')
    w('  dictionary: DICT_APRILTAG_36h11')
    w(f'  size_m: {MARKER_SIZE_M}')
    w(f'  max_range_m: {MARKER_RANGE_M}')
    w('  # Pairs as in race_original.yaml: one marker each side at station s, 0.3 m beyond the edge line, both')
    w('  # facing the camera of a rover on the lane 1.2 m before s. Pairs about 20 m before the corners with a')
    gap = max((b - a) % length for a, b in zip(pair_s, pair_s[1:] + pair_s[:1]))
    w(f'  # radius of {BRAKING_RADIUS_M} m or less (places view_brake_N), the others in steps of at most {MARKER_SPACING_M:g} m where a')
    w(f'  # pair can stand (largest gap {gap:.2f} m), a')
    w(f'  # pair at s {START_PAIR_S:g} (seen from the place start) and one before the finish place (s {FINISH_PAIR_S:g}).')
    w('  list:')
    for k, s in enumerate(pair_s):
        w(f'    # pair {k + 1}, s {s:g} ({kinds[s]})')
        for m in markers[2 * k:2 * k + 2]:
            w(f'    - {{id: {m.id}, x: {num(m.x, 3)}, y: {num(m.y, 3)}, z: {m.z}, facing_deg: {num(math.degrees(m.facing), 1)}}}')
    w('')
    w('roads:')
    w('  - id: track')
    w('    lanes: one')
    w('    start: {x: 0.0, y: 0.0, yaw_deg: 0.0}')
    w('    closed: true')
    w('    pieces:')
    s = 0.0
    for kind, l, r, a in pieces:
        if kind == 'straight':
            w(f'      - {{kind: straight, length_m: {num(l)}}}   # s {s:.2f}')
            s += l
        else:
            w(f'      - {{kind: arc, radius_m: {num(r)}, angle_deg: {num(math.degrees(a))}}}   # s {s:.2f}')
            s += r * abs(a)
    w('')
    w('places:')
    w(f'  - {{name: start, road: track, lane: forward, s: {START_PAIR_S - MARKER_VIEW_BACK_M:g}}}')
    if finish_offset:
        w(f'  # finish: on the offline race line ({name}_race_line.csv: offset d {finish_offset:g} m at s {FINISH_S:g}). The line is')
        w("  # the route's path in a race session and the lap's goal must lie on it (as race_original.yaml's finish).")
        w(f'  - {{name: finish, road: track, lane: forward, s: {FINISH_S:g}, offset: {finish_offset:g}}}')
    else:
        w(f'  - {{name: finish, road: track, lane: forward, s: {FINISH_S:g}}}')
    n = 0
    for s, kind in zip(pair_s, (kinds[s] for s in pair_s)):
        if kind == 'brake':
            n += 1
            w(f'  - {{name: view_brake_{n}, road: track, lane: forward, s: {num(s - MARKER_VIEW_BACK_M, 2)}}}')
    with open(path, 'w', encoding='utf-8') as f:
        f.write('\n'.join(L) + '\n')


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('csv')
    ap.add_argument('out')
    ap.add_argument('--name', default='race_monza')
    # Default as race_original.yaml. Smaller where two parts of a circuit run close together: the checker wants every
    # lane and line 0.3 m from every barrier (geometry.CLEARANCE_M); the least possible is 0.3 + the line's outer
    # edge 0.015 m = 0.315 m.
    ap.add_argument('--barrier-gap-m', type=float, default=TRACK['barrier_gap_m'])
    # Offset d (left positive) of the place finish from the lane centre: the offline race line's offset there
    # (tools/raceline_map.py on this course file; the line does not depend on the places), so that the race
    # lap's goal lies on the line. 0 = on the lane centre.
    ap.add_argument('--finish-offset', type=float, default=0.0)
    a = ap.parse_args(argv)
    log = print
    TRACK['barrier_gap_m'] = a.barrier_gap_m

    xy = load_csv(a.csv) / SCALE
    lens, dhs, start, csv_len = initial_pieces(xy)
    turn = round(float(np.sum(dhs)) / (2 * math.pi)) * 2 * math.pi
    log(f'{a.csv}: {len(xy)} points, scaled lap {csv_len:.1f} m, total turning {math.degrees(turn):.0f} deg, '
        f'{len(lens)} initial pieces')
    fit = Fit(xy, lens, dhs, start, turn)
    fit.run()
    log(f'first fit: max error {fit.max_error() * 100:.1f} cm')
    lens, dhs, merged = merge_kinks(fit.lens, fit.dhs)
    if merged:
        fit = Fit(xy, lens, dhs, fit.start, turn, REFIT_CLOSURE_WEIGHT)
        fit.run(300)
        log(f'{merged} short bend(s) between near-straight pieces merged into a neighbour, refit: max error '
            f'{fit.max_error() * 100:.1f} cm')
        rad = fit.lens / np.maximum(np.abs(fit.dhs), 1e-12)
        floor = [i for i in range(len(rad)) if NEAR_STRAIGHT_RADIUS_M * (1 - NEAR_STRAIGHT_BAND) <= rad[i] < NEAR_STRAIGHT_RADIUS_M]
        if floor:
            fit = Fit(xy, fit.lens, fit.dhs, fit.start, turn, REFIT_CLOSURE_WEIGHT, floor)
            fit.run(300)
            log(f'{len(floor)} piece(s) just under {NEAR_STRAIGHT_RADIUS_M:g} m lengthened to it, refit: max error '
                f'{fit.max_error() * 100:.1f} cm')
    err = np.abs(distances(xy, fit.start, fit.lens, fit.dhs))
    log(f'{len(fit.lens)} pieces, max error {err.max() * 100:.1f} cm, p95 {np.percentile(err, 95) * 100:.1f} cm')

    # Start at the beginning of the main straight: the longest run of consecutive pieces with a radius of at least
    # NEAR_STRAIGHT_RADIUS_M (cyclic), as the course frame's origin.
    radius = np.where(np.abs(fit.dhs) < 1e-12, np.inf, fit.lens / np.maximum(np.abs(fit.dhs), 1e-12))
    near, n = radius >= NEAR_STRAIGHT_RADIUS_M, len(fit.lens)
    best, i0, main_len = -1.0, 0, 0.0
    for i in range(n):
        if near[i] and not near[i - 1]:
            j, tot = i, 0.0
            while near[j % n] and j - i < n:
                tot += fit.lens[j % n]
                j += 1
            if tot > best:
                best, i0, main_len = tot, i, tot
    poses, _ = integrate(fit.start, fit.lens, fit.dhs)
    frame = tuple(float(v) for v in poses[i0])
    lens = np.roll(fit.lens, -i0)
    dhs = np.roll(fit.dhs, -i0)
    pcs = to_pieces(lens, dhs)
    c0 = closure_error(pcs, (0.0, 0.0, 0.0), turn)
    pcs = snap(pcs, (0.0, 0.0, 0.0), turn)
    c1 = closure_error(pcs, (0.0, 0.0, 0.0), turn)
    log(f'closure after rounding {c0[0] * 1000:.3f} mm {math.degrees(c0[1]):.5f} deg; after the snap '
        f'{c1[0] * 1000:.6f} mm {math.degrees(c1[1]):.6f} deg')
    rmin = min(p[2] for p in pcs if p[0] == 'arc')
    length = sum(p[1] if p[0] == 'straight' else p[2] * abs(p[3]) for p in pcs)
    log(f'lap {length:.2f} m, main straight {main_len:.2f} m, smallest radius {rmin:.3f} m')

    # Fit numbers against the scaled CSV in the course frame, from the final (rounded, snapped) pieces.
    c, s_ = math.cos(-frame[2]), math.sin(-frame[2])
    local = (xy - frame[:2]) @ np.array([[c, s_], [-s_, c]])
    err = np.abs(distances(local, (0.0, 0.0, 0.0), np.array([p[1] if p[0] == 'straight' else p[2] * abs(p[3]) for p in pcs]),
                           np.array([0.0 if p[0] == 'straight' else p[3] for p in pcs])))
    stats = {'max': float(err.max()), 'p95': float(np.percentile(err, 95)), 'rmin': rmin}
    log(f'final fit: max error {stats["max"] * 100:.2f} cm, p95 {stats["p95"] * 100:.2f} cm')

    # Marker pairs: place them on the road of the fit.
    cmdline = 'track_from_centerline.py ' + ' '.join(v if v.startswith('--') else os.path.basename(v)
                                                  for v in (argv if argv is not None else sys.argv[1:]))
    road = {'id': 'track', 'lanes': 'one', 'start': {'x': 0.0, 'y': 0.0, 'yaw_deg': 0.0}, 'closed': True,
            'pieces': [{'kind': 'straight', 'length_m': p[1]} if p[0] == 'straight' else
                       {'kind': 'arc', 'radius_m': p[2], 'angle_deg': round(math.degrees(p[3]), 6)} for p in pcs]}
    bare = parse_course({'format': 2, 'name': a.name, 'frame_id': 'course', 'roads': [road],
                         'sim': {'track': TRACK},
                         'markers': {'dictionary': 'DICT_APRILTAG_36h11', 'size_m': MARKER_SIZE_M,
                                     'list': [{'id': 1, 'x': 0, 'y': 0, 'z': 0.25, 'facing_deg': 0}]}})
    ref = geo.RefLine(bare.roads[0])
    barriers = geo.track_barriers(bare, {'track': ref}, LANE_WIDTH_M)
    cs = [(*ref.pose(s)[:2], s) for s in np.arange(0.0, ref.length, 0.1)]
    finder = PairFinder(ref, ref.length, cs, barriers, geo.marker_plate_m(bare))
    pair_s, kinds = choose_pairs(finder, pcs, ref.length, log)
    markers = []
    for k, s in enumerate(pair_s):
        markers += finder.markers(s, 2 * k + 1)
    log(f'{len(pair_s)} marker pairs at s ' + ', '.join(f'{s:g}' for s in pair_s))
    write_yaml(a.out, a.name, cmdline, frame, pcs, markers, pair_s, kinds, length, stats, a.finish_offset)
    lay = geo.build(load_course(a.out))      # the course checker: closure, radii, barriers, markers
    log(f'course checker passed: {lay.stats}')


if __name__ == '__main__':
    main()
