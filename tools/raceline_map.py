#!/usr/bin/env python3
"""Offline racing line in the track's Frenet frame, and a speed-colored map.

The line is a periodic lateral offset d(s) of the track center line, written
in the Frenet coordinates (s, d) of that center line: s is the station along
the track, d is the offset to its left. It is found by the same linearized
minimum-curvature method as artifacts/ai/race-track/evidence/raceline_estimate.py
(the offset is a periodic cubic B-spline; its second derivative plus the
center line's curvature squared drives the curvature to zero), then refined
with weights that favor the slow corners. A forward/backward pass turns the
line's curvature into a speed profile at the race profile's limits
(3 m/s^2 lateral, 3 m/s^2 along, 10 m/s top; all settable).

The lateral room keeps the whole rover between the painted lines, including
the front corner's swing on the tightest corner of the track:

    d_max = lane_width - line_width/2 - rover_half_width - front_swing

with front_swing = sqrt((Rmin + rover_half_width)^2 + rover_front^2)
                   - (Rmin + rover_half_width)

With the rover half width 0.108 m (course_map geometry.py, measured 2026-12-17)
that is 0.177 m for race_original (Rmin 1.0 m) and 0.166 m for Monza (Rmin
0.65 m); the scenario limits and race_lane_limit_m round the swing up to the
millimetre first, 0.176 and 0.165 m. With the half width 0.087 m used before
they were 0.197 and 0.186 m, the limits of openspec add-race-track.

Inputs:
  * a course yaml (format 2, the track road is its first road), or
  * a fitted center line json ({"start": [x, y, yaw], "pieces": [...]}) as in
    artifacts/ai/race-track/evidence/monza_fit.json (race_monza's course file
    is still task 1.5 of add-race-track).

Outputs, per track: a CSV of the line and a PNG map whose line is colored by
speed, plus a one-line summary on stdout.

Run in the dev container (numpy, scipy, matplotlib):

  python3 tools/raceline_map.py \
      --course src/course_map/config/courses/race_original.yaml

  python3 tools/raceline_map.py \
      --fit artifacts/ai/race-track/evidence/monza_fit.json --name race_monza
"""

import argparse
import json
import math
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / 'src' / 'course_map'))

from course_map.course import Piece, Pose2, Road, load_course  # noqa: E402
from course_map.geometry import (  # noqa: E402
    ROVER_FRONT_M, ROVER_HALF_WIDTH_M, RefLine)

DEFAULT_LANE_WIDTH_M = 0.325   # race track: 0.65 m between the edge line centres
DEFAULT_LINE_WIDTH_M = 0.03    # the race courses' paint
DEFAULT_VMAX_MPS = 10.0
DEFAULT_AY_MPS2 = 3.0
DEFAULT_ACCEL_MPS2 = 3.0
DEFAULT_DECEL_MPS2 = 3.0
SAMPLES_PER_M = 10.0           # 0.1 m between samples
CONTROLS_PER_M = 2.0           # 0.5 m between B-spline control points
REWEIGHT_ROUNDS = 4
CURVATURE_SMOOTH = 5           # samples (0.5 m) for the speed profile


# ---------------------------------------------------------------------------
# Track center line
# ---------------------------------------------------------------------------

@dataclass
class Track:
    name: str
    ref: RefLine
    lane_width: float
    line_width: float
    source: str

    @property
    def length(self) -> float:
        return self.ref.length

    @property
    def min_radius(self) -> float:
        radii = [s.radius for s in self.ref.segs if math.isfinite(s.radius)]
        return min(radii) if radii else math.inf


def load_track(args) -> Track:
    if args.course:
        course = load_course(args.course)
        if course.format != 2 or not course.roads:
            raise SystemExit(f'{args.course}: a race track needs a format-2 course with roads')
        road = course.roads[0]
        name = args.name or course.name
        lane_width = args.lane_width if args.lane_width is not None else course.style.lane_width_m
        line_width = args.line_width if args.line_width is not None else course.style.line_width_m
        return Track(name, RefLine(road), lane_width, line_width, str(args.course))

    data = json.loads(Path(args.fit).read_text())
    pieces = []
    for i, p in enumerate(data['pieces']):
        kind = p['kind']
        if kind == 'straight':
            pieces.append(Piece(kind='straight', length=float(p['length_m'])))
        elif kind == 'arc':
            angle = math.radians(float(p['angle_deg']))
            radius = float(p['radius_m'])
            pieces.append(Piece(kind='arc', length=radius * abs(angle), radius=radius, angle=angle))
        else:
            raise SystemExit(f'{args.fit}: pieces[{i}]: unknown kind {kind!r}')
    road = Road(id='track', start=Pose2(*map(float, data['start'])), pieces=pieces,
                closed=True, lanes='one')
    name = args.name or Path(args.fit).stem.replace('_fit', '')
    lane_width = args.lane_width if args.lane_width is not None else DEFAULT_LANE_WIDTH_M
    line_width = args.line_width if args.line_width is not None else DEFAULT_LINE_WIDTH_M
    return Track(name, RefLine(road), lane_width, line_width, str(args.fit))


def front_swing(radius: float) -> float:
    """How far the outer front corner reaches past the rear axle's offset (m)."""
    if not math.isfinite(radius) or radius <= 0.0:
        return 0.0
    return (math.hypot(radius + ROVER_HALF_WIDTH_M, ROVER_FRONT_M)
            - (radius + ROVER_HALF_WIDTH_M))


def offset_limit(track: Track, forced=None) -> tuple:
    """(maximum |d| of the line, its front swing, the reason line)."""
    swing = front_swing(track.min_radius)
    room = (track.lane_width - track.line_width / 2.0 - ROVER_HALF_WIDTH_M - swing)
    if forced is not None:
        limit = forced
        why = f'{limit:.3f} m (--max-offset)'
    else:
        limit = room
        why = (f'{limit:.3f} m = {track.lane_width:.3f} lane - {track.line_width / 2.0:.3f} '
               f'line half - {ROVER_HALF_WIDTH_M:.3f} rover half - {swing:.3f} front swing '
               f'(Rmin {track.min_radius:.3f} m)')
    if limit <= 0.01:
        raise SystemExit(f'no lateral room left: {why}')
    return limit, swing, why


def centerline(track: Track, n: int) -> tuple:
    """Samples at stations s (midpoints), their pose and curvature."""
    s = (np.arange(n) + 0.5) * track.length / n
    pose = [track.ref.pose(float(v)) for v in s]
    x = np.array([p[0] for p in pose])
    y = np.array([p[1] for p in pose])
    h = np.array([p[2] for p in pose])
    k = np.array([track.ref.segs[track.ref.index(float(v))].k for v in s])
    return s, x, y, h, k


# ---------------------------------------------------------------------------
# Frenet-frame racing line
# ---------------------------------------------------------------------------

def spline_matrices(s: np.ndarray, length: float, m: int):
    """Periodic cubic B-spline basis B and its second derivative DD."""
    from scipy.sparse import lil_matrix
    h = length / m
    b = lil_matrix((len(s), m))
    dd = lil_matrix((len(s), m))
    for i, sv in enumerate(s):
        u = sv / h
        j = int(u)
        t = u - j
        w = ((1 - t) ** 3 / 6, (3 * t ** 3 - 6 * t ** 2 + 4) / 6,
             (-3 * t ** 3 + 3 * t ** 2 + 3 * t + 1) / 6, t ** 3 / 6)
        d2 = ((1 - t), (3 * t - 2), (1 - 3 * t), t)
        for q in range(4):
            b[i, (j + q - 1) % m] += w[q]
            dd[i, (j + q - 1) % m] += d2[q] / h ** 2
    return b.tocsr(), dd.tocsr()


def curvature(x: np.ndarray, y: np.ndarray) -> tuple:
    """Signed curvature and segment length of a closed polyline (finite differences)."""
    dx = (np.roll(x, -1) - np.roll(x, 1)) / 2.0
    dy = (np.roll(y, -1) - np.roll(y, 1)) / 2.0
    ddx = np.roll(x, -1) - 2.0 * x + np.roll(x, 1)
    ddy = np.roll(y, -1) - 2.0 * y + np.roll(y, 1)
    den = np.maximum(dx * dx + dy * dy, 1e-12)
    k = (dx * ddy - dy * ddx) / den ** 1.5
    ds = np.hypot(np.roll(x, -1) - x, np.roll(y, -1) - y)
    return k, ds


def smooth_periodic(v: np.ndarray, window: int) -> np.ndarray:
    if window <= 1:
        return v
    window = min(window, len(v))
    kernel = np.ones(window) / window
    return np.convolve(np.r_[v[-(window // 2):], v, v[:window // 2]], kernel, 'valid')


def speed_profile(k: np.ndarray, ds: np.ndarray, vmax: float, ay: float,
                  accel: float, decel: float) -> np.ndarray:
    """Highest speed at every sample that respects curvature and accel/decel."""
    v = np.minimum(vmax, np.sqrt(ay / np.maximum(np.abs(k), 1e-9)))
    for _ in range(4):
        for _ in range(3):
            for i in range(len(v)):
                j = (i + 1) % len(v)
                v[j] = min(v[j], math.sqrt(v[i] ** 2 + 2.0 * accel * ds[i]))
            # Braking: a point is limited by the next point and the distance to it.
            for i in range(len(v) - 1, -1, -1):
                j = (i + 1) % len(v)
                v[i] = min(v[i], math.sqrt(v[j] ** 2 + 2.0 * decel * ds[i]))
    return v


def lap_time(ds: np.ndarray, v: np.ndarray) -> float:
    return float(np.sum(ds / np.maximum(0.5 * (v + np.roll(v, -1)), 0.05)))


def racing_line(track: Track, limit: float, n: int, m: int, vmax: float,
                ay: float, accel: float, decel: float):
    """Return the line samples and their speed profile."""
    from scipy.optimize import lsq_linear
    from scipy.sparse import diags, identity, vstack

    s, x, y, h, k = centerline(track, n)
    nx, ny = -np.sin(h), np.cos(h)
    b, dd = spline_matrices(s, track.length, m)

    w = np.ones(n)
    best = None
    for _ in range(REWEIGHT_ROUNDS):
        a = vstack([diags(w) @ (dd + diags(k ** 2) @ b), 1e-3 * identity(m)]).tocsr()
        rhs = np.r_[-w * k, np.zeros(m)]
        fit = lsq_linear(a, rhs, bounds=(-limit, limit), max_iter=60, method='trf', tol=1e-6)
        d = np.asarray(b @ fit.x).ravel()
        xr = x + d * nx
        yr = y + d * ny
        kr, ds = curvature(xr, yr)
        ks = smooth_periodic(kr, CURVATURE_SMOOTH)
        v = speed_profile(ks, ds, vmax, ay, accel, decel)
        t = lap_time(ds, v)
        if best is None or t < best[0]:
            best = (t, d, kr, ds, v, xr, yr)
        w = w / np.sqrt(np.maximum(v, 1.0))
        w /= w.mean()

    t, d, kr, ds, v, xr, yr = best
    return dict(s=s, k=k, d=d, x=xr, y=yr, k_line=kr, ds=ds, v=v, lap=t)


# ---------------------------------------------------------------------------
# Plot
# ---------------------------------------------------------------------------

def plot(track: Track, result: dict, center: tuple, limit: float, out: Path,
         vmax: float) -> None:
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection
    from matplotlib.colors import Normalize

    s, x, y, h, k = center
    nx, ny = -np.sin(h), np.cos(h)
    w = track.lane_width
    left = np.column_stack([x + w * nx, y + w * ny])
    right = np.column_stack([x - w * nx, y - w * ny])
    surface = np.vstack([left, right[::-1]])

    xr, yr, v = result['x'], result['y'], result['v']
    pts = np.column_stack([xr, yr])
    segs = np.stack([pts, np.roll(pts, -1, axis=0)], axis=1)
    v_seg = 0.5 * (v + np.roll(v, -1))

    dx, dy = np.ptp(x), np.ptp(y)
    fig_w = 12.0
    fig_h = max(6.0, min(16.0, fig_w * dy / max(dx, 1e-9) + 2.0))
    fig, ax = plt.subplots(figsize=(fig_w, fig_h))
    bg = '#0f1014'
    fig.patch.set_facecolor(bg)
    ax.set_facecolor(bg)

    ax.add_patch(plt.Polygon(surface, closed=True, facecolor='#2b2d33', edgecolor='none',
                             zorder=0))
    ax.plot(left[:, 0], left[:, 1], color='#f2f2f2', lw=1.4, zorder=2)
    ax.plot(right[:, 0], right[:, 1], color='#f2f2f2', lw=1.4, zorder=2)
    ax.plot(x, y, color='#8a8d95', lw=0.9, ls=(0, (3, 3)), zorder=2)

    # White halo under the colored line so it reads on the dark track.
    halo = LineCollection(segs, colors='white', linewidths=6.0, alpha=0.22, zorder=3)
    ax.add_collection(halo)
    cmap = plt.get_cmap('turbo')
    norm = Normalize(vmin=0.0, vmax=vmax)
    line = LineCollection(segs, cmap=cmap, norm=norm, linewidths=3.4, zorder=4)
    line.set_array(v_seg)
    ax.add_collection(line)

    # Start/finish across the track at s = 0.
    ax.plot([left[0, 0], right[0, 0]], [left[0, 1], right[0, 1]],
            color='white', lw=3.0, solid_capstyle='butt', zorder=5)
    ax.annotate('', xy=(xr[3], yr[3]), xytext=(xr[0], yr[0]),
                arrowprops=dict(arrowstyle='-|>', color='white', lw=1.8), zorder=6)
    ax.text(left[0, 0] + 0.02 * dx, left[0, 1] + 0.02 * dy, 'start / finish',
            color='#e8e8e8', fontsize=9, ha='left', va='bottom', zorder=6)

    center_lap = result['center_lap']
    gain = 100.0 * (result['lap'] / center_lap - 1.0) if center_lap else 0.0
    vmin = float(np.min(v))
    ax.set_title(f'{track.name} — offline racing line (Frenet)',
                 color='white', fontsize=16, pad=28, loc='left')
    ax.annotate(f'lap {result["lap"]:.2f} s   vs centre line {center_lap:.2f} s '
                f'({gain:+.1f} %)   ·   top {v.max():.2f} m/s   ·   min {vmin:.2f} m/s'
                f'   ·   lateral use ±{limit:.3f} m',
                xy=(0.0, 1.0), xycoords='axes fraction', xytext=(0.0, 6.0),
                textcoords='offset points', color='#b9bcc4', fontsize=10,
                va='bottom')
    ax.set_aspect('equal')
    ax.set_axis_off()
    ax.autoscale_view()
    ax.margins(0.03)

    cbar = fig.colorbar(line, ax=ax, fraction=0.035, pad=0.02)
    cbar.set_label('speed [m/s]', color='#d8dae0')
    cbar.ax.yaxis.set_tick_params(color='#d8dae0')
    cbar.outline.set_edgecolor('#d8dae0')
    plt.setp(plt.getp(cbar.ax.axes, 'yticklabels'), color='#d8dae0')

    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=200, bbox_inches='tight', facecolor=fig.get_facecolor())
    plt.close(fig)


def plot_frenet(track: Track, result: dict, out: Path, vmax: float) -> None:
    """The line in the track's own Frenet coordinates: station s against offset d."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection
    from matplotlib.colors import Normalize

    s, d, v = result['s'], result['d'], result['v']
    w = track.lane_width
    # No wrap segment here: it would draw from s = T back to s = 0 across the strip.
    pts = np.column_stack([s, d])
    segs = np.stack([pts[:-1], pts[1:]], axis=1)
    v_seg = 0.5 * (v[:-1] + v[1:])
    cmap = plt.get_cmap('turbo')
    norm = Normalize(vmin=0.0, vmax=vmax)

    fig, ax = plt.subplots(figsize=(14.0, 3.7))
    bg = '#0f1014'
    fig.patch.set_facecolor(bg)
    ax.set_facecolor(bg)
    ax.fill_between([0.0, track.length], -w, w, color='#2b2d33', zorder=0)
    ax.axhline(w, color='#f2f2f2', lw=1.2, zorder=1)
    ax.axhline(-w, color='#f2f2f2', lw=1.2, zorder=1)
    ax.axhline(0.0, color='#8a8d95', lw=0.8, ls=(0, (3, 3)), zorder=1)
    for x in (0.0, track.length):
        ax.axvline(x, color='white', lw=1.0, alpha=0.7, zorder=1)

    halo = LineCollection(segs, colors='white', linewidths=5.5, alpha=0.22, zorder=2)
    ax.add_collection(halo)
    line = LineCollection(segs, cmap=cmap, norm=norm, linewidths=3.2, zorder=3)
    line.set_array(v_seg)
    ax.add_collection(line)

    ax.set_xlim(0.0, track.length)
    ax.set_ylim(-w * 1.18, w * 1.18)
    ax.set_xlabel('station s [m]', color='#d8dae0')
    ax.set_ylabel('offset d [m]', color='#d8dae0')
    ax.tick_params(colors='#b9bcc4')
    for spine in ax.spines.values():
        spine.set_color('#4a4d55')
    ax.grid(color='#2a2c32', lw=0.6, zorder=0)
    ax.set_title(f'{track.name} — Frenet trajectory (s, d), coloured by speed',
                 color='white', fontsize=13, loc='left', pad=26)
    ax.annotate(f'lap {result["lap"]:.2f} s   ·   max |d| {np.max(np.abs(d)):.3f} m '
                f'of the {w:.3f} m track half-width',
                xy=(0.0, 1.0), xycoords='axes fraction', xytext=(0.0, 6.0),
                textcoords='offset points', color='#b9bcc4', fontsize=9, va='bottom')
    cbar = fig.colorbar(line, ax=ax, fraction=0.025, pad=0.015)
    cbar.set_label('speed [m/s]', color='#d8dae0')
    cbar.ax.yaxis.set_tick_params(color='#d8dae0')
    cbar.outline.set_edgecolor('#d8dae0')
    plt.setp(plt.getp(cbar.ax.axes, 'yticklabels'), color='#d8dae0')

    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=200, bbox_inches='tight', facecolor=fig.get_facecolor())
    plt.close(fig)


def write_csv(path: Path, track: Track, result: dict) -> None:
    s, d, x, y, v = result['s'], result['d'], result['x'], result['y'], result['v']
    ds, k = result['ds'], result['k_line']
    xp, yp = np.roll(x, -1), np.roll(y, -1)
    heading = np.arctan2(yp - y, xp - x)
    v_seg = 0.5 * (v + np.roll(v, -1))
    t = np.r_[0.0, np.cumsum(ds[:-1] / v_seg[:-1])]
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('w') as f:
        f.write('s_m,d_m,x_m,y_m,heading_rad,curvature_1pm,speed_mps,time_s\n')
        for i in range(len(s)):
            f.write(f'{s[i]:.4f},{d[i]:.5f},{x[i]:.5f},{y[i]:.5f},{heading[i]:.6f},'
                    f'{k[i]:.6f},{v[i]:.5f},{t[i]:.4f}\n')


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    src = parser.add_mutually_exclusive_group(required=True)
    src.add_argument('--course', help='format-2 course yaml (first road is the track)')
    src.add_argument('--fit', help='fitted center line json (start + pieces)')
    parser.add_argument('--name', help='track name in the plot (default: course name)')
    parser.add_argument('--out', default=str(REPO / 'artifacts' / 'ai' / 'race-track'
                                             / 'evidence' / 'raceline'),
                        help='output directory (default: %(default)s)')
    parser.add_argument('--lane-width', type=float, default=None,
                        help='center line to edge line (m); default: the course style')
    parser.add_argument('--line-width', type=float, default=None,
                        help='paint width (m); default: the course style')
    parser.add_argument('--max-offset', type=float, default=None,
                        help='override the lateral limit derived from the track')
    parser.add_argument('--vmax', type=float, default=DEFAULT_VMAX_MPS)
    parser.add_argument('--ay', type=float, default=DEFAULT_AY_MPS2,
                        help='lateral acceleration (m/s^2)')
    parser.add_argument('--accel', type=float, default=DEFAULT_ACCEL_MPS2,
                        help='forward acceleration (m/s^2)')
    parser.add_argument('--decel', type=float, default=DEFAULT_DECEL_MPS2,
                        help='braking (m/s^2)')
    parser.add_argument('--samples-per-meter', type=float, default=SAMPLES_PER_M)
    parser.add_argument('--controls-per-meter', type=float, default=CONTROLS_PER_M)
    parser.add_argument('--no-csv', action='store_true')
    args = parser.parse_args()

    if args.vmax <= 0 or args.ay <= 0 or args.accel <= 0 or args.decel <= 0:
        raise SystemExit('vmax, ay, accel and decel must be positive')

    track = load_track(args)
    limit, swing, why = offset_limit(track, args.max_offset)
    n = max(400, int(round(track.length * args.samples_per_meter)))
    m = max(32, int(round(track.length * args.controls_per_meter)))
    print(f'{track.name}: {track.length:.2f} m loop, Rmin {track.min_radius:.3f} m, '
          f'{n} samples, {m} control points')
    print(f'lateral room: {why}')

    center = centerline(track, n)
    kc, dsc = curvature(center[1], center[2])
    vc = speed_profile(kc, dsc, args.vmax, args.ay, args.accel, args.decel)
    center_lap = lap_time(dsc, vc)

    result = racing_line(track, limit, n, m, args.vmax, args.ay, args.accel, args.decel)
    result['center_lap'] = center_lap
    result['center_v'] = vc
    gain = 100.0 * (result['lap'] / center_lap - 1.0)
    print(f'centre line: {center_lap:.2f} s at vmax {args.vmax:g} m/s '
          f'(ay {args.ay:g}, accel/decel {args.accel:g}/{args.decel:g})')
    print(f'racing line: {result["lap"]:.2f} s ({gain:+.1f} %), '
          f'top {result["v"].max():.2f} m/s, min {result["v"].min():.2f} m/s, '
          f'length {result["ds"].sum():.2f} m, max |d| {np.max(np.abs(result["d"])):.4f} m')

    out = Path(args.out)
    stem = track.name
    png = out / f'{stem}.png'
    plot(track, result, center, limit, png, args.vmax)
    print(f'wrote {png}')
    frenet = out / f'{stem}_frenet.png'
    plot_frenet(track, result, frenet, args.vmax)
    print(f'wrote {frenet}')
    if not args.no_csv:
        csv = out / f'{stem}.csv'
        write_csv(csv, track, result)
        print(f'wrote {csv}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
