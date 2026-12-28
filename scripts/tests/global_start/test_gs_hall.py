"""The poses of the global course start probes (scripts/global_start/poses.yaml, gs_hall.py) in the
hall: where they are, and that the rover never stands in or is moved into anything.

Run in the dev container with the workspace sourced:
  python3 -m pytest scripts/tests/global_start"""

import math
import os
import sys

import pytest

DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'global_start')
sys.path.insert(0, DIR)
import gs_hall  # noqa: E402
from course_map import geometry  # noqa: E402

CFG = gs_hall.load(os.path.join(DIR, 'poses.yaml'))
LAY = gs_hall.layout(CFG['course'])
# The rover's outline from base_link (driving_scenarios README, min_clearance_m): front, rear, half width.
FRONT, REAR, HALF = 0.237, 0.066, 0.108


def clearance(pose):
    """Smallest distance of the rover's outline to a wall or an object of the hall."""
    h = LAY.course.hall
    c, s = math.cos(pose[2]), math.sin(pose[2])
    best = math.inf
    for i in range(11):
        for across in (-HALF, 0.0, HALF):
            a = -REAR + (FRONT + REAR) * i / 10
            x, y = pose[0] + c * a - s * across, pose[1] + s * a + c * across
            best = min(best, x - h.x_min, h.x_max - x, y - h.y_min, h.y_max - y,
                       *(geometry._poly_signed_dist(x, y, geometry.object_polygon(o)) for o in h.objects))
    return best


def test_the_sets():
    assert len(CFG['sets']['cold']) == 12       # tasks.md 2.3: at least 12 poses; 5 trials each: 60


def test_the_poses_are_the_places_of_the_course():
    places = {p.name: p.pose for p in LAY.places}
    assert gs_hall.pose_of(LAY, CFG['poses']['bay_parallel']) == pytest.approx(places['park_P1'])
    assert gs_hall.pose_of(LAY, CFG['poses']['cross_forward']) == pytest.approx(places['goal_cross'], abs=1e-6)
    lane = {k: v for k, v in CFG['poses']['east_backward'].items() if k != 'place'}
    a, b = gs_hall.pose_of(LAY, lane), places['goal_east']
    assert a[:2] == pytest.approx(b[:2], abs=1e-6) and abs(math.remainder(a[2] - b[2], 2 * math.pi)) < 1e-6


def test_the_straights_poses_are_half_a_turn_apart():
    for name in ('forward', 'backward'):
        a = gs_hall.pose_of(LAY, CFG['poses'][f'bottom_{name}'])
        b = gs_hall.pose_of(LAY, CFG['poses'][f'top_{name}'])
        assert (b[0], b[1]) == pytest.approx((-a[0], -a[1]), abs=0.03)
        assert abs(math.remainder(b[2] - a[2] - math.pi, 2 * math.pi)) < 1e-6


@pytest.mark.parametrize('name', sorted(CFG['poses']))
def test_nothing_is_in_the_way(name):
    spec = CFG['poses'][name]
    pose = gs_hall.pose_of(LAY, spec)
    for trial in range(1, 6):
        p = gs_hall.shifted(pose, name, trial, 'park' in str(spec.get('place')))
        assert clearance(p) > 0.05
        assert p == gs_hall.shifted(pose, name, trial, 'park' in str(spec.get('place')))
    path = gs_hall.path_of(LAY, spec, 2.0, 0.015)
    assert all(clearance(p) > 0.05 for p in path)
    last = pose
    for p in path:                              # no jump
        assert math.hypot(p[0] - last[0], p[1] - last[1]) < 0.02
        assert abs(math.remainder(p[2] - last[2], 2 * math.pi)) < math.radians(1.0)
        last = p


def test_the_first_trial_is_on_the_pose_and_the_others_are_not():
    pose = gs_hall.pose_of(LAY, CFG['poses']['top_forward'])
    shifts = [gs_hall.shifted(pose, 'top_forward', t, False) for t in range(1, 6)]
    assert shifts[0] == pose and len(set(shifts)) == 5
    assert all(math.hypot(p[0] - pose[0], p[1] - pose[1]) <= math.hypot(0.20, 0.06) for p in shifts)
