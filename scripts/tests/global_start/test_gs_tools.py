"""scripts/global_start/gs_tools.py: the carried cases' scenario files and session options, as the
runner's own loader and the course read them. Dev container, workspace sourced."""

import math
import os
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.realpath(os.path.join(HERE, '..', '..', '..'))
sys.path.insert(0, os.path.join(REPO, 'scripts', 'global_start'))
sys.path.insert(0, os.path.join(REPO, 'src', 'driving_scenarios', 'test'))
import gs_eval as ev  # noqa: E402
import gs_tools  # noqa: E402
from driving_scenarios.scenario import load_scenario  # noqa: E402
from route_check import Routes  # noqa: E402

# tasks.md 2.11: how far apart the two places are (m along, or None) and in heading (deg).
APART = {'start_one_a': (2.40, 0.0), 'start_blind': (None, 180.0), 'next_bay': (0.65, 0.0), 'opposite': (None, 180.0),
         'cross_half_metre': (0.50, 0.0)}


@pytest.mark.parametrize('case', sorted(gs_tools.CASES))
def test_a_carried_case(case, tmp_path):
    c = gs_tools.CASES[case]
    s = gs_tools.carried_setup(case, str(tmp_path))
    sc = load_scenario(str(tmp_path / s['scenario']))
    here = sc.init.position.pose
    believed = c.get('told', c['believed'])
    if 'place' in believed:
        p = next(p.pose for p in sc.layout.places if p.name == believed['place'])
    else:
        p = (*believed['pose'][:2], math.radians(believed['pose'][2]))
    dist, turn = APART[case]
    if dist is not None:
        assert math.hypot(p[0] - here.x, p[1] - here.y) == pytest.approx(dist, abs=0.01)
    assert abs(math.degrees(ev.wrap(p[2] - here.yaw))) == pytest.approx(turn, abs=0.1)
    # The spawn is that pose in the Gazebo world.
    x, y, yaw = (float(v) for v in next(o for o in s['session'] if o.startswith('--spawn=')).split('=')[1].split(','))
    w = sc.layout.course.sim_world_pose
    back = ev.compose((w.x, w.y, w.yaw), (here.x, here.y, here.yaw))
    assert (x, y) == pytest.approx(back[:2], abs=1e-3) and abs(math.remainder(yaw - math.degrees(back[2]), 360.0)) < 0.01
    # The goal is far enough ahead of the believed place for the lines to speak: more than 2 m of route.
    goal = next(a for a in sc.story if a.name == s['goal_act'])
    g = goal.action.position.pose if hasattr(goal.action, 'position') else next(
        q for q in sc.layout.places if q.name == c['goal']['place'])
    gx, gy = (g.x, g.y) if hasattr(g, 'x') else g.pose[:2]
    assert Routes(sc.layout).route(p[0], p[1], gx, gy)[0] > 2.0


@pytest.mark.parametrize('case', sorted(gs_tools.CASES))
def test_the_session_takes_the_options(case, tmp_path):
    from test_lane_borrow import between, start_text
    options = between(start_text(), 'COURSE="hall"\n', 'NAME="sim_session_${DOMAIN}"', include_last=False)
    s = gs_tools.carried_setup(case, str(tmp_path))
    r = subprocess.run(['bash', '-c', 'set -euo pipefail\n' + options, '_', *s['session']], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr


def test_the_nodes_of_the_study():
    import gs_hall
    from course_map.geometry import lane_map
    from course_map.route_graph import route_graph
    nodes = {f['properties']['id']: f['geometry']['coordinates'] for f in route_graph(lane_map(gs_hall.layout('hall')))['features']
             if f['geometry']['type'] == 'Point'}
    assert nodes[214][:2] == pytest.approx(gs_tools.CASES['opposite']['believed']['pose'][:2], abs=1e-3)
    assert nodes[169][:2] == pytest.approx(gs_tools.CASES['opposite']['stands']['pose'][:2], abs=1e-3)


def test_the_half_of_the_loop_ends_with_the_east_half_circle():
    lay = gs_tools_layout()
    samples = []
    for i in range(400):                      # the forward lane from the start, 0.05 m a sample
        x, y, _ = gs_hall_lane(lay, 0.2 + 0.05 * i)
        samples.append({'t': 0.1 * i, 'x': x, 'y': y})
    end = gs_tools.half_loop_end(samples)
    assert 0.2 + 0.5 * end == pytest.approx(11.283, abs=0.06)    # hall.yaml: 5 m straight and pi * 2 m of arc
    assert gs_tools.half_loop_end(samples[:100]) is None


def gs_tools_layout():
    import gs_hall
    return gs_hall.layout('hall')


def gs_hall_lane(lay, s):
    import gs_hall
    return gs_hall.pose_of(lay, {'road': 'loop', 'lane': 'forward', 's': s})
