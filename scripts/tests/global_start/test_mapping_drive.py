"""The mapping drives of scripts/global_start (openspec change add-global-course-start, 2.1 and 2.4):
the routes the lane goals take, read from the course's route graph as Nav2's route server does.

Run in the dev container with the workspace sourced:
  python3 -m pytest scripts/tests/global_start"""

import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.realpath(os.path.join(HERE, '..', '..', '..'))
sys.path.insert(0, os.path.join(REPO, 'src', 'driving_scenarios', 'test'))
from driving_scenarios.scenario import load_scenario  # noqa: E402
from test_routes import act_routes  # noqa: E402

DIR = os.path.join(REPO, 'scripts', 'global_start')


def drive(name):
    sc = load_scenario(os.path.join(DIR, name + '.yaml'))
    return sc, act_routes(sc)


def test_the_mapping_drive_covers_both_lanes_and_the_cross_road():
    sc, routes = drive('mapping_drive')
    driven = {p for _, _, pieces, _ in routes for p in pieces}
    roads = {p.id for p in sc.layout.pieces if p.id.startswith(('loop/', 'cross/'))}
    assert roads and roads <= driven
    assert sum(length for _, length, _, _ in routes) == pytest.approx(69.9, abs=1.0)


def test_the_one_way_drive_keeps_to_the_forward_lane():
    sc, routes = drive('mapping_drive_one_way')
    driven = {p for _, _, pieces, _ in routes for p in pieces}
    assert driven == {p.id for p in sc.layout.pieces if p.id.startswith('loop/F')}


@pytest.mark.parametrize('name', ['mapping_drive', 'mapping_drive_one_way'])
def test_time_for_each_act_and_what_it_needs(name):
    sc, routes = drive(name)
    for act, length, _, _ in routes:
        assert act.timeout_s >= 4 * length / 0.30 - 1
    assert sc.session.course_markers == 'off' and sc.session.speed_profile == 'rover'
