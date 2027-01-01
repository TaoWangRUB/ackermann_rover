"""What the bay parking scenarios need from the runner (openspec change add-bay-parking): the
session key bay_parking (scenario, session.env, the runner's check, --describe, run_scenario.sh),
the lane guard around the bay the rover leaves, and the parking scenario files."""

import os

import pytest
import yaml

from conftest import COURSE_DIR, SCENARIO_DIR
from driving_scenarios import cli
from driving_scenarios.runner import session_misfits
from driving_scenarios.scenario import load_scenario
from fakes import ENVIRON, SESSION, FakeSim, make_runner
from test_lane_borrow import BASE, SCENARIO_ENV, load, refused, run_session_block

PARKING_SCENARIOS = ('park_and_leave', 'park_bay_occupied', 'park_beside_parked', 'park_nose_in',
                     'park_parallel', 'park_parallel_beside_parked')


# -- the session key ------------------------------------------------------------------------

def test_bay_parking_key(write_scenario):
    assert load(write_scenario, BASE).session.bay_parking == 'any'
    for written, read in (('true', 'true'), ('false', 'false'), ('any', 'any'), ("'true'", 'true')):
        sc = load(write_scenario, BASE + f'session: {{bay_parking: {written}}}\n')
        assert sc.session.bay_parking == read
    refused(write_scenario, BASE + 'session: {bay_parking: maybe}\n', 'session.bay_parking')
    # Bay parking needs the frenet lane controller (start_sim_session.sh --bay-parking refuses mppi).
    refused(write_scenario, BASE + 'session: {lane_controller: mppi, bay_parking: true}\n',
            'session.bay_parking', 'frenet')
    assert load(write_scenario, BASE + 'session: {lane_controller: mppi, bay_parking: false}\n') \
        .session.bay_parking == 'false'


def scenario(tmp_path, bay_parking='any', story=None, init=None):
    d = {'format': 1, 'name': 'test_scenario', 'description': 'a test', 'course': 'hall',
         'session': {'lane_controller': 'frenet', 'bay_parking': bay_parking},
         'init': {'position': init or {'course': {'x': 0.0, 'y': 0.0, 'yaw_deg': 0.0}}},
         'story': story or [{'act': 'pause', 'action': {'wait': 1.0}}]}
    p = tmp_path / 'test_scenario.yaml'
    p.write_text(yaml.safe_dump(d, sort_keys=False))
    return load_scenario(str(p), course_dir=COURSE_DIR)


@pytest.mark.parametrize('needs, runs, fits', [
    ('true', 'true', True),
    ('true', 'false', False),
    ('false', 'false', True),
    ('false', 'true', False),
    ('any', 'true', True),
    ('any', 'false', True),
    ('any', None, True),      # a session.env written before the key existed fits a scenario that needs none
    ('true', None, False),
    ('false', None, False),
])
def test_session_misfits_bay_parking(tmp_path, needs, runs, fits):
    sc = scenario(tmp_path, needs)
    session = {k: v for k, v in SESSION.items() if k != 'BAY_PARKING'}
    if runs is not None:
        session['BAY_PARKING'] = runs
    out = session_misfits(sc, session, ENVIRON)
    assert out == ([] if fits else [f'bay parking: the scenario needs {needs}, the session runs {runs or "?"}'])


def test_runner_refuses_a_session_without_bay_parking(tmp_path):
    # A scenario that needs bay parking on a session without it: NOT RUN with the reason, nothing armed.
    sc = scenario(tmp_path, 'true')
    runner, sim, rover, world, lines = make_runner(sc, session=dict(SESSION, BAY_PARKING='false'))
    r = runner.run()
    assert r['verdict'] == 'NOT RUN'
    assert 'bay parking: the scenario needs true, the session runs false' in r['reason']
    assert rover.arm_commands == 0
    runner, sim, rover, world, lines = make_runner(sc, session=dict(SESSION, BAY_PARKING='true'))
    assert runner.run()['verdict'] == 'PASS'


def test_describe_gives_bay_parking(write_scenario):
    for v in ('true', 'false', 'any'):
        sc = load(write_scenario, BASE + f'session: {{bay_parking: {v}}}\n')
        assert f'SCENARIO_BAY_PARKING={v}' in cli.describe(sc)


# -- run_scenario.sh --------------------------------------------------------------------------

@pytest.mark.parametrize('needs, runs, misfit', [
    ('true', 'true', ''),
    ('true', 'false', 'bay parking: the scenario needs true, the session runs false'),
    ('true', '', 'bay parking: the scenario needs true, the session runs ?'),
    ('false', 'true', 'bay parking: the scenario needs false, the session runs true'),
    ('false', 'false', ''),
    ('any', 'true', ''),
    ('any', '', ''),
])
def test_run_scenario_session_misfits(tmp_path, needs, runs, misfit):
    env = dict(SCENARIO_ENV, SCENARIO_BAY_PARKING=needs)
    if runs:
        env['SESS_BAY_PARKING'] = runs
    out = run_session_block(tmp_path, 'session_misfits\n', **env)
    assert out.strip() == misfit


@pytest.mark.parametrize('needs, flag', [('true', True), ('false', False), ('any', False)])
def test_run_scenario_starts_a_session_with_bay_parking(tmp_path, needs, flag):
    out = run_session_block(tmp_path, 'start_session\necho "FAILED=${START_FAILED}"\n',
                            **dict(SCENARIO_ENV, SCENARIO_BAY_PARKING=needs))
    start = next(line for line in out.splitlines() if line.startswith('START '))
    assert start.startswith('START --domain 72 --course hall --start start --course-start place:start')
    assert ('--bay-parking' in start.split()) == flag
    assert '--lane-controller frenet' in start
    assert 'FAILED=false' in out


def test_run_scenario_refuses_an_unknown_bay_parking(tmp_path):
    out = run_session_block(tmp_path, 'start_session || echo "RC=$?"\necho "FAILED=${START_FAILED}"\n',
                            **dict(SCENARIO_ENV, SCENARIO_BAY_PARKING='maybe'))
    assert 'unknown bay parking maybe' in out and 'RC=1' in out and 'FAILED=true' in out
    assert 'START ' not in out


# -- the lane guard around the bay the rover leaves -------------------------------------------

BAY = {'id': 'B1', 'polygon': [[0.5, 0.25], [2.5, 0.25], [2.5, 0.9], [0.5, 0.9]]}


def leaving(tmp_path):
    # The rover stands in bay B1 (0.6 m from the fake lane's centre y = 0) and drives to a goal
    # on the lane; the fake rover drives straight there.
    story = [{'act': 'out', 'action': {'acquire_position': {'course': {'x': 2.0, 'y': 0.0, 'yaw_deg': 0.0}}},
              'timeout_s': 60.0, 'expect': {'goal': 'succeeded'}}]
    return scenario(tmp_path, story=story, init={'course': {'x': 1.5, 'y': 0.6, 'yaw_deg': 0.0}})


def test_the_bay_the_rover_leaves_is_not_leaving_the_lanes(tmp_path):
    # Bay parking (design D8, D11): base_link inside the bay it stood in when the act started
    # does not stop the run; once out of it the guard applies as before.
    sc = leaving(tmp_path)
    runner, sim, rover, world, lines = make_runner(sc, sim=FakeSim(x=1.5, y=0.6),
                                                   session=dict(SESSION, BAY_PARKING='true'), bays=[BAY])
    r = runner.run()
    assert 'left the lanes' not in (r['reason'] or ''), r['reason']
    assert r['acts'][0]['goal']['status'] == 'succeeded'
    assert runner.samples[0].y > 0.5


def test_the_guard_still_holds_outside_that_bay(tmp_path):
    # Without the start bay in the lane map, or without bay parking in the session, the same
    # drive is stopped at once.
    sc = leaving(tmp_path)
    runner, sim, rover, world, lines = make_runner(sc, sim=FakeSim(x=1.5, y=0.6),
                                                   session=dict(SESSION, BAY_PARKING='true'), bays=[])
    r = runner.run()
    assert r['verdict'] == 'ABORTED' and 'base_link left the lanes' in r['reason']
    runner, sim, rover, world, lines = make_runner(sc, sim=FakeSim(x=1.5, y=0.6), bays=[BAY])
    r = runner.run()
    assert r['verdict'] == 'ABORTED' and 'base_link left the lanes' in r['reason']


# -- the parking scenario files ---------------------------------------------------------------

def package(name):
    return load_scenario(os.path.join(SCENARIO_DIR, name + '.yaml'), course_dir=COURSE_DIR)


@pytest.mark.parametrize('name', PARKING_SCENARIOS)
def test_parking_scenarios_need_bay_parking(name):
    sc = package(name)
    assert sc.session.bay_parking == 'true'
    assert sc.session.lane_controller == 'frenet'
    assert sc.session.speed_profile == 'sim'


def test_no_other_scenario_asks_for_bay_parking():
    for f in sorted(os.listdir(SCENARIO_DIR)):
        name = f[:-5]
        if f.endswith('.yaml') and name not in PARKING_SCENARIOS:
            assert package(name).session.bay_parking == 'any', name


def _box(sc, eid):
    e = sc.entity(eid)
    return e.pose.x, e.pose.y, e.length_m, e.width_m


def test_occupied_bay_expects_the_refusal():
    sc = package('park_bay_occupied')
    (act,) = sc.story
    assert act.action.position.place == 'park_A2'
    assert act.expect['goal'] == 'aborted' and act.expect['error_code'] == 94
    assert 'bay A2' in act.expect['reason_contains']
    # The box stands in A2 (x -2.01 to -1.63, y 2.40 to 2.95).
    x, y, length, width = _box(sc, 'box_in_A2')
    assert -2.01 < x < -1.63 and 2.40 < y < 2.95


def test_beside_parked_boxes_are_in_the_neighbour_bays():
    nose = package('park_beside_parked')
    assert [a.action.position.place for a in nose.story] == ['park_A2']
    for eid, (x_lo, x_hi) in (('box_in_A1', (-1.63, -1.25)), ('box_in_A3', (-2.39, -2.01))):
        x, y, length, width = _box(nose, eid)
        assert x_lo < x < x_hi and 2.40 < y < 2.95, eid
    par = package('park_parallel_beside_parked')
    assert [a.action.position.place for a in par.story] == ['park_P1']
    x, y, length, width = _box(par, 'box_in_P2')
    assert -1.25 < x < -0.60 and 2.40 < y < 2.72
    # Between the boxes in A1 and A3 the stack refuses A2; judged as the refusal of park_bay_occupied.
    assert nose.story[0].expect == {'goal': 'aborted', 'error_code': 94,
                                    'reason_contains': 'no manoeuvre into bay A2', 'min_clearance_m': 0.05,
                                    'lane_deviation': {'max_m': 0.20}}
    assert nose.story[0].expect == package('park_bay_occupied').story[0].expect
    # The limits beside P2 are those of park_parallel.
    assert par.story[0].expect['stop_error'] == package('park_parallel').story[0].expect['stop_error']
    assert par.story[0].expect['goal'] == 'succeeded'


def test_park_and_leave_story():
    sc = package('park_and_leave')
    assert [a.action.position.place for a in sc.story] == ['park_A2', 'start', 'park_P1', 'start']
    assert all(a.expect['goal'] == 'succeeded' for a in sc.story)
    assert sc.story[0].expect['stop_error'] == package('park_nose_in').story[0].expect['stop_error']
    assert sc.story[2].expect['stop_error'] == package('park_parallel').story[0].expect['stop_error']
