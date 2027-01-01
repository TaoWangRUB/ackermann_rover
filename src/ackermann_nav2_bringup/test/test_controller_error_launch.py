"""Where nav2_bringup.launch.py switches controller_error_from_rosout on: lanes in a simulator
session (SIM_SESSION in the environment, as start_sim_session.sh sets it for every process, and
sim time), with every speed profile; nowhere else.

No ROS graph: the parameters of the nodes the launch file would start are read back (helpers of
test_speed_params_launch.py).
"""

import importlib.util
import os

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
SWITCH = 'controller_error_from_rosout'


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


helpers = _load('speed_params_helpers_reason', os.path.join(HERE, 'test_speed_params_launch.py'))
LANES = helpers.ON_LANES
FREE = helpers.ROVER


def _session(monkeypatch, name):
    if name:
        monkeypatch.setenv('SIM_SESSION', name)
    else:
        monkeypatch.delenv('SIM_SESSION', raising=False)


def _same(value):
    # The lane trees are copied to a new temporary directory for every launch.
    return '<tree copy>' if 'ackermann_nav2_bringup-follow_lane-' in str(value) else value


def _all(arguments):
    return {name: (count, {k: _same(v) for k, v in merged.items()})
            for name, (count, merged) in helpers.nodes(arguments).items()}


@pytest.mark.parametrize('speed_params', ['', helpers.SIM_SPEED_FILE, helpers.RACE_SPEED_FILE],
                         ids=['rover_speed', 'sim_speed', 'race'])
def test_on_in_a_simulator_session_with_every_speed_profile(monkeypatch, speed_params):
    _session(monkeypatch, 'sim_session_78')
    arguments = dict(LANES, use_sim_time='true', speed_params=speed_params)
    assert helpers.nodes(arguments)['bt_navigator'][1][SWITCH] is True


@pytest.mark.parametrize('session, sim_time', [
    (None, 'false'), (None, 'true'), ('', 'true'), ('sim_session_78', 'false')])
def test_off_outside_a_simulator_session(monkeypatch, session, sim_time):
    _session(monkeypatch, session)
    assert helpers.nodes(dict(LANES, use_sim_time=sim_time))['bt_navigator'][1][SWITCH] is False


def test_off_without_lanes(monkeypatch):
    _session(monkeypatch, 'sim_session_78')
    found = helpers.nodes(dict(FREE, use_sim_time='true'))['bt_navigator'][1]
    assert found[SWITCH] is False
    assert found['navigate_to_pose.plugin'] == 'nav2_bt_navigator::NavigateToPoseNavigator'


@pytest.mark.parametrize('arguments', [LANES, FREE], ids=['lanes', 'free'])
def test_the_session_changes_nothing_but_the_switch(monkeypatch, arguments):
    _session(monkeypatch, None)
    without = _all(dict(arguments, use_sim_time='true'))
    _session(monkeypatch, 'sim_session_78')
    within = _all(dict(arguments, use_sim_time='true'))
    changed = {(name, key) for name, (_, merged) in within.items() for key, value in merged.items()
               if without[name][1].get(key, '<none>') != value}
    assert set(within) == set(without)
    assert {name: count for name, (count, _) in within.items()} == \
        {name: count for name, (count, _) in without.items()}
    assert changed == ({('bt_navigator', SWITCH)} if arguments is LANES else set())


@pytest.mark.parametrize('name', sorted(
    f for f in os.listdir(os.path.join(helpers.PKG_DIR, 'config')) if f.endswith('.yaml')))
def test_no_parameter_file_switches_it_on(name):
    with open(os.path.join(helpers.PKG_DIR, 'config', name)) as f:
        section = (yaml.safe_load(f) or {}).get('bt_navigator', {}).get('ros__parameters', {})
    assert section.get(SWITCH, False) is False
