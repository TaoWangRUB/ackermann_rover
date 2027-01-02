"""The speed profile argument of nav2_bringup.launch.py (speed_params).

No ROS graph: launch_setup is called on a launch context and the parameter lists of the nodes
it returns are read back (the files written by RewrittenYaml included), in the order the nodes
would load them. Without speed_params the controller server and the velocity smoother get the
values the rover has always had; with the simulator's file they get the simulator's, and no
other node changes.
"""

import importlib.util
import os

import pytest
import yaml
from launch import LaunchContext
from launch.actions import GroupAction
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node
from launch_ros.descriptions import ComposableNode
from launch_ros.utilities import evaluate_parameters

PKG_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RACE_SPEED_FILE = os.path.join(PKG_DIR, 'config', 'nav2_params_sim_race.yaml')
SIM_SPEED_FILE = os.path.join(PKG_DIR, 'config', 'nav2_params_sim_speed.yaml')


def _load_launch_module():
    path = os.path.join(PKG_DIR, 'launch', 'nav2_bringup.launch.py')
    spec = importlib.util.spec_from_file_location('nav2_bringup_launch_speed', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


launch_module = _load_launch_module()


def _context(arguments):
    context = LaunchContext()
    for argument in launch_module.ARGUMENTS:
        context.launch_configurations[argument.name] = perform_substitutions(
            context, argument.default_value)
    context.launch_configurations.update(arguments)
    return context


def _walk(context, entities):
    """Every entity that would run: a group or a node whose condition is false is left out."""
    for entity in entities:
        condition = getattr(entity, 'condition', None)
        if callable(condition) and not hasattr(condition, 'evaluate'):
            condition = condition()   # ComposableNode has a method, actions an attribute
        if condition is not None and not condition.evaluate(context):
            continue
        yield entity
        if isinstance(entity, GroupAction):
            yield from _walk(context, entity.get_sub_entities())
        # LoadComposableNodes / ComposableNodeContainer keep their descriptions privately.
        for attr in ('_LoadComposableNodes__composable_node_descriptions',
                     '_ComposableNodeContainer__composable_node_descriptions'):
            yield from _walk(context, getattr(entity, attr, None) or [])


def _flatten(prefix, value, out):
    if isinstance(value, dict):
        for key, sub in value.items():
            _flatten(f'{prefix}.{key}' if prefix else key, sub, out)
    else:
        out[prefix] = value


def _node_name(context, entity):
    # launch_ros has no public getter for the name of a Node that has not run. Should these
    # names change, the test fails instead of passing without looking.
    name = entity._Node__node_name if isinstance(entity, Node) else entity.node_name
    if name is None and isinstance(entity, Node):
        name = entity._Node__node_executable   # controller_server is started without a name
    if name is None:
        return None
    return perform_substitutions(context, normalize_to_list_of_substitutions(name))


def _parameters(context, entity):
    if isinstance(entity, Node):
        return entity._Node__parameters
    return entity.parameters


def nodes(arguments):
    """Return {node name: (number of parameter sources, merged parameters)}."""
    context = _context(arguments)
    out = {}
    for entity in _walk(context, launch_module.launch_setup(context)):
        if not isinstance(entity, (Node, ComposableNode)):
            continue
        name = _node_name(context, entity)
        if name is None:
            continue
        assert name not in out, name
        sources = list(evaluate_parameters(context, _parameters(context, entity) or []))
        merged = {}
        for source in sources:
            if isinstance(source, dict):
                # Lists given in the launch file come back as tuples.
                merged.update({k: list(v) if isinstance(v, tuple) else v
                               for k, v in source.items()})
                continue
            path = source[0] if isinstance(source, tuple) else source
            with open(str(path)) as f:
                data = yaml.safe_load(f) or {}
            for key in ('/**', name):
                section = data.get(key, {}).get('ros__parameters', {})
                _flatten('', section, merged)
        out[name] = (len(sources), merged)
    return out


ROVER = {'reversible_drive': 'true'}               # as the rover's boot units start Nav2
ON_LANES = {'reversible_drive': 'true', 'route_graph': '/nonexistent/route_graph.geojson'}


def test_speed_params_default_is_empty():
    arg = next(a for a in launch_module.ARGUMENTS if a.name == 'speed_params')
    assert perform_substitutions(LaunchContext(), arg.default_value) == ''


@pytest.mark.parametrize('arguments', [ROVER, ON_LANES], ids=['free', 'lanes'])
def test_without_speed_params_the_rover_keeps_its_values(arguments):
    found = nodes(arguments)
    controller_sources, controller = found['controller_server']
    smoother_sources, smoother = found['velocity_smoother']
    # Parameter file + the FollowLane file on lanes, else the free-driving file
    # (test_free_drive_launch.py); smoother: file + the drive limits.
    assert controller_sources == 2
    assert smoother_sources == 2
    assert smoother['max_velocity'] == [0.5, 0.0, 2.0]
    assert smoother['min_velocity'] == [-0.3, 0.0, -2.0]
    assert smoother['max_accel'] == [2.5, 0.0, 3.2]
    assert smoother['max_decel'] == [-2.5, 0.0, -3.2]
    if 'route_graph' in arguments:
        assert controller['FollowLane.max_speed_mps'] == 0.30
        assert controller['FollowLane.min_speed_mps'] == 0.30
        # Not set by the files: the plugin's defaults (0.5 m/s^2, 2.0 m) apply; the plugin's
        # values from these files are checked in frenet_pursuit_controller test_sim_speed.
        for key in ('max_accel_mps2', 'max_decel_mps2', 'max_obstacle_decel_mps2',
                    'stop_run_on_s', 'collision_check_length_m'):
            assert 'FollowLane.' + key not in controller


@pytest.mark.parametrize('arguments', [ROVER, ON_LANES], ids=['free', 'lanes'])
def test_sim_speed_params_come_last(arguments):
    without = nodes(arguments)
    found = nodes(dict(arguments, speed_params=SIM_SPEED_FILE))
    controller_sources, controller = found['controller_server']
    smoother_sources, smoother = found['velocity_smoother']
    assert controller_sources == without['controller_server'][0] + 1
    assert smoother_sources == without['velocity_smoother'][0] + 1
    assert controller['FollowLane.max_speed_mps'] == 2.0
    assert controller['FollowLane.min_speed_mps'] == 0.30
    assert controller['FollowLane.max_accel_mps2'] == 3.0
    # Curves, path ends and obstacles braked at 3.0 (1.5 before PX4's RA_RATE_SPD_SRC patch,
    # add-sim-speed-rate-drive design D10), the stop's run-on with PX4's RA_STOP_BRAKE (px4brake,
    # 2026-12-12; 0.45 with the motor braking alone, plan1).
    assert controller['FollowLane.max_decel_mps2'] == 3.0
    assert controller['FollowLane.max_obstacle_decel_mps2'] == 3.0
    assert controller['FollowLane.stop_run_on_s'] == 0.21
    assert controller['FollowLane.max_lateral_accel_mps2'] == 1.0
    # The run-out watch (add-crossing-object-stop): on in the simulator's profile only.
    assert controller['FollowLane.run_out_watch'] is True
    assert 'FollowLane.run_out_watch' not in without['controller_server'][1]
    # The launch file's drive limit for reversible_drive comes before the file, so the file wins
    # forward and the reverse limit stays.
    assert smoother['max_velocity'] == [2.0, 0.0, 2.0]
    assert smoother['min_velocity'] == [-0.3, 0.0, -2.0]
    assert smoother['max_accel'] == [6.0, 0.0, 3.2]
    assert smoother['max_decel'] == [-6.0, 0.0, -3.2]
    # Free-space goals (MPPI) keep the launch file's forward limit.
    assert controller['FollowPath.vx_max'] == 0.5
    # No other node gets the file. (The lane trees are copied to a new temporary directory for
    # every launch: their paths differ.)
    def same(value):
        return '<tree copy>' if 'ackermann_nav2_bringup-follow_lane-' in str(value) else value
    assert set(found) == set(without)
    for name, (count, merged) in found.items():
        if name in ('controller_server', 'velocity_smoother'):
            continue
        assert count == without[name][0], name
        assert {k: same(v) for k, v in merged.items()} == \
            {k: same(v) for k, v in without[name][1].items()}, name


def _dict_sources(arguments):
    """The smoother's parameter sources given as dictionaries in the launch file."""
    context = _context(arguments)
    for entity in _walk(context, launch_module.launch_setup(context)):
        if isinstance(entity, (Node, ComposableNode)) and \
                _node_name(context, entity) == 'velocity_smoother':
            return [s for s in evaluate_parameters(context, _parameters(context, entity) or [])
                    if isinstance(s, dict)]
    raise AssertionError('no velocity_smoother')


@pytest.mark.parametrize('composed', ['False', 'True'])
def test_the_drive_limit_dictionary_carries_the_profile(composed):
    # launch_ros writes a dictionary as a file keyed '/velocity_smoother', the YAML files key it
    # 'velocity_smoother', and rclcpp applies matching keys in the order they first appear: the
    # dictionary wins over the speed file listed after it (seen in the simulator: max_velocity
    # stayed 0.5). So the dictionary itself must hold the profile's values.
    arguments = {'reversible_drive': 'true', 'use_composition': composed}
    for source in _dict_sources(dict(arguments, speed_params=SIM_SPEED_FILE)):
        if 'max_velocity' in source:
            assert list(source['max_velocity']) == [2.0, 0.0, 2.0]
        if 'min_velocity' in source:
            assert list(source['min_velocity']) == [-0.3, 0.0, -2.0]
    rover = [s for s in _dict_sources(arguments) if 'max_velocity' in s]
    assert rover and all(list(s['max_velocity']) == [0.5, 0.0, 2.0] for s in rover)


def test_composed_nodes_get_it_too():
    # use_composition goes into a Python expression of the launch file: True / False.
    arguments = {'reversible_drive': 'true', 'use_composition': 'True'}
    without = nodes(arguments)
    found = nodes(dict(arguments, speed_params=SIM_SPEED_FILE))
    # The parameter file and the free-driving file; the speed profile on top.
    assert without['controller_server'][0] == 2
    assert found['controller_server'][0] == 3
    assert found['velocity_smoother'][1]['max_velocity'] == [2.0, 0.0, 2.0]
    assert without['velocity_smoother'][1]['max_velocity'] == [0.5, 0.0, 2.0]


def test_a_missing_speed_params_file_is_an_error():
    with pytest.raises(RuntimeError, match='speed_params'):
        nodes(dict(ROVER, speed_params='/nonexistent/speed.yaml'))


# FollowLane's stop run-on (stop_run_on_s): how much earlier it commands zero, for a drive whose
# motor brakes alone after a zero command (PX4's speed and rate mode without a standstill brake).
RUN_ON = 'FollowLane.stop_run_on_s'
RATE_LANES = dict(ON_LANES, drive_mode='speed_rate', use_sim_time='true')   # a simulator session


@pytest.mark.parametrize('mode', [{}, {'drive_mode': 'manual'}], ids=['default', 'manual'])
def test_manual_gets_no_run_on(mode):
    # What the rover boots in: the two parameter files and nothing else, the plugin's 0 applies.
    sources, controller = nodes(dict(ON_LANES, **mode))['controller_server']
    assert sources == 2
    assert RUN_ON not in controller
    sources, controller = nodes(dict(ON_LANES, speed_params=SIM_SPEED_FILE, **mode))[
        'controller_server']
    assert sources == 3
    assert controller[RUN_ON] == 0.21


def test_speed_rate_without_a_speed_file_gets_the_motors_run_on():
    assert nodes(RATE_LANES)['controller_server'][1][RUN_ON] == 0.45


def test_a_real_rover_in_speed_rate_does_not_get_the_simulators_motor():
    # The number is the simulator's motor: without sim time only the files' value counts.
    sources, controller = nodes(dict(RATE_LANES, use_sim_time='false'))['controller_server']
    assert sources == 2
    assert RUN_ON not in controller


@pytest.mark.parametrize('speed_file', [SIM_SPEED_FILE, RACE_SPEED_FILE], ids=['sim', 'race'])
def test_speed_rate_keeps_the_speed_files_run_on(monkeypatch, speed_file):
    monkeypatch.setenv('SIM_SESSION', 'sim_session_78')
    found = nodes(dict(RATE_LANES, speed_params=speed_file))
    assert found['controller_server'][1][RUN_ON] == 0.21


def test_speed_rate_keeps_the_parameter_files_run_on(tmp_path):
    with open(os.path.join(PKG_DIR, 'config', 'nav2_params.yaml')) as f:
        data = yaml.safe_load(f)
    data['controller_server']['ros__parameters']['FollowLane'] = {'stop_run_on_s': 0.1}
    own = tmp_path / 'nav2_params.yaml'
    own.write_text(yaml.safe_dump(data))
    assert nodes(dict(RATE_LANES, params_file=str(own)))['controller_server'][1][RUN_ON] == 0.1


@pytest.mark.parametrize('arguments', [ROVER, dict(ON_LANES, lane_controller='mppi')],
                         ids=['free', 'mppi_on_lanes'])
def test_speed_rate_without_follow_lane_gets_no_run_on(arguments):
    found = nodes(dict(arguments, drive_mode='speed_rate', use_sim_time='true'))
    assert RUN_ON not in found['controller_server'][1]


# The simulator's race profile (openspec change add-race-track).
def test_race_profile_in_a_simulator_session(monkeypatch):
    monkeypatch.setenv('SIM_SESSION', 'sim_session_78')
    found = nodes(dict(ON_LANES, use_sim_time='true', speed_params=RACE_SPEED_FILE))
    controller, smoother = found['controller_server'][1], found['velocity_smoother'][1]
    assert controller['FollowLane.max_speed_mps'] == 10.0
    assert controller['FollowLane.max_decel_mps2'] == 3.0
    assert controller['FollowLane.max_lateral_accel_mps2'] == 3.0
    assert controller['FollowLane.collision_check_length_m'] == 2.2
    assert controller['FollowLane.run_out_watch'] is False
    assert controller['FollowLane.lane_borrow'] is False
    assert smoother['max_velocity'] == [10.0, 0.0, 2.2]


@pytest.mark.parametrize('session, sim_time', [(None, 'true'), ('sim_session_78', 'false'), (None, 'false')])
def test_race_profile_is_refused_outside_a_simulator_session(monkeypatch, session, sim_time):
    monkeypatch.delenv('SIM_SESSION', raising=False)
    if session:
        monkeypatch.setenv('SIM_SESSION', session)
    with pytest.raises(RuntimeError, match='only in a simulator session'):
        nodes(dict(ON_LANES, use_sim_time=sim_time, speed_params=RACE_SPEED_FILE))


# The race profile switches the collision monitor's approach zone off, in the race profile only:
# the monitor gets the race file there and no other speed file.
@pytest.mark.parametrize('composed', ['False', 'True'])
def test_race_profile_switches_the_monitors_approach_zone_off(monkeypatch, composed):
    monkeypatch.setenv('SIM_SESSION', 'sim_session_78')
    arguments = dict(ROVER, use_composition=composed)   # composition has no lane goals
    without = nodes(arguments)['collision_monitor']
    assert without[1]['FootprintApproach.enabled'] is True
    count, merged = nodes(dict(arguments, use_sim_time='true', speed_params=RACE_SPEED_FILE))[
        'collision_monitor']
    assert count == without[0] + 1
    assert merged['FootprintApproach.enabled'] is False
    # Nothing else of the monitor changes.
    assert {k: v for k, v in merged.items() if k != 'FootprintApproach.enabled'} == \
        {k: v for k, v in without[1].items() if k != 'FootprintApproach.enabled'}


@pytest.mark.parametrize('composed', ['False', 'True'])
@pytest.mark.parametrize('speed_params', ['', SIM_SPEED_FILE], ids=['none', 'sim_speed'])
def test_without_the_race_profile_the_monitor_keeps_its_zone(composed, speed_params):
    arguments = dict(ROVER, use_composition=composed)   # composition has no lane goals
    reference = nodes(arguments)['collision_monitor']
    count, merged = nodes(dict(arguments, speed_params=speed_params))['collision_monitor']
    # The same parameter list as without a profile: no speed file in it.
    assert (count, merged) == reference
    assert merged['FootprintApproach.enabled'] is True
    if composed == 'False':   # and on lane goals
        lanes = nodes(ON_LANES)['collision_monitor']
        assert nodes(dict(ON_LANES, speed_params=speed_params))['collision_monitor'] == lanes
        assert lanes[1]['FootprintApproach.enabled'] is True


def test_the_monitor_section_of_the_race_file_is_the_one_key():
    with open(RACE_SPEED_FILE) as f:
        race = yaml.safe_load(f)
    assert race['collision_monitor'] == {'ros__parameters': {'FootprintApproach': {'enabled': False}}}
    with open(SIM_SPEED_FILE) as f:
        assert 'collision_monitor' not in yaml.safe_load(f)
