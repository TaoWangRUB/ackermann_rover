"""The bay_parking argument of nav2_bringup.launch.py (openspec change add-bay-parking).

No ROS graph: launch_setup is called on a launch context (helpers of test_speed_params_launch.py)
and the nodes it returns are read back. bay_parking false, the default, is today's stack: every
node gets the same parameters and the same trees as without the argument. With it true the lane
tree is replaced by the parking tree (its copy carries the lane map), the controller server gets
ParkPath and park_goal_checker, bt_navigator the error code name; nothing else changes. The launch
refuses it without what it needs.
"""

import importlib.util
import os
import re
import shutil
import xml.etree.ElementTree as ET

import pytest
import yaml
from launch.utilities import perform_substitutions

HERE = os.path.dirname(os.path.abspath(__file__))
PKG_DIR = os.path.dirname(HERE)
HALL_LANE_MAP = os.path.join(HERE, 'fixtures', 'lane_map_hall.json')


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


helpers = _load('speed_params_helpers_bay', os.path.join(HERE, 'test_speed_params_launch.py'))
launch_module = helpers.launch_module


@pytest.fixture
def course(tmp_path):
    """A route graph with the hall's lane map beside it (the graph itself is not read here)."""
    (tmp_path / 'route_graph.geojson').write_text('{}')
    shutil.copy(HALL_LANE_MAP, tmp_path / 'lane_map.json')
    return str(tmp_path / 'route_graph.geojson')


def _sim(route_graph, **extra):
    # What start_sim_session.sh gives Nav2 (through robot_bringup).
    return dict({'reversible_drive': 'true', 'route_graph': route_graph,
                 'drive_mode': 'speed_rate', 'speed_params': helpers.SIM_SPEED_FILE}, **extra)


def _same(value):
    return '<tree copy>' if 'ackermann_nav2_bringup-follow_lane-' in str(value) else value


def _normalised(found):
    return {name: (count, {k: _same(v) for k, v in merged.items()})
            for name, (count, merged) in found.items()}


def test_bay_parking_is_off_by_default():
    arg = next(a for a in launch_module.ARGUMENTS if a.name == 'bay_parking')
    assert perform_substitutions(helpers._context({}), arg.default_value) == 'false'
    assert sorted(arg.choices) == ['false', 'true']


@pytest.mark.parametrize('variant', ['sim', 'rover', 'free'])
def test_off_is_todays_stack(course, variant):
    # bay_parking:=false gives every node the parameters it gets without the argument.
    arguments = {'sim': _sim(course), 'rover': {'reversible_drive': 'true', 'route_graph': course},
                 'free': {'reversible_drive': 'true'}}[variant]
    off = helpers.nodes(dict(arguments, bay_parking='false'))
    assert _normalised(off) == _normalised(helpers.nodes(arguments))
    controller = off['controller_server'][1]
    assert not any(k.startswith('ParkPath') or k.startswith('park_goal_checker') for k in controller)
    assert 'ParkPath' not in controller['controller_plugins']
    if 'route_graph' in arguments:
        tree = open(off['bt_navigator'][1]['default_nav_to_pose_bt_xml']).read()
        assert 'BayGoal' not in tree and 'ParkPath' not in tree
        assert 'BayExit' not in tree and 'IsPathValid' not in tree and 'BayPathBlocked' not in tree
        assert 'OncomingLaneFree' not in tree
        assert 'bay_parking_error_code' not in off['bt_navigator'][1]['error_code_names']


def test_off_tree_copy_is_the_lane_tree(course, tmp_path):
    # The lane tree copy is what the launch file wrote before bay parking existed: the package's
    # lane tree with FollowLane's selector default and its two checkers, nothing else.
    tree_file = helpers.nodes(_sim(course))['bt_navigator'][1]['default_nav_to_pose_bt_xml']
    tree = ET.parse(os.path.join(PKG_DIR, 'behavior_trees', 'navigate_to_pose_on_lanes_reversible.xml'))
    for node in tree.getroot().iter('FollowPath'):
        node.set('goal_checker_id', 'lane_goal_checker')
        node.set('progress_checker_id', 'lane_progress_checker')
    next(tree.getroot().iter('ControllerSelector')).set('default_controller', 'FollowLane')
    expected = tmp_path / 'expected.xml'
    tree.write(str(expected), encoding='unicode')
    assert open(tree_file).read() == expected.read_text()


def test_on_adds_the_parking_parts_only(course):
    off = _normalised(helpers.nodes(_sim(course)))
    found = helpers.nodes(_sim(course, bay_parking='true'))
    on = _normalised(found)
    assert set(on) == set(off)
    for name in on:
        if name in ('controller_server', 'bt_navigator'):
            continue
        assert on[name] == off[name], name

    controller = found['controller_server'][1]
    added = {k for k in controller if k not in off['controller_server'][1]}
    changed = {k for k in controller if k in off['controller_server'][1]
               and controller[k] != off['controller_server'][1][k]}
    assert changed == {'controller_plugins', 'goal_checker_plugins'}
    assert controller['controller_plugins'] == ['FollowPath', 'FollowLane', 'ParkPath']
    assert controller['goal_checker_plugins'] == [
        'general_goal_checker', 'lane_goal_checker', 'park_goal_checker']
    assert all(k.startswith('ParkPath.') or k.startswith('park_goal_checker.') for k in added)
    assert controller['ParkPath.plugin'] == \
        'ackermann_nav2_bringup::ParkPathController'   # Regulated Pure Pursuit derived
    assert controller['ParkPath.use_collision_detection'] is True
    assert controller['ParkPath.max_allowed_time_to_collision_up_to_carrot'] == 1.0
    assert controller['ParkPath.allow_reversing'] is True
    assert controller['ParkPath.desired_linear_vel'] == 0.30
    assert controller['park_goal_checker.plugin'] == \
        'ackermann_nav2_bringup::StopDistanceGoalChecker'
    assert controller['park_goal_checker.xy_goal_tolerance'] == 0.018
    assert controller['park_goal_checker.run_on_s'] == 0.207
    assert controller['park_goal_checker.stateful'] is True

    bt = found['bt_navigator'][1]
    assert bt['error_code_names'][-1] == 'bay_parking_error_code'
    root = ET.parse(bt['default_nav_to_pose_bt_xml']).getroot()
    lane_map = os.path.join(os.path.dirname(course), 'lane_map.json')
    with_map = [n for n in root.iter() if 'lane_map' in n.attrib]
    assert {n.tag for n in with_map} == {'BayExit', 'BayGoal', 'BayParkingPath', 'ParkedInBay'}
    assert all(n.get('lane_map') == lane_map for n in with_map)
    follow = list(root.iter('FollowPath'))
    lane = [n for n in follow if n.get('controller_id') == '{selected_controller}']
    park = [n for n in follow if n.get('controller_id') == 'ParkPath']
    # Into the bay: up to two parts (split at the cusp); out of a bay (design D8): the same.
    assert len(lane) == 1 and len(park) == 4
    assert len(follow) == 5
    assert lane[0].get('goal_checker_id') == 'lane_goal_checker'
    assert all(n.get('goal_checker_id') == 'park_goal_checker' for n in park)
    assert next(root.iter('ControllerSelector')).get('default_controller') == 'FollowLane'
    # Every path a ParkPath part drives was checked before against the global costmap (Nav2's
    # IsPathValid; design D11 item 3), the way in and the way out, each refused with error 94.
    checks = list(root.iter('IsPathValid'))
    assert sorted(n.get('path') for n in checks) == ['{exit_path_global}', '{park_path_global}']
    for fallback in root.iter('Fallback'):
        kids = list(fallback)
        if kids and kids[0].tag == 'IsPathValid':
            assert [k.tag for k in kids] == ['IsPathValid', 'BayPathBlocked']
            assert kids[1].get('error_code_id') == '{bay_parking_error_code}'
    assert len([f for f in root.iter('Fallback') if list(f) and list(f)[0].tag == 'IsPathValid']) == 2
    # The way out over the oncoming lane: looked at on the global costmap before anything drives.
    out = next(n for n in root.iter('Sequence') if n.get('name') == 'OutOfTheBay')
    first = list(out)[0]
    assert (first.tag, first.get('if'), first.get('else')) == \
        ('Precondition', 'exit_uses_oncoming_lane', 'SUCCESS')
    assert [n.tag for n in first] == ['OncomingLaneFree']
    assert first[0].get('area') == '{exit_oncoming_area}'
    assert first[0].get('costmap_service') == 'global_costmap/get_costmap'   # in Nav2's namespace
    assert first[0].get('error_code_id') == '{bay_parking_error_code}'
    assert len(list(root.iter('OncomingLaneFree'))) == 1


def test_the_check_before_the_drive_is_the_check_during_it(course):
    # BayParkingPath and BayExit run ParkPath's collision check on the path before it is driven
    # (park_path_check.hpp): with the footprint, padding, look-ahead, speed and time of the stack.
    found = helpers.nodes(_sim(course, bay_parking='true'))
    root = ET.parse(found['bt_navigator'][1]['default_nav_to_pose_bt_xml']).getroot()
    controller = found['controller_server'][1]
    with open(os.path.join(PKG_DIR, 'config', 'nav2_params.yaml')) as f:
        base = yaml.safe_load(f)
    costmaps = [base[n][n]['ros__parameters'] for n in ('local_costmap', 'global_costmap')]
    with open(os.path.join(PKG_DIR, 'include', 'ackermann_nav2_bringup', 'park_path_check.hpp')) as f:
        header = f.read()
    with open(os.path.join(PKG_DIR, 'include', 'ackermann_nav2_bringup', 'bay_parking.hpp')) as f:
        header += f.read()

    def default(name):
        return float(re.search(r'double ' + name + r'\{([0-9.]+)\};', header).group(1))
    nodes = [next(root.iter(tag)) for tag in ('BayParkingPath', 'BayExit')]
    for costmap in costmaps:
        for node in nodes:
            assert float(node.get('footprint_padding_m')) == costmap['footprint_padding']
        f, r, h = default('front_m'), default('rear_m'), default('half_width_m')
        assert yaml.safe_load(costmap['footprint']) == [[f, h], [f, -h], [-r, -h], [-r, h]]
        assert costmap['resolution'] == 0.05
    # The controller's costmap is a window around the rover: from the hand-over pose it reaches over
    # the whole way into the bay (1.1 m to the parked pose, then the look-ahead 0.20 m and 0.33 m to
    # the padded footprint's corner). The node refuses a path beyond it (ParkPathCheck::covers).
    assert costmaps[0]['rolling_window'] is True
    assert min(costmaps[0]['width'], costmaps[0]['height']) / 2 > 1.1 + 0.20 + 0.33
    for node in nodes:
        assert float(node.get('lookahead_m')) == controller['ParkPath.lookahead_dist']
        # The controller's own costmap, not the global one: the same box stands on other cells there
        # (park_beside_parked, 2026-12-28: kept by the rule, stopped by the check).
        assert node.get('costmap_service') == 'local_costmap/get_costmap'   # in Nav2's namespace
        assert node.get('timeout_ms') == '1000'
    # The way in, then the way out: the largest error seen backing out, rounded up.
    assert [float(n.get('allowance_offset_m')) for n in nodes] == [0.010, 0.030]
    assert [float(n.get('allowance_heading_deg')) for n in nodes] == [3.0, 6.0]
    assert controller['ParkPath.use_velocity_scaled_lookahead_dist'] is False
    assert default('speed_mps') == controller['ParkPath.desired_linear_vel']
    assert default('horizon_s') == controller['ParkPath.max_allowed_time_to_collision_up_to_carrot']


def test_the_two_reads_of_a_costmap_are_half_an_update_apart():
    # CostmapReader::kReadsApart: as far as can be from one update of the costmap and from the next
    # is half the shorter update period.
    with open(os.path.join(PKG_DIR, 'config', 'nav2_params.yaml')) as f:
        base = yaml.safe_load(f)
    periods = {n: 1.0 / base[n][n]['ros__parameters']['update_frequency']
               for n in ('local_costmap', 'global_costmap')}
    with open(os.path.join(PKG_DIR, 'include', 'ackermann_nav2_bringup', 'plugins',
                           'bay_parking_nodes.hpp')) as f:
        apart = int(re.search(r'milliseconds kReadsApart\{(\d+)\};', f.read()).group(1)) / 1000.0
    assert apart == pytest.approx(periods['local_costmap'] / 2)
    assert apart < periods['global_costmap'] / 2


def test_park_path_reads_the_command_behind_the_collision_monitor(course):
    # The controller server's own cmd_vel is cmd_vel_nav; ParkPath's drive command (the name in
    # park_path_controller.hpp) is what the collision monitor writes: cmd_vel. Only with bay parking.
    def remaps(**extra):
        context = helpers._context(_sim(course, **extra))
        for entity in helpers._walk(context, launch_module.launch_setup(context)):
            if (isinstance(entity, helpers.Node)
                    and helpers._node_name(context, entity) == 'controller_server'):
                return [tuple(v if isinstance(v, str) else perform_substitutions(context, list(v))
                              for v in rule) for rule in entity._Node__remappings]
    with open(os.path.join(PKG_DIR, 'include', 'ackermann_nav2_bringup',
                           'park_path_controller.hpp')) as f:
        topic = f.read().split('kDriveCommandTopic = "')[1].split('"')[0]
    off, on = remaps(), remaps(bay_parking='true')
    assert ('cmd_vel', 'cmd_vel_nav') in off
    assert on == off + [(topic, 'cmd_vel')]
    monitor = helpers.nodes(_sim(course, bay_parking='true'))['collision_monitor'][1]
    assert monitor['cmd_vel_out_topic'] == 'cmd_vel'


@pytest.mark.parametrize('extra, needs', [
    ({'drive_mode': 'manual'}, 'drive_mode:=speed_rate'),
    ({'lane_controller': 'mppi'}, 'lane_controller:=frenet'),
    ({'reversible_drive': 'false'}, 'reversible_drive:=true'),
    ({'bt_xml': '/some/tree.xml'}, 'no bt_xml'),
])
def test_on_is_refused_without_what_it_needs(course, extra, needs):
    with pytest.raises(RuntimeError, match='bay_parking:=true needs .*' + needs.replace('.', r'\.')):
        helpers.nodes(_sim(course, bay_parking='true', **extra))


def test_on_needs_a_course_and_its_lane_map(tmp_path):
    with pytest.raises(RuntimeError, match='a route_graph'):
        helpers.nodes({'reversible_drive': 'true', 'drive_mode': 'speed_rate', 'bay_parking': 'true'})
    (tmp_path / 'route_graph.geojson').write_text('{}')
    with pytest.raises(RuntimeError, match='the lane map beside the route graph'):
        helpers.nodes(_sim(str(tmp_path / 'route_graph.geojson'), bay_parking='true'))


def test_parking_tree_keeps_the_lane_trees_recovery():
    # The lane part of the parking tree: the lane tree's recovery branch, unchanged.
    def canonical(node):   # tag, attributes and children; no whitespace
        return (node.tag, sorted(node.attrib.items()), [canonical(c) for c in node])

    def recovery(path):
        rec = next(ET.parse(path).getroot().iter('RecoveryNode'))
        return canonical(list(rec)[1])
    trees = os.path.join(PKG_DIR, 'behavior_trees')
    assert recovery(os.path.join(trees, 'navigate_to_pose_on_lanes_parking_reversible.xml')) == \
        recovery(os.path.join(trees, 'navigate_to_pose_on_lanes_reversible.xml'))


def test_overlay_is_only_the_parking_controller():
    with open(os.path.join(PKG_DIR, 'config', 'nav2_params_bay_parking.yaml')) as f:
        data = yaml.safe_load(f)
    assert list(data) == ['controller_server']
    params = data['controller_server']['ros__parameters']
    assert set(params) == {'controller_plugins', 'goal_checker_plugins', 'park_goal_checker',
                           'ParkPath'}
