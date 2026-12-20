"""Free driving (config/nav2_params_free_drive.yaml): a mark beside the rover is erased only where
the body itself stands, the margin is a cost, the controller checks the body. And who gets that file.

No ROS graph: the launch file is imported as a module, the files are read as YAML and XML.
"""

import importlib.util
import math
import os
import xml.etree.ElementTree as ET

import pytest
import yaml

PKG_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OVERLAY = 'nav2_params_free_drive.yaml'
COSTMAPS = ['local_costmap', 'global_costmap']


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


helpers = _load('speed_params_helpers_free', os.path.join(
    PKG_DIR, 'test', 'test_speed_params_launch.py'))


def _file(name):
    with open(os.path.join(PKG_DIR, 'config', name)) as f:
        return yaml.safe_load(f)


def _merge(base, over):
    for key, value in over.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            _merge(base[key], value)
        else:
            base[key] = value
    return base


@pytest.fixture
def stack():
    """nav2_params.yaml with the overlay, as the nodes see them."""
    return _merge(_file('nav2_params.yaml'), _file(OVERLAY))


def _costmap(params, name):
    return params[name][name]['ros__parameters']


def _points(text):
    return yaml.safe_load(text)


@pytest.mark.parametrize('name', COSTMAPS)
def test_only_the_body_erases_marks(stack, name):
    # Nav2's obstacle layer erases for good what lies inside the costmap's footprint. With a margin
    # in it an object close beside the rover is forgotten; with the erasing off the planner answers
    # "Start occupied" as soon as something stands beside the rover.
    costmap = _costmap(stack, name)
    assert costmap['footprint_padding'] == 0.0
    assert costmap['footprint'] == _costmap(_file('nav2_params.yaml'), name)['footprint']
    assert costmap['obstacle_layer'].get('footprint_clearing_enabled', True) is True


@pytest.mark.parametrize('name', COSTMAPS)
def test_the_margin_is_a_cost_around_the_whole_body(stack, name):
    costmap = _costmap(stack, name)
    farthest = max(math.hypot(x, y) for x, y in _points(costmap['footprint']))
    assert costmap['inflation_layer']['inflation_radius'] > farthest


def test_a_growing_map_does_not_empty_the_global_costmap(stack):
    """Nav2's static layer resizes a costmap that is not a rolling window whenever /map changes its
    size, and the obstacle layer then starts empty."""
    costmap = _costmap(stack, 'global_costmap')
    assert costmap['rolling_window'] is True
    assert costmap['width'] == costmap['height'] == 30
    assert costmap['global_frame'] == 'map'


def test_the_controller_checks_the_body(stack):
    critic = stack['controller_server']['ros__parameters']['FollowPath']['CostCritic']
    assert critic['consider_footprint'] is True


def test_the_approach_stop_keeps_its_zone(stack):
    """The collision monitor's zone came from the costmap's footprint with its margin."""
    base = _costmap(_file('nav2_params.yaml'), 'local_costmap')
    pad = base['footprint_padding']
    grown = [[x + math.copysign(pad, x), y + math.copysign(pad, y)]
             for x, y in _points(base['footprint'])]
    zone = stack['collision_monitor']['ros__parameters']['FootprintApproach']
    assert _points(zone['points']) == [pytest.approx(p) for p in grown]


def test_the_overlay_only_changes_what_exists():
    """A misspelt name would be a parameter that nobody reads."""
    window = ('global_costmap', 'global_costmap', 'ros__parameters')
    new = {window + ('rolling_window',), window + ('width',), window + ('height',),   # Nav2's own
           ('collision_monitor', 'ros__parameters', 'FootprintApproach', 'points'),
           ('global_costmap', 'global_costmap', 'ros__parameters', 'static_layer',
            'footprint_clearing_enabled')}   # Nav2's own, not in nav2_params.yaml

    def leaves(node, path=()):
        for key, value in node.items():
            if isinstance(value, dict):
                yield from leaves(value, path + (key,))
            else:
                yield path + (key,)

    assert set(leaves(_file(OVERLAY))) - set(leaves(_file('nav2_params.yaml'))) == new


@pytest.mark.parametrize('drive', ['reversible', 'forward_only'])
def test_being_stuck_does_not_erase_what_stands_beside_the_rover(drive):
    root = ET.parse(os.path.join(
        PKG_DIR, 'behavior_trees', f'navigate_to_pose_{drive}.xml')).getroot()
    assert not root.findall('.//ClearEntireCostmap')
    clears = root.findall('.//ClearCostmapExceptRegion')
    assert sorted(c.get('service_name') for c in clears) == [
        'global_costmap/clear_except_global_costmap'] * 2 + [
        'local_costmap/clear_except_local_costmap'] * 2
    rear = -min(x for x, _ in _points(
        _costmap(_file('nav2_params.yaml'), 'local_costmap')['footprint']))
    backup = max([float(b.get('backup_dist')) for b in root.findall('.//BackUp')], default=0.0)
    for clear in clears:
        # A square around base_link: half of it reaches as far as the body can back up.
        assert float(clear.get('reset_distance')) / 2 >= backup + rear


def _flat(node, prefix=''):
    for key, value in node.items():
        if isinstance(value, dict):
            yield from _flat(value, f'{prefix}{key}.')
        else:
            yield prefix + key, value


def _overlay_for(node):
    """The overlay's values for one node of the stack, {parameter name: value}."""
    section = _file(OVERLAY)[node]
    if node in COSTMAPS:
        section = section[node]
    return dict(_flat(section['ros__parameters']))


# Which process reads which section of the file: the costmaps live in their servers.
READERS = {'controller_server': 'controller_server', 'local_costmap': 'controller_server',
           'planner_server': 'planner_server', 'global_costmap': 'planner_server',
           'collision_monitor': 'collision_monitor'}


def _sources(arguments):
    """{node: number of parameter sources} of everything the launch file starts."""
    return {name: count for name, (count, _) in helpers.nodes(arguments).items()}


# robot_bringup.launch.py, and so the rover, always names the parameter file.
ROVER = {'params_file': os.path.join(helpers.PKG_DIR, 'config', 'nav2_params.yaml'),
         'reversible_drive': 'true'}


@pytest.mark.parametrize('arguments', [{}, ROVER], ids=['defaults', 'as the rover starts it'])
def test_free_driving_gets_the_overlay(arguments):
    assert set(READERS) == set(_file(OVERLAY))
    with_it = _sources(arguments)
    without = _sources(dict(arguments, controller='rpp', params_file=ROVER['params_file']))
    assert {n for n in with_it if with_it[n] != without[n]} == set(READERS.values())
    nodes = helpers.nodes(arguments)
    for node in ('controller_server', 'planner_server', 'collision_monitor'):
        _, merged = nodes[node]
        for name, value in _overlay_for(node).items():
            assert merged[name] == value, name


@pytest.mark.parametrize('arguments', [
    {'controller': 'rpp'},
    dict(ROVER, params_file=os.path.join(PKG_DIR, 'config', 'nav2_params_rpp.yaml')),
], ids=['rpp', 'another params_file'])
def test_others_keep_their_parameters(arguments):
    _, merged = helpers.nodes(arguments)['collision_monitor']
    assert 'FootprintApproach.points' not in merged


def test_lanes_keep_the_margin_in_the_footprint(tmp_path):
    """FollowLane, its stops and the collision monitor read the costmap's footprint with its
    margin; all lane scenarios were measured so."""
    graph = tmp_path / 'graph.geojson'
    graph.write_text('{}')
    nodes = helpers.nodes(dict(ROVER, route_graph=str(graph), lane_controller='mppi'))
    assert 'FootprintApproach.points' not in nodes['collision_monitor'][1]
    assert nodes['controller_server'][1]['FollowPath.CostCritic.consider_footprint'] is False
