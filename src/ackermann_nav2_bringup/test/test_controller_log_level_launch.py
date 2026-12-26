"""The controller_log_level argument of nav2_bringup.launch.py.

No ROS graph: launch_setup is called on a launch context (helpers of test_speed_params_launch.py)
and the command-line arguments of the nodes it returns are read back. Empty, the default: every
node gets `--log-level <log_level>` as before. Set: the controller server alone gets
`--log-level controller_server:=<level>` on top (FollowLane logs through its logger).
"""

import importlib.util
import os

import pytest
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


helpers = _load('speed_params_helpers_log', os.path.join(HERE, 'test_speed_params_launch.py'))
launch_module = helpers.launch_module

SIM = {'reversible_drive': 'true', 'drive_mode': 'speed_rate',
       'speed_params': helpers.SIM_SPEED_FILE}


def _node_arguments(arguments):
    """{executable: [command-line arguments]} of every node that would run (not composed)."""
    context = helpers._context(arguments)
    out = {}
    for entity in helpers._walk(context, launch_module.launch_setup(context)):
        if not isinstance(entity, Node):
            continue
        executable = perform_substitutions(
            context, normalize_to_list_of_substitutions(entity.node_executable))
        raw = getattr(entity, '_Node__arguments', None) or []
        out[executable] = [perform_substitutions(context, normalize_to_list_of_substitutions(a))
                           for a in raw]
    return out


def test_default_is_empty():
    arg = next(a for a in launch_module.ARGUMENTS if a.name == 'controller_log_level')
    assert perform_substitutions(helpers._context({}), arg.default_value) == ''
    assert sorted(arg.choices) == ['', 'debug', 'error', 'fatal', 'info', 'warn']


@pytest.mark.parametrize('arguments', [SIM, {'reversible_drive': 'true'}])
def test_empty_is_todays_stack(arguments):
    # Today's stack: every node gets the global level and nothing else.
    nodes = _node_arguments(dict(arguments, controller_log_level=''))
    assert 'controller_server' in nodes and len(nodes) > 1
    assert {k: v for k, v in nodes.items() if v != ['--ros-args', '--log-level', 'info']} == {}


def test_debug_reaches_the_controller_server_alone():
    before = _node_arguments(SIM)
    after = _node_arguments(dict(SIM, controller_log_level='debug'))
    assert after['controller_server'] == [
        '--ros-args', '--log-level', 'info', '--log-level', 'controller_server:=debug']
    assert {k: v for k, v in after.items() if k != 'controller_server'} == \
        {k: v for k, v in before.items() if k != 'controller_server'}
