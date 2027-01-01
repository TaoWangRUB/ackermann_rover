# Copyright 2027, Tao Wang. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause

"""The command line px4_bringup.launch.py gives the MAVLink bridge. Nothing is started."""

import importlib.util
import os

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.utilities import perform_substitutions
from launch_ros.actions import Node

LAUNCH_FILE = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', 'launch', 'px4_bringup.launch.py')


def bridge_arguments(arguments):
    """Return the bridge's arguments as {option: value}."""
    spec = importlib.util.spec_from_file_location('px4_bringup_launch_mavlink', LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    description = module.generate_launch_description()
    context = LaunchContext()
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            context.launch_configurations[action.name] = perform_substitutions(
                context, action.default_value)
    context.launch_configurations.update(arguments)
    for action in description.entities:
        # No public getter for the executable of a Node that has not run (as in
        # test_launch_auto_activate.py).
        if isinstance(action, Node) and action._Node__node_executable == 'px4_mavlink_vpe.py':
            assert action.condition.evaluate(context)
            # cmd[0] is the executable. From --ros-args on it is launch_ros's own part, which
            # can only be evaluated while the node runs.
            words = []
            for word in action.cmd[1:]:
                words.append(perform_substitutions(context, word))
                if words[-1] == '--ros-args':
                    words.pop()
                    break
            return dict(zip(words[::2], words[1::2]))
    raise AssertionError('no px4_mavlink_vpe.py node')


def test_the_configured_device_baud_rate_and_rate_reach_the_bridge():
    given = bridge_arguments({
        'enable_vo_bridge': 'true', 'odometry_transport': 'mavlink',
        'mavlink_device': '/dev/ttyUSB7', 'mavlink_baud': '115200', 'mavlink_rate': '30',
        'odom_topic': '/some/odometry'})
    assert given == {'--topic': '/some/odometry', '--device': '/dev/ttyUSB7',
                     '--baud': '115200', '--rate': '30'}
