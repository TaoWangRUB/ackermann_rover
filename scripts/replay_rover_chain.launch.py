"""robot_bringup.launch.py as the rover runs it, for scripts/replay_rover_bag.sh.

  ros2 launch scripts/replay_rover_chain.launch.py replay_config:=<file.json> <robot_bringup args>

Includes robot_bringup.launch.py unchanged; every other argument on the command line goes to it
(launch configurations reach included files), so the replay passes the rover units' own
arguments (scripts/systemd/units/rover-slam.service.in, rover-nav2.service.in) with
use_sim_time:=true. The JSON file says two things the launch files have no argument for:

  drop_executables  nodes left out by their program name, e.g. the RTAB-Map nodes of
                    rtabmap_slam.launch.py when the replay runs without SLAM (that file starts
                    them together with depthimage_to_laserscan, rgbd_to_scan, and has no switch
                    for them). Logged as "replay: left out <package>/<program>".
  node_params       {node name: {parameter: value}}: added after the node's own parameters
                    (the last value wins), for nodes whose parameters are written in a launch
                    file, e.g. rgbd_to_scan's scan_height. Logged as "replay: parameters for
                    <node>: ...". Nav2's nodes get theirs through a copy of the parameter file
                    (nav2_params_file), not here.

Both work by wrapping launch_ros's Node.execute for this launch process only; no launch file or
parameter file of a package is changed.
"""

import json
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
import launch_ros.actions
from launch_ros.utilities import normalize_parameters


def _wrap_node_execute(drop, node_params, log):
    original = launch_ros.actions.Node.execute

    def execute(self, context):
        exe = perform_substitutions(context, normalize_to_list_of_substitutions(
            self._Node__node_executable))
        pkg = perform_substitutions(context, normalize_to_list_of_substitutions(
            self._Node__package))
        if exe in drop:
            log(f'replay: left out {pkg}/{exe}')
            return None
        name = self._Node__node_name
        if name is not None:
            name = perform_substitutions(context, normalize_to_list_of_substitutions(name))
            if name in node_params:
                extra = node_params[name]
                self._Node__parameters = list(self._Node__parameters or []) + list(
                    normalize_parameters([extra]))
                log(f'replay: parameters for {name}: {json.dumps(extra, sort_keys=True)}')
        return original(self, context)

    launch_ros.actions.Node.execute = execute


def _setup(context):
    from launch.actions import LogInfo

    path = LaunchConfiguration('replay_config').perform(context)
    with open(path, encoding='utf-8') as f:
        cfg = json.load(f)
    drop = set(cfg.get('drop_executables') or [])
    node_params = cfg.get('node_params') or {}
    # Printed straight away (a LogInfo action would come after the nodes' own start lines).
    _wrap_node_execute(drop, node_params, lambda msg: print(f'[replay_rover_chain] {msg}',
                                                               flush=True))
    bringup = os.path.join(get_package_share_directory('robot_bringup'), 'launch',
                           'robot_bringup.launch.py')
    return [
        LogInfo(msg=f'replay: {bringup} with config {path}'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(bringup)),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('replay_config', description='JSON file, see the header'),
        OpaqueFunction(function=_setup),
    ])
