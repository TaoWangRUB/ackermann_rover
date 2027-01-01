"""Mapping needs an odometry source (RTAB-Map starts none of its own): without one both launch files
end with an error before anything is started, with one RTAB-Map reads its topic, and the simulator
falls back to the simulated T265. The launch files are gone through in the order launch takes them;
no node is started."""

import os

import pytest
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, SetLaunchConfiguration)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node

TEST_DIR = os.path.dirname(os.path.abspath(__file__))
ROBOT_BRINGUP = os.path.join(TEST_DIR, '..', 'launch', 'robot_bringup.launch.py')
RTABMAP_SLAM = os.path.join(get_package_share_directory('rtabmap_bringup'), 'launch', 'rtabmap_slam.launch.py')
SOURCES = {'use_cuvslam_odom': '/cuvslam_odom', 'use_rgbd_odom': '/cuvslam_rgbd_odom',
           'use_vins_odom': '/vins_odom', 'use_t265_odom': '/t265/odom_base'}
ROVER = {'use_gazebo': 'false', 'use_sim_time': 'false', 'depth_camera': 'd435i'}


class Start:
    """What `ros2 launch FILE ARGUMENTS` would start until the first error: `started` names the
    processes and included files in order, `odom` is what each RTAB-Map node's odom input becomes,
    `error` is the message that ends the launch (None without one)."""

    def __init__(self, launch_file, **arguments):
        self.context = LaunchContext()
        self.context.launch_configurations.update(arguments)
        self.started, self.odom, self.error = [], {}, None
        try:
            self.visit(PythonLaunchDescriptionSource(launch_file).get_launch_description(self.context).entities)
        except RuntimeError as e:
            self.error = str(e)

    def perform(self, value):
        return perform_substitutions(self.context, normalize_to_list_of_substitutions(value))

    def included(self, include):
        return os.path.basename(self.perform(include.launch_description_source._LaunchDescriptionSource__location))

    def visit(self, entities):
        for e in entities:
            if isinstance(e, LaunchDescription):
                self.visit(e.entities)
            elif e.condition is not None and not e.condition.evaluate(self.context):
                continue
            elif isinstance(e, Node):
                name = self.perform(e.node_executable)
                self.started.append(name)
                remaps = {self.perform(a): self.perform(b) for a, b in e._Node__remappings or []}
                if name in ('rtabmap', 'rtabmap_viz'):
                    self.odom[name] = remaps['odom']
            elif isinstance(e, ExecuteProcess):
                self.started.append('process')
            elif isinstance(e, IncludeLaunchDescription) and self.included(e) != 'rtabmap_slam.launch.py':
                self.started.append(self.included(e))
            elif isinstance(e, (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                                SetLaunchConfiguration)):
                self.visit(e.execute(self.context) or [])


def assert_refused(start):
    assert start.error is not None, f'no error; started {start.started}, odom input {start.odom}'
    assert 'odometry source' in start.error
    for name in SOURCES:
        assert name in start.error
    # Not even before the error: launch does not stop a process it has just started when a later
    # action raises, so a camera driver would be left running.
    assert start.started == []


@pytest.mark.parametrize('arguments', [{}, {'vision': 'false'}, {'localization': 'true'}])
def test_mapping_launch_without_a_source_is_refused(arguments):
    assert_refused(Start(RTABMAP_SLAM, **arguments))


@pytest.mark.parametrize('source', SOURCES)
def test_mapping_launch_reads_the_chosen_source(source):
    start = Start(RTABMAP_SLAM, **{source: 'true'})
    assert start.error is None
    assert start.odom == {'rtabmap': SOURCES[source], 'rtabmap_viz': SOURCES[source]}


@pytest.mark.parametrize('localization', ['false', 'true'])
def test_rover_mapping_without_a_source_is_refused(localization):
    # hw_enable_t265 starts the camera, it does not choose it as the source.
    start = Start(ROBOT_BRINGUP, rtabmap='true', localization=localization, hw_enable_t265='true', **ROVER)
    assert_refused(start)
    assert 'use_gazebo:=false' in start.error


@pytest.mark.parametrize('source', SOURCES)
def test_rover_mapping_with_a_source_starts(source):
    start = Start(ROBOT_BRINGUP, rtabmap='true', **{source: 'true'}, **ROVER)
    assert start.error is None
    assert start.odom == {'rtabmap': SOURCES[source]}


def test_rover_without_mapping_needs_no_source():
    start = Start(ROBOT_BRINGUP, rtabmap='false', **ROVER)
    assert start.error is None
    assert 'realsense_camera.launch.py' in start.started


def test_simulator_without_a_source_takes_the_simulated_t265():
    start = Start(ROBOT_BRINGUP, use_gazebo='true', depth_camera='d435i', rtabmap='true')
    assert start.error is None
    assert start.odom == {'rtabmap': '/t265/odom_base'}
    assert 'odom_tf_relay' in start.started
