# Copyright 2027, Tao Wang. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause

"""The MAVLink bridge node starts and passes one odometry message on. No device is opened."""

import importlib.util
import os
import sys
import time
import types

from nav_msgs.msg import Odometry
import pytest
import rclpy

try:
    from pymavlink import mavutil
except ImportError:
    # Not a dependency of this package: a stand-in with the names the script uses.
    mavutil = types.SimpleNamespace(
        mavlink=types.SimpleNamespace(MAV_COMP_ID_PERIPHERAL=158), mavlink_connection=None)
    sys.modules['pymavlink'] = types.ModuleType('pymavlink')
    sys.modules['pymavlink'].mavutil = mavutil

SCRIPT = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', 'scripts', 'px4_mavlink_vpe.py')
TOPIC = '/test_px4_mavlink_vpe/odometry'


class FakeConnection:
    """Keeps what the node sends; `mav` is the connection itself."""

    def __init__(self):
        self.mav = self
        self.positions = []
        self.mocaps = []

    def vision_position_estimate_send(self, usec, x, y, z, roll, pitch, yaw):
        self.positions.append((x, y, z, roll, pitch, yaw))

    def att_pos_mocap_send(self, usec, q, x, y, z):
        self.mocaps.append((q, x, y, z))


@pytest.fixture
def ros():
    # Off the real rover's ROS domain 0 and off the network, whatever the shell has: the
    # harness's domain when it set one, else 64 (as rover_monitor's test_cam_probe_imu).
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ['ROS_STATIC_PEERS'] = ''
    rclpy.init(domain_id=int(os.environ.get('ROS_DOMAIN_ID') or 0) or 64)
    yield
    rclpy.shutdown()


@pytest.mark.parametrize('target, serial', [
    ('/dev/ttyACM0', True), ('udpout:127.0.0.1:14550', False)])
def test_node_starts_and_sends_one_odometry_message(ros, monkeypatch, target, serial):
    connection = FakeConnection()
    opened = []

    def connect(device, **kwargs):
        opened.append((device, kwargs.get('baud')))
        return connection

    monkeypatch.setattr(mavutil, 'mavlink_connection', connect)
    spec = importlib.util.spec_from_file_location('px4_mavlink_vpe', SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    node = module.MavlinkVPENode(target, 57600, 50.0, TOPIC)
    try:
        assert opened == [(target, 57600 if serial else None)]
        publisher = node.create_publisher(Odometry, TOPIC, 10)
        rclpy.spin_once(node, timeout_sec=0.1)
        assert connection.positions == []  # nothing to send before the first odometry

        msg = Odometry()
        msg.pose.pose.position.x = 1.0
        msg.pose.pose.position.y = 2.0
        msg.pose.pose.position.z = 3.0
        msg.pose.pose.orientation.w = 1.0
        end = time.monotonic() + 10.0
        while publisher.get_subscription_count() == 0 and time.monotonic() < end:
            time.sleep(0.01)
        publisher.publish(msg)
        while not connection.mocaps and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)

        assert connection.positions[0][:3] == (2.0, 1.0, -3.0)
        assert connection.mocaps[0][1:] == (2.0, 1.0, -3.0)
    finally:
        node.destroy_node()
