#!/usr/bin/env python3
"""scripts/global_start/gs_probe.py run whole without a simulator: the real launch file of RTAB-Map, the
real program, the real take-over and trials, only Gazebo is replaced. A stand-in serves the images,
depth, odometry and clock of nodes of a recorded database of the simulated hall, so every node is a place
whose pose is known. Not a unit test (it takes minutes and needs a database); run by hand, in the dev
container with the workspace sourced:

  python3 scripts/tests/global_start/offline_proof.py cold --db lap.db --out DIR --poses top_forward ...
  python3 scripts/tests/global_start/offline_proof.py before --db lap.db --out DIR
  python3 scripts/tests/global_start/offline_proof.py second --db lap.db --out DIR   (beside a mapping one)

The rover "stands" at the node nearest to the pose asked for. Trials here show that the tool works, not how well
RTAB-Map finds a place: a node's own images are matched with themselves.
"""

import json
import math
import os
import signal
import subprocess
import sys
import time

DOMAIN = '76'
os.environ.update(ROS_DOMAIN_ID=DOMAIN, ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', ROS_STATIC_PEERS='')
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'global_start'))
import gs_eval as ev  # noqa: E402
import gs_probe  # noqa: E402

# The lap of the recorded database started at the course's start place with the map's origin there
# (hall.yaml: loop forward s 0.2 is x -2.3, y -2.2, heading 0).
COURSE_FROM_MAP = (-2.3, -2.2, 0.0)
ODOM_FROM_MAP = (0.7, 0.3, math.radians(40.0))      # an odometry that did not start at the map's origin


def nodes_of(db, work):
    """{id: (stamp, map pose)} of the nodes with images, exported by RTAB-Map's own tool."""
    subprocess.run(['rtabmap-export', '--poses', '--poses_format', '11', '--opt', '2', '--output_dir', work, '--output', 'proof', db],
                   check=True, capture_output=True)
    subprocess.run(['rtabmap-export', '--images', '--output_dir', work, '--output', 'proof', db], check=True, capture_output=True)
    return {n: (t, p) for n, t, p in ev.read_graph(os.path.join(work, 'proof_poses.txt'))}


def serve(work):
    """The stand-in for Gazebo: publishes what work/now.json says ({stamp, map}) at 10 Hz."""
    import cv2
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import CameraInfo, Image
    from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
    rclpy.init()
    n = Node('stand_in_for_gazebo')
    clock = n.create_publisher(Clock, '/clock', 10)
    rgb, depth = n.create_publisher(Image, '/d435i/image', 5), n.create_publisher(Image, '/d435i/depth_image', 5)
    info, odom = n.create_publisher(CameraInfo, '/d435i/camera_info', 5), n.create_publisher(Odometry, '/stand_in/odom', 20)
    tf, static = TransformBroadcaster(n), StaticTransformBroadcaster(n)

    def transform(parent, child, x, y, z, q):
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = parent, child
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, z
        t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = q
        return t
    # The camera as the database's calibration has it: 0.1976, 0.0175, 0.1235 m, looking ahead.
    static.sendTransform([transform('ackermann/base_link', 'camera_optical', 0.1976, 0.0175, 0.1235, (-0.5, 0.5, -0.5, 0.5)),
                          transform('ackermann/base_link', 'camera_level', 0.1976, 0.0175, 0.1235, (0.0, 0.0, 0.0, 1.0))])
    t0, cache, i = time.time(), {}, 0
    while rclpy.ok():
        now = time.time() - t0 + 1.0
        c = Clock()
        c.clock.sec, c.clock.nanosec = int(now), int((now % 1) * 1e9)
        clock.publish(c)
        with open(os.path.join(work, 'now.json'), encoding='utf-8') as f:
            state = json.load(f)
        if i % 5 == 0:
            x, y, yaw = ev.compose(ODOM_FROM_MAP, state['map'])
            q = (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
            t = transform('odom', 'ackermann/base_link', x, y, 0.0, q)
            t.header.stamp = c.clock
            tf.sendTransform(t)
            o = Odometry()
            o.header.frame_id, o.child_frame_id, o.header.stamp = 'odom', 'ackermann/base_link', c.clock
            o.pose.pose.position.x, o.pose.pose.position.y = x, y
            o.pose.pose.orientation.z, o.pose.pose.orientation.w = q[2], q[3]
            for k in (0, 7, 14, 21, 28, 35):
                o.pose.covariance[k] = o.twist.covariance[k] = 1e-3
            odom.publish(o)
        if i % 10 == 0:
            key = state['stamp']
            if key not in cache:
                cache[key] = (cv2.imread(f'{work}/proof_rgb/{key:.6f}.jpg'), cv2.imread(f'{work}/proof_depth/{key:.6f}.png', cv2.IMREAD_UNCHANGED))
            for pub, img, enc in ((rgb, cache[key][0], 'bgr8'), (depth, cache[key][1], '16UC1')):
                m = Image()
                m.header.frame_id, m.header.stamp = 'camera_optical', c.clock
                m.height, m.width, m.encoding = img.shape[0], img.shape[1], enc
                m.step, m.data = img.strides[0], img.tobytes()
                pub.publish(m)
            k = CameraInfo()
            k.header.frame_id, k.header.stamp, k.height, k.width = 'camera_optical', c.clock, 480, 640
            f_ = 381.36246688
            k.distortion_model, k.d = 'plumb_bob', [0.0] * 5
            k.k, k.r = [f_, 0.0, 320.0, 0.0, f_, 240.0, 0.0, 0.0, 1.0], [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
            k.p = [f_, 0.0, 320.0, 0.0, 0.0, f_, 240.0, 0.0, 0.0, 0.0, 1.0, 0.0]
            info.publish(k)
        i += 1
        rclpy.spin_once(n, timeout_sec=0.0)
        time.sleep(0.01)


class RecordedHall:
    """gs_probe.GazeboHall's interface on the recorded nodes."""

    image_topic = '/d435i/image'

    def __init__(self, out, course, drift):
        self.out, self.procs = out, []

    def start(self, db, params, localization=True):
        self.nodes = nodes_of(SOURCE_DB, self.out)
        self.place((-2.3, -2.2, 0.0))
        run_db = os.path.join(self.out, 'hall.db')
        if localization:
            subprocess.run(['cp', db, run_db], check=True)
        with open(os.path.join(self.out, 'db.yaml'), 'w', encoding='utf-8') as f:
            f.write('/**:\n  ros__parameters:\n    database_path: "%s"\n' % run_db)
            # The lap was recorded with marker detection on, and RTAB-Map takes what it is not given
            # from the database: off, as in a hall without plates.
            f.writelines(f'    {k}: "{v}"\n' for k, v in {'RGBD/MarkerDetection': 'false', **params}.items())
        self.log = open(os.path.join(self.out, 'hall.launch.log'), 'w', encoding='utf-8')
        self.procs = [
            subprocess.Popen([sys.executable, os.path.abspath(__file__), 'serve', self.out], start_new_session=True, stdout=self.log, stderr=self.log),
            subprocess.Popen(['ros2', 'launch', 'rtabmap_bringup', 'rtabmap_slam.launch.py', 'use_sim_time:=true',
                              f'localization:={"true" if localization else "false"}',
                              'use_t265_odom:=true', 't265_odom_topic:=/stand_in/odom', 'rgb_image_topic:=/d435i/image',
                              'rgb_camera_info_topic:=/d435i/camera_info', 'depth_image_topic:=/d435i/depth_image',
                              'depth_camera_info_topic:=/d435i/camera_info', 'scan_frame:=camera_level',
                              'rtabmap_vis_estimation_type:=1', 'rtabmap_vis_max_depth:=4.0', 'rtabmap_vis_min_inliers:=10',
                              'rtabmap_kp_detector_strategy:=6', f'extra_rtabmap_params_file:={self.out}/db.yaml'],
                             start_new_session=True, stdout=self.log, stderr=self.log)]

    def rtabmap_pid(self):
        for pid in filter(str.isdigit, os.listdir('/proc')):
            try:
                if os.getpgid(int(pid)) == self.procs[1].pid and gs_probe.read_command(pid)[0].endswith('/rtabmap'):
                    return int(pid)
            except (OSError, IndexError):
                pass
        return None

    def place(self, pose):
        def far(item):
            p = ev.compose(COURSE_FROM_MAP, item[1][1])
            return math.hypot(p[0] - pose[0], p[1] - pose[1]) + abs(ev.wrap(p[2] - pose[2]))
        node, (stamp, self.at) = min(self.nodes.items(), key=far)
        tmp = os.path.join(self.out, 'now.tmp')
        with open(tmp, 'w', encoding='utf-8') as f:
            json.dump({'stamp': stamp, 'map': self.at, 'node': node}, f)
        os.replace(tmp, os.path.join(self.out, 'now.json'))

    def move(self, pose):
        self.place(pose)
        return self.truth()[0]

    def truth(self):
        return ev.compose(COURSE_FROM_MAP, self.at), 0.0

    def stop(self):
        for p in reversed(self.procs):
            if p.poll() is None:
                p.send_signal(signal.SIGINT if p is self.procs[1] else signal.SIGTERM)
                try:
                    p.wait(timeout=30)
                except subprocess.TimeoutExpired:
                    os.killpg(p.pid, signal.SIGKILL)
                    p.wait()


def second(db, out):
    """gs_probe.py second beside a mapping RTAB-Map of a stand-in session: both update, and only the
    session's own one sends map -> odom."""
    os.environ['SIM_SESSION'] = 'gs_offline_proof'
    hall = RecordedHall(out, 'hall', '')
    probe = None
    try:
        hall.start(db, {}, localization=False)
        end = time.time() + 60
        while hall.rtabmap_pid() is None and time.time() < end:
            time.sleep(0.5)
        probe = subprocess.Popen([sys.executable, '-u', gs_probe.__file__, 'second', '--db', db, '--out', out], start_new_session=True)
        time.sleep(40)
        corrections = map_to_odom(5.0)
        topics = subprocess.run(['ros2', 'topic', 'list', '--no-daemon', '--spin-time', '5'], capture_output=True, text=True).stdout.split()
        params = {ns: subprocess.run(['ros2', 'param', 'get', '--no-daemon', '--spin-time', '5', '--hide-type', f'{ns}/rtabmap', 'Mem/IncrementalMemory'],
                                     capture_output=True, text=True).stdout.strip().lower() for ns in ('', '/gs_second')}
    finally:
        if probe is not None:
            probe.terminate()
            print('gs_probe.py second ended with', probe.wait(timeout=60))
        hall.stop()
    updates = {}
    for name in ('hall.launch.log', 'second.log'):
        with open(os.path.join(out, name), encoding='utf-8', errors='replace') as f:
            updates[name] = len(ev.update_times_ms(f.read()))
    # The mapping one began its map where the odometry stood, so its map -> odom is none at all; the second, localized in
    # the lap, would send the inverse of ODOM_FROM_MAP (0.8 m, 40 deg).
    tf_from_second = not corrections or max(math.hypot(x, y) + abs(yaw) for x, y, yaw in corrections) > 0.1
    left = [p for p in filter(str.isdigit, os.listdir('/proc')) if _marked(p)]
    print('updates', updates, '| Mem/IncrementalMemory', params, '| /gs_second/info listed', '/gs_second/info' in topics,
          f'| {len(corrections)} map -> odom, one of the second:', tf_from_second, '| processes left', left)
    print([t for t in topics if 'gs_second' in t])
    ok = all(v >= 5 for v in updates.values()) and params == {'': 'true', '/gs_second': 'false'} and not tf_from_second and not left
    print('PROOF second:', 'PASS' if ok else 'FAIL')
    return 0 if ok else 1


def map_to_odom(seconds):
    """Every map -> odom on /tf in that time, whoever sends it."""
    import rclpy
    from tf2_msgs.msg import TFMessage
    rclpy.init()
    n, got = rclpy.create_node('proof_listener'), []

    def on_tf(m):
        got.extend((t.transform.translation.x, t.transform.translation.y, 2 * math.atan2(t.transform.rotation.z, t.transform.rotation.w))
                   for t in m.transforms if t.header.frame_id == 'map')
    n.create_subscription(TFMessage, '/tf', on_tf, 100)
    end = time.time() + seconds
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.1)
    n.destroy_node()
    rclpy.shutdown()
    return got


def _marked(pid):
    try:
        with open(f'/proc/{pid}/environ', 'rb') as f:
            return b'SIM_SESSION=gs_offline_proof' in f.read().split(b'\0') and int(pid) != os.getpid()
    except OSError:
        return False


if __name__ == '__main__':
    if sys.argv[1] == 'serve':
        serve(sys.argv[2])
    argv = sys.argv[1:]
    SOURCE_DB = argv[argv.index('--db') + 1]
    out = argv[argv.index('--out') + 1]
    os.makedirs(out, exist_ok=True)
    if argv[0] == 'second':
        sys.exit(second(SOURCE_DB, out))
    with open(os.path.join(out, 'alignment.json'), 'w', encoding='utf-8') as f:
        json.dump({'course_from_map': {'x': COURSE_FROM_MAP[0], 'y': COURSE_FROM_MAP[1], 'yaw_deg': 0.0}}, f)
    sys.exit(gs_probe.main(argv + ['--alignment', os.path.join(out, 'alignment.json')], RecordedHall))
