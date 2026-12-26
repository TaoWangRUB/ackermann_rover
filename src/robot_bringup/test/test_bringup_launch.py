"""Bring-up test: robot_bringup.launch.py with Gazebo (headless, warehouse world), RTAB-Map and Nav2,
without PX4 SITL.

Opt-in at run time: ROVER_BRINGUP_LAUNCH_TEST=1 in the environment. Without it the launch
description starts nothing and every test case is skipped, so a plain `colcon test` never starts a
simulator. Run it with scripts/run_bringup_test.sh (preflight, verdict, clean-up); it also runs
through `colcon test` or `launch_test` with the opt-in set.

Isolation, the same however the test is started (set below, before anything ROS is imported, for
the launched processes and for the test's own node): ROS domain ROS_DOMAIN, discovery on this
machine only, no static peers (the dev container peers with the real rover on domain 0), a Gazebo
partition of its own on the loopback address. The test refuses to launch (its cases fail with the
reason) when the simulator sessions' Fast DDS profile is missing, gz_ros2_control is not
installed, a Gazebo simulation already runs, or another node is on its ROS domain. RTAB-Map gets a
throwaway database in a temporary folder; rover_monitor stays off.

Verdict rules, all must hold:
  V1 /clock carries messages (the simulation runs).
  V2 The nodes a drive needs without PX4 are in the ROS graph (DRIVE_NODES below).
  V3 /bt_navigator is in lifecycle state active, RTAB-Map publishes its info topic.
  V4 TF map > odom > ackermann/base_link exists; the scan topic Nav2's costmaps read carries data.
  V5 /cmd_vel_nav, /cmd_vel_smoothed and /cmd_vel are geometry_msgs/msg/TwistStamped, each with
     at least one publisher and one subscriber.
  V6 After shutdown every process ended with an exit code EXIT_CODES below allows for it.
Each wait ends as soon as its condition holds and fails at its timeout naming what was missing.
The waits are done by scripts/lib/session_wait.py, the helper of start_sim_session.sh's stages.

What it does not check: PX4, driving, ERROR lines in the logs.

TEST SETTING: ROVER_BRINGUP_TEST_STEP='<session_wait.py step>' adds one more step, e.g.
'topic:^/no_such_topic$', to show how a wait that cannot pass is reported.
"""

import hashlib
import importlib.util
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import unittest

OPT_IN_VAR = 'ROVER_BRINGUP_LAUNCH_TEST'
OPT_IN = os.environ.get(OPT_IN_VAR) == '1'
TEST_STEP_VAR = 'ROVER_BRINGUP_TEST_STEP'

REPO = Path(__file__).resolve().parents[3]
SESSION_WAIT = REPO / 'scripts' / 'lib' / 'session_wait.py'
# The simulator sessions' Fast DDS profile (16 MB shared-memory segment: without it camera images
# are lost, see the file's header); start_sim_session.sh sets it the same way.
FASTDDS_PROFILE = REPO / 'config' / 'fastdds_sim_session.xml'

# 0 is the real rover's domain; 71 to 76 unit tests, 77 check_course_sim.sh, 78 and 79 simulator
# sessions, 88 replay_rover_bag.sh. 80 is used by nothing else in this repository.
ROS_DOMAIN = '80'
GZ_PARTITION = 'rover_bringup_test'
ISOLATION = {
    'ROS_DOMAIN_ID': ROS_DOMAIN,
    'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST',
    'ROS_STATIC_PEERS': '',
    'GZ_PARTITION': GZ_PARTITION,
    'GZ_IP': '127.0.0.1',
}
os.environ.update(ISOLATION)
os.environ.pop('ROS_LOCALHOST_ONLY', None)
# Discovery server, Cyclone DDS and Gazebo relay settings would reach past the domain and localhost.
for _var in ('ROS_DISCOVERY_SERVER', 'ROS_SUPER_CLIENT', 'CYCLONEDDS_URI', 'GZ_RELAY'):
    os.environ.pop(_var, None)
os.environ['FASTRTPS_DEFAULT_PROFILES_FILE'] = str(FASTDDS_PROFILE)
os.environ['FASTDDS_DEFAULT_PROFILES_FILE'] = str(FASTDDS_PROFILE)

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError  # noqa: E402
from launch import LaunchDescription  # noqa: E402
from launch.actions import IncludeLaunchDescription, TimerAction  # noqa: E402
from launch.launch_description_sources import PythonLaunchDescriptionSource  # noqa: E402
import launch_testing  # noqa: E402
import launch_testing.actions  # noqa: E402
import rclpy  # noqa: E402
import yaml  # noqa: E402

# Wall-time timeouts. Measured 2026-12-26 on the laptop in two runs:
# /clock 2.9 and 3.2 s after the launch; RTAB-Map's info 3.7 and 3.5 s after that; bt_navigator
# active 65.5 and 65.3 s after that (72 s after the launch); the drive nodes at once after that;
# the TF chain and /scan 1.4 and 2.1 s after that; the cmd_vel topics in the graph at once.
CLOCK_TIMEOUT_S = 120      # V1: about 40 times the measured 3 s, for a loaded laptop
NAV2_TIMEOUT_S = 300       # V3: start_sim_session.sh's stage timeout; measured 69 s
NODES_TIMEOUT_S = 60       # V2: as stage 7: all were up by V3, a node missing after 60 s won't come
TF_SCAN_TIMEOUT_S = 60     # V4: measured 1.4 and 2.1 s
CMD_VEL_TIMEOUT_S = 60     # V5: measured at once (the publishers and subscribers come with Nav2)
TEST_STEP_TIMEOUT_S = 20   # TEST SETTING: as start_sim_session.sh's SIM_SESSION_TEST_STEP
LEFTOVER_TIMEOUT_S = 10    # after shutdown; launch has already escalated to SIGKILL for its own

# V2: start_sim_session.sh's stage 7 list (DRIVE_NODES) without the nodes that need PX4,
# rover_monitor or a course:
#   /rover_speed_rate_mode   px4_bringup's drive mode, needs PX4
#   /px4_vision_odom         px4_bringup's VO bridge, needs PX4
#   /px4_vehicle_odometry    px4_bringup's VO bridge, needs PX4
#   /telemetry_publisher     rover_monitor, off here
#   course nodes (/course_localizer, /route_server, /route_plan_relay, /lane_marking_localizer):
#                            only with a course, none here
DRIVE_NODES = [
    '/robot_state_publisher', '/ros_gz_bridge', '/sim_t265_odom_relay', '/rgbd_sync', '/rtabmap',
    '/rgbd_to_scan', '/controller_server', '/planner_server', '/behavior_server', '/bt_navigator',
    '/velocity_smoother', '/collision_monitor', '/lifecycle_manager_navigation',
    '/local_costmap/local_costmap', '/global_costmap/global_costmap',
]
# V5: Nav2's command chain: controller -> /cmd_vel_nav -> velocity smoother -> /cmd_vel_smoothed
# -> collision monitor -> /cmd_vel.
CMD_VEL_TOPICS = ['/cmd_vel_nav', '/cmd_vel_smoothed', '/cmd_vel']
CMD_VEL_TYPE = 'geometry_msgs/msg/TwistStamped'

# V6: the exit codes each process may end with, by launch's process name (without its "-N").
# A stop by signal gives 0 (the node handles SIGINT and returns), -2 (SIGINT ends it) or -15
# (SIGTERM, which launch sends 5 s after a SIGINT that did not stop the process). SIGKILL (-9)
# is not allowed: it means a process did not stop. Measured 2026-12-26: every node 0; gazebo -15 (the
# `sh -c ruby gz sim` wrapper does not end within 5 s of SIGINT); a spawner that was stopped while
# waiting 0, one that gave up 1. A process not in this table fails the check.
STOP_CODES = (0, -2, -15)
EXIT_CODES = {
    **{name: STOP_CODES for name in (
        'gazebo', 'parameter_bridge', 'robot_state_publisher', 't265_sim_camera_info.py',
        'odom_tf_relay', 'rgbd_sync', 'depthimage_to_laserscan_node', 'rtabmap', 'point_cloud_xyz',
        'obstacles_detection', 'controller_server', 'planner_server', 'behavior_server',
        'bt_navigator', 'velocity_smoother', 'collision_monitor', 'blind_zone_hold',
        'lifecycle_manager',
        'bash',            # robot_bringup's wait for RTAB-Map before Nav2: 0 when it is done
    )},
    'create': (0,),        # ros_gz_sim spawns the rover and ends
    'spawner': (0,),       # controller_manager's spawners: 0 when done, and when stopped waiting
}


def _scan_topics():
    """The topic of the observation source `scan` of both costmaps' obstacle layer."""
    path = os.path.join(get_package_share_directory('ackermann_nav2_bringup'), 'config', 'nav2_params.yaml')
    with open(path, encoding='utf-8') as f:
        params = yaml.safe_load(f)
    return sorted({params[c][c]['ros__parameters']['obstacle_layer']['scan']['topic']
                   for c in ('local_costmap', 'global_costmap')})


def _gz_sims():
    """Running Gazebo simulators (a `gz sim` command line, as sim_doctor.sh matches them)."""
    found = []
    for pid in filter(str.isdigit, os.listdir('/proc')):
        try:
            argv = Path(f'/proc/{pid}/cmdline').read_bytes().replace(b'\0', b' ').decode(errors='replace')
        except OSError:
            continue
        if re.match(r'^(([^ ]*/)?ruby[0-9.]* +)?([^ ]*/)?gz +sim( |$)', argv):
            found.append(f'pid {pid}: {argv.strip()[:100]}')
    return found


def _other_nodes_on_domain():
    """Nodes already on this test's ROS domain (3 s of discovery in a context of its own)."""
    from rclpy.executors import SingleThreadedExecutor
    ctx = rclpy.Context()
    rclpy.init(context=ctx)
    try:
        node = rclpy.create_node('bringup_test_probe', context=ctx, start_parameter_services=False)
        executor = SingleThreadedExecutor(context=ctx)
        executor.add_node(node)
        end = time.monotonic() + 3.0
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=0.2)
        # A ros2 command line daemon left on this domain does no harm.
        names = [ns.rstrip('/') + '/' + n for n, ns in node.get_node_names_and_namespaces()
                 if n != 'bringup_test_probe' and not n.startswith('_ros2cli_')]
        executor.remove_node(node)
        node.destroy_node()
        return names
    finally:
        rclpy.shutdown(context=ctx)


def _refusal():
    """Why the test must not launch, or '' when it may."""
    if not FASTDDS_PROFILE.is_file():
        return f'{FASTDDS_PROFILE} is missing: without it the simulated cameras lose images'
    try:
        get_package_share_directory('gz_ros2_control')
    except PackageNotFoundError:
        distro = os.environ.get('ROS_DISTRO', '<distro>')
        return ('gz_ros2_control is not installed: the simulation without PX4 drives the rover '
                'through it, and this container has none. docker/Dockerfile installs it: rebuild '
                f'the image, or install ros-{distro}-gz-ros2-control in the container')
    sims = _gz_sims()
    if sims:
        return ('a Gazebo simulation already runs (one simulator at a time on this machine): '
                + '; '.join(sims))
    others = _other_nodes_on_domain()
    if others:
        return f'ROS domain {ROS_DOMAIN} is in use: {" ".join(sorted(others))}'
    return ''


def _rover_db_path():
    """RTAB-Map's default database (rtabmap_bringup's rtabmap_slam.launch.py RTABMAP_DB_PATH)."""
    path = os.path.join(get_package_share_directory('rtabmap_bringup'), 'launch', 'rtabmap_slam.launch.py')
    spec = importlib.util.spec_from_file_location('rtabmap_slam_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.RTABMAP_DB_PATH


def _file_state(path):
    if not os.path.isfile(path):
        return None
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            h.update(block)
    st = os.stat(path)
    return (st.st_size, st.st_mtime_ns, h.hexdigest())


REFUSED = _refusal() if OPT_IN else ''
TMP_PREFIX = 'rover_bringup_test_'


def generate_test_description():
    if not OPT_IN or REFUSED:
        # Nothing is started. The timer only keeps the launch open while the (skipped or refused)
        # cases run: launch_testing fails a launch that ends before its tests; the shutdown after
        # the tests cancels it.
        return LaunchDescription([TimerAction(period=3600.0, actions=[]),
                                  launch_testing.actions.ReadyToTest()]), {
            'tmp_dir': None, 'rover_db': None, 'rover_db_before': None}
    # Throwaway folders of earlier runs that ended before their clean-up (ctest's timeout, a
    # crash). No other run is active: the refusal check found no Gazebo and no node on the domain.
    for old in Path(tempfile.gettempdir()).glob(f'{TMP_PREFIX}*'):
        shutil.rmtree(old, ignore_errors=True)
    tmp_dir = tempfile.mkdtemp(prefix=TMP_PREFIX)
    db_params = os.path.join(tmp_dir, 'rtabmap_db.yaml')
    with open(db_params, 'w', encoding='utf-8') as f:
        f.write('/**:\n  ros__parameters:\n'
                f'    database_path: "{os.path.join(tmp_dir, "rtabmap.db")}"\n')
    rover_db = _rover_db_path()
    world = os.path.join(get_package_share_directory('description_robot'), 'worlds', 'warehouse.sdf')
    speed = os.path.join(get_package_share_directory('ackermann_nav2_bringup'), 'config',
                         'nav2_params_sim_speed.yaml')
    # start_sim_session.sh's stage 2 command with its defaults, except where noted.
    args = {
        'use_gazebo': 'true', 'use_sim_time': 'true',
        'enable_px4_sitl': 'false',            # differs: this test runs without PX4
        'depth_camera': 'd435i', 'rtabmap': 'true', 'localization': 'false',
        'delete_db_on_start': 'false',
        'extra_rtabmap_params_file': db_params,  # differs: the test's own throwaway database
        'rtabmap_vis_estimation_type': '1', 'rtabmap_vis_max_depth': '4.0',
        'rtabmap_vis_min_inliers': '10', 'rtabmap_kp_detector_strategy': '6',
        'nav2': 'true', 'nav2_controller': 'mppi', 'reversible_drive': 'true', 'rviz': 'false',
        # differs: no course arguments (course:=, lane_markings:=): the plain warehouse world
        'lane_controller': 'frenet', 'drive_mode': 'speed_rate',
        'nav2_speed_params': speed,
        'gazebo_args': f'-s -r {world}',
    }
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('robot_bringup'), 'launch', 'robot_bringup.launch.py')),
        launch_arguments=args.items())
    return LaunchDescription([bringup, launch_testing.actions.ReadyToTest()]), {
        'tmp_dir': tmp_dir, 'rover_db': rover_db, 'rover_db_before': _file_state(rover_db)}


def _wait(timeout_s, *steps):
    """Run session_wait.py; (passed, its output)."""
    cmd = [sys.executable, '-u', str(SESSION_WAIT), '--timeout', str(timeout_s), *steps]
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout_s + 60)
        out = r.stdout + r.stderr
        passed = r.returncode == 0
    except subprocess.TimeoutExpired as e:
        out = f'session_wait.py gave no verdict within {timeout_s + 60} s: {e.stdout or ""}'
        passed = False
    print(f'session_wait.py --timeout {timeout_s} {" ".join(steps)}\n{out}', flush=True)
    return passed, out


def _failure(out):
    lines = [ln for ln in out.splitlines() if ln.startswith(('FAIL ', 'MISSING ', 'NODES '))]
    return '\n'.join(lines) or out.strip() or 'session_wait.py printed nothing'


def _descendants(root):
    children = {}
    for pid in filter(str.isdigit, os.listdir('/proc')):
        try:
            stat = Path(f'/proc/{pid}/stat').read_text()
            children.setdefault(int(stat.rsplit(')', 1)[1].split()[1]), []).append(int(pid))
        except (OSError, ValueError, IndexError):
            continue
    out, todo = [], [root]
    while todo:
        for c in children.get(todo.pop(), []):
            out.append(c)
            todo.append(c)
    return out


def _environ(pid):
    raw = Path(f'/proc/{pid}/environ').read_bytes()
    return dict(kv.split('=', 1) for kv in raw.decode(errors='replace').split('\0') if '=' in kv)


def _own_processes():
    """Processes carrying this test's Gazebo partition (not this process and its parents)."""
    mine, pid = set(), os.getpid()
    while pid > 1:
        mine.add(pid)
        try:
            pid = int(Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()[1])
        except (OSError, ValueError, IndexError):
            break
    found = {}
    for p in filter(str.isdigit, os.listdir('/proc')):
        if int(p) in mine:
            continue
        try:
            if _environ(p).get('GZ_PARTITION') == GZ_PARTITION:
                found[int(p)] = Path(f'/proc/{p}/cmdline').read_bytes().replace(b'\0', b' ').decode(
                    errors='replace').strip()[:120]
        except OSError:
            continue
    return found


@unittest.skipUnless(OPT_IN, f'opt-in only: {OPT_IN_VAR}=1 (scripts/run_bringup_test.sh)')
class TestBringup(unittest.TestCase):
    """V1 to V5 while the stack runs, in the order of start_sim_session.sh's stages."""

    stack_down = ''   # set when V1 or V3 failed: the later waits are not run

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('bringup_test', start_parameter_services=False)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def setUp(self):
        if REFUSED:
            self.fail(f'NOT LAUNCHED: {REFUSED}')

    def _needs_stack(self):
        if self.stack_down:
            self.fail(f'not checked: {self.stack_down}')

    def test_0_isolation(self):
        """The test's own node and every launched process: own domain, localhost, no peers."""
        self.assertEqual(self.node.context.get_domain_id(), int(ROS_DOMAIN))
        for k, v in ISOLATION.items():
            self.assertEqual(os.environ.get(k), v, k)
        # Every process the launch has started by now (Gazebo first): the same environment, and
        # no rover_monitor among them.
        deadline = time.monotonic() + CLOCK_TIMEOUT_S
        procs = []
        while time.monotonic() < deadline and not any('gz sim' in _cmd(p) for p in procs):
            time.sleep(0.5)
            procs = _descendants(os.getpid())
        self.assertTrue(procs, 'the launch started no process')
        self._check_isolation(procs)

    def _check_isolation(self, procs):
        """Each process: the ISOLATION environment, and none of them rover_monitor."""
        wrong, seen = [], []
        for pid in procs:
            try:
                env, cmd = _environ(pid), _cmd(pid, strict=True)
            except OSError:
                continue   # ended meanwhile
            seen.append(f'{pid} {cmd[:80]}')
            bad = {k: env.get(k, '<unset>') for k, v in ISOLATION.items() if env.get(k) != v}
            if bad or 'rover_monitor' in cmd:
                wrong.append(f'{pid} {cmd[:80]}: {bad or "rover_monitor"}')
        print(f'launched processes checked ({len(seen)}):\n  ' + '\n  '.join(seen), flush=True)
        self.assertFalse(wrong, 'processes outside the isolation:\n' + '\n'.join(wrong))

    def test_1_clock(self):
        """V1: /clock carries messages."""
        ok, out = _wait(CLOCK_TIMEOUT_S, 'topic:^/clock$')
        if not ok:
            type(self).stack_down = 'V1 failed (no /clock)'
            self.fail('V1 ' + _failure(out))

    def test_2_nav2_active_rtabmap_info(self):
        """V3: bt_navigator active, RTAB-Map publishes its info topic (start_sim_session.sh stage 6)."""
        self._needs_stack()
        ok, out = _wait(NAV2_TIMEOUT_S, 'topic:^/(rtabmap/)?info$', 'lifecycle:/bt_navigator=active')
        if not ok:
            type(self).stack_down = 'V3 failed (Nav2 not active or no RTAB-Map info)'
            self.fail('V3 ' + _failure(out))

    def test_3_drive_nodes(self):
        """V2: the nodes a drive needs without PX4 are in the ROS graph (stage 7)."""
        self._needs_stack()
        ok, out = _wait(NODES_TIMEOUT_S, 'nodes:' + ','.join(DRIVE_NODES))
        self.assertTrue(ok, 'V2 ' + _failure(out))

    def test_4_tf_and_scan(self):
        """V4: TF map > odom > ackermann/base_link; the costmaps' scan topic carries data."""
        self._needs_stack()
        steps = ['tf:map>odom', 'tf:odom>ackermann/base_link']
        steps += [f'topic:^{re.escape(t)}$' for t in _scan_topics()]
        ok, out = _wait(TF_SCAN_TIMEOUT_S, *steps)
        self.assertTrue(ok, 'V4 ' + _failure(out))

    def test_5_cmd_vel_chain(self):
        """V5: the cmd_vel topics are TwistStamped, each with a publisher and a subscriber."""
        self._needs_stack()
        node = self.node
        deadline = time.monotonic() + CMD_VEL_TIMEOUT_S
        while True:
            rclpy.spin_once(node, timeout_sec=0.25)
            types = dict(node.get_topic_names_and_types())
            missing = []
            for t in CMD_VEL_TOPICS:
                if t not in types:
                    missing.append(f'{t}: not in the graph')
                    continue
                if types[t] != [CMD_VEL_TYPE]:
                    missing.append(f'{t}: type {types[t]}, not [{CMD_VEL_TYPE}]')
                pubs = [i.node_name for i in node.get_publishers_info_by_topic(t)]
                subs = [i.node_name for i in node.get_subscriptions_info_by_topic(t)]
                if not pubs:
                    missing.append(f'{t}: no publisher (subscribers: {subs or "none"})')
                if not subs:
                    missing.append(f'{t}: no subscriber (publishers: {pubs or "none"})')
            if not missing or time.monotonic() >= deadline:
                break
        for t in CMD_VEL_TOPICS:
            print(f'{t}: {types.get(t)} publishers '
                  f'{[i.node_name for i in node.get_publishers_info_by_topic(t)]} subscribers '
                  f'{[i.node_name for i in node.get_subscriptions_info_by_topic(t)]}', flush=True)
        self.assertFalse(missing, f'V5 after {CMD_VEL_TIMEOUT_S} s:\n' + '\n'.join(missing))

    def test_5_launch_isolation(self):
        """After V5 (cases run in name order), with the whole stack up: test_0's check again over
        every process the launch runs now (Nav2, the spawners, the waits started after Gazebo)."""
        procs = _descendants(os.getpid())
        self.assertTrue(procs, 'no process of the launch runs')
        self._check_isolation(procs)

    @unittest.skipUnless(os.environ.get(TEST_STEP_VAR), f'TEST SETTING {TEST_STEP_VAR} not set')
    def test_6_test_setting_step(self):
        """TEST SETTING: one more session_wait.py step from the environment."""
        step = os.environ[TEST_STEP_VAR]
        print(f'TEST SETTING: {TEST_STEP_VAR} {step}', flush=True)
        ok, out = _wait(TEST_STEP_TIMEOUT_S, step)
        self.assertTrue(ok, f'TEST SETTING {TEST_STEP_VAR} step {step}: ' + _failure(out))


def _cmd(pid, strict=False):
    """The command line of a process; '' for one that has ended (strict: OSError)."""
    try:
        return Path(f'/proc/{pid}/cmdline').read_bytes().replace(b'\0', b' ').decode(errors='replace').strip()
    except OSError:
        if strict:
            raise
        return ''


@launch_testing.post_shutdown_test()
@unittest.skipUnless(OPT_IN, f'opt-in only: {OPT_IN_VAR}=1 (scripts/run_bringup_test.sh)')
class TestAfterShutdown(unittest.TestCase):

    def setUp(self):
        if REFUSED:
            self.skipTest(f'nothing was launched: {REFUSED}')

    def test_exit_codes(self, proc_info):
        """V6: every process ended with an exit code EXIT_CODES allows for it."""
        wrong, seen = [], []
        for name in proc_info.process_names():
            code = proc_info[name].returncode
            allowed = EXIT_CODES.get(re.sub(r'-\d+$', '', name))
            seen.append(f'{name} {code}')
            if allowed is None:
                wrong.append(f'{name}: exit code {code}, the process is not in EXIT_CODES')
            elif code not in allowed:
                wrong.append(f'{name}: exit code {code}, allowed {list(allowed)}')
        print('exit codes: ' + ', '.join(seen), flush=True)
        self.assertTrue(seen, 'no process was launched')
        self.assertFalse(wrong, 'V6:\n' + '\n'.join(wrong))

    def test_rtabmap_database_throwaway(self, tmp_dir, rover_db, rover_db_before):
        """RTAB-Map wrote the throwaway database; its default database is unchanged."""
        try:
            self.assertTrue(os.path.isfile(os.path.join(tmp_dir, 'rtabmap.db')),
                            f'no rtabmap.db in {tmp_dir}: RTAB-Map did not use the throwaway database')
            self.assertEqual(_file_state(rover_db), rover_db_before,
                             f'{rover_db} changed during the test')
        finally:
            shutil.rmtree(tmp_dir, ignore_errors=True)

    def test_no_process_left(self):
        """No process of the test is left (by its Gazebo partition): what is left is stopped."""
        # robot_bringup's wait for RTAB-Map (ros2 topic list) starts a ros2 command line daemon on
        # this domain; it is stopped here.
        subprocess.run(['ros2', 'daemon', 'stop'], capture_output=True, timeout=30)
        # launch stops only the processes it started: the Gazebo server under the `sh -c ruby gz
        # sim` wrapper stays when the wrapper is ended (measured 2026-12-26: still there 30 s after the
        # shutdown), as with any shutdown of this launch file that does not signal its whole
        # process group. It is stopped and named here.
        deadline = time.monotonic() + LEFTOVER_TIMEOUT_S
        left = _own_processes()
        while left and time.monotonic() < deadline:
            time.sleep(1)
            left = _own_processes()
        if left:
            print('left after the shutdown, stopped by the test:\n  '
                  + '\n  '.join(f'{p} {c}' for p, c in sorted(left.items())), flush=True)
        for sig in (signal.SIGINT, signal.SIGKILL):
            pids = _own_processes()
            for pid in pids:
                try:
                    os.kill(pid, sig)
                except ProcessLookupError:
                    pass
            if pids:
                time.sleep(5)
        still = _own_processes()
        self.assertFalse(still, 'still running after SIGKILL:\n'
                         + '\n'.join(f'{p} {c}' for p, c in sorted(still.items())))
