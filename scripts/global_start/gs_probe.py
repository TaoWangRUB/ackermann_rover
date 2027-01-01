#!/usr/bin/env python3
"""The cold start probes of openspec change add-global-course-start (tasks 1.4, 2.3 to 2.6): RTAB-Map
started fresh for every trial, in localization mode, in a copy of a kept database, with the rover
standing at a given pose. Runs INSIDE the dev container; from the host: scripts/global_start/run.py.

  gs_probe.py cold   --db KEPT.db --alignment A.json --out DIR [--set cold | --poses a,b] [--trials 5]
  gs_probe.py before --db KEPT.db --alignment A.json --out DIR
  gs_probe.py moving --db KEPT.db --alignment A.json --out DIR --poses a,b [--trials 3]
  gs_probe.py second --db KEPT.db --out DIR      (in a running session's environment, until SIGTERM)

The simulator: robot_bringup headless with the hall without marker plates, the session's RTAB-Map
arguments, without PX4 and Nav2, as src/course_map/scripts/course_sim_check.py runs it (its Sim, Frames
and Gazebo calls are used), on a ROS domain (77) and a Gazebo partition of its own. Nothing is armed
and nothing drives: the rover is put at a pose with Gazebo's set_pose, and its odometry follows.

RTAB-Map: the launch starts it once in localization mode; its command line and parameter files are read
from the process and that process is stopped. Each trial starts the same program with the same
parameters again, only the database is the trial's own copy (RTAB-Map writes its last position into the
file). So a trial differs from a session's RTAB-Map in nothing but the file and what a run says
(--param and the conditions of `before`). Every process here has the sessions' Fast DDS profile
(config/fastdds_sim_session.xml, without which a third of the camera images are lost);
rtabmap_command.json says which one RTAB-Map had.

A trial: the rover to the pose, 2 sim s to settle, the truth from Gazebo, a fresh copy of the
database, RTAB-Map started; from its first /info on every /info is recorded until --after-match sim s
after the first match (more matches of the same place show how well they agree: the gate's N), or until
60 sim s without one. DIR gets records.jsonl (one trial per line: gs_eval.py says what is in it),
result.json, table.md, the launch and RTAB-Map logs, and for every first match an image pair
matches/<pose>_<trial>.png (left what the camera saw, right the image of the matched node).

moving: the rover starts at the pose and is moved along its lane (poses.yaml move) at 0.30 m/s, the
rover profile's speed, in steps of 0.05 sim s for up to 2 m, then stands. It is moved by Gazebo, not
driven by its wheels.

before: what RTAB-Map sends before it matched anything, 15 sim s each at the start place, each in a
simulator of its own with the launch's own RTAB-Map. Matches are kept from being accepted
(BLOCK_MATCHES): with the database as mapped, with one whose last session ended elsewhere, and the same
with RGBD/StartAtOrigin true; last the second again with matches allowed. Also whether course -> map is
there while the course position comes from the start place.

second: for the load measurement (2.7), a second RTAB-Map beside a session's own one: the same command and
parameters, localization in a copy of --db, its topics under /gs_second, no transform published. It
runs until SIGTERM.
"""

import argparse
import contextlib
import json
import math
import os
import shutil
import signal
import sqlite3
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import gs_eval as ev  # noqa: E402

SETTLE_S = 2.0              # sim s after set_pose, as course_sim_check gives a frame at least 1 s
FIRST_INFO_WALL_S = 120.0   # wall s for RTAB-Map to load the database and answer; it must not hang a run
STALL_WALL_S = 60.0         # wall s without a new /clock: the simulator hangs
STOP_WALL_S = 30.0          # wall s for RTAB-Map to save and end after SIGINT, as course_sim_check's Sim
STEP_S = 0.05               # sim s between two poses while moving, as the scenario runner's move_entity
MOVE_MPS = 0.30             # rover profile (FollowLane min_speed_mps, tasks.md 2.1)
MOVE_M = 2.0                # tasks.md 2.6
STAND_AFTER_MOVE_S = 10.0   # sim s: ten updates at the session's 1 Hz after the way ends
BEFORE_S = 15.0             # sim s per condition of `before`: 15 updates at the session's 1 Hz
# No match can be accepted: more inliers than Vis/MaxFeatures can give, and no proximity search.
BLOCK_MATCHES = {'Vis/MinInliers': '100000', 'RGBD/ProximityBySpace': 'false'}
STATS = {'inliers': 'Loop/Visual_inliers/', 'ram_mb': 'Memory/RAM_usage/MB', 'total_ms': 'Timing/Total/ms'}


# start_sim_session.sh gives a session's processes this file under both names.
FASTDDS_PROFILE = os.path.join(os.path.dirname(os.path.dirname(HERE)), 'config', 'fastdds_sim_session.xml')
PROFILE_KEYS = ('FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE')


def use_session_profile():
    """The sessions' Fast DDS profile for this process and its children. Fast DDS says no error for a file it
    cannot read and goes on with its defaults, so that is checked here, as start_sim_session.sh does."""
    if not os.path.isfile(FASTDDS_PROFILE) or not os.path.getsize(FASTDDS_PROFILE):
        raise RuntimeError(f'{FASTDDS_PROFILE} is missing or empty: without it camera images are lost')
    os.environ.update({k: FASTDDS_PROFILE for k in PROFILE_KEYS})


def profiles_of(pid):
    """The Fast DDS profile variables a process was started with."""
    with open(f'/proc/{pid}/environ', 'rb') as f:
        env = dict(e.partition('=')[::2] for e in f.read().decode(errors='replace').split('\0'))
    return {k: env.get(k) for k in PROFILE_KEYS}


def log(text):
    print(f'[{time.strftime("%H:%M:%S")}] {text}', flush=True)


# -- RTAB-Map's program -----------------------------------------------------------------------------

def read_command(pid):
    with open(f'/proc/{pid}/cmdline', 'rb') as f:
        return [a.decode() for a in f.read().split(b'\0')[:-1]]


def split_command(argv):
    """(arguments without the parameters, the parameters): the --params-file files merged in the
    order given, the last value wins, as ROS does it. Only entries for every node (/**) are taken: that
    is what the launch file writes for a node without a name; another entry is an error here."""
    import yaml
    rest, params, i = [], {}, 0
    while i < len(argv):
        if argv[i] == '--params-file':
            with open(argv[i + 1], encoding='utf-8') as f:
                doc = yaml.safe_load(f) or {}
            for node, body in doc.items():
                if node not in ('/**', 'rtabmap', '/rtabmap'):
                    raise RuntimeError(f'{argv[i + 1]}: parameters for {node}, expected /**')
                params.update((body or {}).get('ros__parameters') or {})
            i += 2
        elif argv[i] in ('-p', '--param'):
            raise RuntimeError(f'RTAB-Map was given {argv[i + 1]} on its command line: not handled here')
        else:
            rest.append(argv[i])
            i += 1
    return rest, params


class Rtabmap:
    """One RTAB-Map process with a database of its own. extra: parameters over the session's;
    remaps: more -r arguments (a second instance beside a session's)."""

    def __init__(self, command, params, db, work_dir, log_path, extra=None, remaps=()):
        import yaml
        self.params = {**params, **(extra or {}), 'database_path': db}
        self.db = db
        params_file = os.path.join(work_dir, 'rtabmap_params.yaml')
        with open(params_file, 'w', encoding='utf-8') as f:
            yaml.safe_dump({'/**': {'ros__parameters': self.params}}, f)
        argv = list(command)
        if '--ros-args' not in argv:
            argv.append('--ros-args')
        argv += ['--params-file', params_file]
        for r in remaps:
            argv += ['-r', r]
        self.log = open(log_path, 'a', encoding='utf-8')
        self.log.write(f'\n==== {" ".join(argv)}\n')
        self.log.flush()
        self.started = time.time()
        self.proc = subprocess.Popen(argv, stdout=self.log, stderr=subprocess.STDOUT, start_new_session=True)

    def ended(self):
        return self.proc.poll() is not None

    def stop(self):
        """SIGINT, so that it saves its last position; what does not end is killed. Only this process."""
        if not self.ended():
            self.proc.send_signal(signal.SIGINT)
            try:
                self.proc.wait(timeout=STOP_WALL_S)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()
        self.log.close()


# -- what is recorded --------------------------------------------------------------------------------

def make_recorder(image_topic):
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from rtabmap_msgs.msg import Info
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage
    import tf2_ros

    def yaw_of(q):
        return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    class Recorder(Node):
        def __init__(self):
            super().__init__('global_start_probe', parameter_overrides=[
                Parameter('use_sim_time', Parameter.Type.BOOL, True)])
            self.buf = tf2_ros.Buffer()
            self.listener = tf2_ros.TransformListener(self.buf, self)
            self.sim_t, self.clock_wall = None, time.time()
            self.status = ''
            self.image, self.want_image = None, False
            self.reset()
            self.create_subscription(Clock, '/clock', self._on_clock, qos_profile_sensor_data)
            self.create_subscription(Info, '/info', self._on_info, 10)
            self.create_subscription(TFMessage, '/tf', self._on_tf, 100)
            self.create_subscription(Image, image_topic, self._on_image, qos_profile_sensor_data)
            self.create_subscription(String, '/course_localizer/status', self._on_status, QoSProfile(
                depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))

        def reset(self):
            self.infos, self.map_odom = [], []

        def _on_clock(self, m):
            t = m.clock.sec + m.clock.nanosec * 1e-9
            if t != self.sim_t:
                self.sim_t, self.clock_wall = t, time.time()

        def _on_status(self, m):
            self.status = m.data

        def _on_info(self, m):
            s = dict(zip(m.stats_keys, m.stats_values))

            def pose(name):
                keys = [f'Loop/{name}_x/m', f'Loop/{name}_y/m', f'Loop/{name}_yaw/deg']
                return [s[keys[0]], s[keys[1]], math.radians(s[keys[2]])] if all(k in s for k in keys) else None
            u = {'stamp': m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, 'wall': time.time(), 'ref': m.ref_id,
                 'loop': max(0, m.loop_closure_id), 'prox': max(0, m.proximity_detection_id), 'landmark': m.landmark_id,
                 'base': pose('MapToBase'), 'odom_map': pose('MapToOdom')}
            u.update({k: s.get(v) for k, v in STATS.items()})
            self.infos.append(u)

        def _on_tf(self, m):
            for t in m.transforms:
                if t.header.frame_id == 'map' and t.child_frame_id == 'odom':
                    p = t.transform.translation
                    self.map_odom.append([self.sim_t, p.x, p.y, yaw_of(t.transform.rotation)])

        def _on_image(self, m):
            if self.want_image:
                self.image, self.want_image = m, False

        def lookup(self, parent, child):
            try:
                t = self.buf.lookup_transform(parent, child, rclpy.time.Time()).transform
            except Exception:  # noqa: BLE001  tf2 raises several kinds: no such transform
                return None
            return [t.translation.x, t.translation.y, yaw_of(t.rotation)]

        def spin_until(self, done, wall_s=None):
            """Spin until done(); False after wall_s. Raises when the simulator's clock stands still."""
            end = time.time() + wall_s if wall_s else math.inf
            while not done():
                rclpy.spin_once(self, timeout_sec=0.05)
                if time.time() > end:
                    return False
                if time.time() - self.clock_wall > STALL_WALL_S:
                    raise RuntimeError(f'/clock has not moved for {STALL_WALL_S:.0f} s')
            return True

        def spin_sim(self, seconds):
            self.spin_until(lambda: self.sim_t is not None, 60.0)
            end = self.sim_t + seconds
            self.spin_until(lambda: self.sim_t >= end)

        def grab(self):
            self.want_image, self.image = True, None
            return self.image if self.spin_until(lambda: self.image is not None, 10.0) else None

    return Recorder()


def node_image(db, node):
    """The colour image RTAB-Map stored with a node, as an OpenCV image, or None."""
    import cv2
    import numpy as np
    c = sqlite3.connect(f'file:{db}?mode=ro', uri=True)
    try:
        row = c.execute('SELECT image FROM Data WHERE id = ?', (node,)).fetchone()
    finally:
        c.close()
    return cv2.imdecode(np.frombuffer(row[0], np.uint8), cv2.IMREAD_COLOR) if row and row[0] else None


def save_pair(path, msg, stored, text):
    """What the camera saw (left) beside the matched node's image (right)."""
    import cv2
    import numpy as np
    if msg is None:
        return
    a = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(
        msg.height, msg.width, 3)
    a = a[..., ::-1].copy() if msg.encoding.startswith('rgb') else a.copy()
    b = stored if stored is not None else np.zeros_like(a)
    if b.shape != a.shape:
        b = cv2.resize(b, (a.shape[1], a.shape[0]))
    both = np.hstack([a, b])
    cv2.putText(both, text, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 4)
    cv2.putText(both, text, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    cv2.imwrite(path, both)


# -- the simulator ------------------------------------------------------------------------------------

class GazeboHall:
    """The hall in Gazebo without PX4 and Nav2 (course_sim_check's Sim)."""

    image_topic = '/d435i/image'

    def __init__(self, out, course, drift):
        from ament_index_python.packages import get_package_prefix, get_package_share_directory
        lib = os.path.join(get_package_prefix('course_map'), 'lib', 'course_map')
        sys.path.insert(0, lib)
        import course_sim_check as csc       # sets this process's ROS domain and Gazebo partition
        # ... and takes every Fast DDS profile out of the environment, to be rid of the container's own, which
        # is the rover's. The sessions' profile names no peer and no interface: put in after the import, before
        # the first ROS node of this process.
        use_session_profile()
        from course_map.course import load_course
        self.csc = csc
        path = os.path.join(get_package_share_directory('course_map'), 'config', 'courses', course + '.yaml')
        self.frames = csc.Frames(load_course(path))
        world = os.path.join(get_package_share_directory('description_robot'), 'worlds', 'warehouse.sdf')
        self.out = out
        # start_sim_session.sh's stage 2 arguments for RTAB-Map and the course (a later argument
        # wins over course_sim_check's own, e.g. localization).
        args = [f'course:={path}', 'lane_markings:=true', 'course_markers:=false', 'course_marker_plates:=false',
                'use_gazebo:=true', 'use_sim_time:=true', 'enable_px4_sitl:=false', 'localization:=true',
                'rtabmap_vis_estimation_type:=1', 'rtabmap_vis_max_depth:=4.0', 'rtabmap_vis_min_inliers:=10',
                'rtabmap_kp_detector_strategy:=6', 'reversible_drive:=true']
        if drift:
            args.append(f'sim_odom_drift:={drift}')
        self.world, self.args, self.sim = world, args, None
        self.pose_node = None

    def start(self, db, params):
        busy = self.csc.domain_is_free()
        if busy:
            raise RuntimeError(f'ROS domain {os.environ["ROS_DOMAIN_ID"]} is in use: {busy}')
        shutil.copyfile(db, os.path.join(self.out, 'hall.db'))   # Sim gives the launch this file
        self.csc.RTABMAP_OVERRIDES.clear()
        self.csc.RTABMAP_OVERRIDES.update(params)                # and writes these behind its name
        self.sim = self.csc.Sim(self.out, 'hall', self.world, self.args)
        self.sim.__enter__()

    def rtabmap_pid(self):
        return self.sim.pid_of('/rtabmap')

    def place(self, pose):
        self.csc.set_course_pose(self.frames, *pose)

    def move(self, pose):
        """One step while moving, from this process: a program per step would be too slow. Returns where
        the rover is then."""
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.pose_pb2 import Pose
        from gz.transport13 import Node
        if self.pose_node is None:
            self.pose_node = Node()
        x, y, yaw = self.frames.to_world(*pose)
        req = Pose()
        req.name = 'ackermann'
        req.position.x, req.position.y, req.position.z = x, y, self.csc.GZ_Z
        req.orientation.z, req.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        ok, rep = self.pose_node.request('/world/warehouse/set_pose', req, Pose, Boolean, 5000)
        if not ok or not rep.data:
            raise RuntimeError('Gazebo did not take a set_pose')
        return pose

    def truth(self):
        x, y, _, roll, pitch, yaw = self.csc.gz_true_pose6()
        return self.frames.to_course(x, y, yaw), max(abs(math.degrees(roll)), abs(math.degrees(pitch)))

    def stop(self):
        if self.sim is not None and self.sim.proc is not None:
            self.sim.__exit__(None, None, None)
            hall_db = os.path.join(self.out, 'hall.db')
            if os.path.exists(hall_db):
                os.remove(hall_db)            # this run's own copy


# -- trials ----------------------------------------------------------------------------------------

def still_runs(pid):
    """A process that is there and no zombie; it may end while it is looked at."""
    try:
        with open(f'/proc/{pid}/stat', encoding='utf-8') as f:
            return f.read().rsplit(')', 1)[1].split()[0] != 'Z'
    except OSError:
        return False


class Probe:
    def __init__(self, hall, rec, db, out, window_s, after_match_s):
        self.hall, self.rec, self.db, self.out = hall, rec, db, out
        self.window_s, self.after_match_s = window_s, after_match_s
        self.command = self.params = None
        self.records = open(os.path.join(out, 'records.jsonl'), 'a', encoding='utf-8')
        self.trial_dir = os.path.join(out, 'trial')
        os.makedirs(self.trial_dir, exist_ok=True)

    def take_over(self):
        """RTAB-Map's command from the running launch; then that process is stopped."""
        if not self.rec.spin_until(lambda: self.rec.infos, 300.0):
            raise RuntimeError("the launch's RTAB-Map sent no /info within 300 s")
        pid = self.hall.rtabmap_pid()
        if pid is None:
            raise RuntimeError("the launch's RTAB-Map process was not found")
        self.command, self.params = split_command(read_command(pid))
        profiles = profiles_of(pid)
        if str(self.params.get('Mem/IncrementalMemory')).lower() != 'false':
            raise RuntimeError('the launch did not start RTAB-Map in localization mode')
        os.kill(pid, signal.SIGINT)
        end = time.time() + STOP_WALL_S
        while still_runs(pid):
            if time.time() > end:        # its /info could not be told from a trial's own
                raise RuntimeError(f"the launch's RTAB-Map (pid {pid}) still runs {STOP_WALL_S:.0f} s after SIGINT")
            self.rec.spin_until(lambda: False, 0.2)
        with open(os.path.join(self.out, 'rtabmap_command.json'), 'w', encoding='utf-8') as f:
            json.dump({'command': self.command, 'params': self.params, 'fast_dds_profiles': profiles}, f, indent=2)

    def trial(self, name, number, pose, db=None, extra=None, window_s=None, keep_db=None, path=None):
        """One trial; returns its record, also written to records.jsonl. When the simulator fails in it, what
        RTAB-Map had sent is written all the same, as a trial with an error: a false place stays one."""
        r = {'pose': name, 'trial': number, 'window_s': window_s or self.window_s, 'updates': [], 'startup_s': None}
        try:
            self._trial(r, name, number, pose, db, extra, keep_db, path)
        except (RuntimeError, OSError) as e:
            if r['startup_s'] is not None:           # RTAB-Map answered in this trial
                r['updates'] = r['updates'] or updates_of(self.rec, self.rec.infos[0]['stamp'])
                r.update(error=f'{type(e).__name__}: {e}', truth_end=r['truth'], tilt_deg=r.get('tilt_deg', 0.0))
                self.write(r)
            raise
        self.write(r)
        return r

    def write(self, r):
        self.records.write(json.dumps(r) + '\n')
        self.records.flush()

    def _trial(self, r, name, number, pose, db, extra, keep_db, path):
        import rclpy
        rec, window = self.rec, r['window_s']
        self.hall.place(pose)
        rec.spin_sim(SETTLE_S)
        r['truth'], tilt = self.hall.truth()
        r['odom_base'] = rec.lookup('odom', 'ackermann/base_link')
        copy = os.path.join(self.trial_dir, 'rtabmap.db')
        for suffix in ('', '-journal', '-wal', '-shm'):
            if os.path.exists(copy + suffix):
                os.remove(copy + suffix)
        shutil.copyfile(db or self.db, copy)
        # Nothing of the trial before may count: what is still under way is taken in and thrown away.
        for _ in range(20):
            rclpy.spin_once(rec, timeout_sec=0.0)
        rec.reset()
        rtabmap = Rtabmap(self.command, self.params, copy, self.trial_dir, os.path.join(self.out, 'rtabmap.log'), extra)
        image = None
        moved = [] if path else None
        if path:
            r['truth_at'] = moved
        try:
            if not rec.spin_until(lambda: rec.infos or rtabmap.ended(), FIRST_INFO_WALL_S) or rtabmap.ended():
                r['error'] = 'RTAB-Map ended at its start' if rtabmap.ended() else 'RTAB-Map sent no /info'
            else:
                r['startup_s'] = rec.infos[0]['wall'] - rtabmap.started
                t0 = rec.infos[0]['stamp']
                if path:
                    moved.append([max(0.0, rec.sim_t - t0), *pose])
                    next_t, steps = rec.sim_t, iter(path)

                def match():
                    return next((u for u in rec.infos if u['loop'] or u['prox']), None)

                m = None
                while not rtabmap.ended():
                    rclpy.spin_once(rec, timeout_sec=0.01 if path else 0.05)
                    if m is None and match() is not None:
                        m = match()
                        image = rec.grab()
                        r['status_at_match'] = rec.status
                    if m is not None and rec.sim_t - m['stamp'] >= self.after_match_s:
                        break
                    if m is None and rec.sim_t - t0 >= window + 2.0:     # an update of the last second still counts
                        break
                    if path and steps is not None and m is None and rec.sim_t >= next_t:
                        step = next(steps, None)
                        if step is None:
                            steps = None
                        else:
                            moved.append([rec.sim_t - t0, *self.hall.move(step)])
                            next_t = max(next_t + STEP_S, rec.sim_t)
                    if time.time() - rec.clock_wall > STALL_WALL_S:
                        raise RuntimeError('the simulator stands still')
                if rtabmap.ended():
                    r['error'] = f'RTAB-Map ended by itself (exit {rtabmap.proc.returncode})'
                r['updates'] = updates_of(rec, t0)
        finally:
            rtabmap.stop()
        r['truth_end'], tilt_end = self.hall.truth()
        r['tilt_deg'] = max(tilt, tilt_end)
        first = next((u for u in r['updates'] if u['loop'] or u['prox']), None)
        if first:
            node = first['loop'] or first['prox']
            save_pair(os.path.join(self.out, 'matches', f'{name}_{number}.png'), image, node_image(copy, node),
                      f'{name} trial {number}: node {node}, {first["inliers"]} inliers, {first["t"]:.1f} s')
        if keep_db:
            shutil.copyfile(copy, keep_db)


def updates_of(rec, t0):
    return [{**{k: v for k, v in u.items() if k not in ('stamp', 'wall')}, 't': u['stamp'] - t0} for u in rec.infos]


def say(trial):
    false = f', {len(trial["false_places"])} FALSE PLACES' if trial['false_places'] else ''
    if not trial['valid']:
        return f'{trial["pose"]} trial {trial["trial"]}: NOT COUNTED: {trial["why_invalid"]}{false}'
    if not trial['matched_anywhere']:
        return f'{trial["pose"]} trial {trial["trial"]}: no match in the window{false}'
    f = trial['first']
    return (f'{trial["pose"]} trial {trial["trial"]}: node {f["node"]} after {f["t"]:.1f} s, {f["inliers"]} inliers, '
            f'along {f["along_m"]:+.3f} m, across {f["across_m"]:+.3f} m, yaw {f["yaw_deg"]:+.1f} deg{false}')


def finish(out, records, align, wanted, extra=None):
    """result.json, table.md and the verdict line."""
    res = ev.evaluate_trials(records, ev.transform_of(align))
    verdict, why = ev.verdict_false_places(res, wanted, (extra or {}).get('set'))
    res.update(verdict=verdict, why=why, **(extra or {}))
    with open(os.path.join(out, 'result.json'), 'w', encoding='utf-8') as f:
        json.dump(res, f, indent=1)
    with open(os.path.join(out, 'table.md'), 'w', encoding='utf-8') as f:
        f.write(ev.table(res) + '\n')
    print(ev.table(res))
    print(f'found within the window, inside {ev.PLACE_M} m and {ev.PLACE_DEG:.0f} deg: {res["found"]} of {res["valid"]} trials; '
          f'a first match at whatever place: {res["matched_anywhere"]} ({res["invalid"]} trials not counted)')
    print(f'VERDICT false places: {verdict}: {why}', flush=True)
    return {'PASS': 0, 'FAIL': 1}.get(verdict, 3)


def run_cold(probe, a, align, cfg, lay):
    import gs_hall
    names = a.poses.split(',') if a.poses else cfg['sets'][a.set]
    unknown = [n for n in names if n not in cfg['poses']]
    if unknown:
        raise SystemExit(f'unknown poses {unknown} (poses: {", ".join(cfg["poses"])})')
    moving = a.command == 'moving'
    records = []
    wanted, what = a.wanted or a.trials * len(names), {'set': None if a.poses else a.set, 'moving': moving}
    try:
        # Round by round over the poses, so that a run that is cut short has every pose.
        for number in range(1, a.trials + 1):
            for name in names:
                spec = cfg['poses'][name]
                pose = gs_hall.shifted(gs_hall.pose_of(lay, spec), name, 1 if moving else number,
                                       'park' in str(spec.get('place')))
                path = gs_hall.path_of(lay, spec, MOVE_M, MOVE_MPS * STEP_S) if moving else None
                window = len(path) * STEP_S + STAND_AFTER_MOVE_S if moving else None
                records.append(probe.trial(name, number, pose, path=path, window_s=window))
                log(say(ev.evaluate_trial(records[-1], ev.transform_of(align))))
    except (RuntimeError, OSError) as e:
        # The run ends as NOT RUN (main), but what its trials saw is judged: a false place is a FAIL.
        seen = ev.read_records(os.path.join(probe.out, 'records.jsonl'))
        if seen:
            finish(probe.out, seen, align, wanted, {**what, 'ended_early': f'{type(e).__name__}: {e}'})
        raise
    return finish(probe.out, records, align, wanted, what)


def observe(hall, rec, name, window_s):
    """RTAB-Map as the launch started it, from its first /info on, the rover standing at the start."""
    r = {'pose': name, 'trial': 1, 'window_s': window_s, 'updates': [], 'startup_s': None}
    if not rec.spin_until(lambda: rec.infos, 300.0):
        raise RuntimeError(f"{name}: the launch's RTAB-Map sent no /info within 300 s")
    t0 = rec.infos[0]['stamp']
    rec.spin_until(lambda: rec.sim_t - t0 >= window_s)
    r['updates'] = updates_of(rec, t0)
    r['tf_map_odom'] = [[(x[0] or t0) - t0, *x[1:]] for x in rec.map_odom]
    r['odom_base'] = rec.lookup('odom', 'ackermann/base_link')
    r['course_map'], r['status'] = rec.lookup('course', 'map'), rec.status
    r['truth'], r['tilt_deg'] = hall.truth()
    r['truth_end'] = r['truth']
    return r


def run_before(a, align, cfg, lay, hall_class):
    """Each condition in a simulator of its own: transforms of an RTAB-Map that ran before stay in the
    other nodes' buffers and would answer the question about course -> map."""
    import gs_hall
    T = ev.transform_of(align)
    other_db = os.path.join(a.out, 'ended_elsewhere.db')
    records = open(os.path.join(a.out, 'records.jsonl'), 'w', encoding='utf-8')
    rows = []

    def condition(name, db, params, window_s, then=None):
        out = os.path.join(a.out, name)
        os.makedirs(out, exist_ok=True)
        with session(hall_class(out, cfg['course'], a.sim_odom_drift), db, params) as (hall, rec):
            log(f'{name}: waiting for the simulator and its RTAB-Map ...')
            r = observe(hall, rec, name, window_s)
            records.write(json.dumps(r) + '\n')
            records.flush()
            b = {'condition': name, **ev.before_match(r, T), 'course_to_map': r['course_map'] is not None,
                 'course_position': r['status']}
            rows.append(b)
            log(f'{name}: {json.dumps(b)}')
            if then:
                then(hall, rec, out)

    def end_elsewhere(hall, rec, out):
        # A session that ends elsewhere: matched there, then stopped, so that it saves that position.
        probe = Probe(hall, rec, a.db, out, a.window, a.after_match)
        probe.take_over()
        probe.params = {k: v for k, v in probe.params.items() if k not in BLOCK_MATCHES}
        probe.params.update({'Vis/MinInliers': '10', 'RGBD/ProximityBySpace': 'true'})   # the session's (rtabmap_slam.launch.py)
        far = probe.trial(a.elsewhere, 1, gs_hall.pose_of(lay, cfg['poses'][a.elsewhere]), keep_db=other_db)
        if not ev.evaluate_trial(far, T)['found']:
            raise RuntimeError(f'RTAB-Map did not match at {a.elsewhere}, so no session ended elsewhere (give '
                               'another --elsewhere: a pose the cold run found)')
    try:
        condition('as_mapped', a.db, BLOCK_MATCHES, BEFORE_S, then=end_elsewhere)
        condition('ended_elsewhere', other_db, BLOCK_MATCHES, BEFORE_S)
        condition('ended_elsewhere_start_at_origin', other_db, {**BLOCK_MATCHES, 'RGBD/StartAtOrigin': 'true'}, BEFORE_S)
        condition('ended_elsewhere_matches_allowed', other_db, {}, BEFORE_S)
    finally:
        records.close()
        if os.path.exists(other_db):
            os.remove(other_db)               # this run's own copy
    with open(os.path.join(a.out, 'result.json'), 'w', encoding='utf-8') as f:
        json.dump({'conditions': rows}, f, indent=1)
    for b in rows:
        where = (f'map -> odom sent, puts the rover {b["error_along_m"]:+.2f} m along, {b["error_across_m"]:+.2f} m across, '
                 f'{b["error_yaw_deg"]:+.0f} deg from where it is' if b['map_to_odom_sent'] else 'no map -> odom')
        print(f'  {b["condition"]}: {"before a match" if b["matched"] else "no match"}: {where}; course -> map '
              f'{"there" if b["course_to_map"] else "not there"} at the end; {b["course_position"].split(";detail")[0]}')
    bad = [b['condition'] for i, b in enumerate(rows)
           if b['unexplained'] or not b['updates_before_match'] or (b['matched'] and i < 3)]
    if bad:
        print(f'VERDICT before the first match: INCONCLUSIVE: {", ".join(bad)}: a match came, a correction without a '
              'match, or no update', flush=True)
        return 3
    print('VERDICT before the first match: MEASURED (a question, not a limit: the lines above answer it)', flush=True)
    return 0


def run_second(a):
    """A second RTAB-Map beside the one of the session this process has the environment of."""
    marker = f'SIM_SESSION={os.environ.get("SIM_SESSION", "")}'.encode()
    found = []
    for pid in filter(str.isdigit, os.listdir('/proc')):
        try:
            with open(f'/proc/{pid}/environ', 'rb') as f:
                if marker in f.read().split(b'\0') and read_command(pid)[0].endswith('/rtabmap'):
                    found.append(pid)
        except (OSError, IndexError):
            continue
    if not os.environ.get('SIM_SESSION') or len(found) != 1:
        print(f'VERDICT: NOT RUN: {len(found)} RTAB-Map processes in session {os.environ.get("SIM_SESSION")}, expected 1', flush=True)
        return 3
    command, params = split_command(read_command(found[0]))
    copy = os.path.join(a.out, 'second.db')
    shutil.copyfile(a.db, copy)
    second = Rtabmap(command, params, copy, a.out, os.path.join(a.out, 'second.log'),
                     {'Mem/IncrementalMemory': 'False', 'Mem/InitWMWithAllNodes': 'True', 'publish_tf': False},
                     ['__ns:=/gs_second', 'rgbd_image:=/rgbd_image'])
    log(f'second RTAB-Map started (pid {second.proc.pid})')
    try:
        while not second.ended():
            time.sleep(0.5)
        print(f'VERDICT: NOT RUN: the second RTAB-Map ended by itself (exit {second.proc.returncode})', flush=True)
        return 3
    except KeyboardInterrupt:
        return 0
    finally:
        second.stop()
        os.remove(copy)


def arguments(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('command', choices=['cold', 'before', 'moving', 'second'])
    ap.add_argument('--db', required=True)
    ap.add_argument('--alignment', default='')
    ap.add_argument('--out', required=True)
    ap.add_argument('--set', default='cold')
    ap.add_argument('--poses', default='')
    ap.add_argument('--trials', type=int, default=0, help='per pose; default 5, moving 3')
    ap.add_argument('--wanted', type=int, default=0, help='valid trials a PASS needs; default all of the run')
    ap.add_argument('--window', type=float, default=ev.WINDOW_S)
    ap.add_argument('--after-match', type=float, default=5.0, help='sim s: five updates at the session\'s 1 Hz')
    ap.add_argument('--elsewhere', default='top_forward')
    ap.add_argument('--sim-odom-drift', default='')
    ap.add_argument('--domain', default='77')
    a = ap.parse_args(argv)
    a.trials = a.trials or (3 if a.command == 'moving' else 5)
    if a.command != 'second' and not a.alignment:
        ap.error('--alignment is needed')
    if a.command == 'moving' and not a.poses:
        ap.error('moving needs --poses')
    if a.domain == '0':
        ap.error('domain 0 is the real rover\'s')
    return a


@contextlib.contextmanager
def session(hall, db, params=None):
    """The simulator with RTAB-Map on a copy of db (params: over the session's own), and a recorder."""
    import rclpy
    rec = None
    try:
        hall.start(db, params or {})
        rclpy.init()
        rec = make_recorder(hall.image_topic)
        yield hall, rec
    finally:
        if rec is not None:
            rec.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        hall.stop()


def main(argv=None, hall_class=GazeboHall):
    a = arguments(argv)
    os.makedirs(a.out, exist_ok=True)

    # Ctrl-C and a stop from the host end the run through the clean-up.
    def stop(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, stop)
    if a.command == 'second':
        return run_second(a)
    import gs_hall
    cfg = gs_hall.load(os.path.join(HERE, 'poses.yaml'))
    lay = gs_hall.layout(cfg['course'])
    with open(a.alignment, encoding='utf-8') as f:
        align = json.load(f)
    try:
        if a.command == 'before':
            return run_before(a, align, cfg, lay, hall_class)
        with session(hall_class(a.out, cfg['course'], a.sim_odom_drift), a.db) as (hall, rec):
            probe = Probe(hall, rec, a.db, a.out, a.window, a.after_match)
            log('waiting for the simulator and its RTAB-Map ...')
            probe.take_over()
            return run_cold(probe, a, align, cfg, lay)
    except (RuntimeError, OSError) as e:
        print(f'VERDICT: NOT RUN: {type(e).__name__}: {e} (logs in {a.out})', flush=True)
        return 3
    finally:
        shutil.rmtree(os.path.join(a.out, 'trial'), ignore_errors=True)


if __name__ == '__main__':
    sys.exit(main())
