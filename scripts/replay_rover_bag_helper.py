#!/usr/bin/env python3
"""Helpers of scripts/replay_rover_bag.sh; run in the dev container with the replay's environment.

  replay_rover_bag_helper.py nav2-params SRC DST [NODE:NAME=VALUE ...]
      Copy Nav2's parameter file SRC to DST with the overrides whose NODE is a section of SRC
      (a path of keys above ros__parameters, e.g. local_costmap/local_costmap, blind_zone_hold;
      NAME may be dotted: obstacle_layer.scan.raytrace_max_range). VALUE is read as YAML. Prints
      one line per override: "NAV2 <arg>" (applied to DST) or "OTHER <arg>" (no such section:
      for the replay's launch wrapper).

  replay_rover_bag_helper.py prime BAG
      Stand in for the bag while the stack starts: /clock held at the bag's start time (where
      `ros2 bag play --clock` starts it, so time never goes back), the bag's /tf_static (latched),
      its first odom -> base_link and its first map -> odom (both stamped no later than that
      start; also when RTAB-Map runs, which publishes map -> odom only once it has data) and its
      first /t265/odom_base. Nav2 configures and activates on these (its costmaps wait for the
      transforms of their frames, robot_bringup waits for odometry). Ends on SIGINT, before the
      playback starts.

  replay_rover_bag_helper.py tf-relay IN_TOPIC
      Republish the bag's /tf (played on IN_TOPIC) on /tf without map -> odom: with SLAM in the
      replay, RTAB-Map publishes that edge itself.

  replay_rover_bag_helper.py summary OUT_BAG [NAV2_PARAMS]
      Messages per topic of the output bag, the span in bag time and the rate ("TOPIC" lines).
      Per costmap ("LOOP" lines): its update loop's passes during the playback, counted by
      published_footprint (Nav2 publishes it once per pass), per bag second, the median
      interval, and update_frequency from NAV2_PARAMS. Messages at the first or the last /clock
      time are left out: the clock stood still there (before the playback, after it).
"""

import signal
import sys


def nav2_params(src, dst, overrides):
    import yaml

    with open(src, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    for arg in overrides:
        node, sep, rest = arg.partition(':')
        name, eq, value = rest.partition('=')
        if not sep or not eq or not node or not name:
            sys.exit(f'nav2-params: {arg!r} is not NODE:NAME=VALUE')
        section = data
        for key in node.strip('/').split('/'):
            section = section.get(key) if isinstance(section, dict) else None
        params = section.get('ros__parameters') if isinstance(section, dict) else None
        if not isinstance(params, dict):
            print(f'OTHER {arg}')
            continue
        keys = name.split('.')
        target = params
        for key in keys[:-1]:
            target = target.setdefault(key, {})
            if not isinstance(target, dict):
                sys.exit(f'nav2-params: {arg!r}: {key} is not a group in {node}')
        target[keys[-1]] = yaml.safe_load(value)
        print(f'NAV2 {arg}')
    with open(dst, 'w', encoding='utf-8') as f:
        yaml.safe_dump(data, f, default_flow_style=False, sort_keys=False)


def _open_bag(path):
    import rosbag2_py

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    return reader


def prime(bag):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.serialization import deserialize_message
    import rosbag2_py
    from nav_msgs.msg import Odometry
    from rosgraph_msgs.msg import Clock
    from tf2_msgs.msg import TFMessage

    reader = _open_bag(bag)
    start_ns = reader.get_metadata().starting_time.nanoseconds
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/tf', '/tf_static', '/t265/odom_base']))
    static, odom_tf, map_tf, odom = None, None, None, None
    while reader.has_next() and not (static and odom_tf and odom and map_tf):
        topic, raw, _ = reader.read_next()
        if topic == '/tf_static' and static is None:
            static = deserialize_message(raw, TFMessage)
        elif topic == '/t265/odom_base' and odom is None:
            odom = deserialize_message(raw, Odometry)
        elif topic == '/tf':
            for t in deserialize_message(raw, TFMessage).transforms:
                pair = (t.header.frame_id, t.child_frame_id)
                if pair == ('odom', 'ackermann/base_link') and odom_tf is None:
                    odom_tf = t
                elif pair == ('map', 'odom') and map_tf is None:
                    map_tf = t
    missing = [n for n, v in (('/tf_static', static), ('odom -> ackermann/base_link', odom_tf),
                              ('map -> odom', map_tf), ('/t265/odom_base', odom)) if v is None]
    if missing:
        sys.exit('prime: the bag has no ' + ', '.join(missing))

    def ns(stamp):
        return stamp.sec * 1_000_000_000 + stamp.nanosec

    # Not later than the clock: a transform from the future cannot be looked up.
    base_ns = min(ns(odom_tf.header.stamp), start_ns)

    rclpy.init()
    node = Node('replay_prime', parameter_overrides=[rclpy.parameter.Parameter(
        'use_sim_time', rclpy.Parameter.Type.BOOL, False)])
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
    # Best effort, as the player's /clock (rclcpp ClockQoS): a recorder that subscribes to this one
    # then also takes the player's.
    clock_pub = node.create_publisher(Clock, '/clock', QoSProfile(
        depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    static_pub = node.create_publisher(TFMessage, '/tf_static', latched)
    tf_pub = node.create_publisher(TFMessage, '/tf', 100)
    odom_pub = node.create_publisher(Odometry, '/t265/odom_base', 10)
    static_pub.publish(static)
    clock = Clock()
    clock.clock.sec, clock.clock.nanosec = divmod(start_ns, 1_000_000_000)
    count = [0]

    def tick_clock():
        clock_pub.publish(clock)

    def tick_tf():
        # Each round 1 ms older than the last: tf2 takes it (repeated stamps are refused with a
        # warning), and a lookup of the newest transform still gets the first one.
        t_ns = base_ns - count[0] * 1_000_000
        count[0] += 1
        msg = TFMessage()
        for t in (odom_tf, map_tf):
            t.header.stamp.sec, t.header.stamp.nanosec = divmod(t_ns, 1_000_000_000)
            msg.transforms.append(t)
        tf_pub.publish(msg)
        odom_pub.publish(odom)

    node.create_timer(0.05, tick_clock)
    node.create_timer(0.5, tick_tf)
    print(f'prime: /clock held at {start_ns / 1e9:.3f} (bag start); /tf_static '
          f'({len(static.transforms)} transforms), odom -> ackermann/base_link, map -> odom, '
          '/t265/odom_base', flush=True)
    signal.signal(signal.SIGTERM, lambda *_: rclpy.shutdown())
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    print('prime: stopped', flush=True)


def tf_relay(in_topic):
    import rclpy
    from rclpy.node import Node
    from tf2_msgs.msg import TFMessage

    rclpy.init()
    node = Node('replay_tf_relay', parameter_overrides=[rclpy.parameter.Parameter(
        'use_sim_time', rclpy.Parameter.Type.BOOL, True)])
    pub = node.create_publisher(TFMessage, '/tf', 100)
    dropped = [0]

    def on_tf(msg):
        keep = [t for t in msg.transforms
                if (t.header.frame_id, t.child_frame_id) != ('map', 'odom')]
        dropped[0] += len(msg.transforms) - len(keep)
        if keep:
            msg.transforms = keep
            pub.publish(msg)

    node.create_subscription(TFMessage, in_topic, on_tf, 100)
    print(f'tf-relay: {in_topic} -> /tf without map -> odom', flush=True)
    signal.signal(signal.SIGTERM, lambda *_: rclpy.shutdown())
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    print(f'tf-relay: stopped, {dropped[0]} map -> odom transforms of the bag dropped', flush=True)


def summary(path, nav2_params_file=None):
    import collections

    reader = _open_bag(path)
    first, last, count = {}, {}, collections.Counter()
    footprints = collections.defaultdict(list)
    while reader.has_next():
        topic, _, t = reader.read_next()
        count[topic] += 1
        first.setdefault(topic, t)
        last[topic] = t
        if topic.endswith('/published_footprint'):
            footprints[topic.split('/')[1]].append(t)
    for topic in sorted(count):
        span = (last[topic] - first[topic]) / 1e9
        rate = (count[topic] - 1) / span if span > 0 else 0.0
        print(f'TOPIC {topic} {count[topic]} {span:.2f} {rate:.2f}')
    params = {}
    if nav2_params_file:
        import yaml
        with open(nav2_params_file, encoding='utf-8') as f:
            params = yaml.safe_load(f) or {}
    if '/clock' not in first:
        return
    a, b = first['/clock'], last['/clock']
    for costmap, times in sorted(footprints.items()):
        inside = sorted(t for t in times if a < t < b)
        freq = (((params.get(costmap) or {}).get(costmap) or {}).get('ros__parameters') or {}).get(
            'update_frequency', 'unknown')
        if len(inside) < 2:
            print(f'LOOP {costmap} {len(inside)} 0 0 0 {freq}')
            continue
        gaps = sorted(y - x for x, y in zip(inside, inside[1:]))
        span = (inside[-1] - inside[0]) / 1e9
        print(f'LOOP {costmap} {len(inside)} {span:.2f} {(len(inside) - 1) / span:.2f} '
              f'{gaps[len(gaps) // 2] / 1e9:.3f} {freq}')


def main(argv):
    if len(argv) < 2 or argv[1] in ('-h', '--help'):
        print(__doc__)
        return 0
    cmd, args = argv[1], argv[2:]
    if cmd == 'nav2-params' and len(args) >= 2:
        nav2_params(args[0], args[1], args[2:])
    elif cmd == 'prime' and len(args) == 1:
        prime(args[0])
    elif cmd == 'tf-relay' and len(args) == 1:
        tf_relay(args[0])
    elif cmd == 'summary' and len(args) in (1, 2):
        summary(args[0], args[1] if len(args) == 2 else None)
    else:
        print(__doc__, file=sys.stderr)
        return 2
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
