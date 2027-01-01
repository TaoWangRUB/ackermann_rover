## Why

`src/rtabmap_bringup/launch/rtabmap_slam.launch.py` defines six nodes and adds none of them to the
launch description: their `ld.add_action` lines are commented out (lines 744 and 747-751). The six
are `odom_relay_node` (552), `imu_transform_node` (406), `imu_filter_node` (419), `visual_odom`
(462), `icp_odom` (487) and `ekf_filter_node` (569). The specs still demand what these nodes did:
visual odometry on `/vo_odom`, ICP odometry, an IMU chain to `/imu/data` and an EKF that publishes
`/odometry/filtered`.

Line numbers here and in the deltas' reasons are those of commit 64b443b, before the removal.

## What Changes

- The six dead definitions, and what only they read, are removed from the launch file.
- `slam`: the requirements for visual odometry, IMU preprocessing and EKF fusion are removed. Two
  requirements lose their mention of the EKF and of RTAB-Map's own odometry.
- `px4-integration`: the VO bridge requirement names the topic the launch file gives the bridge
  (`/t265/odom_base` by default), not `/odometry/filtered`.
- `vins-fusion-vio`: two requirements lose their mention of the EKF and of RTAB-Map VO/ICP. Its
  "Architecture / Data Flow" section, which is no requirement, is corrected by hand (task 5.2).

What RTAB-Map reads today is one external odometry topic, chosen in this order (lines 283-296):
cuVSLAM, cuVSLAM RGB-D, VINS-Fusion, T265. In the simulator `robot_bringup.launch.py` selects T265
when none of the other three is chosen (917-923); on the rover the choice is explicit.

## Capabilities

### New Capabilities

None.

### Modified Capabilities

- `slam`: three requirements removed, two modified.
- `px4-integration`: one requirement modified.
- `vins-fusion-vio`: two requirements modified.

## Impact

- `src/rtabmap_bringup/launch/rtabmap_slam.launch.py` (line numbers of the file before the removal).
  Launch arguments that only the removed definitions read: `imu_raw_topic` (171-172, read at 414;
  `robot_bringup.launch.py` passes it at 1189-1193), `enable_odom_relay` and the three `relay_*`
  (216-228, read at 553-561). `imu_raw_topic` stays declared, because `robot_bringup.launch.py` and
  `scripts/start_rosbag_session.sh` set it; the other four are removed.
- `src/rtabmap_bringup/package.xml` lists the packages of the removed nodes (lines 16, 19-21).
- `README.md` (275-279) described RTAB-Map's own visual odometry on `/vo_odom`; it is corrected with
  this change, as is the same statement in `docs/guides/mac_simulation.md`.
- No running behaviour of the simulator or the rover goes away: nothing started the six nodes.
- The `odom_tf_relay` executable stays: the T265, VINS and cuVSLAM paths start it from their own
  launch files.

## Left for the owner

Paths in the code that cannot work. None of them is made a requirement.

- With no external odometry source chosen, RTAB-Map reads `/vo_odom`, or `/icp_odom` with
  `vision:=false` (`rtabmap_slam.launch.py` 295). Nothing publishes either, today or after the
  removal. This happens on the rover with `rtabmap:=true` and no odometry flag, and when the SLAM
  launch file is started on its own (`use_t265_odom` defaults to `false`, 53). The boot unit
  `rover-slam` passes `use_t265_odom:=true`.
- The `vision` argument's description still offers RGB-D visual odometry or ICP odometry
  (`rtabmap_slam.launch.py` 48, `robot_bringup.launch.py` 102). The argument itself stays in use
  (295, 675).
- RTAB-Map's `imu` input is remapped to `/imu/data` (`rtabmap_slam.launch.py` 371), which nothing
  in the stack publishes.
- `/odometry/filtered` is still a default or fallback, and only the mock script
  `scripts/pub_odom.sh` publishes it: `px4_vision_odom_node.cpp` 53, `px4_mavlink_vpe.py` 212
  (`px4_bringup.launch.py` overrides both), `robot_bringup.launch.py` 933,
  `scripts/start_px4_bringup_vo.sh` 30, `scripts/start_ros2_nodes.sh` 199 (warns at 321-324),
  `scripts/start_jetson_session.sh` 214, `scripts/px4_mavlink_vpe.sh` 17.
- `scripts/record_bag.sh` records `/vo_odom` in a simulator recording with no odometry flag (156)
  and waits 30 s for it before it warns and goes on (291-292, 563-567).
