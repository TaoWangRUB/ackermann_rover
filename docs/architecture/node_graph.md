---
title: Node Graph
status: Draft
owner: architecture_team
agent: Copilot
last_updated: 2026-02-18
doc_type: architecture
ros_distro: jazzy
---
## High-Level Graph

```
[Gazebo Sensors]
	│
	▼
[ros_gz_bridge parameter_bridge] ──► `/<depth_camera>/*`, `/t265/*`, `/rplidar/scan`, `/ackermann/odom`, `/clock`
	│
	▼
[rgbd_sync] ──► `/rgbd_image`

[depthimage_to_laserscan (rgbd_to_scan)] ──► `/scan`

Odometry source (one of): `/t265/odom_base` (simulator default), `/vins_odom`, `/cuvslam_odom`, `/cuvslam_rgbd_odom`
+ TF (`odom → ackermann/base_link`) from its `odom_tf_relay`
	│
	▼
`/rgbd_image`, `/scan`, odometry ──► [rtabmap (SLAM/localization)] ──► `/map`, `/mapData`, `/mapGraph`, `/mapPath`, `map → odom` TF
	│
[Nav2 stack (Behavior/Controller)] ──► `/cmd_vel_nav`
	│
	▼
[Velocity Smoother] ──► `/cmd_vel_smoothed`
	│
	▼
[Collision Monitor] ──► `/cmd_vel`
	│
	▼
[ackermann_steering_controller] (simulation without PX4) or [px4_bringup mode node] ──► actuators
```

### Components

- **Gazebo Sensors**: Depth camera, IMU, and 2D LiDAR plugins inject the simulated sensor feeds.
- **ros_gz_bridge `parameter_bridge`**: Bridges those Gazebo Transport streams into ROS topics and propagates `/clock` so everything under `robot_bringup` runs with `use_sim_time=true`.
- **RGB-D Sync + Depth-to-Scan**: `rgbd_sync` time-aligns RGB + depth + camera info; `depthimage_to_laserscan` produces `/scan` (with `vision:=true`, the default).
- **Localization Stack**: one external odometry source (T265, VINS-Fusion, cuVSLAM or cuVSLAM RGB-D) and `rtabmap_slam` give the TF chain (`map → odom → ackermann/base_link`) and the map topics (`/map`, `/mapData`, `/mapGraph`, `/mapPath`). In the simulator the simulated T265 is the source when none is chosen; on the rover one has to be chosen.
- **Nav2 Stack**: with `nav2:=true`, consumes `/tf`, `/t265/odom_base`, the RTAB-Map map and `/scan`, issuing `/cmd_vel_nav`.
- **Velocity & Safety Control**: `/cmd_vel_nav` routes through the Velocity Smoother to `/cmd_vel_smoothed`, then through the Collision Monitor to `/cmd_vel`. With `drive_mode:=manual` (the default) `monitor_steering_adapter` sits around the Collision Monitor.
- **Ackermann Controller**: in simulation without `enable_px4_sitl`, `ackermann_steering_controller` consumes `/cmd_vel` and drives the Gazebo hardware via `gz_ros2_control`.

### Notable Links

- `/clock` from ros_gz_bridge remains mandatory for the entire launch stack; `robot_bringup.launch.py` passes its `use_sim_time` argument (default `true`) to the Gazebo, RTAB-Map and Nav2 launches. `px4_bringup.launch.py`, started separately, declares and passes none, so the PX4 mode nodes are not given it.
- RTAB-Map currently publishes `/map`, `/mapData`, `/mapGraph`, `/mapPath`, and the TF `map → odom` (no odometry); `odom → ackermann/base_link` comes from the odometry source's `odom_tf_relay`.
- Nav2 consumes those topics plus `/t265/odom_base` (its `odom` remapping) and `/scan`; it produces `/cmd_vel_nav` which is smoothed and checked for collisions before reaching the Ackermann controller on `/cmd_vel`.

Future revisions will include a detailed diagram once the DDS topic schema stabilizes.
