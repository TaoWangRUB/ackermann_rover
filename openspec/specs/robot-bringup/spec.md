# robot-bringup Specification

## Purpose
The top-level launch of the rover stack in the simulator and on the hardware, and which subsystems start when.
## Requirements
### Requirement: Top-level launch orchestration
The system SHALL provide a single `robot_bringup.launch.py` that conditionally launches Gazebo (or hardware drivers), RTAB-Map SLAM, Nav2 navigation, and RViz based on launch arguments.

#### Scenario: Simulation mode
- **WHEN** `use_gazebo:=true` (default)
- **THEN** the launch SHALL start Gazebo with ros2_control, sensor bridges, and robot spawning

#### Scenario: Hardware mode
- **WHEN** `use_gazebo:=false`
- **THEN** the launch SHALL start robot_state_publisher from URDF, RealSense camera drivers, and `cmd_vel_joint_relay` for RViz joint visualization

### Requirement: Conditional subsystem activation
The system SHALL support enabling/disabling RTAB-Map (`rtabmap`), Nav2 (`nav2`), and RViz (`rviz`) independently via boolean launch arguments.

#### Scenario: SLAM-only launch
- **WHEN** `rtabmap:=true` and `nav2:=false`
- **THEN** RTAB-Map SHALL start but Nav2 SHALL not be launched

#### Scenario: Full stack launch
- **WHEN** `rtabmap:=true` and `nav2:=true`
- **THEN** both RTAB-Map and Nav2 SHALL be active with proper topic remapping

### Requirement: Depth camera selection
The system SHALL support switching between D435i and L515 depth cameras via the `depth_camera` launch argument, with automatic topic remapping for downstream consumers (RTAB-Map, Gazebo bridge).

#### Scenario: Camera topic remapping
- **WHEN** `depth_camera:=d435i`
- **THEN** all camera topic remappings in RTAB-Map and Gazebo bridge SHALL point to D435i topics; similarly for L515

### Requirement: PX4 SITL mode
The system SHALL support PX4 SITL integration via `enable_px4_sitl:=true`, which disables ros2_control and enables PX4 joint plugins in Gazebo.

#### Scenario: PX4 SITL dynamics
- **WHEN** `enable_px4_sitl:=true`
- **THEN** ros2_control SHALL be disabled and PX4 SHALL drive vehicle dynamics through Gazebo joint plugins

### Requirement: cmd_vel_joint_relay for hardware mode
The system SHALL provide a `cmd_vel_joint_relay` Python node that derives JointState messages from `/cmd_vel` using inverse Ackermann kinematics (wheelbase=0.174 m, track=0.174 m, wheel_radius=0.0385 m) at 50 Hz for RViz visualization when not in simulation.

#### Scenario: Hardware joint visualization
- **WHEN** running in hardware mode (`use_gazebo:=false`)
- **THEN** `/joint_states` SHALL publish computed steering angles and integrated wheel rotation positions at 50 Hz based on `/cmd_vel` commands

### Requirement: VINS odometry mode orchestration
The top-level bringup SHALL expose a `use_vins_odom` launch mode that orchestrates the required hardware and subsystem configuration for VINS-Fusion odometry.

#### Scenario: Hardware bringup with VINS odometry
- **WHEN** `use_gazebo:=false` and `use_vins_odom:=true`
- **THEN** `robot_bringup.launch.py` SHALL enable the T265 hardware path, enable the T265 fisheye streams needed by VINS, and include the VINS-Fusion bringup launch

#### Scenario: Hardware bringup without VINS odometry
- **WHEN** `use_gazebo:=false`, the T265 hardware path is enabled, and `use_vins_odom:=false`
- **THEN** `robot_bringup.launch.py` SHALL keep T265 fisheye stream publishing disabled unless another explicitly selected mode requires it

### Requirement: VINS mode propagation to SLAM bringup
The top-level bringup SHALL pass VINS odometry selection into the SLAM bringup so downstream odometry-source selection is consistent.

#### Scenario: RTAB-Map launched with VINS mode
- **WHEN** `rtabmap:=true` and `use_vins_odom:=true`
- **THEN** the RTAB-Map bringup include SHALL receive launch arguments that select VINS-derived odometry as the preferred external odometry source

### Requirement: Lane markings follow the course
With a course that has painted lines and `lane_markings:=true` (the default), the top-level bringup SHALL start `lane_marking_localizer` on the colour camera RTAB-Map uses (simulation `/<camera>/image`, hardware `<camera>/color/image_raw`) and give `course_localizer` its pose topic. With `lane_markings:=false`, or a course without lines, it SHALL start no lane node and give `course_localizer` the same parameters as before. `scripts/start_sim_session.sh` SHALL pass `--lane-markings true|false`.

#### Scenario: Lane markings off
- **WHEN** `course:=hall lane_markings:=false`
- **THEN** no `lane_marking_localizer` SHALL run and the course_localizer status SHALL have no lane keys

### Requirement: Test settings for lane localisation in the simulation
The top-level bringup SHALL offer, all off by default and named as test settings: `course_marker_survey_error` (`<sigma_m>[,<seed>]`, the localizer's marker positions shifted), `course_markers_first_only` (only the first marker fit counts) and `sim_odom_drift` (`<scale>,<yaw_deg_per_m>`, the simulated odometry drifts). `scripts/start_sim_session.sh` SHALL pass them as `--marker-survey-error`, `--markers-first-only` and `--sim-odom-drift`.

#### Scenario: Defaults
- **WHEN** none of the settings is given
- **THEN** the markers, the marker fits and the simulated odometry SHALL be as without the settings

### Requirement: Course start without markers in the bringup
With a course the bringup SHALL offer `course_start` (empty default, `markers`, `place:<name>`, `pose:<x>,<y>,<yaw_deg>`, `remembered`, `auto`), `course_markers` (`false` default: no marker parameters for RTAB-Map, landmarks ignored by `course_localizer`; `true`: both in use), `course_pose_file` (empty = off; with `remembered` or `auto` `~/.ros/course_map/<course>.pose.yaml`), `course_start_sigma` (`<xy_m>,<yaw_deg>`) and the test setting `course_start_error` (`<along_m>,<across_m>,<yaw_deg>`).

#### Scenario: Defaults
- **WHEN** none of the arguments is given
- **THEN** RTAB-Map SHALL get the empty marker parameters, `course_localizer` SHALL get `use_markers` false and SHALL NOT wait for markers, and the lane node SHALL search as wide as the position's uncertainty

#### Scenario: Markers on
- **WHEN** `course_markers:=true` and no `course_start`
- **THEN** RTAB-Map SHALL get the generated marker parameters, `course_localizer` SHALL start from the markers and the lane node SHALL only track

#### Scenario: Markers off from a place
- **WHEN** `course_start:=place:goal_cross course_markers:=false`
- **THEN** RTAB-Map SHALL get the empty marker parameters and `course_localizer` SHALL get `use_markers` false, `start_mode` place and the place's pose in the course frame

#### Scenario: Start script with markers off
- **WHEN** `start_sim_session.sh --course-markers off --course-start place:start` brings the session up
- **THEN** its log SHALL say whether the course position is confirmed by the lane lines, from the start and not yet confirmed, or unknown, with the source, and SHALL NOT say that two markers were seen

#### Scenario: Marker-free without lane markings
- **WHEN** `course_markers:=false lane_markings:=false`
- **THEN** the launch log SHALL say that the position can never be confirmed

### Requirement: Frenet lane controller by default
`lane_controller` SHALL default to `frenet` in `robot_bringup.launch.py` and `nav2_bringup.launch.py`, and `scripts/start_sim_session.sh` SHALL default `--lane-controller` to `frenet` and always pass it on. With a route graph the lane trees then drive with `FollowLane`; `mppi` SHALL keep `FollowPath` (MPPI) on the lanes. Free-space trees SHALL keep MPPI, and without a route graph the launch SHALL be unchanged apart from an information line that the lane controller drives lane goals only.

#### Scenario: Session with a course
- **WHEN** a simulator session starts with a course that has lanes and no `--lane-controller`
- **THEN** lane goals SHALL drive with the Frenet controller and the session's status line SHALL say so

#### Scenario: No course
- **WHEN** the stack starts without a route graph
- **THEN** every goal SHALL drive with the `controller` argument's controller, as before

### Requirement: Hall world for a course
With `use_gazebo:=true` and a course that has a hall (`sim.hall`), the top-level bringup SHALL start the generated hall world in place of the world in `gazebo_args`, keep the other gz arguments, and use the world given there (or the default world) as the hall's shell. The course files SHALL go to one temporary directory per launch, which SHALL be removed when the launch shuts down; directories left by launches that were killed SHALL be removed by the next launch.

#### Scenario: Hall course
- **WHEN** `course:=hall` and `gazebo_args:="-s -r <base world>"`
- **THEN** Gazebo SHALL run headless and started with the generated hall world, named as the base world

#### Scenario: Repeated launches
- **WHEN** launches with a course are started and stopped one after the other
- **THEN** no more than one course directory per running launch SHALL remain

### Requirement: Start place and heading
The top-level bringup SHALL take `yaw` (radians, default 0) and pass it with `x`, `y` and `z` to the spawn. With a course in simulation it SHALL take `start`: a place of the course, spawned at through `sim.world_pose`; empty, the default, SHALL mean the course's `sim.start` (or `x`, `y`, `yaw` when it has none); `none` SHALL keep `x`, `y` and `yaw`. Without a course, `start` SHALL change nothing.

#### Scenario: Default start
- **WHEN** `course:=hall` is given without `start`
- **THEN** the rover SHALL be spawned at the course's start place, heading along its lane

#### Scenario: Unknown place
- **WHEN** `start` names no place of the course
- **THEN** the launch SHALL fail with a message listing the places

#### Scenario: No course
- **WHEN** no course is given
- **THEN** the spawn SHALL use `x`, `y`, `z` and `yaw` as given, and the node list and RTAB-Map parameters SHALL be as before

### Requirement: Course argument
The top-level bringup SHALL take an optional `course` argument (a course file, or the name of a course in `course_map`). Empty, the default, SHALL leave the launch as it was: no new node and no changed RTAB-Map parameter. With a course it SHALL generate the course files, add the marker detection settings to RTAB-Map only with `course_markers:=true`, start the course localiser and, in simulation, replace the world in `gazebo_args` by the base world with the course's markers (a course with a hall: by the generated hall world, see `add-course-lane-world`).

#### Scenario: No course
- **WHEN** `course` is empty
- **THEN** the node list and the RTAB-Map parameters SHALL be the same as without the argument

#### Scenario: Course in simulation
- **WHEN** `use_gazebo:=true`, `rtabmap:=true`, a course, e.g. `course:=hall`, and `course_markers:=true`
- **THEN** Gazebo SHALL load the generated world, RTAB-Map SHALL run with marker detection and the course localiser SHALL run

#### Scenario: Course without marker detection
- **WHEN** `use_gazebo:=true`, `rtabmap:=true`, a course, e.g. `course:=hall`, and no `course_markers`
- **THEN** Gazebo SHALL load the generated world, RTAB-Map SHALL run without marker detection and the course localiser SHALL run

### Requirement: Simulation odometry origin
The top-level bringup SHALL take `sim_odom_origin` (`auto`, `start`, `world`). With `start` the simulated T265 odometry SHALL start at zero in the plane, like the real T265, whose frame is gravity-aligned: x, y and yaw of the first sample SHALL be taken away, and height, roll and pitch SHALL pass through as Gazebo reports them. With `world` it SHALL start at the rover's Gazebo world pose, as before. `auto` SHALL mean `start` with a course and `world` without. The origin of a separately mounted odometry sensor (the real T265) SHALL be handled as before.

#### Scenario: Course in simulation
- **WHEN** a course is given and `sim_odom_origin` is `auto`
- **THEN** `odom -> ackermann/base_link` SHALL start at x, y and yaw zero whatever the spawn position, and its height, roll and pitch SHALL be those of the Gazebo pose, also when the first sample is taken while the rover still settles after the spawn

#### Scenario: Start with a heading
- **WHEN** the first odometry sample has a yaw of 40 degrees and the rover then moves 0.3 m straight ahead and turns by 30 degrees
- **THEN** `odom -> ackermann/base_link` SHALL be (0.3 m, 0, 30 degrees) with the height, roll and pitch of the Gazebo pose

### Requirement: Route server follows the course
With a course that has roads, the top-level bringup SHALL pass the generated route graph to Nav2 (`route_graph`). Without a course, or with a course without roads, it SHALL pass nothing. A `nav2_bt_xml` given by the user SHALL still be used.

#### Scenario: No course
- **WHEN** `course` is empty
- **THEN** Nav2 SHALL be launched with an empty `route_graph`

#### Scenario: Hall course
- **WHEN** `course:=hall`
- **THEN** Nav2 SHALL be launched with the generated `route_graph.geojson`

### Requirement: Course start when none is given
With an empty `course_start` the bringup SHALL use the marker fit when `course_markers` is `true`. Otherwise it SHALL use, in simulation, the place the rover is spawned at and, on the rover, no start position. Without one the position SHALL start unknown and the launch log SHALL say so. A pose file SHALL be read only when `remembered` or `auto` is asked for.

#### Scenario: Plain simulation
- **WHEN** `course:=hall start:=goal_bays` and no other course argument
- **THEN** `course_localizer` SHALL get `start_mode` place with the pose of `goal_bays`

#### Scenario: Plain start on the rover without a pose file
- **WHEN** `use_gazebo:=false`, a course is given and no valid pose file exists
- **THEN** the position SHALL be unknown and lane goals SHALL be refused until a place or a pose is given

#### Scenario: Plain start on the rover with a pose file
- **WHEN** `use_gazebo:=false`, a course is given, its pose file is valid and no `course_start` is given
- **THEN** the position SHALL be unknown, the file SHALL NOT be read and lane goals SHALL be refused

#### Scenario: Remembered start asked for
- **WHEN** `use_gazebo:=false`, `course_start:=auto` and the course's pose file is valid
- **THEN** the position SHALL be unconfirmed with `source=remembered` until the lane lines back it

### Requirement: Marker options need markers
The bringup SHALL refuse `course_start:=markers`, `course_markers_first_only:=true` and a `course_marker_survey_error` while `course_markers` is `false`, and `course_markers:=true` on a course without markers, with a message that names what does not fit together. `scripts/start_sim_session.sh` SHALL refuse the same combinations of its options before it starts anything.

#### Scenario: Start from markers that are off
- **WHEN** `course_start:=markers` and `course_markers` is not given
- **THEN** the launch SHALL fail and its message SHALL name `course_start` and `course_markers`

### Requirement: Marker-free wiring and the start script's options
Only a marker-free start SHALL give the lane node the covariance topic and `course_localizer` the lane status topic. `scripts/start_sim_session.sh` SHALL pass `--course-start`, `--course-markers on|off` (default `off`, with `--race-speed` `on`), `--course-pose-file`, `--start-pose-error` and `--lane-frame-dump` (`lane_frame_dump`), and SHALL report position and source from `/course_localizer/status` unless the start is from the markers.

#### Scenario: Plain session
- **WHEN** `start_sim_session.sh` runs without course options
- **THEN** its log SHALL give the position's state with `place` as the source, and `session.env` SHALL hold `COURSE_MARKERS=off` and the place as `COURSE_START`

#### Scenario: Session with markers
- **WHEN** `start_sim_session.sh --course-markers on` runs
- **THEN** the launch SHALL get `course_markers:=true` and `session.env` SHALL hold `COURSE_START=markers`

### Requirement: Simulator session start waits with one ROS node per stage
`scripts/start_sim_session.sh` SHALL do the waits of each stage from stage 3 on through one call of `scripts/lib/session_wait.py`, which does the stage's steps as one ROS node, in order, under one deadline: a topic matching a pattern carries a message (type and QoS taken from its publishers), a lifecycle node is in a state, a `std_msgs/String` topic matches a pattern, a transform exists, nodes are in the graph. No wait path SHALL call the `ros2` command line. The stages, their log lines and their failure texts SHALL stay as before. On a failed step the start SHALL log what the helper saw instead, the missing nodes and every node in the graph, and fail with the stage's failure text.

#### Scenario: Normal start
- **WHEN** a session starts with a course and markers off
- **THEN** the start script SHALL create one ROS participant per stage from stage 3 to stage 7 and one for the course report, and reach READY with the same stage lines as before

#### Scenario: A wait that cannot succeed
- **WHEN** a stage waits for a topic that no node publishes
- **THEN** the start SHALL fail after the stage's timeout with a line naming the step and what was seen instead, the list of nodes in the graph, and the stage's failure text

### Requirement: Simulator session start checks the nodes a drive needs
Before READY a stage 7 SHALL wait, at most 60 s, until every node a drive needs is in the ROS graph: `robot_state_publisher`, `ros_gz_bridge`, `sim_t265_odom_relay`, `rgbd_sync`, `rtabmap`, `rgbd_to_scan`, `controller_server`, `planner_server`, `behavior_server`, `bt_navigator`, `velocity_smoother`, `collision_monitor`, `lifecycle_manager_navigation`, both costmaps, the drive mode's node (`rover_speed_rate_mode`, with `--drive-mode manual` `rover_manual_mode`), `px4_vision_odom`, `px4_vehicle_odometry` and `telemetry_publisher`; with a course also `course_localizer`, with roads `route_server` and `route_plan_relay`, and with painted lines and lane markings on `lane_marking_localizer`. For each missing node the start SHALL say whether the session's process that runs it is alive or not running, and fail; nothing SHALL be restarted by itself.

#### Scenario: Node alive but not discovered
- **WHEN** the process of `rtabmap` runs but the node is not in the ROS graph
- **THEN** the start SHALL fail with `/rtabmap (pid N): alive but not in the ROS graph: restart the session`

### Requirement: Simulator session options on file
Once READY, `start_sim_session.sh` SHALL write `session.env` (shell-quoted `KEY=value` lines) to `${XDG_RUNTIME_DIR:-/tmp}/sim_session_<domain>/` on the host and to `/tmp/sim_session_<domain>/` in the container, with the session name, start and ready times, the simulation's launch pid, ROS domain, Gazebo partition and address, world, course argument, course name and file, start place, the lane map file, lane controller, speed profile (`sim`: the simulator's profile, the default; `rover`: the real rover's speeds, with `--rover-speed`; `race`: with `--race-speed`), the drive mode (`DRIVE_MODE`), oncoming traffic (`ONCOMING_TRAFFIC`), bay parking (`BAY_PARKING`), lane borrowing (`LANE_BORROW=true` with `--lane-borrow`, else `false`), lane markings, markers, course start mode, the pose file, the test settings and the window setting. `stop_sim_session.sh` SHALL remove the host's file. Clearing its state directory at a start SHALL keep the `scenarios/` folder of earlier scenario results.

#### Scenario: Reading an ended session
- **WHEN** a `session.env` is read whose launch pid has ended or no longer carries the session's marker
- **THEN** the reader SHALL treat the session as ended, not as running

