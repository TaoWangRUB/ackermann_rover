# navigation Specification

## Purpose
Autonomous driving to goals with Nav2: planning, path following, costmaps, recoveries and the rules for goals on lanes.
## Requirements
### Requirement: Autonomous navigation with Nav2
The system SHALL provide autonomous point-to-point and waypoint navigation using Nav2 with MPPI controller configured for Ackermann kinematics.

#### Scenario: NavigateToPose goal
- **WHEN** a NavigateToPose action goal is sent
- **THEN** Nav2 SHALL plan a global path, track it with MPPI controller, and publish velocity commands on `/cmd_vel_nav`

#### Scenario: NavigateThroughPoses waypoints
- **WHEN** a NavigateThroughPoses action goal is sent with multiple poses
- **THEN** Nav2 SHALL navigate through each waypoint sequentially with replanning and recovery behaviors

### Requirement: MPPI controller with Ackermann motion model
The system SHALL use the MPPI (Model Predictive Path Integral) controller with Ackermann bicycle-model kinematics, 56 time steps, 1000 batch samples, and configurable velocity limits.

#### Scenario: Forward-only mode
- **WHEN** `reversible_drive:=false` (default)
- **THEN** the motion model SHALL be DUBIN (forward arcs only) with `vx_min: 0.0`, `vx_max: 0.5 m/s`, min turning radius 0.2 m

#### Scenario: Reversible drive mode
- **WHEN** `reversible_drive:=true`
- **THEN** the motion model SHALL be REEDS_SHEPP (bidirectional arcs) with `vx_min: -0.3 m/s` and `vx_max: 0.5 m/s`, the planner SHALL charge reverse segments twice (`reverse_penalty: 2.0`) so that forward stays preferred, and the health monitor SHALL raise the `NAV2_REVERSING` warning while Nav2 commands a reverse drive

#### Scenario: Recoveries an Ackermann rover can perform
- **WHEN** a goal needs a recovery
- **THEN** the behaviour tree SHALL NOT use Spin (an Ackermann rover cannot turn in place), and SHALL use BackUp only with `reversible_drive:=true`

### Requirement: Costmap configuration
The system SHALL maintain a global costmap (static layer from `/map`, obstacle layer from
`/scan`, inflation) and a local costmap (8 m x 8 m rolling window in `odom`, 0.05 m cells,
obstacle layer from `/scan`, inflation radius 0.10 m, a footprint polygon from x -0.066 to
0.237 m and y -0.108 to 0.108 m of `base_link` with 0.05 m padding). The local costmap
SHALL take `/scan`, which is one plane, with the flat `nav2_costmap_2d::ObstacleLayer` (marking
up to 2.5 m, clearing up to 3.0 m) and SHALL NOT use a `VoxelLayer` for it: a scan ray SHALL
clear every cell it crosses, whatever the height of the scan plane was when the cell was marked.

#### Scenario: Obstacle detection
- **WHEN** the scan shows an obstacle within 2.5 m
- **THEN** the local costmap's obstacle layer SHALL mark its cells lethal and the inflation layer SHALL raise the cost within 0.10 m of them

#### Scenario: An obstacle that has gone is cleared
- **WHEN** an obstacle that the rover stopped for is taken away while it stays in the scan's field of view, and it was marked while the rover pitched in braking
- **THEN** the next scans SHALL clear its cells and the rover SHALL drive on

#### Scenario: The scan layer stays flat
- **WHEN** `nav2_params.yaml` or `nav2_params_rpp.yaml` is loaded
- **THEN** the only local costmap layer with an observation source SHALL be an `ObstacleLayer` whose source `/scan` marks and clears

### Requirement: Global path planning
The system SHALL generate global paths using NavFn (A*) planner with planning time < 2 seconds and no more than 3 retries before abort.

#### Scenario: Planning success
- **WHEN** a valid goal is reachable
- **THEN** a global path SHALL be generated within 2 seconds

#### Scenario: Planning failure
- **WHEN** the planner retries more than 3 times or aborts
- **THEN** the navigation goal SHALL be marked as failed

### Requirement: Path execution quality
The system SHALL track paths with final pose error < 0.25 m, final yaw error < 5 degrees, RMS lateral error < 0.2 m, and steering saturation < 95%.

#### Scenario: Goal reached
- **WHEN** the rover reaches the goal
- **THEN** final position error SHALL be < 0.25 m and yaw error SHALL be < 5 degrees

#### Scenario: Collision avoidance
- **WHEN** the collision monitor detects imminent collision
- **THEN** the rover SHALL stop or reroute; any Gazebo collision is treated as failure

### Requirement: Velocity smoothing
The system SHALL smooth velocity commands via nav2_velocity_smoother with acceleration limits matching the Ackermann platform constraints.

#### Scenario: Smooth acceleration
- **WHEN** a new velocity command is issued
- **THEN** the output SHALL ramp to the target respecting configured acceleration limits, preventing jerk

### Requirement: Recovery behaviors
The system SHALL provide recovery behaviors (spin, backup) via the behavior server when the controller fails to make progress.

#### Scenario: Stuck recovery
- **WHEN** oscillation recovery is triggered
- **THEN** the rover SHALL execute recovery behaviors; more than one oscillation recovery per goal is treated as degraded performance

### Requirement: Lane goals need a confirmed course position
Both lane trees (`navigate_to_pose_on_lanes_{drive}.xml`) SHALL tick a `CoursePositionConfirmed` condition before everything else on every tick (a reactive sequence over the whole tree). It SHALL succeed only while the newest `/course_localizer/status` is at most `max_age_s` (3.0 s, by the message's source time) old and says `position=confirmed`, or has no `position` key and says `state=initialised` (the marker-only localizer). Otherwise it SHALL fail with an error code of its own on `course_position_error_code` (91 unconfirmed, 92 unknown, 93 no fresh status) and the reason on `course_position_error_msg`, and log the reason once per goal. The goal SHALL then end as failed: no retry, no recovery, and a running controller or recovery action (BackUp included) SHALL be halted.

#### Scenario: Goal while unconfirmed
- **WHEN** a lane goal arrives while the course position is unconfirmed
- **THEN** the goal SHALL fail within 2 s without a route request, a controller goal or a recovery, and the rover SHALL not move

#### Scenario: Position lost while driving
- **WHEN** the course position becomes unconfirmed or unknown while a lane goal is driven
- **THEN** the controller SHALL be halted within 1 s of the status change and the goal SHALL fail with the guard's code and reason, without BackUp

#### Scenario: Running recovery
- **WHEN** the position stops being confirmed while a recovery action runs
- **THEN** the recovery SHALL be halted and the guard's code SHALL be the result's code, not the controller's

#### Scenario: Localizer silent
- **WHEN** no course status arrived for more than `max_age_s`
- **THEN** a lane goal SHALL fail with code 93 and the reason naming the topic

### Requirement: Error reason in the NavigateToPose result
With a route graph the bringup SHALL run NavigateToPose with the navigator plugin `ackermann_nav2_bringup::NavigateToPoseWithErrorMsg`, which behaves as Nav2's and in addition fills the result's `error_msg` from the blackboard entry `<name>_msg` of the error code name whose value is the result's `error_code`. `course_position_error_code` SHALL be one of bt_navigator's `error_code_names` and the guard's codes SHALL be below every Nav2 code (1 to 99 are unused by Nav2 1.3.11), so that the guard's reason is the one reported. With the navigator's parameter `controller_error_from_rosout` true (default false; the bringup SHALL set it only on lanes in a simulator session) and a failed goal whose code is a controller code (100 to 107) without such an entry, the navigator SHALL take as `error_msg` the text that the controller server logged as ERROR for that code during the goal (for 104 with the warning of the same control cycle behind it), waiting at most `controller_error_wait_s` (0.2 s) for it; without a fitting line `error_msg` SHALL stay empty.

#### Scenario: Refused goal
- **WHEN** the guard refuses a goal because the position is unconfirmed
- **THEN** the result SHALL carry `error_code` 91 and `error_msg` starting with `course position unconfirmed:`

#### Scenario: Goal frame the navigator cannot transform
- **WHEN** the position is unknown (no `course -> map`) and the goal is in the `course` frame
- **THEN** the goal SHALL be refused at reception by Nav2's navigator, before the tree runs and without motion; its result then carries no reason (Nav2 1.3.11 aborts it without a result), the reason is only in bt_navigator's log

#### Scenario: Controller gives up
- **WHEN** a lane goal in a simulator session fails with code 105
- **THEN** `error_msg` SHALL be the controller server's text, `Failed to make progress`

#### Scenario: Switch off
- **WHEN** `controller_error_from_rosout` is false
- **THEN** the navigator SHALL not subscribe to `/rosout`, and a goal that fails with a controller code SHALL have an empty `error_msg`

### Requirement: The followed path ends at the goal
In both lane trees an `EndPathAtGoal` action SHALL take the route server's path and give the path that `FollowPath` follows, computed once per goal and again when the goal is updated. With the goal in the path's frame (through TF): if the goal projects onto the path's last `tail_m` (0.6 m), the path SHALL be cut there; if it lies beyond the path's end, the path SHALL be extended straight along its last heading by at most `max_extension_m` (0.3 m), with poses at the path's spacing. The last pose SHALL be the projection with the heading of the path there. If the goal is more than `max_goal_offset_m` (0.5 m) from the path or before its tail, TF cannot transform it, or the path has fewer than two distinct poses, the path SHALL stay as it is, with a warning. The followed path SHALL be published on `lane_plan`, and the relay SHALL republish it on `/plan` while the goal is active.

#### Scenario: Goal between two route nodes
- **WHEN** the goal lies halfway between two route nodes, so that either node can be the route's end
- **THEN** the followed path SHALL end at the goal's projection either way (within 1 mm)

#### Scenario: Goal beside the lane
- **WHEN** the goal is 0.3 m beside the lane
- **THEN** the path SHALL end at the goal's projection onto the lane, not at the goal

#### Scenario: Goal far beyond the route's end
- **WHEN** the goal lies 1 m beyond the route's end along its heading
- **THEN** the path SHALL be extended by 0.3 m only

#### Scenario: Path cut inside a curve
- **WHEN** the goal projects onto a chord inside the 0.70 m junction turn
- **THEN** the Frenet lane controller SHALL stop within 3.5 cm along and 2 cm across of the cut, with its curvature commands within the limit, in the closed-loop model

### Requirement: Lane goal retries keep the goal on the course
In both lane trees (`navigate_to_pose_on_lanes_{drive}.xml`) the route request and `EndPathAtGoal` SHALL get the goal from a `HoldGoalInFrame` action, not straight from bt_navigator's blackboard entry. `HoldGoalInFrame` SHALL convert a goal it has not converted before into the route server's frame (`route_frame`, passed by the bringup from the route server's parameters) at the goal's own stamp, or with the latest transform if that time is not available, and SHALL put it out in that frame with a zero stamp. While the same goal comes in, it SHALL put out the identical pose without a new lookup. Without any transform it SHALL put the goal out unchanged and convert it at a later tick; it SHALL not fail the tree for want of a transform.

#### Scenario: Retry long after the goal was accepted
- **WHEN** a lane goal fails for want of progress more than 10 s after it was accepted and the recovery restarts the tree
- **THEN** the route request of every retry SHALL succeed without a transform error, with the same goal pose on the course as the first route

#### Scenario: Course placement corrected during the goal
- **WHEN** the `course` to `map` transform changes after the goal was accepted
- **THEN** a retry SHALL route to the goal's course pose of the first route, not to a pose moved by the correction

#### Scenario: No transform yet
- **WHEN** the goal's frame cannot be transformed into the route's frame
- **THEN** the goal SHALL reach the route request unchanged, which reports its own transform error, and the goal SHALL be converted at a later tick

### Requirement: The lane recovery keeps obstacles in the costmaps
The recovery of both lane trees SHALL NOT clear any costmap. Forward-only, the recovery SHALL wait 5 s; reversible, it SHALL wait 5 s and back up 0.30 m, taking turns. The outer recovery SHALL then route again from where the rover stands (at most 6 retries).

#### Scenario: Obstacle inside the camera's minimum range stays
- **WHEN** the rover has stopped for an obstacle on the lane that stays, closer to the depth camera than its minimum range, and the goal fails for want of progress
- **THEN** no retry SHALL bring the rover more than 0.05 m forward of its first stop (one step of the lane controller's collision check, the resolution its stop is placed with) or nearer than 0.05 m to the obstacle, and the goal SHALL fail with code 105 after the retries

#### Scenario: Obstacle removed during the recovery
- **WHEN** the obstacle is removed after the first failure for want of progress
- **THEN** a later retry SHALL drive on and the goal SHALL succeed

#### Scenario: Obstacle removed before any recovery
- **WHEN** the obstacle is removed a few seconds after the rover stopped for it
- **THEN** the rover SHALL drive on without a recovery and the goal SHALL succeed

### Requirement: Route server only with a lane course
Nav2 SHALL start the route server (`nav2_route`) only when `route_graph` names a route graph; empty, the default, SHALL leave the node list, the parameters and the behaviour trees as they were.

#### Scenario: No course
- **WHEN** `route_graph` is empty
- **THEN** no route server and no route relay SHALL run, and NavigateToPose SHALL use `navigate_to_pose_{drive}.xml` with the free-space planner

#### Scenario: Lane course
- **WHEN** `route_graph` names a graph and `bt_xml` is empty
- **THEN** the route server SHALL be lifecycle-managed with `route_frame` `course` and that graph, and NavigateToPose SHALL use `navigate_to_pose_on_lanes_{drive}.xml`

### Requirement: Goals are driven along the lanes
With the lane trees, a NavigateToPose goal SHALL be answered by a route along the lane graph (in driving direction only) from the node nearest the rover to the node nearest the goal, computed once per goal, and followed by the controller.

#### Scenario: Goal on another road
- **WHEN** the rover stands on the lane of the loop and the goal is on the cross road's lane
- **THEN** the rover SHALL follow the loop lane, turn at the junction into the cross road and stop at the goal, never backwards and never on the opposite lane

#### Scenario: Goal off the lanes
- **WHEN** the goal lies between the lanes
- **THEN** the route SHALL end at the lane node nearest to the goal and the rover SHALL stop there

#### Scenario: No route
- **WHEN** the route server finds no route
- **THEN** the goal SHALL fail; transient errors (TF, timeout) SHALL be retried after the recoveries

### Requirement: The route is visible as the global plan
While NavigateToPose has an active goal, the route SHALL be published on `/plan` at least once a second, and SHALL stop with the goal.

#### Scenario: Control Center
- **WHEN** a lane route is driven
- **THEN** the Control Center's ego view SHALL show the route as the global plan until the goal ends

### Requirement: Lane controller plugin
The system SHALL provide a Nav2 controller plugin `frenet_pursuit_controller::FrenetPursuitController` (package `frenet_pursuit_controller`) whose local planner is a Frenet planner and whose tracking control is pure pursuit on the planner's trajectory. Its planning and tracking logic SHALL live in a library without ROS dependencies that the plugin and the tests both use. The plugin SHALL accept a path in any frame, look up the rover's pose in the path's frame each cycle, and use the costmap's frame only for collision checks. Every parameter SHALL have a documented default (`config/follow_lane.yaml`).

#### Scenario: Plugin loads
- **WHEN** the controller server loads the plugin by its class name and configures it with no parameters set
- **THEN** it SHALL configure and activate with the documented defaults

#### Scenario: Path in another frame than the costmap
- **WHEN** a path arrives in `course` and the local costmap is in `odom`
- **THEN** the rover's pose SHALL be taken in `course` through TF and the collision checks SHALL be made in `odom`

### Requirement: Reference line from a route of chords
The plugin SHALL turn the path into a smooth arc-length reference line with heading and curvature that passes through the route's nodes, so that curves sent as straight chords between graph nodes do not show their kinks in the curvature. A path that reverses direction (a cusp) SHALL be refused.

#### Scenario: Junction turn as chords
- **WHEN** the right junction turn (radius 0.70 m) arrives as 0.22 m chords with poses every 5 cm
- **THEN** the reference line SHALL lie within 2.5 mm of the true lane centre and its curvature SHALL stay below 1.2 times the true curvature

#### Scenario: Path that reverses
- **WHEN** a path turns back on itself
- **THEN** `setPlan` SHALL fail with an invalid-path error

### Requirement: Frenet planner with a 2 s to 8 s horizon
Every plan SHALL evaluate lateral-offset candidates d(s) (quintic polynomials from the start state to the lane centre, end offsets as a parameter list) for horizons from `horizon_min_s` (2.0 s) to `horizon_max_s` (8.0 s) in steps of `horizon_step_s`, with cost = jerk + time + end offset. Candidates beyond the curvature limit (1 / `min_turning_radius_m`) or the lateral acceleration limit, or whose footprint collides in the local costmap, SHALL be rejected, and the cheapest remaining candidate SHALL be taken. The speed profile SHALL respect the speed target and speed limit, the acceleration limits and the curve speed limit, and SHALL stop at the end of the path.

#### Scenario: Offset start
- **WHEN** a plan starts 0.10 m beside the lane centre
- **THEN** the chosen trajectory SHALL reach the lane centre with zero slope at its end and its curvature SHALL stay within the limit

#### Scenario: Obstacle on the lane
- **WHEN** every candidate collides with an obstacle on the lane
- **THEN** the trajectory SHALL stop `obstacle_stop_margin_m` before the first collision and the rover SHALL not touch the obstacle

### Requirement: Trajectory held and re-planned every 5 cycles
The chosen trajectory SHALL be held and re-planned every `replan_every_n_cycles` (5) control cycles, not every cycle. It SHALL be re-planned at once on a new path, a changed speed limit, a tracking error beyond `replan_max_lateral_error_m` or `replan_max_heading_error_rad`, or a collision on the held trajectory. A re-plan SHALL start from the held trajectory's state while the tracking error is within `start_from_held_max_lateral_error_m` and `start_from_held_max_heading_error_rad`, else from the measured state.

#### Scenario: Normal driving
- **WHEN** the rover follows the held trajectory within the thresholds
- **THEN** the trajectory SHALL be re-planned every fifth cycle only, starting from the held state

#### Scenario: Localisation correction
- **WHEN** the rover's pose jumps 3 cm sideways in the middle of a straight
- **THEN** the jump SHALL be treated as a tracking error and driven out, and the rover SHALL be back within 1 cm of the lane centre within 0.6 m in the closed-loop model

### Requirement: Pure pursuit with speed-dependent look-ahead and latency compensation
Tracking SHALL use pure pursuit with the rear axle as reference point: the pose is predicted `latency_s` ahead with the measured speed and yaw rate, the look-ahead distance is clamp(v * `lookahead_time_s`, `lookahead_min_m`, `lookahead_max_m`), the curvature is 2 y / L^2 limited to 1 / `min_turning_radius_m`, and the speed comes from the trajectory's profile at the position where the command takes effect (`speed_latency_s`, negative = `latency_s`). The control period used for the prediction and the stop SHALL be measured from the times of the controller's calls on the node's clock. The output SHALL be a speed and an angular command in the rover's base frame: by `angular_output` either the yaw rate v * curvature (`yaw_rate`, default) or atan(`wheel_base_m` * curvature) / `steering_per_angular_command` (`steering`) for a drive that turns the angular command into a fixed steering angle whatever the speed.

#### Scenario: Latency compensation at the stop
- **WHEN** the plant has 0.10 s dead time and 0.15 s lag on speed and `latency_s` is 0.25 s
- **THEN** the rover SHALL stop within 3 cm of the path end in the closed-loop model, where without compensation it overshoots by about 12 cm

#### Scenario: Look-ahead grows with speed
- **WHEN** the measured speed rises
- **THEN** the look-ahead distance SHALL grow in proportion, within its minimum and maximum

#### Scenario: Drive with a fixed steering angle per unit of command
- **WHEN** `angular_output` is `steering` and the drive steers by a fixed angle per unit of angular command (PX4 RoverManual)
- **THEN** the angular command SHALL be the steering angle for the wanted curvature divided by `steering_per_angular_command`, independent of the speed

### Requirement: Speeds the drive can follow
A commanded speed SHALL be either 0 or at least `min_speed_mps`, and never negative. A rover heading more than `max_heading_error_rad` away from the path, or farther than `max_distance_from_path_m` from it, SHALL get a no-valid-control error instead of a command; reversing SHALL be left to other controllers.

#### Scenario: Stopping at the end
- **WHEN** the rover approaches the end of the path
- **THEN** the commanded speed SHALL step from at least `min_speed_mps` to 0, with no value in between

#### Scenario: Rover facing backwards
- **WHEN** the rover faces against the path direction
- **THEN** the plugin SHALL report that no valid control exists and command no motion

### Requirement: Lane tracking accuracy in the closed-loop model
In the package's closed-loop test (kinematic bicycle at the rear axle; speed and steering each with 0.10 s dead time and 0.15 s lag; pose noise of a few millimetres; paths as the route server sends them) with the default parameters, the sideways error from the true lane centre SHALL be at most 2 cm (95 %) on straights and 4 cm (95 %) in turns, at most 6 cm anywhere, and the stop SHALL be within 3 cm of the path end; the commanded curvature SHALL never exceed the limit.

#### Scenario: Hall lap and junction turns
- **WHEN** the closed-loop test drives the forward loop lap and both junction turn sequences (radius 0.70 m and 1.10 m) with three noise seeds
- **THEN** every run SHALL meet the targets above

#### Scenario: Offset start on a straight
- **WHEN** the rover starts 0.10 m beside the lane and 10 degrees off its heading
- **THEN** after the first capture (error below 2 cm) the straight SHALL meet the targets above

### Requirement: Trajectory and look-ahead for people
The plugin SHALL publish the held trajectory as `nav_msgs/Path` on `optimal_trajectory` in the path's frame (the topic the Control Center's ego view reads) and the look-ahead point as a `visualization_msgs/Marker`, every control cycle.

#### Scenario: Ego view
- **WHEN** the plugin drives a lane route
- **THEN** `/optimal_trajectory` SHALL carry the trajectory ahead of the rover, at least 1 m long and at most 100 poses

### Requirement: Lane controller beside MPPI
The lane controller SHALL be loadable in the controller server beside MPPI under the id `FollowLane`, selected by the launch argument `lane_controller` (`mppi` or `frenet`, default `frenet`) of `ackermann_nav2_bringup`'s `nav2_bringup.launch.py`, passed through `robot_bringup.launch.py` and `scripts/start_sim_session.sh --lane-controller`. With `mppi` the launch SHALL start the same nodes with the same parameter files and behaviour trees as before the argument existed. With `frenet` and a course with lanes, the lane behaviour tree SHALL drive with `FollowLane` and a goal checker `lane_goal_checker` (0.10 m, 0.35 rad), and every other tree SHALL keep MPPI with the general goal checker; the package's tree files SHALL stay unchanged, and a tree without the expected nodes SHALL stop the launch.

#### Scenario: Default launch
- **WHEN** the stack starts without the new launch argument and without a route graph
- **THEN** every behaviour tree SHALL use MPPI as before and the controller server SHALL get the same parameters as before

#### Scenario: Default launch on a course with lanes
- **WHEN** the stack starts without the new launch argument and with a route graph
- **THEN** the lane tree SHALL drive with `FollowLane`

#### Scenario: Lane controller selected
- **WHEN** the launch argument selects the lane controller and a lane goal is sent
- **THEN** the lane tree SHALL follow the route with `FollowLane` and stop within 10 cm of the route end in the simulator

#### Scenario: Lane goals in the simulator
- **WHEN** the simulator session drives start, goal_cross, goal_east and goal_bays with `--lane-controller frenet` and lane markings on
- **THEN** every goal SHALL be reached forward only, the lane deviation (95 %) SHALL be at most 3 cm on straights, 5 cm in curves and 6 cm at junctions, at most 10 cm anywhere, and each drive SHALL take at most 20 % longer than with MPPI

### Requirement: Lane borrowing is off by default
The lane controller `FollowLane` SHALL pass a blocked lane through the oncoming lane only when its parameter `lane_borrow` is true; the package default SHALL be false. With `lane_borrow` false the planner SHALL sample only `lateral_end_offsets_m`, SHALL check no planning clearance and SHALL behave exactly as without this change.

#### Scenario: Package defaults
- **WHEN** the plugin is configured with no parameters set
- **THEN** `lane_borrow` SHALL be false and every earlier closed-loop and plugin test SHALL give the same lane, stop and curvature numbers as before

### Requirement: End offsets sampled across a lane corridor
With `lane_borrow` true and the lane geometry known, every plan SHALL sample end offsets k * `lateral_sample_step_m` (0.05 m) for every k whose offset keeps the body outline, parallel to the reference at the rover's station, inside the corridor, each with every horizon from `horizon_min_s` to `horizon_max_s`. The corridor SHALL bound every corner of the body outline (front `outline_front_m`, rear `outline_rear_m`, half width `outline_half_width_m` from base_link) by the inner faces of the painted lines less `line_margin_m`: on the own lane's outer side its edge line, on the oncoming side the centre line, or where borrowing is allowed the oncoming lane's edge line. The corners SHALL be checked at every checked pose of a candidate. When borrowing is allowed and no grid end offset that ends outside the own lane is valid, the plan SHALL also try end offsets every `lateral_fine_step_m` (0.005 m; 0 turns this off) in the two grid cells beside the outermost grid offset on the oncoming side, with the same checks as the grid's; where a grid move-out is valid the plan SHALL be the grid's.

#### Scenario: A window between grid points
- **WHEN** the valid end offsets of a move-out lie only between two grid points (the band free from 0.43 m, the corridor up to 0.445 m)
- **THEN** the plan SHALL move out to an end offset off the grid inside that window, and with `lateral_fine_step_m` 0 it SHALL stop for the obstacle

#### Scenario: Hall lanes on a straight
- **WHEN** the lanes are 0.40 m wide with 0.02 m lines and the oncoming lane is on the left
- **THEN** base_link's offsets SHALL lie between -0.083 m and +0.083 m in the own lane and up to +0.483 m with borrowing, and a plan SHALL have 11 end offsets times 13 horizons

#### Scenario: Corner model on the half circles
- **WHEN** the corners of the body are placed along the hall lap's reference line
- **THEN** their offsets SHALL be within 0.1 mm of the exact projection on the half circles

### Requirement: Only as far as needed
Candidates SHALL be walked in this order: the smallest |end offset| first, at equal |end offset| the one away from the oncoming lane, then the lowest cost. A candidate SHALL be valid when it is within the curvature and lateral acceleration limits (with its own curvature), free of contact with the costmap's footprint over `collision_check_length_m`, and inside the corridor. The first valid candidate that keeps the planning clearance at every checked pose SHALL be chosen; if every valid candidate has a pose inside the clearance, the valid candidate with the fewest such poses SHALL be chosen, the first in walk order among equals. A candidate from inside the own lane to an end offset inside it SHALL keep the body inside the own lane. Where none of the candidates to one end offset is within the limits and they keep the rover in its lane (no move-out, not the way back during a borrow), the least violating of them SHALL count as within the limits, as the plan without borrowing takes it. Every candidate SHALL have the lateral length of the plan without borrowing (the distance the speed profile covers in its horizon, at most the horizon times `lateral_length_speed_mps` when that is set, at least `min_lateral_length_m`). If no candidate is valid, the plan SHALL be the one without borrowing, including its stop `obstacle_stop_margin_m` before the first contact, with the road check of the requirement "A borrow never leaves the road"; during a borrow the held trajectory rule of that requirement SHALL apply instead.

#### Scenario: Free lane
- **WHEN** nothing blocks the lane and the rover follows the hall's routes with borrowing on, at the rover's speed or with the simulator's speed file (2.0 m/s)
- **THEN** every plan SHALL end on the lane centre and the lane deviation SHALL equal the deviation without borrowing within 1 mm

#### Scenario: Offset held by the cost alone
- **WHEN** the rover is 0.05 m beside the lane centre with no obstacle
- **THEN** the plan SHALL return to the lane centre, although with the cost alone holding 0.05 m is cheaper

#### Scenario: Box in the own lane
- **WHEN** a 0.20 x 0.20 m box is centred in the own lane on a half circle of the hall, the oncoming lane is free and the costmap holds the box from the start (no view rule)
- **THEN** the rover SHALL pass it with base_link at most one grid step beyond the first offset at which the footprint grown by the planning clearance clears the box, its footprint SHALL never enter a lethal cell, its body SHALL never cross the oncoming lane's edge line, and it SHALL return to within 0.02 m of the lane centre and reach the goal

#### Scenario: Box beside the lane, room in the own lane
- **WHEN** a box stands beside the own lane so that an offset inside the own lane clears it with the planning clearance
- **THEN** the rover SHALL pass it with an offset inside its own lane, without a borrow, and never cross the centre line

#### Scenario: Box beside the lane, no room in the own lane
- **WHEN** every offset inside the own lane touches a box that stands beside it
- **THEN** the rover SHALL move into the oncoming lane only after the confirmation time and pass the box with its footprint outside every lethal cell

#### Scenario: Box in the own lane at the simulator's speed
- **WHEN** the controller has the simulator's speed file (2.0 m/s, checked length 2.2 m) and a box in the own lane on a straight or a half circle is in the costmap from the start
- **THEN** the rover SHALL pass it as at the rover's speed: no lethal cell entered, the body on the road, back in its lane and at the goal

#### Scenario: Both lanes blocked
- **WHEN** boxes block both lanes and `borrow_wait_gap_m` is 0
- **THEN** the rover SHALL stop before them without touching them, where it stops without borrowing (within one control cycle's travel at the lowest speed plus 1 cm, plus one check step with the simulator's speed file), and never move out of its lane; with the default gap it SHALL stop at the wait point instead (see "With the own lane blocked and no pass possible, the rover waits where a pass can still start")

#### Scenario: Footprint already in contact
- **WHEN** the costmap's footprint at the rover's pose already touches a lethal cell in its lane
- **THEN** the rover SHALL not move and SHALL not move out of its lane

### Requirement: Planning clearance
With `lane_borrow` true, every candidate pose SHALL also be checked with the costmap's footprint grown by `pass_clearance_m` (default 0.10 m): for a polygon the footprint padded by it (Nav2's `padFootprint`), for a circular footprint the radius plus the clearance. The clearance SHALL rank the candidates that are free of contact; it SHALL not count when deciding whether the own lane is blocked, and the re-check of the held trajectory and the obstacle stop SHALL use the plain footprint. During a borrow (borrowing allowed and the body outside the own lane), a candidate that ends in the own lane (the way back) SHALL be valid only if it keeps the clearance at every checked pose; a way back inside the clearance SHALL be refused and not ranked, so that the held trajectory rule of the requirement "A borrow never leaves the road" applies when nothing valid remains. The same SHALL hold for a move out of the own lane (a candidate that starts inside the own lane and ends outside it): one with a pose inside the clearance SHALL be refused and not ranked, so that a box that leaves room for a pass only inside the clearance is stopped for in the own lane. A negative `pass_clearance_m` SHALL be refused at configure.

#### Scenario: Clearance ranks the candidates
- **WHEN** the lane centre is free of contact but inside the clearance of a box beside it, and an offset of 0.05 m keeps the clearance
- **THEN** the plan SHALL end 0.05 m from the lane centre, and without the clearance it SHALL end on the lane centre

#### Scenario: Way back inside the clearance
- **WHEN** during a borrow a way back into the own lane is free of contact but has a pose inside the clearance
- **THEN** it SHALL not be taken; a way back to another end offset that keeps the clearance SHALL be taken where one exists, otherwise a candidate that stays outside the own lane; with the rover in its own lane and no borrow, the candidate with the fewest poses inside the clearance SHALL still be taken

#### Scenario: Move out inside the clearance
- **WHEN** the rover is in its own lane before a box and every move out past it has a pose inside the clearance
- **THEN** no move out SHALL be taken and the plan SHALL be the own lane's obstacle stop; with the clearance of the costmap's footprint and room enough, the move out that keeps it SHALL be taken

#### Scenario: Second box in the oncoming lane during a borrow
- **WHEN** a second box appears in the oncoming lane 0.8 m beyond the box being passed, where ways back between them fit only inside the clearance at first
- **THEN** the rover SHALL not go back inside the clearance, SHALL touch neither box with the costmap's footprint or its body, and SHALL keep its body on the road

#### Scenario: Default covers the tracking error
- **WHEN** the passes are driven in the closed loop at control periods 0.025, 0.037, 0.05 and 0.1 s
- **THEN** one costmap cell (0.05 m, so that a held pass survives the obstacle's picture growing by one cell) plus the largest tracking error of the footprint's vertices during a pass plus the most the footprint can cut between two check poses 0.05 m apart (at the curvature limit), rounded up to a full centimetre, SHALL not exceed the default `pass_clearance_m`

#### Scenario: The obstacle's picture grows by one cell during a pass
- **WHEN** a box in the own lane is being passed on a straight or on the forward lane's half circle and its picture in the costmap grows by one cell on every side at any time from the borrow's start on, at the rover's settings and the simulator's profile
- **THEN** the pass SHALL be completed without being given up, and neither the costmap's footprint nor the body SHALL touch the grown picture

### Requirement: One collision shape for the whole stack
Both costmaps SHALL use the body's outline from base_link (front 0.237 m, rear 0.066 m, half width 0.108 m since 2026-12-17, 0.087 m before; the outline `FollowLane`'s corridor uses) as `footprint`, grown by `footprint_padding` (0.05 m) on every side, in every Nav2 parameter file of the stack (`nav2_params.yaml`, `nav2_params_rpp.yaml`), and SHALL set no `robot_radius`. `FollowLane`'s contact and band checks, the collision monitor's footprint approach and the behaviours SHALL take that footprint from the local costmap (directly or through `published_footprint`). `FollowLane` SHALL warn once at configure when the costmap's unpadded footprint is not the outline its corridor uses, or is a circle.

#### Scenario: The parameter files
- **WHEN** the local and the global costmap of both parameter files are read
- **THEN** each SHALL have the outline as its footprint and the same padding, and none SHALL have `robot_radius`

#### Scenario: A parked car beside the lane
- **WHEN** a 0.30 x 0.20 m box stands beside the own lane with its side 0.26 m from the lane centre, at every alignment of the box against the costmap's cells, at the rover's settings and the simulator's profile, with lane borrowing off or on
- **THEN** the rover SHALL drive by without planning a stop and without a borrow

### Requirement: No borrowing near junctions and the goal
The oncoming lane SHALL not be used on the stations of a path that lie in a no-borrow zone (polygons in `no_borrow_zones`, frame `no_borrow_zones_frame`), widened by `borrow_zone_margin_m` along the path at both ends, nor on the last `no_borrow_before_path_end_m` of the path. A candidate that moves out of the own lane SHALL be inside the corridor from its start to the end of the checked length plus its own lateral length, with its end offset held beyond its lateral length, or to the path end if that is nearer. A path in another frame than the zones SHALL be driven without borrowing, with a warning. Without zones or without lane geometry the controller SHALL warn at configure and not borrow.

#### Scenario: Box in a junction zone
- **WHEN** a box blocks the own lane inside junction J1's zone of the hall
- **THEN** the rover SHALL stop before it and keep its body inside its own lane

#### Scenario: Box shortly before a zone
- **WHEN** a 0.2 m box in the own lane ends 0.8 m before a junction zone
- **THEN** the rover SHALL stop before it inside its own lane without moving out

#### Scenario: Box near the goal
- **WHEN** a box blocks the own lane within the last 1.0 m before the path end
- **THEN** the rover SHALL stop before it without borrowing

#### Scenario: Zones in another frame
- **WHEN** the path is in `course` and the zones are given in `map`
- **THEN** the rover SHALL stop before a box in its lane and stay in its lane

### Requirement: A borrow needs a confirmed block
A borrow SHALL start only after the own lane has been blocked in every plan for at least `borrow_confirm_s` (1.0 s on the node clock) with the first contact within `borrow_confirm_station_tolerance_m` (0.15 m) of the same path station; blocked means no candidate inside the own lane is free of contact. A plan with the own lane free, or a first contact that moved by more than the tolerance, SHALL restart the count. Until then the rover SHALL brake for the stop point as without borrowing, slowed as the requirement on speed says. A started borrow SHALL go on as long as it is needed; returning to the own lane SHALL need no confirmation.

#### Scenario: Short-lived obstacle
- **WHEN** a lethal cell blocks the own lane for less than `borrow_confirm_s`
- **THEN** base_link SHALL never leave the own lane's corridor

#### Scenario: Obstacle jumping between stations
- **WHEN** the first contact jumps between stations more than the tolerance apart
- **THEN** no borrow SHALL start

#### Scenario: Confirmation time in the plugin
- **WHEN** a box blocks the lane ahead of a rover standing still
- **THEN** the plugin SHALL command no turn before 0.95 s and SHALL start the move-out after the confirmation time

### Requirement: Slow outside the own lane and while it is blocked
Every trajectory that leaves the own lane, and the way back during a borrow, SHALL have a speed profile capped at `borrow_max_speed_mps` (default 0.50 m/s) that brakes down to it from the start speed within the maximum deceleration, and the body SHALL be outside the own lane only where the speed is down to that cap. The lateral acceleration check SHALL use the candidate's own curvature. From the first plan that finds the own lane blocked, and for as long as the block lasts, the plan's speed profile SHALL be capped at the smaller of the target speed and `borrow_max_speed_mps`, braking down to it from the start speed at the maximum deceleration.

#### Scenario: Blocked lane at the simulator's speed
- **WHEN** a plan starts at 2.0 m/s (deceleration 3.0 m/s^2) and a box blocks the own lane 2.0 m ahead
- **THEN** the planned speed SHALL be at most 1.0 m/s 0.5 m ahead and at most the pass speed (0.50 m/s) 1.0 m ahead, never above the braking curve, and the stop point SHALL be the one without borrowing

#### Scenario: Move outs at the pass speed
- **WHEN** the move outs to the pass offsets (0.35 to 0.45 m) are checked at 0.50 m/s with the simulator file's lateral lengths, on a straight and on both half circles of the hall
- **THEN** the same lateral lengths SHALL be within the limits as at 0.30 m/s (the lateral acceleration limit SHALL not refuse a move out within the share of the curvature limit)

### Requirement: A borrow never leaves the road
With `lane_borrow` true no trajectory that is executed SHALL take the body further out of the corridor with borrowing allowed (the road) than it is at the plan's start. (a) A candidate that moves out of the own lane (starts in it, ends outside it) SHALL be valid only if its curvature stays within `borrow_move_out_curvature_share` (default 0.8, in (0, 1]) of the curvature limit; a box that leaves less room SHALL be stopped for in the own lane. (b) During a borrow, when the plan finds no valid candidate, the held trajectory SHALL stay the plan if it is free of contact and inside the road at every checked pose over `collision_check_length_m` from base_link's station, the poses taken where its plan checked them (from its start, every check step); otherwise the rover SHALL stop on it `obstacle_stop_margin_m` before the first pose that is not, at most at `borrow_max_speed_mps`. (c) Whenever the plan without borrowing is used with lane borrowing enabled, a pose further out of the road than at the start SHALL count as a collision; if every candidate has one, the rover SHALL stop before it as before an obstacle, and that stop SHALL not count as a blocked own lane.

#### Scenario: Boxes that appear late
- **WHEN** a box appears in the own lane on a straight at any distance from 0.5 m to 2.0 m (rover settings) or 2.5 m (simulator's speed file) before its face, at control periods 0.025, 0.037, 0.05 and 0.1 s
- **THEN** no body corner SHALL cross the road's lines, and the rover SHALL touch the box (with its body or the costmap's footprint) only where it also touches it without borrowing

#### Scenario: Room for a move-out
- **WHEN** the rover stands at its obstacle stop before a box in its lane
- **THEN** no move-out SHALL be planned from there

#### Scenario: Both lanes blocked during a borrow
- **WHEN** a second box appears in the oncoming lane 0.3 m beyond a box the rover is moving out around
- **THEN** the rover SHALL stop on its held trajectory before the second box without touching either box and with its body on the road

#### Scenario: Rover at the road's edge heading out
- **WHEN** the rover's body is already beyond the corridor at the own lane's edge line and every candidate of the plan without borrowing goes further out
- **THEN** the plan SHALL stop where the rover stands, marked as a stop for the road's edge and not as a blocked lane

### Requirement: A pass leaves the own lane only once the oncoming lane beside the obstacle has been seen
The view rule SHALL be on by default with lane borrowing: the default of `borrow_view_scan_topic` SHALL be `/scan`, and the empty string SHALL switch the rule off (unseen space then counts as free). With `lane_borrow` true and `borrow_view_scan_topic` set, the controller SHALL keep a memory of the space the scan has seen: a grid in the local costmap's frame and cell size holding for each cell the time it was last seen; every scan SHALL mark the cells along each ray from the sensor up to the ray's range, at most `borrow_view_max_range_m` (default 2.5 m), with the sensor's pose from TF at the scan's stamp (a scan without a transform SHALL mark nothing); NaN, -inf and returns nearer than the scan's minimum range SHALL mark nothing, +inf SHALL mark up to the maximum, the cell of a hit SHALL count as seen and nothing behind it; the cells under the costmap footprint's area where the rover stood when the scan was taken SHALL count as seen; a cell SHALL count as seen for `borrow_view_memory_s` (default 150 s, at least `borrow_wait_limit_s`: a shorter memory SHALL be warned about at configure). A pose SHALL be in view when every cell whose square overlaps the area of the costmap footprint (the padded polygon at the pose's heading; inside as well as along its edges, a cell it only touches not) at that pose counts as seen. The stretch of a move out SHALL be every checked pose of it whose body is outside the own lane, from its start up to the own lane's first contact plus `borrow_view_beyond_contact_m` (default 0.29 m, the footprint's front). The planner's choice SHALL not depend on the view. If the stretch of the chosen move out is in view, the pass SHALL run without a stop; if not, the same trajectory SHALL be taken with its speed profile stopping at the commit point, the last station at which the stopped body is still inside the own lane less `borrow_view_stop_margin_m` (default 0.0 m), built like an obstacle stop. While the view is missing, the held stretch SHALL be checked against the seen space every cycle and every move out planned meanwhile SHALL be checked; once the stretch is in view a re-plan SHALL follow at once and the pass SHALL go on with its normal profile, and a pass past this check SHALL not be checked again. A rover at the commit point SHALL stand there while the lane stays blocked and the stretch is not in view, with one INFO line, throttled. Nonsense values of the parameters SHALL be refused at configure.

#### Scenario: Stretch seen on the approach
- **WHEN** the view rule is on and one box blocks the own lane on a straight or on either lane's half circle, the costmap and the seen space fed by the same camera model (near limit 0.15 m or 0.30 m), at the rover's settings or the simulator's profile and control periods 0.025 to 0.1 s
- **THEN** the rover SHALL pass in every run, and where the stretch was seen before the move out the commanded speed SHALL never be 0 between the confirmation and the end of the pass

#### Scenario: The oncoming lane never seen
- **WHEN** the view rule is on and the camera cannot see the oncoming lane beside the box
- **THEN** the rover SHALL stand at the commit point for 30 s of model time with its body inside the own lane, without creeping, and the waiting state SHALL be set

#### Scenario: The view comes late
- **WHEN** the camera cannot see the oncoming lane beside the box until the rover has stood at the commit point for 3 s, and then can
- **THEN** the rover SHALL stand, then pass, without contact and on the road

#### Scenario: Both lanes blocked, the oncoming box seen late
- **WHEN** the view rule is on and boxes block both lanes side by side on the east half circle, with the nominal camera or one that sees the oncoming box only after the confirmation
- **THEN** no body corner SHALL cross the centre line, nothing SHALL be touched, and the rover SHALL end stopped before its box (the pass given up, or no move out)

#### Scenario: Box on the forward lane's half circle
- **WHEN** the view rule is on and a box blocks the forward lane at the middle of a hall half circle (a left curve; the space beside the box lies at the edge of the camera's view)
- **THEN** the rover SHALL pass in every run, the stretch coming into view on the way to the commit point, never touching the box or leaving the road

#### Scenario: Plugin with scans
- **WHEN** the view rule is on and the plugin drives past a box with a real costmap and no scan, or scans that do not cover the oncoming lane beside the box
- **THEN** the rover SHALL stop at the lane edge before the box with its body inside the own lane and log that it waits at the lane edge; with the camera's scans it SHALL pass

### Requirement: A pass blocked before the body left the lane is given up
During a borrow, when no candidate is valid, the held trajectory rule (b) of "A borrow never leaves the road" SHALL be applied first: a held pass trajectory that is free of contact and inside the road SHALL stay the plan whatever the re-plan found, also while the body is still inside the own lane. Only when the held trajectory is blocked (a pose in contact or out of the road over the checked length) and the body (the corridor's own-lane test on the measured pose) is still inside the own lane SHALL the pass be given up: the borrow SHALL end, the plan SHALL be the own lane's (its obstacle stop at no more than `borrow_max_speed_mps`), and a new pass SHALL need a new confirmation; this SHALL also end a wait for the view at the commit point. One INFO line SHALL say that the pass was given up and name what blocked it (an obstacle or the corridor's edge) and where. With the body already outside the own lane rule (b) SHALL apply unchanged.

#### Scenario: Box appears in the oncoming lane as the move out starts
- **WHEN** a box appears in the oncoming lane beside the box being passed in the cycle the move out starts
- **THEN** the pass SHALL be given up, the body SHALL never leave the own lane, the rover SHALL stop before the first box without touching either, within one check step plus one control cycle's travel plus 1 cm of where it stops without lane borrowing, and no new pass SHALL start

#### Scenario: Body already outside
- **WHEN** a second box appears in the oncoming lane while the body is already outside the own lane
- **THEN** the pass SHALL not be given up and the rover SHALL stop on its held trajectory as before

#### Scenario: Re-plan without a valid candidate while the held pass is free
- **WHEN** a box seen late (1.15 m before its near face at the rover's settings, 1.70 m at the simulator's speed file) is passed, and a re-plan during the move out, with the body still in the own lane, finds no valid candidate while the held pass trajectory is free
- **THEN** the pass SHALL not be given up; every run of the late-box sweep (gaps 1.2 m to 2.2 m, the straight and both half circles, both settings, four control periods, three seeds) SHALL either complete its pass without contact or stop in its own lane, and no run SHALL end standing with a body corner beyond the centre line's inner face

### Requirement: With the own lane blocked and no pass possible, the rover waits where a pass can still start
With `lane_borrow` true, when a plan finds the own lane blocked by an obstacle (not by the road's edge), no pass is possible now (the plan with the oncoming lane allowed finds no valid candidate: the confirming plan once the block is confirmed, before that an extra plan from the rover's state with its speed capped at `borrow_max_speed_mps`) and borrowing is allowed at every station from the wait point over `collision_check_length_m`, the controller SHALL stop at the wait point, `borrow_wait_gap_m` (default 0.85 m: the room a pass needs from standstill in the closed loop, 0.80 m, plus one costmap cell) before the station at which the costmap footprint first touches the blockage on the own lane's stop plan, instead of `obstacle_stop_margin_m` before it, if it can still stop there at `max_decel_mps2`, or at most one costmap cell past it (it then stops at the nearest station it can); otherwise it SHALL stop as before. Once taken, the rover SHALL wait there until a pass starts or the own lane is free; it SHALL never back up for it and SHALL not move closer than the wait point while waiting: a wait point that moves back SHALL not be followed, one that moves on by at least 0.8 of the costmap's cell SHALL be. A pass that becomes possible SHALL start from there (from standstill). Where borrowing is not allowed, with `lane_borrow` false and with `borrow_wait_gap_m` 0, the stop SHALL be as before. One INFO line SHALL say when the rover takes the wait point and one when it goes on. A negative gap SHALL be refused at configure.

#### Scenario: Both lanes blocked, the oncoming lane clears
- **WHEN** boxes block both lanes on a straight or a hall half circle and the oncoming box is taken away after the rover has stood 5 s, the costmap holding the boxes, at the rover's settings or the simulator's profile and control periods 0.025 to 0.1 s
- **THEN** the rover SHALL stand at the wait point with its body in its lane, then pass from there without contact, on the road, and come back into its lane; with `borrow_wait_gap_m` 0 it SHALL stand where it stopped before and not pass

#### Scenario: Both lanes stay blocked
- **WHEN** nothing is taken away
- **THEN** the rover SHALL stand at the wait point for 60 s, its body in its lane, without creeping and without a move out

#### Scenario: The own lane clears
- **WHEN** the box in the own lane is taken away while the rover waits
- **THEN** the rover SHALL drive on in its lane

#### Scenario: A pass is possible
- **WHEN** one box blocks the own lane and the oncoming lane is free (with or without the view rule)
- **THEN** the wait point SHALL never be taken and the pass SHALL be as before

#### Scenario: No borrowing at the place
- **WHEN** the blockage is in a no-borrow zone or near the goal
- **THEN** the rover SHALL stop where it stops without borrowing

#### Scenario: The wait point lies just behind the rover
- **WHEN** a blockage becomes the first contact while the wait point for it lies at most one costmap cell behind the nearest station the rover can stop at
- **THEN** the rover SHALL stop at that nearest station and wait there; with the wait point more than one cell behind it SHALL stop as before

### Requirement: The wait before a blocked lane holds
With `lane_borrow` true the rover SHALL never drive past a wait point without a confirmed pass or a free own lane. While the own lane is blocked and the block is not confirmed yet, the approach SHALL stop at the wait point (where borrowing is allowed there and the rover can still stop there, as for the wait), also when a pass looks possible; once the block is confirmed a pass SHALL start from where the rover is. What the controller knows about a blockage (its place in the path's frame, since when it is blocked there, whether the rover waits for it, since when it stands there and where it is held) SHALL outlive the path and the controller server's reset after a goal: the first cycle on a new path SHALL take it over when its place lies on the new path (within a quarter of the lane width, heading the same way, ahead of the rover) and a plan found it there at most `borrow_block_memory_s` (default 30 s) ago, and SHALL drop it otherwise; a path in another frame SHALL drop it. While the rover stands held at a wait point or at the lane edge for the view, the wait SHALL count as progress for the lane trees' progress check (Nav2's rule otherwise, `lane_progress_checker`, `frenet_pursuit_controller::LaneWaitProgressChecker`) for at most `borrow_wait_limit_s` (default 120 s); beyond it the controller SHALL end the goal with FOLLOW_PATH error 107 and a message that says in plain words that the lane has been blocked for that long, the rover standing; the lane trees SHALL not retry it. With `borrow_wait_limit_s` 0 a wait SHALL not count as progress and the controller SHALL end nothing. Goals outside the lanes SHALL keep Nav2's own progress checker. Negative values SHALL be refused at configure.

#### Scenario: Nav2's progress check while the rover waits
- **WHEN** both lanes are blocked, the rover waits at the wait point, Nav2's progress check (0.5 m in 10 s) runs around the controller and the oncoming box is taken away 20 s after the stop, on a straight or a hall half circle, at the rover's settings or the simulator's profile and control periods 0.025 to 0.1 s
- **THEN** the progress check SHALL never fail, the rover SHALL not move past the wait point, and the pass SHALL start from the wait point after the box went and complete

#### Scenario: The path sent again during the wait
- **WHEN** the route is sent again 3 s into the wait (after the server's reset and 5 s of nothing, or without them) and the oncoming box is taken away 12 s after the stop
- **THEN** the new path SHALL take the known block over, the rover SHALL stay at the wait point, and the pass SHALL start from there

#### Scenario: The wait limit
- **WHEN** both lanes stay blocked and the limit is 20 s
- **THEN** the wait SHALL count as progress until the limit and the goal SHALL end at the limit (within half a second) with the rover standing at the wait point, its body in its lane, without a move out

#### Scenario: A long wait ends in a pass with the view rule
- **WHEN** both lanes are blocked on the simulator's geometry (the top straight after J2), the camera model feeds the costmap and the view, and the oncoming box is taken away after 40 s at the wait point, at the rover's settings or the simulator's profile
- **THEN** every run SHALL pass from the wait point within 1 s of the removal, none standing at the lane edge

#### Scenario: What a new path drops
- **WHEN** a new path runs on the oncoming lane, or along the same line the other way, or the block lies behind the rover, or was last found longer ago than `borrow_block_memory_s`
- **THEN** the known block SHALL be dropped and nothing of it applied

#### Scenario: Cases that do not change
- **WHEN** lane borrowing is off, or a box appears nearer than the rover can stop at the wait point, or the goal lies before the wait point, or a box crosses the lane and leaves it
- **THEN** the rover SHALL stop or drive as before; a box that appears where the rover can still stop at the wait point SHALL be stopped for there before the confirmation and passed from there if a pass is possible, never worse than before

#### Scenario: The plugins and the lane trees
- **WHEN** FollowLane and `LaneWaitProgressChecker` are loaded on one node and the rover waits before both lanes blocked longer than `movement_time_allowance`
- **THEN** every progress check SHALL pass, and at `borrow_wait_limit_s` the controller SHALL throw `ControllerTimedOut` with "the lane has been blocked for"; a FollowPath failure 107 SHALL end both lane trees at once without a recovery

### Requirement: Oncoming traffic
With the view rule, a pass SHALL leave the own lane only once the oncoming lane has been seen clear far enough that traffic at `borrow_oncoming_speed_mps` (default 0.5 m/s), not seen yet, cannot reach the rover's front before its body is back in its own lane: D17's stretch lengthened to the estimated back-in-lane station plus that speed times the pass's time from where the body leaves the own lane, the part beyond D17's stretch seen within the last 0.5 s; until then the rover SHALL wait at the commit point as for an unseen stretch, and where that stretch would reach beyond the path's end it SHALL not move out at all and wait before the obstacle in its lane (D18). 0 (`--no-oncoming-traffic`, `oncoming_traffic:=false`) SHALL add no sight beyond D17's stretch; the two commit-point fixes (a stop on a blocked held move out stays at the commit point while the view is pending, and a pass given up on the way to or at the commit point stops there) and the strips act whatever the speed. With lane borrowing and the run-out watch, a track in the oncoming lane whose front closes on the rover SHALL block the oncoming lane from base_link's station to that front, from the track's inner side to the road's edge, in the collision and band tests; the own lane SHALL stay free of it.

#### Scenario: No sight on the hall course
- **WHEN** a box blocks the lane on the hall's straight or half circles, nothing else is there, and oncoming traffic is possible (0.5 m/s)
- **THEN** the rover SHALL wait with its body in its lane and not pass: at the commit point, or before the box without moving out where the sight would reach beyond the path's end

#### Scenario: The lane clears during such a wait
- **WHEN** the rover waits before the box because the sight would reach beyond the path's end and the box is taken away
- **THEN** it SHALL drive on in its lane to the goal, its body in its lane

#### Scenario: No oncoming traffic stated
- **WHEN** the same runs have `borrow_oncoming_speed_mps` 0
- **THEN** they SHALL pass as before D20

#### Scenario: An obstacle longer than the checked length
- **WHEN** the own lane is still blocked at the checked length's end past the first contact and oncoming traffic is possible
- **THEN** no pass SHALL start and the rover SHALL wait in its lane

#### Scenario: Sight far enough
- **WHEN** the camera sees the oncoming lane far enough (a 14 m straight, a box at the kerb, 12 m
  of view)
- **THEN** the rover SHALL pass with oncoming traffic possible

#### Scenario: A car seen closing before the pass
- **WHEN** a car comes towards the rover in the oncoming lane and is seen before the move out
- **THEN** the rover SHALL stay in its lane while the car goes by, at least 0.05 m from it, and with no oncoming traffic assumed beyond it SHALL pass afterwards

#### Scenario: A car out of view when the pass would start
- **WHEN** the car is beyond the camera's range when the rover reaches the box and oncoming traffic is possible
- **THEN** the rover SHALL not leave its lane, and the car SHALL go by at least 0.05 m from it

#### Scenario: A car seen during the move out
- **WHEN** a closing car comes into view while the body is still in its lane
- **THEN** the pass SHALL be given up with the body in its lane

### Requirement: Lane geometry and zones from the course
With a route graph whose course has a lane map and the launch argument `lane_borrow` true, `nav2_bringup.launch.py` SHALL pass `FollowLane` the lane width, the line width, the side of the oncoming lane and the no-borrow zones in the course frame: per junction the through road between its split stations, the side road from the junction to its mouth line, and every connector. Without a lane map the launch SHALL pass none of these. The lane overlay SHALL keep `lane_borrow` false; a launch argument `lane_borrow` of `nav2_bringup.launch.py` (default false), which `robot_bringup.launch.py` SHALL declare and pass through, SHALL set it. With the argument false the controller SHALL get the same parameter sources as without this change (the parameter file and the lane overlay).

#### Scenario: Hall course
- **WHEN** the stack starts with the hall's route graph
- **THEN** `FollowLane` SHALL get lane width 0.40 m, line width 0.02 m, oncoming side left and 12 zones that cover both junctions, their mouths and connectors

#### Scenario: No lane map
- **WHEN** the route graph has no lane map beside it
- **THEN** `FollowLane` SHALL get no lane geometry and no zones, and the launch SHALL say that it does not pass blocked lanes

#### Scenario: Switched on at launch
- **WHEN** the stack starts with a course that has lanes and `lane_borrow:=true`
- **THEN** `FollowLane` SHALL get `lane_borrow` true with the lane geometry, and without the argument it SHALL get only the parameter file and the overlay (`lane_borrow` false), the launch log saying which

### Requirement: Planning time with lateral samples
With 143 candidates the longest control cycle (the confirming one, which plans twice, or a plan that counts the planning clearance of every valid candidate) SHALL fit the control cycle's budget of 100 ms of wall time, in the library and in the plugin with a real costmap. With a free lane a plan SHALL make no more collision checks than without borrowing.

#### Scenario: Both lanes blocked
- **WHEN** a wall blocks both lanes at the distance that costs the most and the borrow is confirmed
- **THEN** the cycle, the own lane's plan included, SHALL take less than 100 ms of CPU time

#### Scenario: Full clearance count
- **WHEN** every valid candidate has a pose inside the planning clearance
- **THEN** the plan SHALL take less than 100 ms of CPU time

### Requirement: Borrowing visible in the log
The plan debug line SHALL include the chosen end offset, the corridor at the rover and, when no candidate kept the planning clearance, the chosen one's poses inside it; one INFO line SHALL report a borrow start (end offset, station) and one the return to the own lane, each throttled.

#### Scenario: Pass
- **WHEN** the rover passes a box through the oncoming lane
- **THEN** the log SHALL show one line when the borrow starts and one when the rover is back in its lane

### Requirement: An object that goes blind close in front of the camera keeps blocking
Nav2 (`nav2_bringup.launch.py`, every profile, composed and not) SHALL run `blind_zone_hold`,
which reads `/scan` and publishes, for every scan, `/scan_blind_zone_hold`: a LaserScan with the
scan's header, angles and range limits that carries a range only on held rays and NaN elsewhere.
A ray SHALL start being held when it turns blind (NaN, -inf or below range_min) and its last valid
reading, at most `start_window_s` (0.20 s) before, was nearer than `near_distance_m` (0.40 m) along
the camera's axis; it SHALL be held at that reading. A blind ray within `join_gap_deg` (0.5 deg) of
a held ray that turned blind no earlier than `start_window_s` before that ray's run started SHALL
be held at the neighbour's range. A ray that was blind before SHALL NOT be held. A held ray SHALL be
released as soon as it reads a valid range or +inf. A run held longer than `hold_timeout_s` (30 s)
SHALL be released with a WARN naming its bearings and the time. Both costmaps' obstacle layers
SHALL take `/scan_blind_zone_hold` as a marking-only source beside `/scan`, and the collision
monitor SHALL take it as a second scan source. `/scan` SHALL NOT be changed. With `enabled` false
nothing SHALL be held and the node SHALL keep publishing.

#### Scenario: A walker moves on inside the blind zone
- **WHEN** a walker seen 0.32 m in front of the camera turns blind and moves sideways while its rays stay blind
- **THEN** its bearings SHALL be held at about 0.32 m, the held bearings SHALL follow it, and the bearings it has left SHALL be released as the camera sees them again

#### Scenario: Natural NaN is not an obstacle
- **WHEN** rays are NaN from the start (an empty bin, a black surface) or an object 0.6 m away turns NaN
- **THEN** no ray SHALL be held

#### Scenario: Seen again
- **WHEN** a held ray reads a valid range or +inf
- **THEN** it SHALL be released in that scan

#### Scenario: Timeout
- **WHEN** a run's rays stay blind for `hold_timeout_s`
- **THEN** the run SHALL be released with a WARN and its rays SHALL NOT be held again before they read valid

#### Scenario: The node stops
- **WHEN** `/scan_blind_zone_hold` is not published for the collision monitor's `source_timeout`
- **THEN** the collision monitor SHALL stop the rover

### Requirement: The collision monitor limits the speed only
With `monitor_speed_only:=true` (the default of `nav2_bringup.launch.py`, composed and not) the
velocity smoother's output SHALL reach the collision monitor through the steering adapter
(`monitor_steering_adapter`) and the monitor's output SHALL reach `/cmd_vel` through it. Towards
the monitor the adapter SHALL keep `linear.x` and SHALL put into `angular.z` the yaw rate the
rover turns at for the steering command: `v * tan(delta) / wheel_base`, with
`delta = steering_per_command * clamp(u, -max_steering_command, max_steering_command)`, negated
while reversing when the drive mirrors its steering (`reversible_drive`), and 0 at v = 0. Towards
the drive it SHALL keep the monitor's header and `linear.x` and SHALL put into `angular.z` the
newest steering command unchanged, or 0 if that command is older than `steering_timeout_s` (wall
time) or none has arrived. It SHALL publish one message per message received, in both
directions. `wheel_base` and `steering_per_command` SHALL be FollowLane's `wheel_base_m` and
`steering_per_angular_command`. With `monitor_speed_only:=false` the monitor SHALL read
`cmd_vel_smoothed` and write `cmd_vel` itself.

#### Scenario: The monitor slows the rover in a curve
- **WHEN** the monitor scales the speed of a command (v, u) by a ratio r while the rover drives an arc
- **THEN** `/cmd_vel` SHALL carry `r * v` and the steering command `u`, unchanged

#### Scenario: The monitor projects the real curve
- **WHEN** the smoother sends 1.48 m/s with steering command 0.40
- **THEN** the monitor SHALL get 1.48 m/s and a yaw rate of `1.48 * tan(0.36 * 0.40) / 0.174` rad/s, the curvature the drive steers whatever the speed

#### Scenario: Reversing
- **WHEN** the smoother sends a negative speed with a positive steering command and the drive is reversible
- **THEN** the monitor SHALL get a positive (counter-clockwise) yaw rate, as the drive's mirrored steering turns the rover

#### Scenario: Steering command too old
- **WHEN** the monitor publishes while the newest steering command is older than `steering_timeout_s`
- **THEN** `/cmd_vel` SHALL carry the monitor's speed with `angular.z` 0

#### Scenario: Switched off
- **WHEN** Nav2 is launched with `monitor_speed_only:=false`
- **THEN** no adapter SHALL run and the chain SHALL be `cmd_vel_smoothed` -> collision_monitor -> `cmd_vel`

### Requirement: Simulator speed profile
The simulator session SHALL drive lane goals and laps with a speed profile of its own: up to
2.0 m/s, at least 0.30 m/s while moving, at most 3.0 m/s^2 speeding up and braking and 1.0 m/s^2
across. The profile SHALL come from one parameter file loaded last for the controller server and
the velocity smoother, so that it wins over the other files and the launch's drive limits; the
reverse limit SHALL stay. The velocity smoother SHALL pass the profile's speed changes without
reshaping them. `scripts/start_sim_session.sh` SHALL use the profile by default and print it, and
SHALL keep the rover's values with `--rover-speed`.

#### Scenario: Session with the profile
- **WHEN** a simulator session starts without `--rover-speed`
- **THEN** the controller server SHALL get FollowLane 2.0 / 0.30 m/s, 3.0 / 3.0 m/s^2 and
  1.0 m/s^2 across, and the velocity smoother a forward limit of 2.0 m/s with the reverse limit
  of 0.3 m/s

#### Scenario: Session with the rover's values
- **WHEN** a simulator session starts with `--rover-speed`
- **THEN** no simulator-only file or option SHALL be given to Nav2, PX4 SITL or px4_bringup

### Requirement: Simulated drive calibration
With the simulator's speed profile, the simulated drive SHALL settle at 3.85 m/s at full throttle
(`start_px4_sitl.sh --fast-wheels`, custom model only). In a session that drives in RoverManual
(`--drive-mode manual`), RoverManual SHALL be given that full-throttle speed and matching throttle
limits from a calibration file, so that the commanded speed is the one the drive settles at from
0.30 to 3.85 m/s, slower commands above the dead band drive 0.30 m/s, and reversing stays at 0.30
m/s. SITL wheel parameters SHALL be set on every start.

#### Scenario: Commanded speed is driven
- **WHEN** RoverManual gets 2.0 m/s with the simulator's calibration
- **THEN** the throttle SHALL be 2.0 / 3.85 and the simulated wheels SHALL settle at 2.0 m/s

#### Scenario: Start without the option
- **WHEN** PX4 SITL starts without `--fast-wheels` after a start with it
- **THEN** the wheel range SHALL be the airframe's again (full throttle 1.155 m/s)

### Requirement: Rover values unchanged without a speed profile
The launch files SHALL load the simulator's speed profile and drive calibration only when their
arguments name them (`speed_params`, `nav2_speed_params`, `drive_calibration`, all empty by
default). With the arguments empty and the rover's drive mode (`drive_mode` `manual`, the default)
every node SHALL get the parameters it had before, and the rover's boot units SHALL give none of
them. Tests SHALL prove both.

#### Scenario: Rover launch
- **WHEN** Nav2 and px4_bringup start as the rover's boot units start them
- **THEN** FollowLane SHALL keep 0.30 / 0.30 m/s and 0.5 / 0.5 m/s^2, the velocity smoother
  [0.5, 0, 2.0] and +-2.5 m/s^2, and RoverManual 2.0 m/s full throttle, 0.25 / 0.4 / 0.3
  throttle limits and a 0.05 m/s dead band

#### Scenario: Missing profile file
- **WHEN** `speed_params` names a file that does not exist
- **THEN** the launch SHALL fail with an error naming the argument

### Requirement: Control period on the node clock
The lane controller SHALL take its control period from the time between its calls on the node
clock (sim time in a simulation), starting at 1 / controller frequency, because the controller
server paces its loop on wall time. A gap longer than 1 s or a clock running backwards SHALL
start the estimate over, and a standing clock SHALL not change it.

#### Scenario: Simulation slower than real time
- **WHEN** the controller server calls the plugin at 10 Hz wall time in a simulation at a
  real-time factor of 0.25
- **THEN** the controller SHALL use a control period of 0.025 s

#### Scenario: Pause between goals
- **WHEN** no goal runs for 5 s and the next goal starts
- **THEN** the estimate SHALL stay at its value from before the pause

### Requirement: Obstacle stop held
The lane controller SHALL keep its speed command at zero once it has commanded the stop for an
obstacle, while the held plan still stops for an obstacle and its stop point lies less than
`obstacle_restart_distance_m` beyond the stop point of the moment it stopped (at a wait point of
lane borrowing 0.8 of a costmap cell, if that is less). It SHALL drive again when a plan finds the
way free or when the stop point has moved on by at least that distance.

#### Scenario: Stop from 2.0 m/s at a short control period
- **WHEN** the rover brakes from 2.0 m/s for an obstacle at a control period of 0.025 s and comes
  to rest a few millimetres past the stop point
- **THEN** the controller SHALL keep commanding zero and SHALL NOT creep on at the minimum speed

#### Scenario: Obstacle removed
- **WHEN** the rover stands before an obstacle and a later plan finds the lane free
- **THEN** the controller SHALL drive on

### Requirement: Lateral moves and stops at the simulator's speed
The lane planner SHALL be able to limit a candidate's lateral move to the length it has at a set
speed (`lateral_length_speed_mps`), the speed profile SHALL be able to drive a set distance
before every stop at the minimum speed (`stop_approach_m`), and the speed command SHALL be able
to hold over the measured control period (`speed_hold_periods`). All three SHALL default to the
behaviour before this change; the simulator's speed file SHALL set them (0.30 m/s, 0.5 m, 1.0)
and the rover's files SHALL NOT.

#### Scenario: Rover files
- **WHEN** the controller server is started with the rover's parameter files only
- **THEN** every lane drive SHALL give the same commands as before this change

#### Scenario: Simulator speed file
- **WHEN** a lane drive runs at 2.0 m/s with the simulator's speed file
- **THEN** a lateral move SHALL take 0.6 to 2.4 m as at 0.30 m/s, and every stop SHALL be
  commanded from 0.30 m/s

### Requirement: The lane controller stops for an object coming into its path
With `run_out_watch` true the lane controller FollowLane SHALL follow the hits of the scan on
`run_out_scan_topic` that lie beside the band its footprint sweeps (up to `run_out_width_m` outside
it) and ahead of the footprint's front (up to the scan's reach), in the costmap's frame, from scan
to scan. For a group of hits whose gap to the band shrinks at `run_out_min_speed_mps` or more over
at least `run_out_min_time_s`, and that would enter the band no later than `run_out_time_margin_s`
after the rover has passed its station (and within `run_out_horizon_s`), FollowLane SHALL plan its
obstacle stop before a line across the road at the group's station (beyond the path's end, at the
object's front towards the rover), SHALL hold there, and SHALL drive on once the line is gone. A
group of one scan SHALL NOT be counted where the object's end towards the lane may be hidden: where
none of its hits is more than 0.10 m short of the range limit (`run_out_range_m`, or the scan's own
maximum if that is less); where a hit within 0.10 m of that limit lies more than 0.01 m nearer to
the lane than the nearest hit short of it; or where an end of the group that is less than 0.01 m
farther from the lane than that nearest hit lies on the first or last three rays of the field, or
beside a ray that returns something more than 0.10 m nearer, something below the scan's lowest
range, or no value (one ray without a value alone is looked past). A line SHALL stay for
`run_out_hold_s` after its group last qualified. With lane borrowing on, FollowLane SHALL NOT pass a
stop line through the oncoming lane. With lane borrowing on and an oncoming lane known, FollowLane
SHALL also follow over the whole road every group whose gap to the band shrank so, whether or not it
set a line, and SHALL start no pass while such an object ahead reaches beyond the band on the
oncoming side or moves towards that side. The object SHALL be given up when it has left the road,
when it has left the own lane on the side away from the oncoming lane, when base_link has passed it,
or when it stands and has not been seen for `run_out_horizon_s`. The package default of
`run_out_watch` SHALL be false, and with it false FollowLane SHALL behave exactly as without this
change.

#### Scenario: A walker crosses
- **WHEN** a 0.10 m box walks toward the lane at 0.15 m/s from 0.23 m outside the band while the
  rover approaches at 2.0 m/s and the box comes into the scan's range 2.5 m ahead of the camera
- **THEN** FollowLane SHALL command braking before the box is inside the band, SHALL stop
  without touching it, and SHALL drive on after the box has left the band

#### Scenario: A walker crosses while a pass could start
- **WHEN** lane borrowing is on, no oncoming traffic is assumed and a walker comes from the right
  across the lane ahead
- **THEN** no pass SHALL start while the walker is on the road, and the rover SHALL stop for it and
  drive on in its own lane without touching it

#### Scenario: A standing object beside the lane
- **WHEN** the rover drives past a box that stands beside the lane, on a straight and in a curve
- **THEN** no stop line SHALL be set and the speed SHALL equal the speed without the watch

#### Scenario: A correction of the localisation
- **WHEN** the transform from the path's frame to the costmap's frame jumps by 0.03 m between two
  control cycles while a box stands beside the lane
- **THEN** no stop line SHALL be set

#### Scenario: Package defaults
- **WHEN** the plugin is configured with no parameters set
- **THEN** `run_out_watch` SHALL be false, no scan SHALL be subscribed for it, and every earlier
  closed-loop and plugin test SHALL give the same numbers as before

### Requirement: Bay parking is off unless a session asks for it
`nav2_bringup.launch.py` and `robot_bringup.launch.py` SHALL take the argument `bay_parking`
with the default `false`. With it false the behaviour tree file, the planner, controller and
goal checker plugin lists and every Nav2 parameter SHALL be the same as without this change.
With it true the launch SHALL stop with the reason unless a route graph with a lane map is
given, `reversible_drive` is true and `drive_mode` is `speed_rate`. The rover's boot units and
parameter files SHALL NOT set it.

#### Scenario: Default launch
- **WHEN** Nav2 is launched with a route graph and without `bay_parking`
- **THEN** bt_navigator SHALL get the lane tree of today, the planner server SHALL have the
  plugin `GridBased` only and the controller server SHALL have no plugin `ParkPath`

#### Scenario: Switched on with the rover's drive mode
- **WHEN** Nav2 is launched with `bay_parking:=true` and `drive_mode:=manual`
- **THEN** the launch SHALL fail with a message that names the two arguments

### Requirement: The hand-over pose is computed from the bay and its lane
For a goal in a bay the stack SHALL compute the bay's hand-over pose from the course's
`lane_map.json` while it drives the goal: the bay's parked pose projected on the centre line of
the lane beside the bay, then 1.00 m back along that lane for a perpendicular bay or 0.90 m on
for a parallel bay, heading along the lane. A rover that leaves the bay SHALL drive to the same
pose (the exit pose). The stack SHALL NOT need a hand-over pose, exit pose, zone or room of a bay
from the lane map. When the point is off the bay's lane piece or lies in a junction's zone, the
stack SHALL give no hand-over pose, with a reason that names the bay.

Not built: the fields `handover`, `exit`, `zone` and `room` per bay in `lane_map.json`, style
values for the two distances, and a course generator that refuses a course for its hand-over
poses. Why: the pose then has one source, the code that drives it, instead of two that can drift
apart, and a bay without one is refused when a goal asks for it.

#### Scenario: The hall course
- **WHEN** the hand-over poses of the hall course's bays are computed
- **THEN** bay A2 SHALL have the hand-over pose (-0.82, 2.20, 180 deg) and bay P1 one at
  (-1.09, 2.20) on the same lane, each within 0.001 m

#### Scenario: A hand-over point in a junction's zone
- **WHEN** the hand-over point of a bay would lie in a junction's zone
- **THEN** the stack SHALL give no hand-over pose, with a reason that names the bay and the
  junction

### Requirement: A goal inside a bay is a parking goal
With bay parking on, a NavigateToPose goal whose position, in the course frame, lies inside
the polygon of a bay of the lane map SHALL be driven as a parking goal for that bay: its
target SHALL be the bay's parked pose from the lane map, whatever heading the goal carries.
A goal outside every bay SHALL be driven as a lane goal exactly as with bay parking off. The
course position guard of lane goals SHALL apply to parking goals from the goal's acceptance
to its end.

#### Scenario: A goal at the bay's place
- **WHEN** the goal is the place `park_A2`
- **THEN** the stack SHALL treat it as a parking goal for bay A2

#### Scenario: A click inside the bay with another heading
- **WHEN** the goal lies 0.10 m from A2's parked pose inside A2's polygon and heads along the
  lane
- **THEN** the target SHALL be A2's parked pose, heading into the bay

#### Scenario: A lane goal
- **WHEN** the goal is the place `goal_bays` on the lane beside the bays
- **THEN** the route and the path SHALL equal those of the lane tree, and FollowLane SHALL
  drive them with the lane goal checker

#### Scenario: Position not confirmed
- **WHEN** a parking goal is sent while the course position is not confirmed
- **THEN** the goal SHALL fail with error code 91 before any motion

### Requirement: The lane stack drives to the hand-over point
For a parking goal the stack SHALL first drive to the bay's hand-over pose with the lane
route, the lane controller, the lane goal checker and the lane recovery, and SHALL stand
there before a manoeuvre is planned. This phase SHALL be skipped when the rover stands inside
the goal bay.

Not built: skipping this phase when the rover is within 0.20 m of the hand-over pose. Why: only
the functional part was built.

#### Scenario: From the course start to bay A2
- **WHEN** the rover stands at the place `start` and the goal is `park_A2`
- **THEN** the rover SHALL follow the lane route to (-0.82, 2.20), stop within the lane goal
  checker's tolerances, and only then leave the lane centre

### Requirement: The parking manoeuvre is planned once, inside the own lane and the bay
From where the rover stands after the hand-over the stack SHALL plan one path to the bay's parked
pose with a geometric generator of straights and arcs of 0.45 m radius: forward into a
perpendicular bay, with at most one reverse arc before the forward part; in reverse into a
parallel bay, with a forward straight of at most 0.30 m after it. The rover's outline SHALL stay at
least 0.01 m inside the region made of the own lane and the bay along the whole path; the generator
checks this at outline points 0.03 m apart, and between two points the outline was up to 1.4 mm
nearer in ten recorded plans (9.6 mm at the least). Before the
rover leaves the lane the whole path SHALL be checked against the global costmap (Nav2's
`IsPathValid`). The plan SHALL NOT be computed again while it is being driven. Without such a path,
or with an obstacle on it, the rover SHALL NOT leave the lane, and the goal's result SHALL carry
error code 94 and a message that names the bay and the cause.

#### Scenario: Nose in
- **WHEN** the rover stands at A2's hand-over pose with A2 and its neighbours empty
- **THEN** the plan SHALL reach A2's parked pose nose in, with at most one reverse part before
  the forward part, and the rover's outline SHALL stay inside the own lane and A2

#### Scenario: Reverse parallel
- **WHEN** the rover stands at P1's hand-over pose with P1 and P2 empty
- **THEN** the plan SHALL reach P1's parked pose, SHALL contain a reverse segment, and the rover's
  outline SHALL stay inside the own lane and P1

#### Scenario: The goal bay is occupied
- **WHEN** a box stands in A2 and the goal is `park_A2`
- **THEN** the rover SHALL drive to the hand-over pose, SHALL NOT leave the lane, SHALL NOT
  touch the box, and the goal SHALL be aborted with error code 94

### Requirement: A path into or out of a perpendicular bay has room on the controller's costmap
For a perpendicular bay the stack SHALL look at the controller's own (local) costmap once before the
rover leaves the lane or the bay, in two reads 0.1 s apart of which a cell is an obstacle when either
has it, and SHALL take a path only when the collision check of `ParkPath`
(its padded footprint, look-ahead distance, speed and time) stays free on that costmap from every
pose of the path, with the rover on the path and moved off it by every combination of 0 and plus or
minus the allowance across the path and in heading. The allowance SHALL be 0.010 m and 3 deg for the
way into the bay and 0.030 m and 6 deg for the way out. The path planned without a look at the
obstacles SHALL be taken where it keeps the allowance; otherwise, of the generator's paths that keep
it, the one with the most room to the obstacles' cells. The goal SHALL end with error code 94, a
message that names the bay and the cause, and no motion off the lane or out of the bay when
- no path keeps the allowance,
- the costmap gives no answer within 1.0 s, has no usable cells or cannot be placed in the lane
  map's frame, or
- the costmap does not reach over the whole path.
The path into or out of a parallel bay SHALL NOT depend on this rule.

#### Scenario: Free neighbours
- **WHEN** the goal is `park_A2` and no obstacle is near the way into A2
- **THEN** the path SHALL be the one planned without a look at the obstacles

#### Scenario: Another path has the room
- **WHEN** the path planned without a look at the obstacles does not keep the allowance and other
  paths of the generator do
- **THEN** the one of those with the most room to the obstacles' cells SHALL be taken

#### Scenario: No room beside an occupied bay
- **WHEN** a box stands in A3, the goal is `park_A2` and no path into A2 keeps the allowance
- **THEN** the rover SHALL stay on the lane and the goal SHALL end with error code 94 and a message
  that names A2 and says that no path leaves room beside the obstacles

#### Scenario: No room for the way out
- **WHEN** the rover is parked in A2 beside a box in A3, the goal is elsewhere, and no way out keeps
  0.030 m and 6 deg, neither inside the own lane nor over the whole road
- **THEN** the rover SHALL stay in A2 and the goal SHALL end with error code 94

#### Scenario: The controller's costmap cannot be used
- **WHEN** the local costmap gives no answer within 1.0 s, answers with an empty grid or with one
  whose size does not match its data, or there is no transform to its frame
- **THEN** the goal SHALL end with error code 94 and a message that says which, before the rover
  leaves the lane or the bay

#### Scenario: The controller's costmap ends before the bay
- **WHEN** the local costmap does not reach over the whole path into A2
- **THEN** the rover SHALL stay on the lane and the goal SHALL end with error code 94

#### Scenario: Parallel bay
- **WHEN** the goal is `park_P1` and the local costmap gives no answer
- **THEN** the path into P1 SHALL be planned as with a costmap that answers

### Requirement: The manoeuvre is driven slowly with the obstacle checks in the loop
The manoeuvre SHALL be driven by the controller plugin `ParkPath` (Regulated Pure Pursuit,
`allow_reversing` true, `use_collision_detection` true) at no more than 0.30 m/s forward and
in reverse. Its commands SHALL pass the velocity smoother and the collision monitor like
every other command. A collision found by the controller's check on the local costmap SHALL
stop the rover and end the attempt. No costmap SHALL be cleared by a recovery of a parking
goal.

#### Scenario: Speed during the manoeuvre
- **WHEN** a parking manoeuvre is driven
- **THEN** the magnitude of the commanded speed on `/cmd_vel` SHALL never exceed 0.30 m/s
  between the hand-over stop and the goal's end

#### Scenario: A box beside the bay
- **WHEN** rover-sized boxes stand centred in A1 and A3 and the goal is `park_A2`
- **THEN** the rover SHALL park in A2 without touching a box, or the goal SHALL fail with
  error code 94 without the rover touching a box

### Requirement: Driving forward into a bay, the yaw rate belongs to the driven speed
Driving forward, `ParkPath` SHALL send the yaw rate that Regulated Pure Pursuit computed, multiplied
by the measured forward speed over the speed the drive was asked for, the measured speed taken as at
least 0 and at most the speed asked for. The speed asked for SHALL be the one in the drive's command
behind the collision monitor when that command is at most 0.5 s old, above 0 and below the
controller's own, and otherwise the controller's own. The yaw rate SHALL never be larger than
Regulated Pure Pursuit's. In reverse the command SHALL be Regulated Pure Pursuit's unchanged, and so
SHALL be the forward speed and the collision check.

The rule is as good as the measured speed and the pose. While the measured speed has stayed at or
below 0 for more than 0.5 s of forward commands, the yaw rate sent SHALL be Regulated Pure Pursuit's
own, until a measured speed above 0 arrives. In either direction, a pose older than `ParkPath`'s
`transform_tolerance` (1.0 s) SHALL end the drive with error code 102, and the rover SHALL be
stopped.

#### Scenario: Slower than asked on the arc
- **WHEN** `ParkPath` asks for 0.30 m/s on a forward arc, no slower command is behind the collision
  monitor and the rover drives 0.15 m/s
- **THEN** the yaw rate sent SHALL be half of Regulated Pure Pursuit's

#### Scenario: Slowed by the collision monitor
- **WHEN** the collision monitor halves the command to 0.15 m/s and the rover drives 0.12 m/s
- **THEN** the yaw rate sent SHALL be 0.8 of Regulated Pure Pursuit's, so that half of it reaches the
  drive: the path's curvature times 0.12 m/s

#### Scenario: Reverse
- **WHEN** a part of the manoeuvre is driven in reverse
- **THEN** speed and yaw rate SHALL be those of Regulated Pure Pursuit

#### Scenario: The measured speed stays 0
- **WHEN** `ParkPath` has asked for a forward speed for more than 0.5 s and the measured speed has
  been 0 all that time
- **THEN** the yaw rate sent SHALL be Regulated Pure Pursuit's

#### Scenario: The odometry has stopped
- **WHEN** the newest pose of the rover is more than 1.0 s old during a parking drive
- **THEN** the drive SHALL end with error code 102 and the rover SHALL be stopped

### Requirement: A parking goal succeeds only inside the bay's tolerances
After the manoeuvre the stack SHALL compare its own pose of base_link in the course frame
with the bay's parked pose, along and across that pose's heading and in heading. The goal
SHALL succeed only when the errors are at most the limits of the bay's kind, which the parking
tree holds: perpendicular 0.123 m along, 0.082 m across and 22 deg; parallel 0.17 m, 0.052 m and
13 deg (the limits of the scenarios `park_nose_in` and `park_parallel`). Otherwise the goal SHALL
fail with error code 95 and a message that gives the measured errors and the limits. The stack
SHALL NOT make a second attempt. The controller's own goal checker SHALL NOT decide the goal's
success.

Not built: limits from a `room` per bay in the lane map less `estimate_margin_m` (0.03 m) with a
heading limit of 0.20 rad, and a 2 s wait with one more attempt. Why: the lane map has no `room`,
and the margin and the second attempt were left out of the functional build.

#### Scenario: Parked nose in
- **WHEN** the scenario `park_nose_in` is run in PX4's speed and rate mode with the
  simulator's speed profile
- **THEN** the goal SHALL succeed and Gazebo's pose of base_link SHALL be within 0.123 m
  along, 0.082 m across and 22 deg of A2's parked pose, with at most 0.149 m driven backward

#### Scenario: Parked parallel
- **WHEN** the scenario `park_parallel` is run in the same mode and profile
- **THEN** the goal SHALL succeed and Gazebo's pose of base_link SHALL be within 0.17 m
  along, 0.052 m across and 13 deg of P1's parked pose

#### Scenario: Stopped beside the bay
- **WHEN** the manoeuvre ends with base_link 0.10 m across from P1's parked pose
- **THEN** the goal SHALL fail with error code 95, and SHALL NOT be reported as succeeded

### Requirement: A rover in a bay leaves it before it drives a goal
With bay parking on, when a goal is accepted while base_link is inside the polygon of a bay
and the goal is not in that bay, the stack SHALL first plan a way out to the bay's hand-over pose,
drive it with `ParkPath`, and then drive the goal. The way out SHALL be the generator's way in from
the hand-over pose to where the rover stands, driven backwards, under the same rules: the outline at
least 0.01 m inside the own lane and the bay, the check against the global costmap and, for a
perpendicular bay, room on the controller's costmap. Only where no such way out exists SHALL one over
the whole road (the own and the oncoming lane) and the bay be planned. Without a way out, or without
a pose of the rover, the goal SHALL end with error code 94 and the reason, without motion. A goal in
the bay the rover stands in SHALL be judged at once by the bay's tolerances.

#### Scenario: From bay A2 to a lane goal
- **WHEN** the rover is parked in A2 and the goal is the place `start`
- **THEN** the rover SHALL back out onto its own lane without crossing the road's centre
  line with base_link, and SHALL then reach `start` along the lanes

#### Scenario: The way out needs the oncoming lane
- **WHEN** no way out of a bay keeps the rover's outline inside its own lane with the room this needs
  beside obstacles, and one over the lane and the oncoming lane beside it exists
- **THEN** the rover SHALL drive it only if every cell of the oncoming lane beside the way out is
  known and free in the global costmap at the start, and otherwise the goal SHALL end with error
  code 94 and a text that names the bay and the oncoming lane, without motion

#### Scenario: The same bay again
- **WHEN** the rover is parked in A2 within the tolerances and the goal is `park_A2`
- **THEN** the goal SHALL succeed without motion

### Requirement: The scenario runner lets the rover leave the lane only for its bay
The scenario runner's lane guard (a drive is stopped when base_link is more than 0.30 m from
every lane centre) SHALL NOT apply, in a session with bay parking, while base_link is inside the
polygon of the bay the drive's goal lies in or of the bay base_link stood in when the drive
started. Everywhere else, and in a session without bay parking, it SHALL apply as before. A
scenario SHALL be able to ask for a session with bay parking
(`session: bay_parking: true | false | any`), and a session that does not fit SHALL NOT be
used.

Not built: a `zone` per bay that the guard leaves out. Why: on the way into a bay of the hall,
base_link is inside the bay's polygon wherever it is more than 0.30 m from the lane centre.

#### Scenario: Parking is not taken for leaving the lanes
- **WHEN** `park_nose_in` is run and the rover drives into A2
- **THEN** the runner SHALL NOT stop the run for leaving the lanes

#### Scenario: Off the lane elsewhere
- **WHEN** base_link is 0.35 m from every lane centre, outside the polygons of the goal bay and
  of the bay the drive started in, or in a session without bay parking
- **THEN** the runner SHALL stop the run as before

