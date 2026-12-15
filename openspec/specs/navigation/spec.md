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
The system SHALL maintain a global costmap (static layer + inflation from `/map`) and a local costmap (3 m × 3 m rolling window, voxel layer from `/scan`, inflation radius 0.70 m, robot radius 0.22 m).

#### Scenario: Obstacle detection
- **WHEN** the RPLiDAR scan detects obstacles within 3.0 m
- **THEN** the local costmap voxel layer SHALL mark occupied cells and the inflation layer SHALL expand costs within 0.70 m radius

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
With a route graph the bringup SHALL run NavigateToPose with the navigator plugin `ackermann_nav2_bringup::NavigateToPoseWithErrorMsg`, which behaves as Nav2's and in addition fills the result's `error_msg` from the blackboard entry `<name>_msg` of the error code name whose value is the result's `error_code`. `course_position_error_code` SHALL be one of bt_navigator's `error_code_names` and the guard's codes SHALL be below every Nav2 code (1 to 99 are unused by Nav2 1.3.11), so that the guard's reason is the one reported.

#### Scenario: Refused goal
- **WHEN** the guard refuses a goal because the position is unconfirmed
- **THEN** the result SHALL carry `error_code` 91 and `error_msg` starting with `course position unconfirmed:`

#### Scenario: Goal frame the navigator cannot transform
- **WHEN** the position is unknown (no `course -> map`) and the goal is in the `course` frame
- **THEN** the goal SHALL be refused at reception by Nav2's navigator, before the tree runs and without motion; its result then carries no reason (Nav2 1.3.11 aborts it without a result), the reason is only in bt_navigator's log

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

