## ADDED Requirements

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
least 0.01 m inside the region made of the own lane and the bay along the whole path. Before the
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
