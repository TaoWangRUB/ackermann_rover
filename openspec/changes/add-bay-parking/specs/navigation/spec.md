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

### Requirement: The lane map describes how each bay is reached
For every bay `course_map` SHALL write into `lane_map.json`, besides the bay's polygon and
parked pose: `handover` (a pose on the centre of the lane beside the bay, heading along it:
`park_handover_perpendicular_m` before the centre of a perpendicular bay,
`park_handover_parallel_m` past the parked pose of a parallel bay), `exit` (the pose on that
lane a rover leaving the bay drives to), `zone` (a polygon that holds the bay and the own lane
beside it from the hand-over and exit poses to the bay's far side, and no point beyond the
road's centre line) and `room` (how far the parked outline is from the bay's lines, along and
across the parked pose). The generator SHALL refuse a course in which a hand-over or exit pose
does not lie on the straight lane piece beside its bay or lies in a junction zone.

#### Scenario: The hall course
- **WHEN** the lane map of the hall course is generated
- **THEN** bay A2 SHALL have the hand-over pose (-0.82, 2.20, 180 deg) and the room 0.123 m
  along and 0.082 m across, bay P1 SHALL have the hand-over pose (-1.09, 2.20, 180 deg) and
  the room 0.17 m along and 0.052 m across, each within 0.001 m, and no zone SHALL contain a
  point with y below 2.0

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
there before a manoeuvre is planned. This phase SHALL be skipped when the rover is within
0.20 m of the hand-over pose or stands inside the goal bay.

#### Scenario: From the course start to bay A2
- **WHEN** the rover stands at the place `start` and the goal is `park_A2`
- **THEN** the rover SHALL follow the lane route to (-0.82, 2.20), stop within the lane goal
  checker's tolerances, and only then leave the lane centre

### Requirement: The parking manoeuvre is planned once, in free space, inside the bay's zone
From where the rover stands after the hand-over the stack SHALL plan one path to the bay's
parked pose with SmacPlannerHybrid on the global costmap: with the Dubins model (no reversing;
as built, one reverse arc first where no forward-only path keeps 0.01 m, design D3)
for a perpendicular bay and with the Reeds-Shepp model for a parallel bay, both with the
minimum turning radius 0.45 m. The plan SHALL NOT be computed again while it is being driven.
A plan with a pose outside the bay's zone, or no plan, SHALL end the attempt without motion,
and the goal's result SHALL then carry error code 94 and a message that names the bay and the
cause.

#### Scenario: Nose in
- **WHEN** the rover stands at A2's hand-over pose with A2 and its neighbours empty
- **THEN** the plan SHALL reach A2's parked pose nose in, with at most one reverse part before
  the forward part, and every pose inside A2's zone

#### Scenario: Reverse parallel
- **WHEN** the rover stands at P1's hand-over pose with P1 and P2 empty
- **THEN** the plan SHALL reach P1's parked pose, SHALL contain a reverse segment, and every
  pose SHALL lie inside P1's zone

#### Scenario: The goal bay is occupied
- **WHEN** a box stands in A2 and the goal is `park_A2`
- **THEN** the rover SHALL drive to the hand-over pose, SHALL NOT leave the lane, SHALL NOT
  touch the box, and the goal SHALL be aborted with error code 94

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

### Requirement: A parking goal succeeds only inside the bay's tolerances
After the manoeuvre the stack SHALL compare its own pose of base_link in the course frame
with the bay's parked pose, along and across that pose's heading and in heading. The goal
SHALL succeed only when the along and across errors are at most the bay's `room` less
`estimate_margin_m` (0.03 m) and the heading error is at most 0.20 rad. Otherwise the stack
SHALL wait 2 s and make one more attempt from where the rover stands; when that attempt also
ends outside the limits the goal SHALL fail with error code 95 and a message that gives the
measured errors and the limits. The controller's own goal checker SHALL NOT decide the
goal's success.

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
- **WHEN** the manoeuvre ends twice with base_link 0.10 m across from P1's parked pose
- **THEN** the goal SHALL fail with error code 95, and SHALL NOT be reported as succeeded

### Requirement: A rover in a bay leaves it before it drives a goal
With bay parking on, when a goal is accepted while base_link is inside the polygon of a bay
and the goal is not in that bay, the stack SHALL first plan a path with the Reeds-Shepp model
to that bay's exit pose, check it against the bay's zone, drive it with `ParkPath`, and then
drive the goal. A goal in the bay the rover stands in SHALL be judged at once by the bay's
tolerances.

#### Scenario: From bay A2 to a lane goal
- **WHEN** the rover is parked in A2 and the goal is the place `start`
- **THEN** the rover SHALL back out onto its own lane without crossing the road's centre
  line with base_link, and SHALL then reach `start` along the lanes

#### Scenario: The way out needs the oncoming lane
- **WHEN** no way out of a bay keeps the rover's outline inside its own lane, and one over the
  lane and the oncoming lane beside it exists
- **THEN** the rover SHALL drive it only if every cell of the oncoming lane beside the way out is
  known and free in the global costmap at the start, and otherwise the goal SHALL end with error
  code 94 and a text that names the bay and the oncoming lane, without motion

#### Scenario: The same bay again
- **WHEN** the rover is parked in A2 within the tolerances and the goal is `park_A2`
- **THEN** the goal SHALL succeed without motion

### Requirement: The scenario runner lets the rover leave the lane only for its bay
The scenario runner's lane guard (a drive is stopped when base_link is more than 0.30 m from
every lane centre) SHALL NOT apply while base_link is inside the zone of the bay the act's
goal lies in or the zone of the bay the rover stood in when the act started. Everywhere else
it SHALL apply as before. A scenario SHALL be able to ask for a session with bay parking
(`session: bay_parking: true | false | any`), and a session that does not fit SHALL NOT be
used.

#### Scenario: Parking is not taken for leaving the lanes
- **WHEN** `park_nose_in` is run and the rover drives into A2
- **THEN** the runner SHALL NOT stop the run for leaving the lanes

#### Scenario: Off the lane elsewhere
- **WHEN** base_link is 0.35 m from every lane centre outside the goal bay's zone
- **THEN** the runner SHALL stop the run as before
