# course-lane-world Specification

## Purpose
The courses the rover drives on in the simulator, as `course_map` builds them: the course file, the
lanes and markers, and the generated world. It holds the hall course and the race tracks (the race
tracks are for the simulator only).

## Requirements
### Requirement: Race tracks at 1:20 scale
`course_map` SHALL provide the courses `race_original` (an original F1-style circuit of about
258 m) and `race_monza` (Monza at 1:20 from the TUM racetrack-database, fitted to straights and
arcs within 0.10 m, with the ODbL attribution in its header). A race road SHALL have one lane
on its centre line with edge lines only, and the generator SHALL build a track world (floor
tiles near the lanes, trackside barriers) instead of a hall.

#### Scenario: Track course loads
- **WHEN** `race_original` or `race_monza` is loaded
- **THEN** the loop SHALL close within 1 mm and 0.01 deg and every arc radius SHALL be at
  least 0.585 m

#### Scenario: Monza attribution
- **WHEN** `race_monza.yaml` is read
- **THEN** its header SHALL name the source dataset, OpenStreetMap and the ODbL licence

### Requirement: A simulator-only race speed profile
`scripts/start_sim_session.sh --race-speed` SHALL load a separate race profile (up to 10 m/s,
3.0 m/s^2 along and sideways) and the matching simulated wheel and PX4 limits. The 2 m/s
simulator profile, the rover's speed profile and the rover's parameter files SHALL stay as they
are, and the race profile SHALL be refused outside a simulator session.

#### Scenario: Lap at race speed
- **WHEN** `race_lap_original` runs in PX4 Rover Speed Rate with the race profile
- **THEN** the goal SHALL succeed, the lane deviation SHALL stay within the course's limit and
  the top speed on the main straight SHALL reach at least 0.98 of the profile maximum

#### Scenario: Race line and sampling stay in the simulator
- **WHEN** a session runs without `--race-speed`, or on a course without a race line
- **THEN** the route graph, FollowLane parameters and plans SHALL be those of the hall and the
  rover (race sampling off, `race_combined_accel` false)

#### Scenario: Race sampling keeps within the room and the limits
- **WHEN** the race profile drives a course with a race line
- **THEN** every plan SHALL end within 0.126 m of the lane centre and keep base_link within the
  lane limit (0.176 m) on its way where a candidate can; where none is within the limits and
  free the plan of least violation SHALL be taken, a
  candidate that collides or exceeds the curvature limit SHALL never be, and a rover inside the
  lane limit (0.176 m) SHALL take none that passes it while one that stays inside exists

#### Scenario: The speed command falls by a ramp where a plan is followed
- **WHEN** the race profile drives and a new plan's speed profile lies below the speed command
  in force
- **THEN** the command SHALL fall by at most 6.0 m/s^2 times the time since the last command,
  the stop commands (end of the path, hold, stop point reached) SHALL be zero at once, and a
  rising command SHALL pass unchanged

#### Scenario: A stop from race speed is a ramp with the curvature held
- **WHEN** the race profile drives and the speed command falls faster than 6.0 m/s^2 of
  simulated time (a command of zero from the controller or Nav2, a cancelled goal, no command
  for 2.0 s)
- **THEN** the speed setpoint sent to PX4 SHALL fall by a ramp of 6.0 m/s^2 on a straight and
  of sqrt(6.0^2 - sideways acceleration^2), at least 3.0 m/s^2, in a bend, the yaw-rate
  setpoint SHALL keep the curvature commanded before the fall meanwhile, a slower fall and
  every rise SHALL pass unchanged, a command that is not a finite number SHALL count as a
  stop, a missing clock SHALL not keep the setpoint from reaching zero, and without the race
  profile the node SHALL send what it sent before

#### Scenario: The position along the lane is corrected at race speed
- **WHEN** the race profile drives with an odometry drift (scale 1.01, 0.05 deg per metre)
- **THEN** RTAB-Map SHALL take every third camera frame (detection rate 12, about 10 updates
  per simulated second) so that the marker pairs are sampled, a marker fit SHALL rest only on
  markers within 5.0 m of the rover in the map whose landmark first appeared within the last
  5.0 m of driving, such a fit SHALL give the position at its markers and SHALL leave the
  heading to the lane lines and the odometry once the position is confirmed, with fewer than
  two such markers the position SHALL be kept, the course filter SHALL allow for 0.053 m per
  sqrt(m) of drift along the lane (1 % over the 28 m between two marker pairs) and SHALL
  fuse a lane pose without the lane matcher's position prior (so that a straight does not
  make it surer along the lane), both markers of a pair SHALL be in view over at least
  1.1 m of track (0.25 m markers, range 2.5 m), the first fit fused on a marker pair SHALL
  be taken as an independent measurement while its residual is within the gate (squared
  Mahalanobis distance at most 9.21, 2 degrees of freedom), a first fit outside the gate
  and later fits on the same markers SHALL be fused by covariance intersection, and
  without the race profile the rate SHALL
  be 1 Hz, the fit SHALL use all markers, heading included, the drift along SHALL be the
  filter's own 0.02 m per sqrt(m) and a lane pose SHALL be fused as it comes, as before

#### Scenario: Existing scenarios unchanged
- **WHEN** a session is started without a race switch after this change
- **THEN** every race parameter SHALL be at its off value, and the existing scenarios SHALL
  give the results they gave before (lane_keep_lap, stop_for_box and pass_box_on_straight PASS
  with the same stack line)

### Requirement: Course file format 2
A course file of format 2 SHALL hold everything of format 1 plus roads, T-junctions, parking groups, places, the paint style and, for the simulation, an optional hall and an optional start place (`sim.start`). A road SHALL be a start pose and a list of straight and arc pieces, open or closed, with one lane per direction and right-hand traffic; stations s SHALL run along the road centre line for both lanes. Unknown keys SHALL be refused, format 1 files SHALL load as before, and loading SHALL need neither OpenCV nor numpy.

#### Scenario: Format 1 file
- **WHEN** a format 1 course file (markers only) is loaded
- **THEN** it SHALL load as before, with no roads, places or hall

#### Scenario: Start place that does not exist
- **WHEN** `sim.start` names no place of the course
- **THEN** loading SHALL fail with a message naming `sim.start`

#### Scenario: Format 2 without roads
- **WHEN** a format 2 file has no `roads`
- **THEN** loading SHALL fail and say that a course with markers only is format 1

### Requirement: Lane geometry
The geometry SHALL derive from the course file the lane pieces of every road, the connectors of every T-junction (corner fillets of the given radius on the edge lines, a stop line on the side road), the lane graph (successors found by matching end poses), the bays and the poses of the places, and SHALL refuse a layout whose closed roads do not close, whose pieces do not join tangentially, whose lane radius is below the rover's minimum, whose road surface or bays come closer than 0.3 m to a wall or object, whose bays do not fit the rover, or whose markers stand on the road.

#### Scenario: T-junction worked example
- **WHEN** a side road meets a straight through road at a right angle with lane width w and corner radius r
- **THEN** the mouth line SHALL be at w + r from the through road's centre line, the right-turn connector SHALL have radius r + w/2 and the left-turn connector r + 3w/2

#### Scenario: Radius below the rover's
- **WHEN** a lane would need a radius below 1.3 times the rover's minimum turning radius
- **THEN** building the layout SHALL fail and name the lane

### Requirement: Marker plate
Every marker SHALL have a white margin of at least 2 cells of its pattern all round its black square (0.25 times the side of the black square for AprilTag 36h11, 5 cm for a 0.20 m marker), in the simulation world and when printed. The whole plate SHALL stay at least 0.02 m off the road surface, the bays, the walls and the objects.

#### Scenario: Marker in front of a darker background
- **WHEN** a marker of the hall course stands in front of a darker wall and is in view 1.26 m from the camera
- **THEN** RTAB-Map (OpenCV 4.6) SHALL detect it and make it a landmark

#### Scenario: Plate over the road
- **WHEN** a marker's centre keeps 0.10 m from the road surface but its plate, standing across the road edge, reaches over it
- **THEN** building the layout SHALL fail and name the marker and its plate width

### Requirement: Lane map
The generator SHALL write `lane_map.json` for a format 2 course: lane pieces and connectors with their segments, centre polylines (points at most 0.02 m apart), predecessors and successors; painted lines with type, colour, width and centre polyline; stop lines; bays; places; markers; the hall. It SHALL be deterministic and SHALL NOT need OpenCV or numpy.

#### Scenario: Same course, same file
- **WHEN** the lane map is generated twice from the same course file, also on different machines
- **THEN** the two files SHALL be byte for byte the same

### Requirement: Hall world
For a course with `sim.hall` and a base world, the generator SHALL write a Gazebo world that keeps the base world's shell (world name, physics, plugins, light, coordinates; not its models) and adds the hall: a floor whose texture is painted from the same geometry as the lane map, the walls and objects with textures for visual SLAM, and the course's markers, all placed through `sim.world_pose`. Meshes and textures SHALL lie beside the world file and be referenced by relative paths. A preview picture of the layout SHALL be written on request.

#### Scenario: Paint where the lane map says
- **WHEN** the floor texture is sampled at the points of the lane map's painted lines
- **THEN** the pixels SHALL have the line's colour

#### Scenario: World valid
- **WHEN** the generated world is checked with `gz sdf -k`
- **THEN** it SHALL be valid

### Requirement: Simulation check of the lane world
`scripts/check_course_sim.sh` SHALL check the hall course in a headless simulation on an isolated DDS domain and Gazebo partition, with a throwaway RTAB-Map database: the rover at rest at its start place, the marker cases, painted lines projected into the camera image, a visibility table per line type and a lap of the loop.

#### Scenario: Rest at the start place
- **WHEN** the launch spawns the rover at `sim.start`
- **THEN** it SHALL stand upright (roll and pitch within 2 degrees) for 10 s, within 3 cm of the place and within 1 degree of the lane's heading

#### Scenario: Painted lines in the camera image
- **WHEN** the rover stands on a straight, on a curve and at most 0.8 m before a stop line and the lane map's painted line points 0.3 m to 1.5 m ahead are projected into the camera image with Gazebo's true pose
- **THEN** at least 90 % of them SHALL fall on pixels of the line's colour within 3 px at each place

#### Scenario: Lap
- **WHEN** the rover is moved with `set_pose` once round the loop along its lane's centre line in steps of at most 0.25 m and 15 degrees
- **THEN** the course pose error at every step, the loop closures, proximity links and landmark closures and the warnings and errors of the launch SHALL be reported, against a target of 5 cm and 3 degrees

