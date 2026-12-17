# course-lane-world Specification

## Purpose
The courses the rover drives on in the simulator, as `course_map` builds them: the course file, the
lanes and markers, and the generated world. Today it holds the race tracks only (simulator only,
from the change add-race-track); the hall course's requirements arrive when the change
add-course-lane-world is archived.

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
- **THEN** every plan SHALL end within 0.147 m of the lane centre and keep base_link within the
  lane limit (0.197 m) on its way where a candidate can; where none is within the limits and
  free the plan of least violation SHALL be taken, a
  candidate that collides or exceeds the curvature limit SHALL never be, and a rover inside the
  lane limit (0.197 m) SHALL take none that passes it while one that stays inside exists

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

