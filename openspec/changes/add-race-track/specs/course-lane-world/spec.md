## ADDED Requirements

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

#### Scenario: Existing scenarios unchanged
- **WHEN** a session is started without a race switch after this change
- **THEN** every race parameter SHALL be at its off value, and the existing scenarios SHALL
  give the results they gave before (lane_keep_lap, stop_for_box and pass_box_on_straight PASS
  with the same stack line)
