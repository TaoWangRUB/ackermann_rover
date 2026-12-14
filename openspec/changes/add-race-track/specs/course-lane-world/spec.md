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

#### Scenario: Hall profile unchanged
- **WHEN** a hall scenario runs at the 2 m/s simulator profile after this change
- **THEN** its result SHALL be as before (lane_keep_lap and stop_for_box PASS)
