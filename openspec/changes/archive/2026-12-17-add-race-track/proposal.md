## Why

 The user (2026-12-13): "Is there any F1-like world? I want you to scale it down and I
want to test the high speed scenario." Answers: both an original F1-style circuit and a scaled
real F1 circuit; true 1:20 scale (~250 m lap, 0.6-0.75 m track); 10 m/s top speed in the
simulator. The hall (22 m loop, 2 m/s profile) cannot show high-speed behaviour.

## What Changes

- Course format: road key `lanes: one` (one lane on the centre line, edge lines only); `sim.track`
  (tiled floor near the lanes, trackside barriers) as an alternative to `sim.hall`.
- Courses `race_original` (257.8 m) and `race_monza` (Monza at 1:20, fitted to straights and
  arcs, ODbL attribution), with marker pairs at braking zones and every 25 m.
- Tool `course_map/scripts/track_from_centerline.py`: TUM-format CSV -> course yaml (scale, fit,
  loop snap, markers, attribution).
- Simulator-only race speed: `start_sim_session.sh --race-speed` (SPEED_PROFILE=race),
  `start_px4_sitl.sh --race-wheels` (wheel range 12.5 m/s, RO_SPEED_LIM 10.5,
  RO_MAX_THR_SPEED 12.5), URDF arg `wheel_velocity_limit`, px4_bringup max_yaw_rate 2.2,
  `nav2_params_sim_race.yaml` (max speed 10 m/s, 3/3/3 m/s^2, look-ahead 0.4 s up to 3 m (0.3 s left the lane in the model with slower steering),
  lane-fit rate 15 Hz).
- Race line and sideways sampling (simulator only, off by default): an offline race line per
  course, the route along it, and a sampling planner round it (`start_sim_session.sh --race-speed`
  on a course with a race line; `--race-samples` logs the candidates; `--race-combined-accel`
  switches a combined acceleration limit on, off by default).
- Scenarios: race_lap_original, race_lap_monza, race_brake_to_place, race_lap_drift; judge
  `top_speed`; speed profile `race` in scenario files and run_scenario.sh.
- Not changed: the 2 m/s sim profile, the rover profile, rover parameter files, the hall.
- Out of scope: obstacles, passes and run-out stops at race speed (physically impossible with
  2.5 m perception above ~2.1 m/s), the real rover (simulator-only, refused outside a session).


## User decisions (2026-12-13)

- Real circuit: Monza (TUM racetrack-database, centre line from OpenStreetMap).
- The Monza course file goes into the repo with the ODbL attribution header and stays ODbL.
- Track width 0.65 m for both tracks (lead's choice from the design's recommendation, within
  the user's 0.6-0.75 m).
- Race profile: 3.0 m/s^2 sideways and braking; raise only after laps show margin.
- If PX4 refuses the higher simulated wheel range: the smallest patch of the PX4 fork's Gazebo
  wheel mapping (simulator only).
- No obstacle, pass or run-out scenarios at race speed (lead's choice: physically impossible
  with 2.5 m perception above about 2.1 m/s); barriers 0.30 m (lead's choice).

## User decisions (2026-12-14, 2026-12-15)

- The race need not stay in the lane centre: an offline race line plus sideways sampling round
  it during the drive, as in Fig. 7 of arXiv 2602.08571.
- Racing is bounded by the vehicle's physical limits and the track's edges, not by closeness
  to the lane centre (2026-12-15); the offline line and the planner are to be judged by that.
- Sample numbers and horizons need a reason (a reference scaled to this track, or a
  measurement), not a guess.
- Race parameters stay on the branch only while hall and rover settings are unchanged without
  a race switch; race-related changes must not affect the existing scenarios (normal driving).

## Impact

course_map (format, generator, converter, two courses), robot_bringup / robot description
(wheel velocity limit argument), scripts/start_sim_session.sh and start_px4_sitl.sh, a new
Nav2 parameter file for the race profile, driving_scenarios (profile `race`, judge
`top_speed`, four scenarios). Simulator only; the rover's files and the 2 m/s profile are not
changed. Full design: artifacts/ai/race-track/design.md (offline fits in its evidence folder).
