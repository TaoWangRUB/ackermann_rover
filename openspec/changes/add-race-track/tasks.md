# Tasks

## 1. Course format
- [x] 1.1 `lanes: one` parsed; junction/parking/backward place on it refused (unit tests pass).
  Evidence: course_map test_race_track.py (15 tests), colcon test course_map 274 tests 0 failures
  (log/scenario_checks/race/test_P1.txt).
- [x] 1.2 race_original.yaml loads; loop closes within 1 mm / 0.01 deg; all radii >= 0.585 m.
  Evidence: test_race_original_loads_and_closes (257.8 m, smallest radius 1.0 m).
- [ ] 1.3 `sim.track`: world generated for race_original and race_monza; no texture wider than
  8192 px; barriers >= 0.3 m from every lane (generator check + tests).
  race_original done (test_race_world_generated, test_race_barriers_clear_the_track: 226 barriers,
  least clearance 0.465 m; 215 floor tiles 500 px, barrier atlas 4096 x 1620 px); race_monza pending.
- [x] 1.4 lane_map has one lane per race road, centre = road centre within 1 mm (test).
  Evidence: test_race_lane_map_one_lane_on_the_centre (also: the route graph is one directed cycle).
- [ ] 1.5 track_from_centerline.py: Monza fit max error <= 0.10 m against the scaled CSV, closure
  check passes, attribution header present (test on the CSV fixture).
## 2. Simulator bring-up (2 m/s sim profile)
- [x] 2.1 `start_sim_session.sh --course race_original` ends without FAILED; sim_doctor no FAIL;
  Nav2 lifecycle active; /scan, /lane_marking/pose, camera carry data.
  Evidence: log/scenario_checks/race/session_S1.log, doctor_S1_up.txt (0 FAIL, RTF 0.51 standing),
  S1_topics.txt (/scan, /lane_marking/pose, /d435i image + depth, /map carry data; position
  confirmed by markers 1 and 2 at the start; lane fits valid).
- [x] 2.2 Marker check: course_sim_check finds both markers of each braking-zone pair from its
  viewpoint.
  Evidence: course_sim_check.py --course race_original --cases marker_pairs PASS
  (log/scenario_checks/race/marker_pairs.log, results at its end: pairs 3/4, 11/12, 17/18 in
  RTAB-Map's landmarks 0.9-1.3 s after the rover was put at view_t1, view_chicane, view_hairpin).
  /labels is cumulative, so the check means "the pair's ids appeared after the rover was put
  there"; it holds because the viewpoints are visited in order and far apart.
- [x] 2.3 RTF measured over a lap and recorded (no threshold; reported).
  Evidence: story RTF 0.405 (L1) and 0.39 (L2) over the 257.8 m lap, 43 W charger; the hall lap
  lane_keep_lap_sim 0.55 (H3, cool laptop) and 0.36 (H1, CPU clamped); standing doctor RTF race
  0.51, hall 0.58 (runs_summary.txt, run_*.doctor.txt, run_*.power.txt).
- [x] 2.4 lane_keep-style lap on race_original at the 2 m/s profile: goal succeeded, lane
  deviation max <= 0.197 m, position confirmed throughout.
  Evidence: scenario race_lap_original PASS in Rover Speed Rate, SPEED_PROFILE sim: L1 (story RTF
  0.405) lane max 0.039 m, p95 0.004 m, 2809/2809 samples confirmed, both goals succeeded; L2 the
  same (max 0.038 m) at RTF 0.39 (indicative) (log/scenario_checks/race/res_L1, res_L2).
## 3. Speed chain (P0) and race profile
- [x] 3.1 With --race-wheels a /cmd_vel step to 10 m/s on a plain world reaches >= 9.8 m/s
  (Gazebo ground truth), PX4 speed setpoint not clamped below 10.
  Evidence: log/scenario_checks/race/p0B_result.txt (Rover Speed Rate, --course none: 9.8 m/s after
  1.51 s, top 10.48 m/s, wheels 272 rad/s, PX4 setpoint 10.0, upright); needs the PX4 fork patch
  SIM_GZ_WH_SCALE (local branch sim/gz-wheel-scale) and the URDF wheel limit raised (Gazebo enforces
  it: 3.85 m/s with 100 rad/s, p0A_run.txt).
- [ ] 3.2 Steps 3, 5, 7, 10 m/s: race_lap_original passes at each before raising the next; results
  name mode (speed_rate) and profile (race, max_speed_mps).
- [ ] 3.3 race_brake_to_place passes at 10 m/s.
- [ ] 3.4 race_lap_monza passes at 10 m/s.
- [ ] 3.5 race_lap_drift runs; estimate_error reported (no limit).
## 4. Guards and docs
- [ ] 4.1 `--race-speed` refused when the session env is missing; the profile header says
  simulator-only; README of driving_scenarios lists the race profile and top_speed.
- [ ] 4.2 Hall scenarios unchanged (lane_keep_lap_sim at the 2 m/s profile, stop_for_box at its
  own rover profile pass). lane_keep_lap_sim is the sim-profile copy in log/scenario_checks/, not a
  package scenario.
  After P0/P1 (to repeat after the later rounds): lane_keep_lap_sim PASS (H3, RTF 0.55, lane max
  0.023 m), stop_for_box PASS (B2, rover profile, RTF 0.46) (log/scenario_checks/race/runs_summary.txt).
- [ ] 4.3 A reviewer who did not do the work checks the diff against these tasks.
  P0/P1 reviewed 2026-12-14: no finding against the defaults (hall and rover values unchanged
  without --race-wheels; no PX4 parameter left behind through the scripts, S1_params.txt).
  Fixed from it: a race-wheels session fits no scenario (run_scenario.sh, runner.py, tests),
  --race-wheels refused outside speed_rate, sim_doctor shows RACE_WHEELS. Repeat after P2/P3.
- [ ] 4.4 One-lane road and FollowLane: nav2_bringup finds no oncoming lane on a one-lane map
  and leaves FollowLane.lane_width_m at its default (not 0.65); settle before race speed work
  depends on it (P2).
