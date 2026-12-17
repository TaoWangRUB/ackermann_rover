# Tasks

## 1. Course format
- [x] 1.1 `lanes: one` parsed; junction/parking/backward place on it refused (unit tests pass).
  Evidence: course_map test_race_track.py (15 tests), colcon test course_map 274 tests 0 failures
  (log/scenario_checks/race/test_P1.txt).
- [x] 1.2 race_original.yaml loads; loop closes within 1 mm / 0.01 deg; all radii >= 0.585 m.
  Evidence: test_race_original_loads_and_closes (257.8 m, smallest radius 1.0 m).
- [x] 1.3 `sim.track`: world generated for race_original and race_monza; no texture wider than
  8192 px; barriers >= 0.3 m from every lane (generator check + tests).
  race_original done (test_race_world_generated, test_race_barriers_clear_the_track: 226 barriers,
  least clearance 0.465 m; 215 floor tiles 500 px, barrier atlas 4096 x 1620 px); race_monza pending.
  race_monza, 2026-12-17 (log/scenario_checks/monza/p2/, generator and tests, no session):
  283 barriers, least clearance 0.379 m; 331 floor tiles of 500 px, barrier atlas 4096 x 1860 px.
  The race world tests now run for both courses. One generator rule was added for it: a barrier
  box that would stand within 0.30 m of another piece's edge line on its own side, while clear
  of its own piece's, is left out, as the inside of a hairpin already is. Without it a 0.45 m
  stub stood 0.296 m from the track in the inside pocket of Monza's first chicane and the
  checker refused the world; the rule leaves out 2 boxes there. A gap that is too small is
  still refused (test_barrier_too_close_refused unchanged). race_original comes out unchanged
  (226 barriers, 0.465 m, generator time 0.78 against 0.77 s, measured); a hall has no track
  barriers (read from the code: track_barriers runs only for sim.track).
  race_monza, 2026-12-17 (dev container, log/scenario_checks/monza/p4/xml2/): the five tests
  parametrised over both courses pass for race_monza, none skipped (test_race_world_generated,
  test_race_barriers_clear_the_track, test_race_lane_map_one_lane_on_the_centre,
  test_race_marker_pairs_visible, test_race_tile_paint_where_the_lines_are). 283 barriers,
  least clearance 0.379 m (p4/tool_console2.txt); floor tiles of 500 px, barrier atlas
  4096 x 1860 px (p2/world_stats.txt). Two boxes are left out by the generator's new rule
  (pinned by test_race_monza_barriers_and_the_boxes_left_out; race_original: none). The
  session of 3.4 ran on this world.
- [x] 1.4 lane_map has one lane per race road, centre = road centre within 1 mm (test).
  Evidence: test_race_lane_map_one_lane_on_the_centre (also: the route graph is one directed cycle).
- [x] 1.5 track_from_centerline.py: Monza fit max error <= 0.10 m against the scaled CSV, closure
  check passes, attribution header present (test on the CSV fixture).
  2026-12-17 (log/scenario_checks/monza/p1/ and p2/; tooling and tests, no session):
  scripts/track_from_centerline.py makes config/courses/race_monza.yaml from
  test/fixtures/Monza.csv (TUM racetrack-database, with a notice file beside it). Measured:
  46 pieces, largest distance from a centre line point to the course 7.7 cm (p95 3.8 cm), the
  loop closed to 0.00001 mm after the snap, lap 289.46 m, smallest radius 0.650 m, the
  attribution header in the file, and the file is what the tool makes (test: same text with the
  numbers masked, markers and places the same bytes, centre line within 1 mm; not byte for byte:
  host numpy 2.4.6 and the container's 1.26.4 give radii that differ in the last digits, the
  centre lines by 0.23 mm at most; the file in the repo is the container's,
  log/scenario_checks/monza/p3/).
  16 marker pairs by race_original's rules, largest gap 26.15 m (race_original: 28 m).
  The first version met the 0.10 m (8.0 cm) and was sent back by me: it turned gentle arcs
  into straights and the heading change went into a neighbour 0.2 m long, a bend of 6.9 deg
  at 1.66 m radius on the start/finish straight (2.2 m/s at 3 m/s^2 sideways, a braking
  point Monza does not have); the start sat on the straight before the Ascari chicane and
  the first chicane's braking pair 60 m before the corner. Added to the finish condition
  for it (mine, both as tests):
  - Where the centre line data is straight by the design's definition (radius above 600 m
    at full scale, 30 m smoothing; evidence/analyse.py) the course's radius is 30 m or
    more: 689 points checked, smallest 30.3 m (the first version: 1.66 m, the second 11.0 m).
  - The course starts on the start/finish straight: the longest run of pieces of 30 m radius
    or more, 60.7 m (the design measured 58.7 m; the straight before Ascari is 50.5 m).
  Choices in the tool (mine and the agent's): a bend of at most 4 deg between two
  near-straight pieces is merged into the longer neighbour (4 deg is the fit's own heading
  tolerance); a piece of 27 to 30 m radius is lengthened to 30 m (one piece, 29.77 m, after
  the Curva Grande at s 95.8); braking-zone pairs 20 m before corners of 3.0 m radius or less (the two
  chicanes, Lesmo 2, Ascari), the Parabolica (4.1 m) is served by a 25 m pair 17 m before it.
  The design's speed model on the new file (10 m/s, 3 m/s^2 all ways): lap 50.3 s, 87 m at
  9.5 m/s or more (the prototype fit: 50.4 s, 72 m).
  Python tests of the package on the host: 151, no failure (p2/junit.xml).
  Met 2026-12-17 in the dev container (log/scenario_checks/monza/p4/xml2/: course_map 302
  tests, 0 failures, 0 errors, 0 skipped; p4/tool_console2.txt): fit max 7.71 cm (p95 3.83),
  loop closed to 0.0002 mm after the snap, attribution header test passes, the file is what
  the tool makes (39.8 s). The file was made again with the finish place on the race line
  (--finish-offset 0.07, see 3.4) and with the corrections of the review (4.3).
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
- [x] 3.2 Steps 3, 5, 7, 10 m/s: race_lap_original passes at each before raising the next; results
  name mode (speed_rate) and profile (race, max_speed_mps).
  State 2026-12-15, Rover Speed Rate, race profile: 5 m/s PASS (lane centre V5a; race line
  section 5); 7 m/s 0 of 3 (5.3); 3 and 10 m/s not run. 10 m/s waits for section 6.
  State 2026-12-16: 5, 7 and 10 m/s pass (section 7: W5a, W5b, W7b; 10 m/s 7.6). 3 m/s was
  never run: the steps the user set on 2026-12-15 start at 5 m/s. Open: one lap at 3 m/s.
  Met 2026-12-17 (log/scenario_checks/stop_ramp/r7/res_S3/result.json; PX4 Rover Speed Rate,
  race profile at 3 m/s, no drift, on e5be031 with the gate): PASS, lane max 0.116 m (limit
  0.197), stop 0.003 m along, top speed 3.01 m/s (limit 2.94), position confirmed in 1795 of
  1795 samples, real-time factor 0.22 (counts by the user's decision of 2026-12-17, see
  6.10). Not in the order the task names: 3 m/s was driven after 5, 7 and 10 m/s.
- [x] 3.3 race_brake_to_place passes at 10 m/s.
  Finish condition, fixed 2026-12-16 before the change (design table: start -> place
  `pit_board` 45 m down the main straight, 10 m/s reached, then braking to a stop):
  1. Place `pit_board` on race_original: road track, lane forward, s 55.8 (45 m after the
     place start at s 10.8; the straight ends at s 60), offset = the race line's there
     (-0.099 m, race_original_race_line.csv), as the place finish is set. By calculation at
     3.0 m/s^2: 16.7 m to reach 10 m/s, 16.7 m to stop, so 11.7 m at the top speed; a place
     at s 45 would leave 0.9 m, less than the rover's lag behind its speed command. The
     generated world, lane map and race line do not change by the new place.
  2. Scenario race_brake_to_place.yaml, race sessions only like race_lap_original: one goal
     start -> pit_board. Expect: goal succeeded; stop_error along 0.10 m, across 0.223 m, yaw
     20 deg (the lap's limits, from the same sources); top_speed min_share 0.98 on the lane
     from s 10.8 to s 55.8; lane_deviation max 0.197 m; backward 0.02 m; position confirmed;
     tilt 5 deg. No limit is set from what a run showed.
  3. Package tests: the scenario loads, is listed with the race scenarios, is refused outside
     a race session like the lap; driving_scenarios and course_map tests pass, none removed.
  4. Simulator, PX4 Rover Speed Rate, race profile at 10 m/s: the scenario PASSES in two runs
     at a real-time factor of 0.40 or more (a run below is indicative); guard tests pass and
     hall lane keep is as before.
  5. The diff reviewed by an agent that has not seen the work.
  Result 2026-12-16 (log/scenario_checks/brake_place/, sim/ and fix1/; simulator only):
  1. `pit_board` at s 55.8, offset -0.099 m (the line's d there: -0.0987 m). Generated from
     the course file before and after: the world, its tiles and barriers, the route graph
     and the marker list are byte-identical; the place appears in the lists of places only
     (lane_map.json `places`, the localizer's display lists, one mark in the preview). So
     "the lane map does not change" of point 1 holds for its lanes, not for its place list.
  2. The scenario file as set out above. Its text says that the braking is planned at
     3.0 m/s^2 and not judged, and counts the last 0.5 m at the lowest speed: 11.2 m at the
     top speed.
  3. course_map 276 tests, driving_scenarios 454, ackermann_nav2_bringup 224, 0 failures; no
     existing assertion removed, one test renamed because its name had become false. The
     scenario loads by name from the install.
  4. PX4 Rover Speed Rate, race profile at 10 m/s, no candidate record, one session per run:
     B1 and B2 PASS at a real-time factor of 0.44. Top speed 10.01 and 10.00 m/s (limit
     9.80); stop error along -0.020 and -0.019 m (0.10), across 0.000 and 0.001 m, yaw 0.0
     and -0.1 deg; lane offset at most 0.100 and 0.098 m (0.197; the line lies 0.099 m off
     the centre there); position confirmed in every sample; no tilt. Not judged, from the
     samples: the speed falls by 3.44 and 3.46 m/s^2 over 1.0 s and 3.71 and 3.79 over 0.3 s
     against the planned 3.0 (as in the laps, 6.3 step 1), and the yaw changes by 0.3 and
     0.2 deg between the start of braking and the stop: no spin. `race_cmd_decel_mps2` read
     from the running node: 6.0. Hall lane keep (2 m/s profile): PASS, 0.0206 m (0.0205 to
     0.0236 m before). The runs took the scenario file by its path, before it was installed
     and before its comments were corrected after the review; the judged values are the
     same (checked on the parsed file).
  5. Reviewed: no file of the hall, the rover or the lap touched, no limit invented. Two
     findings, confirmed and fixed: a test compared the goal's x with the place's station
     (equal only on this straight; it now checks the place and its pose), and the text
     claimed a braking rate nothing judges.
- [x] 3.4 race_lap_monza passes at 10 m/s.
  Met 2026-12-17 (log/scenario_checks/monza/p4/RESULTS.md and res/result.json; PX4 Rover
  Speed Rate, race profile at 10 m/s, course race_monza with its race line, one lap, one
  attempt, simulator only): PASS. Lane max 0.119 m (limit 0.186 m: the geometry of
  race_lap_original with the 0.65 m bend), stop 0.010 m along and 0.003 m across, top speed
  10.05 m/s on the start straight (limit 9.80), position confirmed in 1080 of 1080 samples,
  no setpoint limited, lap 53.9 simulated seconds, real-time factor 0.195 (counts by the
  user's decision of 2026-12-17, see 6.10). Unit tests on the same files, dev container:
  course_map 302, driving_scenarios 462, robot_bringup 7, no failure, error or skip.
  Made for it: race_monza_race_line.csv (tools/raceline_map.py --max-offset 0.10 on the
  course file; largest offset 0.10 m), the finish place on that line (offset 0.07 m at s 7,
  test_the_finish_place_lies_on_the_race_line), the scenario race_lap_monza.yaml (limits from
  the geometry and the stack, as race_lap_original) and its guard tests. One lap only: no
  drift lap and no second lap on this course (user, 2026-12-17: no repeated runs).
- [x] 3.5 race_lap_drift runs; estimate_error reported (no limit).
  Finish condition, fixed 2026-12-16 before the run: the drift is a switch of the session,
  not of a scenario file, so this is race_lap_original on a session started with
  `--sim-odom-drift 1.01,0.05` (the design's values), race profile at 10 m/s, PX4 Rover Speed
  Rate, one lap. Reported: the lap's verdict with each judge, estimate_error along and across
  (p95), the share of samples with a confirmed position, the real-time factor. No limit on
  the estimate error (the user sets one after seeing data); a lap that fails its judges
  under drift is a result of this task, not a failure of it.
  Result 2026-12-16 (log/scenario_checks/brake_place/sim/, run D1; PX4 Rover Speed Rate, race
  profile at 10 m/s, real-time factor 0.44; the session log names the drift: scale 1.0100,
  heading 0.050 deg per metre): the lap is ABORTED by the runner 8.3 s after the start, in
  T1: base_link 0.32 m from the lane centre at (61.33, 0.67), to the inside of the bend (the
  runner's limit is 0.30 m). No judge was evaluated. From the samples (n 169): the stack's
  position runs ahead of the true one along the lane by 1 % of the distance driven, 0.45 m
  at the end of the straight, with no step back on the way (p95 0.46 m, largest 0.46 m);
  across it is within 0.014 m on the straight (the painted lines) and reaches 0.25 m in the
  bend (p95 0.09 m). The position state is "confirmed" in 170 of 170 samples. The planner
  made 38 plans, none of least violation, none fell back.
  So with this drift the rover turns into T1 about 0.45 m early and leaves the lane, and
  nothing in the stack notices. Open, for the user (task 6.10): the limit on the estimate
  error, and what corrects the position along the lane at race speed.
## 4. Guards and docs
- [x] 4.1 `--race-speed` refused when the session env is missing; the profile header says
  simulator-only; README of driving_scenarios lists the race profile and top_speed.
  Evidence: `test_race_profile_is_refused_outside_a_simulator_session`
  (ackermann_nav2_bringup/test/test_speed_params_launch.py); "SIMULATOR ONLY" in the headers of
  nav2_params_sim_race.yaml and sim_race_speed_rate.yaml; README "Race profile" and `top_speed`.
- [x] 4.2 Hall scenarios unchanged (lane_keep_lap_sim at the 2 m/s profile, stop_for_box at its
  own rover profile pass). lane_keep_lap_sim is the sim-profile copy in log/scenario_checks/, not a
  package scenario.
  After P0/P1 (to repeat after the later rounds): lane_keep_lap_sim PASS (H3, RTF 0.55, lane max
  0.023 m), stop_for_box PASS (B2, rover profile, RTF 0.46) (log/scenario_checks/race/runs_summary.txt).
  After P2/P3 (2026-12-15, no race switch, Rover Speed Rate, one run each, stack lines identical
  to the runs on record, every race parameter at its off value and no "race sampling" line in
  the logs): lane_keep_lap_sim PASS (H4, 19.4 s, lane max 0.022 m, RTF 0.48; H1 19.5 s, 0.021 m);
  pass_box_on_straight PASS (H6, lane borrowing, clearance 0.197 m, RTF 0.46; record 0.169 to
  0.199 m); stop_for_box PASS three times (H5, H7, H8: clearance 0.105, 0.103, 0.088 m at RTF
  0.40, 0.36, 0.37, so indicative; PASS runs on record at this profile 0.074 to 0.138 m, the
  four in Rover Speed Rate 0.082 to 0.092 m at RTF 0.41 to 0.49). No trend of the clearance
  with the real-time factor in the record. log/scenario_checks/race_secure/hall_compare.txt.
- [x] 4.3 A reviewer who did not do the work checks the diff against these tasks.
  P0/P1 reviewed 2026-12-14: no finding against the defaults (hall and rover values unchanged
  without --race-wheels; no PX4 parameter left behind through the scripts, S1_params.txt).
  Fixed from it: a race-wheels session fits no scenario (run_scenario.sh, runner.py, tests),
  --race-wheels refused outside speed_rate, sim_doctor shows RACE_WHEELS. Repeat after P2/P3.
  P2/P3 reviewed 2026-12-15 (read-only, race line and sampling): with the race switches off no
  difference in behaviour, by reading the code. Fixed from it: the order of choice a strict
  ordering; least violation ordered room first and bound to the lane limit; input check of the
  speed profile's curvature overload; the end offset kept after a plain plan; stale texts;
  `--race-samples` and `--race-combined-accel` refused without a race line; race counters reset
  after their report. The lane-limit rule was corrected once more after its test (no plan at
  all near the edge, design D2b).
  The fixes reviewed 2026-12-15 by a third reader (read-only): race off inert, the order and
  the moves sound, the test of the lane-limit rule sound. Fixed from it: candidates within
  every limit that are all blocked count as "one that stays" (no test: the candidates' layout
  hardly leaves a gap between the room and the limit); the curvature overload of the speed
  profile resets its reach speed. Left open: task 6.7.
  Final review 2026-12-17 (an agent that had not seen the work, reading only; scope: the
  Monza tool, course file and tests, the barrier rule in geometry.py, race_lap_monza and its
  guard tests, the gate of commit 1bc511d, and these tasks). Clean: the gate's maths and its
  isolation (hall and rover sessions do not reach it), no hall or rover file touched, the
  limits of race_lap_monza recompute. Findings, each checked by me in the code:
  - The barrier rule looks at every other piece of the road, not only a neighbouring bend,
    and drops whole boxes: two legs of a road closer than 0.3 m (line to barrier) would lose
    the barriers between them and the course would be accepted. Confirmed, not changed (no
    such course exists; a limit along the road would need a number without a reference).
    Said in the code; the boxes left out are now pinned by a test for both courses
    (race_monza: two, right of the main straight's last 3 m before the first chicane;
    race_original: none).
  - That test only printed the boxes left out: it now asserts them. The marker test asserted
    little for Monza: it now pins 16 pairs and the five view places.
  - Comments that did not match the code or the file, corrected: the piece the tool
    lengthens is after the Curva Grande (s 95.8), not at the Ascari exit; the lengthening
    runs only after a merge; the output has arcs only; the braking window; the course file
    said "steps of at most 25 m" where one gap is 26.15 m (it now states the largest gap);
    FOREIGN_TRACK_M's sum is 1.11 m, taken as 1.2.
  - The fit's constants (heading tolerance, penalty and closure weights, shortest piece) are
    the prototype's and not derived: said so in the tool; what they must achieve is tested
    on the output (fit within 0.10 m, loop closed, straights straight).
  - Attribution: the source's address added to the course file's header, the LGPL's to the
    notice, the attribution lines to the race line file, ODbL-1.0 and LGPL-3.0-only to
    package.xml beside Apache-2.0. Left for the user: whether a file derived from the
    LGPL-3.0 repository may be offered under the ODbL alone (decision of 2026-12-13).
  - Not changed: the braking radius of 3.0 m (the Parabolica, 4.1 m, and Lesmo 1, 3.6 m,
    get no braking pair of their own; 1.5), the fit's unused straight branches, the braking
    window not being cyclic (no effect on this file).
  - A guard test of mine named race_original for the Monza scenario (3 failures in the
    first container run, log/scenario_checks/monza/p4/first_test/): it now takes the
    scenario's course and also checks that a session on the other race track is refused.
- [x] 4.5 Tests that hold "race off = nothing changes": `RaceOff.DefaultGivesTheSamePlanAsBefore`
  and `RaceOff.KnownRaceLineChangesNothingOverADrive` (same commands and plans over a drive with
  and without a known race line; frenet test_race.cpp);
  `test_no_race_key_outside_the_race_parameter_file`, `test_follow_lane_defaults_have_race_off`,
  `test_every_scenario_but_the_race_lap_refuses_a_race_session`,
  `test_race_samples_and_combined_accel_need_a_race_line`, `test_race_speed_not_with_lane_borrow`
  (driving_scenarios/test/test_race.py). 2026-12-15: test_race 17 of 17, driving_scenarios 444
  of 444 (log/scenario_checks/race_secure/test_race4.txt, tests2_summary.txt).
- [x] 4.4 One-lane road and FollowLane: nav2_bringup finds no oncoming lane on a one-lane map
  and leaves FollowLane.lane_width_m at its default (not 0.65); settle before race speed work
  depends on it (P2).
  State 2026-12-16, read from the code: nav2_bringup sets the lane width only with
  `lane_borrow:=true` (`follow_lane_borrow_params`), and a race session refuses lane borrowing
  (start_sim_session.sh; test_race_speed_not_with_lane_borrow). So in a race session the
  function is not called and `lane_width_m` is 0 as in every session without borrowing, the
  hall included. With 0 the lane corridor is off and nothing else reads the width but the
  run-out watch's strip and the known-block tolerance, both part of borrowing or off in a
  race session. The race planner has its own room (`race_half_room_m`, `race_lane_limit_m`).
  So no race work depends on it. With borrowing asked for on a one-lane map the function
  returns no parameters ("no ... one side for the oncoming lanes"): there is no lane to
  borrow, the corridor stays off. That case has no test.
  Finish condition: a test in ackermann_nav2_bringup pins it on race_original's lane map (no
  parameters, the note names the missing side); the package's tests pass.
  Done 2026-12-16: `test_no_borrow_params_on_a_one_lane_map` (the lane map has a width and
  a frame, so the empty result comes from the missing side); 224 tests, 0 failures
  (brake_place/fix1/test_ackermann_nav2_bringup.txt).
## 5. Race line and sideways sampling (simulator only)
- [x] 5.1 Race line CSV, route graph on it, planRace (least violation; the combined limit as a
  switch, off): unit tests (test_race, test_plugin, test_frenet_planner, test_closed_loop,
  course_map). Evidence: log/scenario_checks/race_line/NOTES.md, test_final.txt.
  2026-12-15 on the final code: six packages 0 failures but px4_bringup's style checks (first
  run, tests_run.txt); after the review fixes driving_scenarios 444 and ackermann_nav2_bringup
  202 of 202 (tests2_summary.txt), frenet_pursuit_controller 234 of 235 (tests3_summary.txt:
  the one failure a test with a wrong start state, corrected, test_race 17 of 17 in
  test_race4.txt). All under log/scenario_checks/race_secure/. Measured there: from 0.18 m off
  the centre and heading out the plan of least violation reaches 0.230 m, the plain plan 0.316 m.
  After the last two review fixes: test_race 17, test_plugin 28, test_frenet_planner 10,
  test_closed_loop 11, 0 failures (tests5_summary.txt); the package's long suites were not
  rerun after them (the changed lines are reached through planRace only).
- [x] 5.2 5 m/s lap with sampling passes, Rover Speed Rate, race profile 5 m/s.
  R5b (2026-12-14, 128 candidates, before least violation): PASS, moving 59.8 s (lane centre
  68.1 s), lane max 0.157 m, race-line deviation p95 0.058 / max 0.102 m, RTF 0.46
  (log/scenario_checks/race_line/run_R5b.log).
  R5c (2026-12-15, final code, combined limit off): PASS, moving 59.6 s, lane max 0.153 m,
  race-line deviation p95 0.059 / max 0.122 m, 332 plans, none of least violation, 7 plain
  plans at the path's end; plan mean 3.5 / max 23.0 ms (35 above 10 ms; planRace alone 1.6 /
  4.4 ms). RTF 0.35, below 0.40: indicative only (log/scenario_checks/race_secure/run_R5c.log).
- [x] 5.3 7 m/s lap passes. 0 of 3 on 2026-12-14, one run each, samples on: R7 ABORTED at
  s 80 (0.31 m from the lane centre); R7b (`race_combined_accel` true) ABORTED at s ~82; R7c
  (false) goal succeeded but lane max 0.202 m (limit 0.197: FAIL), RTF 0.36. Cause open
  (design, Open problems; log/scenario_checks/race_line/NOTES.md,
  artifacts/ai/race-track/evidence/r7_slide/).
  Passes since D9 to D13: 2026-12-16 on a4c9106, W7b PASS, lane max 0.130 m, real-time factor
  0.424 (and two indicative laps, PASS; task 7.3 holds the rule of two valid laps).
## 6. From the review of 2026-12-15 (design, Open problems)
- [x] 6.0 P0: the offline line inside the physical limits: width = 0.197 m less the tracking
  error measured at that speed (6.4), compared with a minimum-time line at the profile's
  limits; the online planner's hard bound is the lane limit, its cost pulls to that line (6.2).
  The track's edge stays the painted lines (the judge's 0.197 m) unless the user says the
  barriers.
  2026-12-15, width only (log/scenario_checks/race_line_width/): the tracking error with the
  cost of D13 is 0.037 m at most above 3 m/s (one lap). A line with +-0.147 m (the planner's
  band) passes the rule set beforehand in the offline model (all laps finish, lane max 0.171 m,
  10 m/s lap 44.57 s against 44.88 s) but is NOT adopted: with it the plan of least violation
  of a rover too fast in the hairpin asks more sideways acceleration than the plain plan (3.65
  against 3.41 m/s^2 at station 7 m, the same at 8, 9 and 10 m), so the test
  `LeastViolationWhenTheRoverIsOffCentreOrTooFast` fails on a property, not on a number of the
  old line. The course keeps the 0.10 m line. Open: the user decides whether 0.3 s a lap is
  worth that and the smaller margin (0.026 m to the border in place of 0.067 m); the
  minimum-time comparison was not started.
  Closed 2026-12-16 by decision, not by its comparison (the user left the open questions to
  me): the 0.10 m line stays. The wider line fails a safety property (above), and 0.31 s of
  44.9 s (0.7 %) does not outweigh that and a margin of 0.026 m. The comparison with a
  minimum-time line was not made and is dropped: it needs a new optimiser for a gain nobody
  has measured. It comes back if the lap time becomes the goal.
- [x] 6.1 Race sampling in the package's offline closed-loop model (test/closed_loop.hpp,
  delay_chain.hpp) at 5, 7 and 10 m/s: seconds a run, repeatable; the simulator then confirms.
  State 2026-12-16: the model is `SimSpeed.DISABLED_RaceSteeringLaw` (test_sim_speed.cpp);
  8 laps at 5, 6, 8 and 10 m/s take about 2 s and gave byte-identical tables in two runs
  (leftovers67/sweep/base/diff.txt). Missing for this task: a run at 7 m/s, and the model's
  largest lane offset beside the simulator's at the same speeds.
  Finish condition: the model at 5, 7 and 10 m/s on both plants, run twice: all laps finish,
  the two tables are identical, the run time is recorded; a table of the model's largest
  lane offset against the simulator laps' at 5, 7 and 10 m/s (ladder laps of 2026-12-15 and
  the 10 m/s laps since). No pass mark on the agreement: the difference is reported.
  Result 2026-12-16 (brake_place/sim/model/): two runs of 6 laps, 1.39 and 1.42 s, tables
  byte-identical, every lap finishes. Largest lane offset, model (plant as measured / slow)
  against the simulator laps (PX4 Rover Speed Rate, race profile; ladder laps V5, V7 and the
  10 m/s laps C1, T1, T2, L1 and the lap of 6.6):
    5 m/s: model 0.130 / 0.118 m, simulator 0.116 to 0.124 m (3 laps);
    7 m/s: model 0.128 / 0.116 m, simulator 0.122 to 0.127 m (3 laps);
   10 m/s: model 0.130 / 0.119 m, simulator 0.119 to 0.139 m (5 laps).
  Lap time at 10 m/s: model 44.9 / 45.1 s, simulator 46.3 s. So the model's largest offset
  is within about 0.01 m of the simulator's range at each speed and its lap is 1.3 s
  shorter. Most simulator laps ran below a real-time factor of 0.40 (section 7).
- [x] 6.2 P1: a cost that follows the references (to the race line and its speed, no time
  term), or a room equal to the offline line's; decided with 6.1; the sample numbers rechecked.
  2026-12-15: no time term (`race_w_time: 0.0`, design D13) with the border rule (D12), chosen
  in the offline model (race_ladder/cost_line/compare.txt: 0.130 m at 10 m/s against 0.209 m
  and 0.165 m with time first). Unit tests pass (test_race 20, test_plugin 28, test_sim_speed 8,
  test_steering_law 2, bringup 223). Simulator, PX4 Rover Speed Rate (race_ladder/cost_line/,
  race_ladder/review_fix/): hall lane keep PASS (0.024 m, real-time factor 0.58); 10 m/s lap C1
  PASS, lane max 0.133 m, 46.26 s, real-time factor 0.44, 3 % of the plans end off the race
  line (31 to 35 % with time first), the rover within 0.037 m of the race line above 3 m/s
  (p95 0.027 m). Lap C3 FAIL after 11 s on the start straight, not by the planner: a gap of
  0.43 s between lane frames at 10 m/s (4.3 m, every fit before and after it valid), the
  position check's 4.0 m rule, goal cancelled (7.6, design P7).
  With the transport profile of 6.8: laps T1 and T2 PASS, lane max 0.120 m (three passing laps
  with this cost: C1, T1, T2). The sample numbers and the other three weights were not
  rechecked: moved to 6.7.
- [x] 6.3 P2: the speed plan brakes from the rover's own speed at the limit, no step in the
  command.
  Closed 2026-12-16 by the third design below (design D14): the command, not the plan, is
  held to a ramp where it follows a plan. The commands of zero stay steps: task 6.9.
  The step at station 77 to 80 m in the 5 and 6 m/s laps was not this one (7.2, design D9).
  State on 2026-12-15, before any change (10 m/s laps C1, T1, T2, scenario samples): the
  rover's speed falls by up to 3.2 to 3.3 m/s^2 over 1.0 s and 3.6 to 3.9 m/s^2 over 0.3 s
  against the plan's 3.0. Read from the code: a new plan's profile starts at
  min(start speed, ceiling), and a candidate counts as within reach up to 0.1 m/s above its
  ceiling (`speed_tolerance_mps`), so each new plan may drop the command by up to 0.1 m/s at
  once; the offline model's largest fall between two cycles is 0.22 to 0.32 m/s where 3.0
  m/s^2 x 0.044 s is 0.13 (0.94 m/s once, a plan of least violation). That these drops are the
  cause of the measured 3.3 m/s^2 is a hypothesis; step 1 below settles it.
  Finish condition, fixed before the change:
  1. Diagnosis in the offline model, no code change: each fall of the command between two
     cycles, with whether a new plan started there and that plan's start speed and ceiling.
     The change below is made only if the falls above the braking limit sit at new plans.
     Done 2026-12-15 on the simulator laps instead of the model (per-plan records of T1, T2,
     H1: `start_v` against `profile_v0`): 23 or 24 of about 207 plans of a lap drop the command
     at their start, by at most 0.10 m/s (the reach tolerance), once by 0.13 m/s (the one plan
     of least violation, T1). So the falls at once do sit at new plans. They are NOT the main
     cause of the 3.2 to 3.3 m/s^2: in the strongest 1.0 s of braking of each lap the drops add
     0.03 to 0.17 m/s^2, while the plans' own start speeds already fall at 3.1 to 3.3 m/s^2.
     The rover runs 0.1 to 0.3 m/s faster than the profile while braking (speed tracking), so
     it passes the profile's stations sooner and a profile set over distance falls faster in
     time (3.0 x v / v_profile). The change is still made for the drops and for the plan of
     least violation (lap L10: a start 1.9 m/s below the rover, then the spin); the 3.2 to
     3.3 m/s^2 is expected to stay.
  2. Change, race build of the speed profile only (`SpeedProfile::build` from curvatures, whose
     one caller is the race planner): the profile starts at the start speed and, where that is
     above the ceiling, brakes at `decel_max` until it meets the profile of today. The reach
     value (`maxStartSpeed`) and with it the choice of the plan stay as they are.
  3. Unit tests: start 0.05, 0.5 and 2.0 m/s above the ceiling: speed at the start = start
     speed; no station-to-station fall beyond `decel_max`; equal to today's profile from where
     they meet; `maxStartSpeed` unchanged. Start at or below the ceiling: every existing test
     passes unchanged. The other build (hall and rover) has no changed line.
  4. Offline model, 5, 6, 8, 10 m/s on both plants: all laps finish; largest lane offset of a
     lap at most 0.190 m and at most 0.010 m above its value before; at cycles where a new plan
     starts the command falls no more than at the cycles between plans (0.01 m/s for the grid).
  5. Simulator, PX4 Rover Speed Rate: guard tests, hall lane keep as before, one 10 m/s lap
     PASS; the speed loss over 1.0 s and 0.3 s reported against the numbers above.
  WITHDRAWN 2026-12-15 before any code change (steps 2 to 5 not done): braking from the
  rover's own speed at only `decel_max` is worse than the drop, by calculation. Under the same
  braking an excess in v^2 stays: 0.1 m/s too fast at 8.44 m/s is 1.7 m^2/s^2, which at a bend
  of radius r taken at 3.0 m/s^2 gives 3.0 + 1.7 / r sideways (4.7 m/s^2 in the hairpin of
  1.0 m, 3.6 at 3 m). The drop is what brings the rover back onto the braking curve; it costs
  0.03 to 0.17 m/s^2 in the strongest second of braking (step 1). The existing test
  `LeastViolationWhenTheRoverIsOffCentreOrTooFast` states this property (the plan of least
  violation asks less sideways acceleration than the plain plan: 3.03 against 3.20 m/s^2
  today) and would fail with the change (expected about 5 m/s^2; not run).
  What stays open is the large drop inside a bend (L10: 1.9 m/s, braking at 3 to 7 m/s^2,
  spin): how hard the rover may brake there is the grip left beside the sideways load, which
  is not measured. So 6.4 (grip) comes first; then this task: shed the excess at the measured
  grip limit, less on a curved stretch.
  Second design, 2026-12-16, after 6.4. Measured there: a step of the speed command spins the
  rover (PX4 goes to full reverse), a ramp does not, up to 7 m/s^2 straight and 6 m/s^2 on a
  circle at 3.0 and at 4.5 m/s^2 sideways. Read from the configuration: the race session's
  velocity smoother limits a falling command to 6.0 m/s^2, but on wall time, so at a real-time
  factor of 0.4 a drop passes at about 15 m/s^2 of simulated time (that this made the spin of
  lap L10 is a hypothesis: L10 has no record of the command). So the fall is bounded where
  simulated time counts, in the plan's own profile.
  Finish condition, fixed before the change:
  a. Change, race build of the speed profile only: a profile whose start speed is above its
     ceiling starts at the start speed and falls at `race_shed_decel_mps2` until it meets
     today's profile; from there it is today's. Value 6.0 m/s^2, in the race file only: the
     highest ramp measured to be followed on the circle (6.4, item 3) and the race smoother's
     own limit. (Corrected 2026-12-16: on the circle the ramp of 6 was driven without a spin
     but reached only 4.7 to 5.5 m/s^2; the highest ramp followed there is 5.) Default 0 = today's profile, for every other configuration. The ceiling
     (`maxStartSpeed`), the reach rule and the choice of the plan do not change; at a stop
     on its grid the profile is at the minimum speed, as today.
  b. Unit tests: starts 0.05, 0.5 and 2.0 m/s above the ceiling, before a bend and inside
     one: speed at the start = start speed; no fall between two stations beyond the shed
     deceleration; equal to today's profile from where they meet; `maxStartSpeed` as today.
     A start at or below the ceiling, and every start with the value 0: equal to today's
     profile at every station. A profile that stops on its grid is at the minimum speed at
     the stop for every start speed.
  c. Every existing test passes unchanged. An existing test that fails is not edited: its
     numbers go to the user.
  d. Offline model at 5, 6, 8 and 10 m/s on both plants: all laps finish; largest lane offset
     of a lap at most 0.190 m and at most 0.010 m above its value before; under race plans
     (kinds race and least_violation) the command falls between two cycles by at most 6.0 x
     the cycle time + 0.02 m/s; falls under the plain plan are reported beside it.
  e. Guard tests (the hall and rover files leave the value at 0) pass; simulator, PX4 Rover
     Speed Rate: hall lane keep as before, one 10 m/s lap PASS with its real-time factor.
  f. The diff reviewed by an agent that has not seen the work.
  Result of the second design, 2026-12-16 (log/scenario_checks/shed/; not committed): built,
  258 + 223 tests pass, no existing test edited; offline model: all 8 laps finish, lane max
  unchanged (at most 0.130 m), 7 laps identical, in the eighth the largest fall of the command
  between two cycles goes from 0.94 to 0.50 m/s. Point d is NOT met: falls of 0.32, 0.30 and
  0.50 m/s against 0.284. The review (point f) and the code agree on why the design cannot
  meet it: a new plan is anchored at the rover's station, but the command is read
  `speed_latency_s` (0.10 s) plus one cycle ahead on it, so the first 0.144 s of a new profile
  is never commanded and a slope limit in the profile does not limit the command; plans
  within reach are not touched at all; and the falls of 0.30 to 0.32 m/s come from two
  consecutive plans that differ just ahead (the same with the shed on and off). The review
  also found a new step at the edge of the stop region and no test of the shipped value in
  the planner. Point d stands as written, so the design changes.
  Third design, 2026-12-16: the profile change is taken back; the command itself is limited.
  a'. Change, race sessions only: where the controller follows a plan's profile, the speed
     command falls between two cycles by at most `race_cmd_decel_mps2` x the cycle time
     (simulated time). The stop branches (end of the path, hold for an obstacle or for the
     view, stop point reached) command zero at once, as today. Value 6.0 m/s^2, in the race
     file only: the race velocity smoother's limit for a falling command, which is paced on
     wall time and therefore looser by 1 / real-time factor in a slowed simulator; ramps of
     this size did not spin the rover (6.4, item 3), a step did. Default 0 = no limit, for
     every other configuration. The speed profile, its ceiling, the reach rule and the planner
     have no changed line against eb04043.
  b'. Unit tests on the controller's core: with the limit, a new plan whose profile lies
     2.0 m/s below the command in force brings the command down by at most 6.0 x the cycle
     time per cycle until it meets the profile; without the limit in one step (today's
     behaviour, pinned); a rising command and a fall slower than the limit pass unchanged; the
     stop at the end of the path comes at the same cycle with and without the limit; after a
     reset the first command is not held up by the last command of the run before. Guard
     tests: 0 in the hall and rover files, 6.0 in the race file.
  Points c, d, e and f as above, unchanged.
  Result of the third design, 2026-12-16 (log/scenario_checks/cmdlimit/; simulator and offline
  only, not tested on the rover). All points met.
  a'. Read from the diff: the limit sits in the profile-following branch of
     `FrenetPursuit::step` only, behind `race.enabled` and `race.cmd_decel > 0`; it only raises
     the command (`max`), by the time since the last command on the node clock. The three stop
     branches are not touched. A cycle that computes no command (no path, off path, needs
     reversing) and `reset()` forget the last command. speed_profile.cpp/.hpp, race_planner.cpp
     and test_race.cpp are equal to eb04043 (fix1/unchanged_four_files.txt, empty diff).
  b'. test_cmd_limit, 9 tests, all pass. Each new behaviour has a test that fails when the
     line is broken on purpose (mutations/, fix1/mutations/): no limit, limit on the stop,
     no clearing at reset or after a cycle without a command, the control period instead of
     the time passed, a limit on rises.
  c. frenet_pursuit_controller 263 tests, ackermann_nav2_bringup 223, driving_scenarios 444:
     0 failures (38 skipped in the first: the disabled model tests, as before). No existing
     test edited; the guard asserts were added (0 in the hall, sim and rover files, 6.0 in the
     race file).
  d. Offline model (fix1/conditions.txt; 5, 6, 8, 10 m/s, plants measured and slow). With the
     limit off: every column of before equal to shed/model_before/table.txt. With the limit
     on: 8 of 8 laps finish; largest lane offset 0.117 to 0.130 m, at most 0.001 m above
     before; largest fall of the command between two cycles under race plans 0.215 to
     0.264 m/s against the bound 0.284 (before: 0.322, 0.297 and 0.939 in three laps); under
     the plain plan 0.195 to 0.264 (before: up to 0.303). Lap times equal but one (45.06 s
     against 45.14 s, the lap with the plan of least violation).
  e. Simulator, PX4 Rover Speed Rate (sim/): hall lane keep (speed profile sim, 2 m/s) PASS,
     lane max 0.0218 m (0.0236 and 0.0205 m before), real-time factor 0.54, parameter read
     from the running node 0.0, doctor 0 FAIL. One lap of race_lap_original at 10 m/s (speed
     profile race): PASS, 46.32 s, real-time factor 0.422, lane max 0.119 m, position
     confirmed in 928 of 928 samples, 209 plans (0 of least violation, 8 plain), 15.2 lane
     frames per simulated second, speed loss 3.31 m/s^2 over 1.0 s and 3.70 over 0.3 s (as
     before, as expected in step 1), no tilt, parameter read from the running node 6.0.
     The controller's command recorded in that lap (`/cmd_vel_nav`, 1042 messages, median
     spacing 0.043 s; sim/cmd_falls.txt): largest fall between two messages 0.266 m/s; the
     one larger fall is the stop at the lap's end (0.30 to 0 m/s). By the messages' own
     stamps 4 of 304 falls are above 6.0 m/s^2 (up to 7.0, a pair 0.036 s apart); over two
     consecutive steps the largest is 5.3 m/s^2. The limit uses the time of the call, the
     stamp is set at publish (read from the code); that the excess is the jitter between the
     two is a reading, not measured.
  f. Reviewed by an agent that had not seen the work: a' to d met. Its findings, each checked
     in the code and fixed (fix1/): a stale last command after a cycle without one; the mean
     control period used where the time passed is meant; no test for a rising command that
     would catch a limit on both sides; two comments; a model column that was always 0.
  Known and left as it is: the command now falls in steps of about 0.26 m/s per cycle
  (23 Hz), coarser than the ramps of 6.4 (0.12 m/s per step); bends above 4.5 m/s^2 sideways
  were not measured with a ramp of 6; an obstacle stop that works through the profile is
  ramped at 6.0 like any other plan (the hold branches still command zero at once). The
  per-plan record still shows 34 of 209 plans starting below the rover's speed (at most
  0.115 m/s): the profile is unchanged, the command no longer follows that drop at once.
- [x] 6.4 P3: grip (skid pad, straight braking) and sideways tracking at 5, 7 and 10 m/s
  measured before any 10 m/s lap; the `feedforward_feedback` steering law tried at race speed.
  State 2026-12-15: the steering law is D10 (done); the sideways tracking per speed comes with
  the laps of section 7. Open: the grip. Read from the model (ackermann_rover.urdf, all four
  wheels): ODE friction `mu` 0.5, `mu2` 1.0, `fdir1` along the wheel's axis; if the simulator
  applies `mu` along the axis, the sideways limit is 0.5 g = 4.9 m/s^2 (hypothesis, to be
  measured). Needed by 6.3.
  Finish condition, fixed before the measurement (simulator, PX4 Rover Speed Rate, speed and
  yaw-rate commands given directly, positions and speeds from the simulator's own pose):
  1. Skid pad: circles of two radii, both directions once, the speed raised in steps so that
     v^2 / R goes from 2 m/s^2 to past the limit; per step the sideways acceleration reached
     (speed x yaw rate), the radius driven and the slip angle. The limit is where the reached
     value stops following the commanded one.
  2. Straight braking from two speeds to a standstill: peak and mean deceleration.
  3. Each number twice; a result counts if the two agree within 10 % and the rover stays
     upright; otherwise it is reported as inconclusive. No limit or setting is changed by
     this task.
  Measured 2026-12-16 (log/scenario_checks/grip/table.txt and NOTES.md; PX4 Rover Speed Rate,
  race configuration `--race-speed 10`, commands on /cmd_vel, pose from Gazebo; real-time
  factor 0.57 to 0.78; on the plain warehouse floor without a course, not on the race floor,
  which like this one sets no friction of its own (read from the code, not measured)):
  1. Skid pad. R 4.0 m: 6.5 m/s^2 sideways is held in both directions (two runs each: 6.50,
     6.50, 6.50, 6.50; radius 4.00 m, slip 0.1 to 0.3 deg, steering at 8 % of its stop), 7.0
     is not (five runs: 6.46 to 6.76 reached, radius 4.1 to 4.4 m, slip up to 26 deg,
     steering not at its stop). R 1.0 m (tightest radius of the race line 0.988 m): the mode
     node's yaw-rate limit of 2.2 rad/s widens the circle above 4.84 m/s^2; there 6.6 is held
     (radius 1.37 m, three of four runs within 1 %) and 7.0 is not (6.55 to 6.81, four
     runs). The same limit at both radii, so it is the tyres': between 6.5 and 7.0 m/s^2
     (0.66 to 0.71 g). The 0.5 g read from the model's `mu` is refuted; why the simulator
     gives more is not known. No tilt (roll and pitch below 0.02 deg).
  2. Straight braking by a step to zero speed (PX4 sets no deceleration limit: `RO_DECEL_LIM`
     -1; the throttle goes to full reverse): the rover SPINS in four of four runs (yaw change
     49 to 347 deg, upright) and stops in 2.1 and 2.35 m from 5.1 m/s and in 5.0 m from
     8.3 m/s. Mean deceleration from 90 to 10 % of the speed: 6.8 and 7.1 m/s^2 from 5 m/s
     (counts); 7.6 and 9.1 from 8 m/s and every peak value: inconclusive (apart by more than
     10 %; the spin distorts the speed at the rear axle).
  So a step of the speed command to zero at race speed spins the rover, and the braking the
  rover follows without a spin is not known from the step runs.
  3. Braking by a ramp of the speed command (grip/table_ramps.txt, 29 runs, same session
     settings, real-time factor 0.52 to 0.88): no spin in any run. Straight from 8.3 m/s,
     ramps of 3, 4, 5, 6 and 7 m/s^2 (two or three runs each): followed (reached 2.99, 3.98,
     4.96, 5.95, 6.89 m/s^2 between 90 and 10 % of the speed; yaw change at most 0.13 deg;
     the speed up to 0.57 to 0.98 m/s behind its command; stopping distance 6 to 19 % above
     v^2 / 2d). On the circle of 4.0 m, turning left, the yaw-rate command following the
     speed command, ramps of 3, 4, 5 and 6 m/s^2 (two runs each) from 3.0 m/s^2 and from
     4.5 m/s^2 sideways: yaw within 1.3 deg of the commanded one, slip at most 0.3 deg; the
     reached deceleration follows up to 5 (4.8 to 4.9) and is 4.7 to 5.5 for the ramp of 6;
     the circle driven widens with the ramp (mean radius 4.9 to 6.3 m). PX4's throttle
     (17 runs with a log): -0.06 to -0.33, never the full reverse of the step runs.
     Not measured: ramps above 7 (straight) and 6 (circle), a right-hand circle, a sideways
     load above 4.5 m/s^2, the race floor. So the limit of braking by a ramp is above the
     range driven; a step is what spins the rover.
- [x] 6.5 P4: the reference line on gently curving paths. A fix at the source touches hall
  code: the user decides.
  Closed 2026-12-16 by decision, without a change (the user left the open questions to me):
  the route spline is not touched. Reasons: race work leaves hall code and every existing
  scenario as they are (user, 2026-12-14 and 2026-12-15), and a change there needs the whole
  hall suite, which the user does not want rerun now (2026-12-15). In the race path planRace
  already takes the curvature from the race line; what is left of the spline's false
  curvature (steering and the plain plan on a race line path) is inside the tracking error
  measured in 6.0 (0.037 m at most above 3 m/s, one lap). It comes back, with the hall
  suite, if a hall scenario shows it.
- [x] 6.6 Plans over 10 ms: cause (R7c: max 26.3 ms, planRace alone 7.1 ms).
  State 2026-12-16, measured in the closing summaries of the 14 ladder laps and of lap L1
  (race_ladder/final_steps/sim_V*.log, cmdlimit/sim/run_L1.log): planRace alone is above
  10 ms in no plan (largest 2.4 to 9.2 ms per lap); the whole plan is above 10 ms in 0 to 32
  of 250 to 270 plans per lap (largest 9.5 to 27.6 ms); the mean plan takes 1.1 to 1.9 ms
  longer than the mean planRace. Read from the code: the plan's timer also covers the
  candidate record that `--race-samples` switches on (the candidates of every 5th plan with
  all their points, about 110 kB of text per write, and one row per plan, each flushed), and
  every one of these laps recorded it. That the record is where the time goes is a
  hypothesis.
  Finish condition, fixed before the run: one 10 m/s lap of race_lap_original without
  `--race-samples`, PX4 Rover Speed Rate, same code. If the record is the cause, no plan is
  above 10 ms and the mean plan takes less than 0.5 ms longer than the mean planRace; then
  the cause is the record. Otherwise the hypothesis is refuted and the timer is split
  further before anything else. A change to how the record is written is not part of this
  task.
  Result 2026-12-16 (log/scenario_checks/slowplans/, PX4 Rover Speed Rate, race profile at
  10 m/s, one lap, real-time factor 0.43): without the record the lap has no plan above
  10 ms; the plan takes 2.303 ms in the mean and 3.767 ms at most, planRace alone 2.299 and
  3.765 ms (204 plans). So the mean plan is 0.004 ms longer than planRace where it was 1.1 to
  1.9 ms longer in the 15 laps with the record. The cause is the candidate record: its file
  writes sit in the control cycle. The lap itself: PASS, lane max 0.139 m, position confirmed
  in 927 of 927 samples.
  Open, not part of this task: every lap that proved a change so far ran with the record
  on. The candidates are written at every fifth plan, so such a plan took 6 to 9 ms longer
  in the mean (5 x the mean difference, calculated) and up to about 20 ms longer; the
  control period is 43 ms. Whether that changes a lap's result is not measured.
  Settled 2026-12-16 (my choice, no code change): the record is a tool for diagnosis and
  plots, and a lap that proves something runs without `--race-samples`, as a vehicle's
  control loop runs without a dump of every candidate. The proof laps since then ran
  without it (slowplans/, stop_ramp/r4/: session start lines in NOTES.md). A session
  started with `--race-samples` says at its start that its laps are for diagnosis. Writing
  the file from a second thread was not built: planRace alone also takes longer when it
  collects the candidates (largest 2.4 to 9.2 ms per lap with the record, 3.8 ms without;
  different laps, so indicative), so a recorded lap would still not be the lap that is
  proven.
- [x] 6.8 P7: simulator sessions run Fast DDS with a larger shared-memory segment, so camera
  images reach the lane node complete (user, 2026-12-15: "add the profile to simulator
  sessions"). Simulator sessions only; the rover's profiles stay as they are. Proof: the stack
  up without FAIL, the lane node receiving the camera's 30 frames per simulated second, the
  hall scenarios as before, 10 m/s laps.
  Done 2026-12-15 (log/scenario_checks/transport_profile/, PX4 Rover Speed Rate):
  `config/fastdds_sim_session.xml` (16 MB segment, the value measured in the A/B) in the
  session environment of `scripts/start_sim_session.sh`. Hall session up, doctor 0 FAIL, no new
  ERROR line; the lane node receives 30.26 frames per simulated second (19 to 21 before).
  Hall: lane keep PASS 0.021 m (0.025), stop_for_box PASS with a stop error of 0.091 m (0.075
  to 0.095 m over nine earlier runs), pass_box_on_straight PASS 0.185 m (0.180). 10 m/s laps
  T1 and T2 PASS, lane max 0.120 m both, 45.8 and 46.3 s, real-time factor 0.37 and 0.43,
  position confirmed in every sample, 15.1 lane frames per second with no gap above 0.066 s.
  The 16 MB segments exist only while a session runs.
  From the review of the profile, done 2026-12-15 (log/scenario_checks/profile_hardening/):
  the start refuses without the profile file (return code 1, nothing started); the stop runs
  `fastdds shm clean` in the container, which removes only files no running process holds
  (first run: 67 left-over segments of earlier sessions and 1 port removed, /dev/shm from 336
  to 203 files; no 17.5 MB file left after a stop, also with one node killed before it; with
  no session running it removes nothing). test_sim_doctor.sh 96, test_verify_agent_work.sh
  142, driving_scenarios 444 pass. Not explained: after `kill -9` of one node the number of
  17.5 MB files was 28 where 29 was expected (kill.txt holds the two counts only). The tool
  leaves port files that have no lock file (99 of 52 kB each lay there before and after).
  After the review of these changes (log/scenario_checks/profile_hardening2/): run with a
  session up, the tool reports 58 ports and 58 segments in use and removes nothing (the file
  names in /dev/shm are the same before and after; the lane node receives 30.4 and 29.9 frames
  per simulated second before and after; doctor 0 FAIL, no new ERROR line). The cleanup has a
  30 s limit, and the start checks the file where the nodes read it (the main checkout).
- [x] 6.7 From the review of the fixes (2026-12-15), all race-only and small: two tests are
  weaker than their names (RoverThatCannotStayOnTheTrack... does not check that the least
  excursion is taken; RoverInTheRoomButTooFast... may have no candidate beyond the room, so it
  may not test "room first"); `race_end_reported_` is never set (the plan count alone stops a
  second report); deactivate() reads the race counters without the lock.
  From 6.2 and its reviews: the sample numbers (128 candidates, horizons) and the weights of
  the line, switch and jerk terms are first values, not rechecked; the candidate record holds
  no reach value, so `RoverAlreadyOutsideTheTrackGetsTheLeastExcursionWithinReach` compares
  against all candidates (holds in its fixture only).
  2026-12-15: the candidate record now holds `reach_evaluated` and `within_reach` (record
  only), and that test compares within reach. Still open (review): in its fixture the
  candidates within reach may all have the same excursion (the rover's own 0.25 m), in which
  case the comparison cannot fail; the spread was not measured.
  Finish condition, fixed 2026-12-16 before the change (no parameter changes):
  1. `race_end_reported_` is removed: it is never set to true; the plan count, which the
     report sets to 0, is what stops a second report. No change in behaviour.
  2. `deactivate()` reads and resets the race counters under `mutex_`, as `reset()` does.
  3. Tests. `RoverThatCannotStayOnTheTrack...` also checks, from the candidate record, that the
     plan taken has the least excursion among the candidates within reach. In it and in
     `RoverAlreadyOutsideTheTrack...` the excursions of the candidates within reach are
     asserted to differ by more than 1 mm (the ranking's quantum is 0.2 um), so the
     comparison can fail; a fixture without that spread is changed until it has it. With the
     room term of the least-violation ranking inverted on purpose both tests fail; restored,
     they pass. `RoverInTheRoomButTooFast...` stays: its comment already names what it does
     not test and the test that does.
  4. The closing summaries of the kind "reset" (V8a, V9b) explained from their logs.
  5. Sample numbers and weights: their effect measured in the offline model (race file, 5, 6,
     8, 10 m/s, both plants): the weights of the line, switch and jerk terms each at half and
     at double (jerk also 0), the end-offset step at half and at double, 4 and 16 horizons
     over the same 0.3 to 0.75 s. Per variant: laps finished, largest lane offset, largest
     distance from the race line, lap times. Rule: a value stays unless a variant finishes
     all laps, lowers the largest lane offset of the 8 laps by 0.010 m or more and makes no
     lap more than 1 % longer; such a variant is driven in one 10 m/s lap before any value
     changes.
  6. Build clean; the package's tests pass with no existing assertion removed; the diff
     reviewed by an agent that has not seen the work.
  Point 4, 2026-12-16 (measured, race_ladder/final_steps/sim_V8a.log, sim_V9b.log, sim_V8b.log):
  in V8a and V9b the controller server logs "Reached the goal!" first and the planner's
  summary 0.1 ms later, from the reset that follows every goal; in V8b the summary ("end of
  the path") comes first and "Reached the goal!" 0.3 ms later. So in those two laps Nav2's
  goal check passed in a cycle before the controller's own stop at the end of the path. Both
  summaries hold the whole lap's counts (257 and 265 plans); nothing is lost and no tool
  reads the label (searched scripts/ and driving_scenarios). No change.
  Result 2026-12-16 (log/scenario_checks/leftovers67/ and fix1/; offline only):
  1. The flag is gone (no reference left). Read from the code at eb7a6b5: it was assigned
     false in two places and never true, so the three conditions it stood in do not change.
  2. `deactivate()` takes `mutex_` in a scope of its own round the counters' read and the
     report. Read from the code: nothing in that scope locks again. No test drives it with
     race plans counted, and the laps so far end by "end of the path" or "reset".
  3. Measured before the change: `RoverThatCannotStayOnTheTrack...` had no candidate within
     reach at all (at 1.8 m/s the ranking decided by reach alone), and in
     `RoverAlreadyOutsideTheTrack...` the 36 candidates within reach differed by 0.2 mm, so
     neither comparison could fail. Now: the first starts at 1.55 m/s with dd 0.2 (7 within
     reach, 0.216 to 0.235 m), the second with dd 0.1 (13 within reach, 0.273 to 0.282 m);
     both check, from the candidate record, that the plan taken is within reach and has the
     least excursion among those within reach, with a spread above 1 mm asserted. The old
     start state of the first is kept as a test of its own (no candidate within reach: the
     least reach violation is taken). No existing assertion removed.
     Mutations (fix1/mutation_*.diff and .txt): the room term inverted fails both tests (and
     `LeastViolationWhenTheRoverIsOffCentreOrTooFast`). Room ranked before reach fails
     `RoverAlreadyOutsideTheTrack...` and `PastTheBorderTakesAReachableCandidate...`, not the
     first test: in its fixture the candidate of least excursion is itself within reach, so
     it cannot tell the two orders apart. The first fixture sits at the upper edge of its
     window (fix1/fixture_scan.txt: candidates within reach from 1.40 to 1.55 m/s, none from
     1.60 m/s); it fails on its own assertions if the reach moves.
  5. The model (leftovers67/sweep/summary.txt; 11 variants of 8 laps, all laps finish): no
     variant meets the rule, every value stays. Largest lane offset of the 8 laps: 0.130 m
     today; weights of the line and the switch at half and double 0.130 to 0.134 m; jerk
     weight 0.005 and 0.02 0.130 m, without the jerk term 0.147 m and a lap 1.5 % longer;
     end-offset step doubled (72 candidates a plan) 0.140 m, halved (240) 0.133 m; 4 horizons
     (64) 0.131 m, 16 (256) 0.130 m. So within a factor of two the values hardly act in
     these laps, a coarser step and no jerk term are worse, and more candidates gain nothing.
     That is a measured insensitivity, not a proof that the values are the best. The
     column "largest distance from the race line" is 0.085 m in 95 of 96 laps: it is the
     start, where the rover stands 0.0855 m beside the line, and says nothing here.
  6. frenet_pursuit_controller: 263 tests, 0 failures, 38 skipped (the disabled ones) on the
     tree before the fix round; the fix round changed test_race.cpp only, whose binary then
     passes 21 of 21 (20 and the test added; again after two comments were shortened,
     brake_place/step0_test_race.txt). Reviewed by an agent that had not seen the
     work: points 1, 2 and 5 without a finding; its two findings on the tests (the plan taken
     was not checked to be within reach; the old start state's branch was no longer driven)
     were confirmed in the code and are fixed.
- [x] 6.9 A command of zero at race speed is still a step (from 6.3 and 6.4): the
  controller's stop branches (end of the path, hold for an obstacle or for the view, stop
  point reached), Nav2's zero command after a controller failure and the zero at a
  cancelled goal. Measured in 6.4, item 2: a step to zero from 5 and 8 m/s spins the
  simulated rover (4 of 4 runs, upright), because PX4 goes to full reverse (`RO_DECEL_LIM`
  -1; a limit of 3 was tried on 2026-12-11 and rejected, scripts/start_px4_sitl.sh). In
  the laps so far the stop at the lap's end comes from 0.3 m/s. Open: which of these can
  occur above about 2 m/s in a race session, and whether a stop should be a ramp there
  (a longer stopping distance against a spin: the user decides for the obstacle stop).
  Decided 2026-12-16 (user: "make it more realistic choice"; the form and the place of the
  ramp are my choice): a stop at race speed is a ramp with the steering held, as on a vehicle
  that brakes at a limited deceleration. Reference, read in the source on 2026-12-16
  (Autoware Universe, passenger cars and shuttles, autoware_vehicle_cmd_gate, main branch):
  its last stage before the vehicle answers an emergency with velocity 0 at a fixed
  deceleration (`emergency_acceleration` -2.4 m/s^2) and the steering of the last command.
  Here the last stage before PX4 is rover_speed_rate_mode; the deceleration is the 6.0 m/s^2
  driven without a spin in 6.4, in simulated time.
  What reaches that stage today in a race session (read from the code and the race file):
  every zero of the controller and of Nav2 passes the velocity smoother, whose 6.0 m/s^2 is
  paced on wall time, so it is 6.0 / real-time factor in simulated time (13.6 m/s^2 at
  0.44; nothing above 7 was driven in 6.4); the node's own zero after 2.0 s without a
  command is a step; the collision monitor's approach zone is off. On a rover, where wall
  time is the vehicle's time, the smoother's ramp is 6.0 m/s^2 already.
  Finish condition (written before the change):
  1. rover_speed_rate_mode has a limit on how fast its speed setpoint falls (`max_decel`,
     m/s^2; 0 = off, the default: the node then sends what it sends today). A fall the
     limit allows passes unchanged, also in the steps of a command ramp (an allowance of
     0.1 s of the limit, two periods of the 20 Hz command); a faster fall reaches PX4 as a
     ramp of the limit, with the yaw-rate setpoint keeping the commanded curvature (yaw rate
     / speed; at a command of zero speed the last one). A rise is never limited. The time
     base is the node's clock, or a clock topic where one is named (`decel_clock_topic`,
     the simulator's /clock in the race file). Unit tests of the limit.
  2. Only sim_race_speed_rate.yaml sets it (6.0, /clock); a guard test pins that px4_bridge.yaml
     and the launch defaults leave it off, so hall, 2 m/s simulator and rover sessions send
     the setpoints they send today.
  3. Simulator, PX4 Rover Speed Rate, race session (`--race-speed 10`), commands on /cmd_vel
     as in 6.4: a step to zero from 5 and from 8 m/s, two runs each: yaw change at most 2 deg
     (the ramps of 6.4: 0.13; the steps: 49 to 347), upright, stopping distance at most
     1.25 x v^2 / (2 x 6.0) (the ramps of 6.4: 1.06 to 1.19). On the 4.0 m circle at
     3.0 m/s^2 sideways, a step to zero, two runs: no spin (slip at most 2 deg; 6.4: 0.3).
  4. A lap goal cancelled above 8 m/s on the straight: the rover stops with a yaw change of
     at most 2 deg.
  5. Unchanged: race_lap_original at 10 m/s PASS with no setpoint limited before the lap's
     end (counted by the node), race_brake_to_place PASS, the hall lane keep PASS at its
     earlier value (0.0205 to 0.0236 m), all three at a real-time factor of 0.40 or more.
  First look 2026-12-16 on the first build (log/scenario_checks/stop_ramp/table_steps.txt;
  PX4 Rover Speed Rate, race session, commands on /cmd_vel; real-time factor 0.68 to 0.78):
  a step to zero from 5.1 m/s (two runs): yaw change 0.02 and 0.01 deg, 2.29 and 2.31 m
  (limit 2.71), 6.2 and 6.1 m/s^2; from 8.3 m/s (two runs): 0.43 and 0.26 deg, 5.64 and
  5.72 m (limit 7.10), 6.0 m/s^2; upright. No command for 2.0 s from 5.1 m/s: the ramp
  begins 1.42 simulated seconds after the last command, 2.09 m from there, yaw 0.30 deg.
  On the 4.0 m circle at 3.0 m/s^2 sideways (two runs): the rover keeps turning while it
  brakes (radius 6.7 and 7.2 m), slip 0.40 deg in one run and 3.84 deg in the other (limit
  2: NOT met; 6.19 m/s^2 reached there, with the 3.0 sideways 6.9 m/s^2 in all, at the
  tyres' limit of 6.5 to 7.0 from 6.4).
  The 10 m/s lap: PASS, lane max 0.138 m, no setpoint limited in the lap.
  Review by an agent that had not seen the work, confirmed by the lead in the code:
  (1) with the clock topic named but silent the allowance never refills and the rover
  would not stop; (2) a stop through Nav2's smoother arrives with speed and yaw rate ramped
  apart, so the curvature taken from those commands is about 0 before the limit engages;
  (3) two unit tests missed a broken rule; smaller points in the report.
  Changed for these before the proof (the finish condition above stays, with these added to
  item 1): the limit's time base falls back to the node's own after 0.5 s without an
  advancing clock; the curvature held is the one of the previous command, taken while the
  allowance is full (first written here as "the last command whose speed did not fall";
  that rule kept the straight's curvature through a bend entered after braking and was
  replaced before the proof); the limit is a friction circle, sqrt(6.0^2 - sideways^2) and
  at least 3.0 (5.2 at the profile's 3.0 m/s^2 sideways: the grip runs followed ramps up to
  5 on the circle), so 6.0 holds on a straight; a negative value is refused with a warning.
  Proof of item 3 on that build, 2026-12-16 (log/scenario_checks/stop_ramp/r2/
  table_steps.txt and steps_rows.json, rechecked from the rows; PX4 Rover Speed Rate, race
  session, real-time factor 0.58 to 0.86; `max_decel` 6.0 and `/clock` read from the node, no
  clock fall-back in the logs):
  - Step to zero on /cmd_vel from 5.1 m/s (two runs): yaw change -0.01 and -0.01 deg, 2.24
    and 2.25 m (limit 2.72), 6.2 m/s^2. From 8.3 m/s (two runs): -0.09 and 0.16 deg, 5.94 and
    6.00 m (limit 7.15 and 7.13), 6.0 m/s^2. Upright, slip at most 0.04 deg. Met.
  - 4.0 m circle at 3.0 m/s^2 sideways, step to zero on /cmd_vel (two runs): slip 1.74 and
    1.80 deg (limit 2; before the friction circle 0.40 and 3.84), radius while braking 5.9
    and 6.2 m, 6.0 and 5.9 m/s^2. Met.
  - The same stop sent to the smoother's input (/cmd_vel_nav, two runs; not in the finish
    condition): slip 1.47 and 0.26 deg, radius while braking 8.6 and 5.9 m, 1.20 and 1.13 m
    from the first fall. At these real-time factors the smoother's ramp is 9 to 10 m/s^2 of
    simulated time, so the limit engages only at some of its steps.
  - No command for 2.0 s from 5.1 m/s: the fall begins 1.26 simulated seconds after the last
    command, 2.14 m from there (limit 2.72), yaw -0.05 deg.
  Second review by an agent that had not seen the work (2026-12-16; it ran the unchanged
  unit tests against 21 broken versions of the rules: 17 caught), confirmed by the lead in
  the code and changed:
  (1) a speed command that is not a number sent +0.6 m/s from standstill: such a command
  now counts as a stop; (2) after a fall, a rise and a stop within about 0.1 s the held
  curvature was the one from before the rise: a command that raises the speed now renews
  it; (3) a clock message arriving once during the fall-back paused the ramp for 0.5 s: the
  fall-back now holds until the clock advances.
  Confirmed and not changed (design D15, known limits): a controller ramp a little faster
  than the friction circle in a tightening bend gets the old curvature in about one
  setpoint in 3.5; the first updates of a stop through the smoother pass its falling yaw
  rate. No setpoint was limited in a lap.
  Proof on the final limiter build, 2026-12-16 (log/scenario_checks/stop_ramp/r4/, PX4 Rover
  Speed Rate, race session; the laptop was in use, real-time factor 0.23 to 0.50):
  - Item 3 repeated, one run each (table_steps.txt, steps_rows.json): step to zero from
    8.3 m/s: yaw -0.17 deg, 5.83 m (limit 7.14), 6.0 m/s^2; 4.0 m circle on /cmd_vel: slip
    1.13 deg (limit 2); the same through the smoother (/cmd_vel_nav, not in the finish
    condition): slip 1.97 deg; no command from 5.1 m/s: 2.02 m from the first fall (limit
    2.72), yaw 0.1 deg. 8 "speed fall limited" lines, no clock fall-back. Met.
  - Item 4 (cancel_D.json): the lap goal cancelled at 8.31 m/s on the main straight through
    Nav2's cancel service: yaw change 0.33 deg (limit 2), standing after 7.40 m, upright, one
    setpoint limited. Met.
  - Item 5: open. The two 10 m/s laps without drift passed with no setpoint limited (0.123
    and 0.128 m), but at a real-time factor of 0.26 and 0.27, so they do not count;
    race_brake_to_place and the hall lane keep were not run.
  - Item 5, run of 2026-12-16 (log/scenario_checks/stop_ramp/r6/, same limiter build): the
    hall lane keep PASS at 0.0211 m and a real-time factor of 0.52, with `max_decel` read
    as 0.0 in the session: that part is met. race_lap_original at 10 m/s PASS (0.127 m)
    and race_brake_to_place PASS (0.100 m, stop 0.005 m off), no setpoint limited in
    either session, but at a real-time factor of 0.30: they do not count. Item 5 stays
    open for these two.
  - Item 5 met, 2026-12-17: by the user's decision of that day (see 6.10) a lap below a
    real-time factor of 0.40 counts with its factor recorded. The r6 laps above are those
    laps: race_lap_original PASS 0.127 m at 0.298, race_brake_to_place PASS 0.100 m at
    0.299, no setpoint limited in either, the hall lane keep PASS 0.0211 m at 0.515. The
    limiter (px4_bringup) has not changed since. One more 10 m/s lap on the later build
    with the gate (r7 E1, with drift): PASS, no setpoint limited.
- [x] 6.10 Odometry drift at race speed (from 3.5): with a scale error of 1 % and a heading
  drift of 0.05 deg per metre the 10 m/s lap leaves the lane in T1, 50 m after the start;
  the position error along the lane grew to 0.45 m without a correction and the position
  stayed "confirmed". Not investigated: whether the marker pairs on the straight were
  seen at that speed and why they did not correct the position along the lane; the same
  drift at lower race speeds. For the user: the limit on the estimate error, and what a
  position that cannot be confirmed should do at race speed.
  Drift or latency (user, 2026-12-16), measured from the samples at hand
  (brake_place/sim/res_D1, res_B1 and slowplans/): without drift the error along the lane on
  the straights at 9.5 to 11 m/s is -0.008 m in the mean (about 1 ms of travel); with drift
  it is 0.95 % of the distance driven and does not shrink when the speed falls from 9.9 to
  3 m/s. So the error is the drift, not a delay.
  Finish condition for the cause (why the drift is not corrected; written before the runs):
  1. Event log: the same drift lap (10 m/s, `--sim-odom-drift 1.01,0.05`) with the
     localizer's status and RTAB-Map's updates recorded on simulated time. For each marker
     pair passed: whether an RTAB-Map update fell inside the stretch where the pair is in
     view (course_map's `visible_markers`), whether its ids appear in `seen`, and what the
     filter did (`markers_used`, `marker_fit_weight`, `sigma_along_m`,
     `lane_innov_along_m`, lane poses accepted and rejected).
  2. Control: the same lap with one thing changed, RTAB-Map's detection rate (1 Hz -> every
     camera frame), so that each pair is sampled.
  The cause "the pairs are not sampled at race speed" counts as proven if in 1 no update
  falls inside a pair's stretch after the start and the along error grows through it, and
  in 2 the pairs are seen and the along error falls at each (below 0.10 m after the pair
  at s 40). If 2 sees the pairs and the error stays, the cause is in the fit or the filter
  and the next step is there. A real-time factor below 0.40 in 2 is stated with the result.
  Result 2026-12-16 (log/scenario_checks/drift_cause/: tables, per-second series and the raw
  records per run; PX4 Rover Speed Rate, race profile at 10 m/s, real-time factor 0.43 in all
  four runs; measured unless marked):
  - The pair at s 40 is in view over 0.80 m of the lane (s 38.00 to 38.80, course_map's
    `visible_markers`), 0.08 s at 9.9 m/s; RTAB-Map updates once per simulated second.
  - Drift, 1 Hz (E1, E1b): no RTAB-Map update inside the stretch (nearest 0.02 and 0.35 s
    before), markers 3 and 4 never among the landmarks, the fit stays on markers 1 and 2 of
    the start. The along error is 0.25 m before the stretch and 0.36 to 0.41 m a second
    later. In the bend all 6 lane frames are refused (E1b): no matched points, or a
    correction of 0.50 and 0.57 m against the lane node's limit of 0.15 m
    (`max_correction_m`). ABORTED 8.2 and 8.3 s after the start, as D1.
  - Drift, detection rate 15 Hz asked, 9.8 Hz reached (E2, the one change): one update inside
    the stretch, markers 3 and 4 among the landmarks 0.08 s after it, the fit moves to them,
    the along error falls from 0.22 to 0.09 m. In the bend the lines correct the rest
    (0.136 m, accepted) and the rover drives on. So the first cause is proven: at race
    speed the marker pairs are not sampled.
  - No drift, 1 Hz (E0): PASS, and only 2 of 12 pairs reach the landmarks in the lap (the
    one at the standing start and the pair at s 68). Without drift the lap does not need
    them: along error within 0.03 m. Lane frames are refused for corrections of 0.16 to
    0.34 m in three bends here too, so that limit turns away wrong matches and stays.
  - A second cause, found in E2: the run still ends at s 138 (position unconfirmed, goal
    aborted, 0.30 m off the lane). The marker fit lays the course onto RTAB-Map's map over
    all landmarks seen so far, by number of agreeing markers. In a drifting map the older
    and the newer landmarks disagree: from 81.15 s the fit rests on markers 5, 7, 8, 9, 10
    (seen 20 to 50 m earlier) and rejects the newest pairs 11, 12 and 13, 14. It is fused at
    every RTAB-Map update and pulls the position back by the drift driven since those
    markers: the along error goes from 0.18 to 0.57 m in 1.5 s (6 % of the distance, not
    the drift's 1 %), the filter then rejects the lane poses (11 in one second) and the
    across error reaches 0.36 m. The same pull is there after the first bend (stale pair 3,
    4: 0.01 to 0.31 m in 0.9 s).
  - "Confirmed" looks at across and yaw only: the position stayed confirmed with 0.5 m of
    along error until 0.1 s before the end (read from the code and the samples).
  Decided 2026-12-16 (mine; the user left it to me):
  - The along error a race lap can carry is what the lines still correct at a bend: 0.15 m.
  - A position that is no longer confirmed ends the lane goal, as today; with 6.9 the
    rover then stops by a ramp with its curvature held, not with straight wheels.
  - Fix for the two causes, race sessions only: RTAB-Map at 10 Hz (reached in E2 at an
    unchanged real-time factor) so that the pairs are sampled, and a marker fit that rests
    only on markers near the rover, where the map is not yet bent by the drift.
    On the rover's computer RTAB-Map at 10 Hz is not expected to run (my estimate, not
    measured); there the pairs would need a marker detector at camera rate. Not built.
  Finish condition of the fix (written before the change):
  1. course_localizer: `marker_fit_radius_m` (0 = off, the default: the fit as today). With
     a radius, a fit rests only on known markers whose landmark lies within it of the
     rover's position in the map; with none in range there is no fit and the position is
     kept as it is (not reset, nothing fused). Unit tests: far stale markers left out,
     the near pair used, none in range keeps the state, radius 0 as today.
  2. Race sessions only: radius 5.0 m (the 2.0 m marker range plus 1 m of travel per
     RTAB-Map update at 10 Hz and 10 m/s, and at most 0.05 m of the design's 1 % drift, a
     third of what the lines correct) and RTAB-Map's detection rate 10 Hz. Guard tests:
     hall, 2 m/s simulator and rover sessions keep rate 1 and no radius.
  3. Simulator, the drift lap at 10 m/s, twice: at least 10 of the 12 pairs reach the
     landmarks, no fit rests on a marker farther than 5 m from the rover, and the lap
     passes its judges. A lap that does not pass leaves this task open with its cause.
  4. Unchanged: race_lap_original without drift at 10 m/s PASS at a real-time factor of
     0.40 or more, the hall lane keep PASS at its earlier value.
  First look 2026-12-16 on the first build (log/scenario_checks/drift_fix/ run E and
  stop_ramp/ run B; PX4 Rover Speed Rate, race profile at 10 m/s, real-time factor 0.42 and
  0.43): the drift lap is driven to its end: goal succeeded, lane max 0.167 m (limit 0.197),
  position confirmed in 944 of 944 samples, 12 of 12 pairs among the landmarks, along error
  within 0.14 m after the first pair. Verdict FAIL on one judge: the stop is 0.171 m short
  of the finish place (limit 0.10): the last pair is 20 m before the finish and the drift
  over those 20 m is not corrected. The lap without drift: PASS, 0.138 m, 11 of 12 pairs.
  Found in these runs and by the review:
  - With the detection rate 10 RTAB-Map updates every 0.132 s (7.2 per simulated second):
    it takes a frame only if its stamp is at least 1/rate after the last one taken, the
    camera's frames are 0.033 s apart, and three frames are 0.099 s. Rate 12 gives every
    third frame (the 0.099 s of run E2).
  - At the lap's end a fit rested on the start markers 1 and 2, seen a lap before: in the
    map, which the drift had moved by 2.2 m, they were within 5 m of the rover (6.8 m in
    truth). The filter took none of that fit in this run (weight 0).
  Changed for these before the proof (items 1 to 4 above stay): detection rate 12 for a
  race session (about 10 updates per second); a marker counts for a fit only while it is
  within 5.0 m in the map AND the rover has driven at most 5.0 m since its landmark first
  appeared; a fit on those markers that comes out invalid keeps the position as well; a
  marker pair before the finish (ids 25 and 26 at s 4, in view about 4 m before the finish
  place at s 7.0), as before the other braking zones.
  Not covered by this rule: a second lap, and a second scenario in the same session, where
  every landmark is old and no fit is made (the position rests on odometry and lines).
  RTAB-Map names a landmark it sees again (Info `landmark_id`, measured), which could
  renew it. Not built.
  Item 3 was written with 12 pairs; the course has 13 since the pair before the finish. The
  bar stays at least 10.
  Proof run of 2026-12-16 on that build (log/scenario_checks/stop_ramp/r2/, lap B without
  drift at 10 m/s; PX4 Rover Speed Rate): FAIL, lane max 0.208 m (limit 0.197), at a
  real-time factor of 0.31 (the laptop was loaded by the review running beside it), so not
  a valid lap; the run was stopped there and the drift laps were not driven. 13 of 13 pairs
  reached the landmarks, RTAB-Map updated every 0.099 s (555 of 606 intervals), no fit on a
  marker farther than 2.0 m, position confirmed in every sample.
  Cause of that failure, from the records (measured; not the load): the fit on one near
  pair gave the filter a wrong heading. RTAB-Map placed pair 7/8 with an angle error of
  2.2 deg (4.5 cm over its 1.25 m; the other pairs of this lap and of the first-look lap:
  0.0 to 1.1 deg). When that fit was fused the estimate turned by 1.83 deg about the pair
  (the course -> odom transform moved 2.02 m, the pair being 63 m from the odom origin), the
  heading estimate was 2 to 3 deg wrong for 2.4 s, the along error reached 0.24 m, 9 lane
  frames were refused, and the rover left the bend 0.208 m off. The same relation shows at
  the other pairs (pair 3/4 of the first-look lap: -1.07 deg, heading +1.03 deg). The fit
  over all markers did not have this weakness: its markers lie tens of metres apart.
  Changed for it (added to item 1; items 1 to 4 stay): 5. a fit on the near and fresh
  markers gives the position at the centre of its markers and leaves the heading to the
  lane lines and the odometry once the position is confirmed (the first fit is taken
  whole). Unit tests of the measurement, and a test at node level: a near pair turned by
  3 deg does not turn the estimate, and markers out of range keep the state.
  How it is fused (design D16): as a position measurement at the pair's centre. A first
  version handed the filter the fit with its heading replaced; a model of the filter's
  arithmetic showed that far from the odom origin this corrects 3 to 20 % of a residual
  along a lane that runs across the line to the origin, and turns the heading instead
  (log/scenario_checks/drift_fix/r3/fit_model.txt). The first node test of the rule passed
  with the rule switched off (in its fixture the filter took nothing from a fit); it was
  rewritten and now fails without the rule (heading follows the turned pair by 3.00 deg).
  A position measurement needs an honest sigma along (found 2026-12-16 from the records of
  the first drift lap and the lap without drift, before any lap on this code;
  log/scenario_checks/drift_fix/r3/pair_sigma.py, fit_error.py): covariance intersection
  takes nothing of a position measurement while the filter states less than 0.087 m along
  (sqrt(3) marker sigmas). In the drift lap the filter stated 0.03 to 0.09 m where a pair's
  fit first arrived and the estimate was 0.03 to 0.27 m from the truth; the fit was within
  0.05 m of the truth in both laps (rms 0.03 and 0.04 m). The filter's drift along is a
  random walk of 0.02 m per sqrt(m) (0.11 m after 28 m), the 1 % scale error is 0.28 m after
  28 m. Changed for it (item 6, added to the finish condition; items 1 to 5 stay): in a
  race session the filter's drift along the lane is 0.053 m per sqrt(m) (1 % over the 28 m
  between two pairs; launch argument `course_sigma_along_m_per_sqrt_m`, empty = the node's
  0.02 everywhere else, guard tests in robot_bringup and driving_scenarios). In the drift
  laps of item 3 the table of pair_sigma.py is part of the result: the residual along at a
  pair's first fit against the sigma stated there, and what is left at the pair's end.
  My wrong expectation in a first unit test of the measurement: that 20 repeats of the
  same measurement bring the rover onto it. They do not and should not (the same
  information is taken once: 0.0757 of 0.100 m at a sigma of 0.15 m, then nothing); the
  test now asks for that.
  Third review by an agent that had not seen the work (2026-12-16, on the position
  measurement, the limiter's last changes and the drift setting; it linked the filter and
  the limiter into its own programs): the code right in every point it checked, no change
  in behaviour without the race switches. Confirmed by the lead in the code and changed:
  a measurement that is not a number left a state that is not one (now it is none, with a
  test); no test saw the sin(yaw) terms of the measurement (test in a turned course frame);
  no test held "a position not confirmed takes the fit whole" and "an invalid near fit
  keeps the position" (node test); the sentence "nothing below 0.087 m along" holds for the
  few millimetres across of a lap, the exact rule is on the variance at the pair (texts).
  Named in design D16 and not changed: what the larger drift setting brings with it (a wider
  lane search along, a position that is not confirmed turns unknown sooner), and the wait
  of a fit for its map -> odom, which a newer fit restarts (first fusion 0.09 to 0.48 s
  after a pair's first fit in the recorded laps, at the latest 5 m after its first sight).
  Not held by a unit test: the count of the distance driven that makes a marker stale; the
  laps check it (no fit on the start pair at the lap's end).
  Proof run of 2026-12-16 on that build (log/scenario_checks/stop_ramp/r4/; PX4 Rover Speed
  Rate, race profile at 10 m/s; the laptop was in use and every lap ran at a real-time
  factor of 0.26 to 0.31, so all six are indicative, none counts):
  - Without drift: B PASS 0.123 m, B2 PASS 0.128 m (limit 0.197), stop 0.027 and 0.041 m
    short (limit 0.10), position confirmed in every sample, largest pair angle error 0.9 and
    1.3 deg with no effect on the lane (item 5 holds in these laps).
  - With drift (1.01, 0.05): E FAIL (position lost at s 201 in the hairpin, lane 0.282 m),
    E2 FAIL on the stop alone (0.109 m short), F PASS (0.140 m, stop 0.075 m short), F2 PASS
    (0.129 m, stop 0.076 m short). No fit on the start pair at a lap's end; no fit on a
    marker farther than 2.1 m. Item 3 is not met.
  Two causes, from the records (measured):
  - The filter's sigma along never passes 0.155 m in any lap, with the drift setting of
    0.053. The lane node sends a pose for every frame; on a straight its lines say nothing
    along the lane, its covariance along is the matcher's own weak prior (0.500 m in the
    lane status, `prior_sigma_xy_m`) and its along value is the filter's estimate handed
    back. The filter takes each as a new measurement. At 14 frames a second and 10 m/s the
    balance with the drift setting is 0.153 m (computed: P^2 / (P + 0.25) = 0.00281 x
    0.71 m), 0.092 m with the old 0.02 (seen: 0.096 to 0.100). So a pair on a straight is
    taken by 48 to 75 %, a pair after a bend (sigma 0.07 to 0.10 m) by 0 to 37 %, and the
    residual at a pair's first fit stays 0.06 to 0.30 m (median 1.2 to 1.7 sigma).
  - Lap E: RTAB-Map got marker 17 of the hairpin's pair and never 18 (updates there every
    0.08 to 0.13 s, as elsewhere), so there was no fit before the hairpin and the along
    error reached 0.43 m. Both markers of a pair are in view over 0.74 to 0.95 m of track
    (course_map's visible_markers, lane centre and 0.10 m either side), and RTAB-Map takes
    a frame every 0.99 m at 10 m/s. In lap B 3 of 13 pairs and in B2 one never had both
    markers among the landmarks.
  Changed for these (items 7 and 8, added to the finish condition; items 1 to 6 stay):
  7. Race sessions only: the lane matcher's position prior is taken out of a lane pose's
     covariance before it is fused (`lane_pose_prior_sigma_xy_m` 0.5 = the lane node's
     `prior_sigma_xy_m`; 0 = off, the default). Unit tests: what the lines say is kept, a
     straight no longer makes the filter surer along the lane.
  8. race_original: markers of 0.25 m with a range of 2.5 m (10 x size, the rule measured in
     add-course-localization D4; 0.26 m and more do not fit beside the barrier): both
     markers of a pair in view over at least 1.22 m. A test holds at least 1.1 m.
  In the drift laps of item 3 the largest sigma along and the pairs with both markers among
  the landmarks (13 of 13 asked for now) are part of the result, and so is the fit's error
  at each pair: the 10 x size rule and the marker sigma of 0.05 m were measured with 0.20 m
  markers within 2.0 m and are carried over to 0.25 m within 2.5 m (review of 2026-12-16).
  The sigma holds if the error's rms over the pairs of a lap stays at or below 0.05 m.
  Fourth review 2026-12-16 (independent, with its own copies of the matcher and the filter;
  programs in the scratchpad, review5/): no defect in the removal on any path the lane node
  publishes (single fit, support rule, widened covariance, search): never more information
  than the lines carry, 200 000 random covariances all finite and positive definite.
  Changed after it: a test with a correlated covariance (across and heading at -0.91, as a
  real lane pose), the texts on the carried-over marker rule, on a widened covariance and
  on the lateral position, and three numbers (0.155, 48 to 75 %, 0.74 m). Corrected by me:
  "every lane frame on the main straight" is about 100 frames a lap between the start and
  the braking point of T1; a count of 209 I gave before came from status lines, which
  repeat frames.
  Proof run of 2026-12-16 with items 7 and 8 (log/scenario_checks/stop_ramp/r5/; PX4 Rover
  Speed Rate, race profile at 10 m/s; the laptop's CPU was clamped, every lap ran at a
  real-time factor of 0.24 to 0.29, so all are indicative; the session's parameters and
  RTAB-Map's Marker/Length 0.25 and Marker/MaxRange 2.5 read in the session):
  - Item 7 works: the filter's largest sigma along is 0.265 to 0.270 m (was 0.155), a pair on
    a straight is taken by 56 to 93 % and its residual is 0.5 to 1.4 sigma.
  - Item 8: 13, 13 and 12 of 13 pairs with both markers among the landmarks (B, B2, E); the
    fit's error at a pair's first arrival is 0.041, 0.042 and 0.030 m rms (largest 0.082 m),
    so the marker sigma of 0.05 m holds for the 0.25 m markers in these laps.
  - Without drift: B PASS 0.118 m, B2 PASS 0.119 m. With drift: E PASS 0.126 m; E2 FAIL
    (position unconfirmed for 0.5 s before the last pair, goal aborted, lane max 0.136 m);
    F PASS 0.153 m; F2 PASS 0.132 m. Stop at the finish 0.006 to 0.043 m off (limit 0.10)
    in the five laps that ended. No fit on the start pair at a lap's end, no setpoint
    limited in a lap that ended. The pair in the last bend (23/24, s 245) was not among the
    landmarks in E, half-seen in F2 and not reached in E2.
  A third cause, in the records of all four drift laps (measured): at the pairs right after
  a bend (5/6, 7/8, 19/20, 21/22) the filter states 0.055 to 0.087 m along the lane when
  the pair first appears, and the position measurement takes little or nothing there:
  the recorded weight at the pair's first fusion is 0.000 at 19/20 in all four laps, 0.000
  to 0.074 at 5/6, 0.024 to 0.122 at 7/8 and 0.010 to 0.139 at 21/22 (the sigma has grown
  to 0.062 to 0.101 m by then, the fit waits 0.1 s), which is 0 to about 0.36 of the
  residual (computed by the review from the weight). Covariance intersection takes nothing
  at or below 0.087 m (item 6), although the marker's 0.05 m is the better of the two and
  the residual is 0.05 to 0.23 m (up to 2.7 sigma). The lane poses of the bend
  bring the sigma down: there the lines do say something along the lane, but the lane node
  drops every fit that corrects more than 0.15 m, so what is fused agrees with the estimate
  more than the lines do. In E2 the 0.20 m left at pair 21/22 went into the last bend: 7
  lane frames in a row refused for corrections of 0.15 to 0.30 m, 4.2 m without a lane pose,
  position unconfirmed, lap ended. Over the four drift laps the lane node refused fewer
  frames than in the four before the change (49, 66, 68, 53 against 115, 57, 69, 53).
  Changed for it (item 9, added to the finish condition):
  9. Race sessions (the near-and-fresh fit only): the first fit that is fused on a marker
     pair is taken as an independent measurement (a Kalman update of the pair's centre,
     sigma 0.05 m); later fits on the same markers by covariance intersection as before.
     Why independent: a marker counts only while it is fresh (item 4), so nothing in the
     filter comes from this pair yet. Not fully: the fit's error has a part all pairs share
     (fit minus truth -0.023 to -0.042 m in the mean of each of six laps, with and without
     drift, at 0.030 to 0.045 m rms) and the odometry's drift between the pair's sighting
     and the fusion; the sigma along after a pair (0.04 m) is too small by about as much
     (review of 2026-12-16). Not unsafe, and not changed. Unit tests: with 0.08 m along the first fit moves the rover by
     0.08^2 / (0.08^2 + 0.05^2) of the residual where the old rule moves nothing; the
     same markers again change nothing more; the heading stays.
  Unit tests of item 9 (log/scenario_checks/drift_fix/r9/, recounted from the result
  files): course_map 286, no failure. Measured in the tests: the first fit moves the rover
  0.0719 m of 0.10 m along the lane at 0.08 m (the old rule: nothing), the same markers
  again nothing more, a fit 0.05 m off across the lane moves the rover 0.0003 m and turns
  it 0.05 deg; in the node a fit on new ids has weight 1.000 and the same ids again 0.000.
  Mutations: the flag ignored in the filter, always off in the node, always on in the
  node: each fails its test.
  Proof run of 2026-12-16 with item 9, before the gate below
  (log/scenario_checks/stop_ramp/r6/, RESULTS.md; PX4 Rover Speed Rate; the laptop's CPU
  was still clamped: the race sessions ran at a real-time factor of 0.27 to 0.30 and are
  indicative, the hall lap at 0.52 counts):
  - With drift: E PASS, lane max 0.139 m, stop 0.036 m short; F PASS, 0.128 m, 0.021 m
    short. Without drift: B PASS, 0.127 m, 0.014 m long. The position is confirmed in every
    sample of the three laps, 13 of 13 pairs have both markers among the landmarks, no
    setpoint was limited.
  - Item 9 works: the first fit of each of the 12 pairs after the start pair has the weight
    1.000 in all three laps, the pairs after a bend included (19/20: 0.000 in all four drift
    laps before). The residual at a first fit is at most 2.2 sigma (2.7 before).
  - The estimate's largest error along the lane is 0.30 and 0.32 m with drift (p95 0.18 m),
    on the main straight just before the first pair at s 40: nothing corrects along the
    lane between the start and that pair. Without drift 0.15 m.
  - race_brake_to_place (C): PASS, lane max 0.100 m, stop 0.005 m off, real-time factor
    0.30. Its first attempt did not run (the doctor failed on the real-time factor alone).
  - Hall regression (G, lane_keep_lap_sim, 2 m/s profile, real-time factor 0.52): PASS, lane
    max 0.021 m (limit 0.089), stops 0.005 and 0.012 m off. The session read
    process_sigma_along 0.02, lane_pose_prior_sigma_xy_m 0.0, marker_fit_radius_m 0.0 and
    max_decel 0.0: the race settings are off there.
  - The 7 m/s and 3 m/s laps (7.3, 3.2) were not run: at this real-time factor they could
    not count (user, 2026-12-16: fewer runs, none that cannot count).
  This is not the finish condition yet: a lap counts at a real-time factor of 0.40 or more,
  and the drift lap is asked for twice.
  Decided by the user on 2026-12-17 ("below 0.40 I stop there and run nothing more. why?
  can't you go with it?"; my reading, told to the user the same day): a lap below a
  real-time factor of 0.40 counts for the open items of this change (6.9 item 5, 6.10
  items 3 and 4, 7.3, 3.2), with its factor written beside the result and nothing else
  heavy running beside it. Background: 0.40 is the session check's line since 2026-12-11
  (Nav2's controller and velocity smoother are paced on wall time, so a slow run has more
  control cycles per simulated second), not a physical limit. Laps at 0.26 to 0.37 measured
  the same lane error as laps at 0.42 to 0.43 (7 m/s: 0.123 and 0.123 m against 0.130 m;
  10 m/s without drift: 0.118 to 0.128 m against 0.138 m). The one low-factor lap that
  failed (0.208 m at 0.31) ran beside a review agent. The session check is unchanged.
  Review of item 9 (2026-12-16, an agent that had not seen the work): the update is a
  correct Kalman update (it reproduced 0.0719 m and the variance), hall and rover sessions
  do not reach it. Its findings, each checked by me, and what was done:
  - No gate: a fit whose two markers are shifted together passes the fit's own checks, and
    a filter that states 0.055 m would move 0.27 m for a fit 0.5 m off, where covariance
    intersection moves nothing (the review's probe). Added: the fit is taken as independent
    only while the squared Mahalanobis distance of its residual is at most 9.21 (2 degrees
    of freedom, 99 %, the lane gate's confidence); above it covariance intersection as
    before. The largest value at a first fit in the recorded laps is 5.4 (96 first fits in
    8 laps), so the gate would have refused none of them.
  - The header said "no earlier fused fit", the node remembers the last fused fit only.
    The comment is corrected, the code stays: within a lap an earlier pair cannot come back
    (stale after 5.0 m, the nearest next pair 8 m on), and on a second lap no fit is made
    at all. A reason I gave first (a second lap would be corrected less) was wrong.
  - Tests added: both components of a point are fused; the gate on both sides (a fit 0.5 m
    off at 0.055 m and at 0.12 m gives exactly what covariance intersection gives, 0.000
    and 0.296 m; at 0.27 m it is taken, 0.483 m); the start fit's own markers again are
    not an independent measurement (weight 0.000); the node's window is 0.05 m +- 0.005
    (measured 0.0500 m).
  Unit tests on the final build (log/scenario_checks/drift_fix/r10/, recounted from the
  result files): course_map 289, no failure. Mutations: with the gate off the gate test
  fails (the rover moves 0.274 m); with the start fit's ids not remembered the new node
  test fails (weight 1.000).
  Not done for the gate: a lap on the final build and a review of its own (user,
  2026-12-16: less testing at the same quality). The laps above ran without it; the final
  review (4.3) reads it.
  Not built, and the next step if the drift laps still fail: the odometry's scale as an
  estimated quantity. A scale error is systematic, the filter models it as a random walk,
  and 1 % over the 28 m between two pairs is 0.28 m against the 0.15 m the lane node lets
  the lines correct.
  Unit tests of items 7 and 8 (log/scenario_checks/drift_fix/r6/ and r8/, recounted from
  the result files): course_map 283, robot_bringup 7, driving_scenarios 455, no failure.
  Mutations (r6/mutations.txt): the prior subtracted from x only, and the eigenvalue floor
  removed, each fail the filter test; an empty race value fails the guard test; the raw
  covariance passed on in the node failed nothing, so a node test was added for it
  (test_course_localizer_lane: 20 lane poses 0.3 m ahead of a driving rover pull it 0.054 m
  along the lane as they come, and not at all with the setting; three repeat runs pass).
  My first version of that test had the rover standing and expected the same pull; it
  measured 0.003 m, because the tracker already takes the poses of a standing rover as one
  view (same_view_xy_m). The test was wrong, not the node.
  Closed 2026-12-17 (PX4 Rover Speed Rate, race profile at 10 m/s; laps below a real-time
  factor of 0.40 count by the user's decision above):
  - Item 3 (the drift lap, twice): r6 E PASS (lane max 0.139 m, stop -0.036 m, 13 of 13
    pairs among the landmarks, factor 0.271) and r6 F PASS (0.128 m, -0.021 m, 13 of 13,
    0.276), on the build with items 1 to 9. A fit on a marker farther than 5 m is refused
    by the node's rule (unit test of marker_fit_radius_m); it was counted in the r5 laps,
    not again in r6.
  - Item 4: r6 B PASS without drift (0.127 m, 0.298), the hall lane keep PASS 0.0211 m.
  - The gate (added after r6, from the review) on its own build, one drift lap, r7 E1
    (log/scenario_checks/stop_ramp/r7/, RESULTS.md and res_E1/result.json): PASS, lane max
    0.126 m, stop -0.035 m, top speed 9.94 m/s, position confirmed in 936 of 936 samples,
    13 of 13 pairs among the landmarks, factor 0.216.
    What the gate did in that lap: it refused the first fit of ONE pair (21, 22, at sim
    111.43: residual +0.32 m against a filter sigma of 0.086 m along, 3.8 sigma), a fit
    that was right. The position error along had grown to 0.63 m by then (largest of the
    lap, at sim 111.15; r6: 0.30 and 0.32 m); it stayed until the next pair (23, 24) was
    fused 2.5 s later, which brought it to 0.08 m. The other 11 pairs were fused at
    weight 1.000. So my earlier statement, "the gate would have refused none of the 96
    recorded first fits (largest 5.4 against 9.21)", does not carry over to the build with
    item 9: the Kalman update leaves the filter surer after each pair than the drift
    between two pairs allows (the review of 2026-12-17 had named this as a hypothesis).
    Not changed: the lap passes all its judges, and a second lap or a retuned filter was
    not run (user, 2026-12-17: close the task, no repeated runs). It is the known gap of
    D16 (the filter is too sure; the odometry's scale is not a state), now with a
    measured case.
## 7. From 5 m/s to 10 m/s in steps (user, 2026-12-15)
Finish condition of a step V (5, 6, 7, 8, 9, 10 m/s): race_lap_original passes its judges at
`--race-speed V` in Rover Speed Rate, at a real-time factor of at least 0.40, in two laps; the
guard tests of 4.5 pass and the hall scenarios of 4.2 are unchanged before each commit. A lap
below 0.40 is indicative only. Changes are tried in the offline model (6.1) before a lap.
Laps of 2026-12-15 evening on c457262 (log/scenario_checks/race_ladder/final_steps/table.txt,
three per speed, Rover Speed Rate): 14 of 14 completed laps PASS, lane max 0.116 to 0.156 m
(limit 0.197 m), position confirmed in every sample, lane node 15.1 frames per simulated
second (longest gap 0.07 to 0.13 s), no tilt, braking over 1.0 s 3.1 to 3.4 m/s^2. Only one
lap reached a real-time factor of 0.40 (V5b, 0.427): the laptop gave 0.34 to 0.43, falling
through the 80 minutes of the run (65 W charger, swap full). So no step met its finish
condition: steps 7.1 to 7.5 stay open, the laps are indicative. One session start of 15
failed (V6c: Nav2's bt_navigator stayed unconfigured after the reply to
/controller_server/change_state was lost; the same failure is in session logs of 2026-12-13
and of 2026-12-15 12:55, before the Fast DDS profile of 6.8). In V8a and V9b the planner's
closing summary is of the kind "reset", not "end of the path" (6.7).
Laps of 2026-12-16 on a4c9106 (log/scenario_checks/race_ladder/steps_1216/table.txt; PX4
Rover Speed Rate, race profile, headless, without the candidate record; two laps per speed,
a third where one ran below 0.40): 12 of 12 laps PASS, lane max 0.113 to 0.135 m (limit
0.197 m), position confirmed in every sample, no plan above 10 ms (mean 1.1 to 2.1 ms), 0 to
2 plans of least violation a lap, braking over 1.0 s 3.1 to 3.3 m/s^2, no tilt. Nine laps
ran at a real-time factor of 0.42 to 0.43, three at 0.37 to 0.38 (W6a, W7a, W7c). Rechecked
by the lead from every result.json (verdict, real-time factor, lane max).
- [x] 7.1 5 m/s: R5b PASS (RTF 0.46), R5c PASS (RTF 0.35, indicative). One valid lap on the
  final code is missing.
  On c457262: V5b PASS, 0.122 m, real-time factor 0.427 (valid); V5a PASS 0.124 m (0.37) and
  V5c PASS 0.116 m (0.395), indicative. Open: a second lap at 0.40 or more on this code (R5b
  was driven before D9 to D13 and the model change).
  Met 2026-12-16 on a4c9106: W5a PASS 0.116 m (0.434), W5b PASS 0.114 m (0.432).
- [x] 7.2 6 m/s. R6a (2026-12-15, one run): ABORTED at s 80, 0.32 m from the lane centre,
  the same place as R7. Measured in the PX4 log (log/scenario_checks/race_ladder/event_R6a.txt):
  steady cornering at 2.6 to 3.0 m/s^2 with 0.1 deg of slip, then the speed setpoint steps
  from 6.0 to 5.0 m/s, the speed falls 0.45 m/s in 0.1 s, the yaw rate reaches 1.4 rad/s
  against 0.33 commanded with 5.5 deg of slip, and the lane is left 0.5 s later. R5c has the
  same step at the same place (5.00 to 4.58 m/s, event_R5c_same_place.txt), harmless at
  2.0 m/s^2 sideways. The step does not come from the planner: the per-plan record
  (log/scenario_checks/race_ladder/plan_record/) shows held plans with a full-speed profile
  there, and the Nav2 collision monitor's approach zone cuts /cmd_vel after the smoother
  (monitor_ab/). With the zone off in the race file (design D9, monitor_off/): three 6 m/s
  laps, all past station 80 m, lane max 0.168 m PASS, 0.2015 m FAIL (limit 0.197 m, at the
  chicane near station 141 m), 0.189 m PASS; real-time factor 0.27 to 0.32, so indicative.
  The margin at the chicane: design D10 (steering law). One lap each on 2026-12-15
  (log/scenario_checks/race_ladder/steer_ff/, real-time factor 0.29 to 0.32, indicative): pure
  pursuit 0.222 m FAIL, the new steering 0.162 m PASS.
  With the depth camera moved down (model of 2026-12-15, model_parts/layout_proof/ S6): one lap
  PASS, 0.152 m, real-time factor 0.31.
  On c457262: V6a PASS 0.118 m (real-time factor 0.39), V6b PASS 0.124 m (0.37), indicative;
  V6c no run (session start failed).
  Open: two laps at a real-time factor of 0.40 or more.
  Met 2026-12-16 on a4c9106: W6b PASS 0.121 m (0.433), W6c PASS 0.119 m (0.434); W6a PASS
  0.119 m (0.380), indicative.
- [x] 7.3 7 m/s (0 of 3 on 2026-12-14, task 5.3). With D9 and D10: one lap PASS, lane max
  0.149 m, real-time factor 0.28 (indicative, steer_ff/ S2). On c457262: V7a PASS 0.122 m
  (0.38), V7b PASS 0.125 m (0.35), V7c PASS 0.127 m (0.38), indicative. Open: two laps at
  0.40 or more.
  2026-12-16 on a4c9106: W7b PASS 0.130 m (0.424), valid; W7a PASS 0.123 m (0.371) and W7c
  PASS 0.123 m (0.370), indicative. Still open: a second lap at 0.40 or more.
  Met 2026-12-17 by the user's decision of that day (see 6.10: a lap below 0.40 counts with
  its factor recorded): three laps PASS on a4c9106, 0.130 m (0.424), 0.123 m (0.371) and
  0.123 m (0.370). Not driven again on the later builds (stop ramp, drift correction).
- [x] 7.4 8 m/s. With D9 and D10: one lap PASS, lane max 0.163 m, real-time factor 0.35
  (indicative, steer_ff/ S3). On c457262: V8a PASS 0.118 m (0.36), V8b PASS 0.123 m (0.36),
  V8c PASS 0.125 m (0.37), indicative. Open: two laps at 0.40 or more.
  Met 2026-12-16 on a4c9106: W8a PASS 0.121 m (0.434), W8b PASS 0.113 m (0.432).
- [x] 7.5 9 m/s. With D9 and D10, camera moved down: one lap PASS, lane max 0.158 m (at the
  chicane), lap 46.3 s, real-time factor 0.30 (indicative, model_parts/layout_proof/ S9).
  On c457262: V9a PASS 0.125 m (0.36), V9b PASS 0.156 m (0.34; 3 of 941 samples above
  0.147 m, at x -6.2 y 8.1, 7 s before the lap's end), V9c PASS 0.122 m (0.36), indicative. Open: two laps at 0.40
  or more.
  Met 2026-12-16 on a4c9106: W9a PASS 0.121 m (0.434), W9b PASS 0.135 m (0.430).
- [x] 7.6 10 m/s. Two laps on 2026-12-15, both ABORTED, by two different causes; neither is the
  steering law (lane offset inside 0.155 m until each event).
  Lap S10 (model_parts/layout_proof/, real-time factor about 0.30): at 8.4 m/s the
  course_localizer says "no lane pose and no marker fit over 4.0 m of driving"
  (unconfirm_distance_m, about 5 lane frames at that speed), the behaviour tree cancels the
  lane goal, the rover brakes with straight wheels in a bend and leaves the lane at
  (-11.60, 22.30) (sim_S10.log 569 to 578). The 9 m/s lap passed the same place at the same
  speed with the position confirmed.
  Lap L10 (race_ladder/lap10_lane/, real-time factor 0.41, with the lane frame record): on the
  exit of the bend at station 68 to 70 m the rover accelerates from 6.4 to 7.15 m/s in 0.2 s
  (the profile's start speed is 0.4 m/s above the measured speed) and reaches a lane offset of
  +0.150 m, past the sampling's room of 0.147 m. All 128 candidates are refused for room, the
  least-violation plan starts its speed profile at 4.47 m/s with the rover at 6.36 m/s (P2),
  the rover brakes at 3 to 7 m/s^2 in the bend and spins (yaw rate 6 rad/s) at station 72 to
  73 m (samples_L10.csv.plans.csv stamps 63.37 to 64.17; res_L10/samples.csv). The course
  position stayed confirmed in this lap; 4 lane frames in a row gave no fit at the same place
  (5.2 m of driving to the next fit, under the 5 frames of the streak rule).
  Open: 6.3 (P2) for the least-violation and fall-back plans, the room against the measured
  tracking error (6.0), and what a lost position should do at race speed.
  With D11 (least violation ranks reach before room), five more single laps, 3 PASS (real-time
  factor 0.27 to 0.30: indicative):
  L1 (race_ladder/least_violation/) ABORTED in the hairpin: the position estimate stepped
  0.20 m behind the truth along the track at t 75.45 after marker pair 17/18 and 0.07 m more
  one second later; the rover entered the hairpin 0.33 m off. Seen once, cause open (marker
  fits lay within 0.05 m of the truth at every speed in M1: not a timing error).
  M1 (race_ladder/marker_along/) PASS, lane max 0.1545 m, 45.46 s. N1 PASS 0.166 m, 45.49 s;
  N3 PASS 0.149 m, 45.24 s (race_ladder/laps10/).
  N2 ABORTED by the position check at (-15.4, 25.6), 8.37 m/s, the place and rule of S10:
  three lane fits in a row with good matches (57 to 68 inliers, rms 2 to 6 mm) lay 0.17 to
  0.25 m from the pose, mostly along the track, and were refused (max_correction_m 0.15,
  lane_marking.cpp), plus a 0.2 s gap without a frame: 4.3 m without a lane pose. The estimate
  itself was right (0.03 m along the track).
  Lane frames over N1 to N3 (1327 while moving): 92 fits refused that way, mostly in gentle
  bends, at 3 to 7 m/s too, both signs, no dependence on speed (slope -4 ms, R2 0.004: not a
  time offset). The lane node needs 1.1 to 1.8 ms a frame and takes the pose at the image
  stamp. About 13 of the camera's 30 frames per simulated second reach the node, each about
  30 ms after its stamp: frames are missing, not queued (where they are lost is not measured).
  With D12 alone (the border as the plan's limit, time-first cost; race_ladder/lane_border/):
  B1 FAIL (lane max 0.205 m), B2 ABORTED (0.307 m); offline model 0.165 to 0.209 m at 10 m/s.
  Open: the position check's hall distances at race speed (4.0 m is about 5 lane frames at
  8.4 m/s) and what a lost position should do there (code shared with the hall and the rover:
  the user decides); the along-track step of L1.
  With D12, D13 and the transport profile of 6.8 (2026-12-15): C1 PASS 0.133 m (real-time
  factor 0.44, before the profile), T1 PASS 0.120 m (0.37, indicative), T2 PASS 0.120 m (0.43);
  no position event in T1 and T2.
  Done 2026-12-15: lap H1 PASS (log/scenario_checks/profile_hardening/, PX4 Rover Speed Rate),
  46.4 s, real-time factor 0.427, lane max 0.154 m (6 of 932 samples above 0.147 m), position
  confirmed in every sample, 15.15 lane frames per second, no gap above 0.066 s. With T2 that is
  two laps at 0.40 or more on this configuration; the lane max of the four passing laps (C1,
  T1, T2, H1) is 0.120 to 0.154 m against 0.197 m. Guard tests (test_sim_speed 8,
  test_steering_law 2) pass on this tree; hall scenarios as before (6.8). The steps below
  10 m/s (7.1 to 7.5) are still open on this configuration.
