# Design: race tracks and a 10 m/s simulator profile

Full design with numbers and sources: `artifacts/ai/race-track/design.md` (2026-12-13).

## Decisions

- D1 Straights and arcs, no new piece type: Monza fits within 7.2 cm max (1.4 m full scale).
- D2 One lane, no centre line; lane centre = road centre. The race line is in scope, simulator
  only: an offline minimum-curvature line inside +-0.10 m of the lane centre
  (`tools/raceline_map.py`, `<course>_race_line.csv`), the route graph's nodes
  on it (`course_race_line`), the lane map unchanged; place `finish` is the lap's one goal.
- D2b Race sampling (`FollowLane.race_sampling`, off by default; `FrenetPlanner::planRace`):
  128 sideways candidates round the race line, each with its own speed profile, within
  +-0.147 m of the lane centre; cost = time + distance from the line + switch + jerk (weights
  1.0 / 0.3 / 0.1 / 0.01: first values, not tuned; the race file sets the time weight to 0
  since D13).
  The sample numbers are measured, not taken over (log/scenario_checks/race_sampling/final.md,
  results_B1.md, results_B2.md): one sideways horizon of 0.75 s (the time a quintic across the
  whole room needs at 3 m/s^2; calculated laps get no faster with a longer one; the 4 s of a
  full-size car, arXiv 2602.08571, would be 57 track widths here), 8 lengths over 0.3 .. 0.75 s
  (5 lengths miss the 1 % limit against a dense grid), 15 end offsets 0.021 m apart plus the
  line (0.021 m: the rover's p95 tracking error at 5 m/s). The long view for braking is the
  speed profile's own length, not this horizon.
  The curvature comes from the race line's CSV, not from the route spline: the spline's false
  curvature costs 3.6 s a lap at 5 m/s and 7.7 s at 10 m/s by calculation
  (artifacts/ai/race-track/evidence/curvature/result.txt).
  If no candidate is within the limits and free, the one of least violation that is free of
  collisions is taken (TUM arXiv 2403.18643 II-E): reach before room since D11 (room before
  reach until 2026-12-15). A rover inside the lane limit (0.197 m, `race_lane_limit_m`) takes none that passes
  it while one that stays inside exists: if those are all blocked the plain plan stops for what
  blocks them. If none can stay inside (close to the edge and heading out), or the rover is
  already beyond it, the same order applies without that bound: among the candidates within
  reach the least excursion (D11); the plain plan is not bound to the limit and comes back
  more slowly. The plain plan only if none is left, or in the last metre before the
  goal.
  `race_combined_accel` (3.0 m/s^2 shared between sideways and along, TUM arXiv 2403.18643
  eq. 9) exists and is off: at 7 m/s, one run each, the lap with it aborted and the lap without
  it finished (tasks 5.3). Measured at 5 m/s (R5b): plan mean 2.2 ms, max 11.0 ms (planRace
  alone mean 1.0 ms, max 2.3 ms).
- D3 `sim.track` with 2 m floor tiles near the lanes and barriers 0.30 m high, 0.5 m beyond
  the edge lines: one hall texture would be 15.7k x 27.2k px.
- D4 Race profile separate file; 3.0 m/s^2 lateral; collision check 2.2 m kept and stated as
  insufficient above 2.1 m/s; no obstacle scenarios at speed.
- D5 Wheel range 12.5 m/s at full throttle gives 5.2 m/s^2 of headroom at 10 m/s.
  PX4's gz bridge sends (output - 100) rad/s from unsigned outputs, so the range cannot pass
  +-100 rad/s (a negative SIM_GZ_WH_MIN1 wraps, measured p0_wh_range_probe.txt). The PX4 fork
  adds SIM_GZ_WH_SCALE (simulator bridge only, default 1.0 = PX4's mapping; local branch
  sim/gz-wheel-scale), 3.25 under --race-wheels; the URDF wheel limit is 400 there (Gazebo
  enforces it), 100 otherwise. Without --race-wheels every value stays as before; the start
  script sets SCALE 1.0 and RO_SPEED_LIM 2.5 (airframe 51000's) on each start because SITL keeps
  parameters across restarts. A race-wheels session fits no other scenario.
- D6 Lane fits at 15 Hz; markers at braking zones; along drift checked with --sim-odom-drift.
- D7 Simulator-only, refused outside a simulator session.
- D8 Race off = nothing changes (user, 2026-12-14 and 2026-12-15): race-related changes must not
  affect the existing scenarios or normal driving. Every race value sits behind `--race-speed`.
  What holds it: the existing numeric tests of the planner and controller (unchanged, they pin
  the hall's plans), test_plugin (every FollowLane default equals follow_lane.yaml, race off
  there), the RaceOff tests (a race line given with sampling off changes nothing over a drive),
  the tests that no race key is in a non-race Nav2 file and that a race session refuses every
  other scenario, and a hall session with existing scenarios before a race commit (tasks 4.2,
  4.5). Not covered by a test: a race value under an ordinary key in a hall file; that is what
  the review of the diff is for.
- D9 The collision monitor's approach zone is off in the race profile (user, 2026-12-15). The
  zone (FootprintApproach, 1.2 s before a collision) cut /cmd_vel in steps after the velocity
  smoother with no obstacle on the track: 5.00 to 4.17 m/s in 0.03 s, 6 approach periods in
  one 5 m/s lap; at 6 m/s such a cut in the bend at station 80 m ended two laps of two. It
  looks 1.2 s ahead, above 7.2 m/s less than a stop at 3 m/s^2 needs (12 m against 16.7 m at
  10 m/s).
  The switch is a `collision_monitor` section in nav2_params_sim_race.yaml, and the launch
  gives that file to the monitor in the race profile only; the hall, the rover and every
  other profile keep the zone (tests in test_speed_params_launch.py; hall scenarios rerun).
  Evidence: log/scenario_checks/race_ladder/monitor_ab/ and monitor_off/.
- D10 Race steering: the path's own curvature fed forward plus feedback, and the yaw rate made
  for the predicted speed (2026-12-15). In nav2_params_sim_race.yaml only: `steering_law:
  feedforward_feedback`, `fb_length_time_s: 0.284`, `fb_length_max_m: 2.13`, `fb_damping:
  0.71`, `yaw_rate_speed: predicted`. The hall, the rover and every other profile keep pure
  pursuit and the commanded speed.
  Why (measured in three 6 m/s laps, log/scenario_checks/race_ladder/chicane/): at the chicane
  (lane station 139 to 142 m) pure pursuit looks 1.0 m ahead where the race line's curvature
  peaks are 0.3 to 0.6 m long, so its yaw-rate command reached 0.9 to 1.05 rad/s where
  curvature times speed needs about 1.5; and the rover, braking into the apex, was 0.3 to
  0.5 m/s faster than the commanded speed the yaw rate was made for.
  The feedback lengths are the race look-ahead by follow_lane.yaml's rule (pure pursuit with
  look-ahead L is about l = L / 1.41, damping 0.71): no new tuning.
  Offline lap model (test_sim_speed DISABLED_RaceSteeringLaw, one seed, steering_law/table.txt),
  largest lane offset at 5 / 6 / 8 / 10 m/s against the limit 0.197 m: pure pursuit 0.196 /
  0.206 / 0.197 / 0.191 m, this setting 0.167 / 0.162 / 0.159 / 0.165 m.
  Simulator, one lap each, Rover Speed Rate, real-time factor 0.28 to 0.35, so indicative
  (steer_ff/): 6 m/s pure pursuit 0.222 m FAIL; this setting 0.162 m at 6 m/s, 0.149 m at
  7 m/s, 0.163 m at 8 m/s, all PASS.
- D11 The plan of least violation ranks reach before room (2026-12-15). The room (0.147 m) is a
  margin for the tracking error inside the lane limit (0.197 m); the grip limit is physical
  (user, 2026-12-15: physical limits, not the lane centre). Order: a candidate whose start
  speed is above its profile's ceiling by more than `speed_tolerance_mps` ranks by its reach
  violation, all others equal; then the room violation, then the cost. The lane limit stays
  as it was: a rover inside it takes no candidate that passes it while one that stays inside
  exists. Race planner only (planRace).
  Why (measured, race_ladder/lap10_lane/): in a 10 m/s lap the rover was 3 mm past the room on
  a bend exit at 6.36 m/s; all 128 candidates were refused for room and the old order took the
  fastest way back into the room: curvature 0.279 1/m (11 m/s^2 sideways) with the speed
  profile starting at 4.47 m/s. The rover braked in the bend and spun.
  With the new order (race_ladder/marker_along/, one 10 m/s lap, PASS, real-time factor 0.27):
  two plans of least violation at station 65 and 78 m with 0 of 128 candidates valid took
  curvatures of 0.09 and 0.19 1/m and profiles starting within 0.05 m/s of the rover's speed.
  A unit test holds the event (fails with the old order).
  Accepted with it: a rover inside the room but too fast for every candidate that stays in the
  room now takes the candidate within reach that leaves the room least, up to the lane limit,
  where the old order took the in-room candidate with the least overspeed. The plan then has
  less or no margin for the tracking error; the barriers stand 0.5 m beyond the lines (D3).
- D12 The lane border is the hard limit of a race plan, not the band round the lane centre
  (user, 2026-12-15: "as long as the rover is not touching the lane border it is allowed").
  A candidate is refused for room only when its path passes `race_lane_limit_m` (0.197 m from
  the lane centre: the body just inside the painted line). `race_half_room_m` (0.147 m) stays
  as the band in which every candidate ends (the border less 0.05 m for the tracking error)
  and as the scale of the cost terms: a plan aims inside the band, the rover may be anywhere
  inside the border. Race planner only (planRace).
  Why (measured, race_ladder/lap10_lane/): the band was checked from a plan's first point, so
  a rover at 0.150 m, 47 mm inside the border, had all 128 candidates refused and fell to the
  plan of least violation (D11 repaired the choice there, not the cause).
  First part of P0 (task 6.0); the offline line's own width and the cost (6.2) are separate.
  Alone it made the laps worse (race_ladder/lane_border/, 10 m/s, one lap each): B1 FAIL with a
  lane offset of 0.205 m, B2 ABORTED at 0.307 m; offline model 0.165 to 0.209 m. With the cost
  still putting time first (P1) a plan may now run to the border, and the planner spends the
  margin that was held back for the tracking error. D12 stands only together with D13.
- D13 The race cost has no time term (2026-12-15, task 6.2): `race_w_time: 0.0` in the race
  file. The cost is the distance from the race line, the switch and the jerk term (0.3 / 0.1 /
  0.01 as before; only their ratios count now). The default in the code stays 1.0; race file
  only.
  Why: the references' costs pull to the race line and its speed and have no time term (TUM
  arXiv 2403.18643 section II-F). Here every candidate takes its speed from its own profile at
  the limits, so there is no speed term to add.
  Measured in the offline model, not the simulator (race_ladder/cost_line/compare.txt: the
  race file's steering, 5, 6, 8 and 10 m/s, two plants): largest lane offset at 10 m/s 0.130 m
  with no time term, under the border rule and the band rule alike, against 0.209 m (border)
  and 0.165 m (band) with time first; largest distance from the race line 0.085 m in every
  row (corrected 2026-12-16: that is the start, where the rover stands on the lane centre
  0.0855 m beside the line, so this column says nothing about the tracking); the 10 m/s lap
  takes 44.88 s against 44.00 s. The variant was chosen by a rule fixed
  before the runs (every lap finished inside 0.197 m, 10 m/s not worse than 0.165 m; the
  border rule first).
  Simulator (race_ladder/cost_line/, one 10 m/s lap, real-time factor 0.44): PASS, lane max
  0.133 m, 3 % of the plans end off the race line (31 to 35 % with time first), the rover
  within 0.037 m of the race line above 3 m/s. A second lap ended on the start straight by
  P7, not by the planner.
- D14 In a race session the speed command falls by a ramp where the controller follows a
  plan (2026-12-16, task 6.3): `race_cmd_decel_mps2: 6.0` in the race file, default 0 = no
  limit. The command of a cycle is at least the last command less 6.0 m/s^2 x the time since
  it, on the node clock (simulated time in a session). It never lowers a command and does not
  touch a rising one. The stop commands (end of the path, hold, stop point reached) stay
  zero at once; a cycle without a command and a reset forget the last command. Controller
  only (`FrenetPursuit::step`); the speed profile, its ceiling, the reach rule and the
  planner are unchanged.
  Why the command and not the profile: a new plan is anchored at the rover's station, but the
  command is read `speed_latency_s` (0.10 s) plus one cycle ahead on it (read from the code),
  so a slope limit at the profile's start is never commanded. Tried first as the second
  design of 6.3 and measured in the offline model: falls of 0.30 to 0.50 m/s per cycle stayed
  (log/scenario_checks/shed/).
  Why a ramp: measured in the simulator (task 6.4, PX4 Rover Speed Rate), a step of the
  command to zero spins the rover (PX4 goes to full reverse), a ramp does not: up to 7 m/s^2
  straight; on a 4 m circle at 3.0 and at 4.5 m/s^2 sideways a ramp of 6 was driven without a
  spin and reached 4.7 to 5.5 m/s^2.
  Why 6.0: the race velocity smoother's limit for a falling command (`max_decel`), so the
  value sets no new limit at a real-time factor of 1. The smoother is paced on wall time
  (comment in nav2_params_sim_speed.yaml; the installed library holds a wall timer), so in a
  slowed simulator it passes 1 / real-time factor more; the controller's limit counts
  simulated time.
  Result (log/scenario_checks/cmdlimit/): offline model, 8 laps: largest fall of the command
  between two cycles under race plans 0.264 m/s (before 0.322, 0.297 and 0.939 in three laps),
  lane offsets as before. Simulator, one 10 m/s lap at a real-time factor of 0.42: PASS, lane
  max 0.119 m, largest fall between two commands 0.266 m/s apart from the stop at the end.
  Not covered: the commands of zero (task 6.9); bends above 4.5 m/s^2 sideways; the rover.
- D15 In a race session a stop from race speed is a ramp with the curvature held
  (2026-12-16, task 6.9; the user asked for the more realistic choice, form and place are
  mine). The last stage before PX4, rover_speed_rate_mode, limits how fast its speed
  setpoint falls: `max_decel: 6.0` in sim_race_speed_rate.yaml, default 0 = off. A faster
  fall reaches PX4 as a ramp; meanwhile the yaw-rate setpoint keeps the curvature (yaw rate
  / speed) commanded before the fall: that of the previous command, taken while the
  allowance below is full, and that of a command that raises the speed. The ramp is a
  friction circle: sqrt(6.0^2 - sideways acceleration^2), at least 3.0, so 6.0 m/s^2 on a
  straight and 5.2 in a bend driven at the profile's 3.0 m/s^2 sideways. A rise is never
  limited. A command that is not a finite number counts as a stop. A fall the limit allows
  passes unchanged, also when it arrives in the steps of a 20 Hz command ramp (an allowance
  of 0.1 s of the limit), so the profile's braking and D14's ramps pass as commanded: no
  setpoint was limited in a lap (counted by the node).
  Why there: it is the one stage every stop passes (the controller's stop branches, Nav2's
  zero after a failure or a cancelled goal, the node's own zero after 2.0 s without a
  command). The Nav2 velocity smoother before it has the same 6.0 m/s^2, but paced on wall
  time: in the simulator that is 6.0 / real-time factor (13.6 m/s^2 at 0.44).
  Why its own clock input: the node runs on wall time; `decel_clock_topic: /clock` gives it
  the simulator's time for the limit only. On a rover wall time is the vehicle's time. After
  0.5 s without an advancing clock the limit runs on the node's time, so a missing clock
  cannot keep the rover from stopping (review, 2026-12-16).
  Why the curvature from before the fall: Nav2's smoother ramps speed and yaw rate apart
  (`scale_velocities: False`), so in a stop that comes through it the commands' own
  curvature is about 0 before the limit engages (review, read from the configuration).
  Why a friction circle: on the 4.0 m circle at 3.0 m/s^2 sideways a stop at a flat 6.0
  reached 6.19 m/s^2 and the rover slid in one of two runs (slip 3.84 deg; with the sideways
  3.0 that is 6.9 m/s^2 in all, at the tyres' 6.5 to 7.0 of task 6.4).
  Why not PX4's `RO_DECEL_LIM`: read in the fork (RoverControl.cpp), it slews the speed
  setpoint and also the throttle (max_decel / RO_MAX_THR_SPEED per second: 0.48 /s here),
  which holds the throttle up when the speed loop wants it down; with 3 the up-steps
  overshot 28 to 34 % on 2026-12-11 (scripts/start_px4_sitl.sh).
  Reference, read in the source on 2026-12-16 (Autoware Universe, passenger cars and
  shuttles, autoware_vehicle_cmd_gate, main branch): the stage before the vehicle answers an
  emergency with velocity 0 at a fixed deceleration (`emergency_acceleration: -2.4`) and the
  steering of the last command. The transfer to this rover and the value are mine: 6.0 is
  the ramp driven without a spin in 6.4 (straight from 8.3 m/s and on the 4.0 m circle).
  Known limits (second review, 2026-12-16, run on a copy of the limit; none seen in a lap):
  - On /cmd_vel alone the limit cannot tell a stop from a controller ramp that is a little
    too fast. Where the controller sheds at D14's 6.0 in a bend that tightens with more than
    about 3.5 m/s^2 sideways, the limit clips each 20 Hz step by a little and about one
    setpoint in 3.5 carries the curvature from before the ramp (understeer). Three rules for
    the held curvature each had such a case, so no further rule is added here. The cure is
    before this stage: the controller's ramp on the same friction circle, and Nav2's
    `cancel()` so that a cancelled goal is braked by the controller along its path. Not
    built: both change the command stream of every lap.
  - Through Nav2's smoother the first two or three updates of a stop pass its falling yaw
    rate before the limit engages (about 0.5 deg of heading), and where the smoother's own
    ramp is close to the limit (real-time factor near 1) most of the stop passes unchanged:
    the curvature then is the smoother's. Its `scale_velocities` would keep the curvature in
    its ramp; not set, for the same reason.
  - The simulator paused, or its clock lost during a stop: after 0.5 s the ramp runs on the
    node's time.
  Not covered: a stop that follows the path (the controller's holds command zero and the
  curvature is held, which leaves a path that bends within the stopping distance, 6 to 7 m
  from 8.3 m/s); PX4's own stops (failsafe, mode change); the rover.
- D16 In a race session the marker pairs are sampled and a marker fit rests on markers near
  the rover (2026-12-16, task 6.10). Measured (log/scenario_checks/drift_cause/): a pair is in
  view over 0.8 m of track, 0.08 s at 10 m/s, and RTAB-Map updates once a second, so a lap
  gets 2 of 12 pairs; with an odometry drift of 1 % nothing corrects the position along the
  lane and the first bend is missed. And where the pairs are sampled, the fit of the course
  onto RTAB-Map's map over all landmarks rests on old markers of a map the drift has bent,
  and pulls the position back (0.18 to 0.57 m in 1.5 s).
  So: RTAB-Map's detection rate is 12 in a race session, which takes every third camera
  frame: an update every 0.099 s, 1 m of travel at 10 m/s, at an unchanged real-time factor
  (a rate of 10 skips the third frame and gives 0.132 s; measured). And
  `marker_fit_radius_m: 5.0` lets a fit rest only on markers within 5 m of the rover in the
  map whose landmark first appeared within the last 5 m of driving (default 0 = all
  markers, as in the hall). The second condition keeps out markers of a lap before, which
  come near again in a map the drift has moved (measured at the end of a drift lap). The
  radius has to be at least 3.0 m (the 2.0 m marker range plus 1.0 m of travel per update);
  5.0 m leaves two more updates, and a 1 % drift over it is 0.05 m, a third of the 0.15 m the
  lane lines correct at a bend. With no marker in range, or with a fit on them that comes out
  invalid, nothing is fused and the position is kept.
  Such a fit gives the position at the centre of its markers, not the heading: once the
  position is confirmed it is fused as a position measurement of that centre (0.05 m, the
  marker sigma; `CourseMapFilter::update_point`). A fit that arrives while the position is
  not confirmed is taken whole, heading included, with the marker's 1 deg: the first fit of a
  race start, and any fit after the position was lost (the lane lines then correct the
  heading while the rover stands or stops). Why, measured 2026-12-16 (log/scenario_checks/stop_ramp/r2/, lap B at 10 m/s): a
  pair is 1.25 m wide, RTAB-Map placed pair 7/8 with 4.5 cm between its two landmarks wrong,
  an angle error of 2.2 deg (the other pairs of two laps: 0.0 to 1.1 deg), and the filter
  took the fit whole: its heading turned by 1.83 deg at that update (the course -> odom
  transform moved 2.02 m, which is 1.83 deg at the pair's 63 m from the odom origin), the
  rover's heading estimate was 2 to 3 deg wrong, 9 lane frames were refused and the lane was
  left by 0.208 m (limit 0.197). The fit over all markers did not have this: its markers lie
  tens of metres apart. The heading stays with the lane lines (0.3 deg) and the odometry.
  Why a position measurement and not the fit with its heading replaced: the filter's state
  is the transform course -> odom, and a fit handed over as a transform has its covariance at
  the odom origin. Far from the origin the filter then answers a residual at the pair with a
  rotation about the rover instead of moving it. Modelled with the filter's arithmetic
  (log/scenario_checks/drift_fix/r3/fit_model.py): at 60 m from the origin on a lane across
  the line to the origin, 0.10 m of residual moves the rover 0.003 to 0.020 m and turns the
  heading by 0.07 to 0.09 deg per update; as a position measurement at the pair it moves the
  rover 0.076 m on every lane and leaves the heading, and a pair angle error has no effect.
  The filter's drift along the lane is 0.053 m per sqrt(m) in a race session
  (`course_sigma_along_m_per_sqrt_m`; the node's own 0.02 elsewhere). Why: covariance
  intersection takes of a position measurement what the filter's own sigma allows: nothing
  while its variance at the pair (along plus across) is at most 3 marker variances. Across
  the lane the filter states about 0.004 m in a lap, so that is 0.087 m along (sqrt(3)
  marker sigmas), and above it (r - 3) / (r - 1) of the residual with r = (sigma / 0.05)^2:
  a third at 0.10 m, 92 % at 0.25 m. And the filter's sigma was not
  honest under drift. Measured in the first drift lap (drift_fix/rec_E with res_E,
  drift_fix/r3/pair_sigma.py and fit_error.py): where a pair's fit first arrived the filter
  stated 0.03 to 0.09 m along and the estimate was 0.03 to 0.27 m from the truth (more than
  two sigmas at 4 of 11 pairs, 3.6 at most); the fit itself was within 0.05 m of the truth (rms 0.03 m; without
  drift 0.04 m, largest 0.056 m), so the marker sigma of 0.05 m stands. The filter models
  the drift along as a random walk, 0.02 m per sqrt(m), which is 0.11 m after 28 m; a scale
  error grows with the distance itself, 0.28 m after 28 m at 1 %. The old fusion of the whole
  fit took 0.16 to 0.59 of a fit all the same, through the heading (the weakness above); the
  position measurement would take nothing at 10 of those 11 pairs. So the value follows the
  drift the lap is driven with: 1 % over the longest stretch between two pairs of
  race_original (28 m) is 0.01 * sqrt(28) = 0.053 m per sqrt(m). It is a random walk still:
  over a few metres it states more than a scale error gives (0.053 m after 1 m), so a pair's
  later updates are taken in part as well. A course with other pair distances needs its own
  value. Not built: the scale of the odometry as a state of the filter (my view of the
  proper form for a scale error; not needed for this lap).
  What the larger value brings with it (read from the code, review of 2026-12-16; the laps
  report the lane frames per simulated second and the frames refused): a position
  measurement leaves sigma along at 0.087 m, not below (only lane frames at bends bring it
  lower); the lane node's search follows this sigma only in a session started without
  markers (there it searches along the lane over 2.5 sigma, at most 0.5 m, lane_acquire);
  in a race session with markers it does not take the filter's uncertainty and makes one
  fit per frame (launch file: course_pose_topic empty; lap F: 1001 of 1001 lane status
  lines say mode=tracking); and a position that is no longer
  confirmed turns unknown about 20 m after a pair (sigma along above 0.25 m, half the lane
  search window) instead of more than 100 m. In a race session a position that is no longer
  confirmed ends the lane goal in either case.
  Known limit, not changed: a fit waits 0.1 s for RTAB-Map's map -> odom of its update, and a
  newer fit restarts the wait. With a fit every 0.099 s about every second fit is fused:
  measured in the two recorded laps, the first fusion comes 0.09 to 0.48 s after a pair's
  first fit and then one about every 0.2 s. The last fit of a pair is always fused (a message
  without a fit does not restart the wait), so a pair's correction comes 5 m after its first
  sight at the latest.
  The drift setting alone did not make the filter honest (proof run of 2026-12-16,
  stop_ramp/r4/): its sigma along stayed at 0.155 m at most. A lane pose comes for every
  frame, and the matcher that makes it adds a weak prior on the position (0.5 m,
  `prior_sigma_xy_m`) so that its solution stays put where the lines say nothing. Its
  covariance is (lines + prior)^-1: along a straight it is the prior's 0.5 m (in the records: every
  lane frame between the start and the braking point of T1, about 100 a lap; 391 of the 583
  frames on straight sections in lap F, none of the 133 in bends), and the along
  value is the filter's own estimate, which the matcher started from. Fused as a
  measurement, every frame makes the filter a little surer of a position nothing measured
  (while the rover drives: the frames of a standing rover are already taken as one view,
  same_view_xy_m).
  The balance with the drift setting is 0.153 m at 14 frames a second and 10 m/s (computed;
  0.153 to 0.155 seen as the largest of each lap). So in a race session the prior is taken out of a lane pose's
  covariance before it is fused (`without_position_prior`; a direction left without
  information gets a sigma of 100 m, which is none): what the lines measure across the lane
  and in heading stays as it was (within 0.01 %, review of 2026-12-16 with a copy of the
  matcher), and so does what they measure along the lane in a bend, as long as the lane
  node did not widen its covariance. Where it did (residuals larger than its point model,
  factor k), the whole prior is taken out of the widened covariance, which is 4 (1 - 1/k)
  per m^2 more than was in it: less information than the lines carry, the safe side (on a
  6 m arc at k = 2: 5.9 kept of 8.7). The lane node's `covariance_scale` must not be below
  1 (its default, set nowhere): below it a part of the prior would stay in. The lane node's
  own solution is not changed. The same holds in the hall and on the rover, where the setting is off: there a
  marker fit over all markers is fused as a transform and is not tied to this sigma;
  whether the hall needs it is not looked at.
  The markers of the race course are 0.25 m with a range of 2.5 m. With the hall's 0.20 m
  and 2.0 m both markers of a pair are in view over 0.74 to 0.95 m of track, and RTAB-Map
  takes a frame every 0.99 m at 10 m/s: a pair can be half-seen, and one marker gives no
  fit. Seen in the proof run: 3 of 13 pairs in one lap without drift, and in a drift lap
  the pair before the hairpin, after which the position was lost. The range stays 10 x the
  size, the rule measured for landmark accuracy (add-course-localization, D4: 0.15 and
  0.20 m markers, one run each; the error rises steeply beyond it, 1.5 cm at 2.0 m and
  11.8 cm at 2.5 m for 0.20 m). For 0.25 m at 2.5 m the rule is carried over, not measured:
  the marker is as many pixels wide there as a 0.20 m one at 2.0 m, and the same error in
  pixels is a quarter more in metres (my estimate). The marker sigma of 0.05 m was measured
  with 0.20 m markers; the drift laps with the new markers report the fit's error at each
  pair as its check. 0.25 m is
  the largest that fits between the edge line and the barrier, and gives at least 1.22 m
  on the lane centre and 0.10 m either side (the race line's largest offset; a test holds
  1.1 m there). 0.20 m off the centre it is 1.05 m at the two pairs before the finish
  straight (s 230, 245), and a lap's largest deviation was 0.14 m. And 1.22 m
  is still less than the 1.32 m of the one update in twelve that comes a frame late
  (0.132 s; 45 of 572 spacings in lap F): a half-seen pair stays possible, rarely, so the
  laps count them. The radius of 5.0 m still holds
  (2.5 m range plus 1.0 m of travel per update).
  The first fit that is fused on a marker pair is an independent measurement (a Kalman
  update of the pair's centre with the marker sigma); later fits on the same markers stay
  with covariance intersection. Why: covariance intersection is the rule for information
  that may repeat, and it takes nothing while the filter's variance at the pair is within
  three marker variances (sigma along 0.087 m). Right after a bend the filter states 0.055
  to 0.087 m when the pair appears, so the pairs there were used little or not at all
  (recorded weight at the first fusion 0.000 to 0.139, at most about a third of the
  residual), with 0.05 to 0.23 m of error left (four drift laps of 2026-12-16,
  stop_ramp/r5/; one ended in the last bend for it). A
  marker counts for a fit only while it is new, so nothing in the filter comes from a pair
  at its first fit, and most of the fit's error is the camera's (0.03 to 0.045 m rms
  measured). It is not fully independent: a part of the error is the same at every pair
  (-0.02 to -0.04 m in the mean of a lap, with and without drift), and the odometry's drift
  between the sighting and the fusion is in the state as well; the sigma along after a pair
  (0.04 m) is too small by about that much. The later fits use the same landmarks again and
  are fused by covariance intersection. That the filter is too sure after a bend is not changed by this: there the lines do
  say something along the lane, but the lane node drops a fit that corrects more than
  0.15 m, so the fits that are fused agree with the estimate more than the lines do
  (residuals up to 2.7 sigma at those pairs). The first fit takes 0.55 to 0.8 of the
  residual there (computed for 0.055 to 0.10 m).
  The independent update has a gate: the fit is taken that way only while its residual is
  plausible for the filter, squared Mahalanobis distance (the filter's covariance at the
  pair plus the marker variance) at most 9.21 (2 degrees of freedom, 99 %, the confidence
  of the lane gate). Above it the fit goes through covariance intersection, as before this
  rule. Why: a fit whose two markers are shifted together passes the fit's own checks
  (they test the pair's spacing), and without the gate a filter that states 0.055 m moves
  0.27 m for a fit 0.5 m off along the lane, where covariance intersection moves nothing
  (probe of the review of 2026-12-16). In the laps recorded before the gate was built the
  largest value at a first fit is 5.4 (96 first fits in 8 laps at 10 m/s, 6 of them with
  drift), and no fit of that wrong kind was recorded (largest fit minus truth 0.082 m, no
  loop closure): the gate is a precaution, proven in the unit tests.
  What it costs, measured on its own build (2026-12-17, one drift lap at 10 m/s, tasks
  6.10): the gate refused one first fit that was right (3.8 sigma: residual 0.32 m against
  a stated 0.086 m along). The position error along the lane, 0.63 m by then, stayed for
  2.5 s until the next pair was fused; the other 11 pairs were fused at once and the lap
  passed. Cause: after the independent update the filter is surer than the odometry's
  drift between two pairs allows (a scale error is not a state of the filter; its process
  noise is for random error). Not changed. A filter that states its error honestly under
  drift would make the gate free of this cost: the gap named above (the odometry's scale
  as a state of the filter, not built).
  The node remembers the markers of the last fused fit only. Within a lap an earlier pair
  does not come back: a marker is stale 5.0 m of driving after it first appeared, and the
  nearest next pair is 8 m on (computed in the review). On a second lap in one session no
  marker fit is made at all (every landmark is old, tasks 6.10), so the rule is not reached
  there.
  The course has a marker pair before the finish (s 4), as before the other braking
  zones: without it the stop is 0.17 m short after 20 m of uncorrected drift.
  Not changed: the lane node's 0.15 m limit on a correction (it turns away wrong matches of
  0.16 to 0.34 m in laps without drift), and "confirmed", which looks at across and yaw only.
  Also not changed (decided 2026-12-16, the user left it to me): hall, 2 m/s simulator and
  rover sessions still fuse a lane pose with the matcher's position prior in its
  covariance, so a straight makes the filter surer along the lane there too (0.092 m in
  the balance, computed). No failure is measured there (hall lane keep 0.021 m), the hall
  has a marker every few metres, and the change would reach every hall scenario.
  Not covered: a second lap, and a second scenario in the same session (every landmark is
  old then and no fit is made: the position rests on odometry and lines; RTAB-Map names a
  landmark it sees again, which could renew it); the rover's computer, which is not expected to run RTAB-Map
  ten times a second (my estimate): a marker detector at camera rate outside RTAB-Map would
  be its way.

## Open problems (review of 2026-12-15)

Measured in the laps of 2026-12-14 or read from the code; tasks section 6.

- P0 The offline line is not bounded by the physical limits (user, 2026-12-15). It was held to
  +-0.10 m of the lane centre where the body stays inside the painted lines up to +-0.197 m,
  and it lies at that bound on 35 % of the lap. By calculation the full width gives a lap 0.7 %
  (5 m/s), 1.1 % (7 m/s) and 1.2 % (10 m/s) shorter, +-0.147 m about half of that
  (log/scenario_checks/race_width/). The method is minimum curvature, not minimum time: in the
  hairpin its tightest metre has a mean radius of 1.03 m where the widest arc in +-0.10 m has
  1.10 m. The 3.0 m/s^2 limits are the profile's, not the simulated rover's measured grip. How
  much width the line may use is then set by the measured tracking error at that speed, not by
  a round number.
- P1 The online cost puts time first inside a wider room (0.147 m) than the offline line was
  given (0.10 m), so the planner leaves the line to gain time: by up to 0.158 m in the 7 m/s lap
  R7c (dev_split_R7c.txt). The references' costs pull to the race line and its speed and have no
  time term (TUM arXiv 2403.18643 section II-F; arXiv 2602.08571, six terms). Their sampling was
  taken over here, their cost was not.
- P2 When the rover is too fast for a path, the speed profile starts at its ceiling, not at the
  rover's speed (speed_profile.cpp, `v_[0]`), so the speed command drops at once. In R7b the
  rover braked at up to 5.9 m/s^2 in a bend against the 3.0 limit (the velocity smoother
  allows 6).
  2026-12-16: D14 holds the command to a ramp; the profile still starts at its ceiling.
- P3 The tracking error grows with speed: at most 0.05 m at 5 m/s, 0.08 to 0.20 m at 7 m/s; the
  race line leaves 0.097 m to the lane limit. The line crosses its full width within 2.8 m at
  four places and pure pursuit looks 2.8 m ahead at 7 m/s (that this is the cause is a
  hypothesis). Not measured: the simulated rover's grip, its sideways tracking at speed.
  2026-12-16: the grip is measured (task 6.4): the sideways limit lies between 6.5 and
  7.0 m/s^2 on the plain warehouse floor.
- P4 The route spline's false curvature is bypassed in planRace only; steering and the plain
  plan still use it on a race line path. planRace also checks the curvature limit on the CSV's
  curvature while the driven points come from the spline.
- P5 7 m/s: 0 of 3 laps passed (R7, R7b, R7c); cause open. Every lap is a single run, and most
  ran below a real-time factor of 0.40.
  R7 ended at station 80 m, where the collision monitor's cut ended the 6 m/s laps (D9).
  With D9 and D10: one 7 m/s lap passed (lane max 0.149 m, real-time factor 0.28).
- P6 6 m/s with the zone off: 2 of 3 laps passed, all three past station 80 m (lane max 0.168,
  0.2015 and 0.189 m against 0.197 m; all below a real-time factor of 0.40). The margin is
  lost at the chicane near station 141 m at about 2.2 m/s. Cause and change: D10.
- P7 Camera frames are lost on the way to the lane node (found 2026-12-15, simulator, rover
  standing; log/scenario_checks/frame_loss/). Gazebo publishes all 30 frames per simulated
  second and a small message of the same tick arrives complete, but the 921 kB image reaches a
  loss-tolerant reader (the lane node, RTAB-Map's image sync) at 67 %; a reliable reader gets
  96 %. Cause: Fast DDS's shared-memory segment (549408 bytes by default; the session's nodes
  run without a profile) is smaller than one image. With a 16 MB segment (a test value) the
  lane node receives 30.3 frames per simulated second and processes 15.2 (its rate limit)
  against 19 to 21 and 12 before; one variable between the two sessions. An explicit profile
  with the default segment was worse (22 %): not explained. It does not carry over to the
  rover: in a session rmw_fastrtps (8.4.3, read by a reviewer) appends its own default
  shared-memory and UDP transports after the profile's because of
  ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST, so a session participant has four transports and
  the profile's segment is the one used only because it comes first; the rover sets no
  discovery range. The rover's own profile has a default-size segment too; whether it loses
  frames was not measured.
  Effect at race speed: the position check's "4.0 m without a lane pose" is 0.4 s at 10 m/s,
  and random frame gaps of that length end laps (S10, N2, C3).
  Fix (user, 2026-12-15; task 6.8): simulator sessions load `config/fastdds_sim_session.xml`
  (shared-memory segment 16 MB, the measured value) through the session environment. The
  rover's profiles are unchanged. With it the lane node gets every frame (15.1 processed per
  second at 10 m/s, no gap above 0.066 s), the hall scenarios give their earlier verdicts and
  two 10 m/s laps passed without a position event (log/scenario_checks/transport_profile/).
  Known with it (review of 2026-12-15, read from the Fast DDS 2.14.6 source): a session holds
  about 18 MB of shared memory per participant while it runs (about 0.5 GB), a clean stop
  frees it (measured: nothing left). Processes that do not end cleanly leave files: 66
  default-size segments of earlier sessions lay in /dev/shm with no session running. The
  session stop now runs `fastdds shm clean` (removes only files whose lock no process holds),
  and the session start refuses without the profile file, because Fast DDS goes on with its
  defaults when it cannot read it (log/scenario_checks/profile_hardening/).
  Open: the same count on the real rover (its profile uses the default segment).
