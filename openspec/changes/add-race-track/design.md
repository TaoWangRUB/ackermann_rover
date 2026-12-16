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
