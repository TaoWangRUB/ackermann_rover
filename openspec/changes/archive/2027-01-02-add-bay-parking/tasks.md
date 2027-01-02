# Bay parking: task tracker

Rough effort in working days of one agent with the lead's review, the designer's estimate.

Round of 2026-12-12 (functional part only, see design "As built"): ticked = done in that round,
with what differs from the task's text after "As built:". Not ticked = not done.

## 1. Facts (0.5 d)
- [x] 1.1 Why parking fails today and what the code offers, read from the code (design, Facts).
- [x] 1.2 What series cars, Autoware, Apollo and Nav2 do, checked against their pages (design).
- [x] 1.3 Probes in the simulator (speed and rate mode), before anything is tuned: (a) reverse at
      0.30 m/s with a yaw-rate step to 0.45 m radius: path, steering delay, run-on; (b) the course
      position state and `estimate_error` while the rover stands across the lane and in A2 and P1
      (driven there by `/cmd_vel` in the session's environment); (c) what the costmaps hold of a
      box in A2 and in P2 when the rover stands at the hand-over poses.
      Note 2026-12-26: (b) and (c) are measured, (a) is not. (b) Every sample of every parking
      run says `position=confirmed`, in the bays and across the lane (today's six runs, e.g.
      360 of 360 in `park_nose_in`; the runs of 2026-12-12 and 2026-12-19). (c) From the
      hand-over pose the costmaps hold the box: in A2 13 lethal cells global and 11 local, in P2
      16 and 11, in A1 and A3 11 to 12 each (read-only probe beside `park_bay_occupied`,
      `park_beside_parked`, `park_parallel_beside_parked`; `artifacts/ai/close-open-tasks/bay/sim/R3`, `R4`, `R6`).
      (a) The reverse probe with a yaw-rate step was not run: no value was tuned (6.2, 6.3). The
      parked heading found today (7.1) makes it worth running: a scenario run logs neither the
      commanded twist nor PX4's yaw-rate setpoint.
      Note 2026-12-28: the probe for (a) is written: `scripts/parking_probe.sh reverse OUT` on a
      fresh hall session; `start` and `stop` record the twists and setpoints beside a scenario
      run.
      (a) measured 2026-12-28, one run (fresh hall session, the tree of this date's change, PX4's
      speed and rate mode, simulator speed profile, doctor before and after without FAIL;
      `artifacts/ai/open-tasks-sim/s4/R1_reverse.*`): asked -0.30 m/s and -0.667 rad/s (radius
      0.450 m); driven over the last 40 % of the turn -0.213 m/s and -0.388 rad/s, radius
      0.550 m. The turn follows the step after 0.05 s (half of it) and 0.09 s (90 %); the front
      wheels stand at 21.1 deg, the angle of a 0.45 m radius; run-on after the stop 0.044 m and
      -1.1 deg; roll and pitch 0.0 deg. So (a), (b) and (c) are measured; what (a) found is 1.4.
- [x] 1.4 FINDINGS of 2026-12-28 from 1.3 (a) and the runs of 6.4 and 7.1, open:
      (1) in reverse the simulated rover turns on a 0.550 m radius where the bay paths assume
      0.45 m (one run; wheels at the asked angle, speed 0.21 m/s instead of 0.30). Cause not
      known (wheel slip, the model's wheelbase, PX4's reverse speed). `park_parallel` and the way
      out of P1 drive reverse arcs and passed with it.
      (2) the recorder beside a run (`parking_probe.sh start`/`stop`) holds no `/odom` message in
      any of its 14 recordings, so its arc verdicts (yaw rate against the driven speed,
      curvature, offset, heading at the end) were judged in no run, and it still ends with exit
      code 0. Why is not diagnosed; its self-test uses made-up data and does not notice.
      Note 2026-12-28 (desk work on the recordings, `artifacts/ai/open-tasks-sim/wp2b/`), to (1):
      the wheels stood where PX4's feed-forward puts them (21.1 deg, 0.45 m without slip); the
      model turns less than its wheels point, forward as in reverse: driven curvature 0.77 to 0.93
      of the wheels' in R1, 0.79 to 0.82 on the forward arcs, 0.74 to 0.80 on the parking runs'
      reverse arcs. Forward PX4's yaw-rate feedback opens the wheels to 26 deg and the arc is
      0.44 m; in reverse PX4 has no such feedback. That the tyres of the model slip is measured;
      why they do is not. Nothing changed.
      To (2): the recorder subscribed to `/odom`, which nothing publishes (Nav2's `odom` is
      remapped to `/t265/odom_base`). It now records that topic, judges the yaw rate on
      `/cmd_vel` (behind the collision monitor), and ends with 3 when odometry, poses or
      commands are missing. Judged after the fact with the speed from Gazebo's poses: yaw rate
      1.00 of curvature x speed in `park_nose_in` and the three `park_and_leave` runs. Not yet
      tried in a simulator session.
      2026-12-29, to (2), tried in simulator sessions (the eleven parking runs of 6.4's round, the
      recorder beside each; PX4's speed and rate mode, simulator profile): every recording holds
      the odometry, and the arc verdicts were judged where the rover drove into a perpendicular
      bay: `park_nose_in` yaw rate 1.00 of curvature x measured speed, tightest curvature 2.41 1/m
      (at most 2.45), 0.009 m inside the arc (at most 0.013), heading +3.3 deg at standstill (at
      most 7); `park_and_leave` 1.00, 2.43 1/m, 0.007 m, +1.9 deg. With a refused goal it ends
      with 3, "no part driven by ParkPath" (six runs). So (2) held in these runs. Not settled:
      the review of 7ab5bb0 showed that the recorder can still end with PASS and exit code 0 when
      the log lines, the way out's plan line or most of the odometry are missing from a recording
      (`artifacts/ai/open-tasks-sim/review_bay_parking/findings.md`, 2).
      2026-12-29, to (2), that gap closed in the recorder (6.4's note of the same day): missing
      log lines, a missing plan line, and odometry or Gazebo poses over less than 80 % of a part
      now give INCONCLUSIVE and exit code 3 (19 tests). The two recordings of that round with a
      part driven into a bay were judged again by it: 148 odometry samples over the 5.9 s of the
      arc in each, the four arc verdicts as before (`artifacts/ai/open-tasks-sim/wp2e/reprobe.txt`).
      (2) is settled for the simulator; the recorder has not run beside a rover.
      To (1), one more sample of what it costs: backing out of A2 in `park_and_leave` the rover was
      up to 0.025 m beside the path, whose outline has 0.014 m to the edge of lane + bay (the
      recorder's `way_out_offset` FAIL, exit code 1), as in the three runs of 2026-12-28 (7.1).
      The scenario judges that act by the goal and the end pose alone, so whether the outline
      crossed the edge is not measured: possible, by up to 0.011 m from the offset, more with the
      heading error (3.8 deg at most on that part). On that reverse arc the controller asked for
      2.81 1/m and the rover drove 2.19 (0.78 of it). Out of P1 the recorder judged the first,
      reverse part alone (0.3 s): 0.007 m against 0.025 m; the forward part after it (4.7 s) was
      up to 0.015 m beside the path and has no verdict. (1) stays open.
      2026-12-29, to (1), a cause read from the model and held against the recorded arcs (no new
      run: a hypothesis until a run with a changed model shows it). Both front wheels get the
      same steering command (`servo_0` to both steering joints, `ackermann_rover.urdf`): the
      model has no steering linkage, its two front wheels turn by the same angle. In a turn one of
      them has to slide, and the rover follows the inner one, whose angle belongs to a radius half
      a track (0.087 m) wider at the rear axle's centre than wheelbase / tan(angle), the radius PX4
      and the bay paths assume. In the 23 arcs of `wp2b/c1_turn.txt` the driven radius is 0.038
      to 0.138 m above that radius (median 0.099), forward (7 arcs, median 0.089) as in reverse
      (16, median 0.100): within 0.03 m of the inner wheel's radius in 15 of 23, of the centre's
      in none. Forward, PX4's yaw-rate feedback steers further in and hides it; in reverse it has
      none, so an arc planned at 0.45 m is driven at about 0.54 m until the parking controller's
      look-ahead pulls the rover back. What would show it: the reverse probe on a model whose
      front wheels get their two angles. Not built: the model is every scenario's vehicle, and
      the real rover's linkage is not measured. (1) stays open.
      2027-01-02, to (1), the run that note asked for, in its simplest form: the reverse probe on
      a model with both front wheels on the centre line (two lines of the model changed for the
      run and put back after it; PX4's Rover Speed Rate mode, simulator speed profile). Driven
      radius 0.500 m (a first try, under a failed real-time check, 0.502 m), with the wheels at
      +21.1 deg and 0.229 m/s of the asked 0.30, against 0.550 m with the model's track
      (2026-12-28) and 0.451 m for a single track without slip. So the cause of 2026-12-29 holds
      for half of it: the one steering angle on two separated front wheels makes 0.050 of the
      0.099 m. The other half is there with a single line of front wheels too and is not
      explained (`artifacts/ai/all-open-0102/wp15/run_probe.md`, `R_y0_r2.probe.txt`).
      What the wide arc costs, measured on the recorded ways out of six `park_and_leave` runs
      (PX4's speed and rate mode, the simulator's speed profile; Gazebo's pose of base_link, the
      outline sampled every 1 mm, `artifacts/ai/all-open-0102/wp15/outline_excursion.out`): backing out of A2 the driven
      outline stayed inside the own lane and the bay in 6 of 6, by 0.9 mm at least; on the
      forward part out of P1 it crossed the edge in 4 of 6, by up to 3.6 mm and for about
      0.07 s. Found beside it: along the planned path the outline has less room than the plan's
      log line says, by up to 4.5 mm out of A2 (10.5 mm where the line says 15). The least is
      9.6 mm where the line says 14, which is 0.4 mm under the 10 mm the requirement asks of the
      path. 1.0 to 1.4 mm of that is the generator's outline sampling of 0.03 m
      (`artifacts/ai/all-open-0102/wp15/sampling_check.out`); the rest is not traced.
      2027-01-02, closed by decision: the model stays as it is, and the wide reverse arc is a
      recorded limit of the simulator's model (design.md, Risks). Why: two wheel angles in the
      model would move the measured numbers of every scenario for a linkage that is not
      measured on the rover, and half of the excess would stay. Not built: a model with a
      steering linkage, the cause of the other half, and a generator whose log line and outline
      agree to the millimetre.

## 2. The lane map (0.5 d)
- [x] 2.1 `course_map`: style values `park_handover_perpendicular_m` (1.00) and
      `park_handover_parallel_m` (0.90); `handover`, `exit`, `zone` and `room` per bay in
      `lane_map.json`; the generator's checks (design D2, D4, D8).
      Note 2026-12-26: not built. As built the hand-over pose is computed by `BayGoal` from the
      bay's polygon and its lane (3.1), the exit pose is that hand-over pose (`BayExit`, 1.00 m
      and 0.90 m), and there is no `zone` or `room` in `lane_map.json`: the runner's guard uses
      the bay polygon (5.2), the room is the path generator's 0.01 m rule and `IsPathValid`.
      Open with it: the generator's checks of D2 and D4.
      Note 2026-12-28: the as-built design is kept (lead). None of this task's text is met as
      written: no style values, no `handover`, `exit`, `zone` or `room` in the lane map, no check
      in the generator.
      2027-01-02, closed by decision: the design as built is kept. `BayGoal` computes the
      hand-over pose from the bay's parked pose and its lane (the polygon says which bay a goal is
      in), the exit pose is that pose, and the runner's guard uses the bay polygon. The room is the
      path generator's 0.01 m rule, `IsPathValid` and, for a perpendicular bay, the check on the
      controller's costmap; the judge's limits are fixed in the parking tree. Why: one source for
      the hand-over pose, the code that drives it, instead of two that can drift apart, and a bay
      whose hand-over would lie in a junction zone is refused when a goal asks for it, which is
      safe at the time it matters. Not built of this task's text: the two style values, `handover`,
      `exit`, `zone` and `room` in `lane_map.json`, and the generator's checks. Design D1, D2, D4,
      D6, D8, D9, D11 and the spec delta say what is built.
- [x] 2.2 Tests: the hall's values (spec), a course whose hand-over would lie in a junction zone
      is refused, the semantic map still reads the lane map.
      Note 2026-12-26: the hall's hand-over poses are tested in `test_bay_parking` (3.2). Not
      there: a course whose hand-over would lie in a junction zone is not refused anywhere.
      Note 2026-12-28: "the hall's values": tested for the hand-over poses, not for the room.
      "A course whose hand-over would lie in a junction zone is refused": the bay is refused when
      a goal asks for it, with the reason (`HandoverInAJunctionZoneIsRefused`); the course is
      still generated. "The semantic map still reads the lane map": met, `test_semantic_map.py`
      of `course_map` already does it.
      2027-01-02, closed by decision, with 2.1: the tests are those of the design as built
      (`test_bay_parking`: `HandoverPoses`, `HandoverInAJunctionZoneIsRefused`, `ExitPoses`,
      `ParkedCheck`). Not built: a test of the room in the lane map (there is none) and a
      generator that refuses a course whose hand-over would lie in a junction zone; the bay is
      refused when a goal asks for it. The refusal is tested on the function `handoverPose`, not
      through the tree.

## 3. The behaviour tree nodes (1 d)
- [x] 3.1 As built: `BayGoal` (goal in a bay polygon, hand-over pose computed from the lane map),
      `BayParkingPath` (the geometric path of design As built D3/D4, error 94 with the cause),
      `ParkedInBay` (error 95 with the numbers); functions without ROS types in
      `bay_parking.cpp`, thin nodes in `ackermann_lane_goal_bt_nodes`; the lane map from the
      node's `lane_map` port, set by the launch file in the tree copy. Designed: `BayAt` (pose in a bay's polygon: bay pose, hand-over, exit, zone, room, planner name,
      bay id), `PathInZone` (empty plan or a pose outside the zone: error 94 with the cause),
      `ParkedInBay` (along, across, heading against the limits: error 95 with the numbers):
      functions without ROS types and thin nodes in `ackermann_lane_goal_bt_nodes`; the lane map
      from `bay_parking.lane_map`.
- [x] 3.2 As built: `test_bay_parking` (the hall's bays and hand-over poses, the generator from
      the hand-over pose and six offsets for A2 and P1: end pose exact, radius >= 0.45 m, swept
      outline inside lane + bay, direction; refusal; the parked check) and the parking tree in
      `test_lane_goal_bt_nodes`. Designed: gtests: polygon edges, a goal in no bay, the frame conversion, the hall's limits (0.093
      / 0.073 m, 0.140 / 0.043 m, 0.20 rad), the error texts.

## 4. Tree, parameters, launch (1 d)
- [x] 4.1 As built without leaving a bay and without the new-goal case. Designed:
      `navigate_to_pose_on_lanes_parking_reversible.xml` (design D9): the lane subtree taken
      over unchanged, the park branch, leaving first, a new goal during a manoeuvre.
- [x] 4.2 As built: `ParkPath` and `park_goal_checker` only (no Smac instances). Designed:
      `config/nav2_params_bay_parking.yaml`: `ParkForward`, `ParkReverse`, `ParkPath`,
      `park_goal_checker` (design D3, D5).
- [x] 4.3 As built (error code name `bay_parking_error_code`). Designed: `nav2_bringup.launch.py`: `bay_parking`, its conditions, the overlay, the tree choice,
      `_trees_for_follow_lane` for a FollowPath that names its own controller, error code names;
      `robot_bringup.launch.py` passes it on.
- [x] 4.4 As built: `test_bay_parking_launch.py` (the recovery branch of the parking tree equals
      the lane tree's; the lane trees' BT tests also run on the parking tree). Designed: Launch tests: off = today's tree and parameters; on = the plugins, the tree, the lane
      map parameter; refused with `drive_mode:=manual`; the lane subtree of the parking tree
      equals the lane tree's.

## 5. Session and scenarios (1 d)
- [x] 5.1 As built: `start_sim_session.sh --bay-parking` and `BAY_PARKING` in `session.env` only
      (no scenario key, no `run_scenario.sh` change). Designed: `start_sim_session.sh --bay-parking`, `BAY_PARKING` in `session.env`; `run_scenario.sh`
      and `scenario.py`: `session: bay_parking`; `sim_doctor.sh` if it lists session options.
      Note 2026-12-26 (agent C, unit tests only, not yet proven in the simulator): the scenario
      key `session: bay_parking` and its `run_scenario.sh` handling are now built (design "As
      built" 2026-12-26); the tick above is for the 2026-12-12 round.
- [x] 5.2 As built: the guard is off inside the polygon of the act's goal bay (no zone); test in
      `test_runner.py`. Designed: Runner: the lane guard inside the bay's zone (design D11); tests.
- [x] 5.3 Scenario files: `park_nose_in` and `park_parallel` get `bay_parking: true` and new
      headers (limits unchanged); new `park_bay_occupied`, `park_beside_parked`,
      `park_parallel_beside_parked`, `park_and_leave`, every limit from geometry or a stack
      parameter; README.
      Done 2026-12-26: `park_nose_in` and `park_parallel` ask for `bay_parking: true` (limits
      unchanged against 23beeb2); the four new files; README (session key, the table, the rule
      for `--all`). Each limit names its source (`test_bay_parking.py` and the package's limit
      check; the review compared the box poses with `hall.yaml`). The scenario key is built
      with it (scenario.py, runner.py, cli.py, `run_scenario.sh`): driving_scenarios 545 tests,
      0 failures.

## 6. Parking in the simulator (1 to 2 d, the uncertain part)
- [x] 6.1 As built: the session with `--bay-parking` passes the doctor; the paths from the hand-over
      poses are checked by the generator itself and its unit tests (no planner). Designed: The stack comes up with `--bay-parking` (`sim_doctor.sh` without FAIL); the two plans
      from the hand-over poses lie inside their zones (planner called alone).
- [x] 6.2 As built: no tuning was needed (first values). Designed: `park_nose_in` three runs; tune only `ParkPath` and `park_goal_checker`, one value a
      round, each round in the decision log.
- [x] 6.3 As built: no tuning, no MPPI. Designed: `park_parallel` three runs; if RPP does not hold 0.043 m across after the correction
      attempt: MPPI with `enforce_path_inversion` as `ParkPath`, then the lead.
- [x] 6.4 `park_bay_occupied`, `park_beside_parked` and `park_parallel_beside_parked`, three
      runs each (after the review's changes of 2026-12-29: one each, see the last note).
      2026-12-26, one run each (not three), tree a65e570 with this change, PX4's speed and rate
      mode, simulator speed profile, each on its own session (`artifacts/ai/close-open-tasks/bay/sim/`):
      - `park_bay_occupied` PASS: the goal aborted with 94 "no manoeuvre into bay A2: the path
        crosses an obstacle on the global costmap ..." before the rover left the lane (0.022 m
        from its centre, 0.70 m from the box); real-time factor 0.43; doctor without FAIL.
      - `park_parallel_beside_parked` PASS: 0.000 m, 0.000 m, heading 12.6 deg (limit 13),
        0.135 m from the box; 0.40; doctor without FAIL.
      - `park_beside_parked` FAIL: `IsPathValid` let the path through, then ParkPath (Regulated
        Pure Pursuit's own check on the local costmap) reported "detected collision ahead" seven
        times while turning into A2 and the controller server ended the goal ("Controller
        patience exceeded", code 104). The rover stands across the lane at (-1.645, 2.242),
        heading 139.5 deg, 0.17 m from the nearer box, no contact. Real-time factor 0.37 with
        the CPU clamped; the doctor after it: FAIL (0.36). Not repeated. Whether the planned
        clearance (0.116 m to the box in A3, 0.152 m to A1) is too small for that check or the
        slow run played a part is not known. Open.
      Note 2026-12-28: cause found, fix built with unit tests, no simulator run yet (design "As
      built" 2026-12-28, D5): the rover turns tighter than the path because the yaw rate sent
      belongs to 0.30 m/s and it drives slower. `ParkPathController`. Still to do: three runs each.
      2026-12-28, simulator, with `ParkPathController` built (PX4's speed and rate mode,
      simulator speed profile; `artifacts/ai/open-tasks-sim/s4/`; real-time factors below 0.40
      are counted and named):
      - `park_bay_occupied` 3 of 3 PASS, each on its own session: refused with 94 before the
        rover left the lane; real-time factor 0.37, 0.26, 0.28.
      - `park_parallel_beside_parked` 3 of 3 PASS, each on its own session: heading 7.3, 8.0,
        8.3 deg (limit 13; 12.6 on 2026-12-26); real-time factor 0.41, 0.35, 0.32.
      - `park_beside_parked` 1 run, FAIL as on 2026-12-26: seven "detected collision ahead",
        then 104; the rover stands across the lane at (-1.706, 2.270), heading 140.9 deg (then
        (-1.645, 2.242), 139.5 deg), no contact (least clearance 0.187 m). Real-time factor
        0.397. The run used the session of the run before it (the rover drove from A2 back to
        the start place first). The FAIL ended the set: runs 2 and 3 were not driven.
      So the yaw rate at the driven speed parks the rover straight (`park_nose_in` of the same
      round: heading 2.1 deg against 14.6 to 17.0 deg before) but does not cure this case: the
      rover stops at the same place and heading as before the change. The cause named above is
      not the cause of this stop; it is open again. Not met.
      Note 2026-12-28, cause of this second stop (recordings and replay, `wp2b/b1_replay.txt`): the
      twist of `ParkPathController` (0.30 m/s with the yaw rate of 0.2 m/s) is a wider arc than
      the rover drives. The collision monitor projected that arc into the box in A3 and slowed
      the rover from t 105.64 s (ratio 0.92 down to 0.42), and its ratio also cut the yaw rate, so
      the rover turned at 1.4 to 1.8 1/m instead of 2.2, ran 17 mm wide and 7 deg behind the
      path, and Regulated Pure Pursuit's check then found the corner cell of the box. In the run
      of 2026-12-26 the monitor did not act: that stop had the cause named before.
      Fix built with unit tests, no simulator run yet: the yaw rate is divided by the speed asked
      for behind the monitor, so k x v arrives at PX4 whatever the ratio. The monitor still sees
      the wider arc and may slow the rover beside a box. Collision check, monitor and their
      parameters unchanged. Three runs still to do.
      Note 2026-12-28, after the run with that fix stopped at the same place (S6 A2-1; replay in
      `wp2c/part1.md`): the tracking is not the cause. The planned path itself, driven without any
      error, is stopped by Regulated Pure Pursuit's check at 7 of the 38 poses of its last arc: the
      padded footprint passes the box's cells in A3 with 5 mm to spare, less than the errors of
      every run (95 % within 8.0 mm and 2.9 deg). Built with unit tests, no simulator run: a path
      into (or out of) a perpendicular bay is taken only when that check stays free along it with
      room for the measured tracking error (design "As built", D11 item 4). For A2 beside a box in A3
      there is no such path inside the own lane and the bay on that run's cells: refused with 94 on
      the lane (`wp2c/explore10.txt`). Corrected 2026-12-29: this note went on to say that a
      refusal follows on 45 of 61 positions of the cells and the path as before on the other 16,
      so "mostly a refusal". The cells do not lie elsewhere from run to run, and the rule as built
      on that day read the wrong costmap: next note.
      Note 2026-12-29, why the room rule kept a path the controller then stopped (runs of
      2026-12-28 with the rule on the global costmap: the path kept in 5 of 5, stopped in 4, and
      in the fifth, S11's B1, the rover parked at 1.3 deg with no stop; recorded run C2,
      `artifacts/ai/open-tasks-sim/wp2d/`): the rule read the global costmap, the
      controller's check reads the local one, and the two grids lie half a cell (0.025 m) apart in
      both axes. The global grid starts where RTAB-Map's map starts (x.x25 m), the local one on
      multiples of 0.05 m. The box in A3 (face at x -2.092) therefore has its near cell edge at
      -2.075 on the global and at -2.050 on the local costmap. At planning time the same path had
      0.024 m of room and kept the allowance on the global grid; on the local one it had none and
      was stopped without any tracking error. Every cell that stopped the rover was lethal in the
      local costmap 2.6 to 5.8 s (wall time) before the path was planned, and in the four stopped
      runs A3's column of cells lies at the same course x within 1 mm (`wp2d/a4.txt`). At the stop
      the rover was 4.5 mm and 1.6 deg off the path (allowance 10 mm, 3 deg). The two notes of
      2026-12-28 that name the tracking describe real tracking errors, and their fixes stay; neither
      caused this stop. On the controller's cells the rule refuses the path of the run that
      parked as well (`wp2d/a6.txt`; on the cells of B2, B1's own were not recorded): it gives up
      one good park in five for no stop in the bay's mouth.
      Built with unit tests: `BayParkingPath` and `BayExit` read the controller's own costmap
      (`/local_costmap/get_costmap`); a costmap that does not reach over the whole path is refused
      with 94; the plan's log line says the room found, also on a kept path (design "As built",
      D11 item 4).
      2026-12-29, simulator, with that built (PX4's speed and rate mode, simulator speed profile,
      every run on its own session; `artifacts/ai/open-tasks-sim/s13/`; real-time factors are the
      story's / the doctor's, those below 0.40 counted and named):
      - `park_bay_occupied` 3 of 3 PASS: refused with 94 before the rover left the lane (at most
        0.025 m from its centre, 0.68 to 0.70 m from the box); 0.29 / 0.23, 0.30 / 0.33,
        0.32 / 0.44.
      - `park_parallel_beside_parked` 3 of 3 PASS: heading 9.3, 8.8, 8.5 deg (limit 13), 0.133,
        0.138, 0.130 m from the box; 0.22 / 0.51, 0.32 / 0.27, 0.25 / 0.52.
      - `park_beside_parked` 3 of 3 FAIL as written, each the same way: the goal refused with 94
        on the lane, "no manoeuvre into bay A2: no path into bay A2 (perpendicular, nose in) from
        (-0.800, 2.206, -177.6 deg) leaves room beside the obstacles on the costmap: the parking
        controller's collision check has to stay free with the rover up to 0.010 m beside the path
        and 3.0 deg off it, and it does on none of the 51 paths inside the lane and the bay (the
        best one without this rule has 0.000 m of room)" (42 and 44 paths in the other two),
        0.6 to 1.8 s after planning began. The rover stayed in its lane (base_link at most 0.023 m
        from the centre, 0.34 m or more from the boxes), with no "detected collision ahead" and
        no stop across the lane; 0.51 / 0.55, 0.42 / 0.29, 0.28 / 0.60.
      - In all eleven parking runs of the round (these nine, `park_nose_in` and `park_and_leave`,
        both PASS, the path "as without obstacles" with 0.52 m to the obstacles' cells; 0.32 / 0.21
        and 0.32 / 0.28): 0 times "detected collision ahead". The doctor's only FAIL was the
        factor, in 6 of the 11 runs.
      - The code that ran: the main checkout as built before the round (`build_fresh` PASS), at
        702396a to d076c14 with this change uncommitted beside them; it became 7ab5bb0 with one
        comment changed after the runs.
      So the stop in the bay's mouth is gone, and two of the three scenarios are met 3 of 3. Not
      met: `park_beside_parked` as written. Between a box in A1 and one in A3 the rover now refuses
      A2 before it leaves the lane, as it does for an occupied bay, and the file asks for a park.
      The spec delta's scenario "A box beside the bay" takes either: a park, or a failure with 94,
      each without touching a box. So the refusals meet the spec; design D11 item 4 and the
      scenario file ask for the park alone. Whether the file should take the refusal as the spec
      does, or the course should leave the room a park needs, is the user's decision. Open.
      2026-12-29, after the independent review of 7ab5bb0 (13 findings,
      `artifacts/ai/open-tasks-sim/review_bay_parking/findings.md`; what was done is in
      `artifacts/ai/open-tasks-sim/wp2e/`). Built and unit-tested: the whole suite of
      `ackermann_nav2_bringup`, 385 tests, 0 failures (`wp2e/test_result.txt`). No simulator run
      with it yet; not tested on the rover.
      - A fault in the check itself, found by a new test and corrected. `ParkPathCheck` is a copy
        of Regulated Pure Pursuit's collision check (Nav2 1.3.11); the test holds it against the
        plugin on 1500 random cases (`TheCheckBeforeTheDriveIsTheControllersOwn`). The copy drew
        one edge of the footprint in the other direction, which can take other cells of the grid:
        226 of 60000 random cases were decided differently, to either side; 0 of 60000 since
        (`wp2e/parity_60000.txt`). Every simulator run with the room rule above (the rounds of
        2026-12-28 and 29) was driven with that fault; they were not driven again and not
        replayed with the corrected check.
      - The way out's allowance is 0.030 m and 6 deg, the largest error in six recorded ways out
        of A2 rounded up (peaks 23.7 to 26.4 mm, heading up to 5.9 deg,
        `wp2e/exit_errors.txt`); it was 0.025 m and 3 deg, the value 95 % of the control cycles
        kept, which every one of the six left at some moment. What it costs (unit test
        `OccupiedNeighbourOnTheInnerSide`, its expectation changed for it): beside a box in A1 of
        which the costmap holds every cell, the way out inside the own lane is no longer kept and
        the one 0.048 m over the line to the oncoming lane is taken; beside the faces the camera
        sees, the way out is as before.
      - The recorder (`scripts/parking_probe.py`) could say PASS and end with 0 without the data
        for it. It now says INCONCLUSIVE without log lines up to the end of the drive, without
        the tree's line about a part's plan, or with odometry or Gazebo poses over less than 80 %
        of a part, and it judges a whole way out by how far the rover's outline moved sideways
        (`way_out_outline`; 19 tests, 10 of them fail on the recorder as it was).
      - The recordings judged again with it (`wp2e/reprobe.txt`): `park_nose_in` (s13/N1) still
        PASS. `park_and_leave` (s13/L1) still FAIL out of A2: the outline moved up to 0.032 m
        sideways where the plan had 0.014 m of clearance. New: driving forward out of P1 the
        outline moved further sideways than the plan's clearance in all five recorded runs (0.038
        against 0.027 m, 0.037 against 0.024, 0.033 against 0.026, 0.037 against 0.022, 0.032
        against 0.025). Whether the outline crossed the edge of the lane or the bay is not
        measured: the clearance is the path's smallest and need not lie at the same place. The
        scenario's own limits were met in each of these runs.
      - New tests for what the review found untested: the kept path with the most room is taken;
        an unusable local costmap (empty, wrong size, no transform, late answer) refuses with 94,
        into the bay and out of it; costs 253 and 255 do not stop. The 94 text now says where the
        search ran ("inside the own lane and the bay" or "the whole road and the bay") and what
        its number is (the path with the largest lane clearance, chosen without looking at
        obstacles).
      - Written down, not built (comments, design D5 and D11 item 4): what keeping the allowance
        does not guarantee (a rover between two poses of the path can still be stopped: 62 of 150
        kept ways into A2 in a desk sample had such a state, no recorded run was stopped by one);
        that the rule does not know how old the local costmap is; that one tick of the two nodes
        can hold the tree for up to 1.0 s for the costmap, 0.5 s for each of three transforms and
        the search; what the yaw rate rule does while the velocity smoother ramps.
      - The spec delta now describes what is built for planning, the room rule, the yaw rate and
        leaving a bay (`openspec validate --strict` valid). Still not in line with the build, and
        left: the lane map's fields `handover`, `exit`, `zone` and `room`, the hand-over skip
        within 0.20 m, the parking tolerances with their margin and second attempt, and the
        runner's zone.
      2026-12-29, the user's decision ("accept the refusal"): `park_beside_parked` asks for the
      refusal. Its act now expects the goal aborted with 94, the text "no manoeuvre into bay A2",
      at least 0.05 m to the boxes and base_link at most 0.20 m from the lane centre, the limits
      of `park_bay_occupied`; the park's limits (`stop_error`, `backward_m`) left the file
      (`test_bay_parking.py` pins the new block and that it equals `park_bay_occupied`'s; README
      row). The spec delta's scenario "A box beside the bay" still takes a park as well, so the
      file has to change again if the course or the planner ever leaves the room for one. Done:
      - The three recorded runs of this day (`s13/B1` to `B3`, the file then asking for a park)
        read against the new limits from their result files: each aborted with 94 and that text,
        0.360, 0.344 and 0.355 m to the nearer box, base_link at most 0.022, 0.023 and 0.023 m
        from the lane centre. Three refusals inside the limits.
      - One run with the changed file, on the tree with the review's changes built (bc40371 with
        the file's change uncommitted; PX4's speed and rate mode, simulator profile, its own
        session; `artifacts/ai/open-tasks-sim/night/P1.*`): PASS. Aborted with 94 ("... none of the
        45 paths inside the own lane and the bay"), 0.345 m to the box in A1, at most 0.020 m
        from the lane centre, 202 of 202 samples confirmed; real-time factor 0.53 / 0.55, the
        doctor without FAIL.
      - The other two on that tree, once each in the suite of 8.1 (effd5da with uncommitted
        records): `park_bay_occupied` PASS (real-time factor 0.29), `park_parallel_beside_parked`
        PASS (0.33).
      - The package's tests with the changed file built (`night/P0.txt`): 591 tests, 1 failure,
        `test_session_wait.py::test_missing_nodes_are_named` (a node the test starts was not seen
        in the graph within its 2 s), and the same failure with that file run alone
        (`night/P0b.txt`: 1 failed, 12 passed). `test_bay_parking.py` passed. That test and the
        script it tests (`scripts/lib/session_wait.py`) have no change on this branch, and the
        package passed 591 of 591 earlier the same day at adf590d; that the clamped, swapping
        laptop is the reason is a hypothesis. Not fixed and not edited: the package is not at 0
        failures on this tree.
      So each of the three scenarios was met three times before the review's changes and once
      after them. Three runs each after those changes were not driven: the three was the
      lead's count (his finish condition, D5), written without a reason, and by the user's
      rule of 2026-12-29 (one run per condition) one run on the final build stands for it. One
      run does not say how often the result holds. Not shown: a park between two boxes; on
      this course the stack refuses it.

- [x] 6.5 `park_nose_in` with the reverse arc first (design D3 as built, 2026-12-19), one run:
      the reverse part is driven (not ended by `park_goal_checker` within a few mm, see Open
      points), the outline stays inside lane + bay, and the file's limits hold.
- [x] 6.6 `park_goal_checker` as `StopDistanceGoalChecker` (design D5 as built, 2026-12-19):
      reached within 0.018 m + |v| x 0.207 s, 0.080 m at 0.30 m/s as before; unit tests
      `test_stop_distance_goal_checker` and `test_stop_distance_goal_checker_plugin`. Then one
      run each (PX4 speed and rate mode): `park_nose_in`, whose reverse part is driven (backward
      travel and heading change each at least half of the planned arc's, the planned arc from
      the run's Nav2 log) with the checks of 6.5; and `park_parallel` PASS, whose parts the
      checker ends as well.
      As built (6.5 and 6.6, 2026-12-19, PX4 speed and rate mode, speed profile sim, at e09ad53,
      one run each; `artifacts/ai/d435i-stall/sim_20261219b/`, not in git): the controller server
      loaded `StopDistanceGoalChecker` as `park_goal_checker`. `park_nose_in` PASS (story real-time
      factor 0.46; the doctor's 2.3 s window after it 0.38): plan "reverse: left 10.0 deg; then
      forward: straight 0.200, right 8.0 deg, straight 0.346, right 94.0 deg", reverse part driven
      0.069 m back and 7.35 deg (limits 0.039 m, 5.0 deg; with the fixed 0.08 m before: 0.043 m,
      2.1 deg), outline inside lane + bay by +0.0045 m at least (interpolated; +0.0057 m at
      the samples); stop error along 0.021 m, across 0.000 m, 14.6 deg, `backward_m` 0.067 m
      (limit 0.149). `park_parallel` PASS (0.47,
      doctor without FAIL): along 0.020 m, across 0.002 m, 9.5 deg.

## 7. Leaving a bay (0.5 to 1 d)
- [x] 7.1 The leave branch against `park_and_leave`, three runs.
      Note 2026-12-26 (agent C; built with unit tests only, no simulator run yet; design D8 and
      D11 item 5 stay open): the leave branch is built (`BayExit`, `planBayExit`, design "As
      built" 2026-12-26), but out of A2 it finds no way out from where the rover parks. Measured
      with `planBayExit` and the stack's parameters (at most one cusp, radius 0.45 m, 0.01 m inside
      lane + bay), on a grid over A2's limits (along +-0.123 m in 0.041 m steps, across +-0.082 m in
      11 steps, yaw +-22 deg in 1 deg steps): at yaw 0 only 10 of 77 positions have a way out,
      none at |across| >= 0.041 m at any yaw, 26 of 77 at some yaw. The six measured
      `park_nose_in` end poses (2026-12-12 x5, 2026-12-19 x1, yaw +12.7..+14.6 deg) have none
      (best clearance -0.013 / -0.014 m); at their positions only +2 deg would give all six one.
      Files (not in git): `artifacts/ai/close-open-tasks/bay/yaw/exit_grid2_output.txt`,
      `exit_grid2_summary.txt`, `exit_runs_output.txt`, notes in `bay/notes.md` ("B2", "Why
      nose-in ends 14 deg off"); unit test `OpenFindingTheRunsParkedPosesHaveNoWayOut`. Out of
      P1 every parked pose tested has a way out. Until this is settled, `run_scenario.sh --all`
      stops the session after every bay-parking scenario (its header item 5a). Open choices for
      the user:
      (1) a way out with two cusps (a short move inside the bay that turns the heading back
          first, then this way out; a third ParkPath part in the tree); no such path was found
          for the yawed poses in a first probe (25 to 105 s per pose);
      (2) park straighter, so the rover ends inside the window above (the 14.6 deg are about
          7.0 deg from RPP chasing the path's end point from 2 cm inside the arc and 7.7 deg
          from the run-on after the goal checker ends the part on the arc); parameter steps for
          the simulator only, each with a run, in `bay/notes.md` "B3"; even at 0 deg two of the
          six measured positions would have no way out;
      (3) a smaller clearance than 0.01 m for the way out only: a relaxed limit.
      In the simulator, 2026-12-26, one run (`artifacts/ai/close-open-tasks/bay/sim/R2`; speed and rate mode, simulator
      profile, real-time factor 0.50, doctor without FAIL): `park_and_leave` FAIL. Act 1 parked
      in A2 (0.015 m, 0.000 m, heading 15.5 deg). Act 2 was refused with 94: "no path out of
      bay A2 to the exit pose (-0.820, 2.200, 180.0 deg): ... best clearance -0.038 m forward
      only, -0.013 m after one reverse arc, needs 0.010 m"; nothing moved. Acts 3 and 4 were
      refused the same way, the rover still in A2. `park_nose_in` of the same round parked at
      17.0 deg. So the way out of P1 has no simulator run yet.
      Note 2026-12-28: none of the three choices above was taken. The way out may use the
      oncoming lane where the global costmap shows it known and free (design "As built" 2026-12-28,
      D8); the test named above is replaced by `WholeRoad`, which gives all eight measured poses a
      way out. Unit tests only: three runs of `park_and_leave` are still to do, and header item 5a
      of `run_scenario.sh` stays until they pass.
      2026-12-28, simulator, three runs, each on its own session (PX4's speed and rate mode,
      simulator speed profile; `artifacts/ai/open-tasks-sim/s4/R4_leave_1b`, `_2`, `_3`):
      `park_and_leave` 3 of 3 PASS, all four goals each. Real-time factor 0.33, 0.44, 0.34 (below
      0.40 counted and named; the doctor after the third run read 0.24, its only FAIL).
      - With `ParkPathController` the rover parks in A2 at 1.7, 1.9 and 1.4 deg (15.5 deg on
        2026-12-26), and from there a way out lies inside the own lane: clearance 0.015, 0.018,
        0.017 m (needs 0.010). So the oncoming lane was not needed, `OncomingLaneFree` ran in no
        simulator run and the way out over the whole road has unit tests only.
      - Out of P1 (parked at 7.9, 11.6, 9.0 deg) after one reverse arc: clearance 0.027, 0.024,
        0.026 m.
      - Finding of the recorder, open: backing out of A2 the rover was up to 0.025 to 0.026 m
        beside the path, more than that path's clearance, so its outline may have crossed the
        edge of lane + bay by up to 0.010 m. The scenario's limits held.
      - A fourth run, the first of the round, was aborted before its first act and is no sample:
        it used the session in which `park_beside_parked` had just failed, and the drive back to
        the start place from across the lane left the lanes (0.30 m). `run_scenario.sh --fresh`
        reuses a session that fits; header item 5a stays.

## 8. Regression and records (0.5 d)
- [x] 8.1 `run_scenario.sh --all --fresh` with the change built; with `bay_parking` false
      `drive_and_stop` and `lane_keep_lap`.
      2026-12-26: with `bay_parking` false, on the final tree, speed and rate mode, rover
      profile: `drive_and_stop` PASS (real-time factor 0.59) and `lane_keep_lap` PASS (0.55,
      lane deviation at most 0.012 m), `session.env` `BAY_PARKING=false`, the lane tree in the
      launch log, both doctors 12 PASS (`artifacts/ai/close-open-tasks/final/`). Not run:
      `--all --fresh`. It belongs to the build that closes 6.4 and 7.1; its new rule (a session
      is stopped after every bay-parking scenario, header item 5a) has unit tests only.
      2026-12-29: `run_scenario.sh --all --fresh` with the change built, once (19:00 to 20:37,
      tree effd5da with uncommitted records, PX4's speed and rate mode, each scenario at its own
      speed profile; `artifacts/ai/open-tasks-sim/sf/`): 33 scenarios, 28 PASS, 5 FAIL. Of the
      19 doctor readings during the suite, one every 5 minutes, 8 saw a session: none of them
      had a FAIL or SKIP other than the real-time factor (0.25, 0.33 and 0.38 in three, 0.52
      to 0.54 in five); the other 11 fell between two sessions and checked nothing. The story
      factors lie between 0.14 and 0.53 and are in `sf/`, those below 0.40 counted. The
      session was stopped after each of the six bay-parking scenarios, so the new rule is seen
      working. With `bay_parking` false on the same tree, rover profile: `drive_and_stop` PASS
      (stop errors +0.081 and +0.097 m; 0.30) and `lane_keep_lap` PASS (+0.089 and +0.054 m,
      lane deviation at most 0.010 m; 0.21) (`sf/H1.*`, `sf/H2.*`). The five failures:
      - `park_beside_parked`: refused with 94, as in 6.4. Settled there: the file asks for the
        refusal since, and one run with it passed.
      - `lane_keep_lap` (rover profile): the stop at `to_the_bays` 0.103 m along against 0.100.
        The same lap passed on this tree's build an hour before (0.089 m in `sf/H2`) and on
        2026-12-26 (0.089, 0.085 m): PX4's speed mode lets the rover run on by 0.08 to 0.10 m
        at 0.30 m/s (add-driving-scenarios design, add-sim-speed-rate-drive 5.3a), so the
        limit has 0 to 0.02 m of room. Not from this change (bay parking is off in that
        session). The limit is the user's to decide.
      - `stop_on_cancel` (rover profile): 0.175 m against 0.123. It failed the same way before
        this change (0.166 to 0.194 m on 2026-12-10 and 11 in this drive mode, same sources).
      - `race_lap_monza` and `race_lap_original`: the goal aborted with 91, the position no
        longer backed by lane frames: Monza 1.7 s after the rover began to move, at 4.7 m/s;
        the original 12.1 s after, past the first curve at (67.40, 19.40) and 6.0 m/s. Both
        passed on 2026-12-17. One recorded lap of `race_lap_original` (`night/R1.*`, bag
        `night/bag_race`, real-time factor 0.43) reached 10.03 m/s on the straight and lost
        the state at the same place within 0.03 m, after the same 12.1 s and at the same
        speed: the loss repeats at one place. In the recording the lane localizer refused 29
        of 447 frames, all of them while the rover drove (none of the 586 frames before the
        goal): 22 for too few points on a line (43 to 59 % against 60 %, with about twice the
        usual number of points) and 7 for a correction above its limit (0.16 to 0.57 m);
        five in a row (0.6 s) took the state back. Up to there base_link was at most 0.133 m
        from the lane centre (a whole lap on 2026-12-17: 0.127 m).
        The cause, found the same night: the runner started the race sessions without the
        course markers. Measured from the kept result files (`log/scenario_checks/`,
        `artifacts/ai/`): all 95 race runs before this suite (2026-12-13 to 17) ran in
        sessions with `COURSE_MARKERS=on` and `COURSE_START=markers` (`start_sim_session.sh`
        has the markers on by default with `--race-speed`); the four runs of 2026-12-29 up to
        here (the suite's three and `night/R1`) are the only ones with `COURSE_MARKERS=off`,
        and the lap failed in three of three of them (`race_brake_to_place`, 10.7 sim s
        long, passed). Read from the code: for a scenario that says `course_markers: any`
        `run_scenario.sh --fresh` passed `--course-start place:P --course-markers off`; the
        line is as old as the runner (4a1131c8), the race profile came into the runner
        beside it (45b1ddf, 2026-12-15), and the three race scenarios say `any`.
        The comparison (PX4's speed and rate mode, race profile 10 m/s; trees effd5da for the
        suite, bc40371 for R1, 03b105f for R2, R4 and R5, each with uncommitted files;
        between effd5da and 03b105f `git diff -- src scripts` has the mapping route, a
        README, `park_beside_parked.yaml` and its test, nothing of the stack or the runner):
        - markers off: `race_lap_original` aborted with 91 at (67.4, 19.4) in two runs (the
          suite at a real-time factor of 0.41, `night/R1` at 0.43), `race_lap_monza` after
          1.7 s in one (0.23).
        - markers on, one run, session started by hand with `--course-start markers
          --course-markers on --lane-controller frenet --race-speed 10`: `race_lap_original`
          PASS (`night/R2.*`: goal succeeded after 46.1 sim s, stop error +0.002 m, top speed
          10.04 m/s, lane deviation at most 0.119 m against 0.176, 924 of 924 samples
          confirmed, factor 0.28). In its recording (`night/bag_race_markers`) the lane
          localizer still refused 47 of 868 frames, all for a correction above its limit,
          and the position stayed confirmed in 2352 of 2352 status messages. Read from the
          code: in a session that starts from the markers the course localizer does not
          count refused lane frames (`robot_bringup.launch.py` sets `lane_status_topic` for
          the other start modes only), so the rule that took the state back without the
          markers, five refused frames in a row, is off. Three rules stay on: more than 4 m
          driven without an accepted lane pose or a marker fit, sigma across above 0.08 m,
          and 2 s without a lane frame or a marker fit. This lap stayed inside them.
        Markers do not rule the loss out. Of the 92 laps with markers in December 68 passed,
        11 failed and 13 were aborted, and seven of those 24 lost the position by the rules
        that stay on: five after 4.0 to 4.3 m without a lane pose or marker fit, two at sigma
        across 0.081 and 0.088 m, three of the seven with simulated odometry drift
        (`log/scenario_checks/`: `model_parts/layout_proof/res_S10`,
        `race_ladder/laps10/res_N2`, `race_ladder/lane_border/res_B2`,
        `race_ladder/review_fix/res_C3`, `stop_ramp/r5/res_E2`, `drift_cause/res_E2`,
        `stop_ramp/r4/res_E`). All seven are older than the change of the marker fit along
        the lane (a6028a2, 2026-12-16 15:34); the three kept laps after it passed.
        The fix: `run_scenario.sh` starts a scenario of the race profile that leaves the
        markers open with `--course-start markers --course-markers on`; every other session
        is started as before (guard tests in `test_race.py`: the new test fails on the old
        script, 116 passed after, with `test_course_start_options.py` and `test_cli.py`; the
        package on the final tree: 603 tests, 0 failures,
        `artifacts/ai/open-tasks-sim/race_markers/`).
        Through the runner's own start with the fix (`--fresh`, one run each): `race_lap_monza`
        PASS (`night/R4.*`: goal succeeded after 53.9 sim s, top speed 10.04 m/s, lane
        deviation at most 0.123 m against 0.165, 1080 of 1080 samples confirmed, factor 0.26)
        and `race_brake_to_place` PASS (`night/R5.*`: stop error -0.011 m, lane deviation at
        most 0.101 m against 0.176, 215 of 215 confirmed, factor 0.39). `session.env` of
        both: `COURSE_MARKERS=on`, `COURSE_START=markers`; R5's has the options of R2's (the
        two differ in the start times, the launch's process id and the path of the lane
        map), so `race_lap_original` passed in the session the runner now starts, and was
        not run again through `--fresh`. The suite was not run again with the fix.
        What these runs do not show: the doctor after R2, R4 and R5 had one FAIL each, the
        real-time factor (0.38, 0.36, 0.28, at a load of 9 to 13 in the doctor's laptop
        line; where the load came from is in no kept file), and the runs are counted with
        their factors. The factor does not explain the difference: the laps failed without
        markers at 0.41 and 0.43, and with them 26 laps at 10 m/s passed at 0.20 to 0.44 in
        December. Why the lane localizer refuses frames on a race lap is not shown
        (add-global-course-start 2.12). Left as it is: a race session started by hand with
        `--course-markers off` still fits a scenario that says `any` and is used.
      Design D11 item 6 (no scenario that passed before the change fails) holds for the two
      race laps with the runner's fix. What keeps this task open is `lane_keep_lap`, which
      passes or fails by millimetres at a limit that is the user's to decide.
      2027-01-02, closed by decision. What kept it open, the two stop limits of the rover
      profile (0.30 m/s, PX4's speed and rate mode), is settled; neither comes from this
      change (bay parking is off in those sessions).
      - Lane goals (`lane_keep_lap` 0.103 m against 0.100): PX4 switches its speed loop off at
        a zero command and the motor brakes alone; FollowLane's `stop_run_on_s` allows for
        that, but was 0 at this profile. Built (8b8a826): `nav2_bringup.launch.py` gives
        FollowLane 0.45 with `drive_mode` speed_rate and `use_sim_time` true, unless a
        parameter file sets it (the value of add-sim-speed-rate-drive D10, step E4). It is
        the run-on of the simulator's motor: a real rover keeps the files' value (0) until
        its own is measured. The limit 0.10 m stays.
      - Restart of a standing rover, found while checking the above: Nav2 resets the
        controller after every goal, which ends the hold at an obstacle stop. The allowance
        for the run-on is 0 at standstill, and the next plan puts the stop on a 0.05 m grid
        counted from the rover, so the stop can lie a little ahead again: the rover started
        towards a box that had not moved, and ran on after the zero. In the closed-loop
        model this moved the rover in 293 to 373 of 400 runs at 0.45 (up to 0.069 m) and in
        262 to 400 of 400 at the simulator profile's 0.21 (up to 0.078 m). Not seen in the
        recorded simulator runs. Built (dc10eb0): in the first cycle in which the rover is
        not being driven, `frenet_pursuit.cpp` takes the run-on at `v_min` for an obstacle
        stop (not for goals, wait points or view stops). In the model the standing rover
        then stays, except in 1 run of 400 in one of 12 settings, where it stood farther
        from the stop than the run-on. With `stop_run_on_s` 0 nothing changes.
      - Simulator, one run each, PX4's speed and rate mode, tree 76bb744 (`main` 3949e78
        with that day's four branches merged), a doctor after each run without FAIL or SKIP
        (`artifacts/ai/all-open-0102/wp12/sim/`). Rover profile: `lane_keep_lap` PASS (stop
        errors along -0.008 and -0.042 m), `drive_and_stop` PASS (+0.006 and +0.014 m),
        `stop_for_box` PASS (stands 0.179 m before the box, 0.091 m before the change; the
        goal at +0.018 m), `stop_for_box_abort` PASS (clearance 0.176 m, 0.088 m before;
        forward after the stop 0.017 m against 0.05), `goal_refused_unconfirmed` PASS.
        Simulator profile: `stop_for_box_abort` with 0.21 PASS (clearance 0.227 m, forward
        0.011 m) and `recovery_in_pass` PASS (clearance 0.168 m). In the three waits of each
        abort run the rover moved 0.0005 m at most. `FollowLane.stop_run_on_s` read from the
        running controller: 0.45 and 0.21. Story real-time factors 0.37 to 0.51; three first
        tries (`drive_and_stop`, `stop_for_box`, `stop_on_cancel`) had a doctor factor of
        0.34 to 0.36, do not count and were repeated once.
      - `stop_on_cancel` (rover profile): 0.162 m against 0.122 in that session (0.166,
        0.194 and 0.175 m before): known gap of this mode and profile, older than this
        change. The stop after a cancel is the server's own zero command, which cannot be
        sent early, so `stop_run_on_s` does not help. The file's explanation is corrected,
        its limits are unchanged, and `--all` keeps this one FAIL until the rover is shown
        to stop within the limit after a cancel.
      Why closed: each of the five failures of the suite of 2026-12-29 is settled by a run
      of its own (`park_beside_parked` in 6.4 and 8.4, `lane_keep_lap` here, the two race
      laps above) or failed the same way before the change (`stop_on_cancel`), so design
      D11 item 6 holds. Not run: the suite as a whole again. Not tested on the rover.
- [x] 8.2 Review of the diff by an agent that has not seen the work, against the finish condition
      (design D11).
      Done 2026-12-26 (`artifacts/ai/close-open-tasks/bay/review.md`): eleven findings, nothing
      unsafe, off stays off. Fixed: the runner's lane guard aborted a rover that starts a
      scenario parked in a bay (1, with tests), the test of the measured parked poses asserted
      nothing (4), no test for a missing pose (5), three wrong texts in scenario files (11);
      recorded in the design's "As built": the goal checker of the way out (7), a failed way out
      names no bay (6). For the simulator to show: a removed box left in the map (2), the margin
      to the box in A3 (3, see 6.4), an unknown cell hiding a lethal one (9). Known pattern: the
      path search blocks the tree for 1.1 to 1.6 s (8).
- [x] 8.3 Record the round in the add-driving-scenarios design; README scenario table; the user
      manual only when the lead says so.
      Done 2026-12-26: add-driving-scenarios design, "Bay parking scenarios (2026-12-26)"; the
      README table has the four new rows. The user manual is not touched.
- [x] 8.4 Three findings of the review of pull request 45 (2027-01-01), recorded here so that they
      are settled before `bay_parking` is switched on on a rover. Each has a note of 2027-01-02
      below it: what was found and built, in code and tests. Bay parking is off unless a start
      asks for it, and no rover start does.
      - The costmap read (`bay_parking_nodes.cpp`, `BayParkingBase::pathCheck`; the same reader
        serves `OncomingLaneFree`). The grid comes through Nav2's `get_costmap` service. The
        review read in the source of Nav2 1.3.11 that its callback
        (`Costmap2DPublisher::costmap_service_callback`) copies the cells without the costmap's
        mutex, while an update holds the mutex, clears the window and lets the layers write
        again (not read again for this note). A read in between can miss obstacles, so the
        room rule can pass a path it should refuse. `IsPathValid` and ParkPath's own collision
        check still run, so the result would be a stop in the bay's mouth, not a contact. How
        often a read falls into an update is not measured. Ways out: read twice, a few tens of
        milliseconds apart, and take a cell as an obstacle when either read has it; or accept
        it and name the cause at the read.
        2027-01-02: real. Read again in the source of Nav2 1.3.11, and measured on the laptop
        with the stack's costmap parameters: 1 of 29032 reads of the local costmap lacked a whole
        wall, 0 of 29706 of the global one. Built: `CostmapReader` reads twice, 0.1 s apart (half
        the local costmap's update period), inside the one `timeout_ms`, and a cell is an obstacle
        when either read has it, at its own place if the window moved. Tests
        (`test_lane_goal_bt_nodes`): `HalfWrittenCostmap.NoRoomBesideAnOccupiedBayIsStillRefused`
        and `.OccupiedOncomingLaneIsStillRefused` (they also hold the 0.1 s),
        `OverTheOncomingLane.AnObstacleOfTheFirstReadKeepsItsPlaceWhenTheWindowMoves`,
        `NoUsableCostmap.SecondAnswerAfterTheTimeoutIsRefused`; `test_bay_parking_launch`:
        `test_the_two_reads_of_a_costmap_are_half_an_update_apart`. Not covered: an update longer
        than 0.1 s, and answers so slow that two updates fall on the two reads; neither time is
        measured on a rover.
      - The yaw rate of the park path controller (`park_path_controller.hpp`,
        `yawRateAtSpeed`) follows the measured speed, and a measured speed of 0 gives a yaw
        rate of 0 (read from the code). If odometry stopped coming while the rover stood, the
        command would be `desired_linear_vel` (0.30 m/s) straight ahead, while the collision
        check looked along the arc. The controller server should abort on the old transform,
        and the collision monitor is behind it; neither is shown for this case. One way: use
        the commanded speed when the measured one stays 0 for about a second of forward
        commands.
        2027-01-02: real, and the controller server does not abort on the old transform: with
        topic and transform stopped at standstill it commanded 0.30 m/s straight ahead for 9.9 s,
        until the progress checker ended the goal with 105 (test with Nav2's controller server).
        Built: a pose older than ParkPath's `transform_tolerance` (1.0 s) ends the goal with 102;
        a measured speed that stays 0 for 0.5 s of forward commands is not believed, and the
        command is the arc the collision check looks along. Reasons for the numbers and what
        they cost in distance: design.md, D5. Tests: `test_park_path_odometry_stops`
        (`TopicAndTransformTheDriveEnds`, `TheTopicAloneTheCommandIsTheArcTheCheckLooksAlong`)
        and `test_park_path_controller` (`ASpeedThatStaysZeroIsNotBelieved`,
        `AnOldPoseEndsTheDrive`). Not covered: a speed that stops above 0 while the transform goes
        on; a standing rover's noise above 0.001 m/s counts as one (not measured on a rover).
      - The costmap services are named absolutely in the parking tree and in the nodes'
        defaults (`/local_costmap/get_costmap`, `/global_costmap/get_costmap`). With a
        namespace on Nav2 every perpendicular parking goal would be refused with 94 after the
        1 s wait. It fails safe, and no session uses a namespace today.
        2027-01-02: real, shown by a test with the nodes in a namespace. Built: relative names in
        the tree and in the nodes' defaults; without a namespace they are the same as before. Tests
        (`test_lane_goal_bt_nodes`): `InANamespace.TheWayIntoABayAsksItsLocalCostmap`,
        `.TheWayOutAsksItsLocalAndItsGlobalCostmap`,
        `.TheNodesDefaultNamesFollowItAndAreTheSameWithoutOne`. Not covered: other names in
        `nav2_params.yaml` are absolute (`/odom`, `/scan`), so this alone does not make Nav2 work
        in a namespace.
      2027-01-02, driven with this built: the six parking scenarios, each on its own session, in
      PX4's Rover Speed Rate mode with the simulator speed profile, on `main` (ec434e1) with this
      branch (2927814) and the clean-up branch (24ea3fd) merged, with a doctor after each run
      that shows no FAIL and no SKIP (`artifacts/ai/all-open-0102/sim1/readings.txt`):
      `park_and_leave` PASS (its four goals succeeded), `park_bay_occupied` and
      `park_beside_parked` PASS (refused with 94, as each file asks), `park_nose_in`,
      `park_parallel` and `park_parallel_beside_parked` PASS. The six session logs hold no line
      "the odometry has stopped" and no error 102: the limit on an old pose ended no drive whose
      odometry ran. The limit on a speed that stays 0 writes no line, so these runs do not say
      whether it acted. Real-time factors of the six drives: 0.42, 0.44, 0.28, 0.29, 0.26, 0.28
      (the last four with other work on the laptop; 0.21 to 0.53 in the runs of 2026-12-28 and
      29). Not tested on the rover.
