# Bay parking: task tracker

Rough effort in working days of one agent with the lead's review, the designer's estimate.

Round of 2026-12-12 (functional part only, see design "As built"): ticked = done in that round,
with what differs from the task's text after "As built:". Not ticked = not done.

## 1. Facts (0.5 d)
- [x] 1.1 Why parking fails today and what the code offers, read from the code (design, Facts).
- [x] 1.2 What series cars, Autoware, Apollo and Nav2 do, checked against their pages (design).
- [ ] 1.3 Probes in the simulator (speed and rate mode), before anything is tuned: (a) reverse at
      0.30 m/s with a yaw-rate step to 0.45 m radius: path, steering delay, run-on; (b) the course
      position state and `estimate_error` while the rover stands across the lane and in A2 and P1
      (driven there by `/cmd_vel` in the session's environment); (c) what the costmaps hold of a
      box in A2 and in P2 when the rover stands at the hand-over poses.

## 2. The lane map (0.5 d)
- [ ] 2.1 `course_map`: style values `park_handover_perpendicular_m` (1.00) and
      `park_handover_parallel_m` (0.90); `handover`, `exit`, `zone` and `room` per bay in
      `lane_map.json`; the generator's checks (design D2, D4, D8).
- [ ] 2.2 Tests: the hall's values (spec), a course whose hand-over would lie in a junction zone
      is refused, the semantic map still reads the lane map.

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
- [x] 5.2 As built: the guard is off inside the polygon of the act's goal bay (no zone); test in
      `test_runner.py`. Designed: Runner: the lane guard inside the bay's zone (design D11); tests.
- [ ] 5.3 Scenario files: `park_nose_in` and `park_parallel` get `bay_parking: true` and new
      headers (limits unchanged); new `park_bay_occupied`, `park_beside_parked`,
      `park_parallel_beside_parked`, `park_and_leave`, every limit from geometry or a stack
      parameter; README.

## 6. Parking in the simulator (1 to 2 d, the uncertain part)
- [x] 6.1 As built: the session with `--bay-parking` passes the doctor; the paths from the hand-over
      poses are checked by the generator itself and its unit tests (no planner). Designed: The stack comes up with `--bay-parking` (`sim_doctor.sh` without FAIL); the two plans
      from the hand-over poses lie inside their zones (planner called alone).
- [x] 6.2 As built: no tuning was needed (first values). Designed: `park_nose_in` three runs; tune only `ParkPath` and `park_goal_checker`, one value a
      round, each round in the decision log.
- [x] 6.3 As built: no tuning, no MPPI. Designed: `park_parallel` three runs; if RPP does not hold 0.043 m across after the correction
      attempt: MPPI with `enforce_path_inversion` as `ParkPath`, then the lead.
- [ ] 6.4 `park_bay_occupied`, `park_beside_parked` and `park_parallel_beside_parked`, three
      runs each.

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
- [ ] 7.1 The leave branch against `park_and_leave`, three runs.

## 8. Regression and records (0.5 d)
- [ ] 8.1 `run_scenario.sh --all --fresh` with the change built; with `bay_parking` false
      `drive_and_stop` and `lane_keep_lap`.
- [ ] 8.2 Review of the diff by an agent that has not seen the work, against the finish condition
      (design D11).
- [ ] 8.3 Record the round in the add-driving-scenarios design; README scenario table; the user
      manual only when the lead says so.
