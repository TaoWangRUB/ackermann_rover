# Driving scenarios: task tracker

## 1. Scenario format and runner (package `driving_scenarios`)
- [x] 1.1 Scenario files (`scenario.py`): format 1, positions (`place`, `lane`, `course`), acts, events, triggers, `expect`, limits as numbers or stack parameters; every error names the file and the key; `--list`, `--describe`.
- [x] 1.2 Triggers and conditions (`triggers.py`): any of the groups, all of a group's conditions, counted within the act; an event fires once.
- [x] 1.3 Gazebo's true pose (`truth.py`) and the rover's ROS side (`rover.py`): NavigateToPose client, localizer status and initial pose, PX4 status, arm and forced disarm, stack parameters, the stack's own base_link.
- [x] 1.4 Runner (`runner.py`, `cli.py`, `report.py`): connect, parameters, preconditions, init (drive or NOT RUN), boxes, confirmed position, arm, acts, self-stops, an end that always runs; `result.json`, `samples.csv`, a table and exit codes 0 to 3.
- [x] 1.5 Verdicts (`judges.py`): goal, error code and reason, stop error, lane deviation, backward, moved, stop distance from the event speed, clearance at an event, clearance overall and per Nav2 recovery, forward movement after the first stop, position state, estimate error, duration, tilt.
- [x] 1.6 Boxes (`entities.py`): static SDF boxes through Gazebo's create and remove services, pose from the course, removed in every end, leftovers of an earlier run removed first.

## 2. Scenarios
- [x] 2.1 `lane_keep_lap`, `drive_and_stop`, `stop_on_cancel`, `goal_refused_unconfirmed`, `stop_for_box`, `stop_for_box_abort`; each limit says where it comes from (checked by a test).
- [x] 2.2 After the lane recovery fix (a1878ee): `forward_after_stop` 0.05 m in both box scenarios (one step of the collision check), `backward_m` 0.40 m in `stop_for_box_abort` (the tree's 0.30 m back-up plus slack); the cancel latency corrected for a wall-time control loop (0.34 s).
- [x] 2.3 Session key `speed_profile` (`rover`, `sim`, `any`) in the format, the runner, `--describe`, `run_scenario.sh` and `session.env` (`SPEED_PROFILE=rover`); all six scenarios declare `rover`.

## 3. Session start and scenario script
- [x] 3.1 `scripts/lib/session_wait.py`: topic, lifecycle, text, transform and node steps under one deadline in one ROS node.
- [x] 3.2 `start_sim_session.sh`: stages 3 to 6 through the helper, stage 7 (the nodes a drive needs, with the process state of a missing one), the course report, `session.env` on the host and in the container, `scenarios/` kept, the test step `SIM_SESSION_TEST_STEP`.
- [x] 3.3 `stop_sim_session.sh`: removes the host's `session.env`.
- [x] 3.4 `scripts/run_scenario.sh`: fitting session (start, reuse, `--fresh`), runner with the session's environment, Ctrl-C passed on, result copied, `--all` with a summary, `--stop-after`.

## 4. Tests
- [x] 4.1 `colcon test --packages-select driving_scenarios`: 171 tests, 0 failures (test_scenario 64, test_judges 28, test_entities 26, test_runner 25, test_session_wait 12, test_triggers 11, test_cli 5).
- [x] 4.2 `bash -n` of the three scripts; `shellcheck -x`: only the notes 791e8e6 already had in the two session scripts, and one SC2016 note (single quotes meant for the container's shell) in `run_scenario.sh`.

## 5. Simulator (design.md, Simulator results)
- [x] 5.1 S-B5: `--all` from a stopped session: one start, six scenarios, one summary.
- [x] 5.2 S-B1: `lane_keep_lap` PASS twice in one session.
- [x] 5.3 S-B2: `drive_and_stop` PASS twice.
- [x] 5.4 S-B4: `goal_refused_unconfirmed` PASS twice, `lane_keep_lap` ran after it.
- [x] 5.5 Box requests in a child process (F7), found by the first `--all`.
- [x] 5.9 S-A: two starts with markers off (6 helper participants each; the second suspended with the laptop), one with markers (6), the failure test with its message.
- [x] 5.6 S-B3: `stop_on_cancel` three runs, every stop distance with the event speed, the limit and the latency used.
- [x] 5.7 S-B6: SIGINT while the rover drives, and a copy with a too short `timeout_s`: ABORTED, stopped, disarmed.
- [x] 5.8 S-B7: `stop_for_box` PASS once after the fix (once NOT RUN before it), `stop_for_box_abort` PASS once with every retry's clearance and the largest forward and backward movement; the box gone after each run.
- [x] 5.10 Three runs in all of every scenario. Reached with the lead's runs: lane_keep_lap 3, drive_and_stop 3, goal_refused_unconfirmed 3, stop_on_cancel 4 PASS. Open: stop_for_box 2 PASS (+1 NOT RUN F7, +1 FAIL in the PX4 SITL stall), stop_for_box_abort 2 PASS. (Closed 2026-12-28, note below.)
  - 2026-12-28, the two missing runs, tree 4d62646, PX4's speed and rate mode, rover profile, one run each, the doctor after each without FAIL: `stop_for_box` PASS (stopped 0.092 m before the box, real-time factor 0.47), `stop_for_box_abort` PASS (aborted with 105, 0.085 m, 0.342 m backward, 0.46). Three PASS each now. A further `stop_for_box_abort` PASS of the same day (0.090 m, 0.50) is not counted: its session was stopped before the doctor ran. Evidence: `artifacts/ai/open-tasks-sim/s1/`, `s2/` (not in git).
- [x] 5.11 Set `stop_on_cancel`'s `latency_s` from runs at a real-time factor near 1.
  - 2026-12-28, not possible on the laptop as it is: every session of the day ran at a real-time factor of 0.24 to 0.70 (the doctor's `real_time_factor` and `laptop` lines: 65 W charger, swap full), none near 1. `latency_s` stays 0.34. Open until a session reaches about 0.9 (the 130 W charger, or a lighter session).
  2027-01-02, closed by decision: `latency_s` stays 0.34 s, as an upper estimate of the time from
  the cancel to the start of the ramp at the wheels (design D5 reckons it for a factor of 1).
  Why: in the three runs on record in PX4's speed and rate mode at the rover profile the speed
  began to fall 0.10, 0.21 and 0.15 s after the cancel, at real-time factors of 0.43, 0.37 and
  0.34 (the first 20 Hz sample of `samples.csv` with the speed 0.005 m/s or more under the speed
  at the cancel; `log/scenario_checks/suite6/res_b1_soc/`, `res_b1_soc2/` beside it and
  `artifacts/ai/open-tasks-sim/sf/results/stop_on_cancel_20261229_203408/`; not in git). For a
  factor of 1, computed and not measured: only the waits for the controller's cycle (0.1 s) and
  the smoother's step (0.05 s) grow, being paced on wall time. With 0.15 s x (1 - factor) added,
  the three onsets are 0.19, 0.30 and 0.25 s. With all of 0.15 s added, as if the measured run
  had not waited at all, they are 0.25, 0.36 and 0.30 s: one is 0.02 s over 0.34, 6 mm of path
  at 0.31 m/s. The distance over the limit in these runs comes from the wheels coasting after
  the zero command, not from this delay, so `latency_used_s` (0.48 to 0.57 s, computed from the
  same distances) is not a latency and the value is not set from it.
  Not built: a value set from runs at a real-time factor near 1. No run of this scenario at the
  rover profile on record was above 0.43. The highest factor on record over a driving act of any
  scenario is 0.89, in one act of a mapping drive whose other acts ran from 0.55
  (`artifacts/ai/add-global-course-start/map_hall_c_20261229_182526/mapping/result/result.json`,
  not in git). Reopen when the drive gets a standstill brake at this profile: the coast then
  goes, and the latency starts to decide the result.

## 6. PX4 watches (after the lead's run of 2026-12-10, F8)
- [x] 6.1 Health while armed (`px4_watch.health_failures`, `rover.py` failsafe_flags and vehicle_status): `vehicle_status.failsafe`, a disarm by PX4, `battery_unhealthy`, `fd_motor_failure`, `fd_esc_arming_failure`, `fd_critical_failure` end the run: ABORTED "PX4 health failure while armed: FLAGS", then cancel and disarm.
- [x] 6.2 A refused arm names the failsafe flags that are set (the four always set in the simulator kept apart).
- [x] 6.3 Drive response (`px4_watch.DriveWatch`, /cmd_vel): told to drive at 0.1 m/s or more (or the drive mode's larger dead band) and still (below 0.02 m/s) for 2 s of sim time: ABORTED "the drive does not respond: ...".
- [x] 6.4 Evidence after a health or drive stop (`evidence.py`): `px4_work_queue.txt`, `px4_perf.txt`, `px4_threads_bt.txt` (gdb's refusal kept when ptrace is not allowed), named in `result.json`.
- [x] 6.5 `run_scenario.sh --all`: the first PX4 failure restarts the session as `--fresh` does, the second stops the run (exit 3, session left up unless `--stop-after`).
- [x] 6.6 Unit tests with fakes (test_px4_watch, test_evidence, test_runner, test_cli).
- [x] 6.8 `run_scenario.sh`: when the runner's backtrace was refused, the backtrace as the container's root into `px4_threads_bt_root.txt` in the result folder, before any restart (test_cli).
- [x] 6.7 In the simulator (lead, 2026-12-10, session on domain 77): the watches stayed silent in `drive_and_stop`, `goal_refused_unconfirmed` (both PASS) and a lap at the simulator's speed profile (top 2.02 m/s); the failsafe flags arrive over the bridge (the runner connects only with them); with PX4's rover controller stopped (`px4-rover_ackermann stop`) a run ended after 2.1 s of sim time as ABORTED "the drive does not respond: commanded 0.30 m/s for 2 s, rover still", disarmed, with `px4_work_queue.txt`, `px4_perf.txt`, the refused backtrace and `px4_threads_bt_root.txt` (31 threads) in the result folder.
- [x] 6.9 Not yet seen in the simulator: a health flag while armed (for example the battery simulator stopped), a refused arm naming its flags, `--all` restarting the session after a PX4 failure (unit tests only).
  - 2026-12-29, seen in the simulator, one run each (PX4 speed and rate mode; tree 4314f15 with the day's uncommitted changes; the fault made in the simulated PX4 only, by a prepared tool, and undone after each run):
    - A health flag while armed (`drive_and_stop`, rover profile): `BAT1_SOURCE` set to external while the rover drove; PX4 raised `battery_unhealthy` 11.0 s later; the run ended ABORTED, exit code 2, reason "PX4 health failure while armed: battery_unhealthy", `px4_failure` {kind health, flags [battery_unhealthy], act `to_the_stop_line`}, the evidence files written, disarmed 0.15 s after. 6 of 6 items.
    - A refused arm (the next run in the same session, flag still set): NOT RUN, exit code 3, "PX4 did not arm within 10 s: PX4 answered nothing (arming state 1, nav state 25, pre-flight checks fail; failsafe flags set: battery_unhealthy)", nothing driven, `px4_failure` {kind arming}. 6 of 6 items.
    - `--all --fresh` (simulator profile, the fault given again to every new PX4): `both_lanes_blocked` ABORTED on the health flag, the script wrote "PX4 failure (health) in both_lanes_blocked: restarting the session" and started a new session (09:53:38, then 09:58:27); the second failure (arming, in `both_lanes_blocked_then_clear`) ended the run with exit code 3 and one line for each of the 33 scenarios, 31 of them "not started: second PX4 failure". 5 of 5 items.
    - The story's real-time factor is empty in these results (the runs end before a story is complete); the doctor's was 0.50 and 0.56 around the first two runs. Evidence `artifacts/ai/open-tasks-sim/s9/x12_run1/`, `x3_run1/` (`verdicts.txt`, `x1_fault.txt`, `x3_fault.txt`), the tool and its run list `artifacts/ai/open-tasks-sim/wp6/` (not in git).

## 7. Lane-borrow scenarios (design D10, change add-lane-borrow-pass)
- [x] 7.1 `start_sim_session.sh --lane-borrow` (course with roads and frenet only, else exit 2): `lane_borrow:=true` on the launch line, "Lane borrow: on/off" in the summary, `LANE_BORROW=true|false` in `session.env`.
- [x] 7.2 Session key `lane_borrow` (`true`, `false`, `any`; `true` refused with `mppi`) in the format, `runner.session_misfits`, `--describe` (`SCENARIO_LANE_BORROW`) and `run_scenario.sh` (fit check; `--lane-borrow` when it starts a session for `true`).
- [x] 7.3 The runner reads `FollowLane.lane_borrow` (and `collision_check_length_m`, `borrow_max_speed_mps`, `pass_clearance_m`) with the stack parameters; NOT RUN when it does not match a `true` or `false` scenario.
- [x] 7.4 Verdict `corner_offset` (one stretch or a list): the outline's corners against a named lane between two road stations, left and right limits, the path beyond the left line's face reported.
- [x] 7.5 Scenarios `pass_box_on_arc`, `both_lanes_blocked`, `no_pass_in_junction`, `no_pass_near_goal` (speed profile `sim`: lane goals up to 2.0 m/s, the general case in the simulator since 2026-12-10; `lane_borrow: true`); each limit says where it comes from.
- [x] 7.6 Unit tests (`test_lane_borrow.py`: the key, the misfits, the stack check, `--describe`, the two scripts' option, launch line, summary, `session.env` and session start blocks, `corner_offset` parsing and measures on the straight and the half circle, a run with the fakes; `test_scenario.py`: the ten scenarios).
- [x] 7.7 In the simulator: the four scenarios in a `--lane-borrow` session at speed profile `sim`. First runs 2026-12-10: `pass_box_on_arc` PASS, `no_pass_in_junction` PASS; `both_lanes_blocked` FAIL (the pass started before the camera saw the oncoming box: add-lane-borrow-pass D15, D16); `no_pass_near_goal` FAIL (the deleted box stayed in the local costmap: fix-local-costmap-stale-obstacles). Round 5 (2026-12-11, design Simulator results): `pass_box_on_arc` 2 of 2, `both_lanes_blocked` 2 of 2, `no_pass_in_junction` and `no_pass_near_goal` PASS, with the other lane-borrow files.

## 8. Known gaps (2026-12-13; design "Known gaps: low objects, a late box on a curve")
- [x] 8.1 Low objects: `low_obstacle_layer` in the local costmap of `nav2_params_sim_speed.yaml` only (an ObstacleLayer on `/camera/cloud`, `low_mark` marking 0.04-0.30 m above the floor up to 2.5 m, `low_clear` clearing with the floor points up to 3.0 m); the collision monitor unchanged (scan only, a stated limit). Session: the layer loaded and subscribed (`layer_check_b0.txt`, `sim_b_after_low.log`), `/camera/cloud` with two subscribers (`layer_check_b0.txt`; its rate was not kept), doctor without FAIL.
- [x] 8.2 `low_object_in_lane` expects a stop: the box taken away after 3 s standing, `clearance_at` 0.27, `forward_after_stop` 0.05, `goal: succeeded`; header and README rows.
- [x] 8.3 In the simulator (PX4 Rover Speed Rate, profile `sim`): `low_object_in_lane` 3 of 3 PASS (stood 0.215-0.256 m before the box); RTF before and after the layer; regression: the eight lane-borrow scenarios, `lane_keep_lap` and `drive_and_stop` (2 m/s copies) PASS; `box_appears_on_curve` (task 9 of add-lane-borrow-pass).
- [x] 8.4 Oncoming traffic (known gap 1; add-lane-borrow-pass D20): session setting `oncoming_traffic` (scenario `session.oncoming_traffic`, only with `lane_borrow: true`; `start_sim_session.sh --no-oncoming-traffic`, `session.env` `ONCOMING_TRAFFIC`; `run_scenario.sh` fit and start; the runner's session check and the running controller's `borrow_oncoming_speed_mps` against the scenario's assumption, the parameter recorded); the package's tests.
- [x] 8.5 Scenario files: `pass_box_on_arc`, `pass_box_on_straight`, `pass_box_on_right_curve`, `pass_box_at_lane_edge`, `both_lanes_blocked_then_clear`, `box_appears_on_curve` state `oncoming_traffic: false` (their assumption, a one-line comment; limits unchanged); `oncoming_box_during_pass` states `true`, its car unchanged (0.5 m/s, not braking), the box taken away once the car is past and the rover has stood 3 s (`[[{elapsed: 20.0}, {stand_still: 3.0}]]`), limits unchanged; README rows.
- [x] 8.6 In the simulator (PX4 Rover Speed Rate, profile `sim`; design "Known gap: oncoming traffic", reruns after the review): `oncoming_box_during_pass` 3 of 3 PASS (no move out, car at 0.209-0.211 m, the new no-move-out corner limit 0.098 m); the six pass scenarios PASS with a valid run each; `both_lanes_blocked`, `no_pass_near_goal`, `box_appears_after_curve` PASS; `no_pass_in_junction` one valid run FAIL `clearance_at` 0.2506 > 0.25 m (D20 not acting there; open), five indicative PASS; crossing scenarios: first round only, `crossing_box_behind_parked` touched the walker once (open finding of add-crossing-object-stop; closed 2026-12-29, add-sim-speed-rate-drive 5.3b).

