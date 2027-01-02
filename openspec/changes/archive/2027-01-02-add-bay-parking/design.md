## As built (2026-12-12): the functional part only

The lead's scope for this round, in the user's words: "Do not over engineering. Only focus on
functional part for parking." What was built differs from the decisions below where this section
says so. By the decision of 2027-01-02 to keep the design as built, D1, D2, D4, D6, D8, D9, the
first point of D7 and D11's runner text now describe what is built and name what is not; D3, D5 and
the rest of D7 keep their text, and this section says where they differ.

| Decision | As built |
|---|---|
| D1 parking goal | As designed: `BayGoal` tests the goal (held in the course frame) against every bay polygon of `lane_map.json`; inside one, the target is that bay's `parked_pose`, the goal's heading is not used. |
| D2 hand-over | Computed by `BayGoal` from the lane map (projection of the parked pose on the bay's lane centre line, 1.00 m before a perpendicular bay, 0.90 m past a parallel bay's parked pose, refused off the lane piece or where the lane is not straight). `course_map` is unchanged (no `handover`, `exit`, `zone`, `room` in the lane map). The lane part is today's lane subtree with the hand-over pose as its goal. No skip rule. |
| D3 manoeuvre | **Not Smac** (the probe of 2026-12-12: Smac's Reeds-Shepp path into P1 used 1.2 m arcs, 7 cm forward stubs and crossed into P2). One small geometric generator for both bay kinds, `planBayPath` in `src/bay_parking.cpp` (no ROS types), run once per goal by the BT node `BayParkingPath` from the pose where the rover stopped: a straight of 0 to 0.6 m, then arc - straight - arc (the four Dubins words) with radius 0.45 m to the parked pose; forward into a perpendicular bay; in reverse into a parallel bay, where the reverse part may end up to 0.30 m deeper in the bay and a forward straight then pulls the rover to the parked pose (one cusp). Of these candidates the one whose swept outline keeps the largest distance from the edge of "own lane + bay" is taken. Why a function in the BT library: the bay and the lane come from the lane map, which only the tree reads; no planner-server parameter changes (the probe: setting Smac parameters at run time reset Nav2). Why the forward pull: without it every reverse S ending at P1's parked pose left lane + bay by 0.052 m (the front corner over P2's line; prototype, lead straights 0 to 1.0 m, hand-over 0.9 to 1.4 m); ending 0.14 m deeper keeps 0.034 m (unit test). Since 2026-12-19 a perpendicular bay may need one reverse arc first: with the outline's measured half width 0.108 m (commit 6bbf2b8) no forward-only path into A2 keeps 0.01 m from its hand-over pose and five of its six offsets (best 0.007, 0.008, 0.005, -0.004, 0.008, 0.005 m; 0.03 m left of it 0.019 m). The limit is the outline's front left corner at the lane's edge away from the bay, where the last right arc starts: 0.606 m from that arc's centre, which the parked pose fixes (probe, `log/bay_a2_cusp/forward_limit.txt`); a wider bay does not help. So the forward-only search runs first, unchanged, and its path is taken when it keeps the margin; only otherwise one reverse arc of 0.45 m from the start (either way, 1 to 90 deg in 1 deg steps), then the same forward pieces, the same rule over both parts, one cusp, split in two FollowPath calls like the parallel bay's. A2 from the hand-over pose: reverse 11 deg (0.086 m; the nose turns away from the bay, base_link toward it), then forward nose in, 0.018 m (unit test). A reverse arc that turns the nose toward the bay gains nothing (0.007 m). |
| D4 zone | Reduced to the generator's own check: the rover's outline (front 0.237, rear 0.066, half width 0.108 m since 2026-12-17, 0.087 m before) along the whole path inside the band of the bay's lane (centre line +- half the lane width) or the bay polygon, at least 0.01 m from its edge; otherwise error 94 with the reason. No `zone` in the lane map, no `PathInZone` node. |
| D5 controller | As designed: `ParkPath` = Regulated Pure Pursuit, 0.30 m/s, look-ahead 0.20 m, `allow_reversing`, collision detection on the local costmap; velocity smoother and collision monitor in the path as before. Changed: `park_goal_checker` is the package's own `StopDistanceGoalChecker` since 2026-12-19 (Nav2's `PositionGoalChecker` with 0.08 m before; why: Open points). Position only, the heading is judged by D6. A part ends when base_link is within 0.018 m + |v| x 0.207 s of the part's last pose, |v| the linear speed of the odometry twist that Nav2's controller server passes to its goal checker (`odom_topic` /odom, remapped to `/t265/odom_base` by `nav2_bringup.launch.py`) [code]. 0.207 s is the run-on after a stop from 0.30 m/s, 0.062 m (px4brake, `nav2_params_sim_speed.yaml`) [measured], divided by that speed [arithmetic]: a part driven at 0.30 m/s ends 0.080 m before its last pose, as with the 0.08 m before, and a part the rover has not got up to speed on ends closer to it, meant to be where the rover comes to rest; at standstill 0.018 m; a speed that is not finite counts as 0. Stateful as before (once reached it stays reached until the next path). The run-on is taken as proportional to the speed [choice]; below 0.30 m/s it is measured once only, and above this rule: ended at 0.115 m/s while still accelerating, the rover ran on 0.035 m against the 0.024 m the rule assumes (the run in Open points), so a short part may end beyond its last pose rather than before it. Unit tests `test_stop_distance_goal_checker` and `_plugin` (loaded by name as the controller server loads it); the overlay keeps the plugin name, so the tree is unchanged. And the path is driven in two FollowPath calls split at the cusp (a goal checker on the whole path ended the reverse part where it passes near the parked pose). A 1 s wait before planning and before the judge. |
| D6 judge | `ParkedInBay` with the scenario files' limits (perpendicular 0.123 / 0.082 m / 22 deg since the half width 0.108 m, 0.103 m / 28 deg before; parallel 0.17 / 0.052 m / 13 deg, 0.073 m / 19 deg before), no estimate margin; outside: error 95 with the numbers. No second attempt (correction move: not in this round). |
| D7 | Nothing built beyond D5. |
| D8 leaving | Not built. A goal sent while the rover stands in a bay is driven by the lane part as before (FollowLane cannot back out). Built since: `BayExit` (the "As built" block of 2026-12-28 below, tasks.md 7.1). |
| D9 tree | `navigate_to_pose_on_lanes_parking_reversible.xml`: the lane tree with `BayGoal` in its route sequence (route to `lane_goal`), then `Precondition bay_id != ''`: wait, `BayParkingPath`, FollowPath(ParkPath), the part after the cusp if any, wait, `ParkedInBay`. A lane goal runs exactly as in the lane tree (the lane trees' unit tests run on it too). Error codes in `bay_parking_error_code` / `_msg`. |
| D10 switch | `bay_parking` launch argument of `nav2_bringup.launch.py` and `robot_bringup.launch.py`, default false: the same trees and parameters for every node (launch test). True needs a route graph with `lane_map.json` beside it, `lane_controller:=frenet`, `reversible_drive:=true`, `drive_mode:=speed_rate` and no `bt_xml`, else the launch stops with the reason. `start_sim_session.sh --bay-parking`, `BAY_PARKING` in `session.env`. No `session: bay_parking` key for scenarios (a scenario run uses the running session; `run_scenario.sh --fresh` would start one without bay parking). |
| D11 runner | The lane guard does not apply while base_link is inside the polygon of the bay the act's goal lies in (not a zone). The scenario files are unchanged. |

Files: `src/ackermann_nav2_bringup/` `include/.../bay_parking.hpp`, `src/bay_parking.cpp`,
`include/.../plugins/bay_parking_nodes.hpp`, `src/plugins/bay_parking_nodes.cpp` (registered in
`ackermann_lane_goal_bt_nodes`), `behavior_trees/navigate_to_pose_on_lanes_parking_reversible.xml`,
`config/nav2_params_bay_parking.yaml`, `launch/nav2_bringup.launch.py`, `CMakeLists.txt`,
`package.xml`, since 2026-12-19 `include/.../stop_distance_goal_checker.hpp`,
`src/stop_distance_goal_checker.cpp`, `goal_checker_plugins.xml`, tests
`test/test_stop_distance_goal_checker.cpp`, `test/test_stop_distance_goal_checker_plugin.cpp`;
tests `test/test_bay_parking.cpp`, `test/test_bay_parking_launch.py`,
`test/test_lane_goal_bt_nodes.cpp` (parking tree), fixture `test/fixtures/lane_map_hall.json`;
`src/robot_bringup/launch/robot_bringup.launch.py`; `scripts/start_sim_session.sh`;
`src/driving_scenarios/driving_scenarios/runner.py`, `cli.py`, `test/test_runner.py`.

Results: measured in the simulator on 2026-12-12, PX4 speed and rate mode, simulator speed profile,
sessions started with `--bay-parking --lane-borrow`, one fresh session per parking run (evidence
and notes: `log/scenario_checks/parking/`). `park_nose_in` 4 of 4 PASS (stop error along
-0.018..+0.020 m, across <= 0.009 m, heading 12.7..14.4 deg, backward 0.000 m); `park_parallel`
4 of 4 PASS (along -0.075..-0.016 m, across <= 0.010 m, heading 6.5..11.2 deg, about 1.1 m
driven backward). The heading at the stop is the part of the last arc the goal checker cuts off
(0.08 m before the path's end) [inference]. The story's real-time factor was below 0.40 in 4 of
the 8 runs (0.37 to 0.39; laptop on a 43 W charger, CPU clamped); `sim_doctor.sh` after each run
ended without FAIL. With bay parking on, `lane_keep_lap_sim` (acc5) and `pass_box_on_straight`
PASS once each. Not run: the scenarios of D11 items 3 to 5, `--all`, anything on the rover.
(Items 3 to 5 were run since, and `--all` on 2026-12-29, tasks.md 8.1; on the rover still nothing.)

As built (2026-12-26; unit tests, and one simulator run per scenario, listed after this block):
- D11 item 3, occupied bay. Before the rover leaves the lane, the whole path into the bay
  (`BayParkingPath`'s new `global_path`, in the global costmap's frame) goes through Nav2's own
  `IsPathValid` (planner_server `is_path_valid`: the padded footprint on a lethal cell of the
  global costmap; `server_timeout` 1000 ms). If it fails, `BayPathBlocked` ends the goal with 94:
  "no manoeuvre into bay X: the path crosses an obstacle on the global costmap ...". No new layer
  and no run-time parameter. A box the depth scan never marked is not refused here.
- D11 item 4, an occupied bay beside the goal bay (2026-12-28, corrected 2026-12-29).
  `IsPathValid` looks at the padded footprint at the path's poses, on the global costmap; ParkPath's
  collision check also looks up to 0.20 m ahead along its own arc, from where the rover really is,
  and on the controller's own (local) costmap.
  So for a perpendicular bay `BayParkingPath` and `BayExit` read the controller's own costmap first
  (`local_costmap/get_costmap`, odom frame, 8 x 8 m around the rover) and run that check on the
  path (`park_path_check.hpp`), with the rover on the path and off it by a tracking allowance: 10 mm
  and 3 deg into the bay, 30 mm and 6 deg out of it. A path that keeps it stays as it was; else the
  candidate of the same generator with the most room that keeps it; else error 94. The way out tries
  the whole road after the own lane, as before. Parallel bays: no such rule (the plan beside a box in
  P2 is free of the check, and an allowance as measured there would refuse a case that parked 3 of 3).
  - Where the allowance comes from (simulator runs of 2026-12-28, PX4's speed and rate mode,
    simulator profile; not measured on the rover). Into the bay: 95 % of 492 control cycles on the
    last arc of six runs were within 8.0 mm and 2.9 deg (largest 9.3 mm, 4.1 deg), rounded up. A
    seventh run is left out of that sample: s4/R3, 18.6 mm and 7.5 deg (largest 19.6 mm, 8.0 deg),
    driven before the yaw rate rule divided by the speed behind the collision monitor (D5 below).
    Out of the bay: the largest error seen, rounded up, not a share of the cycles. The six recorded
    ways out of A2 run wide to one side each time, with a peak of 23.7 to 26.4 mm and up to 5.9 deg
    (`artifacts/ai/open-tasks-sim/wp2e/exit_errors.txt`). Until 2026-12-29 it was 25 mm and 3 deg,
    which every one of them left at some moment. Run since, 2026-12-29: `park_and_leave` PASS in the suite of tasks.md 8.1.
  - What keeping the allowance tests: nine combinations, 0 and +- the limits across and in heading,
    at the path's own poses, 0.02 m apart (code). It does not say that every state inside the
    allowance is free: in a desk sample of 150 kept ways into A2 with at most 0.06 m of room, 62 had
    a state between two poses that stops the rover, at most 0.15 % of a path's states. No recorded
    run was stopped by one.
  - The check is a copy of Regulated Pure Pursuit's (Nav2 1.3.11). A unit test holds it against the
    plugin itself on 1500 random cases. It found on 2026-12-29 that the copy drew the footprint's left
    edge in the other direction, which can take other cells of the grid: 226 of 60000 random cases
    were decided differently, to either side. Corrected; none of 60000 since. The simulator runs and
    desk samples named here are from before the correction.
  - The room, the least distance from the padded footprint's edge to an obstacle's cell along the
    path, ranks the candidates that keep the allowance (unit test) and is in the plan's log line. It
    does not decide: a path can be kept with less room than another that is refused (desk).
  - The rule does not know how old the local costmap is or whether it is current (code): a grid just
    cleared reads as free. `IsPathValid` and the controller's own check remain.
  - The nodes are synchronous (code). One tick can hold the tree for the costmap (up to 1.0 s), three
    transforms (up to 0.5 s each; a fourth for a way out over the oncoming lane) and the search,
    which a refused way out runs twice. No cancel and no new goal is looked at meanwhile; the rover
    stands.
  - What the wider allowance out of the bay costs (desk, 2026-12-29): beside a box in A1 of which the
    costmap holds every cell, the way out inside the own lane is no longer kept and the one over the
    line to the oncoming lane is taken (0.048 m over it); beside the faces the camera sees it stays
    as before. Beside a box in A3 there is no way out, as with 25 mm and 3 deg.
  - Why the controller's costmap and not the global one (found 2026-12-29 on a recorded run of
    `park_beside_parked`, `artifacts/ai/open-tasks-sim/wp2d/`): the same obstacles lie on other
    cells. The global grid starts where RTAB-Map's map starts (x.x25 m), the local one on multiples
    of 0.05 m, so the two are half a cell (0.025 m) apart in both axes. The box in A3 (face at
    x -2.092) has its near cell edge at -2.075 on the global and at -2.050 on the local costmap.
    The planned path had 0.024 m of room on the global cells and none on the local ones: the
    controller's check stopped the rover on it with 4.5 mm and 1.6 deg of tracking error, inside the
    allowance, and every cell that stopped it was lethal on the local costmap 2.6 to 5.8 s (wall
    time) before the path was planned. The rule as first built, on the global costmap, kept that
    path in 5 of 5 runs. `IsPathValid` still asks the global costmap afterwards, and
    `OncomingLaneFree` too (it needs to know which cells were never seen; the local costmap does
    not keep that).
  - The window reaches 4 m each way, the manoeuvre needs about 1.7 m from the hand-over pose. If it
    does not reach over the whole path: 94, "the controller's costmap does not reach over the whole
    path".
  - Nav2 answers `get_costmap` without locking the grid (`costmap_2d_publisher.cpp`, 1.3.11), so an
    answer during an update can miss cells (laptop, 2027-01-02: 1 of 29032 reads of a local costmap
    lacked a whole wall). So each look reads twice, 0.1 s apart (half the local costmap's update
    period), and a cell is an obstacle when either read has it. Both reads and the 0.1 s share the
    one `timeout_ms`. Not covered: an update longer than 0.1 s, and answers so slow that two updates
    fall on the two reads. Then the path is kept and the controller's check stops the rover as before.
  - Not built: what the rover does when the controller's check stops it in the bay's mouth (cells
    that appear on the way, or an error beyond the allowance). It still waits out the controller's
    patience and ends with 104, askew. No recorded run needs it: all blocking cells were there
    before planning. A careful driver would back out the way he came; that needs a node that turns
    the driven part of the path round, a second FollowPath, the goal's result set to 94, and a
    scenario with an obstacle that appears after planning. The rover would back into the lane
    without seeing behind it.
  - In the simulator with the rule on the controller's costmap (2026-12-29, PX4's speed and rate
    mode, simulator profile, every run on its own session; tasks.md 6.4): no run was stopped by
    the controller's check (0 "detected collision ahead" in eleven parking runs).
    `park_bay_occupied` and `park_beside_parked` were refused with 94 on the lane, 3 of 3 each,
    0.6 to 1.9 s after planning began; `park_nose_in` and `park_and_leave` kept their paths ("room
    to the obstacles' cells 0.52 m, path as without obstacles"). So between a box in A1 and one in
    A3 the rover does not park in A2 on this course, and `park_beside_parked`, which asked for a
    park, failed as written. The user decided on 2026-12-29 that the file asks for the refusal
    (tasks.md 6.4): it has `park_bay_occupied`'s limits since, and one run with it passed.
- D8, leaving. At the start of each goal `BayExit` reads base_link:
  - in a bay, with the goal in that same bay: straight to the judge, no motion;
  - in a bay, with the goal elsewhere: the way out to the bay's hand-over pose. That is
    `planBayExit`: the way in from the hand-over pose, ending where the rover stands, driven
    backwards, under the same 0.01 m rule. It is checked with `IsPathValid` like the way in and
    driven with ParkPath. Then the goal as before. No way out, or blocked: 94. No pose of
    base_link in the goal's frame: 94, "cannot tell whether the rover stands in a bay: no pose
    of base_link in course: ...", nothing driven.
  - D8's exit pose 0.50 m before a perpendicular bay does not keep 0.01 m with the half width
    0.108 m: best -0.009 m for A2.
  - D8 says the way out is driven to `lane_goal_checker`; it is driven to `park_goal_checker`,
    as every ParkPath part. Each part ends when base_link is within 0.018 m + |v| x 0.207 s of
    the part's last pose (at most 0.080 m at ParkPath's 0.30 m/s; 0.018 m at standstill), the
    heading not checked; the run-on after that brings the rover to rest about at the pose (D5).
    That is enough for what follows: the lane part plans its route and FollowLane's path from
    wherever base_link stands, as after any other goal, and its own `lane_goal_checker` judges
    the end of the goal. `lane_goal_checker` (0.10 m, 0.35 rad) would instead end the part
    0.10 m before the pose at any speed and, with the heading more than 20 deg off, not end it
    at all: ParkPath does not turn on the spot for it (`use_rotate_to_heading: false`).
  - Which A2 parked poses have a way out: of the unit tests' offsets, the parked pose,
    0.02 m short at +15 deg and 0.01 m left at +15 deg have one; 0.02 m deep or 0.01 m right at
    +15 deg and the two -15 deg offsets have none. The six park_nose_in end poses measured in
    the simulator (2026-12-12 x5, 2026-12-19 x1: along -0.018..+0.021 m, across <= 0.009 m,
    yaw +12.7..+14.6 deg) have none (best clearance -0.013 or -0.014 m; unit test
    `OpenFindingTheRunsParkedPosesHaveNoWayOut`), so `park_and_leave` is expected to stop with
    94 after its first act.
  - A grid of parked poses over A2's limits (along +-0.123 m in 0.041 m steps, across +-0.082 m
    in 11 steps, yaw +-22 deg in 1 deg steps; agent C's harness) finds a way out for 26 of 77
    positions at some yaw, and at no yaw for all of them: only within about 0.02 m across, and
    at each depth only from a lowest yaw that falls about 5 deg per 0.041 m deeper (about 1 / 0.45
    m, the last arc's curvature): yaw 0 to +9 deg at the parked pose itself. At the six end
    positions the windows are 3 to 13 deg wide (1 deg steps); all six have one only at +2 deg.
  - P1 has a way out from every pose tested.
  - Not handled: a way out that fails while driven (ParkPath's FollowPath fails, e.g. no
    progress) ends the goal with the controller's code and text, which do not name the bay.
- Scenario key `session: bay_parking` (any | true | false). `run_scenario.sh --fresh` passes
  `--bay-parking` for true; a misfit is NOT RUN. The runner's lane guard also leaves out the bay
  base_link stood in when the act started, and in a bay-parking session the bay it stands in
  when the init drive starts; a refused init drive (94: no way out) makes the run NOT RUN
  ("init: the drive to ... ended aborted outside the tolerance"). `run_scenario.sh --all` stops
  the session after every scenario with `bay_parking: true` when more follow, so the next one
  starts in its own (header item 5a), until a rover can leave a perpendicular bay.
- New files: `park_bay_occupied`, `park_beside_parked`, `park_parallel_beside_parked`,
  `park_and_leave`.
- Notes, probes and evidence: `artifacts/ai/close-open-tasks/bay/` (not in git).

In the simulator (2026-12-26; tree a65e570 with this change, PX4's speed and rate mode, simulator
speed profile, `--bay-parking`, one run per scenario, each on its own session; the real-time
factor is the run's own; `artifacts/ai/close-open-tasks/bay/sim/`):
- D11 item 1, `park_nose_in` PASS: along -0.009 m, across -0.007 m, heading 17.0 deg (limit 22),
  backward 0.095 m; 0.47 (the doctor's 2 s sample after the run: 0.38, a FAIL line).
- D11 item 2, `park_parallel` PASS: 0.008 m, 0.000 m, 8.5 deg (limit 13); 0.42.
- D11 item 3, `park_bay_occupied` PASS: refused with 94 on the lane, 0.70 m from the box; the
  probe saw the box in both costmaps from the hand-over pose; 0.43.
- D11 item 4: `park_parallel_beside_parked` PASS (heading 12.6 deg of 13, 0.135 m from the box;
  0.40). `park_beside_parked` FAIL: ParkPath's own collision check stopped the rover while it
  turned into A2 between the two boxes (code 104, across the lane, 0.17 m from the nearer box, no
  contact); 0.37 with the CPU clamped. Open.
- D11 item 5, `park_and_leave` FAIL: parked in A2 at 15.5 deg, then the goal out of the bay was
  refused with 94 (best clearance -0.013 m after one reverse arc), nothing moved; 0.50. Open.
- D11 item 6: not run (run since, 2026-12-29, tasks.md 8.1). Item 7, with `bay_parking` false on the final tree at the rover's speed
  profile: `drive_and_stop` PASS (0.59), `lane_keep_lap` PASS (0.55), the lane tree in the launch
  log.
- D11 item 8: ackermann_nav2_bringup 283 tests, driving_scenarios 545, course_map 342, 0 failures.
So the change is not done: items 4 (the perpendicular bay) and 5 fail, item 6 is not run. The open
choices are in tasks.md 7.1.
(As of 2026-12-26. Since then: `park_and_leave` 3 of 3 PASS (tasks.md 7.1), `park_beside_parked`
asks for the refusal (the user's decision, 2026-12-29), `--all` was run (8.1). On 2027-01-02
tasks.md 1.4, 2.1, 2.2 and 8.1 were closed by decision and 8.4 with its three fixes; no box is
open.)

As built (2026-12-28; unit tests and desk checks at that date, the simulator runs since are in
tasks.md 6.4 and 7.1; numbers and scripts in
`artifacts/ai/open-tasks-sim/wp2/`, not in git, start with `notes.md`):
- D8, leaving over the oncoming lane. Cause of the refused way out: from all eight measured parked
  poses in A2 the best path inside the own lane misses by -0.013 to -0.014 m, held between the line
  to the oncoming lane and the corner of the bay's mouth. With that line alone released, all eight
  have a way out with 0.022 to 0.042 m to the road's edges and the bay's sides, 0.07 to 0.12 m over
  the line (`exit_cause_output.txt`); on a grid of 273 poses (along +-0.03 m, across +-0.015 m, yaw
  -6 to +18 deg) 259 have one (`exit_grid_output.txt`).
  - `planBayExit` tries the own lane first and takes the whole road only if that fails. The 0.01 m
    rule to the road's outer edges and the bay's sides, and the way in, are unchanged.
  - Before the rover moves, `OncomingLaneFree` looks at the global costmap once (two reads, as
    for the local one above): every cell of the oncoming lane beside the way out must be known and
    not lethal. Otherwise 94: "no path out of bay
    A2: it needs the oncoming lane, and it is occupied ..." or "... not known to be free ...".
    `IsPathValid` then checks the path as before.
  - What this does not see: a vehicle coming along the oncoming lane (the manoeuvre takes about 8 s,
    in which one at 2 m/s covers 16 m; the costmap is a memory of what the camera saw), and anything
    behind the rover while it backs out (D7). After a restart in a bay the lane is unknown: refused.
    Enough for the simulator; a rover needs a look backwards and along that lane first.
- D5, ParkPath. Cause of the 13 to 17 deg askew poses: on the arc the rover drives 0.13 to
  0.20 m/s while Regulated Pure Pursuit (RPP) sends the yaw rate for 0.30 m/s, so it turns tighter
  than the path (up to 2.7 1/m, planned 2.22) and ends up inside the arc. `ParkPath` is now
  `ParkPathController`: RPP, with the yaw rate of the measured speed when driving forward; reverse,
  the speed and the collision check are RPP's own. In the simulator (2026-12-28) `park_nose_in`
  ended at 2.1 deg against 14.6 to 17.0 deg before. Where the collision monitor slows the rover, its
  one ratio on speed and yaw rate would widen that arc (slowed to 0.42 beside a parked rover: 1.5
  1/m where 2.2 was planned, 17 mm wide), so the rule divides by the speed PX4 was last asked for
  behind the monitor, read back from the drive's command topic. In steady state the yaw rate that
  arrives is then the path's curvature times the measured speed. That topic is behind the velocity
  smoother too, so the smoother's ramp reads as a slow-down for two to three control cycles in the
  base profile (code; in the simulator's profile the ramp is over after one tick). The yaw rate is
  never above RPP's own (unit test). Ten nose-in parks with the rule ended 0.9 to 3.3 deg askew in
  the simulator on 2026-12-28 (s4 1.87, 1.67, 1.92, 1.40; s6 0.95; s11 1.09, 0.90, 2.92; s13 3.29,
  1.89; `artifacts/ai/open-tasks-sim/`).
  Two limits since 2027-01-02, because Nav2's controller server keeps the last
  speed and the last transform for ever. With the odometry stopped at standstill it commanded
  0.30 m/s straight ahead for 9.9 s, while the collision check looked along the arc (test with the
  controller server).
  - A pose older than ParkPath's `transform_tolerance` ends the drive: the goal ends with Nav2's 102
    (TF_ERROR), a new way for a parking drive to end. The limit is 1.0 s, what the collision monitor
    waits for the same transform. Up to 0.33 m are driven on the last pose (1.0 s and one control
    period of 0.1 s at 0.30 m/s), and the run-on of the stop.
  - A measured speed that stays 0 for 0.5 s of forward commands is not believed: RPP's own yaw rate
    is sent, the arc the check looks along. 19 recorded starts in the simulator took at most 0.12 s to
    a measured speed, and the odometry's longest gap was 0.19 s. Until then the rover drives straight
    on, at most 0.18 m (0.5 s and one period). The limit is also reached while the collision monitor
    holds the rover: the monitor then judges the arc, and the first commands after it lets go carry
    the yaw rate of 0.30 m/s (code; not observed in a parking drive).
  - Not covered: a speed that stops above 0 while the transform goes on; a standing rover's noise
    above 0.001 m/s counts as one. None of this is measured on the rover.
  The collision stop in `park_beside_parked` is not a tracking fault. It was taken for one twice
  (2026-12-28, the two rules above); the stop stayed, at the same place. Its cause is in D11 item 4:
  the path itself is stopped on the controller's cells, without any tracking error.
- D2, junction zones. A bay whose hand-over pose lies in a junction's zone, or before the start of
  its lane, is refused with the reason when a goal asks for it (not by the course generator).
- Task 1.3 (a): `scripts/parking_probe.sh` records a parking run, or drives the reverse probe, and
  prints verdicts. Tried against a stand-in rover only.

## Context

Labels used in this document: **[code]** read from this repository (or the named source tree) on
2026-12-12; **[measured]** from a stored result file; **[source Sn]** from a page listed under
"Sources", read on 2026-12-12; **[arithmetic]** the designer's own calculation from such
values; **[choice]** the designer's own choice. Nothing here was built or run.

### Facts

The gap:

- [code] A session with a course drives every NavigateToPose goal with the lane tree
  (`navigate_to_pose_on_lanes_reversible.xml`, chosen by `nav2_bringup.launch.py` when
  `route_graph` is set). There is no free-space branch in it.
- [code] The route graph (`course_map/route_graph.py`) has nodes along lanes and junction
  connectors only. `EndPathAtGoal` ends the path at the goal's projection on the lane when the
  goal is at most 0.5 m off it. The lane tree's FollowPath uses `lane_goal_checker` (0.10 m,
  0.35 rad), and Nav2's controller server judges the end of the path it was given.
- [measured] `park_nose_in_20261210_235654`: goal succeeded, rover on the lane at
  (-1.77, 2.20), 0.39 m and 90 deg from bay A2's pose (header of `park_nose_in.yaml`).
- [code] FollowLane (`frenet_pursuit_controller`) drives forward only.

The course (`course_map`, `config/courses/hall.yaml`, `geometry.py`):

- [code] Bays are painted rectangles outside the top straight (lane centre y 2.20, driven
  toward -x; lane width 0.40 m, so the road reaches from y 1.60 to 2.40). Parallel bays P1, P2:
  0.65 x 0.32 m. Perpendicular bays A1 to A3: 0.38 x 0.55 m. A bay is not an obstacle; the
  costmaps see only what the depth scan sees.
- [code] `lane_map.json` already lists every bay with `id`, `kind`, `polygon` and
  `parked_pose` (base_link when parked: nose in for perpendicular bays, along the lane for
  parallel ones). A place `park_A2` resolves to that pose.
- [code] Parked poses (course frame): A2 (-1.820, 2.590, 90 deg), P1 (-0.190, 2.560,
  180 deg). Rover outline from base_link: front 0.237 m, rear 0.066 m, half width 0.087 m.
- [code] Room of a parked rover (scenario files): perpendicular 0.123 m each end, 0.103 m each
  side, outline inside the bay up to 28.7 deg; parallel 0.17 m, 0.073 m, 19.2 deg. These are
  the scenarios' `stop_error` limits.

The drive:

- [code] The simulator session runs `reversible_drive:=true`, `drive_mode:=speed_rate`
  (`/cmd_vel` is a speed and a yaw rate, closed by PX4) and `nav2_controller:=mppi`.
  Reversible limits in `nav2_bringup.launch.py`: reverse 0.3 m/s (`min_velocity[0]` -0.3).
- [code] Steering: `RA_MAX_STR_ANG` 0.5236 rad and wheel base 0.174 m give a turning radius of
  0.301 m [arithmetic]. Nav2 plans with `minimum_turning_radius` 0.45 m (planner, MPPI,
  `course_map`), so a planned arc uses 67 % of the curvature the steering has [arithmetic].
- [code] PX4's Ackermann rate control (`AckermannRateControl.cpp` of the session's PX4 tree):
  the steering feed-forward is `atan(yaw rate x wheel base / speed)` with the signed speed, so
  it is right in reverse; the yaw-rate feedback runs "Only when driving forwards"; at zero
  speed the steering setpoint is zero. So there is no steering at standstill in this mode, and
  reverse steering is feed-forward only.
- [code] A moving rover is never commanded below 0.30 m/s (the speed the rover's ESC starts
  at; `nav2_params_sim_speed.yaml`). From 0.30 m/s the simulated rover runs on 0.062 m after
  a zero command [measured, px4brake 2026-12-12, quoted in that file].

Obstacles:

- [code] One sensor: the depth camera looking forward (80 deg wide [code, URDF 1.396 rad],
  2.5 m used, nothing nearer than about 0.15 m). Local costmap (odom, 8 x 8 m, 0.05 m) and
  global costmap (map: RTAB-Map's grid plus the same scan). The footprint is the outline grown
  by 0.05 m.
- [code] The collision monitor (`FootprintApproach`, 1.2 s) tests the footprint moved along
  the commanded motion against the scan's present points. It keeps no memory: behind the
  rover it sees nothing.
- [arithmetic] At a hand-over point 1.0 m before A2 the camera sees the bay's mouth 11 to
  18 deg to the right and its centre 31 deg, inside its 40 deg; the back corners are in view
  earlier on the approach.

Localisation:

- [measured] The stack's own pose against Gazebo's on the lanes (`estimate_error` in the 25
  newest result files under `log/scenario_checks`, speed and rate mode): along p95 at most
  0.027 m (max 0.034 m), across at most 0.006 m. Not measured in or beside a bay.
- [code] Every lane goal is guarded by `CoursePositionConfirmed`; an unconfirmed position
  halts the drive (error 91).

Installed (the session's container, read 2026-12-12): Nav2 1.3.11 with `nav2_smac_planner`,
`nav2_regulated_pure_pursuit_controller`, `nav2_mppi_controller`, `nav2_route`,
`opennav_docking`; goal checkers Simple, Stopped, Position; BT nodes `ComputePathToPose`
(`planner_id`), `FollowPath` (`controller_id`, `goal_checker_id`, `progress_checker_id`),
`GetCurrentPose`, `ArePosesNear`, `GoalUpdated`.

### What series cars and open stacks do

Pages were fetched and read as text (not a model's summary), except where "not verified" says
otherwise. "Passenger car" below is the page's own vehicle class.

| System | Vehicle | Slot from | Planner | Manoeuvre | Src |
|---|---|---|---|---|---|
| Bosch park assist | passenger car | ultrasonic, driving past | path, moves | steers only | S1 |
| Valeo Park4U | passenger car | ultrasonic side scan | finite moves | under 10 km/h | S5, S6 |
| Bosch / Mercedes valet | S-Class, EQS | garage cameras | guided by the garage | driverless | S4 |
| Autoware | road vehicle | goal on the map | arcs; Hybrid A* | one direction a piece | S11-14 |
| Apollo valet | road vehicle | spot on the HD map | Hybrid A*, optimiser | zig-zag | S15-18 |
| Nav2 | car-like robots | goal pose only | Hybrid A*, lattice | RPP reverses at cusps | S19-23 |

Slot detection:

- [source S1] Bosch: "A special sensor integrated into the side of the front bumper scans the
  side of the road as the vehicle drives past." Passenger cars.
- [source S6] Valeo authors: "Current systems on the market rely solely on range sensor data,
  typically ultrasonics, for slot detection, remeasurement and collision avoidance"; range
  sensors "require other obstacles in the scene to identify the bounds of the parking slot",
  cameras detect "the line markings on the road". Passenger cars.
- [source S7] ISO 16787 (light vehicles): the system "searches the environment adjacent to the
  vehicle for suitable parking areas between other parked vehicles or markings on the road
  such as painted lines".
- [source S4, S9] Valet parking: the bay is assigned. Bosch cameras in the garage "identify
  vacant parking spaces, monitor the driving aisle and its surroundings, and detect obstacles
  or people in the aisle". ISO 23374-1: level 4 "within a prescribed area of a parking
  facility", with sub-systems "distributed among vehicles, facility equipment and user
  domains".
- [source S15] Apollo: the planner's inputs are perception obstacles and "The Region of
  Interest (ROI) which is obtained via HD Map".

Phases and planning:

- [source S16] Apollo valet has two stages. "Approaching the Parking Spot: ... standard
  planning algorithms are used ... The car will gradually cruise to a halt once it has found
  the right stopping point required in order to reverse into the parking spot." Then
  "Parking: ... Open Space Planner algorithm is used to generate a zig-zag trajectory which
  involves both forward and reverse driving (gear changes)". [source S15] The planner is
  Hybrid A* followed by an optimisation that smooths and keeps clear of obstacles.
- [source S11] Autoware switches from LaneDriving to Parking when "is in parking lot & goal is
  not in lane", and back when "parking is completed and is in lane". [source S12] Its
  freespace planner "is currently based on Hybrid A* search algorithm"; "the output
  trajectory will be split to include only the single direction path"; it can replan "when
  obstacle has found on the trajectory" or "when vehicle is out of course", and publishes a
  "stop trajectory before planning new trajectory"; it has thresholds to tell that the
  vehicle has stopped (1.0 s below 0.01 m/s). [source S14] Its costmap node can work from the
  map's parking lot area (`use_parkinglot`).
- [source S13] Autoware's goal planner tries simple geometry first (order "SHIFT",
  "ARC_FORWARD", "ARC_BACKWARD") and uses the freespace planner when the vehicle "gets
  stuck". Its geometric parallel parking: "two arc paths with discontinuous curvature. It
  stops twice in the middle of the path to do dry steering", with the steering limit scaled
  by 0.72 and 1.38 m/s both ways.
- [source S1] Bosch: "the system calculates the optimum path into the space, the necessary
  steering movements, and the number of maneuvers needed". [source S6] Valeo authors: the
  trajectory ends "in the middle of the parking slot ... without any collision and a finite
  amount of manoeuvres/direction changes"; for parallel parking "entering the parking space
  is completed in a single manoeuvre, with further manoeuvres used to align".
- [source S19] Nav2: SmacPlannerHybrid is the "SE2 planner for ackermann and car-like
  robots"; Hybrid-A* and State Lattice "are both kinematically feasible and support
  reversing". `motion_model_for_search` is "DUBIN" or "REEDS_SHEPP"; `reverse_penalty`
  applies only with the second; `smooth_path` can be switched off.

Control and speed:

- [source S10] UN Regulation 79 (vehicle categories M, N and O: cars, buses, lorries,
  trailers): a parking function is an "ACSF of Category A", which "shall only operate until
  10 km/h (+ 2 km/h tolerance)".
- [source S6] Valeo authors: the vehicle drives the trajectory "within a limited speed range
  typically under 10kph". [source S17] Apollo: `max_forward_v` 1.0, `max_reverse_v` 1.0,
  `gear_shift_period_duration` 2.0 (m/s and s by their names).
- [source S20, S21] Nav2: Regulated Pure Pursuit "is good for exact path following and is
  typically paired with one of the kinematically feasible planners"; `allow_reversing`
  "Enables the robot to drive in the reverse direction, when the path planned involves
  reversing (which is represented by orientation cusps)"; it cannot be combined with
  `use_rotate_to_heading`. [source S22] MPPI needs `enforce_path_inversion` to change
  direction where the plan does (tolerances 0.2 m, 0.4 rad by default).

Final pose:

- [source S17] Apollo calls the destination reached within `is_near_destination_threshold`
  0.1 (m) and `is_near_destination_theta_threshold` 0.05 (rad). [source S18] Its road tests
  of valet parking ended 0.033 to 0.065 m beside the planned end pose and 0.04 to 1.27 deg
  off it (road tests; the car is not named in what was read).
- [source S6] Valeo authors want the slot localised to "30cm in direction of the camera
  optical axis and 10cm in direction laterally", and say "During the parking manoeuvre the
  system continues to remeasure the location of both the intended parking slot and the ego
  vehicle itself."
- [source S12] Autoware's `th_arrived_distance_m` is 1.0 m: it ends a trajectory piece, it is
  not a parking tolerance.
- No primary number for the final pose tolerance of a series car was found (not verified).

Supervision:

- [source S10] R79 5.6.1.1.4: with accelerator or brake control "the vehicle shall be
  equipped with a means to detect an obstacle (e.g. vehicles, pedestrian) in the manoeuvring
  area and to bring the vehicle immediately to a stop to avoid a collision". For remote
  parking the driver holds a control down and the vehicle stops when it is released.
- [source S3] Bosch home zone park assist: "If the vehicle's surround sensors detect a
  stationary object in the driveway, the vehicle is braked." Passenger cars.
- [source S8] ISO 20900 (light vehicles): the driver "supervises the safety throughout the
  system manoeuvres", from the seat (type 1) or remotely in line of sight (type 2).
- [source S4] Bosch / Mercedes valet (garage sensors): "Bosch sensors in the parking garage
  monitor the driving corridor and its surroundings and provide the information needed to
  guide the vehicle."
- [source S23] Nav2's collision monitor is there for "obstacles that virtually appear out of
  no where"; its approach model keeps the robot `time_before_collision` from a collision.

What this change takes from it (the designer's reading, not a claim of equivalence): the two
phases with a stop between them (Apollo, Autoware); the bay from the map and the manoeuvre
bounded to a region (Apollo's ROI, Autoware's parking lot); an exact curve first and a search
only where it is blocked (Autoware's order; Smac's Dubins or Reeds-Shepp expansion is that
curve); a plain path follower at a fixed low speed (0.30 m/s is 9.7 km/h at the course's 1:9
[arithmetic]); the end judged against the bay, more tightly than the bay's room. What it does
not have: a sensor that measures the bay, and a sensor behind the rover.

### Sources

- S1 `https://www.bosch-mobility.com/en/solutions/parking/parking-assist/`
- S2 `https://www.bosch-mobility.com/en/solutions/parking/remote-park-assist/` (same sensor;
  "The parking maneuver only continues as long as the driver presses the button")
- S3 `https://www.bosch-mobility.com/en/solutions/parking/home-zone-park-assist/`
- S4 Bosch press release of 2022 (one URL, split here):
  `https://www.bosch-presse.de/pressportal/de/en/world-first-bosch-and-mercedes-benzs-`
  `driverless-parking-system-approved-for-commercial-use-248960.html`
- S5 `https://www.valeo.com/en/park4u-automated-parking/`
- S6 Heimberger, Horgan, Hughes, McDonald, Yogamani (Valeo), "Computer vision in automated
  parking systems", Image and Vision Computing 68 (2017): `https://arxiv.org/abs/2104.12537`
  (read as `https://ar5iv.labs.arxiv.org/html/2104.12537`)
- S7 ISO 16787:2017 abstract: `https://committee.iso.org/standard/73768.html`
- S8 ISO 20900:2023 abstract: `https://committee.iso.org/standard/82953.html`
- S9 ISO 23374-1:2023 abstract: `https://committee.iso.org/standard/78420.html`
- S10 UN Regulation 79, 03 series, in the EU's Official Journal:
  `https://eur-lex.europa.eu/legal-content/EN/TXT/HTML/?uri=CELEX:42018X1947`
- S11 to S14 Autoware Universe, under
  `https://autowarefoundation.github.io/autoware_universe/main/planning/`:
  `autoware_scenario_selector/`, `autoware_freespace_planner/`,
  `behavior_path_planner/autoware_behavior_path_goal_planner_module/`,
  `autoware_costmap_generator/` (flowcharts read in each package's README.md on GitHub)
- S15 to S17 Apollo r6.0.0, under `https://github.com/ApolloAuto/apollo/blob/r6.0.0/`:
  `docs/specs/Open_Space_Planner.md`, `modules/planning/README.md`,
  `modules/planning/conf/planning_config.pb.txt`
- S18 He et al. (Baidu), "TDR-OBCA", `https://arxiv.org/abs/2009.11345`
- S19 to S23 Nav2, Jazzy pages under
  `https://docs.nav2.org/jazzy/configuration_and_development/`:
  `configuration_guide/planners_plugins/smac/` (and `smac_hybrid/configuring_smac_hybrid/`),
  `configuration_guide/controller_plugins/configuring_regulated_pp/`, `tuning_guide/`,
  `configuration_guide/controller_plugins/mppi_controller/configuring_mppic/`,
  `configuration_guide/core_servers/collision_monitor/configuring_collision_monitor_node/`

Not verified: Tesla Autopark and BMW Parking Assistant (the manual pages refused the fetch;
only a search engine's excerpts were seen, so nothing from them is used); Continental;
Mercedes's own page (404); the paper Autoware cites for its arc method (Vorobieva et al.,
IFAC 2012; not reachable); the ISO standards beyond their abstracts (no number is taken from
them); the vehicle class of the Autoware and Apollo pages (they do not name one; "road
vehicle" in the table is the designer's word).

## Goals / Non-Goals

Goals: a goal in a bay parks the rover in that bay or fails with the reason; the lane stack
drives the lane part unchanged; obstacles are respected; nothing changes with the switch off.

Non-goals: detecting bays from paint or parked vehicles; choosing a free bay; backing into a
perpendicular bay; the real rover.

## Decisions

### D1. A goal inside a bay's polygon is a parking goal for that bay

[choice] The goal (held in the course frame by `HoldGoalInFrame`, as today) is tested against
the `polygon` of every bay in `lane_map.json`. Inside one: the target is that bay's
`parked_pose` from the map, and the heading of the goal that was sent is not used (a click in
the Control Center has no meaningful heading). Outside all: a lane goal, exactly as today.
The node `BayGoal` does this for the goal; D8's node `BayExit` uses the same function (`bayAt`)
on the rover's own pose. Not built: a node `BayAt` of its own. Why: these two nodes are the only
users.

Why the map and not detection: the bay's place is known in the course frame and the stack
keeps its position in that frame; valet systems and both open stacks take the spot from the
map too (S4, S15, S11). A bay measured from its lines would be better on a real floor and is
left out (Open points).

### D2. Two phases with a stop between them; `BayGoal` computes the hand-over point

[choice] Phase 1: today's lane subtree (route, `EndPathAtGoal`, FollowLane, `lane_goal_checker`,
the guard, its recovery) drives to the bay's hand-over pose, a point on the centre of the lane
beside the bay, and stops there. Phase 2 plans from where the rover then stands.

`BayGoal` computes the hand-over pose from the lane map when the goal is driven: the parked
pose's projection on the centre line of the bay's lane (the bay's polygon says which bay the goal
is in), then the distance below along that lane, heading along it. The distances are the node's
ports `handover_perpendicular_m` and `handover_parallel_m` [choice]:

- Perpendicular bay: 1.00 m before the bay. A2: (-0.82, 2.20, 180 deg). [arithmetic] With 0.45 m
  arcs the forward path left-straight-right into A2 needs at least 0.774 m: 21 deg to the left
  (0.03 m toward the centre line), then 111 deg to the right. The outer front corner passes
  0.053 m inside the line to A3 (with the outline of 2026-12-12, half width 0.087 m).
- Parallel bay: 0.90 m past the parked pose. P1: (-1.09, 2.20, 180 deg). [arithmetic] The reverse
  S of two 0.45 m arcs for the 0.36 m side shift is 0.72 m long (53 deg each).

A bay gets no hand-over pose, and the goal ends with error 94 and the reason, when the point is
off the bay's lane piece, lies in a junction's zone (the rover would stop and wait where others
cross) or the lane is not straight between the bay and it. The check is made when a goal asks for
the bay (and when the rover leaves it, D8). The course generator does not make it, so such a
course is still generated. From a lane the rover does not move for such a goal; a rover that
stands in another bay has driven out of that one first (D8).

Not built: `handover` per bay in `lane_map.json`, style values for the two distances, and the
generator refusing a course. Why (decision of 2027-01-02): the hand-over pose then has one source,
the code that drives it, instead of two that can drift apart, and the refusal is safe at the time
it matters.

Why a stop: both open stacks stop before the manoeuvre (S16, S11, S12); the planner then
starts from a measured pose at rest, and FollowLane's stop is already tuned.

Phase 1 is skipped when the rover stands in the goal bay: the goal is judged where the rover
stands (D8). Not built: the skip within 0.20 m of the hand-over pose (`ArePosesNear`). Why: only
the functional part was built (As built).

### D3. The manoeuvre is planned once, by SmacPlannerHybrid

[choice] Two more instances of the planner that is already configured, in the planner server
that already runs, on the global costmap:

- `ParkForward` (`motion_model_for_search` DUBIN) for perpendicular bays: nose in, no
  reversing, which is what `park_nose_in` demands (`backward_m` 0.02).
- `ParkReverse` (REEDS_SHEPP) for parallel bays and for leaving a bay (D8).

Both: `minimum_turning_radius` 0.45 (as everywhere; 33 % of the steering stays for the
controller, D5), `smooth_path` false (the Dubins or Reeds-Shepp curve is kept as computed),
`lookup_table_size` 5.0 (a manoeuvre is about 1 m), `max_planning_time` 2.0,
`tolerance` 0.05, the rest as `GridBased`. `BayAt` gives the tree the planner's name for the
bay's kind. The plan is computed once per attempt, not once a second: a new Hybrid A* answer
in the middle of a reverse move could change the manoeuvre under the controller (Autoware
replans only on an obstacle or off course, S12).

Rejected:

- Own arc geometry (Autoware's arc planner, S13): new code for what the planner's analytic
  expansion already returns, and no answer when a neighbour blocks the curve.
- Bay connectors in the route graph, driven by FollowLane: no reversing, so no parallel bay
  and no leaving; a fixed curve that ignores obstacles.
- Nav2's docking server: its approach controller does not respect a turning radius, and a
  staging pose in front of a bay does not fit on a 0.8 m road.
- The State Lattice planner: needs a generated control set; Hybrid A* is already tuned here.

### D4. The manoeuvre stays on the own lane and the bay

[choice] A free-space plan knows no lanes, so the bound is part of the path generator (D3 as
built). The region is the band of the bay's lane (its centre line +- half the lane width)
together with the bay's polygon, both from the lane map, and the rover's outline stays at least
0.01 m inside it along the whole path. Without such a path the goal fails with error 94 (D6).
The way in then never crosses the centre line (the way out may, D8), and a path that would loop
through the hall cannot be built. Before the rover leaves the lane the path is also checked
against the obstacles (D11 items 3 and 4). Apollo plans inside a region of interest from its map
and Autoware inside the map's parking lot (S15, S14).

Not built: a `zone` per bay in `lane_map.json` and a node `PathInZone`. Why (decision of
2027-01-02): the generator takes only paths inside the region it makes from the lane and the bay,
so a zone would be a second description of the same bound.

### D5. Regulated Pure Pursuit drives it at 0.30 m/s, both ways

[choice] A third controller plugin `ParkPath`
(`nav2_regulated_pure_pursuit_controller`), loaded only with the switch on:
`desired_linear_vel` 0.30 and `min_approach_linear_velocity` 0.30 (one speed, the lowest
the rover drives; the regulated slow-downs off), `allow_reversing` true,
`use_rotate_to_heading` false, `lookahead_dist` 0.20 (fixed; first value),
`use_collision_detection` true. It sends a speed and a yaw rate, which is what the session's
drive mode takes. The command passes the velocity smoother and the collision monitor as every
command does.

- Why not FollowLane: forward only, and built around a lane.
- Why not MPPI first: as tuned here it ends free-space goals 0.35 m and 0.6 rad wide
  [code, `general_goal_checker`], and it needs `enforce_path_inversion` for a cusp (S22).
  It is the fallback if RPP cannot hold the tolerances in task 6.
- No steering at standstill: PX4's mode gives none [code], Autoware's arc method needs it
  (S13), Reeds-Shepp curves jump in curvature. At 0.30 m/s and a steering lag of about
  0.1 s the wheels need about 0.03 m of path to follow a jump [arithmetic]; the 33 %
  curvature reserve is there for that. To be measured (task 1.3).
- The stop: `park_goal_checker` (SimpleGoalChecker, `stateful` false, 0.08 m, 0.20 rad)
  only ends FollowPath; it is not the judge (D6). 0.08 m is the run-on from 0.30 m/s
  (0.062 m [measured]) plus half a control period [arithmetic]; first value.

### D6. The goal succeeds only when the stack's own pose is in the bay

[choice] After the manoeuvre and a 1 s wait the node `ParkedInBay` compares the rover's pose in
the course frame (the stack's own, from TF) with the bay's pose: along and across the bay pose's
heading and in heading. The limits are fixed values in the parking tree, the same as the
`stop_error` limits of `park_nose_in` and `park_parallel` (the room of the hall's bays around the
parked outline, half width 0.108 m):

| bay | along | across | heading |
|---|---|---|---|
| perpendicular | 0.123 m | 0.082 m | 22 deg |
| parallel | 0.170 m | 0.052 m | 13 deg |

Inside: the goal succeeds. Outside: it fails with error code 95; there is no second attempt.
No margin is taken off for the error of the stack's pose (on the lanes at most 0.034 m along,
Context), so a success can be that much outside the bay's room. The numbers belong to the hall's
bay sizes: a course with other bays is judged by the same ones.

Not built: limits from a `room` per bay in `lane_map.json` less `estimate_margin_m` 0.03 m with
0.20 rad, and a 2 s wait with one more attempt. Why: there is no `room` in the lane map (decision
of 2027-01-02: the room on the way in is the path generator's rule and `IsPathValid`, D4), and the
margin and the second attempt were left out of the functional build (As built).

Errors (below 100, beside 91 to 93 of the course position guard), with the text in
`error_msg`: 94 "no manoeuvre into bay A2: ..." (no hand-over pose, no path, a blocked path or no
room beside an obstacle); 95 "not parked in bay A2: along ... (limit ...), across ..., heading
..." .

### D7. Obstacles: what is in the loop, forward and in reverse

- As built: before the rover leaves the lane the whole path is checked against the global
  costmap with the padded footprint (`IsPathValid`). A box in the goal bay: error 94, the rover
  stays on the lane. Beside an occupied neighbour of a perpendicular bay the generator takes a
  path that leaves room on the controller's costmap, or refuses (D11 item 4). Not built: a search
  planner that plans around a box (D3).
- [code, S20] While driving, RPP projects the footprint along its command for up to 1 s on
  the local costmap and stops on a collision; FollowPath then fails and the attempt ends.
- [code] The collision monitor stays in the command path. Forward it sees what the camera
  sees. In reverse it sees nothing: the camera looks the other way.
- So a reverse move is driven on the costmap's memory of what the camera saw while the rover
  drove past the bay (series cars measure the slot the same way, S1, but then watch the
  rear, S10). An object that arrives behind the rover after that is not seen. This is the
  main reason the change is simulator only (D10).
- [choice] The lane tree's rule "the recovery never clears a costmap" holds here too.

### D8. Leaving a bay: the way in, driven backwards

[choice] At the start of each goal the node `BayExit` reads where base_link stands. Inside a
bay's polygon, with a goal that is not in that bay, the rover first drives out to the bay's exit
pose on its lane, then drives the goal as usual. The exit pose is the bay's hand-over pose (D2):
the same function and the same distances (the ports `exit_perpendicular_m` 1.00 and
`exit_parallel_m` 0.90, which have to stay equal to `BayGoal`'s). The way out is the generator's
way in from that pose to where the rover stands, driven backwards, under the same rules: the
outline 0.01 m inside the own lane and the bay, `IsPathValid` and, for a perpendicular bay, room
on the controller's costmap. It is driven with `ParkPath`, each part ended by
`park_goal_checker`. Only where no way out fits inside the own lane and the bay is one over the
whole road taken, and then `OncomingLaneFree` looks at the oncoming lane first (As built,
2026-12-28). Without a way out, or without a pose of the rover: error 94, nothing driven. A goal
in the bay the rover stands in goes straight to the judge of D6.

Without this the rover cannot take a goal after parking (FollowLane cannot back out), and
the scenario suite stops at the first parking scenario. Backing out of a perpendicular bay
is a blind reverse into the lane (D7).

Not built: an `exit` pose per bay in `lane_map.json` (for a perpendicular bay 0.50 m before its
centre), a plan with `ParkReverse` checked against a zone, and `lane_goal_checker` at its end.
Why (decision of 2027-01-02): one source for the pose, the code that drives it; the 0.50 m pose
does not keep 0.01 m with the half width 0.108 m (best -0.009 m for A2); there is no Smac planner
and no zone (D3, D4).

### D9. The tree, and what is reused

A new tree file `navigate_to_pose_on_lanes_parking_reversible.xml` [choice], used only with
the switch on. Sketch of what it does:

```
ReactiveSequence
  CoursePositionConfirmed                      unchanged: guards everything
  Sequence
    HoldGoalInFrame
    BayExit                                    plans the way out when the rover stands in another bay
    the way out (D8)                           OncomingLaneFree if needed, IsPathValid, FollowPath(ParkPath)
    the lane part                              skipped when the rover stands in the goal bay
      BayGoal                                  a goal in a bay: the hand-over pose, else the goal
      route, EndPathAtGoal, FollowLane, the lane recovery
    the parking part                           only for a goal in a bay
      the way in                               skipped when the rover stands in the goal bay
        Wait, BayParkingPath, IsPathValid
        FollowPath(ParkPath), after the cusp if any
      Wait, ParkedInBay
```

There is no retry of the parking part. A new goal that does not lie in the bay being parked in
ends the parking part with a failure; a goal changed during the way out is read when the lane
part starts. A cancel halts the tree as today.

| Part | Status |
|---|---|
| route server, `EndPathAtGoal`, FollowLane, lane checkers, the guard | reused unchanged |
| planner server | unchanged; `IsPathValid` asks it about the global costmap |
| controller server | one more plugin `ParkPath` (`ParkPathController`, RPP inside) and goal checker |
| velocity smoother, collision monitor, costmaps, blind-zone hold | reused unchanged |
| `Wait`, `IsPathValid` | stock nodes |
| `BayExit`, `BayGoal`, `BayParkingPath`, `ParkedInBay`, `OncomingLaneFree`, `BayPathBlocked` | new, in `ackermann_lane_goal_bt_nodes` |
| `nav2_params_bay_parking.yaml`, the tree file, launch argument | new |

The path, the hand-over pose and the checks are functions without ROS types that are unit tested,
with thin nodes around them. The nodes that need the bays read the lane map from their `lane_map`
port, which the launch file sets to the `lane_map.json` beside the route graph.
`_trees_for_follow_lane` in the launch file leaves a FollowPath node alone that names its own
controller and checkers.

Not built: the nodes `BayAt` and `PathInZone`, a second and third Smac instance, one retry of the
manoeuvre, and `handover`, `exit`, `zone`, `room` per bay in `lane_map.json`. Why: D1, D2, D4,
D6 and D3 as built.

### D10. Off by default; simulator only

[choice] `bay_parking` (launch argument of `nav2_bringup.launch.py` and
`robot_bringup.launch.py`), default `false`: the tree file, the plugin lists and every
parameter are those of today, and a launch test pins that. `true` needs a route graph with a
lane map, `reversible_drive:=true` and `drive_mode:=speed_rate`; otherwise the launch stops
with the reason. `start_sim_session.sh --bay-parking` sets it and writes `BAY_PARKING` to
`session.env`; a scenario asks for it with `session: bay_parking: true`.

Simulator only, and why:

- No sensor looks behind the rover (D7).
- The rover boots RoverManual, where `angular.z` is a steering command; RPP sends a yaw rate.
- The rover's ESC has a dead band and its reverse behaviour is not characterised.
- The rover has no course with bays, and the localisation beside a bay is untested.

### D11. The scenario runner and the finish condition

Runner [choice]: its lane guard (ABORTED when base_link is more than 0.30 m from every lane
centre; a parked base_link is 0.36 to 0.39 m from it) does not apply, in a session with bay
parking, while base_link is inside the polygon of the bay the drive's goal is in or of the bay
base_link stood in when the drive started. Nothing else of the judging changes; the truth is
still Gazebo's pose. Not built: a `zone` per bay for it. Why (decision of 2027-01-02): the hall's
bays begin 0.20 m from the lane centre, so on the way into a bay a base_link more than 0.30 m
from the lane is already inside the bay's polygon.

The change is done when all of these hold (PX4's speed and rate mode, simulator speed
profile, `--bay-parking`, a session `sim_doctor.sh` passes, three runs each unless said):

1. `park_nose_in` PASS: goal succeeded, `stop_error` within 0.123 m along, 0.103 m across,
   28 deg, `backward_m` at most 0.02 (the file's limits, unchanged). Since the half width
   0.108 m (2026-12-17/19) the file's limits are 0.123 m, 0.082 m, 22 deg and `backward_m`
   0.149 m (the reverse arc first, D3 as built).
2. `park_parallel` PASS: goal succeeded, `stop_error` within 0.17 m, 0.073 m, 19 deg
   (unchanged). Since the half width 0.108 m: 0.17 m, 0.052 m, 13 deg.
3. New `park_bay_occupied` (a box in A2) PASS: goal aborted with error code 94, no contact
   (`min_clearance_m`), base_link still on the lane.
4. New `park_beside_parked` (rover-sized boxes centred in A1 and A3, goal A2) and
   `park_parallel_beside_parked` (one in P2, goal P1) PASS: goal succeeded within the limits
   of 1 and 2, no contact.
   Changed 2026-12-29 by the user's decision: `park_beside_parked` PASS means the goal aborted
   with error code 94 before the rover leaves the lane, no contact, as in 3. Between two
   rover-sized boxes the stack finds no way into A2 that leaves the parking controller's
   check free (D5); the spec delta's scenario takes a park or this refusal.
5. New `park_and_leave` (A2, then `start`, then P1, then `start`) PASS: four goals
   succeeded.
6. `run_scenario.sh --all`: no scenario that passed before the change fails, the six at the
   rover's speed included; one run.
7. With `bay_parking` false: the launch test (same tree, same parameters), and
   `drive_and_stop` and `lane_keep_lap` PASS; one run.
8. Unit tests of `course_map`, `ackermann_nav2_bringup`, `driving_scenarios` pass; no new
   ERROR lines; PX4 stays in its drive mode.

Limits of new scenarios are set from geometry or stack parameters, as the package's README
requires, when the files are written.

## Risks / Trade-offs

- **Tolerance of the parallel bay.** 0.043 m across at the judge is tight for a pure pursuit
  that reverses with feed-forward steering only. Mitigation: the correction attempt; then
  MPPI; then the lead decides about the margin (never the scenario's limit).
- **Curvature jumps.** No steering at standstill; the reserve between 0.45 m and 0.30 m has
  to absorb them. Measured in task 1.3 before anything is tuned.
- **Blind reverse.** See D7. In the simulator a scenario can show a contact; none of the
  listed ones puts an object behind the rover after it has passed.
- **Course position beside a bay.** The lane-line localiser has not been run with the rover
  across the lane or facing the wall. If the position becomes unconfirmed, the guard halts
  the manoeuvre (error 91) with the rover half in the bay. Task 1.3 measures it.
- **The camera's view of the bay.** A box deep in a bay may be seen late or not at all from
  the lane; then the plan goes into it and only RPP's check and the monitor remain (forward).
- **Smac on a 0.05 m grid.** The goal's heading is binned to 5 deg and collision cells are
  0.05 m: margins of 0.05 m to a neighbour may read as blocked. `park_beside_parked` shows it.
- **The cusp.** A path that folds back (leaving A2) can confuse the nearest-pose search of a
  path follower; `max_robot_pose_search_dist` is the knob.
- **More in the tree.** One more tree file to keep in step with the lane tree; the launch
  test compares the shared subtree with the lane tree's.
- **Two frames.** The manoeuvre is planned in the map frame and the bay lives in the course
  frame. A correction of the course placement during the few seconds of a manoeuvre is not
  followed; the judge of D6 works in the course frame and catches it.
- **The simulated rover turns wider than its wheels point.** In reverse, where PX4 has no
  yaw-rate feedback, an arc planned at 0.45 m is driven at about 0.55 m until the controller's
  look-ahead pulls the rover back (tasks.md 1.4). Half of the excess comes from the model's one
  steering angle on two separated front wheels (0.500 m with both wheels on the centre line,
  one probe, 2027-01-02); the rest is not explained. Measured on six recorded ways out: the
  outline stayed inside the own lane and the bay out of A2, by 0.9 mm at least, and crossed the
  edge on the forward part out of P1 in four, by up to 3.6 mm. The probe and the six runs were
  driven in PX4's speed and rate mode at the simulator's speed profile. The model is left as it
  is. This is a limit of the simulator and says nothing about the rover, whose steering linkage
  is not measured.
- **The planned path has a little less room than the requirement's 0.01 m.** The generator
  checks the outline at points 0.03 m apart. Sampled every 1 mm, the five recorded plans out of
  A2 have 1.0 to 1.4 mm less room between two points, 9.6 mm at the least; the five out of P1
  show no difference. The plan's log line says up to 4.5 mm more than that sampling finds, and
  the rest of the difference is not traced (tasks.md 1.4).

## Open points (for the lead)

- Leaving a bay (D8) in this change, as proposed, or as its own change with a rule that
  refuses goals from inside a bay until then. Settled: built in this change (tasks.md 7.1).
- Nose in with a reverse arc first (As built, D3, since 2026-12-19): `park_nose_in`'s
  `backward_m` is now 0.149 m (A2's planned 0.086 m plus the run-on 0.062 m after a stop from
  0.30 m/s that `park_goal_checker`'s comment cites), was 0.02 m ("nose in needs no
  reversing"). The risk found in review was measured in the simulator on 2026-12-19 (PX4 speed
  and rate mode): with `PositionGoalChecker` at 0.08 m the 0.086 m reverse part into A2 was
  ended after 8.7 mm, because the rover had come within 0.08 m of the part's end; it then
  ran on to 0.043 m and turned 2.1 deg of the planned arc. In the same run's samples the rover
  needed about 0.10 m from standstill to reach 0.25 m/s and 0.15 m to reach its steady
  0.28 m/s, so on a part this short it never runs at the speed the 0.08 m was set for
  (speed profile sim, run at df848e5: `artifacts/ai/d435i-stall/sim_20261219/park_nose_in/`,
  `result.json` and `samples.csv`, not in git). The reverse
  arcs into A2 are 0.055 to 0.141 m long. Changed: `park_goal_checker`'s tolerance now grows
  with the measured speed (D5 as built), 0.018 m at standstill, 0.080 m at 0.30 m/s. Run once
  with it (tasks 6.5, 6.6, the same folder `sim_20261219b/`): the 10.0 deg reverse part was
  driven 0.069 m back and turned 7.35 deg, `park_nose_in` and `park_parallel` PASS. Open: whether a short blind reverse on the lane (D7)
  is acceptable on the rover before nose in, and a correction after a miss.
- 0.30 m/s as the only parking speed: the rover's rule. The simulator could park slower.
- Empty neighbour bays are free space for the planner. Treating them as closed would need a
  keep-out layer.
- On by default in the simulator session once the finish condition is met?
- A bay pose refined from the painted lines, and a range sensor at the rear: both needed
  before the rover parks, neither designed here.
