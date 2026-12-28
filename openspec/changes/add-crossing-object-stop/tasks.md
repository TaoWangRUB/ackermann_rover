# FollowLane stops for an object coming into its path: task tracker

## 1. Facts
- [x] 1.1 The crossing runs of suite round 6 rebuilt from their samples: band entry, first braking, closest point (design, Facts).
- [x] 1.2 What other stacks do, checked against their documentation (design).
- [x] 1.3 In the simulator: from which distance the scan first shows the walker, and how steady a standing box's nearest hit is while the rover approaches (probe, before the watch is trusted).

## 2. The watch
- [x] 2.1 `run_out_watch.{hpp,cpp}`: hits beside the band, groups, tracks in the costmap's frame, the gap's slope with the cycle's transform, entry against passing time, stop lines with their hold (design D1-D5). No ROS types.
- [x] 2.2 gtests of the watch alone: a walker at 0.15 m/s (line within 0.35 s of its first scan), a standing box from a moving camera on a straight and in a curve (no line), an object going away (no line), a 0.03 m jump of the transform (no line), a walker that stops beside the band (line gone after the hold).

## 3. The plugin
- [x] 3.1 Parameters (`run_out_watch`, `run_out_scan_topic`, `run_out_range_m`, `run_out_width_m`, `run_out_window_s`, `run_out_min_time_s`, `run_out_min_speed_mps`, `run_out_time_margin_s`, `run_out_horizon_s`, `run_out_hold_s`), the scan subscription shared with the view rule, the stop lines in the collision test and the band test, a log line when a line is set and when it goes.
- [x] 3.2 Plugin tests: defaults (off, no subscription), on with lane borrowing off and on.
- [x] 3.3 Closed loop with the camera model: a moving box in `test/obstacles.hpp` and the camera model (marks follow the box); the two crossing scenarios' geometry at 2.0 m/s with the delay chain: no contact, clearance at the stop, drive-on time; laps and the lane-borrow gates unchanged with the watch on.

## 4. The simulator (PX4's speed and rate mode)
- [x] 4.1 `nav2_params_sim_speed.yaml`: the watch on; the launch test that pins the file.
- [x] 4.2 The two crossing scenarios, three runs each; their headers' numbers corrected for the footprint's band.
- [x] 4.3 No false stop: three laps, `pass_box_on_straight`, `pass_box_on_arc`, `both_lanes_blocked_then_clear`, `follow_slow_box`, `box_appears_after_curve`.
- [x] 4.4 Record the round in add-driving-scenarios design.
  - 2026-12-28: "Crossing walker round (2026-12-12)" in `openspec/changes/add-driving-scenarios/design.md`, with the later runs of the two scenarios (2026-12-13, 2026-12-28).
- [x] 4.5 From the review: keep a track's places in time order (scans retried after a TF failure), a test that pins `run_out_hold_s` from below and one for a stale track, a crossing with lane borrowing on, the scan-edge rule's missed cases (lane-side occluder, curve inside).
  - 2026-12-22. Evidence `artifacts/ai/run-out-followups/` (not in git). Ran in a ROS 2 Jazzy environment from RoboStack (gcc 13.4, OpenCV 4.12, Nav2 1.3.11), NOT the repository's container: the package's tests, 277 tests, 0 failures, 42 skipped, all DISABLED (72dbfa3 there: 264 and 38). No session, no scenario, not on the rover.
  - Time order: `addScan` inserts a place by its time. With the plugin's retry modelled in the watch's tests, 2 of 333 TF outages over the walker case set the line one cycle late (1.80 m ahead instead of 1.99 m) on 72dbfa3, none after.
  - `run_out_hold_s` pinned from below at 0.3 / 0.6 / 1.2 s; a stale-track test. Each fails on a watch mutated for it, and nothing else did.
  - A crossing with lane borrowing on, closed loop with the simulator's parameters (`test_run_out.cpp`, 5 tests): no pass starts while a line is set and no sample touches a line. FINDING, kept DISABLED: task 4.7.
  - Scan-edge rule: inside of the r 2.2 m curve tested (line 1.54 m ahead or more at 2.0 m/s). FINDINGS, kept DISABLED: task 4.8.
- [ ] 4.6 The package's tests with this change in the repository's container (AGENTS.md 1 and 2): 0 failures. Here `test_lane_borrow` took 1264 to over 1500 s against its 1500 s limit (cut twice, passed twice, never with a failed case), and `test_plugin` hung once in the teardown of `LaneBorrowIsOffByDefault`; repeated in one process it hangs on 72dbfa3 too (after 3199 passes; with the change after 3261 and 746), in the thread join of `nav2_util::NodeThread` under `Costmap2DROS::on_cleanup`. Neither is from this change; whether either shows in the container is not known.
- [ ] 4.7 FINDING from 4.5, open, nothing changed for it: with lane borrowing on and no oncoming traffic assumed (`borrow_oncoming_speed_mps` 0), the spec's walker from the right, scans without latency: the rover waits at the line, and in the cycle the line is gone it starts a pass to the left, where the walker is going, and touches it (22 of 72 runs without a box ahead, 5 of 16 with one; none with scans 0.1 or 0.2 s late, with borrowing off, with the walker from the left, or with the default sight 0.5 m/s). Test `DISABLED_BorrowingOnGoesRoundTheWalkerOnceTheLineIsGone`; design, Risks. To do: decide the rule (the user's), then a simulator check of `crossing_box_*` with `--no-oncoming-traffic` and lane borrowing on, three runs, PX4's speed and rate mode. The collision monitor is not in the test's model and may stop the rover first: not known.
- [ ] 4.8 FINDINGS from 4.5 on the scan-edge rule and the field of view, open, rule and constants unchanged: a 0.05 m pole nearer the lane delays the line to 0.76-1.38 m ahead at 2.0 m/s (`DISABLED_WalkerBehindAPoleNearerTheLaneGetsALineInTime`); in the r 1.8 m curve at 1.34 m/s the line comes 0.89 m ahead with the rule on or off (`DISABLED_WalkerInsideTheTighterCurveGetsALineInTime`; "too late" rests on the Budget's arithmetic); rays without a return as NaN give no line at all (scratch run, no test); with the default sight two of three seeds of one case leave the road (`DISABLED_BorrowingOnWithTheDefaultSightStaysOnTheRoad`, not diagnosed).
