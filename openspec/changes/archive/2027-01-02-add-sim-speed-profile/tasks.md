# Simulator speed profile: task tracker

On `main`. See
`design.md` for the decisions S1 to S15 and the numbers.

## Implementation, without the simulator

- [x] 1.1 Check the facts (smoother override of `reversible_drive`, wall-time loops in the Nav2
  binaries, wheel bridge mapping, spawned URDF, camera near clip).
- [x] 1.2 `nav2_params_sim_speed.yaml`, `sim_drive_calibration.yaml` (S2, S3, S5).
- [x] 1.3 Launch arguments `speed_params`, `nav2_speed_params`, `drive_calibration`, empty by
  default (S1).
- [x] 1.4 `start_px4_sitl.sh --fast-wheels`; `start_sim_session.sh` profile and `--rover-speed`
  (run since: 2.9 `--rover-speed`, and the sim profile in 2.5 to 2.12).
- [x] 1.5 `ControlPeriodEstimator` in the lane controller, unit tests for wall-time loops at RTF
  0.25 to 1, a sim-time loop, coarse clocks, pauses, resets, overruns (S6).
- [x] 1.6 Closed-loop model at the simulator's limits with today's plant, sweep of the tracking
  values, plant variants, obstacle stop with the camera's reach and near clip (S4, S5;
  provisional).
- [x] 1.7 Calibration tests of the drive mapping with the parameter files.
- [x] 1.8 Launch tests: the rover unchanged, the simulator's files only when given (S8).
- [x] 1.9 Measurement tools (S7).
- [x] 1.10 This change; `openspec validate add-sim-speed-profile --strict`.
- [x] 1.11 Cause of the deviation at speed found in the model: the plan's lateral moves grew with
  the speed (S9, `lateral_length_speed_mps`, simulator 0.30); the remaining sensitivity is the
  pursuit loop at the 0.6 m look-ahead cap (S4); robustness map and plant variants.
- [x] 1.12 Cause of the obstacle touch at short periods found (S10): obstacle stop held
  (`obstacle_restart_distance_m`); stops commanded from 0.30 m/s (`stop_approach_m`, simulator
  0.5 m, margin 0.15 m); every existing model test unchanged.
- [x] 1.13 Check length 2.2 m for the lane change; camera 0.198 m ahead of base_link, near-clip
  beams -inf (S5).
- [x] 1.14 Arc entry speeds checked: the drive lags the profile into the curve (measurements).
- [x] 1.15 Speed command leads by the drive's delay plus the measured control period
  (`speed_hold_periods`, simulator 1.0; `speed_latency_s` 0.10 s measured) (S11).
- [x] 1.16 Feed-forward steering law and steering latency hold tried in the model, not used by
  the simulator file, removed again (S12).
- [x] 1.17 On top of the scenario runner (change add-driving-scenarios): session.env records the
  profile started (`SPEED_PROFILE=sim|rover`); `run_scenario.sh` starts `--rover-speed` for a
  scenario with speed profile `rover`, the default for `sim` and `any`, and a running session
  with the other profile does not fit (nothing run, or `--fresh` restarts it).

## Measurement in the simulator

- [x] 2.1 Throttle steps 0.30 to 2.31 m/s on a straight, true speed from Gazebo: one scale factor
  or a table; speed dead time and lag, up and down (braking response for `speed_latency_s`).
- [x] 2.2 Control period on both clocks during a lane drive; the plugin's estimate against it
  (S14: 100 ms wall = 48-50 ms sim at a real-time factor of 0.5; the plugin's estimate 48/51/100 ms).
- [x] 2.3 Plant latency (speed and steering) at 1 and 2 m/s; the model's plant updated.
- [x] 2.4 Lane camera frame rate and acceptance at 2 m/s; course position confirmed throughout.
  2026-12-28, trees 4d62646 and 2482d89 (records only between them), PX4's speed and rate mode,
  simulator profile, a recording beside one lap and one box stop at 2 m/s (real-time factor
  0.39 and 0.42): the colour camera delivers 30.3 frames per second of simulation time (12.0
  per second of wall time); the lane localizer takes every seventh, 4.3 per second of
  simulation time, and accepted 96 of 97 during the lap and 67 of 68 during the box stop. The
  one rejected frame of each run asked for a correction of 0.152 m against the 0.150 m gate;
  after it the search ran as an acquisition with a valid fit (41 of 127 status messages of the
  lap). The course position was confirmed in every sample of every run at 2 m/s (387 of 387 in
  this lap; 313, 315, 389, 346 in the runs of 2.7 and the two crossing scenarios). Standing: 15
  of 15 accepted. Where on the lap the rejected frame fell was not looked at. Evidence:
  `artifacts/ai/open-tasks-sim/s3/` (`eval_lap.txt`, `eval_box.txt`, the bag; not in git).
- [x] 2.5 Collision monitor state on the lanes and before an obstacle at 2 m/s.
  2026-12-28, the same recording (`/collision_monitor_state`; the monitor reports changes of
  its action only): on the lanes its action was DO_NOTHING but for two approach episodes of
  0.10 and 0.18 s of wall time (about 0.04 and 0.07 s of simulation time, polygon
  FootprintApproach) in the lap at up to 1.98 m/s, lane deviation at most 0.020 m. Before the
  obstacle: an approach of 2.30 s of wall time (0.95 s of simulation time) and a second of
  0.99 s (0.41 s) later in the same run; the rover stood 0.212 m before the box. No STOP and no
  SLOWDOWN in either run. Where on the lap the two short episodes fell was not looked at.
- [x] 2.6 Tracking values from the model with the measured plant; robustness checked. If the
  measured steering response lies outside the window of S4, a change of the pursuit law first.
- [x] 2.7 Laps and junction goals at 2 m/s: deviation, stops, top speeds, tilt, RTAB-Map, both
  cameras, Nav2 active.
  2026-12-28, tree 4d62646, PX4's speed and rate mode, simulator profile, one run each, copies
  of the package's `lane_keep_lap` and `drive_and_stop` with the speed profile changed and no
  limit changed: lap PASS, lane deviation max 0.020 m (95 %: 0.018 m), top speed 1.99 m/s, both
  stops within 0.025 m and 3.3 deg, tilt 0.0 deg, real-time factor 0.49; junction goal (stop
  line, 3 s wait, on to the bays) PASS, max 0.024 m (0.018 m), top 1.98 m/s, stops within 0.011 m,
  moved 0.001 m while waiting, 0.51. Position confirmed in every sample; the stack's position
  within 0.025 m of Gazebo's at base_link. The doctor after the runs: RTAB-Map, PX4, the agent
  and the launches running, no error line, no FAIL (WARN: a build in a worktree beside the runs,
  the 65 W charger); both cameras deliver (`camera_info` of the D435i and of both T265 lenses in
  the bag). Evidence: `artifacts/ai/open-tasks-sim/s2/` runs C and D (not in git).
- [x] 2.8 Obstacle stop from 2 m/s: clearance 0.05 to 0.15 m, the blind part of the stop.
  2026-12-28, one run, same tree, mode and profile (a copy of `stop_for_box` at the simulator
  profile, limits unchanged): PASS, the rover reached 1.88 m/s and stood 0.223 m before the box
  (0.0005 m forward after the stop), real-time factor 0.50. That is outside this task's 0.05 to
  0.15 m: the stop as built keeps more room (the scenario's own limit is 0.27 m, measured plus
  one cell). The blind part of the stop was not measured. Open; the band of this task is older
  than the stop as built (`s2/` run E).
  2027-01-02, closed by decision: the band 0.05 to 0.15 m is superseded by the stop as built,
  0.223 m from the body's front to the box (the run above; the scenario's own limit is 0.27 m).
  Why: the stop is planned `obstacle_stop_margin_m` 0.15 m before the first contact of the
  footprint, which is the body grown by 0.05 m, so it lies outside the band by its parameters.
  There the camera is 0.26 m from the box and sees it (least depth 0.15 m); a box nearer than
  0.11 m to the front is out of its sight, which is the lower part of the old band. Not built: a
  stop 0.05 to 0.15 m before the box. The blind part of a stop was not measured.
- [x] 2.9 `--rover-speed` session unchanged against the earlier runs.
- [x] 2.10 Velocity smoother limit with the speed file fixed (S13): the launch file's dictionary
  carries the profile's `max_velocity`; launch test.
- [x] 2.11 Collision monitor and the steering command (S13): the user decides the way out before
  laps at 2.0 m/s (2.5 measured on the lanes, not before an obstacle; 2.4, 2.7, 2.8 open).
  2026-12-28: settled by two later changes, nothing left to decide. With RoverManual the
  steering adapter keeps the steering command while the monitor scales the speed
  (`fix-collision-monitor-steering`, `monitor_speed_only`); in PX4's speed and rate mode, the
  mode of every 2 m/s run since 2026-12-11, the command carries a true yaw rate, so the monitor
  keeps the curvature and projects correctly without the adapter (`add-sim-speed-rate-drive`
  design D3; `resolve_monitor_speed_only` in `nav2_bringup.launch.py`). Laps at 2.0 m/s: 2.7.
- [x] 2.12 Control loop timing at 2 m/s (S14): planner time, intervals per stage, laps quiet and
  under load, the rover's and the proposed rates in sim time, reaction to a box that appears 1.4
  and 2.0 m ahead (18 runs, no hit). Rates unchanged (lead).
- [x] 2.13 Why more controller cycles per metre track worse in the simulator (S14: cause open).
  Tried in the model (S15, 2026-12-11): the effect does not reproduce with the chain options
  taken from the measurements; a pose prediction from the steering commands in flight does not
  widen the delay window and is not kept; the lane controller computing every 0.1 s of model time
  is not better either. The model lacks what causes it; open.
  2026-12-29, not taken further on this laptop, and why: the effect is 1 to 2 cm between laps
  whose controller period in simulated time differs, and every rate of the chain is paced on
  wall time, so a test needs laps at a real-time factor that holds. On 2026-12-28 and 12-29 the
  factor moved between 0.21 and 0.60 from one run to the next (65 W charger, swap full): the
  variable under test changes by itself. One fact found since that touches it
  (add-crossing-object-stop 4.8, closed-loop model): the velocity smoother's yaw-acceleration
  limit (3.2 rad/s^2) acts on wall time, so a slow session is allowed faster steering changes per
  simulated second. That makes a slow session track better, not worse, so it does not explain
  S14's laps. Open until laps at a held factor are possible.
  2027-01-02, closed by decision: the effect is not seen on the present drive.
  Why: S14's laps of 2026-12-10 had 5.7 to 6.7 cm at about 50 ms of simulated time per cycle and
  3.6 and 4.5 cm at the rover's 100 ms (design S14; its session notes are not in the repository),
  12 to 31 mm apart (computed). Since 2026-12-12 the laps at the two timings are close. With
  `add-sim-speed-rate-drive` D12: 0.022 to 0.026 m in five laps at the simulator's own timing,
  0.023 and 0.024 m at the rover's (`log/scenario_checks/fffb_sim/summary.md`, not in git; these
  laps and the next: `lane_keep_lap` at the simulator's speed profile, PX4's speed and rate
  mode). With
  D13's `RO_YAW_RATE_P` 0.02: 0.023 to 0.026 m in five laps at its own timing, 0.020 to 0.023 m
  in four at the rover's (`log/scenario_checks/servo/NOTES.md`, not in git). About 3 mm is left
  (computed), in the same direction and within the scatter of the laps. The factor that holds,
  asked for on 2026-12-29, these runs had in effect: the rover's timing was made with the factor
  capped at 0.20.
  Not built: the cause on the old drive. It stays unknown and can no longer be looked for, since
  that drive, its mode and its yaw-rate loop have been replaced (`add-sim-speed-rate-drive` D8,
  D9, D11). Reopen when a lap's deviation depends on the real-time factor again.
