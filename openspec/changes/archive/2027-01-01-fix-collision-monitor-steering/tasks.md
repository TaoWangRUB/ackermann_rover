# Collision monitor limits the speed only: task tracker

## 1. Adapter
- [x] 1.1 Pure mappings `monitor_steering.hpp` (`wheelAngle`, `yawRateOf`, `steeringToDrive`), derived from RoverManual's `map_cmd_vel`.
- [x] 1.2 Node and component `MonitorSteeringAdapter` (`monitor_steering_adapter`): one message out per message in, steady-clock timeout, TwistStamped on all four topics.

## 2. Wiring
- [x] 2.1 `nav2_bringup.launch.py`: argument `monitor_speed_only` (default true), adapter in both variants, monitor moved onto `cmd_vel_monitor_in` / `cmd_vel_monitor_out`, geometry from FollowLane's file (and the speed profile), mirror from `reversible_drive`.
- [x] 2.2 `nav2_params.yaml`: section `monitor_steering_adapter` (full lock 1.0, timeout 0.5 s).
- [x] 2.3 Readers of `/cmd_vel_smoothed` and `/cmd_vel` checked (design, "Readers of the topics").

## 3. Tests
- [x] 3.1 Unit tests `test_monitor_steering` (forward, mirrored reverse, zero speed, saturation, stale command, scaled speed keeps the steering, agreement with RoverManual's mapping).
- [x] 3.2 Node test `test_monitor_steering_adapter` on ROS domain 72 (localhost only) with a stand-in monitor that halves both components: half the speed, the full steering, the monitor's header; stale and missing steering; parameter checks.
- [x] 3.3 Launch test `test_monitor_steering_launch`: chain closed from `cmd_vel_nav` through the adapter and the monitor to `cmd_vel` (separate, composed, forward-only, lanes); switched off = the old chain and the monitor's old parameters; FollowLane's geometry.
- [x] 3.4 colcon test green: ackermann_nav2_bringup, frenet_pursuit_controller, robot_bringup, driving_scenarios.

## 4. Simulator and rover (open)
- [x] 4.1 Simulator (2026-12-10): laps at up to 2.0 m/s with the adapter in the chain. The adapter forwards every message both ways (about 0.1 ms each); the lap without other load on the laptop passed with at most 4.8 cm lane deviation (95 %: 4.4 cm). Findings in design.md: the monitor holds each command for the transform at "now" (about 53 ms of simulated time, decision: left as it is), and it slows by 8 to 16 % for 0.1 to 0.2 s at course markers beside curves.
- [x] 4.2 Simulator: `monitor_speed_only:=false` reproduces the old behaviour (steering scaled). Until 2026-12-29 not run (the old behaviour had been measured before the change: design, Measured facts); run then, see below.
  - 2026-12-29, run in the simulator, one run: a session with the new option `scripts/start_sim_session.sh --monitor-speed-only false` (it passes `monitor_speed_only:=false`; without the option the launch line is unchanged), scenario `no_pass_near_goal`, PX4 MANUAL mode on purpose (the chain before the change), simulator profile, real-time factor 0.44 (the doctor before the run 0.30, after it 0.56). The collision monitor's output against its input, paired by the header stamp (408 pairs, 261 with a speed of 0.05 m/s or more): in the 23 samples it slowed, the angular command was scaled exactly like the speed (median out/in 0.750 for both, range 0.583 to 0.917, difference 0.000 sample by sample; limit 0.05), and no message passed the steering adapter's topics. So the old behaviour is back with the switch off. The scenario itself ended FAIL on the stop error along the lane (+0.130 m, limit 0.10) in this manual-mode run with the old chain; that is not what this task asks, and manual mode validates no driving behaviour. Evidence `artifacts/ai/open-tasks-sim/s9/m42_run1/` (`verdicts.txt`, `monitor_eval.txt`; not in git).
- [x] 4.4 Open from 4.1: a faster odometry transform in the simulator (halves the monitor's wait); `time_before_collision` at the simulator's speed. Measured (2026-12-10, add-sim-speed-profile S14): with the transform at 100 Hz the monitor passes every command and the chain's delay falls to 11 ms sim, but the lap got worse (7.9 / 6.8 against 5.3 / 4.8 cm at the same real-time factor); not kept. `time_before_collision` stays 1.2 s (lead): the slow-downs at course markers cost 8 to 16 % of the speed for 0.1 to 0.2 s.
- 4.3 (not done; moved on 2027-01-01 to openspec/rover-validation.md) Rover: one short drive towards an obstacle (stop still works); CPU of the adapter on the Xavier.
