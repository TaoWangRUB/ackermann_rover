## ADDED Requirements

### Requirement: Nav2 launches for the PX4 drive mode
`nav2_bringup.launch.py` SHALL take a `drive_mode` argument, `manual` (default) or `speed_rate`,
and robot_bringup SHALL pass its own `drive_mode` (default `manual`) to it and to rover_monitor.
With `manual` every node SHALL get the parameters it had before the argument existed. With
`speed_rate` the lane controller FollowLane SHALL send a yaw rate (`angular_output: yaw_rate`) and
the collision monitor SHALL read `cmd_vel_smoothed` and write `cmd_vel` itself, without the
steering adapter. With `speed_rate` and `use_sim_time` true FollowLane SHALL also get
`stop_run_on_s` 0.45 (the run-on of the simulator's motor braking alone), unless a parameter file
sets it; with `use_sim_time` false (a real rover) only the files' value SHALL count, until the
rover's own run-on is measured. Nothing else SHALL change. `monitor_speed_only` SHALL default to
`auto` (the adapter with `manual` only) and SHALL refuse `true` with `speed_rate`.

#### Scenario: The rover's launch
- **WHEN** Nav2 is launched without `drive_mode`
- **THEN** FollowLane SHALL send steering commands and the steering adapter SHALL run, with the
  parameters of every node as before

#### Scenario: The simulator session
- **WHEN** Nav2 is launched with `drive_mode:=speed_rate`
- **THEN** FollowLane SHALL send `v x curvature` as angular.z and the collision monitor, scaling
  speed and yaw rate by the same ratio, SHALL keep the commanded curvature when it slows the rover

#### Scenario: The simulator session at the rover's speed
- **WHEN** Nav2 is launched on lanes with `drive_mode:=speed_rate`, `use_sim_time:=true` and no
  `speed_params`
- **THEN** FollowLane SHALL have `stop_run_on_s` 0.45; with the simulator's speed file it SHALL have
  that file's 0.21

#### Scenario: A real rover in speed and rate mode
- **WHEN** Nav2 is launched on lanes with `drive_mode:=speed_rate`, `use_sim_time:=false` and no
  `speed_params`
- **THEN** the launch SHALL not set `stop_run_on_s`

### Requirement: The simulator session drives in PX4's speed and rate mode
`scripts/start_sim_session.sh` SHALL start px4_bringup with `mode_type:=speed_rate` unless
`--drive-mode manual` is given, SHALL give Nav2 and rover_monitor the same drive mode, SHALL wait
for that mode's node and announcement, SHALL warn when the readiness verdict names another mode,
and SHALL write `DRIVE_MODE` to `session.env`. RoverManual's drive calibration SHALL be given in
manual mode only. Every scenario result SHALL name the session's drive mode; a `session.env`
without `DRIVE_MODE` SHALL count as `manual`.

#### Scenario: Default session
- **WHEN** a simulator session starts without `--drive-mode`
- **THEN** PX4 SHALL run Rover Speed Rate, the readiness verdict SHALL name "Rover Speed Rate",
  and a scenario result SHALL carry `drive_mode: speed_rate`

### Requirement: The lane controller brakes and stops for PX4's speed and rate drive
The lane controller FollowLane SHALL take `max_obstacle_decel_mps2` (the deceleration of the
profiles that stop before an obstacle: the obstacle stop and a borrow's approach, wait and commit
points; 0, the default, means `max_decel_mps2`) and `stop_run_on_s` (the drive's run-on after a
zero speed command, as a time: the zero is commanded `min(v, min_speed_mps) x stop_run_on_s`
earlier, v the measured speed; 0, the default, keeps half a cycle's travel). A rover that is not
being driven (no command since the controller's reset or in the cycle before, or a zero one and now
another path) SHALL not start towards an obstacle stop (or the lane corridor's edge, with lane
borrowing) that is at most half a cycle's travel plus `min_speed_mps x stop_run_on_s` ahead; goal
stops, wait points and the lane edge for the view SHALL keep their rules. Its tracking and
speed-profile values (look-ahead, latencies, speed hold, `stop_run_on_s`, the accelerations and
decelerations, `stop_approach_m`) SHALL take changes at run time. The simulator's speed profile
(`nav2_params_sim_speed.yaml`) SHALL brake for curves, junctions, path ends and obstacles at
3.0 m/s^2, and SHALL set `stop_run_on_s` 0.21 (the run-on with PX4's `RA_STOP_BRAKE` 1, which the
simulator's PX4 start sets); the rover's parameter files SHALL not set either parameter.

#### Scenario: The rover's launch
- **WHEN** Nav2 is launched without `speed_params` and with `drive_mode` `manual`
- **THEN** FollowLane SHALL brake for obstacles at `max_decel_mps2` and stop with half a cycle's
  travel, as before the parameters existed

#### Scenario: A box that stays
- **WHEN** the rover stands before an obstacle with `stop_run_on_s` set, its stop point at most half
  a cycle's travel plus `min_speed_mps x stop_run_on_s` ahead, and Nav2 resets the controller and
  sends the path again
- **THEN** the rover SHALL stay where it stands while the obstacle is there, and a goal stop a little
  more than the goal tolerance ahead SHALL still be driven to

#### Scenario: A lap in the simulator
- **WHEN** the lap `lane_keep_lap` runs at the 2 m/s profile in PX4's speed and rate mode
- **THEN** the rover SHALL brake into the junctions at 3.0 m/s^2 and stand within 0.10 m of each
  place, and an obstacle seen within the checked length from 2 m/s SHALL still be stopped for at
  3.0 m/s^2
