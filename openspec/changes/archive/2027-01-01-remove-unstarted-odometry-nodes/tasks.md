# Remove unstarted odometry nodes: task tracker

## 1. Launch file

- [x] 1.1 The six definitions that are never added to the launch description, and what only they read,
  are removed from `src/rtabmap_bringup/launch/rtabmap_slam.launch.py`.
  - 2027-01-01: done, with the arguments `enable_odom_relay` and `relay_*` that only the relay read.
    `imu_raw_topic` stays declared: `robot_bringup.launch.py` and `scripts/start_rosbag_session.sh` set it.

## 2. Specs

- [x] 2.1 The deltas for `slam`, `px4-integration` and `vins-fusion-vio` are written;
  `openspec validate remove-unstarted-odometry-nodes --strict` passes.

## 3. Launch description

- [x] 3.1 Proof that the launch description lists the same nodes with the same parameters before and
  after the removal.
  - 2027-01-01, measured in the dev container: `ros2 launch --print` and a listing of every node with its
    command, parameters and remappings, for `rtabmap_slam.launch.py` and `robot_bringup.launch.py` with no
    argument and with the arguments of the rover's unit `rover-slam`: the same before and after, less the
    removed arguments. Nothing was started.

## 4. Simulator

- [x] 4.1 The simulator session starts and `scripts/sim_doctor.sh` shows no FAIL.
  - 2027-01-01, measured with `scripts/verify_agent_work.sh` on the tree of this change (02be572), PX4's speed and rate mode, nothing driven: the session's 7 stages ready in 95 s (RTAB-Map among its running parts), `sim_doctor.sh` 12 PASS, 1 WARN (laptop on battery), 0 FAIL, real-time factor 0.53.

## 5. Archive

- [x] 5.1 Archived after the removal is reviewed, with the main specs still valid.
  - 2027-01-01: one independent review of the whole pull request (no blocker; its three points on the
    documents corrected); `openspec validate --specs --strict` passes after the archive.
- [x] 5.2 In the same commit, `openspec/specs/vins-fusion-vio/spec.md`, section "Architecture / Data
  Flow", is corrected by hand (a delta cannot reach it):
  - the two lines `→ EKF (odom0, ...)` and `→ /odometry/filtered → RTAB-Map / Nav2 / PX4` become
    `→ RTAB-Map (odometry input); PX4 when the VO bridge's odom_topic is /vins_odom`
  - the priority line becomes `cuVSLAM > cuVSLAM RGB-D > VINS-Fusion > T265 built-in`
  - the bullet for the `robot_localization` EKF is deleted
