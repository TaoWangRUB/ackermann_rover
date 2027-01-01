---
title: Failure Modes
status: Draft
owner: architecture_team
agent: Copilot
last_updated: 2026-02-17
doc_type: architecture
ros_distro: jazzy
---
## Odometry and SLAM (RTAB-Map)

| Failure | Symptoms | Mitigation |
| --- | --- | --- |
| Feature-poor environment | RTAB-Map confidence drops, odom drift | Not built: nothing falls back to IMU-only odometry; the operator slows the vehicle and requests re-localization |
| Loop closure divergence | Sudden map jump affecting Nav2 | Freeze new goals, reset RTAB-Map pose using recent GPS fix or operator input |

## Sensor / Simulation Faults

| Failure | Symptoms | Mitigation |
| --- | --- | --- |
| Gazebo sensor plugin stalls | No camera/IMU updates | Not built: no node pauses a mission or restarts a Gazebo plugin |
| Hardware sensor misalignment | TF inconsistencies | Not built: there is no calibration check in the code, and no IMU-only odometry to fall back to |

## DDS Bridge / PX4 Interface

| Failure | Symptoms | Mitigation |
| --- | --- | --- |
| DDS bridge disconnect | `/fmu/out/*` topics stop | Not built: no node commands zero speed on this; the operator re-establishes the link |
| PX4 failsafe triggered | PX4 reports manual takeover/failsafe | Halt mission, hand control to operator, log event |

## Mission Control

| Failure | Symptoms | Mitigation |
| --- | --- | --- |
| Nav2 goal unreachable (map gap) | Planner oscillates | Switch to teleop/manual, refine map |
