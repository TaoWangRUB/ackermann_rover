---
title: Failure Modes
status: Draft
owner: architecture_team
agent: Copilot
last_updated: 2026-02-17
doc_type: architecture
ros_distro: jazzy
---
## Visual-Inertial Odometry (RTAB-Map)

| Failure | Symptoms | Mitigation |
| --- | --- | --- |
| Feature-poor environment | RTAB-Map confidence drops, odom drift | Blend IMU-only integration temporarily; slow vehicle and request re-localization |
| Loop closure divergence | Sudden map jump affecting Nav2 | Freeze new goals, reset RTAB-Map pose using recent GPS fix or operator input |

## Sensor / Simulation Faults

| Failure | Symptoms | Mitigation |
| --- | --- | --- |
| Gazebo sensor plugin stalls | No camera/IMU updates | Watchdog detects stale timestamps, pauses mission, restarts plugin |
| Hardware sensor misalignment | TF inconsistencies | Calibration check step before mission; fall back to IMU-only odom |

## DDS Bridge / PX4 Interface

| Failure | Symptoms | Mitigation |
| --- | --- | --- |
| DDS bridge disconnect | `/px4/status` heartbeat missing | Not built: no node commands zero speed on this (the unused `safety` package, removed 2027-01-01, never ran); the operator re-establishes the link |
| PX4 failsafe triggered | PX4 reports manual takeover/failsafe | Halt mission, hand control to operator, log event |

## Mission Control

| Failure | Symptoms | Mitigation |
| --- | --- | --- |
| Nav2 goal unreachable (map gap) | Planner oscillates | Switch to teleop/manual, refine map |
