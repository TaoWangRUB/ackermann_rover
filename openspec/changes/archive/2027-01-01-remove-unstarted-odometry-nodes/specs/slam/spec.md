## REMOVED Requirements

### Requirement: Visual odometry
**Reason**: The nodes `visual_odom` (`rgbd_odometry`) and `icp_odom` (`icp_odometry`) of
`rtabmap_slam.launch.py` are never added to the launch description (lines 749-750), so nothing
publishes `/vo_odom` or `/icp_odom`. Their definitions are removed.

**Migration**: None. No running behaviour goes away. RTAB-Map reads the odometry of an external
source (cuVSLAM, cuVSLAM RGB-D, VINS-Fusion or T265; lines 283-296).

### Requirement: IMU preprocessing pipeline
**Reason**: The nodes `imu_transform_node` and `imu_filter_node` are never added to the launch
description (lines 747-748), so the chain to `/imu/data` does not run. Their definitions are
removed.

**Migration**: None. No running behaviour goes away.

### Requirement: EKF sensor fusion
**Reason**: The node `ekf_filter_node` (`robot_localization`) is never added to the launch
description (line 751), so nothing fuses odometry with the IMU or publishes `/odometry/filtered`.
Its definition is removed.

**Migration**: Consumers take the odometry of the selected source. In the simulator the default is
`/t265/odom_base` (`robot_bringup.launch.py` 917-933).

## MODIFIED Requirements

### Requirement: Visual SLAM with RTAB-Map
The system SHALL provide 2D occupancy-grid SLAM using RTAB-Map with RGB-D input, odometry from an external odometry source, and loop-closure detection.

#### Scenario: Map generation
- **WHEN** RTAB-Map SLAM is running with an external odometry source selected
- **THEN** `/rtabmap/map` SHALL publish an OccupancyGrid, and the `map → odom` TF transform SHALL be available

#### Scenario: Localization-only mode
- **WHEN** `localization:=true`
- **THEN** RTAB-Map SHALL load a saved database and localize against it without creating new loop closures (`Mem/IncrementalMemory: false`)

### Requirement: External VIO odometry source selection
The SLAM stack SHALL support VINS-Fusion as an external odometry source in addition to T265 built-in odometry.

#### Scenario: VINS selected as odometry source
- **WHEN** `use_vins_odom:=true`
- **THEN** the SLAM stack SHALL use `/vins_odom` as the odometry input consumed by RTAB-Map

#### Scenario: T265 built-in odometry selected
- **WHEN** `use_vins_odom:=false` and `use_t265_odom:=true`
- **THEN** the SLAM stack SHALL use the relayed T265 odometry topic as the odometry input consumed by RTAB-Map
