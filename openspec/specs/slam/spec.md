# slam Specification

## Purpose
Mapping and localisation with RTAB-Map and the odometry sources that feed it.
## Requirements
### Requirement: Visual SLAM with RTAB-Map
The system SHALL provide 2D occupancy-grid SLAM using RTAB-Map with RGB-D input, odometry from an external odometry source, and loop-closure detection.

#### Scenario: Map generation
- **WHEN** RTAB-Map SLAM is running with an external odometry source selected
- **THEN** `/rtabmap/map` SHALL publish an OccupancyGrid, and the `map → odom` TF transform SHALL be available

#### Scenario: Localization-only mode
- **WHEN** `localization:=true`
- **THEN** RTAB-Map SHALL load a saved database and localize against it without creating new loop closures (`Mem/IncrementalMemory: false`)

### Requirement: Depth-to-laserscan conversion
The system SHALL convert depth images to 2D laser scan (`/scan`) with range 0.1–20.0 m for Nav2 costmap consumption. On the rover `/scan` SHALL be made from the depth camera's own depth image (`<depth_camera>/depth/image_rect_raw`), which carries the depth frame's capture time, not from the depth aligned to colour, which carries the colour frame's time and stalls with the colour stream. `/scan` SHALL be labelled with the level body frame of the camera that took the depth image (origin at the camera, x forward), not with the rover's base frame.

#### Scenario: Scan output
- **WHEN** depth images are available
- **THEN** `/scan` (sensor_msgs/LaserScan) SHALL publish at the depth camera frame rate

#### Scenario: Scan frame
- **WHEN** `robot_bringup` runs with `scan_frame:=auto` (the default)
- **THEN** `/scan` SHALL carry the frame `<depth_camera>_depth_frame`, in simulation and on the rover
- **AND** on the rover with `scan_depth:=aligned` (only for replaying recordings that lack the camera's own depth) it SHALL carry `<depth_camera>_color_frame`
- **AND** an obstacle the camera sees SHALL be marked in the costmaps where it stands, not shifted by the camera's offset from `ackermann/base_link`

### Requirement: Localization stability
The system SHALL maintain pose drift below 0.1 m and yaw drift below 3 degrees over 10 seconds when the robot is stationary.

#### Scenario: Stationary drift check
- **WHEN** the robot is stationary for 10 seconds
- **THEN** position drift SHALL be < 0.1 m and yaw drift SHALL be < 3 degrees

### Requirement: External VIO odometry source selection
The SLAM stack SHALL support VINS-Fusion as an external odometry source in addition to T265 built-in odometry.

#### Scenario: VINS selected as odometry source
- **WHEN** `use_vins_odom:=true`
- **THEN** the SLAM stack SHALL use `/vins_odom` as the odometry input consumed by RTAB-Map

#### Scenario: T265 built-in odometry selected
- **WHEN** `use_vins_odom:=false` and `use_t265_odom:=true`
- **THEN** the SLAM stack SHALL use the relayed T265 odometry topic as the odometry input consumed by RTAB-Map

### Requirement: Marker detection settings slot
The RTAB-Map launch SHALL take `marker_params_file`, a parameter file merged after the Jetson profile and before `extra_rtabmap_params_file`. Its default SHALL be the empty stub, which changes no parameter.

#### Scenario: Course marker settings
- **WHEN** `marker_params_file` names the settings generated from a course
- **THEN** RTAB-Map SHALL detect the course's markers and register them as landmarks in its graph (position only), and a setting in `extra_rtabmap_params_file` SHALL still override them

