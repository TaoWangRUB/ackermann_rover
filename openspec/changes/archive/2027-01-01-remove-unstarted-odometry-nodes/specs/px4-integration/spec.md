## MODIFIED Requirements

### Requirement: Vision odometry bridge (ROS 2 → PX4)
The system SHALL bridge the odometry topic given by the `odom_topic` argument of `px4_bringup.launch.py` (ENU/FLU, default `/t265/odom_base`) to `/fmu/in/vehicle_visual_odometry` (NED/FRD) at 10 Hz, performing coordinate frame conversion.

#### Scenario: Coordinate conversion
- **WHEN** an ENU/FLU odometry message is received
- **THEN** position SHALL be converted ENU→NED `[E,N,U]→[N,E,-U]`, quaternion SHALL be converted ENU/FLU→NED/FRD, velocity SHALL be converted body FLU→FRD (negate Y and Z)

#### Scenario: Publish rate limiting
- **WHEN** the VO bridge is running
- **THEN** it SHALL publish at 10 Hz maximum to avoid overloading the Cube Black serial link (921600 baud)

#### Scenario: Odometry timeout detection
- **WHEN** no odometry is received for 5 seconds
- **THEN** the bridge SHALL log a warning indicating odometry source is stale
