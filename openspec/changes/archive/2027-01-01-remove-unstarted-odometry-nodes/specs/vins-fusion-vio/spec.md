## MODIFIED Requirements

### Requirement: Rover-frame odometry adaptation
The system SHALL adapt the selected VINS-Fusion odometry output into the rover's standard odometry contract before exposing it to its consumers.

#### Scenario: Adapted VINS odometry output
- **WHEN** VINS-Fusion odometry is active
- **THEN** the odometry exposed to the rest of the stack as `/vins_odom` SHALL use `frame_id=odom` and `child_frame_id=ackermann/base_link`

### Requirement: Preserved odometry-source comparability
The system SHALL preserve access to existing odometry topics when VINS-Fusion is introduced so VINS can be compared against current sources during validation.

#### Scenario: Debugging alongside existing odometry sources
- **WHEN** VINS-Fusion is selected as the active odometry source
- **THEN** the stack SHALL continue publishing the non-selected odometry topics needed for debugging and comparison, including T265 built-in odometry where its producer is enabled
