## MODIFIED Requirements

### Requirement: MQTT topic contract
The command system SHALL use the following MQTT topics for inbound commands (host → rover): `rover/cmd/goal` (QoS 2), `rover/cmd/arm` (QoS 2), `rover/cmd/disarm` (QoS 2), `rover/cmd/mode` (QoS 2), `rover/cmd/estop` (QoS 2), `rover/cmd/cancel_goal` (QoS 2), `rover/cmd/record` (QoS 2), `rover/cmd/register_mode` (QoS 2), `rover/cmd/unregister_mode` (QoS 2), `rover/cmd/ekf_origin` (QoS 2), `rover/cmd/network` (QoS 2), `rover/cmd/restart` (QoS 2), `rover/cmd/camera_exposure` (QoS 2), `rover/cmd/drive` (QoS 0). Command acknowledgements SHALL be published by the rover to `rover/cmd/ack` (QoS 1).

#### Scenario: Command delivered exactly once
- **WHEN** the host publishes a `RoverCommand` to `rover/cmd/goal` with QoS 2
- **THEN** the MQTT broker SHALL guarantee exactly-once delivery to the rover subscriber

#### Scenario: ACK delivered at least once
- **WHEN** the rover publishes a `CommandAck` to `rover/cmd/ack` with QoS 1
- **THEN** the MQTT broker SHALL guarantee at-least-once delivery to the host subscriber

### Requirement: Safety gate rules
The host command gateway SHALL enforce per-CommandType preconditions before publishing to MQTT. CMD_ESTOP SHALL bypass all preconditions and always be dispatched immediately.

#### Scenario: NavGoal preconditions
- **WHEN** an operator submits CMD_NAV_GOAL
- **THEN** the safety gate SHALL require that the cached PX4 telemetry is not stale and `px4.armed == true` — rejecting with reason if either fails

#### Scenario: Arm preconditions
- **WHEN** an operator submits CMD_ARM
- **THEN** the safety gate SHALL require cache not stale, `px4.connected == true`, and a readiness verdict of the rover with `ready_to_arm == true` and no blocker listed; when the rover sends no verdict, or one without a state, it SHALL require `px4.armable == true` instead — rejecting with reason if any fail

#### Scenario: E-stop bypass
- **WHEN** an operator submits CMD_ESTOP
- **THEN** the safety gate SHALL dispatch immediately with no precondition checks, even if the telemetry cache is stale
