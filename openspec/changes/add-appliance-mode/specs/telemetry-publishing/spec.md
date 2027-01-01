## MODIFIED Requirements

### Requirement: Protobuf serialization
The telemetry_publisher component SHALL serialize `RoverHealth` data using Protocol Buffers binary encoding, not JSON. Protobuf is ~3-10x smaller and ~5x faster to serialize than equivalent JSON structs. The message SHALL include the readiness verdict, the colour image brightness, the remote control state, the colour camera's exposure and gain, and the network state. The readiness verdict, the exposure and gain, and the network state SHALL be left out when they are not known, not sent with default values. The brightness SHALL be -1 when it was not measured in the last 3 s, and the remote control state SHALL be false also when PX4's flags are missing or older than 3 s.

#### Scenario: RoverHealth serialized
- **WHEN** a RoverHealth message is received from the aggregator
- **THEN** it SHALL serialize the data using the `rover_health.proto` schema into Protobuf binary format

#### Scenario: No network service
- **WHEN** the rover has no network state, or one older than 15 s
- **THEN** the message SHALL carry no `network`

#### Scenario: Camera driver does not answer
- **WHEN** the depth camera's driver has not answered for 6 s
- **THEN** the message SHALL carry no exposure and gain

## ADDED Requirements

### Requirement: Vehicle state for the rover's services
The telemetry_publisher SHALL write `updated`, `armed` and `px4_connected` to `/dev/shm/rover_units/vehicle.state` every second, also without a broker. While it tries to reach a broker that has not answered since its start, a write MAY come later, by up to one connection attempt (`connect_timeout_s`, 2 s). After its own start it SHALL wait up to 3 s for the flight controller's first status before it writes. When the flight controller goes silent after it was armed, `armed` SHALL stay 1.

#### Scenario: Link lost while armed
- **WHEN** the flight controller was armed and its data stops
- **THEN** the file SHALL say `armed=1` and `px4_connected=0`

### Requirement: Network command
The telemetry_publisher SHALL take a network command on `rover/cmd/network` with the mode `auto`, `rover` or `home` and hand it to the network service. It SHALL answer ACK_ACCEPTED when the request is handed over; the outcome is in the network state. It SHALL reject an unknown mode, a command while the vehicle is armed or was armed when last heard, and a command without a fresh network state.

#### Scenario: Accepted
- **WHEN** a valid command arrives while the vehicle is disarmed and the network service runs
- **THEN** the request SHALL be handed over, and the answer SHALL be ACK_ACCEPTED

#### Scenario: Armed
- **WHEN** the command arrives while the vehicle is armed
- **THEN** the answer SHALL be ACK_REJECTED with the reason

### Requirement: Restart command
The telemetry_publisher SHALL take a restart command on `rover/cmd/restart` with the scope `tracking_camera`, `slam` or `navigation` and hand it to the supervisor. It SHALL answer ACK_ACCEPTED when the request is handed over. It SHALL reject an unknown scope, a command while the vehicle is armed or was armed when last heard, and a command while the supervisor does not run, is not in `active` mode, is paused, is held or is already restarting a part.

#### Scenario: No supervisor
- **WHEN** the supervisor's state is missing or older than 15 s
- **THEN** the answer SHALL be ACK_REJECTED with the reason

#### Scenario: Restart already running
- **WHEN** the supervisor is restarting a part
- **THEN** the answer SHALL be ACK_REJECTED

### Requirement: Exposure command
The telemetry_publisher SHALL take exposure and gain for the depth camera's colour image on `rover/cmd/camera_exposure`. It SHALL set both in one step, read them back, keep them for the next start of the camera driver, and answer ACK_ACCEPTED with the values the camera has. It SHALL reject the command while the vehicle is armed or was armed when last heard, while an earlier change is pending, while the camera does not report its settings, while auto exposure is on, and when a value is outside the reported limits. It SHALL answer ACK_FAILED when the camera does not answer within 3 s or does not report its values back. Values that differ from the ones asked for SHALL be answered with ACK_ACCEPTED and kept.

#### Scenario: Change in a dim room
- **WHEN** exposure 200 and gain 64 arrive, disarmed and within the limits
- **THEN** the camera SHALL use them, and the answer SHALL name them

#### Scenario: Outside the limits
- **WHEN** the exposure is above the reported limit
- **THEN** the answer SHALL be ACK_REJECTED and the camera SHALL keep its settings

#### Scenario: Camera does not answer
- **WHEN** the camera driver does not answer within 3 s
- **THEN** the answer SHALL be ACK_FAILED
