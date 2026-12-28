## ADDED Requirements

### Requirement: Reasons why PX4's own checks fail
The px4_probe SHALL subscribe to `/fmu/out/failsafe_flags` and report `preflight_codes` in `Px4Status`: `RC_SIGNAL`, `POSITION`, `ATTITUDE`, `PX4_BATTERY`, `ESC` and `MODE_NOT_RESPONDING`, in this order. `RC_SIGNAL`, `POSITION`, `ATTITUDE` and `MODE_NOT_RESPONDING` SHALL be reported only when the current mode needs what is missing; `PX4_BATTERY` and `ESC` in every mode. Without fresh failsafe flags and vehicle status the list SHALL be empty.

#### Scenario: Position missing in the drive mode
- **WHEN** PX4 is in a mode that needs a position and the flags say the position is invalid
- **THEN** `preflight_codes` SHALL contain `POSITION`

#### Scenario: Position missing where it is not needed
- **WHEN** PX4 is in a mode that needs no position
- **THEN** `preflight_codes` SHALL NOT contain `POSITION`

#### Scenario: Old flags
- **WHEN** the last failsafe flags are older than 3 s
- **THEN** `preflight_codes` SHALL be empty

### Requirement: Remote control state
The px4_probe SHALL report `rc_connected` true only while failsafe flags not older than 3 s say that the manual control signal is not lost.

#### Scenario: Remote control switched off
- **WHEN** the failsafe flags say the manual control signal is lost
- **THEN** `rc_connected` SHALL be false

#### Scenario: Not known
- **WHEN** no failsafe flags arrive
- **THEN** `rc_connected` SHALL be false

### Requirement: Validity of vehicle and battery data
The px4_probe SHALL report `status_valid` true only while the vehicle status is not older than 3 s, and `battery_valid` true only while the battery status is not older than 5 s, so that a default value is not read as PX4's word.

#### Scenario: Vehicle status stops
- **WHEN** other PX4 topics arrive and the last vehicle status is older than 3 s
- **THEN** `connected` MAY be true and `status_valid` SHALL be false
