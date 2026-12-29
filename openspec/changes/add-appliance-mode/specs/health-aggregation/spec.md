## MODIFIED Requirements

### Requirement: RoverHealth publishing
The aggregator SHALL publish a `RoverHealth` message on `/monitor/health` at 2 Hz. The message SHALL carry the readiness verdict (capability drive-readiness), evaluated in the same cycle from the same data.

#### Scenario: RoverHealth published
- **WHEN** the 2 Hz timer fires
- **THEN** it SHALL publish a complete `RoverHealth` message with seq counter, all probe data, slam_latency_ms, overall_health, active_alerts, and readiness

#### Scenario: Readiness while a probe is silent
- **WHEN** a probe delivers no data
- **THEN** the message SHALL still carry a readiness verdict with a state

## ADDED Requirements

### Requirement: Inputs of the readiness verdict
The aggregator SHALL take the drive mode status from `/px4_modes/drive_mode_status` and the supervisor's state from the file given by `supervisor_state_file`. A drive mode status older than `drive_mode_stale_s` (default 6 s) or a supervisor state older than `supervisor_stale_s` (default 15 s) SHALL count as not reported.

#### Scenario: Mode node ends
- **WHEN** no drive mode status arrives for more than 6 s
- **THEN** the verdict SHALL be evaluated without it

#### Scenario: No supervisor
- **WHEN** the state file is missing
- **THEN** the verdict SHALL report the supervisor as `off`

### Requirement: Changes of the verdict are logged
The aggregator SHALL write one log line when the state of the verdict changes, or the severity or code of its first item that is not a warning, and none otherwise. Warnings, and other items behind the first, SHALL come and go without a line.

#### Scenario: Battery connected
- **WHEN** the verdict changes from `CHECK` to `READY`
- **THEN** one line SHALL say so
