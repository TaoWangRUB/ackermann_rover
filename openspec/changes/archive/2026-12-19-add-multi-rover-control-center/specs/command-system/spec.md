## ADDED Requirements

### Requirement: Every command names one rover
In multi-rover mode a command (any type, drive included) SHALL name exactly one listed rover. A command
without a rover, with an unlisted rover, or with a list of rovers SHALL be refused locally, before the
safety gate and before anything is published, and shown as rejected with the reason. There SHALL be no
target meaning "all rovers" and no default target.

#### Scenario: No rover named
- **WHEN** `POST /api/command` carries an arm command without `rover`
- **THEN** nothing SHALL be published and the answer SHALL be a rejection that says a rover must be named

#### Scenario: Unlisted rover
- **WHEN** a command names a rover that is not in the registry
- **THEN** nothing SHALL be published and the command SHALL be rejected

#### Scenario: Several rovers named
- **WHEN** a command names `a` and `b`
- **THEN** nothing SHALL be published

### Requirement: A command is published on its rover's topic only
A command for rover `X` SHALL be published only on `rover/X/cmd/<verb>`, with the QoS of the single-rover
contract, and on no other topic. A configured command topic SHALL keep its single-rover form in the
configuration; the rover id is added when the command is published.

#### Scenario: Arm rover A
- **WHEN** an arm command for `a` passes the safety gate
- **THEN** exactly one message SHALL be published, on `rover/a/cmd/arm`

#### Scenario: Drive
- **WHEN** a drive command for `b` is sent
- **THEN** it SHALL be published on `rover/b/cmd/drive` with QoS 0, and nothing on any topic of `a`

### Requirement: Safety gate per rover
In multi-rover mode the safety gate SHALL decide a command from the telemetry of the rover the command
names, and from no other rover's. The rules per command type are those of the single-rover contract.
E-STOP, disarm, cancel goal and record SHALL still bypass the telemetry preconditions, but only for a
listed rover.

#### Scenario: A is silent, B is healthy
- **GIVEN** `a`'s telemetry is stale and `b`'s is fresh, connected and armable
- **WHEN** an arm command for `a` is submitted
- **THEN** the safety gate SHALL reject it for stale telemetry

#### Scenario: B armed, A not
- **GIVEN** `b` is armed and `a` is not
- **WHEN** a drive command for `a` is submitted
- **THEN** the safety gate SHALL reject it as not armed

#### Scenario: E-STOP with stale telemetry
- **GIVEN** `a`'s telemetry is stale
- **WHEN** E-STOP for `a` is submitted
- **THEN** it SHALL be published on `rover/a/cmd/estop` with no precondition check

### Requirement: An ACK counts only from the rover that was commanded
In multi-rover mode the ACK tracker SHALL remember which rover each pending command named, and SHALL
resolve a command only with an ACK that arrived on that rover's ACK topic. An ACK for a pending command
from another rover SHALL be ignored and logged with both rover ids, and the command SHALL stay pending. The
command history SHALL name the rover of each command.

#### Scenario: ACK from the right rover
- **GIVEN** command `c1` was sent to `a`
- **WHEN** an ACK with `cmd_id=c1` arrives on `rover/a/cmd/ack`
- **THEN** `c1` SHALL be resolved with it

#### Scenario: ACK from the wrong rover
- **GIVEN** command `c1` was sent to `a`
- **WHEN** an ACK with `cmd_id=c1` arrives on `rover/b/cmd/ack`
- **THEN** it SHALL be ignored, a log line SHALL name `a` and `b`, and `c1` SHALL time out as usual if `a` never answers

#### Scenario: History names the rover
- **WHEN** the command history is read for rover `a`
- **THEN** it SHALL list only the commands sent to `a`
