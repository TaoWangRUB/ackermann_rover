## ADDED Requirements

### Requirement: Per-rover latest-value store
In multi-rover mode the Control Center SHALL keep the latest health, camera, PX4 and Jetson status, the
motion state, costmap and semantic map of the ego view, and the PX4 hardware figures separately for each
listed rover, with a staleness decision of its own for each. Data of one rover SHALL NOT change what is
shown, decided or written for another.

#### Scenario: One rover goes silent
- **GIVEN** rovers `a` and `b` both deliver health
- **WHEN** `a` stops and the staleness threshold passes
- **THEN** `a`'s status SHALL read stale and `b`'s SHALL still read fresh

#### Scenario: Same message kind from two rovers
- **WHEN** `a` and `b` each publish `health/overall` with different battery values
- **THEN** a request for `a` SHALL return `a`'s value and a request for `b` SHALL return `b`'s

### Requirement: Rover-scoped requests name their rover
In multi-rover mode every REST endpoint and WebSocket that concerns one rover (status, health history,
command history, ACK stream, alert stream, health stream, ego, ego costmap, ego semantic map, hardware
mode) SHALL take the rover id in a `rover` query parameter. A request without it, or with an id that is
not listed, SHALL be refused (a REST call with HTTP 400 naming the valid ids, a WebSocket by refusing the connection) and SHALL NOT fall back to any rover. The
Control Center SHALL keep no "current" or "selected" rover: which rover a request concerns SHALL come from
that request alone. `GET /api/rovers` SHALL return the listed rovers (id and name).

#### Scenario: Request without a rover
- **WHEN** a client calls `GET /api/ego` without `rover` in multi-rover mode
- **THEN** it SHALL get HTTP 400 and a list of the valid ids

#### Scenario: Socket without a rover
- **WHEN** a client opens `/ws/health` without `rover`, or with an unlisted one, in multi-rover mode
- **THEN** the server SHALL refuse the connection and the socket SHALL NOT open

#### Scenario: Two operators at once
- **WHEN** one browser tab works with rover `a` and another with rover `b`
- **THEN** each SHALL see and command only its own rover, whatever the other selected last

#### Scenario: Single-rover mode refuses a rover
- **WHEN** the Control Center runs without a `rovers` list and a request carries `rover=a`
- **THEN** it SHALL answer HTTP 400, and a request without `rover` SHALL be served as today

### Requirement: Fleet summary
In multi-rover mode the Control Center SHALL offer `/ws/fleet`, which sends on connect and again whenever
it changes, for each listed rover: id, name, whether telemetry is fresh, armed, and the readiness state.
It SHALL carry no map, plan or camera data.

#### Scenario: Rover arms
- **WHEN** rover `b` reports armed
- **THEN** a fleet client SHALL receive a summary in which `b` is armed and `a` is as before

#### Scenario: Connect
- **WHEN** a client opens `/ws/fleet`
- **THEN** it SHALL receive the current summary of every listed rover at once

### Requirement: Rover bar and acting on one rover
In multi-rover mode the page SHALL show a rover bar with one chip per listed rover (name and its state
from the fleet summary) and an E-STOP on each chip that stops that chip's rover only. The selected rover SHALL be part of the page address (`?rover=<id>`), so that a
reload or a second tab keeps its own selection. The name of the rover the page acts on SHALL be visible
at every control that sends a command (arm, disarm, E-STOP, drive, goals, mode, restart, network, exposure,
EKF origin, recording). Without a selected rover the page SHALL send nothing about a rover and SHALL say
that a rover has to be chosen; the one exception is the E-STOP of a chip, which names its own rover
(a safety control must not wait for a selection). A chip's E-STOP SHALL report whether its rover
confirmed it, as the page does for the selected rover. For every disarm and E-STOP the page sends
(chip, top bar, readiness card), the answer SHALL be reported for the rover it was sent to, also after
a switch of rover: as confirmed only when the rover reports that PX4 is disarmed (`ACK_COMPLETED`;
rover_monitor acknowledges every command with `ACK_RECEIVED` first and then answers these two with
`ACK_COMPLETED` or `ACK_FAILED`), as NOT confirmed
on a refusal, a failure or no answer. A NOT confirmed notice SHALL stay on screen until the operator
dismisses it. While the page receives no fleet summary (its socket is closed), no chip SHALL show a
state from before.

#### Scenario: Selecting a rover
- **WHEN** the operator selects rover `b` in the bar
- **THEN** every rover-scoped request and socket of the page SHALL carry `rover=b`, and the address SHALL read `?rover=b`

#### Scenario: E-STOP from the bar
- **GIVEN** rover `a` is selected
- **WHEN** the operator presses the E-STOP on `b`'s chip
- **THEN** one E-STOP for `b` SHALL be sent, none for `a`, and the selection SHALL stay `a`

#### Scenario: E-STOP from the bar with no rover selected
- **GIVEN** no rover is selected
- **WHEN** the operator presses the E-STOP on `b`'s chip
- **THEN** one E-STOP for `b` SHALL be sent and nothing else, and the page SHALL still say that a rover has to be chosen

#### Scenario: E-STOP from the bar is not confirmed
- **GIVEN** rover `a` is selected and the E-STOP of `b`'s chip got no confirming ACK within the ACK timeout
- **THEN** the page SHALL say that the E-STOP of `b` was NOT confirmed and that its power may have to be cut

#### Scenario: E-STOP answer after a switch
- **GIVEN** rover `a` is selected and the operator presses an E-STOP for `a`
- **WHEN** the operator selects `b` before `a` has answered, and `a` then confirms the disarm
- **THEN** the page SHALL report once that the E-STOP of `a` was confirmed, and send nothing to `b`

#### Scenario: Accepted is not confirmed
- **WHEN** the answer to an E-STOP or a disarm says only that the command was received or accepted
- **THEN** the page SHALL keep waiting, and SHALL report the command as NOT confirmed if no confirmation of the disarm follows within its timeout

#### Scenario: An unconfirmed E-STOP stays on screen
- **GIVEN** the page says that the E-STOP of `a` was NOT confirmed
- **WHEN** further notices appear, for example the E-STOPs of other rovers
- **THEN** the notice about `a` SHALL stay on screen until the operator dismisses it

#### Scenario: Fleet summary lost
- **WHEN** the page's fleet summary socket closes, for example because the Control Center restarts
- **THEN** no chip SHALL show Ready, Armed or Disarmed until the next summary arrives, and each chip's E-STOP SHALL stay usable

#### Scenario: Old data is never shown under the new name
- **WHEN** the operator switches from `a` to `b` and `b` has delivered nothing yet
- **THEN** the page SHALL show `b` as having no data yet, and no value of `a`

#### Scenario: Single-rover page
- **WHEN** the Control Center runs without a `rovers` list
- **THEN** the page SHALL have no rover bar and SHALL look and work as before

### Requirement: Switching rover ends drive
When the operator switches the page from one rover to another while drive is enabled, the page SHALL stop
the drive loop, SHALL send a zero drive to the rover it was driving, and SHALL show drive as disabled for
the new rover until the operator enables it again. Drive messages SHALL name the rover that was selected
when drive was enabled, not the rover selected when the message is sent. Open confirmations (for example
a restart) SHALL be dismissed.

#### Scenario: Switch while driving
- **GIVEN** drive is enabled for rover `a` and the loop is sending
- **WHEN** the operator selects rover `b`
- **THEN** no further drive message SHALL name `a` after a final zero drive, none SHALL name `b`, and drive SHALL be disabled until enabled again

### Requirement: History and alerts per rover
In multi-rover mode every InfluxDB point the Control Center writes (telemetry, camera telemetry, alerts,
command ACKs, PX4 hardware figures) SHALL carry a `rover` tag with the rover id. Alert de-duplication
SHALL be per rover and alert id, and every notification SHALL name the rover (by its name). Without a
`rovers` list the points SHALL carry no `rover` tag.

#### Scenario: The same alert on two rovers
- **WHEN** `a` and `b` both raise `CAM_DISCONNECTED` within the cooldown
- **THEN** both SHALL be notified, each naming its rover

#### Scenario: Same alert twice on one rover
- **WHEN** `a` raises `CAM_DISCONNECTED` twice within the cooldown
- **THEN** only the first SHALL be notified

#### Scenario: Points tagged
- **WHEN** `a` delivers health in multi-rover mode
- **THEN** the point written to `rover_telemetry` SHALL have the tag `rover=a`

### Requirement: Hardware mode per rover
In multi-rover mode `GET` and `POST /api/hw_mode` SHALL take the `rover` parameter and keep the reported
hardware mode of each rover apart. A rover that reports none SHALL show as unreported, not as the mode of
another rover.

#### Scenario: Report for one rover
- **WHEN** `POST /api/hw_mode?rover=a` reports `px4: mock`
- **THEN** `GET /api/hw_mode?rover=a` SHALL return it and `GET /api/hw_mode?rover=b` SHALL NOT
