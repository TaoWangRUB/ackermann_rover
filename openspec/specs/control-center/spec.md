# control-center Specification

## Purpose
The operator station: it receives the telemetry of the rovers, stores it, raises alerts, shows a
web dashboard and sends commands through the safety gate.
## Requirements
### Requirement: Async MQTT subscription
The mqtt_receiver SHALL maintain a single `paho.mqtt.client` connection to the Mosquitto broker, subscribing to all `rover/#` topics. It SHALL deserialize Protobuf payloads and emit typed events onto the internal asyncio event bus via `loop.call_soon_threadsafe`.

#### Scenario: Telemetry received
- **WHEN** a message arrives on `rover/health/overall` (QoS 0)
- **THEN** it SHALL deserialize the payload as `RoverHealth` Protobuf and emit `evt.health` on the event bus

#### Scenario: Alert received
- **WHEN** a message arrives on `rover/alerts` (QoS 1)
- **THEN** it SHALL deserialize the payload as `RoverHealth` Protobuf and emit `evt.alert` on the event bus

#### Scenario: CommandAck received
- **WHEN** a message arrives on `rover/cmd/ack` (QoS 1)
- **THEN** it SHALL deserialize the payload as `CommandAck` Protobuf and emit `evt.cmd_ack` on the event bus

### Requirement: MQTT reconnection
The mqtt_receiver SHALL reconnect automatically with exponential backoff (min 1 s, max 30 s) and re-subscribe to all topics on reconnect via the `on_connect` callback.

#### Scenario: Broker connection lost
- **WHEN** the MQTT connection drops
- **THEN** it SHALL emit `evt.connection_lost` on the bus and attempt reconnection with backoff

#### Scenario: Broker reconnected
- **WHEN** the connection is re-established
- **THEN** it SHALL re-subscribe to all `rover/#` topics and emit `evt.connection_restored`

---

<!-- CC-2: Telemetry Cache -->

### Requirement: In-memory latest-value store
The telemetry_cache SHALL maintain the latest snapshot of every `rover/health/*` topic in an `asyncio.Lock`-protected dict keyed by subsystem (health, cam, px4, jetson) with an `updated_at` monotonic timestamp.

#### Scenario: Cache updated
- **WHEN** an `evt.health` event is received
- **THEN** it SHALL update the `health` entry and set `updated_at` to the current monotonic time

### Requirement: Staleness detection
The telemetry_cache SHALL report itself as stale if `time.monotonic() - updated_at > stale_threshold_s` (default 5 s). The safety gate SHALL treat a stale cache as an ERROR state and block all commands except CMD_ESTOP.

#### Scenario: Cache stale
- **GIVEN** the last telemetry update was 6 seconds ago and `stale_threshold_s` is 5
- **WHEN** the safety gate reads the cache
- **THEN** it SHALL treat the rover state as ERROR and reject all commands except CMD_ESTOP

---

<!-- CC-3: InfluxDB Writer -->

### Requirement: Async batch writes for telemetry
The influxdb_writer SHALL write telemetry data to the `rover_telemetry` measurement using `WriteApi` in ASYNCHRONOUS mode with configurable batch size (default 50) and flush interval (default 2000 ms). It SHALL drop oldest points if the buffer exceeds 1000 points.

#### Scenario: Telemetry batched
- **WHEN** `evt.health` events arrive at 2 Hz
- **THEN** it SHALL buffer points and flush to InfluxDB every 2 seconds

### Requirement: Sync writes for alerts and commands
The influxdb_writer SHALL write alert events (measurement `rover_alerts`) and command audit records (measurement `rover_commands`) immediately using SYNCHRONOUS mode. These SHALL NOT be batched or dropped.

#### Scenario: Alert persisted immediately
- **WHEN** an `evt.alert` event is received
- **THEN** it SHALL write to InfluxDB synchronously before returning

#### Scenario: Command logged immediately
- **WHEN** a command is dispatched or an ACK is received
- **THEN** it SHALL write to `rover_commands` measurement synchronously with cmd_id, cmd_type, issued_by, ack_status, and round_trip_ms

### Requirement: Connection failure handling
The influxdb_writer SHALL log errors and continue operating if InfluxDB is unavailable. Live dashboard functionality (via WebSocket from cache) SHALL NOT be affected by InfluxDB outage.

#### Scenario: InfluxDB unavailable
- **WHEN** the InfluxDB write fails
- **THEN** it SHALL log the error and continue processing events without crashing

---

<!-- CC-4: Alert Notifier -->

### Requirement: Alert deduplication
The alert_notifier SHALL suppress re-notification for the same `alert_id` within a configurable `default_cooldown_s` (default 60 s) per alert ID, set in the `notifier` section of `control_center.yaml`.

#### Scenario: Repeated alert suppressed
- **GIVEN** `CAM_DISCONNECTED` was notified 30 seconds ago and cooldown is 60 s
- **WHEN** another `evt.alert` contains `CAM_DISCONNECTED`
- **THEN** it SHALL NOT dispatch a notification for that alert

#### Scenario: Cooldown expired
- **GIVEN** `CAM_DISCONNECTED` was notified 65 seconds ago and cooldown is 60 s
- **WHEN** another `evt.alert` contains `CAM_DISCONNECTED`
- **THEN** it SHALL dispatch a notification

### Requirement: Notification channel dispatch
The alert_notifier SHALL support the notification channels `terminal` (log line), `sound` (WAV file), `desktop` (plyer), `slack` (webhook) and `email` (SMTP), configured under `notifier.channels` in `control_center.yaml`. Each channel has `enabled` and `min_severity`, and its own keys beside them or in a `settings` block of the channel (a `settings` block that is present and not empty is the one read): `wav_file` for `sound`; `webhook_url` and `mention` for `slack`; `smtp_host`, `smtp_port`, `from_addr` and `to_addrs` for `email`.

#### Scenario: Terminal notification
- **WHEN** a WARN-severity alert triggers and the terminal channel is enabled with `min_severity: WARN`
- **THEN** it SHALL write the severity and the alert ID to the Control Center's log as a warning

#### Scenario: Sound notification for ERROR
- **WHEN** an ERROR-severity alert triggers and the sound channel is enabled with `min_severity: ERROR`
- **THEN** it SHALL play the file named by `wav_file` with `aplay`

#### Scenario: Slack channel configured
- **WHEN** an alert meets the `min_severity` of the Slack channel, which is `enabled: true` and has a `webhook_url`
- **THEN** it SHALL POST the alert to that webhook

#### Scenario: Channel disabled
- **WHEN** the Slack channel is configured with `enabled: false`
- **THEN** it SHALL NOT send any Slack notifications regardless of severity

### Requirement: FastAPI REST API
The dashboard_server SHALL expose REST endpoints: `POST /api/command` (submit a RoverCommand), `GET /api/command/history` (paginated command log from InfluxDB), `GET /api/health/history` (time-range telemetry query), `GET /api/status` (control_center process health: broker connected, cache age).

#### Scenario: Command submitted via REST
- **WHEN** an operator POSTs to `/api/command` with `{"type": "CMD_ARM", "issued_by": "bob"}`
- **THEN** it SHALL pass the command to the cmd_gateway and return `{"cmd_id": "<uuid>", "status": "ACCEPTED"}` or `{"status": "REJECTED", "reason": "..."}`

#### Scenario: Cache stale blocks commands
- **WHEN** the telemetry cache is stale and a command (other than CMD_ESTOP) is submitted
- **THEN** it SHALL return HTTP 503 with `{"status": "UNAVAILABLE", "reason": "rover_health cache stale"}`

### Requirement: WebSocket live telemetry push
The dashboard_server SHALL push telemetry_cache snapshots to all connected WebSocket clients at 2 Hz on `/ws/health`, alert events on `/ws/alerts`, and command ACK events on `/ws/cmd_ack`.

#### Scenario: Health pushed to UI
- **WHEN** a WebSocket client connects to `/ws/health`
- **THEN** it SHALL receive JSON-serialized RoverHealth snapshots every 500 ms

#### Scenario: Alert pushed to UI
- **WHEN** an alert event arrives on the bus
- **THEN** it SHALL broadcast the alert to all `/ws/alerts` WebSocket clients

### Requirement: React SPA serving
The dashboard_server SHALL serve the React SPA static build from a `dist/` directory via FastAPI's `StaticFiles` mount. The SPA SHALL display panels for: connection status, overall health, battery, camera, PX4, Jetson, SLAM latency, active alerts, command panel (goal/arm/disarm/mode/e-stop), and command log.

#### Scenario: Dashboard loaded
- **WHEN** an operator navigates to `http://localhost:8080`
- **THEN** the FastAPI server SHALL serve the React SPA index.html

---

<!-- CC-6: Command Gateway -->

### Requirement: Safety gate validation
The cmd_gateway SHALL validate every command against the telemetry_cache via a safety gate before publishing to MQTT. The safety gate rules are defined per-CommandType in the command-system spec. CMD_ESTOP SHALL always bypass the safety gate.

#### Scenario: Command passes safety gate
- **GIVEN** the telemetry cache shows `px4.armed=true`, `px4.nav_state=OFFBOARD`, `slam_latency_ms=50`, `overall_health="OK"`
- **WHEN** CMD_NAV_GOAL is submitted
- **THEN** the safety gate SHALL pass and the command SHALL be serialized and published

#### Scenario: Command blocked by safety gate
- **GIVEN** the telemetry cache shows `overall_health="ERROR"`
- **WHEN** CMD_NAV_GOAL is submitted
- **THEN** the safety gate SHALL reject with reason "overall_health is ERROR" and return REJECTED without publishing to MQTT

### Requirement: Command serialization and publishing
The cmd_gateway SHALL assign a UUID v4 `cmd_id`, serialize the command as `RoverCommand` Protobuf, publish to the appropriate `rover/cmd/*` MQTT topic with QoS 2, and log the command to InfluxDB via cmd_logger immediately.

#### Scenario: Command published
- **WHEN** a command passes the safety gate
- **THEN** it SHALL assign a UUID, serialize to Protobuf, publish to MQTT, and write to `rover_commands` in InfluxDB with status "PENDING"

---

<!-- CC-7: ACK Tracker -->

### Requirement: Command-ACK matching
The ack_tracker SHALL maintain a dict of pending commands keyed by `cmd_id` with `asyncio.Future` values. When a `CommandAck` arrives via `evt.cmd_ack`, it SHALL resolve the matching future, update the InfluxDB command log, and broadcast the ACK to `/ws/cmd_ack`.

#### Scenario: ACK received
- **GIVEN** a command with `cmd_id="abc-123"` is pending
- **WHEN** a CommandAck with `cmd_id="abc-123"` and `status=ACK_COMPLETED` arrives
- **THEN** it SHALL resolve the pending future, write the ACK to InfluxDB with round_trip_ms, and broadcast to WebSocket

### Requirement: ACK timeout
The ack_tracker SHALL enforce a configurable `ack_timeout_s` (default 5 s). If no ACK_ACCEPTED or higher is received within the timeout, the command SHALL be marked ACK_FAILED with detail "ACK timeout".

#### Scenario: Command times out
- **GIVEN** a command with `cmd_id="abc-123"` was sent 6 seconds ago
- **WHEN** no ACK has been received and `ack_timeout_s` is 5
- **THEN** it SHALL mark the command as ACK_FAILED, log to InfluxDB, and notify the dashboard via `/ws/cmd_ack`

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
state from before. An open page SHALL follow a change of the Control Center's rover list (single-rover
mode to multi-rover mode and back, a rover added, removed or renamed) without a reload: it SHALL ask
`GET /api/rovers` again while it is open (every 10 s; a browser may slow this in a hidden tab), SHALL change
only on a valid answer that differs, SHALL keep the page it shows when an answer fails, and SHALL send no
command because of the switch other than ending a drive in progress. When the page leaves the rover it
drives, the drive SHALL end as in Requirement: Switching rover ends drive; its last zero drive may be refused,
because a changed list means the Control Center restarted with another configuration, and the rover then
stops by its own command timeout. A rover added to or renamed in the list SHALL NOT end a drive of the
selected rover. A selected rover that is no longer listed SHALL leave the page with no rover chosen.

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

#### Scenario: An open page follows a changed rover list
- **WHEN** the Control Center restarts with another `rovers:` list while a page is open
- **THEN** the page SHALL show the new list within about 10 s without a reload, and the switch SHALL send no command while drive is off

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

### Requirement: Note while the course position is unknown
While the rover holds a course map but has no position on it, the ego view's note SHALL say that the position is not known yet and that the rover needs a start place or an initial pose, or, with `course_start` `auto`, has to be switched on where it was switched off. It SHALL NOT say that the rover finds its position by looking for markers.

#### Scenario: Course held, position unknown
- **WHEN** the ego state carries a course map and no valid pose in its frame
- **THEN** the note SHALL start with `Position on the course not known yet:` and SHALL NOT contain the word `markers`

