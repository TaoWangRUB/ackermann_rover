## MODIFIED Requirements

### Requirement: Master configuration (control_center.yaml)
The control_center SHALL be configured via `control_center.yaml` with sections for: `mqtt` (broker_host, broker_port, client_id, reconnect_min_s, reconnect_max_s, subscriptions), `telemetry_cache` (stale_threshold_s), `dashboard` (host or hosts, port, ws_health_rate_hz), `influxdb` (url, token, org, bucket, batch_size, flush_interval_ms, max_retries), `ekf_origin` (latitude_deg, longitude_deg, altitude_m), `cmd_gateway` (ack_timeout_s, publish_qos, topics), `notifier` (default_cooldown_s, channels), and optionally `rovers` (a list with id and name, for several rovers). `dashboard.hosts`, a list of addresses, SHALL replace `dashboard.host` when it is set.

#### Scenario: Config loaded at startup
- **WHEN** the control_center starts
- **THEN** it SHALL read all settings from `control_center.yaml` and apply them to each component

#### Scenario: Several addresses
- **WHEN** `dashboard.hosts` lists three addresses
- **THEN** the page SHALL listen on these three and on no other

#### Scenario: Invalid hosts
- **WHEN** `dashboard.hosts` is an empty list, is neither a list nor one address as text, or holds an entry that is blank or not text
- **THEN** the control_center SHALL not start the page, and SHALL say why

### Requirement: React SPA build
The dashboard UI SHALL be built from the `ui/src/` React source (JavaScript, `.jsx` and `.js`) via `npm run build`, producing static assets in `ui/dist/`. The Docker image SHALL use a multi-stage build to avoid shipping Node.js in the production image. A second image file, `Dockerfile.prebuilt`, SHALL build the same image without Node from the `ui/dist/` in the repository, for computers too small to build the UI.

#### Scenario: Docker image built
- **WHEN** `docker compose build control_center` runs
- **THEN** the first stage SHALL build the React SPA and the second stage SHALL copy `dist/` into the Python runtime image

#### Scenario: Prebuilt image
- **WHEN** an image is built from `Dockerfile.prebuilt`
- **THEN** it SHALL serve the UI from the repository's `ui/dist/`, and no Node.js SHALL be needed

#### Scenario: Incomplete UI build
- **WHEN** `ui/dist/index.html` is missing or names a script or stylesheet that is not there
- **THEN** the build of the prebuilt image SHALL fail

## ADDED Requirements

### Requirement: Rover units start at boot and never arm
`scripts/install_rover_service.sh` SHALL install one systemd unit per part of the rover, grouped by `rover-stack.target`, and enable them for the boot, the supervisor included. The lidar unit SHALL be enabled only with `ROVER_LIDAR=rplidar`. Settings SHALL be kept in `/etc/default/rover-stack`. No unit SHALL arm the vehicle.

#### Scenario: Power-on
- **WHEN** the rover is switched on
- **THEN** all units SHALL start without a login, and the vehicle SHALL stay disarmed

### Requirement: SLAM and navigation wait for their inputs
The mapping unit SHALL launch only once valid odometry and colour camera data arrive, and the navigation unit only once valid odometry and a map arrive. The wait SHALL have no time limit and SHALL use up no start attempt. Odometry SHALL count as valid after 10 messages in a row with finite values. After the launch, mapping SHALL deliver a map within 150 s and navigation SHALL be active within 240 s; otherwise the start has failed and systemd SHALL try again, at most four starts per hour.

#### Scenario: Dark room at power-on
- **WHEN** the tracking camera delivers no position for an hour and then does
- **THEN** mapping and navigation SHALL start then, without anyone's help

#### Scenario: Launch without a result
- **WHEN** mapping delivers no map within 150 s of its launch
- **THEN** the start SHALL count as failed and be tried again

### Requirement: Tracking camera counts as started when it delivers data
The tracking camera's unit SHALL wait for its own USB device without a time limit, and SHALL count as started when IMU data arrives within 60 s of the launch. A position SHALL NOT be needed. A restart of the tracking camera SHALL also restart the depth camera and mapping, and a restart of mapping SHALL also restart navigation.

#### Scenario: Start in the dark
- **WHEN** the tracking camera sends IMU data and no position
- **THEN** its unit SHALL be started, and the units after it SHALL go on

### Requirement: Invalid odometry is dropped
The odometry relay SHALL drop a message whose position or orientation is not finite, or whose orientation is all zero. It SHALL publish neither odometry nor a transform for it.

#### Scenario: Not a number
- **WHEN** the tracking camera sends a pose with NaN
- **THEN** neither the relayed odometry nor TF SHALL carry it

### Requirement: The map over a restart
`ROVER_RTABMAP_DELETE_DB` SHALL decide which map mapping starts with: `boot` (default) a new map at the first start after power-on and the same map after every later restart; `true` a new map at every start; `false` always the same map. With `boot`, a start that failed on a kept map SHALL be followed by a new map. A map that is replaced SHALL be moved to `.rtabmap/previous/`, not deleted; the newest 10 SHALL be kept, up to 2 GB. After a restart on a kept map, the old part SHALL join the new one once the rover recognises the place.

#### Scenario: Restart of mapping
- **WHEN** mapping is restarted without a power-off
- **THEN** it SHALL go on with the same map file

#### Scenario: Power-on
- **WHEN** the rover was switched off and on
- **THEN** mapping SHALL start a new map, and the old one SHALL be in `.rtabmap/previous/`

### Requirement: Supervisor unit
`rover-supervisor.service` SHALL run the supervisor as root as part of `rover-stack.target`. The program that reads the health stream in the container SHALL run as the stack's user. When the unit stops, also after a kill, no such program and no state file SHALL be left.

#### Scenario: Supervisor killed
- **WHEN** the supervisor's process is killed
- **THEN** its health feed SHALL be stopped and its state file removed

### Requirement: Settings for bench work
`ROVER_BENCH_MODE`, `ROVER_AUTO_DRIVE_MODE` and `ROVER_SUPERVISOR_MODE` in `/etc/default/rover-stack` SHALL switch the bench mode (default off), the automatic drive mode (default on) and the supervisor's mode (default `active`). A bench mode value that is neither true nor false SHALL leave bench mode off.

#### Scenario: Typing error
- **WHEN** `ROVER_BENCH_MODE=yes` is set and the monitor starts
- **THEN** bench mode SHALL be off, and the log SHALL say so

### Requirement: Unit overview
`scripts/rover_units/status.sh` SHALL print one line per unit, and the supervisor's state, whether that state is old, and whether the supervisor is paused.

#### Scenario: Supervisor paused
- **WHEN** the pause file exists
- **THEN** the overview SHALL say that the supervisor is paused
