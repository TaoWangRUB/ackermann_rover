## ADDED Requirements

### Requirement: Supervisor restarts failed and silent parts
A supervisor on the rover SHALL watch the units of `rover-stack.target` and the health stream, and SHALL restart a part whose unit failed or that runs without delivering. A symptom SHALL count only when it is seen without a gap for its whole time:

| Part | Symptom | Time | Limit per hour |
|---|---|---|---|
| any unit | `failed` | 10 s | 3 |
| any unit | `inactive`, nothing queued | 30 s | 3 |
| health monitor | no health message | 30 s | 3 |
| flight controller link | not connected | 30 s | 3 |
| drive mode | no mode announced while PX4 is connected and in no external mode | 60 s | 2 |
| depth camera | no frames | 45 s | 2 |
| tracking camera | no IMU data | 45 s | 2 |
| tracking camera | no odometry, not too dark, odometry was delivered before | 45 s | 2 |
| mapping | no fresh map position while its inputs are good | 90 s | 2 |
| navigation | not available while mapping is good | 180 s | 2 |

#### Scenario: Frozen monitor
- **WHEN** the monitor's unit is active and no health message arrives for 30 s
- **THEN** the supervisor SHALL restart the monitor

#### Scenario: Dark room
- **WHEN** the tracking camera sends IMU data and no odometry, and the readiness verdict says `TOO_DARK`
- **THEN** the supervisor SHALL NOT restart it

#### Scenario: Short dropout
- **WHEN** the depth camera has no frames for 20 s and then delivers again
- **THEN** the supervisor SHALL do nothing

### Requirement: Unknown is not a symptom
The supervisor SHALL NOT act on data that is missing or old. Silence of its own health feed SHALL NOT count as a fault of the monitor; the supervisor SHALL restart the feed after 15 s of silence. A gap of more than 10 s between two decisions SHALL restart the counting of all symptoms.

#### Scenario: Feed stops
- **WHEN** the health feed prints nothing for 15 s
- **THEN** the feed SHALL be restarted, and no rover unit

### Requirement: Never while armed
The supervisor SHALL start, stop or restart nothing while the vehicle is armed, nor while the flight controller is silent and was armed when last heard. Symptoms SHALL NOT be counted in that time. An action already running SHALL hold its next command until the vehicle is disarmed.

#### Scenario: Camera fails while driving
- **WHEN** the depth camera stops while the vehicle is armed
- **THEN** the supervisor SHALL do nothing until the vehicle is disarmed, and SHALL then count from zero

#### Scenario: Link lost while armed
- **WHEN** the flight controller was armed and goes silent
- **THEN** the supervisor SHALL restart nothing until PX4 reports disarmed

### Requirement: One action at a time, with time to settle
The supervisor SHALL carry out one action at a time. After an action it SHALL leave the part, and the parts that depend on it, alone for the part's settle time. Units that are starting, stopping or have a queued job SHALL be left alone. Of several parts with a symptom, the one the others depend on SHALL be treated first.

#### Scenario: Link and drive mode both missing
- **WHEN** the flight controller link and the drive mode both show a symptom
- **THEN** the link SHALL be restarted first, and the drive mode SHALL be left alone during the settle time

### Requirement: Tracking camera restarts as a group
To restart the tracking camera the supervisor SHALL stop the tracking camera, the depth camera, mapping and navigation together, wait 20 s, and start the same four again.

#### Scenario: No IMU data
- **WHEN** the tracking camera has sent no IMU data for 45 s
- **THEN** the four units SHALL be stopped, and started again 20 s later

### Requirement: Giving up
All actions on one part SHALL share one count per hour. When the count reaches the limit of the symptom, the supervisor SHALL give up on the part, report it, and try again only after the part was good for 10 minutes or the rover was switched off and on. The count SHALL survive a restart of the supervisor within the same boot.

#### Scenario: Camera unplugged
- **WHEN** the depth camera still has no frames after two restarts within an hour
- **THEN** the supervisor SHALL list it under `gave_up` and leave it alone

### Requirement: Supervisor state
The supervisor SHALL write its state to `/dev/shm/rover_units/supervisor.state` at least every 2 s: `updated`, `mode`, `state`, `acting_on`, `action`, `gave_up`, `waiting` and `hold`. It SHALL remove the file when it stops. It SHALL log each decision with its reason.

#### Scenario: Supervisor is stopped
- **WHEN** the supervisor's unit stops, also after a kill
- **THEN** the state file SHALL be gone

### Requirement: Modes and pause
`ROVER_SUPERVISOR_MODE` SHALL select `active` (default), `dry-run` (decide and log, run nothing) or `off` (watch nothing). An unknown value, or a supervisor without root rights, SHALL give `dry-run`. While `/dev/shm/rover_units/supervisor.pause` exists, the supervisor SHALL start and stop nothing and count no symptoms.

#### Scenario: Work by hand
- **GIVEN** the pause file exists
- **WHEN** a developer stops a unit
- **THEN** the supervisor SHALL NOT start it again

### Requirement: Limits of the supervisor's reach
The supervisor SHALL act only on units that belong to `rover-stack.target`, and only while the target is active and the unit states can be read. It SHALL never touch the optional lidar unit. Only one instance SHALL run.

#### Scenario: Stack stopped on purpose
- **WHEN** `rover-stack.target` is stopped
- **THEN** the supervisor SHALL start nothing

### Requirement: Restart on request
The supervisor SHALL carry out a restart request from `/dev/shm/rover_units/restart.request` for one of three scopes: `tracking_camera` (both cameras, mapping and navigation), `slam` (mapping and navigation) and `navigation`. It SHALL clear systemd's failure state of the units it starts, so that the start limit does not refuse the operator. A request SHALL use up no automatic try. A part the supervisor gave up on SHALL stay listed as given up until it was good for 10 minutes. A request that is malformed, names another scope, or is more than 60 s old SHALL be dropped. A request SHALL be refused, never queued, while the supervisor is not in `active` mode, is paused, is held (armed included) or is acting on another part.

#### Scenario: Restart of mapping
- **WHEN** a request with scope `slam` arrives while the rover is disarmed and nothing else is being restarted
- **THEN** mapping and navigation SHALL be restarted

#### Scenario: Armed
- **WHEN** a request arrives while the vehicle is armed
- **THEN** nothing SHALL be restarted, also not after disarming

#### Scenario: After giving up
- **GIVEN** the supervisor gave up on mapping
- **WHEN** a request with scope `slam` arrives
- **THEN** mapping SHALL be restarted, and it SHALL leave `gave_up` once it was good for 10 minutes
