## ADDED Requirements

### Requirement: The drive mode selects itself only while disarmed in Hold
With automatic selection on, the mode node SHALL ask PX4 for its own external mode only while PX4 is disarmed and in Hold. The rules SHALL be checked on every vehicle status message, in this order, first match wins: the own mode is active (nothing to do); the vehicle is armed, or its arming state is anything but disarmed (nothing is sent); PX4 is in another mode than Hold (the operator's choice, nothing is sent); PX4 is in Hold after start-up is done, and a remote control is connected or its state is unknown (the choice of the remote control's mode switch, nothing is sent); otherwise the node SHALL send the request. Start-up is done once PX4 was in the own mode, or was disarmed in a mode other than Hold. The node SHALL never arm the vehicle.

#### Scenario: Power-on
- **WHEN** PX4 reports disarmed and Hold for the first time after the mode has registered
- **THEN** the node SHALL request its own mode, and PX4 SHALL stay disarmed

#### Scenario: Armed vehicle
- **WHEN** PX4 reports armed in Hold
- **THEN** the node SHALL send no request

#### Scenario: Operator chose another mode
- **WHEN** PX4 is disarmed in Manual
- **THEN** the node SHALL send no request

#### Scenario: Hold chosen with the remote control
- **GIVEN** the own mode was active once since the start
- **WHEN** PX4 goes to Hold while a remote control is connected
- **THEN** the node SHALL send no request

#### Scenario: Hold without a remote control
- **GIVEN** the own mode was active once since the start
- **WHEN** PX4 is disarmed in Hold and reports that no remote control is connected
- **THEN** the node SHALL request its own mode again

### Requirement: Mode requests are limited
The mode node SHALL repeat a request that has no effect every `auto_activate_retry_period_s` (default 2 s). After `auto_activate_max_attempts` (default 10) requests without effect it SHALL report `failed` and go on every `auto_activate_slow_retry_period_s` (default 10 s). When no vehicle status arrives for 2 s it SHALL report `waiting` and start over with the next message, as after power-on. When its own mode id is not one of PX4's external modes (23 to 30) it SHALL report `failed` and send nothing.

#### Scenario: PX4 does not take the mode
- **WHEN** ten requests had no effect
- **THEN** the state SHALL be `failed`, and the next requests SHALL come at the slow period

#### Scenario: Flight controller restarts
- **WHEN** vehicle status stops for more than 2 s and then arrives again with PX4 disarmed in Hold
- **THEN** the node SHALL request its own mode again

### Requirement: One readiness verdict on the rover
The monitor_aggregator SHALL evaluate one readiness verdict in every health cycle. The state SHALL be the first that applies: `ARMED` (PX4 data is fresh and says armed), `CHECK` (a blocker that is not healing), `RECOVERING` (a blocker that is healing), `STARTING` (a part that would block has not come up yet), `READY` (PX4 data is fresh, PX4's own checks pass and the drive mode is active), else `CHECK`. `ready_to_arm` SHALL be true only in `READY`.

#### Scenario: Everything is fine
- **WHEN** there is no blocker and no blocking part still starting, PX4 is disarmed, armable and in the drive mode
- **THEN** the state SHALL be `READY` and `ready_to_arm` SHALL be true

#### Scenario: One thing for the operator, one that heals itself
- **WHEN** the battery is missing and the supervisor is restarting the depth camera
- **THEN** the state SHALL be `CHECK`, not `RECOVERING`

#### Scenario: Armed
- **WHEN** PX4 reports armed
- **THEN** the state SHALL be `ARMED` and `ready_to_arm` SHALL be false

### Requirement: Each reason names the part, the problem and the action
Every item of the verdict SHALL carry a code, a severity (`blocker`, `warning` or `starting`), the part, what is wrong and what the operator can do, in plain words, and whether the rover is fixing it by itself (`healing`). Items SHALL be ordered: blockers for the operator, healing blockers, blocking parts still starting, other parts still starting, warnings.

#### Scenario: No drive battery
- **WHEN** the flight controller runs from USB and measures less than 5 V
- **THEN** the verdict SHALL hold the blocker `BATTERY` that says the drive battery is empty or not connected, with the action to connect a charged battery

### Requirement: Blockers and warnings
The verdict SHALL block arming on: no fresh data from the flight controller (`PX4_LINK`); each reason PX4's checks give (`RC_SIGNAL`, `POSITION`, `ATTITUDE`, `PX4_BATTERY`, `ESC`, `MODE_NOT_RESPONDING`), or `PX4_PREFLIGHT` when they fail for another reason; the drive mode not active (`DRIVE_MODE`); the drive battery missing, below `battery_min_pct` (default 20 %) or of unknown charge (`BATTERY`); a colour image darker than `dark_brightness` (default 8 of 255) while the depth camera is connected (`TOO_DARK`); and a part being restarted (`RECOVERING_<PART>`). It SHALL only warn about the tracking camera, the depth camera, the map, navigation, a hot computer and a full disk. Without fresh flight controller data no other item that depends on that data SHALL be raised.

#### Scenario: Dark room
- **WHEN** the depth camera delivers images with a mean brightness of 3
- **THEN** the verdict SHALL hold the blocker `TOO_DARK`

#### Scenario: Brightness not measured
- **WHEN** the brightness is -1 (not measured)
- **THEN** `TOO_DARK` SHALL NOT be raised

#### Scenario: Navigation not available
- **WHEN** navigation is not available after start-up and everything else is fine
- **THEN** the verdict SHALL hold a warning and `ready_to_arm` SHALL stay true

#### Scenario: Flight controller silent
- **WHEN** no fresh data arrives from the flight controller
- **THEN** `PX4_LINK` SHALL be raised, and none of `BATTERY`, `DRIVE_MODE` and PX4's own reasons

### Requirement: Drive mode reasons
The `DRIVE_MODE` blocker SHALL say why the drive mode is not active, from PX4's mode and the mode node's own status: the flight controller is in Manual, the remote control's switch chose another mode, the operator chose another mode, automatic selection is off or it failed. When the mode node reports its mode's number, only that mode SHALL count as the drive mode; without a report any external mode (23 to 30) SHALL count. While the node is selecting its mode the item SHALL be marked healing; during the start-up time (`startup_grace_s`), until the drive mode was active once, it SHALL be shown as `starting` instead, not marked healing.

#### Scenario: Manual
- **WHEN** PX4 is disarmed in Manual
- **THEN** the reason SHALL say that the flight controller is set to driving with the remote control sticks, and what to do with the mode switch

#### Scenario: Another external mode
- **GIVEN** the mode node reports its mode as number 23
- **WHEN** PX4 is in mode 24
- **THEN** `DRIVE_MODE` SHALL be raised

### Requirement: Parts that are still starting
For `startup_grace_s` (default 360 s) after the monitor started, a problem of a part that has not been good yet and can clear by itself SHALL be shown as `starting`, not as a blocker or warning. Problems that only the operator can solve (missing battery, darkness, Manual) SHALL show as blockers at once.

#### Scenario: Two minutes after power-on
- **WHEN** no map has arrived yet, 120 s after the monitor started
- **THEN** the map SHALL be listed as `starting`

#### Scenario: A part that was good fails
- **GIVEN** the flight controller was connected once
- **WHEN** its data stops during the start-up time
- **THEN** `PX4_LINK` SHALL be a blocker

### Requirement: Bench mode
With `bench_mode` on, the verdict SHALL show `BATTERY` and `TOO_DARK` as warnings and not as blockers, and SHALL carry `bench_mode` true. PX4's own checks SHALL still block.

#### Scenario: On the bench without a battery
- **WHEN** bench mode is on, no drive battery is connected and everything else is fine
- **THEN** the verdict SHALL be `READY` with the battery as a warning

#### Scenario: PX4 refuses
- **WHEN** bench mode is on and PX4 reports a battery fault of its own
- **THEN** `PX4_BATTERY` SHALL block

### Requirement: The verdict shows what the supervisor does
The verdict SHALL take in the supervisor's state while it is at most `supervisor_stale_s` (default 15 s) old. While the supervisor restarts a part, the part's own item SHALL be replaced by one healing blocker `RECOVERING_<PART>` that asks the operator to wait. For a part the supervisor gave up on, the action SHALL be to switch the rover off, wait 10 seconds and switch it on again. When the supervisor is absent, paused or in dry-run, no item SHALL promise a repair by the supervisor.

#### Scenario: Restart in progress
- **WHEN** the supervisor is restarting the tracking camera
- **THEN** the state SHALL be `RECOVERING` if nothing else blocks, and `ready_to_arm` SHALL be false

#### Scenario: Given up
- **WHEN** the supervisor gave up on the flight controller link and the link is down
- **THEN** the action SHALL tell the operator to switch the rover off and on

#### Scenario: Supervisor stopped
- **WHEN** the supervisor's state is older than 15 s
- **THEN** no item SHALL be marked healing because of the supervisor
