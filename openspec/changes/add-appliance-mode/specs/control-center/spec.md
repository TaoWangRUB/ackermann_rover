## ADDED Requirements

### Requirement: Arm gate on the rover's verdict
The safety gate SHALL refuse CMD_ARM when the telemetry is stale or the flight controller is not connected. When the rover sends a readiness verdict, the gate SHALL pass CMD_ARM only when `ready_to_arm` is true and no blocker is listed. The refusal SHALL be the rover's own text of the first blocker, one for the operator before one that heals itself, or the names of the parts still starting. Without a verdict the gate SHALL use PX4's own checks (`px4.armable`). CMD_DISARM and CMD_ESTOP SHALL always pass.

#### Scenario: No drive battery
- **WHEN** the operator arms while the verdict holds the blocker `BATTERY`
- **THEN** the command SHALL be rejected with the battery's text and action, and nothing SHALL be published

#### Scenario: Still starting
- **WHEN** the operator arms while the state is `STARTING`
- **THEN** the refusal SHALL say that the rover is still starting and name the parts

#### Scenario: Rover without a verdict
- **WHEN** the rover's software sends no readiness and PX4's checks pass
- **THEN** the command SHALL pass

### Requirement: Drive readiness strip
The page SHALL show the steps Telemetry link, Flight controller, Drive mode, Pre-arm checks and Arm, with a banner of the overall state (starting up, ready to arm, check needed, please wait, armed). Each reason SHALL be shown with its part, what is wrong and what to do. Warnings, and parts still starting that would only warn, SHALL be shown without blocking; a part still starting that would block SHALL keep Arm from being offered. The page SHALL offer Arm only while the arm gate would pass it, and Arm SHALL need a second click. With bench mode on, the strip SHALL say so. When telemetry is stale the page SHALL show the last known armed state as such.

#### Scenario: Dark room
- **WHEN** the verdict holds `TOO_DARK`
- **THEN** the strip SHALL show that a check is needed, with the text about the light, and Arm SHALL NOT be offered

#### Scenario: Warning only
- **WHEN** the verdict is `READY` with a warning about navigation
- **THEN** the strip SHALL show the warning, and Arm SHALL be offered

#### Scenario: Link lost while armed
- **WHEN** telemetry becomes stale while the rover was armed
- **THEN** the page SHALL say that the link is lost and that the rover was last known to be armed

### Requirement: The drive mode step needs no click
The strip SHALL offer a button to activate the drive mode only when the rover does not select it by itself: automatic selection is off or failed, the rover reports no selection state, the rover is in Hold and no remote control is received, or the rover reports its mode as active while the flight controller is in a mode that is not external (not 23 to 30).

#### Scenario: Rover selects its mode
- **WHEN** the rover reports that it is selecting its drive mode
- **THEN** the step SHALL show that, without a button

#### Scenario: Selection failed
- **WHEN** the rover reports that the selection failed
- **THEN** the step SHALL offer the button

### Requirement: Restart card
The page SHALL offer restarts of the cameras (with mapping and navigation), of mapping (with navigation) and of navigation, each with the time it can take, that the rover cannot be armed until it is back, and a confirmation. The buttons SHALL be disabled, with the reason, while the telemetry is stale, the rover is armed, its supervisor does not run, runs dry or is paused, or a restart is running. The safety gate SHALL reject an unknown scope, stale telemetry and an armed rover.

#### Scenario: Restart of mapping
- **WHEN** the operator confirms a restart of mapping on a disarmed rover
- **THEN** a restart command with scope `slam` SHALL be sent

#### Scenario: Armed
- **WHEN** the rover is armed
- **THEN** the buttons SHALL be disabled, and a restart command SHALL be rejected by the gate

### Requirement: Network card
When the rover reports a network state, the page SHALL show whether the rover is on a known Wi-Fi network or on its own, the network's name, the address and the joined devices, and SHALL offer the modes automatic, rover network and home Wi-Fi only. A change SHALL need a confirmation that says what the rover will do. When the change cuts the page's connection, the confirmation SHALL say so, and how to reach the page afterwards. While a switch is not confirmed, the page SHALL count down to the moment it is taken back, and SHALL show when the last request was taken back, failed or was refused. The safety gate SHALL reject an unknown mode, stale telemetry and an armed rover. Without a network state there SHALL be no card.

#### Scenario: Switch to the rover's own network
- **WHEN** the operator chooses the rover network
- **THEN** the page SHALL say, before the change is sent, that the connection is lost, that the operator has to join the rover's own Wi-Fi and open 10.43.0.1:8080, and that the rover goes back by itself if no device joins

#### Scenario: Armed
- **WHEN** a network command is submitted while the rover is armed
- **THEN** the gate SHALL reject it

### Requirement: Exposure and gain on the camera card
When the depth camera reports exposure and gain, the camera card SHALL show both and the brightness, and SHALL let the operator set both as whole numbers within the reported limits. The page SHALL NOT offer auto exposure. The safety gate SHALL reject values that are not whole numbers or outside the limits, stale telemetry, an armed rover, a camera without reported settings, and a camera with auto exposure on.

#### Scenario: Change
- **WHEN** the operator applies exposure 200 and gain 64 on a disarmed rover
- **THEN** one command with both values SHALL be sent, and the card SHALL then show the values the camera reports

#### Scenario: Above the limit
- **WHEN** a command asks for an exposure above the reported limit
- **THEN** the gate SHALL reject it with the limit

### Requirement: Readiness in the history
The influxdb_writer SHALL store the readiness state, `ready_to_arm`, the brightness of the colour image when it was measured, and the active network with its joined devices, when the rover sends them.

#### Scenario: Rover without a verdict
- **WHEN** a health message carries no readiness
- **THEN** the point SHALL be written without the readiness fields

### Requirement: Several listen addresses
With `dashboard.hosts` the page SHALL listen on each listed address and on no other. An address that this computer does not have yet SHALL be opened in advance, so that the page answers there once the address exists. An address that cannot be opened SHALL be logged and left out; only when none can be opened SHALL the page fail to start.

#### Scenario: Address comes up later
- **WHEN** a listed address appears after the start
- **THEN** the page SHALL answer there without a restart

#### Scenario: One address fails
- **WHEN** one of three addresses cannot be opened
- **THEN** the page SHALL answer on the other two
