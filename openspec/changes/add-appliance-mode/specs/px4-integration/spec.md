## ADDED Requirements

### Requirement: Automatic selection of the rover mode
Each rover mode node (manual, speed+steering, speed+attitude, speed+rate) SHALL be able to select its own PX4 mode, switched on with the launch argument and parameter `auto_activate` (default false). When several rover modes are launched, only one of them SHALL get it: manual if it is launched, else the first of speed+steering, speed+attitude, speed+rate. The unit `rover-px4-bringup` SHALL pass `ROVER_AUTO_DRIVE_MODE` (default true). When and how often a request is sent is given by the capability drive-readiness.

#### Scenario: Off by default
- **WHEN** `px4_bringup.launch.py` is started without `auto_activate`
- **THEN** the mode node SHALL send no mode request

#### Scenario: Several modes
- **WHEN** `mode_type:=all auto_activate:=true` is launched
- **THEN** only the manual mode SHALL select itself

#### Scenario: Request
- **WHEN** the node asks PX4 for its mode
- **THEN** it SHALL send `VEHICLE_CMD_SET_NAV_STATE` with its own mode number, and no arm command

### Requirement: Drive mode status
The mode node SHALL publish its selection state on `/px4_modes/drive_mode_status` (`std_msgs/String`, reliable and latched) on every change and every 2 s, also when automatic selection is off, as `mode=<name>;nav_state=<number>;state=<state>;detail=<text>`. The state SHALL be one of `off`, `waiting`, `active`, `armed`, `operator`, `rc`, `selecting`, `failed`.

#### Scenario: Late subscriber
- **WHEN** a node subscribes while the status does not change
- **THEN** it SHALL get the last status at once

#### Scenario: Selection off
- **WHEN** `auto_activate` is false
- **THEN** the status SHALL say `state=off`
