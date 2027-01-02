## ADDED Requirements

### Requirement: Global course start is off unless asked for
The top-level bringup SHALL offer the global course start as an option that is off by default. Off, nodes, parameters and the use of RTAB-Map's database SHALL be as without it. On, a missing saved map or alignment SHALL be logged and the position SHALL start as it would without the option. A saved map named for it SHALL NOT be wiped by any start option.

#### Scenario: Default
- **WHEN** the option is not given
- **THEN** the node list and the parameters SHALL be the same as before this change

#### Scenario: No saved map
- **WHEN** the option is on and no saved map exists at the given path
- **THEN** the log SHALL say so and the course start SHALL be the one without the option

#### Scenario: Wipe asked for
- **WHEN** the option is on together with `delete_db_on_start:=true`
- **THEN** the launch SHALL fail before the saved map is touched
