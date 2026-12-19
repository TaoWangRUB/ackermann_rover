# rover-identity Specification

## Purpose
Names each rover on a shared MQTT broker so that one Control Center can show and command
several rovers, and so that a command for one rover can never reach another. A rover with no
id keeps the topics it has today.
## Requirements
### Requirement: Rover id grammar
A rover id SHALL consist of 1 to 32 characters from `a-z`, `0-9`, `_` and `-`, and SHALL start with
a letter or digit. The words `health`, `alerts` and `cmd` SHALL NOT be rover ids. Every component that
takes an id (the Control Center configuration, the installer, the bridge) SHALL refuse anything else
with a message that names the offending value.

#### Scenario: Valid ids
- **WHEN** an id is `xavier`, `nano-2` or `sim_1`
- **THEN** it SHALL be accepted

#### Scenario: Invalid ids
- **WHEN** an id is `Xavier`, `a/b`, `a+b`, `#`, `-x`, an empty string or longer than 32 characters
- **THEN** it SHALL be refused

#### Scenario: Reserved word
- **WHEN** an id is `health`, `alerts` or `cmd`
- **THEN** it SHALL be refused, because `rover/health/...`, `rover/alerts` and `rover/cmd/...` are topics of a rover without an id

### Requirement: Rover-scoped topics
On a broker shared by several rovers, a rover with id `X` SHALL be addressed with every topic of the
single-rover contract prefixed by its id: `rover/<suffix>` becomes `rover/X/<suffix>`. The suffixes are
`health/#` (including `health/overall`, `health/px4_hw`, `health/ego`, `health/ego_costmap`,
`health/ego_semantic_map`), `alerts`, `cmd/ack` and every `cmd/<verb>` the rover subscribes to. The QoS
of each topic SHALL be the one it has in the single-rover contract.

#### Scenario: Telemetry of rover X
- **WHEN** rover `x` publishes health
- **THEN** the shared broker SHALL carry it on `rover/x/health/overall` and no rover SHALL publish it on `rover/health/overall`

#### Scenario: Command to rover X
- **WHEN** the Control Center commands rover `x` to arm
- **THEN** it SHALL publish on `rover/x/cmd/arm` with the QoS the single-rover contract gives `rover/cmd/arm`

### Requirement: A rover without an id keeps today's topics
A Control Center without a `rovers` list, and a rover without a rover id, SHALL use exactly the topics,
REST endpoints, WebSocket paths, InfluxDB series and page of the single-rover contract. Nothing about
them SHALL change with this capability.

#### Scenario: Single-rover Control Center
- **WHEN** the Control Center starts without a `rovers` list
- **THEN** it SHALL subscribe to `rover/health/#`, `rover/alerts` and `rover/cmd/ack` only, publish commands on `rover/cmd/<verb>` only, write InfluxDB points without a `rover` tag, and serve the page without a rover bar

#### Scenario: Rover software unchanged
- **WHEN** a rover is given an id
- **THEN** its `rover_monitor` and `px4_hw_monitor` SHALL still publish and subscribe on the single-rover topics of its own broker

### Requirement: The mirror bridge adds the id
The bridge from a rover's own broker to a shared broker SHALL map the prefix: local topics under
`rover/` appear on the shared broker under `rover/<id>/`, in both directions. The lists of topics out
(telemetry, alerts, ACKs) and in (commands) SHALL be those of the single-rover bridge. The bridge's
client id on the shared broker SHALL be derived from the rover id, so that two rovers cannot hold the
same client id by sharing a host.

#### Scenario: Telemetry arrives prefixed
- **WHEN** a rover with id `a` publishes `rover/health/overall`, `rover/alerts` and `rover/cmd/ack` on its own broker
- **THEN** a subscriber on the shared broker SHALL receive them as `rover/a/health/overall`, `rover/a/alerts` and `rover/a/cmd/ack`

#### Scenario: A subscriber of the single-rover topics sees nothing
- **WHEN** a Control Center in single-rover mode subscribes to `rover/health/#` on a broker that a rover with an id mirrors to
- **THEN** it SHALL receive nothing from that rover

#### Scenario: Two rovers, one shared broker
- **WHEN** rovers `a` and `b` mirror to the same shared broker
- **THEN** both bridges SHALL stay connected, and neither SHALL cause the other to be disconnected

#### Scenario: Installer input
- **WHEN** the installer gets `--rover-id` with an invalid id, or `--rover-id` without `--mirror-host`
- **THEN** it SHALL refuse before it changes anything and say why

### Requirement: A command reaches only the rover it names
A command SHALL be delivered to at most one rover: the one whose id is in the topic it was published on.
A rover SHALL receive no command published for another id, for no id, or for an id that no rover
holds.

#### Scenario: Command for A
- **WHEN** a command is published on `rover/a/cmd/arm` while rovers `a` and `b` mirror to the broker
- **THEN** rover `a` SHALL receive it as `rover/cmd/arm` on its own broker and rover `b` SHALL receive nothing

#### Scenario: Command without an id
- **WHEN** a command is published on `rover/cmd/arm` on the shared broker
- **THEN** no rover that mirrors with an id SHALL receive it

#### Scenario: Command for an id that no rover holds
- **WHEN** a command is published on `rover/c/cmd/arm` and no rover has id `c`
- **THEN** no rover SHALL receive it

#### Scenario: A local command does not leave the rover
- **WHEN** something publishes `rover/cmd/arm` on rover `a`'s own broker
- **THEN** it SHALL NOT appear on the shared broker

### Requirement: Rover registry in the Control Center
The Control Center SHALL enter multi-rover mode when `control_center.yaml` has a `rovers` list, and SHALL
treat each entry's `id` (required) and `name` (optional, shown on the page; default: the id) as the rovers
it knows. It SHALL subscribe to the telemetry, alert and ACK topics of the listed ids only, and SHALL
command only listed ids. It SHALL refuse to start, naming the entry, when the list is empty, an id is
invalid or repeated.

#### Scenario: Listed rovers
- **WHEN** `rovers` lists `a` and `b`
- **THEN** the Control Center SHALL subscribe to `rover/a/health/#`, `rover/a/alerts`, `rover/a/cmd/ack` and the same for `b`, and to nothing else under `rover/`

#### Scenario: Unlisted rover
- **WHEN** a rover with id `c` publishes on the shared broker and `c` is not listed
- **THEN** the Control Center SHALL show nothing from it and SHALL refuse every command for `c`

#### Scenario: Bad registry
- **WHEN** `rovers` is `[]`, or lists `a` twice, or lists `Bad Id`
- **THEN** the Control Center SHALL exit at start with a message that names the entry

