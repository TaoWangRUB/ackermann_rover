## Why

The Control Center (CC) serves one rover per instance. The system-monitor design
left multi-rover support out on purpose (`openspec/changes/archive/2026-03-30-system-monitor/design.md`,
non-goals). With a second rover the CC cannot tell the two apart, and the failure is
unsafe, not only untidy:

- The topics carry no rover id: both rovers publish `rover/health/overall`,
  `rover/alerts` and `rover/cmd/ack`, and both subscribe to `rover/cmd/arm`,
  `rover/cmd/drive` and the rest. One Arm click on a broker with two rovers arms
  both. Telemetry of the two is mixed in one cache slot, one alert cooldown and one
  InfluxDB series.
- The mirror bridge that a rover uses to reach the TX1 broker takes its client id
  from the host (`rover-bridge-<host>`). Two rovers mirroring to the same broker get
  the same id and kick each other off (measured: 12 "session taken over" in about
  20 s).

The operator wants one page, `http://100.124.173.51:8080/`, to watch and command
several rovers. The hard requirements are: a command for rover A never reaches rover B,
and a single rover without an id behaves exactly as today.

## What Changes

- **Rover id in the topics.** A rover that shares a broker with others is addressed as
  `rover/<id>/health/...`, `rover/<id>/alerts`, `rover/<id>/cmd/...`. The id has a fixed
  grammar and three reserved words, so it cannot be mistaken for the legacy topics.
  A rover with no id keeps today's topics.
- **The id is added by the mirror bridge, not by the rover software.** The rover's own
  broker and `rover_monitor` stay on the legacy topics; the bridge maps the prefix
  (`rover/` here, `rover/<id>/` on the shared broker). The installer gets
  `--rover-id=ID` and derives the bridge client id from it. Measured in a spike (design D2).
- **CC multi-rover mode,** switched on by a `rovers:` list in `control_center.yaml`.
  Without the list the CC is the single-rover CC of today, endpoint for endpoint.
  - one latest-value store, ego state and hardware mode per rover;
  - every rover-scoped REST and WebSocket request names its rover; there is no
    server-side "current rover";
  - every command names its rover and is published only to that rover's topic;
  - the safety gate reads the target rover's telemetry only;
  - an ACK is accepted only from the rover that was commanded;
  - InfluxDB points get a `rover` tag, alerts are de-duplicated per rover and name it.
- **Page:** a rover bar with one chip per rover (state at a glance), the selected rover
  in the URL, its name in the header of every control card, and a fleet summary
  WebSocket for the chips. Switching rover ends drive on the previous one.
- **Names:** rovers are named after Pokémon in alphabetical order of commissioning, the
  id being the lowercase name: the Xavier rover is `arcanine`, the next one `bulbasaur`
  (design D10 has the whole sequence and the rules).
- **Xavier deployment prepared, not run:** the installer option, its tests, a read-only
  preflight script and a runbook (`runbook-arcanine.md`). The rover and the TX1 are untouched.
- **Not in this change:** a "stop all" command, a rover id in the payload, discovery
  of unlisted rovers, authentication (the page still has no login), any change to
  `rover_monitor`, to the real rover, or to the rover-hosted CC's own single-rover page.

## Capabilities

### New Capabilities
- `rover-identity`: the rover id grammar, the rover-scoped topic contract and its legacy
  equivalent, the bridge prefix mapping and bridge client id, the `rovers:` registry, and
  the rule that a command reaches only the rover it names.

### Modified Capabilities
- `control-center`: per-rover store and staleness, rover-scoped API and sockets, fleet
  summary, rover selector and its switching rules, per-rover history and alerts.
- `command-system`: target rover on every command in multi-rover mode, safety gate and
  E-STOP per rover, ACK bound to the commanded rover.

## Impact

- **Control Center (`control_center/`)**: `cc/mqtt_receiver.py`, `cc/telemetry_cache.py`,
  `cc/safety_gate.py`, `cc/cmd_gateway.py`, `cc/ack_tracker.py`, `cc/dashboard_server.py`,
  `cc/influxdb_writer.py`, `cc/alert_notifier.py`, `cc/ego.py`, `main.py`, a new
  `cc/rovers.py` (registry and topic builder), `config/control_center.yaml`, the UI
  (`ui/src/App.jsx` and the modules it uses, about ten server calls), and tests.
- **Rover deployment**: `scripts/install_rover_control_center.sh` (`--rover-id`, bridge
  prefix, client id). `rover_monitor`, `px4_hw_monitor.py`, the units and the proto files
  stay as they are: no new protobuf field.
- **TX1**: its `config/control_center.yaml` (a TX1-only file, see the redeploy gotcha in
  the project notes) gets the `rovers:` list; the image is rebuilt.
- **Compatibility**: single-rover CC and rover software are byte-compatible with today's.
  A rover that mirrors with `--rover-id` to a CC that is not in multi-rover mode shows
  nothing there (its topics are prefixed); that is a configuration error the installer
  and the CC each name.
- **Not tested on a real rover** until the user approves running the installer on one
  (changing the bridge of a rover computer). The simulator and an isolated broker prove
  the rest.
