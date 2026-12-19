## Context

Why this change exists is in `proposal.md`; what it must do is in `specs/`. Claims below are
marked **[measured]** (a command or result file), **[code]** (read in the code, not run) or
**[hypothesis]**.

Today's single-rover Control Center (CC), as read from the code:

- One MQTT receiver parses fixed topics (`rover/health/overall`, `rover/health/px4_hw`,
  `rover/health/ego*`, `rover/alerts`, `rover/cmd/ack`) and puts events on a bus. **[code]**
  `control_center/cc/mqtt_receiver.py`
- One cache slot per kind (`health`, `cam`, `px4`, `jetson`); the safety gate reads it.
  **[code]** `cc/telemetry_cache.py`, `cc/safety_gate.py`
- The gateway publishes a command to a fixed topic `rover/cmd/<verb>`; the ACK tracker
  matches an ACK by `cmd_id` alone. **[code]** `cc/cmd_gateway.py`, `cc/ack_tracker.py`
- InfluxDB points carry `source` but no rover; the alert cooldown is keyed by alert id
  only. **[code]** `cc/influxdb_writer.py`, `cc/alert_notifier.py`
- The dashboard holds one ego state, costmap, semantic map, hardware mode and PX4 hardware
  dict. **[code]** `cc/dashboard_server.py`
- `rover_monitor` subscribes to 14 fixed `rover/cmd/*` topics and publishes the telemetry
  topics above. **[code]** `src/rover_monitor/src/telemetry_publisher.cpp:408-421`
- Each rover hosts its own CC and broker. Its broker mirrors to the TX1 broker with a bridge
  that carries fixed topic lists, clean sessions and a client id `rover-bridge-<host>`.
  **[code]** `scripts/install_rover_control_center.sh:81-90, 306-326, 420`
- Fixed topics mean that two rovers on one broker share every topic. **[code]**, and
  the consequence for commands (both rovers get one Arm) follows from how MQTT subscriptions work.

## Goals / Non-Goals

**Goals:**
- One page for several rovers, each addressed by an id the operator can see.
- A command for A cannot reach B, by construction, and a test can show it.
- A CC without a `rovers` list and a rover without an id behave as today.
- No change to rover software, protobuf, or the real rover in this change.

**Non-Goals:**
- A "stop all" or any other fan-out command (see Open Questions).
- Proving which physical rover is behind an id (ids are configuration, see Risks).
- Login or roles on the page.
- Rovers that publish to the shared broker directly, without a broker of their own.
- A fleet map, a combined history view or comparison between rovers.

## Decisions

### D1. Topic contract: `rover/<id>/<suffix>`

The id goes right after `rover/`. Every legacy suffix keeps its meaning and its QoS. Grammar:
`^[a-z0-9][a-z0-9_-]{0,31}$`, and `health`, `alerts`, `cmd` are reserved, so that
`rover/health/overall` can never be read as "rover `health`, topic `overall`".

- The grammar excludes `/`, `+`, `#`, `$` and upper case, which MQTT wildcards and the
  bridge's client id would trip over. The length 32 is a limit that has to exist; it is
  generous for names like `xavier` and has no further derivation.
- *Alternative:* `fleet/<id>/rover/...`, a separate tree. Rejected: the legacy
  subscribers of `rover/#` stay unaffected either way, but the new tree would make every
  suffix a second name for the same thing, and a `rover/` prefix keeps today's grep-ability.
- *Alternative:* the id in the payload only (no topic change). Rejected: the broker then
  delivers a command to every rover, and each would have to decide to ignore it. That is
  the failure to remove, not to manage.

### D2. The bridge adds the id; the rover software stays as it is

The mirror bridge maps `rover/` (local) to `rover/<id>/` (shared) with Mosquitto's bridge
topic prefixes, e.g. `topic cmd/arm in 2 rover/ rover/a/`. The installer gets
`--rover-id=ID` (requires `--mirror-host`), and `BRIDGE_CLIENTID` becomes
`rover-bridge-<id>`.

**[measured]** Spike 2026-12-18 on `eclipse-mosquitto:2` (mosquitto 2.1.2), one shared
broker and two rover brokers on a private Docker network, no published ports; files in
`artifacts/ai/add-multi-rover-control-center/bridge_spike/`:

| Published | Seen |
|---|---|
| `rover/health/overall`, `rover/health/px4_hw`, `rover/alerts`, `rover/cmd/ack` on rover `a` | `rover/a/...` on the shared broker |
| `rover/a/cmd/arm`, `rover/a/cmd/drive` on the shared broker | on `a` only, as `rover/cmd/arm`, `rover/cmd/drive` |
| `rover/b/cmd/estop` | on `b` only |
| `rover/cmd/arm` (no id), `rover/c/cmd/arm` (unknown id) | on no rover |
| `rover/a/cmd/restart` (not in the bridge's list) | on no rover (the list rule is as today) |
| `rover/cmd/arm` published locally on `a` | not on the shared broker |
| subscriber `rover/health/#` on the shared broker | nothing (a single-rover CC sees no prefixed rover) |
| two bridges with the same client id | 12 "session taken over" lines in about 20 s: they kick each other |

The last row is what today's installer would do with two rovers on one host.

- *Alternative:* a `publisher.rover_id` parameter in `rover_monitor` (and the same in
  `px4_hw_monitor.py`). Not chosen for this change: it needs a rebuild and redeploy on
  each rover, the rover's local topics would differ from what `mosquitto_sub` on it shows
  today, and the bridge already covers every rover (each has its own broker). It stays
  the way for a rover that must publish to the shared broker directly.
- *Alternative:* one CC stack per rover on the TX1 (own broker port, own page port). No
  code change, but three containers per rover on a small board and no common page. It
  remains available as the fallback if the prefix mapping fails on a rover's Mosquitto
  version (R2).
- The prefix mapping makes command isolation a property of the bridge's subscription:
  rover `b`'s bridge subscribes to `rover/b/cmd/...` on the shared broker and to nothing else.

### D3. One code path: single-rover mode is multi-rover mode with one anonymous rover

The code gets a small registry (`cc/rovers.py`): a list of rovers, each with an id (or none)
and a name, and one function that puts the rover's prefix on a topic suffix and takes it off
again. Without a `rovers` list the registry holds one rover with no id: its prefix is
`rover/`, there is no `rover` tag and no `rover` parameter. Everything else is written once
for "a rover" instead of twice for "single" and "multi".

- This keeps the compatibility promise honest: the existing Control Center tests (223 pytest
  items, 310 UI `node --test` tests; **[measured]** 2026-12-18 in the worktree, both fully passing) run
  unedited against the one-anonymous-rover case, and that is the regression proof for "behaves as today".
- *Alternative:* a second set of multi-rover classes beside the old ones. Rejected: two
  copies of the safety gate is the thing that would drift.

### D4. The registry comes from configuration; subscriptions are explicit per id

```yaml
rovers:                   # absent = single-rover mode, exactly as today
  - id: arcanine
    name: "Arcanine"      # optional, shown on the page; default: the id
  - id: bulbasaur
```

The CC subscribes to each listed id's topics by name (the legacy subscription list from
`mqtt.subscriptions`, with the id inserted after `rover/`), never to `rover/+/...`. An
unlisted rover is therefore not received, not shown and not commandable. A rover appearing
by itself on the page is convenient but is also a way for a misconfigured bridge to put
a rover in front of the operator that nobody has named.

- Invalid, repeated and reserved ids, and an empty list, stop the start with a message
  (spec `rover-identity`). `rovers: []` does not fall back to single mode: that would be a
  silent change of behaviour for a typo.
- The command topics in `cmd_gateway.topics` stay in their legacy form; the gateway inserts
  the id when it publishes (one place, one function).

### D5. State per rover, events carry the rover

The MQTT receiver strips `rover/<id>/` (the id cannot contain `/`, so it is unambiguous)
and emits the same events as now with a `rover` keyword. The cache keys its slots by
`(rover, kind)`; the dashboard keeps ego, costmap, semantic map, hardware mode and PX4
hardware figures in a dict by rover; the InfluxDB writer adds `rover` as a tag; the alert
notifier keys its cooldown by `(rover, alert_id)` and puts the rover's name in the message.
Staleness is decided per rover.

- The InfluxDB tag is absent in single-rover mode, so the series of today stay the same
  series. Existing points on the TX1 have no tag; after the switch a query for one rover
  reads `rover == "x" or not exists rover` for the history before the switch. That is
  noted in the rollout, not solved in code.

### D6. Commands: one named rover, one topic, one gate, one ACK path

- The REST body carries `rover`. In multi-rover mode a missing, unlisted or non-string
  `rover` (a list included) is rejected at the top of the gateway, before the safety gate,
  and shown as a rejected command like any other local rejection. There is no default and no
  "all".
- The gateway builds the topic from the target's prefix; a command produces one publish.
  A unit test asserts that a test double of the broker client saw exactly one publish for each
  command type, on `rover/<id>/cmd/<verb>`.
- The safety gate takes the rover and reads that rover's slots. E-STOP, disarm, cancel goal and
  record keep their bypass of the telemetry preconditions, for a listed rover.
- The ACK tracker stores the target with each pending command and accepts an ACK only from
  that rover's ACK topic; an ACK from another rover for a pending id is dropped with a log
  line naming both. `cmd_id` is a UUID, so the match by id alone would also work in
  practice **[code]**; the rover check turns a misrouted ACK into a visible fault.
- *Alternative:* a server-side "active rover" the page sets once. Rejected: two tabs, or two
  operators, would then command whichever rover the other clicked last.

### D7. REST and WebSocket: `rover` parameter, `/api/rovers`, `/ws/fleet`

All rover-scoped endpoints named in the spec take `?rover=<id>`. In multi-rover mode a
missing or unlisted id is HTTP 400 with the valid ids; in single-rover mode a `rover` parameter
is HTTP 400, so that a page built for multi-rover mode cannot silently drive the one rover
of a CC that does not know about it. `GET /api/rovers` answers `{multi, rovers: [{id, name}]}`.
`/ws/fleet` sends a small per-rover summary (fresh, armed, readiness state) when it changes.
It sends no maps and no plans: a chip does not need them, and the costmap and semantic map
of every rover to every client would be the dominant traffic. **[hypothesis]** that the
summary rides on the existing health event and needs no new rate; measured in task 8.4.

**The contract between server and page** (both sides are built against this; in single-rover mode
no `rover` key or parameter appears anywhere, so today's messages stay byte-identical):

| What | Shape |
|---|---|
| `GET /api/rovers` | `{"multi": true, "rovers": [{"id": "arcanine", "name": "Arcanine"}]}`; single-rover mode `{"multi": false, "rovers": []}` |
| every other rover-scoped REST call and WebSocket | the same URL as today plus `rover=<id>` in the query string |
| `POST /api/command` | the same body plus `"rover": "<id>"` (a string; anything else is rejected) |
| `/ws/fleet` | a full snapshot `{"rovers": [{"id", "name", "fresh": bool, "armed": bool, "readiness": "<state or empty>"}]}` on connect and whenever any value changes, including a rover turning stale (a timer checks that, since silence produces no event) |
| refusals | REST: HTTP 400 `{"error": "...", "rovers": ["arcanine", ...]}`. WebSocket: the handshake is refused (the ASGI server answers 403), the socket never opens |
| ACK stream and command history | each record carries `"rover": "<id>"` in multi-rover mode and no `rover` key otherwise |
| a rover with no data yet | `/api/status`, `/api/health/history`: the same empty answers as today's before the first message; `/api/ego*`: `{}` |

### D8. The page: bar, remount, binding

- `GET /api/rovers` decides whether the bar exists. With `multi: false` the page is today's.
- The selected rover is `?rover=<id>` in the address. Reading it from the address (not from
  stored state) gives each tab its own rover and survives a reload.
- The page's rover-scoped part is rendered under a React `key` of the rover id. A change of
  rover therefore unmounts everything: sockets close, hooks' state is dropped, and the new
  rover's sockets open. Old data cannot show under the new name, and the code needs no
  "reset" list that someone must remember to extend. **[hypothesis]** that the remount cost
  is acceptable (the ego canvas is rebuilt); checked by the screenshot and a switch in task 8.6.
- The drive loop captures the rover when drive is enabled. Its cleanup on unmount sends the
  last zero drive to that captured rover, so the zero goes to the rover that was being
  driven, not to the one just selected.
- Each chip has an E-STOP for its own rover: with several rovers moving, stopping `b`
  while looking at `a` should not need a switch. It sends one rover's E-STOP, nothing wider. It works with no rover selected (an explicit
  target, so it breaks no 'no implicit target' rule).
- The answer to every disarm and E-STOP (chip, top bar, readiness card) is followed above the
  remounted part, by reading the commanded rover's command history until it is answered or
  the page's 7 s wait (above the CC's 5 s ACK timeout) is over: the remount closes the
  selected rover's ACK socket, so a switch inside the answer window would otherwise lose the
  answer (found in review, 9.1). Confirmed means `ACK_COMPLETED` only: rover_monitor
  acknowledges every command with `ACK_RECEIVED` on arrival, then answers these two with
  `ACK_COMPLETED` once PX4 reports disarmed or `ACK_FAILED` (`telemetry_publisher.cpp`,
  `start_disarm` / `on_disarm_timer`); an `ACK_RECEIVED` or `ACK_ACCEPTED` says nothing about
  the motor. Single-rover mode keeps its ACK-socket toast.
- A NOT confirmed notice is sticky and is never pushed out by newer notices in multi-rover
  mode (several rovers' E-STOPs make many notices at once); single-rover mode keeps its last
  four.
- `/ws/fleet` drops its data while closed and retries every 5 s at most: the chips then read
  "No fleet link" and claim no state from before.
- The selected rover's name sits in the header of the cards that send commands.

### D9. Rollout, in an order where every half-done state is "no data", not "wrong rover"

1. Ship the code with the TX1 config unchanged: single-rover mode, today's behaviour.
2. For a second rover: (a) the user approves running the installer with
   `--rover-id=<id> --mirror-host=<TX1>` on each rover (for the Xavier: `--rover-id=arcanine`,
   prepared step by step in `runbook-arcanine.md`; it changes a rover computer's bridge,
   which the project notes treat as ask-first for the real rover); (b) the TX1 config gets
   the `rovers:` list; (c) the TX1 image is rebuilt and restarted (the recipe in the project
   notes: exclude `config/`, tag `before-multi-rover`).
   If (b) comes before (a), the page shows the rover as having no data. If (a) comes before
   (b), the single-rover TX1 CC shows nothing from the rover. Neither commands anything.
3. Before the first drive with several ids: an identification check without actuation,
   stopping one rover's `rover-monitor` unit and seeing which chip goes stale (R1).

Rollback: remove `rovers:` from the TX1 config and restart (back to single-rover mode),
`--uninstall` or the previous `--mirror-host` run on the rover, or retag the previous image.

### D10. Rover names: Pokémon, one letter each, in the order the rovers are commissioned

The user's rule (2026-12-18): rovers are named after Pokémon in alphabetical sequence: the first
rover gets a name with A, the next B, and so on. The id is the lowercase name (it fits D1); the
page shows it capitalised unless `name:` says otherwise. The user gave no list, so this one
is my pick (gen 1-3 names that fit `a-z`, no gender signs or punctuation); it is easy to change
before an id is first used, because the names live only in the Control Center's `rovers:` list and in
the installer's `--rover-id`.

| | | | | | | |
|---|---|---|---|---|---|---|
| A arcanine | B bulbasaur | C charmander | D dratini | E eevee | F fearow | G gengar |
| H haunter | I ivysaur | J jigglypuff | K kadabra | L lapras | M meowth | N ninetales |
| O onix | P pikachu | Q qwilfish | R rattata | S squirtle | T tauros | U umbreon |
| V vulpix | W wartortle | X xatu | Y yanma | Z zubat | | |

| Id | Rover | Status |
|---|---|---|
| `arcanine` | the Xavier rover (the Jetson Xavier NX, host `jetson-xavier-nx`, `ssh jetson`) | first rover; deployment prepared in `runbook-arcanine.md`, not deployed |
| `bulbasaur` | next free: provisionally the Nano's rover | **[hypothesis]** that the Nano is a rover of its own: the note of 2026-12-08 says it "becomes a rover computer" but not whether it replaces the Xavier or is a second rover. Nothing is deployed to it by this change |

- A name belongs to one physical rover for good: InfluxDB history is tagged with it (D5), so
  reusing it for another rover would join two histories. A retired rover keeps its letter.
- The names are for the vehicle in the Control Center. Host names, ssh aliases and tailnet names
  (`jetson-xavier-nx`, `jetson-nano`) stay as they are.

### D11. Proof plan

Only one simulator session runs at a time, and the laptop CC and broker serve the simulator
and the rover alike (CLAUDE.md), so a multi-rover test must not use them.

- **Unit and integration tests** (`control_center/tests`): the registry and the id grammar, the
  prefix function, the receiver's routing, the safety gate per rover, the gateway's single
  publish, the ACK binding, the `rover` parameter rules, the InfluxDB tag and the alert
  cooldown. Plus the existing suite, unchanged, against the anonymous rover.
- **Bridge isolation** at the level of the spike, with the installer's real generated bridge
  block: `scripts/tests/rover_cc/test_bridge_rover_id.sh` (done: 203 checks over three scratch brokers,
  mutation-checked; evidence in `artifacts/ai/add-multi-rover-control-center/installer_tests/`).
- **Fake rovers** (a script that publishes health and ACKs for rover ids on a private
  broker and records what commands it receives), against a multi-rover CC in its own
  Compose project on a private network, with no host port that the laptop broker or a rover
  could reach.
- **One simulator session** as rover `sim`, mirrored through a bridge with
  `--rover-id=sim` into the private shared broker, with the CC and a fake rover `fake`.
  Arm and drive for `sim` through the page moves the simulator, a command for `fake` does not;
  driven in PX4's speed and rate mode, as the project's simulator rule asks, and named so in the report.
- **The page:** screenshot of the bar with two rovers and of the single-rover page.
- **Real rover:** "not tested on the rover" until the user approves task 10.

## Risks / Trade-offs

- **R1. An id is configuration, not identity.** If two rovers are given each other's ids,
  the labels are swapped and a command goes to the physical rover that the page did not
  name. A payload id cannot catch it without a rover software change, since the rover's
  software would have to know its own id. → The identification check in D9 step 3, the id
  shown in the installer's `--status`, and the payload id listed as follow-up.
- **R2. The prefix mapping depends on the Mosquitto version on the rover.** Measured on
  2.1.2 on the laptop **[measured]**; the rover's image was pulled earlier and may be
  older **[hypothesis]**. → `scripts/rover_cc_preflight.sh` reads the version from the running broker
  (read-only) before any installer run there, and the spike is repeated with that image if it
  differs; if it fails, the
  fallback is a CC stack per rover (D2) or the `rover_id` parameter.
- **R3. The page has no login.** Everyone who can reach the TX1 can command every listed
  rover, where today they can command one. → Unchanged trust model, larger reach: stated here
  and in the report; roles are a separate change.
- **R4. A second CC can still command a rover.** A rover's own CC (on the rover) and the
  TX1 CC both reach it, as today. → Unchanged; the rover's own page controls only itself.
- **R5. `App.jsx` is large (2200 lines) and has about ten server calls.** → The hook that
  builds every socket and fetch (`useWebSocket`) takes the rover once; the remount key (D8)
  removes the per-card reset code.
- **R6. A command is lost when a bridge is down** (clean sessions, as today): no queue,
  so no command arrives late. → Unchanged and intended (installer comment); the ACK timeout
  tells the operator.
- **R7. History before the switch has no `rover` tag.** → D5; documented query.
- **R8. `hw_mode` of a mirrored rover is not reported to the TX1.** The rover's units post it to the
  rover's own CC. → The page shows it as unreported (spec); reporting over MQTT is deferred.

## Open Questions

- **Stop-all.** Useful when several rovers move, but it is a deliberate fan-out and the hard
  requirement is that a command reaches one rover. It would be its own spec (explicit "all
  listed rovers" target, a confirmation, an ACK per rover). The chips' E-STOP and each
  rover's RC kill switch cover the need for now. Deferrable: it adds a requirement and
  changes none of the above.
- **Payload id** (`RoverCommand.rover_id` and the same in health) as a second check on the
  rover. Needs a rover software change; deferrable (R1).
- **Discovery of unlisted rovers** as a "new rover seen, not configured" notice. Deferrable;
  the page ignores them today.
