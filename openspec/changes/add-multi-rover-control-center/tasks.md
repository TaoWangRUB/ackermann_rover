# Multi-rover Control Center: task tracker

Branch: work branch from `main` (one change, one branch). Contracts: `design.md` (D1-D10),
behaviour: `specs/`. Decision log: `artifacts/ai/add-multi-rover-control-center/decisions.tsv`
(`scripts/log_decision.sh`).

**Finish condition** (all must hold, none may be relaxed to pass):

1. Every scenario in the three delta specs has a named test or a named run, and it passes.
2. The existing tests (baseline 2026-12-18 in the worktree: 223 Python items by `python -m pytest tests` in `control_center/`, 310 UI tests by `node --test` in `control_center/ui`) pass **unedited** (single-rover regression); new tests are added in new files or new test functions only.
3. The command-isolation matrix of task 8.2 passes: no command reaches a rover it did not name.
4. A simulator session as rover `sim` is armed and driven through the multi-rover page; a fake rover `fake` receives nothing.
5. An agent that has not seen the work has reviewed the diff against 1-4.
6. Everything for the real rover is reported as "not tested on the rover" until section 10 is done.

## 1. Rover registry and topic contract

- [x] 1.1 `cc/rovers.py`: id grammar and reserved words (D1), the registry from the `rovers:` list with name default, and refusal at start for an empty list, repeated, invalid or reserved ids, each message naming the entry; tests for every scenario of `rover-identity` "Rover id grammar" and "Rover registry".
- [x] 1.2 The prefix function in the same module: add the id after `rover/`, take it off again, identity for the anonymous rover; tests including `rover/a/health/overall` <-> `rover/health/overall`, and a topic of another id or of no id returning "not mine".
- [x] 1.3 `main.py` builds the registry from `rovers:`; `config/control_center.yaml` gets the commented example from D4 (the key stays absent in the tracked file).

## 2. Backend state per rover

- [x] 2.1 `cc/mqtt_receiver.py`: subscriptions from the registry (the configured legacy list with the id inserted, explicit per id, no `+`), routing through the prefix function, events carry `rover`. Test: a message for an unlisted id is dropped and nothing is emitted.
- [x] 2.2 `cc/telemetry_cache.py`: slots keyed by `(rover, kind)`, staleness per rover; tests "One rover goes silent" and "Same message kind from two rovers".
- [x] 2.3 `cc/dashboard_server.py`, `cc/ego.py`: ego state, costmap, semantic map, hardware mode and PX4 hardware figures per rover.
- [x] 2.4 `cc/influxdb_writer.py`: `rover` tag on every point in multi-rover mode, none otherwise; `cc/alert_notifier.py`: cooldown keyed by `(rover, alert_id)`, notification names the rover. Tests "The same alert on two rovers", "Same alert twice on one rover", "Points tagged".

## 3. Bridge and installer

- [ ] 3.1 Read the Mosquitto version of each rover computer's broker, read-only. Prepared as `scripts/rover_cc_preflight.sh HOST` (reads it from the running broker, changes nothing); **not run on the Xavier yet: it was offline on 2026-12-18 (tailnet "last seen 1 h ago", ssh timed out at the banner), so the result is inconclusive.** The spike ran on 2.1.2: if a rover's version differs, record it as R2 and repeat the spike with that image, on that rover only with the user's yes.
- [x] 3.2 `scripts/install_rover_control_center.sh`: `--rover-id=ID` (grammar and reserved words of D1; refused without `--mirror-host`, with `--uninstall`/`--status`, and before anything is written), the prefix mapping on every `topic` line of the bridge block, `BRIDGE_CLIENTID=rover-bridge-<id>`, `# rover id:` line read by `--status`, install output that says the Control Center there must list the id, `--help` text.
- [x] 3.3 `scripts/tests/rover_cc/test_installers.sh`: the id cases (every topic line maps `rover/` to `rover/<id>/`, the lists equal the installer's, client ids differ per id, 4 valid ids and 14 refusals, a refused id writes nothing, a re-run without the id is back to `golden/mosquitto_mirror.conf`), and the single-rover bridge byte for byte against that golden file. The old fixed count "12 in, 3 out" (stale since restart and camera_exposure were added; it failed before this change) now reads the installer's lists.
- [x] 3.4 `scripts/tests/rover_cc/test_bridge_rover_id.sh`: three scratch brokers on loopback, the installer's generated configuration for ids `arcanine` and `bulbasaur`; 203 checks of telemetry out, commands to own id / other id / no id / unlisted id / local, both bridges connected side by side. Mutation-checked: with the id ignored when writing topic lines it fails (72 checks). Evidence: `artifacts/ai/add-multi-rover-control-center/installer_tests/`.
- [x] 3.5 `scripts/rover_cc_preflight.sh HOST|--local`: read-only check of a rover before the install (installer has `--rover-id`, disarmed, page fresh, unit active, bridge connected, units on the local broker, clean checkout, Mosquitto version). Self-tested with `--local` (NOT READY with the right reasons) and against the offline Xavier (exit 2, inconclusive).

## 4. Commands

- [x] 4.1 `cc/cmd_gateway.py`: the target rover (one listed id; missing, unlisted, non-string or list refused locally before the safety gate), the topic from the target's prefix, one publish per command; tests "No rover named", "Unlisted rover", "Several rovers named", "Arm rover A", "Drive", with a broker double that records every publish, for every command type the safety gate accepts (14 of the 15 in `CMD_TYPE_MAP`; `set_param` has no rule in the gate and is refused today, **[code]**, and a test pins that it stays refused with a named target).
- [x] 4.2 `cc/safety_gate.py`: every check reads the target's slots; E-STOP, disarm, cancel goal and record keep their bypass for a listed rover; tests "A is silent, B is healthy", "B armed, A not", "E-STOP with stale telemetry".
- [x] 4.3 `cc/ack_tracker.py`: the target stored with each pending command, ACK accepted only from that rover, the wrong-rover log line names both ids; command history names the rover; tests "ACK from the right rover", "ACK from the wrong rover", "History names the rover".

## 5. REST and WebSocket

- [x] 5.1 The `rover` parameter on the endpoints and sockets of spec "Rover-scoped requests name their rover": 400 with the valid ids when missing or unlisted (multi-rover mode), 400 when present in single-rover mode; `GET /api/rovers`. Tests "Request without a rover", "Two operators at once", "Single-rover mode refuses a rover".
- [x] 5.2 `/ws/fleet` (id, name, fresh, armed, readiness state per rover; on connect and on change); tests "Rover arms", "Connect".
- [x] 5.3 `GET` and `POST /api/hw_mode` per rover; test "Report for one rover" and a rover that reported nothing.
- [x] 5.4 The existing 223 Python and 310 UI tests run and pass without an edit (baseline taken before 1.1: both fully passing), and again here.

## 6. Page

- [x] 6.1 `useWebSocket` and the ten `fetch` calls in `ui/src/App.jsx` (and the modules it uses) take the rover through one helper that adds `rover=<id>` in multi-rover mode and nothing in single-rover mode; node tests for the helper.
- [x] 6.2 Rover bar: chips from `/ws/fleet`, E-STOP per chip, `?rover=<id>` in the address read on load and set on select, the rover-scoped part under a `key` of the rover id (D8), the rover name in the header of the command cards, nothing sent while no rover is selected.
- [x] 6.3 Drive loop bound to the rover captured when drive is enabled; its cleanup sends the last zero drive to that rover; open confirmations dismissed on switch. The binding rule as a pure function with a node test ("Switch while driving").
- [x] 6.4 `npm run build` and commit the rebuilt `ui/dist` (the TX1 image copies the git-tracked `ui/dist`).

Sections 1, 2, 4 and 5 (server) and 6 (page) measured by the lead on the merged branch feat/multi-rover-cc (2026-12-18): `pytest tests` 529 passed (the 223 existing alone: 223 passed, no existing test file changed; 306 new), `node --test` 379 pass (310 existing + 69 new), `scripts/tests/rover_cc/test_installers.sh` PASSED; ui/dist rebuilt in 317d594. Which test proves which scenario is listed in the final report.

## 7. Fake rovers and the private stack

- [x] 7.1 `scripts/fake_rover_mqtt.py`: a fake rover on its own broker that speaks the topics of a rover without an id (`rover/health/overall`, `rover/cmd/<verb>`, `rover/cmd/ack`), so the id comes only from the installer's real bridge; it publishes `RoverHealth` (connected, armable, readiness, a camera with exposure limits, its own `--battery` and `fake:<name>`), arms on CMD_ARM, answers every command but drive with an ACK (a disarm and an E-STOP as rover_monitor does: `ACK_COMPLETED` once disarmed, never `ACK_ACCEPTED`; `--disarm-answer failed|none` and `--disarm-answer-s` for the other cases), and records every command it receives to a file. A second mode, the witness, records every command topic on the shared broker. Self-test: `scripts/tests/rover_cc/test_fake_rover.sh` (29 checks, passed 2026-12-18).
- [x] 7.2 `scripts/multi_rover_proof_stack.sh up|status|down`: its own Compose project `mrproof` and network with a shared broker, InfluxDB, the Control Center of this checkout (the laptop's image with this code and a built page on top, no pull), and per rover a rover broker with the configuration the installer generates for `--mirror-host=shared:1883 --rover-id=ID` plus a fake rover; a witness; `--single` for today's set-up, `--sim ID` for the simulator's rover broker. The only host ports are two loopback ones (page 18080, and 18830 with `--sim`); neither is 1883, 8080 or 8086. Smoke-tested in `--single` mode on the base code: up, an arm through the REST API reached the fake once, down left no container, network or volume (2026-12-18).
- [x] 7.3 `scripts/start_sim_session.sh --publisher-config FILE` (a path in the dev container under /workspace, default today's `publisher.localhost.yaml`) and `CC_ROVER` for it and for `scripts/sim_doctor.sh` (the waits and the doctor read `?rover=<id>`; unset, the URLs are unchanged). `scripts/tests/agent_tools/test_sim_doctor.sh`: 101 passed, one case added for `CC_ROVER`.

## 8. Proof

Run in this order, one run per open condition, with the results in `artifacts/ai/add-multi-rover-control-center/`.

- [ ] 8.1 Unit and integration tests of sections 1-6 pass; report names the test of each scenario of the three specs.
- [x] 8.2 Command-isolation matrix on the private stack (7.2) through the CC's REST API: for each of the 14 command types the gate accepts, and for each of rovers `alfa`, `bravo` and the requests that name no rover, an unlisted one, two (list and string), a non-string, an empty one, an upper-case one and a padded one: which fake rover received what. Expected: only the named one received exactly one message, on `rover/<id>/cmd/<verb>`; the rejected ones none. Runner: `scripts/tests/rover_cc/multi_rover_matrix.py` (verdict rules in its header, written before the first run; phases matrix, silent, ack, data, single). The same-client-id case of 3.4: both bridges come from one host and stay connected through the run, and the shared broker logs no takeover. **Measured 2026-12-18 on code a8dbdd1: 192 PASS, 0 FAIL (data 10, matrix 170, silent 5, ack 4, bridges 3); the CC log has no error line. Evidence `artifacts/ai/add-multi-rover-control-center/proof/run_20261218_1607/multi/`.**
- [ ] 8.3 Simulator: one session (`scripts/start_sim_session.sh` with the option of 7.3, `scripts/sim_doctor.sh` without FAIL) publishing to a private sim-rover broker, which mirrors into the private shared broker with the bridge of 3.2 and `--rover-id=sim`; arm and drive `sim` through the multi-rover page in PX4's speed and rate mode while fake rover `fake` listens. The laptop's Control Center and broker are neither used nor changed. The drive mode and the speed profile are named with the result. Stop the session and the stack; confirm in the process list that they are gone.
- [x] 8.4 Measure the traffic of `/ws/fleet` against the health stream on the private stack with two fake rovers (messages per second and bytes per second), to settle the **[hypothesis]** of D7. **Measured 2026-12-18 (`scripts/tests/rover_cc/ws_traffic.py`, 30 s windows): steady, fleet 0 msg/s against 4.0 msg/s (about 3.4 kB/s) for the two health streams; with arm/disarm every 5 s, fleet 0.2 msg/s (33 B/s); a change reaches the fleet socket in 0.11-0.13 s. D7's hypothesis holds. Evidence `proof/run_20261218_1607/multi/ws_traffic.tsv`.**
- [x] 8.5 Single-rover regression: on the private stack, the CC started without `rovers:` and a fake rover on the legacy topics: the page loaded from the running build, screenshot, no rover bar; `/api/ego`, `/api/status` and `/ws/health` answer without `rover` and refuse it. **Measured 2026-12-18: API part (runner phase single) 22 PASS, 0 FAIL on code a8dbdd1 (`proof/run_20261218_1607/single/`); the same phase on the base code gives the 5 expected FAILs, the new refusals (`proof/single_phase_BASE_code_expected_5_fail.tsv`). Page part (`scripts/tests/rover_cc/page_proof.sh`, S1): no rover bar, the fake's 15.0 V shown, none of 13 requests and sockets carries `rover=` (`proof/page_20261218_1610/`, screenshot `single/single.png`).**
- [ ] 8.6 Screenshot of the page with two rovers (bar, chips, name in the card headers), a switch from `sim` to `fake` while drive is enabled (last zero to `sim`, none after), and the page for a rover with no data yet.

## 9. Review and documentation

- [x] 9.1 Review of the diff by an agent that has not seen the work, against the finish condition; the lead checks each finding in the code and drops what it cannot confirm. **Done 2026-12-18 on `4611859..cd959c6+`: no path found where a command for one rover reaches another, none where a CC without `rovers:` changes behaviour. Five findings, all confirmed in the code or kept as a hypothesis, plus one of the lead's; all fixed: (F1) the answer to an E-STOP of the selected rover was lost on a switch inside the answer window; (F2) `/ws/fleet`: a client joining during a send aborted it for the others and the dedupe never resent it (test `test_fleet_send_race.py` fails 2 of 3 before the fix); (F3) a sticky NOT confirmed notice could be pushed out by four newer ones; (F4) the chips kept the last fleet state while `/ws/fleet` was closed; (F5, hypothesis, glibc < 2.28 not available to check) the installer's id match is now done in the C locale; (F6, lead) the page counted `ACK_ACCEPTED` as a confirmed E-STOP, which rover_monitor never sends for one, and the fake rover answered that way, so the first page proof measured against an answer the real rover never gives. Proof after the fixes: pytest 532 passed, node 401 pass, `test_installers.sh` 53 ok, `test_fake_rover.sh` 29 ok, page proof `proof/page_20261218_1636/` FAILS 0 (S1, M1-M9; M7 answer after a switch, M8 sticky unconfirmed E-STOP, M9 fleet link lost).**
- [x] 9.2 `control_center/` documentation: the `rovers:` key, the `?rover=` parameter, the installer option, the identification check of D9. No progress or status text in READMEs.
- [ ] 9.3 Update the project's OpenSpec specs by `/opsx:archive` only after section 10 or after the user decides to archive with the real-rover items open.

## 10. Waits for the user (real rovers; not started without a yes)

The Xavier's step-by-step is `runbook-arcanine.md` (prepared, not executed).

- [ ] 10.1 Run `install_rover_control_center.sh --rover-id=<id> --mirror-host=<TX1>` on each real rover (it changes a rover computer's bridge and restarts its Control Center broker).
- [ ] 10.2 Redeploy the TX1 (the project's recipe: `rsync --delete` with the excludes, tag `before-multi-rover`, rebuild, `up -d`) and edit its `config/control_center.yaml` (`rovers:`).
- [ ] 10.3 Identification check before the first drive: stop one rover's `rover-monitor` unit, see which chip goes stale, start it again; repeat for each rover. Nothing is armed or moved.
- [ ] 10.4 Report the real-rover result as measured, with the command or file, or as "not tested on the rover".
