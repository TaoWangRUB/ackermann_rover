# Runbook: the Xavier rover becomes `arcanine`

Prepared 2026-12-18. **Nothing in it has been run on the Xavier or the TX1.** Every step that
touches a rover computer or the TX1 waits for the user's yes (CLAUDE.md: ask first).
Claims are marked **[measured]**, **[code]** or **[hypothesis]**.

## What this does, in one paragraph

The Xavier's own Control Center keeps working as it does today. Only the bridge from its
broker to the TX1's broker changes: it maps `rover/...` to `rover/arcanine/...`, so the TX1's
Control Center, in multi-rover mode, shows it as the rover `arcanine` next to others. The
rover's own software, units and topics do not change. Names: design D10.

## Status

| Part | State |
|---|---|
| Installer option `--rover-id=arcanine` and its client id `rover-bridge-arcanine` | done, tested on this laptop: `test_installers.sh` (53 checks), `test_bridge_rover_id.sh` (203 checks, mutation-checked), `test_bridge.sh` unchanged and passing **[measured]**, evidence `artifacts/ai/add-multi-rover-control-center/installer_tests/` |
| Read-only preflight `scripts/rover_cc_preflight.sh jetson` | done; on 2026-12-18 the Xavier was offline (tailnet "last seen 1 h ago", ssh timed out at the banner), so **its state is unchecked**: branch, installer arguments in use, Mosquitto version, armed state |
| The commit with the installer change on the Xavier | not there: it exists on the local branch `feat/multi-rover-cc` only (step 2) |
| The TX1's Control Center in multi-rover mode | **not built** (tasks 1, 2, 4, 5, 6, 8 of `tasks.md`). Until it is, switching the Xavier would leave the TX1's page without data from it |

So the Xavier step is ready, but doing it before the TX1 side exists only blanks the TX1's
view of the Xavier (its own page is unaffected). Do steps 3 to 5 together with the TX1 step.

## What changes on the Xavier, exactly **[code]**

- `/etc/rover-control-center/mosquitto.conf`: the bridge block. Today's `topic rover/health/# out 0`
  becomes `topic health/# out 0 rover/ rover/arcanine/`, and the same for the 17 topic lines;
  `remote_clientid` becomes `rover-bridge-arcanine`; a `# rover id: arcanine` line is added.
- `rover-control-center.service` restarts (`--now`): the rover's own page and its local broker are
  down for the restart (seconds; **not measured**), rover-monitor reconnects to the broker
  by itself (`reconnect_delay_s: 2` in `src/rover_monitor/config/publisher.yaml`, the rover's own file **[code]**).
- The image `rover-control-center:prebuilt` is rebuilt from the checkout by the installer. The
  build context is `control_center/` only; the installer commit does not touch it, so the layers
  are cached **[hypothesis]**, and only the `rover.git-revision` label changes.
- Not changed: `/etc/default/rover-stack` (the rover units already use 127.0.0.1, so
  `switch_broker` returns early and **no rover unit is restarted** **[code]**: `do_install`
  restarts them only when it switched the broker), `control_center.yaml`, `stack.env`
  (the id is not part of them), InfluxDB history, the rover software, PX4.

## Before: conditions

1. **The rover is disarmed** and nobody is driving it. The restart of the broker interrupts the
   page's commands, E-STOP included, for a few seconds (the RC kill switch is unaffected).
2. The preflight says READY: `scripts/rover_cc_preflight.sh jetson` (read-only; exit 0 READY,
   1 NOT READY with reasons, 2 not reached). It also prints the Xavier's current
   `page_hosts` and `influx_retention`: **pass the same `--page-hosts` / `--retention` to the install if
   they are not the defaults**, because every run writes the configuration from its own options.
3. If the Xavier is not reached: the tailnet shows it `offline`, or Tailscale SSH waits for a
   browser approval (the preflight prints the address). Power and network first, nothing else.
4. Mosquitto on the Xavier is the version the spike used (2.1.2) or the spike is repeated with its
   image (design R2). The preflight prints it.

## Steps

All `sudo` on the Xavier goes through the user's approval per command (the auto-mode classifier
blocks `sudo -S` over ssh, notes of 2026-12-17).

1. **TX1 first** (needs the multi-rover Control Center, tasks 1-8): redeploy with the project's
   recipe (`rsync --delete` with the excludes, tag `before-multi-rover`, rebuild, `up -d`) and put
   in the TX1-only `config/control_center.yaml`:
   ```yaml
   rovers:
     - id: arcanine
       name: "Arcanine"
   ```
   Ask first: `rsync --delete` is on the ask-first list.
2. **The installer commit onto the Xavier's checkout** (`00c78e7` on the local branch `feat/multi-rover-cc`,
   worktree `.worktrees/multi-rover-cc`; it touches scripts and tests only). The Xavier runs `task/rover-geometry-restart`
   (notes of 2026-12-17: 8ee5fdc; the preflight prints the current one). Either
   (a) cherry-pick the installer commit onto that branch, push it, and `git pull --ff-only` on the Xavier
   (push is ask-first), or (b) copy `scripts/install_rover_control_center.sh` only (a remote write to a
   rover computer: ask first). Check afterwards: `scripts/rover_cc_preflight.sh jetson` must say
   `installer_has_rover_id=1` or more.
3. **Dry run** (changes nothing), on the Xavier in its checkout:
   ```
   ./scripts/install_rover_control_center.sh --dry-run --now --mirror-host=100.124.173.51 --rover-id=arcanine
   ```
   Expect `rover id:  arcanine`, `bridge client id rover-bridge-arcanine`, and `updating
   /etc/rover-control-center/mosquitto.conf` as the only configuration file that changes
   (`control_center.yaml` and `stack.env` unchanged **[code]**). Anything else that would change: stop and look
   (it means the options differ from the last install).
4. **Install**, the rover disarmed:
   ```
   sudo ./scripts/install_rover_control_center.sh --now --mirror-host=100.124.173.51 --rover-id=arcanine
   ```
   (plus `--page-hosts` / `--retention` as the preflight showed). It prints `mirror: connected` once
   the bridge is up.
5. **Verify**, all read-only:
   - on the Xavier: `./scripts/install_rover_control_center.sh --status` shows
     `Rover id on the mirror: arcanine`, `Mirror: ...: connected`, `Telemetry: arriving`, page 200;
   - on the Xavier: `scripts/rover_cc_preflight.sh --local` shows `mirror_rover_id=arcanine`, `bridge_state=1`;
   - on the TX1: `rover/arcanine/health/overall` arrives
     (`docker exec <the TX1 broker container> mosquitto_sub -t rover/arcanine/health/overall -C 1 -W 15`),
     and the Arcanine chip on the page is live and fresh;
   - the Xavier's own page `http://100.86.179.22:8080` still shows the rover as before.
   Not verified by any of this: that a command from the TX1's page reaches the rover. That is arm,
   drive or E-STOP territory and is the user's call; a harmless one is **Record** (start and stop a
   bag), which the gate allows in any state, or **Disarm** while disarmed.

## Rollback

- Bridge only: on the Xavier, run the install again **without** `--rover-id`:
  `sudo ./scripts/install_rover_control_center.sh --now --mirror-host=100.124.173.51`. The generated
  `mosquitto.conf` is then byte for byte what it was before (`golden/mosquitto_mirror.conf`)
  **[measured]**, `test_installers.sh`: "a re-run without --rover-id removes the mapping".
- TX1: remove `rovers:` from its `config/control_center.yaml` and restart the container (back to
  single-rover mode), or `docker tag control_center-control_center:before-multi-rover control_center-control_center:latest`
  and `up -d`.
- Whole Control Center on the Xavier: `sudo ./scripts/install_rover_control_center.sh --uninstall --now`
  (the existing undo; unchanged).

## Not covered

- A second rover (`bulbasaur`): the same steps with its own id, after it has a rover Control Center
  of its own. The Nano has not been decided as a rover (design D10).
- Identifying which physical rover is behind an id when there are two: the check of design D9, step 3.
- The real rover has not driven or armed through the multi-rover page. Everything above is
  "not tested on the rover" until step 5 is done and the user has tried a command.
