## Why

Nothing opens `control_center/config/notifier.yaml`. `main.py` loads one file,
`control_center.yaml`, and gives its `notifier` section to the alert notifier. A change made in
`notifier.yaml` has no effect, and two specs send the operator there.

## What Changes

- `control_center/config/notifier.yaml` is deleted.
- `control-center`: the notification channels are the ones under `notifier.channels` in
  `control_center.yaml`. The sound file's key is `wav_file`, not `sound_file`. The terminal channel
  writes a warning line to the log and has no format setting. The cooldown's key is
  `default_cooldown_s`, not `cooldown_s`.
- `host-deployment`: the requirement for `notifier.yaml` is removed. The package structure no
  longer lists the file, and the master configuration lists the keys of the `notifier` section.

## Capabilities

### New Capabilities

None.

### Modified Capabilities

- `control-center`: two requirements modified.
- `host-deployment`: one requirement removed, two modified.

## Impact

- The Control Center images copy `config/` whole (`Dockerfile`, `Dockerfile.prebuilt`), so a newly
  built image no longer holds the file. No code reads it, so no behaviour changes.
- A channel switched on in `notifier.yaml` was never active. It has to be set in
  `control_center.yaml`.
