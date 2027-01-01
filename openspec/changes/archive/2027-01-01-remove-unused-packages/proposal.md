## Why

The packages `ackermann_control` and `safety` were built and linted, and never started: no launch
file other than the one inside `ackermann_control`, which nothing included, no script, no unit and
no test ran them. Nothing subscribed to `/cmd_ackermann`, and nothing published `/fault`, so the
watchdog of `safety` could not fire. Neither package had a test. Two specs still demanded their
behaviour, as if the rover had an emergency stop on a fault topic.

## What Changes

- **BREAKING:** the package `ackermann_control` (node `ackermann_controller`) and the package
  `safety` (node `watchdog_node`) are removed.
- The CI workflow and `scripts/verify_agent_work.sh` no longer build, lint or test them.
- The `safety` spec, whose one requirement is the watchdog of that package, goes: the folder
  `openspec/specs/safety/` is deleted by hand with this change, because the tool cannot archive
  a delta that leaves a spec without a requirement.
- The `ackermann-control` spec loses the requirement about turning `Twist` into
  `AckermannDriveStamped` in that package.

What stays: the other requirements of `ackermann-control` (the ros2_control
`ackermann_steering_controller` and the kinematics parameters, both in `description_robot`) and
`src/description_robot/config/ackermann_controller.yaml`, which has a similar name and is not part
of the removed package.

## Capabilities

### New Capabilities

None.

### Modified Capabilities

- `safety`: the capability goes. Its spec folder is deleted by hand with this change (no delta
  here): the tool cannot archive a delta that leaves a spec without a requirement.
- `ackermann-control`: the command conversion requirement is removed.

## Impact

- `src/ackermann_control`, `src/safety` (removed).
- `.github/workflows/`, `scripts/verify_agent_work.sh` and its test, documents that name the
  packages.
- No running behaviour of the simulator or the rover goes away: nothing started the two nodes.
