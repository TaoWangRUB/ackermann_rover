## Why

Real rover arcanine, 2026-12-19, driving freely (no lanes) to clicked goals: it stood between two
bottles, and the one close beside it vanished from the obstacle map while it was still there
(photo of the Control Center's Ego view, the local costmap). Goals were aborted. The rover's own log
has not been read yet: it has been off since.

Two things erase such a mark for good, and the only obstacle sensor looks forward, so nothing marks
it again:

- **The safety margin** (read in Nav2 1.3.11). The costmap's obstacle layer sets every cell inside
  the footprint to free. That footprint is the outline grown by `footprint_padding` 0.05 m, so an
  object up to 5 cm beside the body is erased, in the local and the global costmap.
- **A growing map** (read in Nav2 1.3.11, measured in the simulator and on the bench, 2026-12-20).
  Whenever RTAB-Map's `/map` changes its size, Nav2 makes the global costmap anew at that size and
  its obstacle layer starts empty: 123 times in one simulator session of 11 minutes. With the first
  cause removed the global costmap still had lost the bottle in 4 of 6 approaches, all its cells at
  once.

The controller (MPPI) did not look at the body either (`consider_footprint: false`), only at the
rear axle's centre.

One shape, the padded footprint, answered two different questions:

1. *Which places are surely empty?* Only those a camera ray went through, or where the body
   itself stands. A safety margin is no evidence, and neither is a map of another size.
2. *How far should the rover stay away?* The margin. It is a wish, not a wall: with the erasing
   simply switched off, the planner answered "Start occupied" to 7 of 9 goals, because something
   stood inside the margin.

## What Changes

Free driving with MPPI only (no lanes, `nav2_params.yaml`): the new file
`config/nav2_params_free_drive.yaml`, put after `nav2_params.yaml` by `nav2_bringup.launch.py`. The
"Nav2 drive" line of the launch says whether it is in use.

- Erased is only what lies under the body: `footprint_padding` 0 in both costmaps; the global
  costmap's static layer does the same with RTAB-Map's map (`footprint_clearing_enabled`).
- The global costmap is a window of 30 m x 30 m that moves along (`rolling_window`) instead of
  having `/map`'s growing size. Goals up to 15 m away; places `/map` does not hold yet count as
  unknown, which the planner may cross as before (`allow_unknown`).
- The margin becomes a cost: `inflation_radius` 0.40 m (was 0.10 m), planner `cost_penalty` 4.0
  (was 2.0).
- MPPI checks the body outline (`consider_footprint: true`).
- The collision monitor's approach zone stays the body plus 0.05 m, now written out.
- The recovery of the two free-driving trees (`navigate_to_pose_*.xml`) clears the costmaps
  except for the square of 1.0 m around the rover. Being stuck is no evidence that the object
  beside it is gone.

## Capabilities

### New Capabilities
- none.

### Modified Capabilities
- `navigation`: what may erase a mark from the obstacle maps in free driving, and the margin as a cost.

## Impact

- `src/ackermann_nav2_bringup`: the new parameter file, `launch/nav2_bringup.launch.py`, the two
  trees, tests.
- Unchanged: lane driving (FollowLane reads the margin from the costmap's footprint, and its
  scenarios were measured so), `rpp`, any other parameter file, the race.
- Limit: the maps' cells are 5 cm. The part of an object that shares a cell with the body's edge is
  still erased.
- Consequence: a mark close beside the rover now stays until the camera looks there again, also if
  the object has been taken away.
