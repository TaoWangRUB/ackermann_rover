## Why

In the mapping drive `map hall_b` (2026-12-29) the rover stopped on the backward lane, 2 m before a
turn, and lost "position confirmed". Five lane frames in a row had been refused with a correction of
0.152 to 0.160 m along the lane, just above the limit of 0.150 m, and five refused frames take the
confirmation back (`support_streak`). The lane goal under way was aborted with code 91. The position
was right: 8 mm along and 1.4 mm across from Gazebo's pose. The fit was wrong. Every one of its 88 or
89 points lay on a line, but its sigma along the lane was 0.50 m, which is the fit's weak prior: the
points said nothing about the place along the lane.

Where only the first decimetres of a turn are in view, the fit does not settle. On recorded frames of
the race track it jumps between two or three poses up to 0.8 m apart, and the pose it reports is the
one at which its rounds run out (156 of 164 refused frames in three frame dumps had not converged).

## What Changes

- **The lane search holds a fit that says nothing against the estimate.** When no fit of the search
  is within the limits, a fit refused for its correction in x and y (its points, their share on lines
  and its RMS pass) is taken back to the estimate along its weakest direction. Two conditions: the
  fit's own covariance explains its whole difference from the estimate (chi-square, 11.345), and the points fit there nearly as well (the
  robust cost rises by at most 25 times the fit's covariance scale). The pose there has to pass every
  check of a fit. Its covariance is widened along that direction by at least the weak prior's sigma,
  0.5 m.
- **The status and the frame dump say so**: `held=0|1` in the lane node's status, after `acquire`,
  and as the last field of a frame's line in the dump.
- Nothing else changes: both numbers are those the search already has (`same_chi2`, twice
  `profile_stop_exponent`), frames with a fit within the limits give the same result, and the single
  fit (tracking) and every rule of the position states are as before.

## Capabilities

### New Capabilities
- none.

### Modified Capabilities
- `course-localization`: the lane search holds a fit that the lines do not fix in one direction.

## Impact

- Code: `src/course_map` only (`lane_acquire`, `lane_marking`, `lane_marking_localizer.cpp`, tests).
  No launch or parameter file changes.
- The lane node's status has one reader, `course_localizer`, which looks keys up by name; the frame
  dump has one, `study_lane_start`, which reads a line's fields from the front.
- Work per frame: one more evaluation for each refused fit, only on frames where no fit passes. Not
  measured on the rover.

## Measured

Offline, on views of the simulator's hall floor rendered with the camera of a session and put
through the real detector, search and position tracker. "Before" is ec434e1.

| what | before | after |
|---|---|---|
| right estimate (this and the next four rows: exact across and in yaw), 140 views round the stop (x -0.62 to -0.50), refused | 25 | 3 |
| estimate 0.05 m ahead, the same 140 views | 38 | 13 |
| 0.10 m ahead | 44 | 22 |
| 0.15 m ahead | 78 | 71 |
| 0.20 / 0.25 / 0.30 / 0.35 / 0.40 m ahead | 115 / 128 / 135 / 138 / 130 | 114 / 126 / 133 / 137 / 130 |
| four drives that stop there, frames refused of 150 each | 22, 7, 6, 5 | 0, 0, 0, 1 |
| eleven drives with a rover carried, sliding or started at a wrong place | | the same, frame for frame |
| wheels turn, rover stands, five places: false odometry until the confirmation is lost | 0.44, 0.38, 2.17, 0.32, 0.32 m | 0.44, 0.44, 2.17, 0.32, 0.32 m |

A twelfth drive, with a rover that stands on one side of the loop and is told the other (`opposite` in
`review_calc/q6.txt`), loses the confirmation after 1.33 m as before; much later one frame that was
refused is held, and the two later losses come in the same frames.

## Limits

- **Only with an estimate that is almost exact across the lane and in yaw.** The chi-square is that of the
  whole difference, and the lines fix across and yaw to about 2 mm and 0.1 degrees. At this stop an
  estimate 3 mm off across or 0.2 degrees off in yaw is refused as before (`review_calc/across.txt`, a
  copy of the fit in Python on the test's view). The 140 views have both exact, and the four stop drives
  start so. How large these errors are at stops in general is not measured.
- **The search only.** With a sigma along the lane of 0.02 m or less the single fit runs, and it is
  refused at such a stop as before: 150 of 150 frames of the one view the test uses (with 2 mm of
  point noise added), 13 of 150 rendered views (longest run 2). In the recorded drive
  1437 of 1573 status messages say `tracking`; the loss itself was in the search.
- **An estimate off by less than the correction limit.** At 0.05 to 0.15 m ahead the points fit at
  the estimate about as well as with a right one (median rise of the cost 14 to 22 against 11), so part
  of the frames refused before are held. On the one view of the test an estimate 0.10 m ahead lost
  the confirmation after five frames before, and is held now. The correction limit itself is 0.15 m.
- **A later catch at one place of five**: 0.44 m of false odometry instead of 0.38 m, one frame.
- **Rendered views stand for the recorded frames.** That drive has no frame dump, so the frames that
  were refused cannot be replayed. That its fits jumped as those of the race frames did is inferred.
- **A rover carried along a straight stays confirmed**, before and after: nothing in view tells.
- **The loss of add-sim-speed-rate-drive 5.3d is at another stop** (the place `start`), and its cause is open.
  The search is not refused there in 300 rendered views, before and after; the single fit was not tried.
- **The simulator runs (tasks 4.1 to 4.4, 2027-01-02) show no loss that the rule cured.** The rule acted in
  the mapping drive and nothing was lost, but the fits at the stop lay inside the limit that time.
- Not tested on the rover.
