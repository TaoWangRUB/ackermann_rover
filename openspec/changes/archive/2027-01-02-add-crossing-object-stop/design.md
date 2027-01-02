## Context

### Facts

Measured 2026-12-12 from the stored runs of suite round 6 (`log/scenario_checks/suite6/`,
`res_b3_cbn`, `res_b3_cbn2`, `res_b3_cbp`, `res_b3_cbp2`; PX4's speed and rate mode), times from
the walker's start t0, lateral positions from the lane centre (y 2.20 on the top straight):

| | `crossing_box_nearside` (2 runs) |
|---|---|
| walker's near face at t0 | 0.37 m |
| its near face reaches the footprint's band (0.137 m) | t0 + 1.55 s |
| the speed first falls | t0 + 1.80 / 1.90 s, base_link 0.48 / 0.32 m before the walker, near face 0.10 / 0.09 m from the centre |
| closest point | t0 + 1.95 s, 0.004 / -0.001 m, at 1.1 / 1.7 m/s |

So the stack's delay from "inside the band" to "the speed falls" is 0.25-0.35 s (costmap update at
5 Hz of wall time, controller at 10 Hz, the drive), and at band entry base_link is 0.9 m before
the walker: 0.6 m of travel is left for the footprint's front.

From code:
- FollowLane's collision test is the costmap footprint (the body's outline grown by 0.05 m: front
  0.287 m, half width 0.137 m) since 2026-12-11; before that a circle of 0.22 m. The scenarios'
  headers still give the circle's band (their "2.0 m before the crossing point" is at the
  circle's band entry, t0 + 1.0 s).
- The local costmap marks scan hits up to 2.5 m (`obstacle_max_range`); the camera is 0.198 m
  ahead of base_link. At 2.0 m/s an object is known for at most 1.35 s before base_link reaches
  it.
- The collision monitor's approach polygon is the same footprint, projected along the commanded
  motion: it also sees the walker only once it is in the band.
- The plugin already queues every `/scan` message for the view rule of lane borrowing
  (`markQueuedScans`, the sensor's pose at the scan's stamp in the costmap's frame).

Budget (the lead's arithmetic, to be checked in the model): a stop from 2.0 m/s needs about
0.34 m of run-on (0.17 s of drive lag) plus 0.67 m at 3.0 m/s^2, 1.0 m. The walker is in the
scan's view from base_link 2.7 m before it. A watch that reads the scans itself (not the
costmap) and needs 0.25 s of track plus at most one control cycle (0.1 s) knows the motion with
base_link 2.0 m before the walker: the footprint's front is 1.7 m before it, 1.5 m before the
stop point (`obstacle_stop_margin_m` 0.15). About 0.5 m to spare. Through the costmap (0.3 s
later, coarser) the spare would be gone.

### What other stacks do (checked 2026-12-12; the pages' text reached me as a model's summary, not verbatim)

- Autoware, run-out module (motion velocity planner; documentation page
  `planning/motion_velocity_planner/autoware_motion_velocity_run_out_module`; a road-vehicle
  stack, the page does not name a vehicle class): the ego footprint's corner lines are
  intersected with the predicted paths of objects, a collision is flagged when both are in the
  overlap at the same time, "pass first" when the ego leaves before the object enters; it
  inserts a stop or a slowdown; default targets pedestrians and bicycles.
- Autoware, obstacle slow-down module: a target speed interpolated by the lateral distance of an
  object beside the path. Autoware, occlusion-spot module: a safe speed past a place a hidden
  pedestrian could come out of, with an assumed pedestrian speed and a lowest allowed speed.
- Nav2's collision monitor (the layer in this stack): polygons and the footprint's approach
  against the sensors' points now; its documentation page could not be fetched today, so no
  claim about it here beyond this stack's own configuration.

This change is the first of the three ideas, sized for this rover: the motion of scan hits
instead of tracked and classified objects. The comparison is the lead's, not a claim of
equivalence.

## Decisions

### D1. A watch on the scan, not on the costmap

The costmap has 0.05 m cells and updates at 5 Hz of wall time: a walker at 0.15 m/s moves one
cell in 0.33 s. The scan gives 640 rays at 30 Hz. The watch takes each queued scan's hits
(range within `run_out_range_m`, default the costmap's 2.5 m) in the costmap's frame (odom: no
jumps when the localisation corrects the map-to-odom transform).

### D2. What is watched: hits beside the band, ahead

A hit counts when, on the reference line of the current path, its station is between the
footprint's front and `collision_check_length_m` ahead of base_link, and its lateral distance
from the lane centre is between the band (the footprint's half width) and the band plus
`run_out_width_m` (default 0.40 m). Hits in consecutive rays closer than 0.08 m to each other
form a group (at least 3 hits). A group's place is its hit nearest to the lane centre.

### D3. Motion: the gap's slope over a short window, evaluated with the current transform

Groups are matched from scan to scan by nearest place (within 0.15 m). A track keeps its places
(in the costmap's frame) of the last `run_out_window_s` (default 0.35 s). At each control cycle
every kept place is projected on the reference line with the cycle's transform, so a
localisation correction moves all of them together and gives no motion. The approach speed is
minus the least-squares slope of the gap (lateral distance less the band). An object is "coming
in" when the track spans at least `run_out_min_time_s` (0.25 s) with at least 6 scans, the
approach speed is at least `run_out_min_speed_mps` (0.06 m/s), and the gap fell by at least
0.02 m over the window.

Why the nearest hit and not the centroid: for a face parallel to the lane the nearest hit's gap
does not change as more of the face comes into view; the centroid moves along it. A group's
first appearance is not motion (a track starts with one place).

### D4. When it stops the rover: entry before the rover has passed

Entry time = gap / approach speed. Passing time = (station of the object - station of
base_link + the footprint's rear + 0.10 m) / max(measured speed, `min_speed_mps`). A stop line is
set when the entry time is at most the passing time plus `run_out_time_margin_s` (0.5 s) and at
most `run_out_horizon_s` (3.0 s). The line crosses the road at the group's nearest station,
perpendicular to the lane, as wide as the road (both lanes), so no lateral candidate gets round
it.

### D5. How it stops: the existing obstacle stop

The plugin's collision test returns "blocked" for a pose whose footprint touches a stop line,
besides the costmap test. FollowLane then does what it does for an obstacle in the lane: the
stop `obstacle_stop_margin_m` before the first contact at `max_obstacle_decel_mps2`, the hold,
the restart once the line is gone. With lane borrowing on, the line blocks both lanes, so the
rover waits at the wait point and does not pass.

A line stays for `run_out_hold_s` (0.6 s) after its track last qualified: by then the object is
in the band and the costmap's own obstacle keeps the stop, or it has stopped or turned back and
the rover drives on.

### D6. Off by default; on in the simulator's profile

`run_out_watch` false in the package and the rover's files: the watch has not seen the rover's
depth camera (noise, missing returns). On in `nav2_params_sim_speed.yaml`. The scan topic is
`run_out_scan_topic` (default `/scan`); with lane borrowing on, the one subscription serves
both.

### D7. No pass towards an object that crosses the road (task 4.7, 2026-12-28)

Decided by the lead (4.7): no pass starts into the lane a crossing object is in or is moving into,
while that object is on the road ahead. The rover drives on in its own lane when that is free, or
waits; a pass may start once the object has left the road or is behind the rover.

A stop line ends 0.6 s (`hold_s`) after its object enters the band, a walker at 0.15 m/s needs about 4 s
to cross it. So a track that passed D3's approach test, whether or not it set a line, is followed on over
the road, the band included: in each scan the group of hits nearest to its expected place (within
`match_m`) carries it on; the slope of the group's middle over `window_s` is its speed across the lane
(since 2027-01-02 the slope of one end alone while the scan cuts the other end off, see the limits below);
unseen, it moves on at its last speed. It holds a pass while its far end is beyond the band on the oncoming
side (the padded footprint's half width from the lane centre, 0.158 m; the oncoming lane's edge is at
0.20 m) or it moves towards that lane. It is dropped when its rear is beyond the oncoming lane's outer edge, when it
has left the own lane on the outer side, when base_link has passed it, or when it stands and has not been
seen for `horizon_s`. Not moving for `hold_s` it stands, and holds a pass only with its far end beyond the band.
No new parameter. Every object followed counts, not only those within the pass's length: the watch
reaches 2.5 m.

The hold acts at one place: the plan that would be allowed the oncoming lane (block confirmed, no pass
under way) is made without it, so D18's wait applies, and the look-ahead for a possible pass is skipped.
Objects are followed only with `run_out_watch` and `lane_borrow` on and an oncoming lane known.

Limits, what the watch cannot see or does not do:
- An object first seen inside the band, or stepping out from behind the blocking box, never was a track
  beside the band: not followed.
- One that crosses the strip beside the band faster than a track forms (0.25 s, 6 scans, a fall of
  `min_drop_m`), or comes in below 0.06 m/s: not followed.
- Hidden or beyond the scan's reach (2.5 m) or view it is carried on at its last speed: turning back or
  stopping out of sight is not noticed.
- Its hits can merge with a neighbouring object's group; its place is then that group's. Beyond the
  reference's end the group's front gives the line (2027-01-02, below): merged with something that stands
  along the lane, the line can come to lie right before or under the rover, well before the goal, for as
  long as the track qualifies and `hold_s` after (towards stopping; read, not run).
- The gaps of D3's scan-edge rule and of NaN rays (4.8) are gaps here too.
- A pass already begun, or waiting at its commit point, is not stopped by it; the collision check and the
  stop lines act there.
- A false approach track delays a pass until it is dropped.
- The hold has no time limit of its own (2026-12-29, after the review of D7's code). An object that
  crossed and stands with its far end beyond the band holds a pass for as long as a scan shows it, and
  `horizon_s` (3 s) after the last one (test `StandingWithItsFarEndBeyondTheBandHoldsAPassWhileItIsSeen`,
  125 s). What ends the wait is add-lane-borrow-pass D19's limit (`borrow_wait_limit_s`, 120 s: the goal
  ends with 107).
- A walker lost right beside a standing box (the box's nearest hit within `match_m`, 0.15 m, of where the
  walker should be) hands its place to the box (test `BoxTakenForTheWalkerItHidesHoldsAPassByItsOwnPlace`,
  a box 0.10 m deep, the walker 0.02 m behind it). With the box's far edge beyond the band the box holds
  the pass for as long as it is seen, though the walker is gone. With its far edge inside the band the
  hold ends while the walker is still crossing behind it (3.2 s; it leaves the road at 7.3 s). A box
  0.20 m deep is not taken for the walker.
- A slow walker cut off by the field's edge or hidden by a box. While one of its ends is cut off, that
  end stays at the cut and the middle of what is still seen moves at half its speed. Until 2027-01-02
  the middle gave the speed: below about 0.12 m/s the walker then counted as standing and the hold
  could end with it on the road (behind a 0.20 m box in the own lane, at 0.07 to 0.10 m/s, 7.7 to
  11.5 s too early, before it had crossed the own lane; at the field's edge a thin one, 0.02 m deep, up
  to 2.7 s too early at 0.07 m/s). Built 2027-01-02 (review of pull request 45, follow-up 2): for a
  followed object the watch notes which end the scan cut off, by D3's scan-edge rule, and with one end
  cut off within `window_s` the other end alone gives the speed (with both or none the middle, as
  before); time out of sight for longer than `window_s` no longer counts as standing. Test
  `SlowWalkerWithoutASideIsHeldUntilItHasLeftTheRoad` passes as it was written: no hold ends early.
  Holds still end late, as before the change: in that test up to `horizon_s` (where the road's edge cuts
  the leading end off: hits beyond the road are dropped, and neither that cut nor one at the range limit
  is noted); behind an off-centre box 5.1 s at 0.15 m/s (once less than `edge_tolerance_m`, 0.01 m, of
  the object is seen, both ends count as cut off, the middle's half speed is carried on while it is
  hidden, and it comes out too far from where it is expected to be found again). The scenarios' walker
  (a 0.10 m box at 0.15 m/s) was held until it is off the road before that already: its side is seen
  last and moves at its true speed (`SlowWalkerWithASideIsHeldUntilItHasLeftTheRoad`). What stays,
  towards starting a pass: something wholly hidden is carried on at its last speed until by that speed
  it has left the road or base_link has passed it (one that stood when last seen is forgotten
  `horizon_s` after its last scan), so a walker that stops or turns while hidden is not held for (the
  limit above), and "something went behind the box and has not come out" still needs a design of its
  own. And an object seen on both sides of a narrow box at once: the follower takes one piece, then
  the other, and with one end alone giving the speed that jump reads as a fast motion (one of 4000
  random scenes: the hold ended 0.35 s early; before the change the same jump erred towards waiting).
  Measured on the watch alone, in those 4000 scenes (walker size and speed, stops, a box, noise, rover
  speed; unit level, no simulator): the time in which a pass should have been held and was not fell
  from 1149 s to 378 s of 16102 s; against the code before, it got shorter by more than 0.2 s in 490
  scenes and longer by more than 0.2 s in 8, by up to 2.05 s (evidence `artifacts/ai/open-tasks-0101/j/`
  and `review_r4.md` beside it, not in git).
- The first thing known of a followed object is a point, the place of the track it came from; its width
  comes with the next scan. Until 2027-01-02 that point was in the speed's fit, and the step from it to
  the middle of the width read as a motion away: an object 0.30 m wide at 0.15 m/s, or 0.20 m wide at
  0.10 m/s, was dropped and picked up again in its first 1.3 to 2.2 s, with gaps in the hold. Built
  2027-01-02 (follow-up 1): the point gives the place, not the speed (test
  `WalkerFromTheRightHoldsAPassUntilItHasLeftTheRoad` with walkers 0.20 and 0.30 m wide).
- An object that comes in beyond the path's end (seen up to about 0.5 m beyond). Until 2027-01-02 its
  stop line lay 0.05 m before the end, not at its place, and the rover stopped short of its goal until
  the line was gone, also for one the footprint at the goal would not reach (present before D7, it
  erred towards stopping). Built 2027-01-02 (follow-up 3): the station and the point of something
  beyond the end of the cycle's reference are taken on its last segment, carried on straight (test
  `WalkerBeyondThePathsEndDoesNotStopTheRoverShortOfIt`). The same holds where the path goes on beyond
  the reference: what lies there is placed on that straight line until the reference reaches it.
  A line beyond the reference's end lies at the object's front towards the rover, the nearest of the
  fronts kept over `window_s`, not at its hit nearest to the lane as on the path: that hit can be
  anywhere along the object's side, and behind the goal the rover has no further way on which it would
  still meet the line (found in the review of the change: with the line at that hit an object 0.30 m
  deep, its near face 0.15 m beyond the end, left the footprint at the goal free in 23 of 23 cycles;
  tests `DeepObjectBeyondThePathsEndGetsItsLineAtItsFront`,
  `LineBeyondThePathsEndStaysAtTheFrontWhenThatLeavesTheView`). What it does not settle: near the goal
  the rover now stops as close to such an object as anywhere on the path (before, at least 0.05 m plus
  the stop margin before the path's end), its camera can lose the object there, and the line goes
  `hold_s` after the track last qualified; from then on the costmap's stop and the collision monitor
  act, as on the path. No closed-loop run has a crossing object at the goal. And in 4 of 3000 random
  scenes the stop that the old line gave is missing for 0.1 to 0.2 s: the place jumps along a side
  parallel to the lane and the track starts anew, as it can anywhere on the path (unit level, evidence
  `artifacts/ai/open-tasks-0101/j2/`, not in git).

### As built (2026-12-12, deviations found in the simulator and the review)

Evidence `log/scenario_checks/runout/` (NOTES.md). Where the code differs from D1-D6:

- **D2:** watched stations run to the scan's reach (`run_out_range_m` + 0.5 m), not
  `collision_check_length_m`: with the cap the walker's track started at 2.2 m instead of 2.7 m.
  A line beyond the checked length acts once the plan reaches it.
- **D2, grouping:** counted hits are joined across skipped rays, not only consecutive ones.
- **D3:** "the gap fell by at least 0.02 m" uses the fitted drop (approach speed x span).
- **D4:** a line's half width is max(1.5 x lane width + line width, band + `run_out_width_m`):
  0.537 m without lane borrowing.
- **New: the scan-edge rule** (fixed constants): a group is dropped when its lane-side end sits
  within 0.10 m of the range limit (effective range 2.4 m), next to a ray more than 0.10 m nearer
  or without a return, or on the field's first or last three rays, and that end is within
  0.01 m as near the lane as the place. Why (measured): slanted course-marker boards entering the
  2.5 m range, and markers seen behind the slow car in `follow_slow_box`, looked like objects
  approaching at 0.09-0.20 m/s and set false lines. The parked-van case still works (the van cuts
  the walker's far side).
- **Run time:** the doubles can be set at run time; the watch can be switched off and on again,
  but not on where the file had it off (the subscription is made at configure); a scan topic
  other than the view rule's is refused.

**Result (PX4's speed and rate mode, 2 m/s profile; many runs at real-time factor 0.35-0.39,
indicative):** `crossing_box_nearside` 3 of 3 PASS (0.18-0.23 m to the walker), 
`crossing_box_behind_parked` 3 of 3 PASS (0.18-0.21 m), the line set 1.75-2.11 m ahead; round 6
and the braking phase: 0 of 6 (contact or about 0 m). No line in 3 laps, `follow_slow_box`,
`box_appears_after_curve`, `pass_box_on_straight`, `pass_box_on_arc`,
`both_lanes_blocked_then_clear`, all PASS with round 6's numbers. Tests: 12 binaries, 203 cases.

## Risks / Trade-offs

- **The scan-edge rule can hide a real walker** (independent review, inference): one that
  steps out from behind something nearer the lane (a car in the oncoming lane, a pole, the car
  being followed), or on the inside of a curve toward the field's edge; on the D435, a walker
  whose lane-side neighbour ray has no depth (open background) would always be dropped. Not
  tested. The costmap stop and the collision monitor remain.
  - Measured 2026-12-22 in the watch's tests (standalone build, camera model; not the simulator):
    a 0.05 m pole 0.20 m from the lane centre, 0.8 / 0.6 / 0.4 m before the spec's walker at
    2.0 m/s: the line comes 0.90 / 1.10 / 1.20 s after the start, 1.38 / 0.99 / 0.76 m ahead,
    against 0.60 s and 1.99 m without the pole. Late, not missing: the walker is outside the band
    each time. With the rule off on the same scans: 1.58 to 2.08 m ahead, with the approach speed
    off (0.13 to 0.25 m/s for 0.15). Test `DISABLED_WalkerBehindAPoleNearerTheLaneGetsALineInTime`
    (bound 1.5 m, that of the parked-van test); the rule and its constants are unchanged.
  - Measured again 2026-12-28 (`artifacts/ai/open-tasks-sim/wp1d/3_4_options.log`, window 0.35,
    period 0.05): the pole 0.8 / 0.7 / 0.6 / 0.5 m before the walker: the line 1.30 / 1.22 /
    1.02 / 0.76 m ahead, late; 0.4 m before: 1.99 m ahead, as without the pole.
  - Inside of the r 2.2 m curve at 2.0 m/s: the rule does not hide the walker, line 1.54 m ahead
    or more (test `WalkerInsideTheCurveGetsALineInTime`, margin 0.04 m). In the r 1.8 m curve at
    1.34 m/s the line comes 0.89 m ahead, with the rule on or off: the camera's field, not the
    rule. Whether 0.89 m is too late rests on the Budget's arithmetic, not on a measured stop
    (test `DISABLED_WalkerInsideTheTighterCurveGetsALineInTime`).
    - Since 2026-12-28 (footprint's half width 0.108 m, so the walker starts 0.02 m farther inside
      the curve) there is no line at all there, not a late one: the field's edge lies on the walker
      in every scan that shows it, and the rule drops it. Without the rule the line comes 0.86 to
      0.89 m ahead, too late as well; with a field of +-43.5 deg it comes 1.15 to 1.22 m ahead. A
      limit of the camera's field (+-40 deg; the rover's raw depth measured 80.24 deg on 2026-12-18,
      the same).
  - Rays without a return given as NaN instead of infinity: the spec's walker gets no line at
    all, 1.99 m ahead with the rule off (scratch run only, `f5_curve_and_other_scratch.txt`; no
    test). This is the open-background case above; the simulated hall's walls give a return.
    - Since 2026-12-28 one NaN ray alone is looked past; two or more in a row still count as
      something that hides, and open space given as NaN still gives no line. The numbers on record
      for the rover's NaN rays (about 38 % of the rays) are from scans made from the depth aligned to
      colour. The rover has made `/scan` from the camera's raw depth since 2026-12-17: a median of
      544 of 640 rays had a value (2026-12-18, `log/scan_raw_depth/rover/report_r2_r3.txt`, not in
      git). How long its runs of NaN rays are is not on record, so this is open before the watch is
      used on a rover.
- **Scan rate and latency:** the watch needs 6 scans within 0.35 s (about 17 Hz or more) and drops
  a track whose newest place is older than 0.35 s; the session's `/scan` runs at 17-23 per
  simulated second. Neither is checked or logged.
  - The rover's `/scan` ran at 14.3 to 14.6 Hz (measured 2026-12-18 on the Xavier, disarmed,
    `log/scan_raw_depth/rover/report_r2_r3.txt`, not in git). 6 places within 0.35 s need a mean
    scan period of 70 ms or less, which is 14.3 Hz with no jitter at all. So on the rover the watch
    would rarely set a line with the default window: read from the code from the measured rate, not
    run. `run_out_window_s` has to be set to the rover's rate before the watch is used there.
- **During a pass** the watched strip follows the lane centre, not the trajectory being driven.
- **Scans retried after a TF failure** go back to the front of the queue, so a track's places can
  be out of time order: a line can be missed or late (review, read from code; not seen in a run).
  - Fixed 2026-12-22 in the watch (`addScan` inserts a place at its time's position). Measured
    with the plugin's queue modelled in the watch's tests (standalone build): of 333 outages 33
    deliver scans out of order and 2 set the line one cycle late before the fix (0.70 s, 1.80 m
    instead of 0.60 s, 1.99 m), none after. Needs the transform to arrive while a cycle's loop
    runs; how often that happens in a session is not measured. The package's tests with the fix: 277 tests,
    0 failures in a RoboStack Jazzy environment (not the container).
- A line with lane borrowing on is not tested (no crossing ran with borrowing).
  - Tested 2026-12-22 in the closed loop of `test_run_out.cpp` (the simulator's parameters, an
    11.5 m straight, borrowing as the launch sets it for the hall; RoboStack environment, not the
    container; the collision monitor is not modelled). The requirement holds: while a line is set
    no pass starts and no sample of the outline touches it (`BorrowingOnNoPassStartsWhileTheLineIsSet`;
    with a line only as wide as the own band 12 of its 16 runs fail, and the other four cases do
    not notice that). With scans 0.2 s late, with the walker from the oncoming side, and with the
    default sight the rover waits and drives on after the walker (4 tests, nearest 0.136 m).
  - **FINDING (task 4.7; settled by D7 on 2026-12-28, in the closed loop and in the simulator,
    tasks.md 4.7).** With no oncoming traffic assumed (`borrow_oncoming_speed_mps` 0)
    and scans without latency the rover touches the spec's walker from the right in 22 of 72 runs
    (starts 4.00 / 3.71 / 3.40 m before it: 12 / 8 / 2 of 12 each; nearer: none) and in 5 of 16
    with a box ahead. One run (period 0.05 s, start 3.71 m): line set 0.85 s after the walker
    starts, 2.05 m ahead; the walker enters the band at 1.56 s; line gone at 2.35 s; in that cycle
    the own lane counts as blocked for 1.50 s and a pass starts, base_link 0.85 m before the
    walker; contact at 3.96 s at 0.50 m/s; the walker is across at 4.05 s. Read from the code: the
    stop lines and the costmap hits are one collision test (`frenet_pursuit_controller.cpp:1111-1117`),
    so the time blocked by the line counts toward `confirm_s` (`frenet_pursuit.cpp:648-657`); the
    watch ignores hits inside the band (`run_out_watch.cpp:213`), so the track stops qualifying
    when the walker enters it and the line goes `run_out_hold_s` (0.6 s) later, while the walker
    needs about 2.5 s to cross; then only the walker's cells block, the block is already
    confirmed, and the pass starts at once (`frenet_pursuit.cpp:810-815`). Nothing there knows
    where the walker is heading. Why 0.1 to 0.2 s of scan latency avoids it was not traced. The
    simulator's lines were set 1.75-2.11 m ahead (As built), the failing runs' 2.05-2.12 m: a
    session with `--no-oncoming-traffic` could show it (hypothesis). Nothing was changed for it.
- **False stops.** A standing object whose nearest hit changes as the view changes (a round or
  slanted object) looks like motion. The tests cover a box seen from a moving camera on the
  straight and in a curve; the simulator runs must show laps and the lane-borrow scenarios
  without a run-out stop. A false stop costs time, not safety.
- **The estimate's window against the 2.5 m range.** 0.25 s of track leave about 0.5 m at
  2.0 m/s (the lead's arithmetic). If the model or the simulator shows much less, the options
  are harder braking for a run-out stop or a longer range for the watch; both are outside this
  change's first step.
- **An object that comes in faster than its track forms** (from behind a wall, running): not
  covered; the costmap's stop and the collision monitor remain.
- **The rover's camera**: untested; the watch is off there.

## Open points

- The walker's speed in the scenarios (0.15 m/s) is the lead's scale of 5 km/h. The watch's
  lowest speed (0.06 m/s) is set below it with a margin; no rover measurement stands behind it.
- A caution speed past parked objects (what hides a walker) is not part of this change.
- `crossing_box_behind_parked` still touches the walker in some runs (closed 2026-12-29: run K1
  PASS after the repair of the lost camera frames, 9624f81, and of the single empty NaN ray; that
  these two caused the late runs is a hypothesis, `add-sim-speed-rate-drive` 5.3b). As written: on
  2026-12-13 (lane borrowing off, PX4 Rover Speed Rate, profile `sim`, during known gap 1's
  regression; `log/scenario_checks/oncoming/res_C_crossing_box_behind_parked_1`) the rover came
  to -0.024 m and then backed 0.336 m (act RTF 0.41, story RTF 0.39); the next run passed (0.171 m,
  `res_C_crossing_box_behind_parked_2`). Round 6 had it at valid real-time factors too (-0.0015 m
  and -0.0219 m, `log/scenario_checks/suite6/res_b3_cbp`, `res_b3_cbp2`). Lane borrowing is off in
  that scenario, so the oncoming-traffic rules (add-lane-borrow-pass D20) do not act in it; the
  cause lies with this watch and the stop it sets, not analysed.
