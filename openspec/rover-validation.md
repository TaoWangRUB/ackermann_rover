# Checks on the real rover that finished changes still owe

Every feature named here is proven in the simulator only: **not tested on the rover**. Each entry
names the change and the task it came from; the change's proposal, design and tasks are under
`openspec/changes/archive/`, and a reference in an entry such as "design D9", "(Limits)" or
"(Risks)" means that change's `design.md`. The text and notes of each task are as they stood there.

Anything that arms the rover, moves it or drives its actuators is asked first, every time (the rule
is in [`CLAUDE.md`](../CLAUDE.md)).

## Standing, not armed

6.1 also needs desk work first: its text says that neither the start scripts nor the units can
give the rover a course today.

- [ ] make-marker-free-start-default 6.1: Ask first. A course file of the real hall without markers, the stack started with `scripts/start_jetson_session.sh --no-activate --t265-odom` or the units, never armed: from a place, is the position confirmed, and how far from the taped place is it? Needs a way to give the rover a course: neither the start scripts nor the units take one today.
  - 2027-01-02, open, needs the rover: shown so far in the simulator only, where a start at a place is confirmed by the lane lines (that change's tasks 4.1 and 4.4). Next step at the rover, once the desk work above is done (a way to give the rover a course, and a course file of the real hall): stand the rover on a taped place, not armed, started with the course and that place; passes when the position is confirmed and its distance from the tape is written here.
- [ ] make-marker-free-start-default 6.2: Ask first. Plain start with a pose file on disk: unknown, lane goal refused; a place given: confirmed. With `course_start:=auto`, switched off and on without being moved: `source=remembered`, then confirmed. With `auto`, switched off, moved (the study's cases: 2.40 m along a straight, turned round, the next bay) and on, standing and disarmed: record what the status says and after how long.
  - 2027-01-02, open, needs the rover: shown so far in the simulator (that change's task 4.3: unknown and a lane goal refused, confirmed after a given pose, then remembered and confirmed). Next step at the rover, with the course setting of 6.1: run the starts named above, standing and not armed; passes when the plain start, the given place and the remembered start behave as the task says, and the status and the time to it are written here for each of the three moved cases.
- [ ] add-crossing-object-stop 4.8: Before `run_out_watch` is switched on at a rover. (1) Record the `/scan` that the rover makes from the raw depth, standing and disarmed, with the ranges kept: the lengths of the runs of rays without a value (NaN), and the scan rate. Two or more NaN rays in a row count as something that hides, so open space given as NaN gives no stop line. The numbers on record (about 38 % NaN) are from the aligned-depth scan, which the rover no longer uses. (2) Set `run_out_window_s` to the measured rate. A line needs 6 scans within that window (0.35 s by default), so a mean scan period of 70 ms or less with no jitter. The rover's `/scan` ran at 14.3 to 14.6 Hz (measured 2026-12-18), which is at that edge; that the watch would then rarely set a line is read from the code, not run. (3) Run a closed loop with a crossing object at the goal, in the simulator or in the package's closed-loop test model: no such run exists (design, D7 "Limits").
  - 2027-01-02, open, needs the rover: this change is under `openspec/changes/archive/2027-01-02-add-crossing-object-stop/`; what its task 4.8 found is recorded there as limits. Shown so far: the watch in the package's closed-loop model and in the simulator only; the rover's own NaN runs are not measured. Next step at the rover, part (1): one minute of `/scan` recorded, standing and not armed on the floor with open space ahead; passes when the lengths of the NaN runs and the scan rate are written here. Parts (2) and (3) need no rover.

## A short drive towards an obstacle

The three tasks of the three fix changes (2.3, 4.3 and 4.5) could share one drive; they check
different things and stay separate.

- [ ] fix-blind-zone-hold 4.5: Rover: stop before a box nearer than 0.15 m, take it away; NaN regions (black surface, glare) start no run; CPU on the Xavier.
  - 2027-01-02, open, needs the rover: shown so far in the simulator. On arcanine on 2026-12-17, in a dark room and before the scan fix of that evening (399ab4c), the hold made marks 0.4 to 0.5 m ahead where nothing stood (4303 hold starts in the drive) and was switched off there at run time (`log/ghost_obstacles/`, not in git); not measured again since. Next step at the rover: standing and not armed, slide a box from 0.5 m to about 0.1 m from the camera and take it away within 30 s, then hold a black cloth and a shiny surface in front of the camera in normal and in dim light; passes when the box stays on the Ego view and its mark goes after it is taken away, no "holding" line and no new mark comes from the two surfaces, and the CPU of the hold's node is written here. The drive part (the rover goes on after the box is gone) fits the drive of CM 4.3 (arming and driving: ask first).
- [ ] fix-collision-monitor-steering 4.3: Rover: one short drive towards an obstacle (stop still works); CPU of the adapter on the Xavier.
  - 2027-01-02, open, needs the rover: shown so far in the simulator. Next step at the rover (arming and driving: ask first): send a goal 2 to 3 m ahead and slide a box into the path with a stick while the rover drives; passes when it stops without touching the box, and the CPU of the adapter is written here.
- [ ] fix-local-costmap-stale-obstacles 2.3: Rover: one stop before an obstacle that is then taken away (the rover drives on); not yet done.
  - 2027-01-02, open, needs the rover: shown so far in the simulator. Next step at the rover (the same drive as the collision monitor's above; ask first): after that stop take the box away; passes when the rover drives on without a costmap cleared by hand (a goal that has ended meanwhile is sent again and must not plan round the empty place).

## Driving a lane course in the real hall

- [ ] add-course-localization 5.5: Real rover: print markers, place them in the hall, measure their course positions, run with `course:=<hall>` (not part of this increment).
  - Note (2026-12-26, `make-marker-free-start-default` design D6): markers are off by default since that change, so this run needs `course_markers:=true` beside `course:=<hall>`. It no longer stands before a first course drive on the rover: the rover starts on the course without markers. The marker path stays for measuring how far the line position is off, for the course check and for the race profile.
  - 2027-01-02, open, needs the rover: shown so far in the simulator. Next step at the rover, with the course setting of `make-marker-free-start-default` 6.1: markers (0.20 m) printed, fixed in the hall and their course positions measured, the rover standing and not armed, started with the course and `course_markers:=true`; passes when the position is confirmed from the markers and its distance from a taped place is written here.
- [ ] add-lane-route-following 3.3: Real rover: not tried.
  - 2027-01-02, open, needs the rover: shown so far in the simulator. Next step at the rover (arming and driving: ask first; after the course setting above and `add-frenet-pursuit-controller` 7.1): on a taped course in the hall, position confirmed, one lane goal past a junction; passes when the rover follows the lanes in their driving direction and reaches the goal.
- [ ] add-lane-borrow-pass 8.8: On the rover: the wait, the limit and the lane progress checker with the real stack.
  - 2027-01-02, open, needs the rover: shown so far in the simulator. Next step at the rover (arming and driving: ask first): on the lane course, started with `lane_borrow:=true`, a box in each lane and a lane goal beyond them; passes when the rover stops about 0.85 m before the box (`borrow_wait_gap_m`), Nav2 does not give the goal up while it waits, it drives on when the box is taken away, and a second blocked wait of 120 s (`borrow_wait_limit_s`) ends the goal saying that the lane has been blocked.
- [x] add-lane-borrow-pass 10.9: On the rover: lane borrowing is off there; the run-out watch too.
  - 2027-01-02, closed as a record, not a check: the task states two settings, both read from the code, nothing seen on a rover. Lane borrowing is off by default (`lane_borrow` is `false` in `robot_bringup.launch.py`), and the rover's boot units pass no course, so `FollowLane` is not loaded there. The run-out watch is off by default (`run_out_watch` is `false` in `follow_lane.yaml` and in the race profile) and on only in the simulator's speed profile (`nav2_params_sim_speed.yaml`). Switching either on at a rover takes a check of its own: 8.8 above for lane borrowing, `add-crossing-object-stop` 4.8 below for the watch.

## Measurements of the outline, the steering and the drive

- [ ] add-lane-borrow-pass 6.7: On the rover: the outline measured, the margin, the collision monitor and the behaviours with the polygon (Limits).
  - 2027-01-02, open, needs the rover: shown so far: the width over the tyres, 0.215 m, measured on arcanine on 2026-12-17, and a half width of 0.108 m in the model and the costmaps since 6bbf2b8; the reach to the front (0.237 m) and to the rear (0.066 m) are the model's figures. Next step at the rover: not armed, measure with a tape from the middle of the rear axle to the nose, to the tail and to each outer tyre, also with the wheels at full lock; passes when nothing reaches further than the model's figure plus the 0.05 m margin, and the figures are written here. The collision monitor and the behaviours with the polygon then need one stop and one back-up at a box without touching it (arming and driving: ask first).
- [ ] add-frenet-pursuit-controller 7.1: The real rover: its steering per unit of angular command, dead times and lags must be measured there before `FollowLane` drives it; the simulator's values do not carry over.
  - 2027-01-02, open, needs the rover: shown so far: on 2026-12-04 the motor started at 1600 us forward and 1400 us reverse (`src/px4_bringup/config/px4_bridge.yaml`); no wheel angle per command, dead time or lag has been measured. Next step at the rover (arming: ask first): wheels off the ground, set the page's steering slider to a quarter, a half and full on each side and photograph the front wheels from above; passes when the wheel angle per command is written here. The dead times and lags then need recorded speed and steering steps on the floor (driving: ask first).

Open rover checks of changes that are still active stay in their own `tasks.md`:
add-appliance-mode, add-sim-speed-rate-drive and keep-marks-beside-rover, under `openspec/changes/`.
add-bay-parking has no open rover check. The one add-crossing-object-stop owes is listed above (4.8).

add-global-course-start was stopped on 2027-01-02 by decision and is not built: its rover checks (6.1 a
mapping drive in the real hall, 6.2 a standing start at taped places, 6.3 carried while switched off) are
closed as not done. A rover step for it comes back only if the change is taken up again: a mapping drive
and a standing match in the real room, on another day than the mapping. That step needs no build; the
change's two other conditions for being taken up are a course confirmed on the rover (6.1 of
make-marker-free-start-default, above) and a way for a standing rover to get a second match.
