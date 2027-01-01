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
- [ ] make-marker-free-start-default 6.2: Ask first. Plain start with a pose file on disk: unknown, lane goal refused; a place given: confirmed. With `course_start:=auto`, switched off and on without being moved: `source=remembered`, then confirmed. With `auto`, switched off, moved (the study's cases: 2.40 m along a straight, turned round, the next bay) and on, standing and disarmed: record what the status says and after how long.

## A short drive towards an obstacle

The three tasks of the three fix changes (2.3, 4.3 and 4.5) could share one drive; they check
different things and stay separate.

- [ ] fix-blind-zone-hold 4.5: Rover: stop before a box nearer than 0.15 m, take it away; NaN regions (black surface, glare) start no run; CPU on the Xavier.
- [ ] fix-collision-monitor-steering 4.3: Rover: one short drive towards an obstacle (stop still works); CPU of the adapter on the Xavier.
- [ ] fix-local-costmap-stale-obstacles 2.3: Rover: one stop before an obstacle that is then taken away (the rover drives on); not yet done.

## Driving a lane course in the real hall

- [ ] add-course-localization 5.5: Real rover: print markers, place them in the hall, measure their course positions, run with `course:=<hall>` (not part of this increment).
  - Note (2026-12-26, `make-marker-free-start-default` design D6): markers are off by default since that change, so this run needs `course_markers:=true` beside `course:=<hall>`. It no longer stands before a first course drive on the rover: the rover starts on the course without markers. The marker path stays for measuring how far the line position is off, for the course check and for the race profile.
- [ ] add-lane-route-following 3.3: Real rover: not tried.
- [ ] add-lane-borrow-pass 8.8: On the rover: the wait, the limit and the lane progress checker with the real stack.
- [ ] add-lane-borrow-pass 10.9: On the rover: lane borrowing is off there; the run-out watch too.

## Measurements of the outline, the steering and the drive

- [ ] add-lane-borrow-pass 6.7: On the rover: the outline measured, the margin, the collision monitor and the behaviours with the polygon (Limits).
- [ ] add-frenet-pursuit-controller 7.1: The real rover: its steering per unit of angular command, dead times and lags must be measured there before `FollowLane` drives it; the simulator's values do not carry over.

Open rover checks of changes that are still active stay in their own `tasks.md`:
add-appliance-mode, add-bay-parking, add-crossing-object-stop, add-global-course-start,
add-sim-speed-rate-drive and keep-marks-beside-rover, under `openspec/changes/`.
