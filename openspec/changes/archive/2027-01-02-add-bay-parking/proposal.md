## Why

A goal in a parking bay does not park the rover. Both parking scenarios of the suite
(`park_nose_in`, `park_parallel`) end with the rover standing on the lane beside the bay while
Nav2 reports the goal as reached (simulator, 2026-12-10: 0.39 m and 90 deg from the target in
bay A2). Read from the code: a session with a course drives every NavigateToPose goal with the
lane tree, the route graph holds lanes and junction connectors only, the lane controller
FollowLane drives forward only, and the controller's goal checker judges the end of the lane
path, not the goal. Nothing in the stack can leave the lane, reverse into a bay, or say that
the bay was not reached.

## What Changes

The list below is the proposal as made. As built it differs (design "As built"; tasks.md 2.1,
3.1, 4.2): the manoeuvre is planned by the package's own geometric generator (`planBayPath`),
not by SmacPlannerHybrid, and there are no planners `ParkForward` and `ParkReverse`; there are no
nodes `BayAt` and `PathInZone`; `BayGoal` computes the hand-over pose, and `course_map` writes no
`handover`, `exit`, `zone` or `room` into `lane_map.json`.

- **A goal in a bay becomes a parking goal.** A goal whose position lies inside a bay of the
  course's lane map is parked at that bay's pose from the map. Any other goal is a lane goal
  as today.
- **Two phases, as in Autoware and Apollo** (design, survey): the existing lane stack drives
  the route to a hand-over point on the lane (before a perpendicular bay, past a parallel
  bay) and stops; then a free-space manoeuvre is planned once and driven into the bay. Nose
  in for perpendicular bays (forward only; since 2026-12-19 one reverse arc first where that does not keep the margin, design D3), reverse for parallel bays.
- **Reused Nav2 parts**: SmacPlannerHybrid (Dubins and Reeds-Shepp instances) plans the
  manoeuvre on the global costmap, Regulated Pure Pursuit with `allow_reversing` drives it at
  0.30 m/s with its costmap collision check, the velocity smoother and the collision monitor
  stay in the command path. No new planner and no new controller.
- **New code, small**: three behaviour tree nodes in the existing lane node library
  (`BayAt`: which bay a pose is in; `PathInZone`: the planned manoeuvre stays on the own lane
  and the bay; `ParkedInBay`: the rover's own pose against the bay pose with the bay's
  tolerances), four values per bay in the lane map (hand-over pose, exit pose, zone, room),
  one tree file, one parameter overlay.
- **The goal succeeds only in the bay.** After the manoeuvre the stack's own pose is judged
  against the bay pose (room of the bay less 0.03 m, heading 0.20 rad). Outside: one more
  attempt, then the goal fails with error code 95 and the measured error as its message.
- **Leaving a bay** uses the same parts in the other order (manoeuvre to an exit pose on the
  lane, then the lane tree). Without it the rover could not take a goal after parking.
- **Off by default.** `bay_parking:=false` in `nav2_bringup.launch.py` and
  `robot_bringup.launch.py`: the same tree and parameters as today. On only in a simulator
  session started with `--bay-parking` (a scenario asks for it with `session: bay_parking`).
  The launch refuses it with `drive_mode:=manual` (the rover's RoverManual).
- **Tests**: unit tests of the three nodes and the lane map values, launch tests (off = as
  before), the two parking scenarios with their limits unchanged, and four new scenarios
  (occupied bay, parking beside parked boxes nose in and parallel, park and leave).

Not in this change: finding a bay from its painted lines or from parked vehicles (the bay
comes from the course map), choosing another bay when the goal bay is occupied, backing into
a perpendicular bay, a rear range sensor, the real rover.

## Impact

- `src/course_map`: `geometry.py` writes `handover`, `exit`, `zone` and `room` for every bay
  into `lane_map.json`; two style values for the hand-over distances; tests.
- `src/ackermann_nav2_bringup`: three behaviour tree nodes and their tests; the tree
  `navigate_to_pose_on_lanes_parking_reversible.xml`; `config/nav2_params_bay_parking.yaml`
  (planners `ParkForward` and `ParkReverse`, controller `ParkPath`, `park_goal_checker`);
  `nav2_bringup.launch.py` (argument `bay_parking`, the overlay, the tree choice, the tree
  copies for FollowLane); launch tests.
- `src/robot_bringup`: the argument `bay_parking` passed on.
- `scripts/start_sim_session.sh`, `scripts/run_scenario.sh`: `--bay-parking`, `BAY_PARKING`
  in `session.env`, the session fit.
- `src/driving_scenarios`: the `session: bay_parking` key; the runner's lane guard (0.30 m
  from every lane centre) does not apply inside the zone of the bay the rover parks in or
  leaves; headers of the two parking scenarios; four new scenarios; README.
- Spec: `navigation`.
- The real rover: nothing changes. Simulator only until tested on the rover (design, D10).
