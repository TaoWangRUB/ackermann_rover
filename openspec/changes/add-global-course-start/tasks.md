# Global course start: task tracker

Order: probes (1, 2), the user's decision (3), then the build (4 to 6). Nothing in 4 to 6 starts before
3.1. No probe arms or moves the real rover. Results go to `artifacts/ai/add-global-course-start/`, each
with the command, the drive mode and the speed profile.

## 1. Before the probes

- [x] 1.1 Read the cuVSLAM header at the pinned commit (submodule checked out): can it save a map and localize in one, with what guess? Fill in the table's column with file:line, or strike the option out.
      2026-12-28, read from the code (submodule at v15.0.0, nothing run): it can save a map and localize in
      one (`cuvslam2.h:840`, `:857`), but only round a guess pose, and of two places the one nearer to
      the guess wins (`async_localizer.cpp:402-405`). Struck out as a cold-start source; design.md
      "cuVSLAM, read in the code" and the table's column.
- [x] 1.2 A hall without marker plates (`make-marker-free-start-default` task 2.2). Proof: no `course_marker_` model in the generated world.
      2026-12-28: launch argument `course_marker_plates` (default true) and session option
      `--marker-plates on|off`. Generated worlds, measured: 20 `course_marker_` models by default, 0 with
      the plates off, both valid SDF (`artifacts/ai/open-tasks-sim/wp4/1.2_world_without_plates.txt`).
      No simulator session had run with it at that commit (9b62743). Since then: the mapping
      session of 2026-12-28 12:53 ran with the plates off (`MARKER_PLATES=off` in its `session.env`,
      `artifacts/ai/add-global-course-start/map_hall_a_20261228_125305/mapping/`).
- [ ] 1.3 Session options for a kept database and for localization mode in `scripts/start_sim_session.sh`, off by default; a wipe is never combined with a kept database. Proof: `shellcheck`; a session without them ends without `FAILED`, `scripts/sim_doctor.sh` shows no FAIL and `session.env` differs only in new keys; with them RTAB-Map reports `Mem/IncrementalMemory` false and the kept file.
- [ ] 1.4 The probe script: starts RTAB-Map fresh per trial, records every match (time, matched node, pose, inliers), `map -> odom` and Gazebo's true pose. Proof: its evaluation has a unit test with a made-up trial of a known error.
  - 2026-12-28, after the independent review of 7868f4a: eight defects in the verdicts of `scripts/global_start/` fixed, each with a test that fails without it (`artifacts/ai/open-tasks-sim/wp4c/mutations.txt`; 149 tests pass, 94 before; not in git). Python and unit tests only: no simulator session has run with the changed tool yet. What a verdict means now, where it differs:
    - False places (O3; 2.3, 2.4, 2.6): a false place in any trial is a FAIL, also in a trial that is otherwise not counted (RTAB-Map ended, a correction without a match, the simulator failed). Before: only in valid trials. A PASS still needs 60 valid trials.
    - "Found": the first match within 60 s is inside 0.5 m and 25 deg. Before: a first match at whatever place; that number is now the column "first match anywhere". The bars are unchanged.
    - `moving` (2.6) takes a pose whose trials were all invalid as not found, and refuses the result of a cold run that ended early.
    - `map` (2.1, 2.2) keeps a database only when the session's log shows that RTAB-Map wrote it and ended by itself.
    - `carried` (2.11) counts a run only when the wrong position was given and the scenario was not NOT RUN.
    - A tool that ends without a verdict, and any error of `run.py`, is NOT RUN (exit 3), not PASS or FAIL.
    - The probes' simulator has the sessions' Fast DDS profile (it had none: `course_sim_check` removes it).
    - Left as it is: after Ctrl-C the false places already seen are only in `records.jsonl`; a failed `ros2 param get` reads as FAIL, not NOT RUN.

## 2. Probes in the simulator

- [x] 2.1 Mapping drive: markers off, start from a place, both lanes of the loop and the cross road, PX4's speed and rate mode, rover profile (0.30 m/s). The position stays confirmed throughout; the database is kept with its hash.
  - 2026-12-29: two mapping drives, both refused by the tool, both in PX4's speed and rate mode at the rover profile (0.30 m/s): `map hall_a` (2026-12-28 12:53, tree 7868f4a with uncommitted changes, real-time factor 0.70) and `map hall_b` (2026-12-29 18:00, tree adf590d with uncommitted changes, real-time factor 0.79). Each lost "position confirmed" for 23 samples (1.09 s) at the same place: the stop of act `backward_bottom_straight` (lane goal to `loop/backward` s 2.0; the rover comes to rest at x -0.58 heading west). 5789 of 5812 and 5784 of 5807 samples confirmed; lane deviation at most 0.035 and 0.033 m (limit 0.068). In `hall_a` the loss came while the rover was still braking for that stop (0.04 m/s), before the next goal, and every goal was reached; in `hall_b` the next goal was sent about 0.35 s before the loss, accepted, and aborted with 91 after 0.10 m, so 10 of 11 goals. No alignment was fitted (2.2). Results in `artifacts/ai/add-global-course-start/map_hall_a_20261228_125305/` and `map_hall_b_20261229_180051/`; the databases `hall_a.db` and `hall_b.db` are kept without a `.json`, no probe takes them.
    - The cause, measured in `hall_b` with the three status topics recorded beside the drive (`artifacts/ai/open-tasks-sim/s7/bag_map_hall_b/`, as text in `s7/status_dump.txt`; one drive recorded): the lane localizer refused 18 of the 1375 frames in the recording, every one with "correction above 0.150 m" (its `max_correction_m`). In 15 of them the correction is along the lane only (0.15 to 0.46 m, across at most 3 mm) while the fit's own sigma along is 0.5 m, that is, the fit says itself that it does not see where it is along the lane: 4 frames in a row at x -2.12 to -1.91 heading east at 0.30 m/s, 10 around the stop at x -0.52 to -0.59 heading west, 1 there on the next pass at 0.30 m/s. The other 3: 2 in J2 across the lane, 1 at x -0.84. All 16 outside J2 came from the localizer's search (mode acquisition, 3 grid poses, 1 refined): the 0.15 to 0.46 m arose while that one pose was refined, not from a far start pose. The stop of s 2.0 lies inside the second stretch: five frames in a row were refused there, and five is the course localizer's limit ("the last 5 lane frames gave no accepted lane pose"). The rover's pitch was 0.00 deg throughout, so braking is not the cause.
    - After the state came back, the course position was off along the lane by up to 0.170 m (`hall_a` 0.076 m) and back below 0.02 m after 0.58 m (0.28 m) of driving; before the loss at most 0.037 m (0.035 m). Across at most 0.009 m in both drives.
    - Not shown: why the lane fit lies 0.15 to 0.46 m off along the lane in these stretches. Read from the course file and the code: in both stretches the only paint the fit can use to fix the place along the lane (the start of the arc, the start of the junction) lies about 2 m ahead; the centre line's dashes (0.20 m paint, 0.20 m gap) are in view too, but the fit takes a point's distance across its line only, so their ends tell it nothing. That this is the reason is a hypothesis. A run with `--lane-frame-dump` and the replay of its frames would show it. Nothing in the lane localizer was changed: it is the real rover's localizer too. Shown is one stopping place in two drives; that a lane goal ending in any such stretch loses the state the same way is a hypothesis (standing at `start`, with the same sigma along of 0.5 m, no frame was refused). The question is task 2.12.
    - The margin while driving is thin as well: in `hall_b` four frames in a row were refused at 0.30 m/s in the first stretch (x -2.12 to -1.91), and five lose the state. The changed route still passes there, so a later mapping drive can fail at that place.
    - The route was changed for a third drive: that one stop is at s 1.0 (x -1.5) instead of s 2.0, where act `backward_lap_closed` stopped in both drives with the state kept (in `hall_b`, the one recorded, without a refused frame). The condition "confirmed throughout" is unchanged; `scripts/tests/global_start` 148 passed, 1 skipped.
  - 2026-12-29, the third drive, done: `map hall_c` (18:25, tree effd5da with the changed route uncommitted, PX4's speed and rate mode, rover profile, real-time factor 0.74, the doctor without FAIL): PASS. All 11 goals reached, 5813 of 5813 samples confirmed, lane deviation at most 0.034 m (limit 0.068), p95 0.009 m. Kept: `.rtabmap/kept/hall_c.db`, SHA-256 `f20c375e1a3f35f5b2b4c125f76cef19389337b4ae86be4dc8dcf511a1515e70`, with `hall_c.json`. Results in `artifacts/ai/add-global-course-start/map_hall_c_20261229_182526/`. One drive. The recording beside it (`artifacts/ai/open-tasks-sim/s7/status_dump_c.txt`) has the same stretches again, with the rover passing them at 0.30 m/s: 6 of the 1330 frames in the recording refused (2 at x -2.07 and -1.91 heading east, 2 in J2, 1 at x -0.59 heading west on each of the two passes), never two in a row. So the state was lost in the two drives that stopped in the stretch and kept in the one that drove through it.
- [ ] 2.2 Alignment from that drive (design D2): fit, residual RMS and maximum, and its error against Gazebo's truth. Repeated from a second mapping drive.
  - 2026-12-29, from the first drive that counts (`hall_c`, see 2.1): course from map x -2.295 m, y -2.212 m, yaw 0.137 deg, fitted on 245 of 246 nodes; residual RMS 0.021 m, maximum 0.061 m; against Gazebo's truth at the nodes: position RMS 0.020 m, maximum 0.061 m (node 328), yaw RMS 0.18 deg, maximum 0.64 deg; against a fit on the true positions: 0.002 m at the middle of the map, 0.146 deg. The tool's bar for the probes is half of theirs (0.25 m, 12.5 deg): met. Open: the same from a second mapping drive.
- [ ] 2.3 Cold start, standing: at least 12 poses (both straights in both headings, arcs, cross road, bays), 5 trials each, a fresh RTAB-Map each time. Report per pose: found or not within 60 s, time to the first match, error along, across and in yaw, inside 0.5 m and 25 deg or not, false places.
- [ ] 2.4 Look-alikes: a map of one direction only, the rover facing the other way; and the top and bottom straight mirrored. Report false places separately. Any false place is shown with its images.
- [ ] 2.5 Before the first match: is `map -> odom` sent, with what value, after a clean start and after a session that ended elsewhere? Is `course -> map` there for a place start that the lines confirmed?
- [ ] 2.6 Match while driving: poses not found in 2.3 again with up to 2 m of driving by hand. Report the distance to the first match.
- [ ] 2.7 Load on the laptop: CPU and memory of RTAB-Map mapping, localizing, and both at once, same drive. Real-time factor noted.
- [ ] 2.8 With an odometry drift (`--sim-odom-drift 1.02,0.3`): 2.1 to 2.3 again.
- [ ] 2.10 Real recordings, offline, no rover (added in the lead's review): if the recordings of `docs/architecture/rtabmap_tuning.md:734` or newer ones of the hall are still on the laptop, a database from one and localization on another with the notes' recipe (auto-exposure on both, `RGBD/OptimizeMaxError` 5). Report matches out of updates, the time to the first, and how far consecutive matches disagree with the odometry between them (there is no true pose). If no recording is left: "not run", and 6.1 and 6.2 carry this question.
- [ ] 2.11 Carried cases without a global source, as the baseline this change is measured against (from the carried study, `artifacts/ai/marker-free-start/carried_study/`, which was synthetic): start with `--course-start pose:` at X and the rover at Y for start / check_one_a (2.40 m along), start / check_blind (turned round), park_P1 / park_P2 (next bay), route node 214 / 169 (opposite heading), stop_J2 / goal_cross (0.50 m along, driven off after 3 s); 3 runs each. Report the time to a confirmation, the metres to its take-back, and how far a lane goal sent meanwhile drives before it stops.
- [ ] 2.12 (added 2026-12-29, from 2.1) A rover that stops where the lane fit cannot fix its place along the lane loses "position confirmed" for about a second, and a lane goal under way then is aborted with 91: the cause in the lane localizer (why the fit lies 0.15 to 0.46 m off along the lane there, from a frame dump and its replay), whether other stopping places do the same, and what follows for a start from a global position. The lane localizer is the real rover's: a change to it is its own decision. Evidence so far under 2.1; add-sim-speed-rate-drive 5.3d may be the same loss.
- [ ] 2.9 Only if O1 asks for it, or 2.3 or 2.4 miss the bar: the same poses with AMCL on the simulated `/rplidar/scan` and a grid from 2.1, same report.

## 3. Decision

- [ ] 3.1 The results in design.md, with what they do not show. The user decides O1 to O6, or stops the change here. "Not good enough" is a valid end.
- [ ] 3.2 N, the sigmas and the limits taken from 2.2 to 2.4 with the reasoning; the `slam` delta and the changed "Course position states" requirement written; `openspec validate add-global-course-start --strict` passes.

## 4. Build

- [ ] 4.1 Alignment file: write, read, checks (course, lane map hash, database identity). Proof: gtests, a mismatch of each kind refused; package tests in the container.
- [ ] 4.2 The gate (design D1), its logic without ROS types. Proof: gtests for each row of its table, one false position among good ones, a carried rover, a source that falls silent.
- [ ] 4.3 RTAB-Map as O2 says; a saved map has its own path that no default wipes. Proof: a launch test, and a session that ends without `FAILED` with no FAIL in the doctor.
- [ ] 4.4 Launch argument, off by default. Proof: a launch test that the default gives the same nodes and parameters as before.

## 5. Proof in the simulator (PX4's speed and rate mode)

- [ ] 5.1 Cold start: no pose file, no place, at the poses of 2.3: ends confirmed at the right place, or not confirmed. Never confirmed at a wrong place. Counts per pose.
- [ ] 5.2 Carried: spawned at one straight, `--course-start place:` on the other, standing: the wrong confirmation is taken back; time and what the status said.
- [ ] 5.3 Not disturbed: `scripts/run_scenario.sh lane_keep_lap` (speed profile rover) and `pass_box_on_arc` (speed profile sim) with the option on: PASS, and no confirmation taken back.
- [ ] 5.4 Option off: the same two scenarios PASS, the doctor shows no FAIL.
- [ ] 5.5 An agent that has not seen the work reviews the diff against this list.

## 6. The real rover (ask first, every time; not tested on the rover)

- [ ] 6.1 Ask first. A mapping drive in the real hall, by hand, database kept under its own path.
- [ ] 6.2 Ask first. Standing, not armed (`--no-activate`): 2.3 at taped places, on the same day and on another day. CPU, memory and temperature of the Jetson with the choice of O2.
- [ ] 6.3 Ask first. Carried while switched off, to a look-alike place.
