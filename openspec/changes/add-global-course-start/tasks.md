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

- [ ] 2.1 Mapping drive: markers off, start from a place, both lanes of the loop and the cross road, PX4's speed and rate mode, rover profile (0.30 m/s). The position stays confirmed throughout; the database is kept with its hash.
- [ ] 2.2 Alignment from that drive (design D2): fit, residual RMS and maximum, and its error against Gazebo's truth. Repeated from a second mapping drive.
- [ ] 2.3 Cold start, standing: at least 12 poses (both straights in both headings, arcs, cross road, bays), 5 trials each, a fresh RTAB-Map each time. Report per pose: found or not within 60 s, time to the first match, error along, across and in yaw, inside 0.5 m and 25 deg or not, false places.
- [ ] 2.4 Look-alikes: a map of one direction only, the rover facing the other way; and the top and bottom straight mirrored. Report false places separately. Any false place is shown with its images.
- [ ] 2.5 Before the first match: is `map -> odom` sent, with what value, after a clean start and after a session that ended elsewhere? Is `course -> map` there for a place start that the lines confirmed?
- [ ] 2.6 Match while driving: poses not found in 2.3 again with up to 2 m of driving by hand. Report the distance to the first match.
- [ ] 2.7 Load on the laptop: CPU and memory of RTAB-Map mapping, localizing, and both at once, same drive. Real-time factor noted.
- [ ] 2.8 With an odometry drift (`--sim-odom-drift 1.02,0.3`): 2.1 to 2.3 again.
- [ ] 2.10 Real recordings, offline, no rover (added in the lead's review): if the recordings of `docs/architecture/rtabmap_tuning.md:734` or newer ones of the hall are still on the laptop, a database from one and localization on another with the notes' recipe (auto-exposure on both, `RGBD/OptimizeMaxError` 5). Report matches out of updates, the time to the first, and how far consecutive matches disagree with the odometry between them (there is no true pose). If no recording is left: "not run", and 6.1 and 6.2 carry this question.
- [ ] 2.11 Carried cases without a global source, as the baseline this change is measured against (from the carried study, `artifacts/ai/marker-free-start/carried_study/`, which was synthetic): start with `--course-start pose:` at X and the rover at Y for start / check_one_a (2.40 m along), start / check_blind (turned round), park_P1 / park_P2 (next bay), route node 214 / 169 (opposite heading), stop_J2 / goal_cross (0.50 m along, driven off after 3 s); 3 runs each. Report the time to a confirmation, the metres to its take-back, and how far a lane goal sent meanwhile drives before it stops.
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
