# Marker-free start as the default: task tracker

No task arms or moves the real rover. Simulator runs are in PX4's speed and rate mode; each result
names the drive mode and the speed profile. Evidence goes to `artifacts/ai/make-marker-free-start-default/`.

## 1. Before the change

- [x] 1.1 O1 decided: (b), from the carried study (design, Open decisions, O1; `artifacts/ai/marker-free-start/carried_study/`); D1 and the deltas changed for it. O2 and O3 stay as drafted, taken without asking as the options easiest to undo.
- [ ] 1.2 Reference on the unchanged tree: `scripts/check_course_sim.sh` with its `results.json` kept. Cases that already fail are listed by name; none counts against this change later.

## 2. Course without markers (`src/course_map`)

- [ ] 2.1 `course.py`: `markers` absent or with an empty list loads; a list with a bad entry fails as before. Proof: new pytest cases, package tests in the container.
  - 2026-12-22: ran in the RoboStack environment, not the container: course_map 341 tests, 0 failures (`artifacts/ai/marker-free-start/impl/green_course_map_result.txt`); the new cases failed on the unchanged code (`artifacts/ai/marker-free-start/impl/red_course_map.log`).
- [ ] 2.2 `generate.py`: such a course gives a lane map, a route graph and a world without plates, and no marker detection file. Proof: pytest on the hall course with its list emptied, and `gz sdf -k` on the world.
  - 2026-12-22: ran: the pytest (`test_hall_without_markers`, `test_format1_world_without_markers`), passed (`artifacts/ai/marker-free-start/impl/green_course_map.log`); the files of hall, race_original and race_monza are byte for byte as before (`artifacts/ai/marker-free-start/impl/generated_files_unchanged.txt`). Not run: `gz sdf -k` (no Gazebo there).
- [x] 2.3 `course_localizer.cpp`: empty marker lists accepted with `use_markers` false, refused with true. Proof: gtests, one per case.
  - 2026-12-22: ran and passed: `CourseWithoutMarkersStartsFromAPlaceAndTheLinesConfirmIt`, `EmptyMarkerListsAreRefusedWithMarkersInUse`, `HallWithoutMarkersLoadsAndItsMapHasNoPlate` (`artifacts/ai/marker-free-start/impl/green_course_map.log`).
- [x] 2.4 The detail of an unknown position without a prior ends with the ways to give one. Proof: `test_course_localizer_start` gets the case `auto`, no file, markers off; the existing cases pass unchanged.
  - 2026-12-22: ran and passed: `UnknownWithoutMarkersSaysHowToGiveAPosition`; every existing case unchanged and passed (`artifacts/ai/marker-free-start/impl/green_course_map.log`).

## 3. Defaults

- [x] 3.1 `robot_bringup.launch.py`: D1 and D3, help texts and log lines. Proof: a new `src/robot_bringup/test/test_course_start.py` that checks each row of the D1 table, `start:=none`, a course without markers, and that each refused combination of D3 names both arguments.
  - 2026-12-22: ran: `test_course_start.py`, 39 cases, 29 failed on the unchanged launch file (`artifacts/ai/marker-free-start/impl/red_robot_bringup.log`), all pass now (`artifacts/ai/marker-free-start/impl/green_robot_bringup.log`).
- [ ] 3.2 `scripts/start_sim_session.sh`: D2 and D3, header, `session.env`. Proof: `shellcheck`; the sessions of 4.1 to 4.3.
  - 2026-12-22: ran: `shellcheck`, the same findings as before (`artifacts/ai/marker-free-start/impl/shellcheck_before.txt`, `shellcheck_after.txt`), and `src/driving_scenarios/test/test_course_start_options.py` (`artifacts/ai/marker-free-start/impl/green_driving_scenarios.log`). Not run: the sessions of 4.1 to 4.3.
- [ ] 3.3 `course_sim_check.py`: `course_markers:=true` in its four course sessions. Proof: 4.5.
  - 2026-12-22: edited; it byte-compiles (`artifacts/ai/marker-free-start/impl/py_compile.txt`). Not run: 4.5.
- [ ] 3.4 Texts: the note in `ego.js`, the comments listed in the design, `README.md` (a plain session needs no markers; how to give a position on the topic, with the frame). Proof: `ego.test.js` checks that the note does not name markers; the page built and loaded from the running build, with a screenshot of the unknown state.
  - 2026-12-22: ran: the UI tests, 277 of 277 with the new check in `ego.test.js` (`artifacts/ai/marker-free-start/impl/green_ui.log`; it failed before, `artifacts/ai/marker-free-start/impl/red_ui.log`). Not run: the page built and loaded, the screenshot.
  - 2026-12-22: `control_center/ui/dist` rebuilt from the lock file: it differs from the old bundle by the note alone (`artifacts/ai/marker-free-start/impl/ui_dist_compare_r2.txt`, `ui_dist_check_r2.txt`). Not run: the page loaded, the screenshot.

## 4. The simulator

- [ ] 4.1 Plain session: `scripts/start_sim_session.sh` without options ends without `FAILED`; its log says "confirmed by the lane lines (start: place)"; `scripts/sim_doctor.sh` shows no FAIL; RTAB-Map's marker detection is off (`ros2 param get` in the session's environment); no new ERROR lines.
- [ ] 4.2 `--course-markers on`: the log says that two markers were seen; `session.env` has `COURSE_START=markers`; the doctor shows no FAIL.
- [ ] 4.3 The remembered start when asked for: `--course-start auto` with a new pose file path. Unknown, and a lane goal is refused with code 91 to 93; a pose on `/course_localizer/initial_pose` makes it unconfirmed, then confirmed; stop; start again at the same place: `source=remembered`, then confirmed. Record the times. The rover's own default (no start position, a pose file on disk not read) is checked by the launch test of 3.1 with `use_gazebo:=false`.
- [ ] 4.4 `--start-pose-error 0.10,0.08,8` with the default start, five sessions: count confirmed at the right place, confirmed at the wrong place, unknown. Any wrong place is reported to the user before the default is changed.
- [ ] 4.5 `scripts/check_course_sim.sh`: no case fails that passed in 1.2.
- [ ] 4.6 Driving unchanged, `scripts/run_scenario.sh ... --fresh`: `lane_keep_lap` and `goal_refused_unconfirmed` (speed profile rover), `pass_box_on_arc` (speed profile sim), all PASS, and the doctor after them without FAIL or SKIP.

## 5. Specs and hand-over

- [x] 5.1 `openspec validate make-marker-free-start-default --strict` passes.
  - 2026-12-22: ran with openspec 2.4.2: valid (`artifacts/ai/marker-free-start/impl/openspec_validate.txt`).
- [ ] 5.4 The package tests of `course_map`, `robot_bringup` and `driving_scenarios` in the repository's container (AGENTS.md 1 and 2), and the Control Center tests: 0 failures. Everything ticked above ran in a RoboStack environment (OpenCV 4.12, gcc 13.4; `artifacts/ai/ros-env/`), which is not the container; 2.1 names the container and stays open until this has run. (Added in the lead's review, 2026-12-22.)
- [ ] 5.2 `add-course-localization`: the "Course argument" requirement says that marker detection needs `course_markers:=true`; task 5.5 gets the note of D6. Proof: `openspec validate add-course-localization` gives no error.
- [ ] 5.3 An agent that has not seen the work reviews the diff against this list.

## 6. The real rover (ask first, every time; not tested on the rover)

- [ ] 6.1 Ask first. A course file of the real hall without markers, the stack started with `scripts/start_jetson_session.sh --no-activate` or the units, never armed: from a place, is the position confirmed, and how far from the taped place is it? Needs a way to give the rover a course: neither the start scripts nor the units take one today.
- [ ] 6.2 Ask first. Plain start with a pose file on disk: unknown, lane goal refused; a place given: confirmed. With `course_start:=auto`, switched off and on without being moved: `source=remembered`, then confirmed. With `auto`, switched off, moved (the study's cases: 2.40 m along a straight, turned round, the next bay) and on, standing and disarmed: record what the status says and after how long.
