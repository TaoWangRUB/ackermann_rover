# Course lane world: task tracker

Branch: `task/motion-control-tuning` (uncommitted, for review). Builds on
`add-course-localization`. See `design.md` for the decisions and the
measurements.

## 1. Course file

- [x] 1.1 Format 2 in `course_map/course.py`: style, roads, junctions, parking, places, `sim.hall`, `sim.start`; format 1 unchanged.
- [x] 1.2 Course `config/courses/hall.yaml` (loop, cross road, two T-junctions, five bays, twenty markers, hall with pillars and crates, places incl. the check places); demo course moved to `test/fixtures/demo.yaml`.

## 2. Geometry and lane map

- [x] 2.1 `course_map/geometry.py` (pure Python): segments, lanes, T-junction construction, lane graph, bays, places, checks (closure, tangency, radius, clearances, bays, markers), marker visibility rule.
- [x] 2.2 `lane_map.json` (deterministic, no OpenCV or numpy).

## 3. Hall world

- [x] 3.1 `course_map/hall.py`: floor texture (supersampled paint), wall and object textures, OBJ meshes, SDF in the base world's shell, preview.
- [x] 3.2 `generate()` and `course_gen` (`--preview`); `gz sdf -k` valid.
- [x] 3.3 pytest `test/test_course_lanes.py` (worked example, lane graph, radius, clearances, bays, places, check places, `sim.start`, lane map, texture against lane map, world, meshes, determinism, CLI).

## 4. Launch

- [x] 4.1 `robot_bringup.launch.py`: hall world for a course with a hall, `start` (default `sim.start`, `none`), `yaw`; one temporary directory per launch, removed at shutdown and on the next launch.
- [x] 4.2 `gazebo_bringup.launch.py`: `yaw` passed to the spawn (`-Y`).

## 5. Simulation check

- [x] 5.1 `course_sim_check.py` on the hall: sessions start (rest, two_markers, odom_origin, lane_projection, visibility), blind (no_marker, one_then_two), lap (lap, loop_closure), off (off_default against the reference taken before the course map).
- [x] 5.2 Three pictures of the simulated hall (overview, top, rover camera at start).
- [x] 5.3 `--gui` option of the check (off by default): the Gazebo window on a view of the hall; Gazebo on the loopback address (`GZ_IP`), so a Wi-Fi roam does not cut it.
- [x] 5.4 Lap position target of 5 cm: missed in the hall (max 16.4 cm, mean 4.8 cm). Measured cause: RTAB-Map loop closures up to 20 cm off the exact odometry. No setting changed; open (design.md, Measurements).
  - 2026-12-28: met since the painted lines correct the position (archived `add-lane-marking-localization`). Measured on driven laps as the stack's base_link against Gazebo's true one (the runner's `est_along`, `est_across`), markers off, PX4's speed and rate mode, one lap each: at 2 m/s max 0.025 m, 95 % 0.022 m, mean 0.010 m (tree 4d62646, real-time factor 0.49); at 0.30 m/s max 0.032 m, 0.025 m, 0.013 m (2026-12-26, tree a65e570, 0.55). The measure differs from the one above (a driven lap, not 96 `set_pose` steps). Evidence: `artifacts/ai/open-tasks-sim/s2/result_C`, `artifacts/ai/close-open-tasks/final/result_lane_keep_lap` (not in git).
- [x] 5.5 Lane detection in the camera image (next increment; red stop lines are close to the floor in grey level, see design.md).
  - 2026-12-28: done by a later change: `lane_marking_localizer` in `course_map` finds the painted lines in the colour image (archived `2026-12-15-add-lane-marking-localization`).
