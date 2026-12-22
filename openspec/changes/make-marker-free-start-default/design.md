## Context

Marks used here: **measured** (where), **code** (read at 72dbfa3), **hypothesis**. The archived change
`2026-12-15-add-marker-free-course-start` is called "the start design" below.

### Today, from the code

| Bring-up | First position | Source |
|---|---|---|
| nothing given | marker fit; two markers needed | `robot_bringup.launch.py:409-411`, `:417-419` |
| `course_start:=auto`, file valid | the pose file, unconfirmed until the lines back it | `course_localizer.cpp:551-558` |
| `auto`, no valid file, markers on | unknown, "waiting for markers" | `course_localizer.cpp:559-560` |
| `auto`, no valid file, markers off | unknown, "no remembered pose: <why>" | `course_localizer.cpp:561-563` |
| `course_markers:=false` alone | unknown, "no position source: use_markers is false" | `course_localizer.cpp:564-566` |

So switching off the markers alone gives a rover that never knows where it is: the start mode has to
change with them.

While unknown, no `course -> map` is sent, and lane goals are refused by the guard
(`openspec/specs/navigation/spec.md:75-80`). The start design still lists "Nav2 accepts goals while
the position is unconfirmed" as an open point (its line 1049). That is out of date.

What an operator can do today when the position is unknown:

- start again with `course_start:=place:<name>` or `pose:<x>,<y>,<yaw_deg>`;
- publish a pose in the course frame on `/course_localizer/initial_pose`
  (`course_localizer.cpp:464`, `:708-724`). Other frames are ignored (`:710-713`);
- in the simulator, a scenario's `set_position` (`src/driving_scenarios/README.md:241`).

The Control Center has no way: its command list has no pose or place command
(`control_center/proto/rover_health.proto:343-358`). RViz's pose tool publishes on `initialpose`
(`src/robot_bringup/rviz/robot.rviz:759`), which the localizer does not listen to.

### What pins today's default

| Where | What it pins | What happens to it |
|---|---|---|
| `src/robot_bringup/launch/robot_bringup.launch.py:409-416` | `course_start` = `markers`, help text | D1 |
| same, `:417-424` | `course_markers` = `true` | D1 |
| same, `:576` | an empty `course_start` is read as `markers` | D1 |
| same, `:670-672` | "marker free" when a mode or `use_markers` is set; picks the marker or the empty RTAB-Map file | logic stays, inputs change |
| same, `:680-681` | log line: without RTAB-Map "no landmarks: the position stays unknown" | reworded |
| same, `:735-738` | `course_markers_first_only` accepted without looking at `course_markers` | D3 |
| same, `:764-765` | log line "the course position from the markers alone" | only with markers on |
| `scripts/start_sim_session.sh:10`, `:26-30` | `--lane-markings false` described as "from markers only" | D3, text |
| same, `:84-91` | help: defaults `markers` and on | D2 |
| same, `:263-264` | `COURSE_START=""`, `COURSE_MARKERS="on"` | D2 |
| same, `:674-681` | passes `course_markers` only when it is off | **would break** `--course-markers on`; D2 |
| same, `:1096`, `:1113-1117` | the report "two markers seen" | only with a marker start |
| same, `:1145-1146` | `session.env` says `markers` when nothing was given | D2 |
| `src/course_map/scripts/course_sim_check.py:831`, `:989`, `:1083`, `:1256` | four sessions start with `course:=` alone and check marker fits | **would fail**; D4 |
| `src/course_map/course_map/course.py:376-393` | a course must have a non-empty marker list | D5 |
| `src/course_map/src/course_localizer.cpp:320-324` | throws on empty `marker_ids`, also with `use_markers` false | D5 |
| `src/course_map/src/course_localizer.cpp:444`, `:460` | the node's own defaults: `markers`, `true` | kept, D1 |
| `src/course_map/test/test_course_localizer_start.cpp:315-327` | the marker mode "as before" | kept: it names both parameters |
| same, `:764-771` | `auto` with and without a file, markers in use | kept, a case with markers off is added |
| `src/course_map/test/test_course_localizer_params.cpp:162` | the generated marker ids are not empty | kept for the hall |
| `openspec/specs/robot-bringup/spec.md:81-98` | the defaults and "With none of them given the bringup SHALL be as before" | delta in this change |
| `openspec/specs/robot-bringup/spec.md:74-79` | the marker test settings | delta in this change (D3) |
| `openspec/specs/course-localization/spec.md:109-110` | the node's default `markers` | kept, D1 |
| `openspec/changes/add-course-localization/specs/robot-bringup/spec.md` (Course argument) | "With a course it SHALL [...] add the marker detection settings to RTAB-Map" | open change, not in the main specs: its text is edited in task 5.2 |
| `openspec/changes/add-course-localization/tasks.md:34` | task 5.5, printed markers on the rover | D6 |
| `control_center/ui/src/ego.js:1421` | the note to look for markers | D7 |
| `control_center/tests/ego_samples.py:209`, both `rover_health.proto` (`control_center/proto/`: `:265`, `src/rover_monitor/proto/`: `:263`), `src/rover_monitor/msg/EgoState.msg:68`, `src/rover_monitor/config/rover_monitor.yaml:133-134`, `src/rover_monitor/src/ego_probe.cpp:624-625` | comments: "until the rover has seen enough markers" | comments |
| `README.md:351-352` | a session by hand, no options | one sentence added |

Found while implementing (2026-12-22), not in the table above: `src/course_map/course_map/geometry.py`
(`_check_markers`, and `markers` in the lane map), `semantic_map.py` (`course_outlines`) and
`generate.py` (`localizer_params`, the marker detection file) read the marker section and needed D5;
`control_center/cc/ego.py` and `src/robot_bringup/package.xml` carry the same kind of comment;
`control_center/ui/dist` is the tracked build of the page, which `Dockerfile.prebuilt` serves, and has
to be rebuilt for D7; `src/course_map/test/test_course_localizer_start.cpp:429`
(`InitialPoseSetsAPrior`) pins "use_markers is false" in the detail and is kept. New test files:
`src/robot_bringup/test/test_course_start.py` (registered in its `CMakeLists.txt`) and
`src/driving_scenarios/test/test_course_start_options.py`.

No launch test asserts the default: `src/robot_bringup/test/` holds two files, and the default test
in `test_nav2_speed_params.py:76-83` covers the race arguments only. `check_course_sim.sh` with its
case `off_default` starts no course (`course_sim_check.py:1205`) and is not touched. Nothing under
`docs/` names `course_start` or `course_markers` (searched with `git grep`).

## Goals / Non-Goals

Goals: `course:=<name>` alone needs no markers; the marker path works as before when asked for; an
unknown position tells the operator what to do.

Non-goals: a position without any prior (`add-global-course-start`); deleting marker code; other
thresholds in the localizer or the lane node; the race profile (O3).

## Decisions

### D1. The launch decides, the node's defaults stay

`course_markers` defaults to `false`. `course_start` defaults to empty, which is resolved in
`_course_start`:

| `course_markers` | simulation | rover |
|---|---|---|
| `false` | `place:<the place the rover is spawned at>` | none: unknown until a place or a pose is given |
| `true` | `markers` | `markers` |

- *Simulation: the spawn place, not `auto`.* `_start_pose` already resolves it (`:545-568`, `start`
  or the course's `sim.start`). `auto` would read `~/.ros/course_map/<course>.pose.yaml`
  (`:602-605`), which an earlier session may have written at another place: every such start would be
  a carried rover. With `start:=none`, or a course without `sim.start`, there is no place; the
  position is then unknown and the log says so.
- *Rover: no start position, not `auto`* (O1, decided from the carried study below). The launch
  passes `use_markers` false and no start mode, pose or pose file, which the node reports as unknown
  with "no position source" (`course_localizer.cpp:564-566`); D7 adds how to give one.
  `course_start:=auto` and `remembered` work as before when asked for, and the pose file is still
  written by a session that was given one, never read without being asked.
- *The node keeps `markers` / `true`.* The launch passes both explicitly, and the node's tests for
  the marker mode stay as they are.

Side effect: `course_start:=place:<name>` alone had markers in use, so a marker fit could replace the
unconfirmed place. Now it needs `course_markers:=true` for that.

Rejected: only `course_start:=auto` with markers left on. A rover that sees no marker would still say
"waiting for markers".

### D2. The start script follows the launch

`--course-markers` defaults to `off`, and the script always passes `course_markers:=` (today only for
`off`, `:678`). Without `--course-start` it passes nothing, so there is one rule, in the launch;
`session.env` gets the resolved value (`place:<P>`, or `markers`). `--race-speed` implies
`--course-markers on` unless the option is given, because the race profile uses marker pairs to
correct the position along the lane (`openspec/specs/course-lane-world/spec.md:68-86`). So a race
session by hand stays as it is (O3).

### D3. Marker options need markers

`course_start:=markers`, `course_markers_first_only:=true` and a `course_marker_survey_error` with
`course_markers:=false` stop the launch with a message that names both arguments. The same holds for
the script's options. Today the launch accepts them: the first leaves the position unknown, the other two have no
effect. `lane_markings:=false`
without markers stays allowed and is logged as "can never be confirmed" (`:766-774`).

### D4. The course check asks for markers

`course_sim_check.py` passes `course_markers:=true` in its four course sessions. It is the check of
the marker path; its limits do not change.

### D5. A course without markers

`markers` may be absent or its `list` empty. The generator then writes no plates and no marker
detection file, the localizer accepts empty lists when `use_markers` is false, and
`course_markers:=true` on such a course is an error.

This is needed on a real floor, not only tidier: the lane node leaves out floor points that a marker
plate of the semantic map would hide (`openspec/specs/course-localization/spec.md`, "Lane marking
detection and line fit"). Invented markers in the file of a hall that has none would hide real lines.

### D6. The marker path and task 5.5 of `add-course-localization`

Nothing is deleted. The marker path is opt-in for measuring how far the line position is off, for
the course check and for the race profile. Task 5.5 stays open and gets the note that it needs
`course_markers:=true` and no longer stands before a first course drive on the rover.

### D7. Unknown says what to do

With markers not in use, the detail of an unknown position without a prior ends with the ways out:
a place or pose at the start, or a pose on `/course_localizer/initial_pose`. It keeps its beginnings
("no remembered pose", "no position source: use_markers is false"), which tests and the refused
goal's `error_msg` use. With markers in use the details ("waiting for markers") do not change: in
the marker-only mode without lane poses nothing listens on the initial pose topic (the subscription
is made in `start_filter_mode`, `course_localizer.cpp`), so the advice would be false there. The Control Center's note
says the same and does not name markers. The page gets its position from TF only
(`ego_probe.cpp:628-634`), so it does not tell unconfirmed from confirmed. That is so today and is
not changed here.

## Risks / Trade-offs

- **Carried while switched off (O1).** Start design, run R4: confirmed after 1.4 s, standing, 4.0 m
  off; driven 0.43 m; unconfirmed; unknown 20 s later. In the replay it took 0.83 m. A lane goal sent
  while it stands passes the guard. A carried rover whose view does not look alike goes to unknown
  after 20 s (run R3). The file is removed when the odometry leaves the place by 5 cm or 3 deg
  (start design, D5), but odometry sees nothing while switched off. The carried study (O1) put
  numbers on this, and it is why the remembered start is not the rover's default. It remains a risk
  of `course_start:=auto` when asked for.
- **A place named wrongly has the same weakness.** A place or pose prior has sigmas of 0.10 m and
  10 deg (`course_localizer.cpp:453-454`); with that prior size 13.8 % of the study's carried pairs
  were confirmed at a wrong place while standing (study, step 5). Naming the place does not prove
  the place. Only an independent source can (`add-global-course-start`).
- **Bays without lines in view.** In the study a rover standing in bays `park_A1` to `park_A3` was
  never confirmed although its prior was right (all draws): a start there stays unconfirmed and
  goes to unknown (study, step 3; synthetic views).
- **1 of 2 simulated runs with a start 0.10 m, 0.08 m and 8 deg off failed** in phase B (R1). Phase G
  changed the fit and the rules after it: four runs of four then reached all goals with no jump
  (start design, "Simulator with the chosen set", R1a-c and R6; n = 4 is small). This change runs
  that start again (task 4.4).
- **The pose file does not survive a new container.** `~/.ros` is not among the mounts
  (`docker/docker-compose.yml:56-66`), while RTAB-Map's database is under `/workspace` for that reason
  (`rtabmap_slam.launch.py:21-23`). A re-created container starts unknown: safe, but the operator
  has to give a place. The path can be set with `course_pose_file`.
- **No measurement on the rover's camera and floor exists** for the line start. Everything above is
  from the simulator or synthetic views.
- **The simulated hall keeps its marker plates** with markers off: the generator always adds them
  (`generate.py:291`). They are not detected as tags, but they are still seen as texture.

## Spec deltas

The requirement "Course start without markers in the bringup" is over 1400 characters.
`openspec validate --strict` of version 2.4.2 refuses more than 500, 1.2.0 (the version that
generated this repository's skills) does not. The text is therefore split: the modified requirement
keeps its name, the arguments and all scenarios, and three added ones hold the rest. The only
statements dropped are the old defaults and "With none of them given the bringup SHALL be as before".
"A marker-free start with lane markings off SHALL be logged as a position that can never be confirmed"
is kept as its scenario ("Marker-free without lane markings"), not as a sentence of the requirement.

## Open decisions (for the user)

- **O1. What the rover does at a plain start. DECIDED 2026-12-22: (b)**, by measurement instead of
  by asking (the user's instruction: try it out and cross-check). The options were (a) `auto`:
  starts by itself where it was switched off; (b) unknown until the operator gives a place; (c)
  `auto`, but a remembered position may be confirmed only after the rover was driven a stretch D.
  *The carried study* (Opus agent, checked by the lead; `artifacts/ai/marker-free-start/carried_study/`, tables
  `step1_tables.md` to `step5_tables.md`): the repo's own replay tool (`study_lane_start`, the real
  search and tracker, synthetic views of the hall, the node's fit settings), built without ROS. Its
  harness reproduces the start design's replay and acquisition tables number for number as they
  stand after phase J (`step0_*.log`); the rows that differ are those the design measured before
  phase J, and a copy of the tracker without J's line gives the design's numbers exactly.
  | | measured |
  |---|---|
  | not carried, file as a real stop leaves it | confirmed standing in 96.2 % of 1044, median 1.0 s; 0 wrong (95 % bound 0.29 %) |
  | carried, standing, random pairs of 261 poses | confirmed at a wrong place in 1058 of 11906 = 8.9 % (8.4 to 9.4), median after 1.0 s; the rest unknown after 20 s |
  | carried by up to 0.6 m, same heading | 29 of 67 = 43 % wrong |
  | carried between named places | 108 of 3120 = 3.5 %, from 6 of the 156 ordered pairs (opposite heading, the next bay, 2.40 m along a straight) |
  | wrongly confirmed, then driven along the path planned from the file's pose | first take-back after 1.22 m median, 4.34 m at 95 %, 8.16 m at most |
  | (c) emulated, all carried: still wrong at some time after D | today 10.4 %; D 0.5 m 8.8 %; 1 m 6.6 %; 2 m 4.2 %; 4 m 1.7 % (n 3892) |
  | (c), cost when not carried | D itself, driven by hand, at every start |
  So (a) is fast and right when the rover was not moved, and wrong in about one carried start of
  eleven, with a lane goal accepted meanwhile. (c) at a D one would accept leaves most of the wrong
  starts. (b) cannot start wrongly from a file. Limits: synthetic views with a noise model, the hall
  only, no simulator and no real camera; random pairs weight every route node alike and are
  arc-heavy, which is not how a rover is carried; (c) was emulated on the output, not built into
  the tracker; how often the rover is in fact carried between switch-off and start is not known.
  *What would change this:* carrying being rare (at 1 carried start in 100, (a) gives about 1 wrong
  start in 1000), a signal that the rover was moved while off, or an independent position check at
  the start, which is `add-global-course-start`. The decision is one launch default and one spec
  sentence: easy to undo.
  *Cross-check with what other stacks do (lead, 2026-12-22; public documentation, read, not run).*
  Indoor robot stacks trust the remembered pose, which is (a): Nav2's AMCL starts from the last known
  pose unless `always_reset_initial_pose` is set
  (https://docs.nav2.org/configuration/packages/configuring-amcl.html), and RTAB-Map in localization
  mode applies the last localization saved in its database, with the known result that a robot moved
  while off starts at a wrong pose until a visual match replaces it
  (https://answers.ros.org/answers/290356/revisions). The automotive stack does not: Autoware's pose
  initializer takes a rough pose from GNSS or from the user at each start, aligns it to the map,
  accepts it only while the vehicle stands (`stop_check_enabled`, default true) and can compare the
  result with GNSS (`pose_error_check_enabled`, default false)
  (https://autowarefoundation.github.io/autoware_core/main/localization/autoware_pose_initializer/).
  That is (b) with an independent source, which is what `add-global-course-start` would add. None of
  them guards against a look-alike place by itself. The choice here is made from the carried-rover
  study above.
- **O2. How an operator gives a place on a running rover.** (a) The topic, documented. (b) A small
  script that takes a place name. (c) A Control Center command (protocol, gateway, page: a change of
  its own). Task 3.4 is (a): taken without asking as the smallest step, which (b) or (c) can follow.
  With O1 = (b) this step is needed at every start on the rover, so (b) or (c) is the likely next
  change.
- **O3. Race sessions.** Markers stay on for `--race-speed` by hand. `run_scenario.sh` starts race
  scenarios with markers off today, because they say `course_markers: any`
  (`race_lap_original.yaml:21`, `run_scenario.sh:259-268`), although the race requirement rests on
  marker pairs. Keep both, make the scenarios ask for `on`, or measure the laps without markers.
