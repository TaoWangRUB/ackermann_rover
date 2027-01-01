## Why

A plain bring-up with a course still waits for fiducial markers: `course_start` defaults to
`markers` and `course_markers` to `true` (`src/robot_bringup/launch/robot_bringup.launch.py:409-424`).
No real road or hall has such markers. The way without them exists and is what the scenario suite
already runs on: `run_scenario.sh` starts its sessions with `--course-start place:<P>
--course-markers off` (`scripts/run_scenario.sh:259-268`). In the simulator the painted lines
confirmed such a start, given 0.10 m, 0.08 m and 8 deg off, 1.0 to 2.1 s after the first lane frame,
and all three goals were reached, in four runs of four (archived `add-marker-free-course-start`,
design, "Simulator with the chosen set", runs R1a-c and R6). Before that set of fixes one of two such
runs failed (same design, phase B, R1). What is left is the default, and three places that still assume
markers: a course file without markers is refused, the operator is told to look for markers, and
the start script cannot ask for them once they are off.

## What Changes

- **BREAKING: markers off by default.** `course_markers` defaults to `false`. RTAB-Map then gets no
  marker parameters and `course_localizer` ignores landmarks.
- **BREAKING: `course_start` is empty by default** and means: in simulation the place the rover is
  spawned at; on the rover no start position, so the position is unknown until a place or a pose is
  given (the remembered pose only when `course_start:=auto` or `remembered` is asked for); with
  `course_markers:=true` the marker fit, so today's bring-up is one argument away.
- **A course may have no markers.** Today the loader and the localizer both refuse one
  (`src/course_map/course_map/course.py:376-393`, `src/course_map/src/course_localizer.cpp:320-324`).
- **Unknown says what to do.** The localizer's detail and the Control Center's note name the ways to
  give a position. The note today says the rover finds it "once it has seen enough of the course's
  markers" (`control_center/ui/src/ego.js:1421`).
- **Marker options without markers are an error**, not a session that waits for ever.
- **Markers stay as an opt-in** survey and test tool. No code of the marker path is deleted.

Not in this change: finding the position with no prior at all (change `add-global-course-start`),
an initial pose from the Control Center, the race profile's use of markers.

**Why the rover does not start from its pose file by default (O1, decided from a study).** A rover
that was not moved confirms from its file in 1.0 s in 96 % of 1044 synthetic starts, none of them
wrong. But a rover carried while switched off is confirmed at a wrong place, standing, in 8.9 % of
11906 random pairs of file pose and true pose (after 1.0 s in the median), and lane goals are then
accepted; laid on the path planned from the wrong pose it goes 1.22 m in the median and 4.34 m at
95 % before the confirmation is first taken back. Waiting for 1 m of driving before a remembered
position may be confirmed still leaves 6.6 % (study on the repo's replay tool, synthetic views, hall
course; `artifacts/ai/marker-free-start/carried_study/`; design, O1). The rover is a 1/10 car that is picked up often.

## Capabilities

### New Capabilities

None.

### Modified Capabilities

- `robot-bringup`: the defaults of the course start, in the launch and in the start script.
- `course-localization`: a course without markers; the detail of an unknown position.
- `control-center`: the note while the position is unknown.

## Impact

- `src/robot_bringup` (launch, a new test), `src/course_map` (`course.py`, `course_localizer.cpp`,
  `course_sim_check.py`, tests), `scripts/start_sim_session.sh`, `control_center/ui`, comments in
  `src/rover_monitor` and the two proto files, `README.md`. Every place is listed in design.md.
- The rover's boot units start no course today (`scripts/systemd/units/rover-slam.service.in:30`),
  so nothing changes on the rover until someone gives it one. Not tested on the rover.
- The open change `add-course-localization` keeps its task 5.5 (printed markers), which becomes a
  survey of the marker tool and no longer a condition for driving a course.
