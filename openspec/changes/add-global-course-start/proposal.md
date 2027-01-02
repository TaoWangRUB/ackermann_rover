**2027-01-02: this change is stopped and is not built** ("parked, not ready"; design.md, "Stopped
2027-01-02", has the reasons and the conditions to reopen). The text below is the proposal as it was.
What exists of it: the probe scripts (`scripts/global_start/`, tests in `scripts/tests/global_start/`)
and options off by default for them: `--rtabmap-db`, `--rtabmap-localization` and `--marker-plates`
of `scripts/start_sim_session.sh`, with the launch argument `course_marker_plates`. No global position
enters the course localizer, and there is no alignment reader, no gate and no launch switch.

## Why

Without markers the rover finds its place on the course only near a position it is given. The line
search never goes beyond 0.5 m and 25 deg around it (archived `add-marker-free-course-start`,
design, Non-goals). Two starts are left open:

- **Cold**: no pose file and nobody to name a place. The position stays unknown.
- **Carried**: a rover given or remembering the wrong place that looks the same is confirmed there.
  Measured in the simulator (same design, run R4): confirmed after 1.4 s, standing, 4.0 m off; taken
  back only after 0.43 m of driving.

A car solves both with GPS: a coarse position, which the lane map then refines. Indoors something
else has to give the coarse position. The usual way is to recognise the surroundings in a map saved
earlier.

## What Changes

- **Probes first.** Which source can do it here is not known. The candidates are compared in
  design.md; the draft choice, RTAB-Map localizing in a saved map of the hall, is a hypothesis. The
  probes measure how often it finds the rover, how far off, how often wrongly, how long it takes, and
  whether it works at all while the rover stands. The user then decides whether to build.
- **A global position is only a prior.** It enters where an initial pose enters today; the painted
  lines confirm it. It never confirms by itself, and the states unknown, unconfirmed and confirmed
  keep their meaning.
- **A carried rover is noticed.** If the global source keeps disagreeing with the position in use, the
  confirmation is taken back, and lane goals stop with it.
- **An alignment is stored with the map.** The saved map has a frame of its own. `course -> map` is
  measured once, while mapping, from the line-confirmed position, and is only used with the map and
  the course it was made for.
- **Off by default.**

Not in this change: driving by the global position alone, a map that updates itself, outdoor use,
GPS, removing the marker path.

## Capabilities

### New Capabilities

None.

### Modified Capabilities

- `course-localization`: a global position as prior, the alignment, the carried rover.
- `robot-bringup`: the option to switch it on.

`slam` is likely to change as well (database path, live or saved map). That delta waits for the
probes and for decision O2.

## Impact

- Probes: a script and session options for a kept RTAB-Map database; no change to what runs by default.
- If built: `src/course_map` (a small node, the alignment file), `src/robot_bringup`,
  `src/rtabmap_bringup`, `scripts/start_sim_session.sh`. On the rover, a map of the hall that someone
  drives and keeps. The units begin a new map at the first start after power-on
  and keep it over later restarts; the map before is moved to `.rtabmap/previous/`
  (`scripts/rover_units/slam_map.sh`, `ROVER_RTABMAP_DELETE_DB=boot` in
  `scripts/systemd/units/rover-slam.service.in:24`).
- Builds on `make-marker-free-start-default`: its course without markers gives the probes a hall
  without marker plates.
- Not tested on the rover.
