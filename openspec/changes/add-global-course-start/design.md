## Context

Marks: **measured** (where), **code** (read at 72dbfa3), **general** (common knowledge about the
tool, not checked here), **hypothesis** (to be measured). "The start design" is the archived change
`2026-12-15-add-marker-free-course-start`.

### What a global source has to deliver

- *Accuracy.* The lane node searches +-2.5 sigma, at most 0.5 m and 25 deg
  (`src/course_map/src/lane_acquire.cpp:534-536`). A prior whose sigma is above 0.25 m or 12.5 deg
  makes the position unknown at once (`course_localizer.cpp:519-520`,
  `course_position_tracker.cpp:365-367`). So sigma has to be at most 0.20 m and 10 deg for the window
  to hold 2.5 sigma, and the true error has to be inside 0.5 m and 25 deg.
- *The right place.* The lines cannot check that. On the hall's parallel straights a wrong place 4.0 m
  off is confirmed while standing (start design, R4), and a heading 180 deg off cannot be told from
  the lines of a two-lane road (start design, Non-goals). A false global position on a look-alike is
  worse than none.
- *At a standstill.* Lane goals are refused while the position is not confirmed
  (`openspec/specs/navigation/spec.md:75-80`), so the rover cannot drive itself to a better view.

Smaller windows are better: in the synthetic study a search with sigmas of 0.30 m, 0.25 m and 20 deg
gave 71.1 % correct, 21.5 % without a result and 0.30 % false, against 82.1 %, 7.7 % and 0.06 % for
0.20 m, 0.15 m and 10 deg (start design, D7.3, phase A). The later fix G1 brought the false shares
to 0.08 % and 0.06 % with the same correct shares (start design, phase G, "Synthetic study").

### RTAB-Map today, from the code

- It maps live. `localization` defaults to false in both launch files
  (`robot_bringup.launch.py:102-107`, `rtabmap_slam.launch.py:31-36`), and the simulator session and
  the rover's unit both say `localization:=false` (`start_sim_session.sh:954`,
  `rover-slam.service.in:30`).
- Localization mode is wired: a node with `Mem/IncrementalMemory` False and `Mem/InitWMWithAllNodes`
  True, which also gets the marker parameters (`rtabmap_slam.launch.py:635-645`), and a
  `--localization` option in the start scripts (`start_ros2_nodes.sh:218`,
  `start_jetson_session.sh:104`).
- The database path is fixed, `/workspace/.rtabmap/rover.db` (`rtabmap_slam.launch.py:23`, `:304`).
  Mapping through the start script wipes it unless told not to (`start_ros2_nodes.sh:287-298`), and
  the unit moves it to `.rtabmap/previous/` at the first start after power-on and keeps it over
  later restarts (`rover-slam.service.in:24`, `:35`, `scripts/rover_units/slam_map.sh`; RTAB-Map
  itself gets `delete_db_on_start:=false`). A simulator session has a new throwaway database
  each time (`start_sim_session.sh:887`). So **no saved map outlives a power-off at that path by default**.
- `course_localizer` sends `course -> map` only once it has seen a `map -> odom`
  (`course_localizer.cpp:965-1010`, `:1219`).

### Measured already

- *Localization across two recordings* of the real rover, one day apart
  (`docs/architecture/rtabmap_tuning.md:734-741`): 0 localizations with the default
  `RGBD/OptimizeMaxError` 3.0, 8 with 5.0; p95 141 and 248 ms per update. How far off the 8 were is not
  recorded there.
- *Bend of the map* in the simulated hall (`archive/2027-01-01-add-course-lane-world/design.md:123-137`): over a lap the
  marker-based course position was at most 16.4 cm off, mean 4.8 cm, with exact odometry; 23 of 51
  visual loop closures were more than 5 cm off, at most 20.1 cm. Task 5.4 of that change was open for it; met 2026-12-28 with the correction from the painted lines.
  Such errors fit in the window. Loops closed between *different* places would not; none that large
  was seen.
- *Load on the Jetson*: p95 per update about 250 ms by default and 150 ms with the Jetson profile, 126
  against 34 closures (`src/rtabmap_bringup/config/jetson_profile.yaml:9-11`), in mapping mode.

## Options

| | RTAB-Map, saved map | AMCL on the RPLidar | cuVSLAM, saved map | Lines alone, whole course |
|---|---|---|---|---|
| **Sensor** | D435i, in use | RPLidar, optional: off unless `ROVER_LIDAR=rplidar`, scan used by nothing (`rover-lidar.service.in:2`, `robot_bringup.launch.py:281-287`); Nav2 was moved off it (`docs/jetson_integration_report.md:449-456`) | T265 fisheyes or D435i, GPU | colour camera, in use |
| **Map to build and keep** | the database of a mapping drive | a 2D grid at lidar height | its own map | none: the course file |
| **Compute** | replaces the mapping RTAB-Map runs now; localization on the Xavier not measured | not measured here; light (general) | GPU; not measured here; on the Xavier the source build was an open risk (`archive/2026-04-12-add-cuvslam-vio/design.md:109`) | a search with the middle and the widest window took 0.7 and 1.2 ms median (start design, D7.3); whole course not measured |
| **Accuracy against 0.5 m / 25 deg** | hypothesis: inside, from the map's bend above | hypothesis: inside once converged | not measured; the search grid is as fine as the settings ask | millimetres to centimetres where the solution is unique |
| **Look-alike places** | sees walls and objects, not only the road; hypothesis: tells the straights apart in the textured simulated hall; a bare real hall is harder | the hall is a rectangle with three pillars and four crates (`src/course_map/config/courses/hall.yaml:25-40`); half a turn about the hall's centre maps the walls onto themselves and only pillars and crates differ | at risk (code): the matching place nearest to the guess wins, not the best match in the map (see below) | **fails**: parallel straights, bays and dashes repeat |
| **180 deg heading error** | an opposite view shows other walls: no match rather than a wrong one (hypothesis). The map then needs both directions | see the half turn above; the lidar sees all round | every heading is tried, 0 to 360 deg (`async_localizer.cpp:559`); whether an opposite view matches: as RTAB-Map (hypothesis) | **cannot tell** |
| **Standing cold start** | open: needs a match from one view; the notes say several matches must agree before `map -> odom` is sent (`rtabmap_tuning.md:563-566`). Measured otherwise, 2027-01-02: `map -> odom` was corrected after one match ("Probe results") | global start spreads particles and normally needs motion to converge (general) | **not as it is**: `LocalizeInMap` needs a guess pose (`cuvslam2.h:857`); a hall-wide radius round any guess is about 10 million probes with the settings of its own test (estimate below), time not measured | needs motion past a junction |
| **Work here** | alignment, gate node, database path and its protection | lidar on the rover, static map and its server, AMCL configuration, one owner for `map -> odom`, alignment, gate node | `cuvslam::Slam` in the wrapper (`SaveMap` `cuvslam2.h:840`, `LocalizeInMap` `:857`), a guess from elsewhere, alignment, gate node | a search over the course, several hypotheses carried while driving |
| **Wired already** | localization mode, start script option | driver unit, robot frame, simulated scan (`gazebo_bringup.launch.py:129`); no AMCL configuration found, `nav2_map_server` is a dependency, `nav2_amcl` is not (`ackermann_nav2_bringup/package.xml`) | odometry only: the design says so (`archive/2026-04-12-add-cuvslam-vio/design.md:15`), and the wrapper uses `cuvslam::Odometry` (`cuvslam_odom_node.cpp:414`, `:488`) | search, matcher, tracker for a small window |

**cuVSLAM, read in the code (task 1.1, 2026-12-28; submodule at efdfbe5, tag v15.0.0; nothing run).**
Paths below are under `src/cuVSLAM/`.
- The pinned version can save a map and localize in one: `class Slam` (`libs/cuvslam/cuvslam2.h:638`),
  `SaveMap(folder, callback)` (`:840`), `LocalizeInMap(folder, guess_pose, images, settings, callback)`
  (`:857-858`). The guess pose is a mandatory argument. `Slam::Config::max_map_size` is 300 poses by
  default, 0 is unlimited (`:667-669`).
- It searches round the guess and nowhere else: `AsyncLocalizer::PrepareProbes`
  (`libs/slam/async_localizer/async_localizer.cpp:540-569`) lays a grid over the horizontal and vertical
  radius, with every heading from 0 to 360 deg at each grid point, and sorts it by distance from the guess.
  `Step` (`:402-405`) stops at the first probe farther from the guess than the nearest success. So of
  two look-alike places the one nearer to the guess is returned, not the better match.
- The only settings found in the code are those of its Python test: 0.25 m radius, 0.0625 m steps, 0.03125 rad
  (`python/test/test_map.py:105-111`), a correction of a good guess. Estimate from these steps
  for a radius of 7 m (half the diagonal of the 11.8 x 7.45 m hall) at one height:
  (14 / 0.0625)^2 x 201 headings, about 10 million probes. What one probe costs was not measured.
- No localization without a guess was found in v15.0.0 (search for "relocaliz" and "without a guess" in
  its headers, Python files and documentation: nothing); its own example takes the guess from the saved
  trajectory (`examples/kitti/README.md:103`).

So the option is **struck out as a cold-start source**: it refines a prior, and a cold start is the case
without one. It could refine a place that another source found, which this change does not need: the
lines do that. Its wrapper here uses `cuvslam::Odometry` only.

**Reading of the table (draft).** RTAB-Map needs no new sensor and the fewest new parts, so it is
probed first. The only evidence from the real rover speaks against it as it is configured: no
localization at all across two recordings a day apart with the default gate, 8 with the gate loosened
to 5.0, out of a number of updates the notes do not give (`rtabmap_tuning.md:734-741`). Probe 2.10
repeats that offline before the decision (added in the lead's review). AMCL is the fallback if RTAB-Map gives wrong places or needs motion, and the user is
ready to fit the lidar. The lines alone cannot do a cold start here, but they can refute a wrong place
once the rover drives, as they do today. cuVSLAM is out: 1.1 found the function, but it needs a guess.

### Cross-check with public documentation (lead, 2026-12-22; read, not run here)

- *cuVSLAM.* The library's C++ reference has a `cuvslam::Slam` class with `SaveMap(folder, callback)`
  and `LocalizeInMap(folder, guess_pose, images, settings, callback)`. The settings are a horizontal
  and a vertical search radius, their steps and an angular step; no defaults are given
  (https://nvidia-isaac.github.io/cuVSLAM/cpp/a00087.html). So the function exists, but as documented
  it searches around a guess: it refines a prior, and is a cold start only if the radius can cover
  the hall, at a cost the page does not state. The page names no library version. Whether the pinned
  v15.0.0 has this signature, and whether it has the relocalization without a guess that the
  project's README lists today, was task 1.1: it has the signature, and no localization without a guess
  (see "cuVSLAM, read in the code").
- *RTAB-Map before the first match.* Answers on answers.ros.org describe what D3 calls a trap: at a
  start in localization mode RTAB-Map applies the last localization saved in the database (log line
  "Update map correction based on last localization saved in database"); if the robot was moved
  while off, that first pose is wrong until a visual match replaces it; with
  `RGBD/SavedLocalizationIgnored` true it is not applied and no map appears until the robot localizes
  (https://answers.ros.org/question/351526/, https://answers.ros.org/answers/290356/revisions).
  This agrees with the repo's notes and names the parameter. It was written for other versions: the
  RTAB-Map installed here (0.22.1) has no `RGBD/SavedLocalizationIgnored`; its parameter is
  `RGBD/StartAtOrigin` (`rtabmap/core/Parameters.h:372`, false by default: start from the last
  localization saved in the database). Probe 2.5 measures both settings.
- *AMCL.* Nav2's configuration guide: AMCL starts from the last known pose unless
  `always_reset_initial_pose` is set (https://docs.nav2.org/configuration/packages/configuring-amcl.html).
  Its package page adds that particles may not converge when the true pose lies outside the first
  cloud (https://index.ros.org/p/nav2_amcl/). So AMCL as usually run has the same carried-rover
  weakness; only its global start, which needs motion, does not.

## Goals / Non-Goals

Goals: a cold start and a carried rover end at the right place, confirmed by the lines, or stay
honestly not confirmed; nothing changes when the option is off.

Non-goals: a global position accurate enough to drive by; changing the confirm rules or the search
window; mapping while driving a course in the same run as localizing in the saved map.

## Design (what holds for any source)

### D1. A prior, through the door that exists

The global position goes to `course_localizer` like an initial pose: unconfirmed, then the lines.
`on_initial_pose` queues every message as a new prior and `set_prior` replaces the state whatever it
was, also a confirmed one (`course_localizer.cpp:708-724`, `course_position_tracker.cpp:58-82`). A source
that published there at its own rate would take a good position back each time. So a gate stands in
front, a small node in `course_map`:

| Position in use | Global position | Gate |
|---|---|---|
| unknown | N in a row agree with each other | send one prior |
| unconfirmed or confirmed | agrees with it | nothing |
| unconfirmed or confirmed | N in a row agree with each other and not with it | send one prior: the position becomes unconfirmed at the new place, the reason is logged |

"Agrees" is a distance in units of both uncertainties, with a floor. N and the floor come from
the probes. A running lane goal stops when the confirmation goes (navigation spec, "Position lost while
driving"). A false global position therefore costs a stop, and on a look-alike perhaps a wrong place:
that is why the number of false ones decides about the whole change.

The status would show `source=initial_pose`, as for an operator's pose. A name of its own changes the
requirement "Course position states"; that delta is written with the build (task 4.2).

### D2. The alignment, without markers

Needed once per saved map: `course -> map`. While mapping, the rover starts from a named place and the
lines confirm it, so at each graph node both poses are known: in the course from the localizer, in the
map from RTAB-Map. A rigid 2D fit over the nodes gives the alignment; its residuals show the
bend of the map. Only nodes with a confirmed position count, and the *final* optimised graph is used,
because a loop closure moves the older nodes.

Stored beside the database: course name, the lane map hash the pose file already uses
(`course_localizer.cpp:438`), an identity of the database, the transform, residual RMS and
maximum, number of nodes. If name, hash or identity do not match, there is no global position.

Two other ways: the marker fit as an opt-in survey tool, as a check; or one place measured by
hand, where a heading error of 1 deg is 9 cm at 5 m. The mapping drive relies on the start place being
right: a wrong one gives a consistent alignment of the wrong place. So the drive has to pass a junction
and stay confirmed all the way.

### D3. What changes when RTAB-Map localizes instead of mapping

| Uses the map today | With a saved map |
|---|---|
| Global costmap: static layer on `/map` (`nav2_params.yaml:263`, `:290-292`) | The whole hall from the start, but as it was when mapped: a box moved since stays in it. The obstacle layer still marks what `/scan` sees (`:264-277`) |
| Local costmap: frame `odom`, no static layer in use (`nav2_params.yaml:190`, `:208`) | Unchanged |
| `map -> odom` | Jumps at a relocalization instead of drifting. The course position does not move: the filter holds `course -> odom` (`openspec/specs/course-localization/spec.md`, scenario "RTAB-Map corrects map -> odom"). Goals and plans held in `map` do move; lane goals are held in the route's frame (`navigate_to_pose_on_lanes_reversible.xml:84`) |
| `map -> odom` before the first relocalization | **Measured 2026-12-29 (tasks.md 2.5): it is sent from the start, as if the rover stood where the last session ended; off by metres for a rover put elsewhere.** Before that, open: the notes say it comes only after matches agree (`rtabmap_tuning.md:563-566`; not so in the probe, where it was corrected after one match, "Probe results") and that the last localization is stored for the next start (`:544-545`, `:577`). Either is a trap: none means no `course -> map`, also for a place start the lines have confirmed; one from the last session looks like a position and is not. The gate may only use an actual match, never TF |
| Marker landmarks on `/labels` | Hypothesis: those stored in the database are reported without being seen, so with markers in use the localizer could take a fit from them. With `course_markers:=false` it has no subscription |
| The rover's units | wait for `/map` after the start (`rover-slam.service.in:37`) and move the database away at the first start after power-on (`:35`, `slam_map.sh prepare`): both to be looked at |
| New places | Not mapped. A second mapping drive extends the database |

The slam spec says that localization mode works "without creating new loop closures"
(`openspec/specs/slam/spec.md:14-16`); the notes describe matches against the saved nodes as the same
closures (`rtabmap_tuning.md:555-557`). The wording needs a correction if this mode is used.

**Alternative: a second RTAB-Map** in localization mode beside the mapping one, with no TF, feeding only
the gate. Nothing that uses the map changes, and the traps above go away. It costs a second process on a
Jetson with 8 GB and 6 cores (`openspec/project.md:51`). Probe 2.7 measures both; O2 decides.

### D4. Off by default

One launch argument. Whether `auto` later includes it is O4.

## What the probes must answer, and what waits for them

| Unknown | Probe | Waits for it |
|---|---|---|
| How far off a relocalization is, and its spread | 2.3 | the prior's sigmas, "agrees" |
| How often it is a wrong place: parallel straights, bays, opposite heading | 2.3, 2.4 | N, and whether to build at all |
| Whether a standing rover is found, and how fast | 2.3 | the operator's procedure |
| What RTAB-Map sends before the first match | 2.5 | D3, the slam delta |
| How bent the map is, the alignment's residual | 2.2 | D2's limits |
| Cost of localization, of a second RTAB-Map | 2.7 | O2 |

**A trap in the simulator.** The generator puts the marker plates into the world also with markers off
(`src/course_map/course_map/generate.py:291`). RTAB-Map would recognise their patterns as texture. The
probes run in a hall without plates (task 1.2). The simulated walls carry random coloured shapes
(`src/course_map/course_map/hall.py:165-216`), which are easy to recognise; a real hall may
be bare. A good result in the simulator is needed, but it does not show that the real hall works.

**How sure "no false one" is.** With 0 false in n independent trials the rate is below about 3/n at 95 %
(general statistics). 60 trials give 5 %, 300 give 1 %.

## Risks / Trade-offs

- *A false place on a look-alike* is confirmed by the lines while standing. Nothing in this design
  catches it before the rover drives.
- *The saved map ages*: light, moved objects. The notes measured what one day did to the match
  (above). Their advice is one camera setting for both runs and several mapping drives.
- *Depth limit*: features beyond 4.0 m are not used to verify a match (`rtabmap_slam.launch.py:126-133`).
  The hall is 11.8 m by 7.45 m (`hall.yaml:25-28`), so the wall ahead is often beyond it.
- *Losing the map*: today's defaults begin a new database (the start script wipes it, the units move it to
  `.rtabmap/previous/` after a power-on). A saved map needs its own path that no default wipes or
  moves away.

- **How a mapping session ends (read from the code and measured, 2026-12-28).** `stop_sim_session.sh`
  sends SIGINT to `ros2 launch` alone. In a terminal (the tmux pane) `ros2 launch` takes it as Ctrl-C
  and does not pass it on (launch 3.4.10, `execute_local.py:445-448`,
  `ros2launch/command/launch.py:77`), so RTAB-Map maps on for 5 s, gets SIGTERM, and SIGKILL 5 s after
  that (`sigterm_timeout`, `sigkill_timeout`, 5 s each): it has 5 s to write its database. Measured in
  64 sessions of 2026-12-26 and 12-28: 1.67 to 2.29 s from SIGTERM to RTAB-Map's end, median 1.72 s,
  all clean; the longest is `hall_a` with its 125 MB database. One earlier session was killed (exit
  code -9) while it saved; its database size is not known, and how the time grows with the size is
  not known. `run.py map` therefore keeps a database only when the log shows "Saving database ...
  done!" for that file and RTAB-Map's clean end, and no journal file is left beside it. Not built
  (offered): the stop script ending RTAB-Map by itself first, with more time. Evidence
  `artifacts/ai/open-tasks-sim/wp4c/stop_times.tsv` (not in git).

## Probe results (2026-12-29, simulator only; tasks.md 2.1 to 2.11 have the runs and files)

One trial per pose and one run per case (the user's rule of that day: one run per condition). The
mapping drives and the carried cases ran in PX4's speed and rate mode at the rover profile
(0.30 m/s); the cold starts ran in the probe's own light simulator, where Gazebo puts the rover at
a pose and a fresh RTAB-Map localizes in a fresh copy of the kept database. Nothing here was
tested on the rover.

| Unknown | Measured | Task |
|---|---|---|
| How far off a relocalization is | 11 poses found standing: along at most 0.027 m, across at most 0.019 m, yaw at most 0.3 deg. With the odometry drift: the same 11 poses, at most 0.033 m, 0.029 m and 0.7 deg | 2.3, 2.8 |
| How often it is a wrong place | 0 false places in 39 trials: 12 on the full map, 12 at places a cut or one-way map does not hold (no match at all there), 12 with drift, 3 moving | 2.3, 2.4, 2.6, 2.8 |
| Whether a standing rover is found, and how fast | 11 of 12 poses, each 1.0 to 1.1 s after RTAB-Map's first update (at its second); RTAB-Map's start-up before that took 5 to 12 s of wall time and is not in these times. Not found standing: nose in to the wall in bay A2; found there in 3 of 3, 3.1 to 5.1 s after the first update and after at most 0.79 m of backing out | 2.3, 2.6 |
| A rover facing against the mapped direction | not found at all (0 of 4 on the loop against a map of the forward lane) | 2.4 |
| What RTAB-Map sends before the first match | `map -> odom` from the first 0.4 s, as if the rover stood where the last session ended: for a rover at `start`, 5.6 m and 3.9 m off after the mapping drive, 3.3 m, 4.4 m and 180 deg off after a session that ended elsewhere; the identity with `RGBD/StartAtOrigin`. `course -> map` is there for a place start the lines confirmed | 2.5 |
| How bent the map is, the alignment's residual | full drive: residual RMS 0.021 m, maximum 0.061 m, as far from Gazebo's truth; forward lane only: 0.015 and 0.037 m; with drift: 0.028 and 0.059 m, 0.061 m from the truth at the worst node | 2.2, 2.8 |
| Cost of localization, of a second RTAB-Map | on the laptop: localizing 38 % of a core and 889 MB against 32 % and 599 MB mapping; a second instance adds its 38 % and 858 MB | 2.7 |
| What happens today without a global source | in 4 of 5 cases the lines confirm the wrong place within 1.5 to 1.7 s (not the 0.50 m on the cross road, never confirmed); the confirmation is taken back after 0.47 to 1.70 m of a lane goal, which stands after 0.65 to 1.88 m; in 2 of those 3 the lines confirm a wrong place again 2.4 s later (2.87 and 6.07 m off); in a bay it is never taken back | 2.11 |

What follows for the design:

- D3's open row is answered: RTAB-Map sends `map -> odom` before any match, and it is the place the
  last session ended: right only for a rover that still stands there (not measured), off by metres
  in the probe. Nothing in it says which. The gate may use a match only, never TF, as D3 says. Starting
  at the origin (`RGBD/StartAtOrigin`) does not help a rover that is not at the map's first pose.
- A map has to be driven in both directions of every lane: against a one-way map the rover was not
  found in any of the four poses on the loop. The mapping drive of 2.1 does that.
- The bays' walls are not in a map driven on the lanes. A rover that starts nose in is found only
  after it has backed out (O6).
- For O5: taking the confirmation back does not end a wrong position. In two of the three carried
  cases with a take-back the lines confirmed a wrong place again within 2.4 s.
- The alignment from one confirmed drive is good to 0.06 m at its worst node. D2's check of name,
  hash and identity was not exercised by the probes.
- The mapping drive itself showed a fault of the lane localizer that is not this change's: a rover
  that stops where the lane fit cannot fix its place along the lane loses "confirmed" for about a
  second (tasks.md 2.1, 2.12). A drive that maps has to stay confirmed, so its route avoids that stop.

### One match, then none while the rover stands (read from the probe records 2027-01-02)

- In the 22 cold trials and the 3 moving trials that matched, no second match came in the updates that
  followed, 4 or 5 of them, with the rover standing (`records.jsonl` in
  `artifacts/ai/add-global-course-start/cold_*/` and `moving_*/`). In the run before the first match
  with matches allowed, one match came at 1.0 s and none in the 13 updates after it
  (`before_hall_c_20261229_214345/records.jsonl`).
- `map -> odom` was corrected at 1.21 s, right after that one match (same file, `tf_map_odom`; one
  case). So RTAB-Map does not wait for a second match before it sends the corrected transform.
- It does call that match tentative: "Localization was good, but waiting for another one to be more
  accurate" (11 times in the 11 trials that matched, `cold_hall_c_cold_20261229_210240/rtabmap.log`).
- Why no second match comes is a hypothesis: RTAB-Map skips matching while the rover has moved less
  than `RGBD/LinearUpdate` and `RGBD/AngularUpdate` (0.2 in the probes). A run with both at 0 was not
  made.
- What it means for D1: the gate waits for N positions in a row. With N of 2 or more it never fires
  for a standing rover, neither at a cold start nor after a carry. With N of 1, one false match moves
  the position, against the spec scenario "One false match".

### The map file changes while RTAB-Map localizes

In localization mode RTAB-Map still writes into its database (statistics, the last localization;
`docs/architecture/rtabmap_tuning.md`, "What gets written in localization mode"; read, not measured
here). So the "identity of the database" of D2 cannot be a hash of the file. The probes did not meet
this: every trial ran on a fresh copy.

### Real recordings, offline (tasks.md 2.10, 2027-01-02)

One room, real camera, 2026-04-27: the frames of the 10:30 database (89, 28.5 m) localized in the
12:11 database (294, 71 m), `rtabmap-reprocess` with `RGBD/OptimizeMaxError` 5, on the laptop. Not the
hall, no painted lines, no true pose, camera exposure unknown. Files:
`artifacts/ai/all-open-0102/wp8/offline_2_10/`.

| Run | Localized | Recognised (loop) / near the estimate (proximity) |
|---|---|---|
| the recipe, the map file as it is | 0 of 89 | - |
| with `Reg/Strategy` 0 (vision only) | 14 of 89 | 1 / 13 |
| with `Reg/Strategy` 0, the map's vocabulary built again from its images | 18 of 89 | 11 / 7 |

Both database files have no vocabulary (table `Word`: 0 rows), so the first run says nothing about
RTAB-Map. In the last run the first match was the fourth frame, after 0.8 m. Between neighbouring
matches, the motion in the map and the motion of the recorded odometry differ by 0.083 m and 1.1 deg
in the median and by 0.45 m and 8.0 deg at most, over 0.53 m of driving in the median (2.8 m at
most); none of the 17 steps is beyond 0.5 m or 25 deg. This is agreement with the odometry, not
correctness. It shows that frames of another drive of a real room can be matched; it gives no rate of
false places, nothing about a standing start and nothing about another day.

What the results do not show:

- The bar of O3. The 39 trials are of four kinds. For a standing start on a full map they are 24
  (12 without and 12 with the drift), and 0 false places in 24 bounds the rate at about one in
  eight at 95 %; the draft asks for 60 on the full map. The long set was not run.
- A false place is known from 2026-12-28, offline: against half a map RTAB-Map took a view on the
  west half circle for one on the east, 8.8 m and 180 deg off, in a lap with the marker plates in
  its images (tasks.md 2.4). It was not seen in the hall without plates; 12 trials do not rule it out.
- A positive control for the look-alike maps: no trial shows a pose those maps do hold being found.
- A camera off the mapped line. Every pose stands on a lane the mapping drive drove, within the
  simulator's exact images and unchanged light. The simulated walls carry coloured shapes that are
  easy to recognise (above, "A trap in the simulator").
- Another day, other light, moved objects, the real hall, the Jetson's load. Of real data there is
  one offline run in one room ("Real recordings, offline" above).
- A map bent by more than the simulator's odometry bends it without the drift option, a map of
  several sessions, and D2's refusal of a map that does not belong to the course.
- AMCL (2.9): not probed; it waits for O1.
- Rates for the carried cases: one run each.

## Stopped 2027-01-02

The change stops at tasks.md 3.1: nothing of tasks 4 to 6 is built. It is parked because it is not
ready, not because RTAB-Map did badly: in the simulator it did well ("Probe results"). The decision was
taken under the owner's instruction of 2027-01-02 to settle the open decisions; the owner can reverse
it.

Why:

1. The real rover has no course. Neither the start scripts nor the units can give it one, and no lane
   course has run on it (`openspec/rover-validation.md`). The change would give the operator nothing
   today.
2. The gate of D1 does not work as drawn for a standing rover: one match, then none.
3. The bar of O3 is not met: 24 standing trials on a full map with 0 false places bound the rate at
   about one in eight at 95 %; the draft asks for 0 false in 60.
4. The evidence from a real room is weak: one room, offline, a minority of frames localized, no true
   pose ("Real recordings, offline"; `rtabmap_tuning.md:734-741`).
5. A wrong place that the lines confirm while the rover stands is caught by nothing before it drives.

To reopen, all three:

1. A real course exists and the rover confirms its place on it (`openspec/rover-validation.md`,
   make-marker-free-start-default 6.1).
2. A probe shows how a standing rover gets a second match (for example `RGBD/LinearUpdate` and
   `RGBD/AngularUpdate` at 0), or the gate is redesigned for N of 1 and 60 standing trials give no
   false place.
3. A mapping drive and a standing match in the real room, on another day (ask first; it needs no new
   code).

## O1 to O6: starting points if reopened, not decisions

- **O1. Source.** RTAB-Map first (draft); AMCL, which means fitting and running the lidar; or both probed
  side by side.
  Start from: RTAB-Map, which needs no new sensor. AMCL was not probed.
- **O2. RTAB-Map's role on a course.** (a) Localization replaces mapping. (b) A second instance beside
  the mapping one. (c) Mapping stays and only a start phase localizes, then switches.
  Start from: (a), the fewest parts. (b) cost 858 MB more on the laptop; (c) was not probed.
- **O3. The bar.** How many trials, how many false places (draft: 0 of 60 before anything is built), and
  how long a cold start may take.
  Start from: 0 of 60 and 60 s, unchanged.
- **O4. In `auto` or only when asked.** And if a valid pose file and the global position disagree: which
  one wins.
  Start from: only when asked; on a disagreement the match is a prior (unconfirmed) and both places are
  logged. Nothing was probed.
- **O5. Carried while confirmed.** Take the confirmation back and stop (draft), or only warn.
  Start from: take it back and stop. A standing rover gives one match only.
- **O6. If a standing rover is not found.** Let it be driven by hand until it is, or name a place.
  Start from: driven by hand.
