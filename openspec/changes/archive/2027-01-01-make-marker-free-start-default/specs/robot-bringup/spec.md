## MODIFIED Requirements

### Requirement: Course start without markers in the bringup
With a course the bringup SHALL offer `course_start` (empty default, `markers`, `place:<name>`, `pose:<x>,<y>,<yaw_deg>`, `remembered`, `auto`), `course_markers` (`false` default: no marker parameters for RTAB-Map, landmarks ignored by `course_localizer`; `true`: both in use), `course_pose_file` (empty = off; with `remembered` or `auto` `~/.ros/course_map/<course>.pose.yaml`), `course_start_sigma` (`<xy_m>,<yaw_deg>`) and the test setting `course_start_error` (`<along_m>,<across_m>,<yaw_deg>`).

#### Scenario: Defaults
- **WHEN** none of the arguments is given
- **THEN** RTAB-Map SHALL get the empty marker parameters, `course_localizer` SHALL get `use_markers` false and SHALL NOT wait for markers, and the lane node SHALL search as wide as the position's uncertainty

#### Scenario: Markers on
- **WHEN** `course_markers:=true` and no `course_start`
- **THEN** RTAB-Map SHALL get the generated marker parameters, `course_localizer` SHALL start from the markers and the lane node SHALL only track

#### Scenario: Markers off from a place
- **WHEN** `course_start:=place:goal_cross course_markers:=false`
- **THEN** RTAB-Map SHALL get the empty marker parameters and `course_localizer` SHALL get `use_markers` false, `start_mode` place and the place's pose in the course frame

#### Scenario: Start script with markers off
- **WHEN** `start_sim_session.sh --course-markers off --course-start place:start` brings the session up
- **THEN** its log SHALL say whether the course position is confirmed by the lane lines, from the start and not yet confirmed, or unknown, with the source, and SHALL NOT say that two markers were seen

#### Scenario: Marker-free without lane markings
- **WHEN** `course_markers:=false lane_markings:=false`
- **THEN** the launch log SHALL say that the position can never be confirmed

## ADDED Requirements

### Requirement: Course start when none is given
With an empty `course_start` the bringup SHALL use the marker fit when `course_markers` is `true`. Otherwise it SHALL use, in simulation, the place the rover is spawned at and, on the rover, no start position. Without one the position SHALL start unknown and the launch log SHALL say so. A pose file SHALL be read only when `remembered` or `auto` is asked for.

#### Scenario: Plain simulation
- **WHEN** `course:=hall start:=goal_bays` and no other course argument
- **THEN** `course_localizer` SHALL get `start_mode` place with the pose of `goal_bays`

#### Scenario: Plain start on the rover without a pose file
- **WHEN** `use_gazebo:=false`, a course is given and no valid pose file exists
- **THEN** the position SHALL be unknown and lane goals SHALL be refused until a place or a pose is given

#### Scenario: Plain start on the rover with a pose file
- **WHEN** `use_gazebo:=false`, a course is given, its pose file is valid and no `course_start` is given
- **THEN** the position SHALL be unknown, the file SHALL NOT be read and lane goals SHALL be refused

#### Scenario: Remembered start asked for
- **WHEN** `use_gazebo:=false`, `course_start:=auto` and the course's pose file is valid
- **THEN** the position SHALL be unconfirmed with `source=remembered` until the lane lines back it

### Requirement: Marker options need markers
The bringup SHALL refuse `course_start:=markers`, `course_markers_first_only:=true` and a `course_marker_survey_error` while `course_markers` is `false`, and `course_markers:=true` on a course without markers, with a message that names what does not fit together. `scripts/start_sim_session.sh` SHALL refuse the same combinations of its options before it starts anything.

#### Scenario: Start from markers that are off
- **WHEN** `course_start:=markers` and `course_markers` is not given
- **THEN** the launch SHALL fail and its message SHALL name `course_start` and `course_markers`

### Requirement: Marker-free wiring and the start script's options
Only a marker-free start SHALL give the lane node the covariance topic and `course_localizer` the lane status topic. `scripts/start_sim_session.sh` SHALL pass `--course-start`, `--course-markers on|off` (default `off`, with `--race-speed` `on`), `--course-pose-file`, `--start-pose-error` and `--lane-frame-dump` (`lane_frame_dump`), and SHALL report position and source from `/course_localizer/status` unless the start is from the markers.

#### Scenario: Plain session
- **WHEN** `start_sim_session.sh` runs without course options
- **THEN** its log SHALL give the position's state with `place` as the source, and `session.env` SHALL hold `COURSE_MARKERS=off` and the place as `COURSE_START`

#### Scenario: Session with markers
- **WHEN** `start_sim_session.sh --course-markers on` runs
- **THEN** the launch SHALL get `course_markers:=true` and `session.env` SHALL hold `COURSE_START=markers`
