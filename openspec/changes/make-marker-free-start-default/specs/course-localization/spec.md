## ADDED Requirements

### Requirement: Course without markers
A course file SHALL be valid without markers (`markers` absent or with an empty list). The generator SHALL then write no marker plates into the world or the semantic map and no marker detection settings. `course_localizer` SHALL accept empty marker lists when `use_markers` is false and SHALL refuse to start with them when it is true.

#### Scenario: Hall without markers
- **WHEN** a course with roads and no markers is started with `use_markers` false from a place
- **THEN** the position SHALL be unconfirmed at the place and the lane lines SHALL be able to confirm it

#### Scenario: No plate hides a line
- **WHEN** the lane node sees painted lines on such a course
- **THEN** no floor point SHALL be left out because of a marker plate

#### Scenario: Markers asked for
- **WHEN** `course_localizer` starts with empty marker lists and `use_markers` true
- **THEN** it SHALL refuse to start and SHALL name the empty lists

### Requirement: An unknown position says how to give one
While the position is unknown for want of a prior and markers are not in use, the status detail SHALL say why there is none and SHALL name the ways to give one: a place or pose at the start, or a pose on `initial_pose_topic`. It SHALL NOT say that the rover waits for or looks for markers. With markers in use the details SHALL stay as they were.

#### Scenario: No pose file
- **WHEN** `start_mode` is `auto`, `use_markers` is false and there is no valid pose file
- **THEN** the detail SHALL start with `no remembered pose` and SHALL name the initial pose topic

#### Scenario: No start position
- **WHEN** `use_markers` is false and no start mode, place or pose is given
- **THEN** the detail SHALL start with `no position source` and SHALL name the initial pose topic
