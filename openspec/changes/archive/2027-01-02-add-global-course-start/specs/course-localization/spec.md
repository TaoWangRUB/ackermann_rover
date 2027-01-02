## ADDED Requirements

### Requirement: A global position is only a prior
A position from a global source (one that needs no given position) SHALL enter `course_localizer` as a prior with its own sigmas: the position becomes unconfirmed and only the existing rules SHALL confirm it. It SHALL be used only when it comes from an actual match in the saved map, not from a transform that exists without one. While it agrees with the position in use it SHALL NOT change that position or its state.

#### Scenario: Cold start
- **WHEN** the position is unknown and the global source gives consistent positions
- **THEN** the position SHALL become unconfirmed there and SHALL become confirmed only when the lane lines back it

#### Scenario: Agrees with a confirmed position
- **WHEN** the position is confirmed and the global source keeps giving positions that agree with it
- **THEN** the position SHALL stay confirmed and the estimate SHALL NOT move because of them

#### Scenario: No match
- **WHEN** the global source is on and finds no match
- **THEN** the position SHALL stay what it is without the source, and the rover SHALL NOT be given a guessed place

### Requirement: Alignment belongs to its map
The transform from the course to the frame of a saved map SHALL be stored with that map, together with the course name, the hash of the course's lane map, an identity of the saved map and the residual of the fit. It SHALL be made from line-confirmed positions of the mapping drive and SHALL NOT need markers. With another course, lane map or saved map it SHALL NOT be used and the reason SHALL be logged.

#### Scenario: Map made again
- **WHEN** the saved map was replaced and the alignment is that of the old one
- **THEN** no global position SHALL be used and the log SHALL name the mismatch

#### Scenario: Position not confirmed while mapping
- **WHEN** the position was unconfirmed during part of the mapping drive
- **THEN** that part SHALL NOT enter the alignment

### Requirement: A carried rover is noticed
When several global positions in a row agree with each other and disagree with the position in use, the confirmation SHALL be taken back and the global position SHALL become the new prior. The log SHALL name both positions. A single disagreeing global position SHALL NOT do so.

#### Scenario: Confirmed on the wrong straight
- **WHEN** the rover is confirmed on one straight, stands on the parallel one and the global source keeps finding it there
- **THEN** the position SHALL become unconfirmed at the place the source gives, and a lane goal sent before the lines back it SHALL be refused

#### Scenario: One false match
- **WHEN** one global position disagrees and the next ones agree with the confirmed position
- **THEN** the position SHALL stay confirmed
