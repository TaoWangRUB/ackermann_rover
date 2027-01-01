## ADDED Requirements

### Requirement: Note while the course position is unknown
While the rover holds a course map but has no position on it, the ego view's note SHALL say that the position is not known yet and that the rover needs a start place or an initial pose, or, with `course_start` `auto`, has to be switched on where it was switched off. It SHALL NOT say that the rover finds its position by looking for markers.

#### Scenario: Course held, position unknown
- **WHEN** the ego state carries a course map and no valid pose in its frame
- **THEN** the note SHALL start with `Position on the course not known yet:` and SHALL NOT contain the word `markers`
