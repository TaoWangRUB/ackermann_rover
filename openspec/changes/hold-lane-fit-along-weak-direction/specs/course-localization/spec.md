## ADDED Requirements

### Requirement: A lane fit the lines do not fix in one direction
When the search of `lane_marking_localizer` (`mode=acquisition`) finds no fit within its limits, it SHALL take each fit that is refused for its correction in x and y (points, share of points on lines and RMS pass; its yaw may be over its limit too) back to the prior along the weakest direction of the fit's covariance (yaw at 1 m per rad), if both hold: the fit's covariance explains its whole difference from the prior (chi-square with 3 degrees of freedom at most 11.345), and the robust cost of the points at the pose there is at most 25 times the fit's covariance scale above the cost at the fit. The pose there SHALL pass every check of a fit, and it SHALL then be a solution like any other, with its covariance widened along that direction by a sigma as long as the step back and at least `prior_sigma_xy_m` (0.5 m). In every other case the frame SHALL give no pose. The single fit (`mode=tracking`) SHALL NOT do this. A frame for which a fit is within the limits SHALL give the same pose and covariance as without this rule. The status SHALL carry `held=1` when a fit was taken back in the last frame and `held=0` otherwise (`held=1` can come without a pose, when the result is ambiguous: `acquire=ambiguous`), and so SHALL the frame dump, as the last field of a frame's line.

#### Scenario: A stop where the lines hardly fix along, right estimate
- **WHEN** a confirmed rover stands where only the first decimetres of a turn fix its place along the lane, its sigma along is 0.035 m, its estimate is 8 mm off along the lane, not more than 1.5 mm off across it and exact in yaw, and every fit ends about 0.2 m along the lane from it at a sigma along of 0.5 m
- **THEN** a pose SHALL be published within 1 cm of the estimate along the lane with a sigma along of at least 0.5 m and `held=1`, and the position SHALL stay confirmed

#### Scenario: The same stop, estimate off along the lane
- **WHEN** the rover stands at the same place, its odometry stands, and the estimate is 0.25 m ahead of it along the lane
- **THEN** no pose SHALL be published, the status SHALL say `held=0`, and the position SHALL be unconfirmed after `support_streak` (5) frames

#### Scenario: The same stop, estimate off across the lane
- **WHEN** the rover stands at the same place and the estimate is right along the lane and 0.05 m off across it, which the lines fix to a few millimetres
- **THEN** no pose SHALL be published and the status SHALL say `held=0`

#### Scenario: A carried rover whose lines fix along
- **WHEN** a confirmed rover is carried 0.30 m along the lane while its odometry stands, and the turn in view fixes the place along the lane
- **THEN** no pose SHALL be published and the position SHALL be unconfirmed after `support_streak` (5) frames

#### Scenario: More than the correction is wrong
- **WHEN** a fit is beyond the correction limit and its share of points on lines is below the limit too
- **THEN** it SHALL NOT be taken back
