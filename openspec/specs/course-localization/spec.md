# course-localization Specification

## Purpose
Where the rover is on a course: its position from markers and lane markings, how a start without markers is confirmed, and what happens when the lane markings fall silent.
## Requirements
### Requirement: Lane camera silence ends the confirmation
With lane poses on (`lane_pose_topic` set), `course_localizer` SHALL turn a confirmed position into `unconfirmed` when, for more than `lane_silent_s` (default 2.0 s, on the node's clock, simulated time in the simulator; 0 switches the rule off), no lane frame arrived and, with markers in use (`use_markers`), no valid marker fit either. A lane frame SHALL be a lane pose handed to the tracker (at its image stamp) or a new frame in the lane node's status (`frames` counter, at reception), whatever its outcome: a frame without a pose (no line in view) SHALL NOT count as silence. The detail SHALL be `no longer backed: no lane frame for <x> s (lane camera or lane node silent)`, with markers in use `no lane frame and no marker fit for <x> s (lane camera or lane node silent)`, followed by the usual "not yet backed" text of an unconfirmed position. The covariance SHALL NOT be widened. The rule SHALL be checked on every tracker call, the odometry tick included, so that it acts while no lane message arrives and while the rover stands. It SHALL only act on a confirmed position; an unconfirmed position SHALL be confirmed again only by the existing rules (`confirm_min_lane_poses` accepted lane poses since the change, or a valid marker fit). The status format SHALL be unchanged.

#### Scenario: Lane node silent while driving
- **WHEN** the position is confirmed and no lane frame arrives while the rover drives at 0.3 m/s
- **THEN** the position SHALL still be confirmed after 1.9 s and SHALL be unconfirmed after 2.1 s with the detail `no longer backed: no lane frame for 2.1 s (lane camera or lane node silent)`, and the rover's sigmas SHALL be those the filter has without the rule

#### Scenario: Lane node silent at a standstill
- **WHEN** the position is confirmed, the rover stands and the lane node sends nothing
- **THEN** the status SHALL say `position=unconfirmed` and `state=not_initialised` with that detail within `lane_silent_s` plus one status period, and a lane goal sent then SHALL be refused by the Nav2 guard with code 91 and the detail in `error_msg`

#### Scenario: No line in view
- **WHEN** the position is confirmed and the lane node keeps sending frames without a pose (too few points for a fit) while the rover drives 1.5 m
- **THEN** the position SHALL stay confirmed

#### Scenario: Marker fits while the lane node is silent
- **WHEN** markers are in use, the position is confirmed and the lane node is silent while valid marker fits arrive at least every `lane_silent_s`
- **THEN** the position SHALL stay confirmed, and SHALL become unconfirmed with the detail `no longer backed: no lane frame and no marker fit for <x> s (lane camera or lane node silent)` once the fits stop for more than `lane_silent_s` as well

#### Scenario: Lane frames come back
- **WHEN** the position became unconfirmed by the rule and the lane node sends frames again
- **THEN** frames alone SHALL NOT confirm it, and the fifth accepted lane pose after the change SHALL confirm it

#### Scenario: Rule off
- **WHEN** `lane_silent_s` is 0 and no lane frame arrives for 60 s
- **THEN** the rule SHALL NOT change the position

### Requirement: Lane marking detection and line fit
A node `lane_marking_localizer` (C++, component `course_map::LaneMarkingLocalizer` and executable) SHALL detect the painted lines in the colour image (at most `max_rate_hz`, default 5 frames/s by image stamp), place them on the floor (`base_height_m` below the base frame, at most `range_m`, default 2.2 m ahead), leave out floor points hidden by marker plates, objects or walls of the semantic map, and fit the rover's pose in the course frame to the lines of the semantic map of the same paint (start: TF course -> base frame at the image stamp; point-to-line residuals, gate 0.12 m, Huber weights, at most 5 Gauss-Newton rounds, weak prior). It SHALL publish the pose with its covariance only for a valid fit (enough points on lines, inlier RMS, correction within 0.15 m and 6 deg), the floor points (base frame, paint, matched and used flags) only while someone subscribes, and a latched `key=value` status with the reason of an invalid fit and the time per frame.

#### Scenario: Lines straight ahead
- **WHEN** the camera sees the two edge lines and the centre line of a straight lane and the start pose is 7 cm and 1 deg off
- **THEN** the fit SHALL put the rover within 1 cm across the lane and 0.5 deg in yaw and SHALL report a large uncertainty along the lane

#### Scenario: Only lines across the lane in view
- **WHEN** the only lines in view cross the lane (a junction mouth)
- **THEN** the published covariance SHALL show the position across the lane as unknown (standard deviation of decimetres), so that a filter does not take it

#### Scenario: Invalid fit
- **WHEN** fewer than `min_points` points lie on a line, or the correction is larger than its limit
- **THEN** no pose SHALL be published and the status SHALL say why

### Requirement: Course position from markers, odometry and lines
With `lane_pose_topic` set, `course_localizer` SHALL estimate course -> odom with a filter: it SHALL start at the first valid marker fit, take later marker fits (composed with map -> odom) by covariance intersection so that a repeated fit does not count as new information, grow its uncertainty with the distance driven at the rover's position and a little with time, and take every lane pose (Kalman update, composed with odom -> base frame at the pose's stamp) whose Mahalanobis distance is within the chi-square gate (3 dof, 99 %). It SHALL send course -> map as that estimate composed with each map -> odom RTAB-Map sends, with that map -> odom's stamp. With `lane_pose_topic` empty (the default) the node, its TF and its status SHALL be exactly as without lane poses.

#### Scenario: Lines off, as before
- **WHEN** `lane_pose_topic` is empty
- **THEN** course -> map SHALL be the marker fit and the status SHALL have no lane keys

#### Scenario: RTAB-Map corrects map -> odom
- **WHEN** map -> odom jumps by 10 cm and 1 deg while the rover stands and the lines still see it where it is
- **THEN** the rover's pose in the course frame (course -> map -> odom -> base) SHALL not move by more than 2 mm

#### Scenario: Repeated marker fits do not outvote the lines
- **WHEN** RTAB-Map repeats a marker fit 3 cm and 1.7 deg off once a second and the lines see the true pose four times a second
- **THEN** no lane pose SHALL be rejected and the estimate SHALL converge to the lines within 1 cm and 0.2 deg

#### Scenario: Lane pose far off
- **WHEN** a lane pose is 0.5 m across the lane from the estimate with a standard deviation of 5 mm
- **THEN** it SHALL be rejected and counted in the status (`lane_rejected`), and course -> map SHALL not change

### Requirement: Test settings for the course position
`course_localizer` SHALL offer the test setting `test_ignore_marker_fits_after_first` (default false): with lane poses, only the first valid marker fit counts and later fits, valid or not, do not change the estimate or the initialised state. The generator SHALL offer shifted marker positions (`<sigma_m>[,<seed>]`, normal error per axis, fixed by the seed) for the localizer while the world keeps the true markers.

#### Scenario: Later fits ignored
- **WHEN** the setting is on and a fit 10 cm off or an empty landmark list arrives after the first fit
- **THEN** course -> map SHALL not change and the state SHALL stay initialised; the status SHALL carry `test_markers_after_first=ignored`

### Requirement: Course position states
With its filter running (lane poses on, `start_mode` other than `markers`, or `use_markers` false), `course_localizer` SHALL keep the position in one of three states and report it in the status as `position=unknown|unconfirmed|confirmed`, with `source=markers|place|pose|remembered|initial_pose` and the rover's `sigma_along_m`, `sigma_across_m`, `sigma_yaw_deg`. `state=initialised` SHALL be sent if and only if the position is confirmed. `course -> map` SHALL be sent while the position is not unknown. A prior SHALL make the position unconfirmed; at least `confirm_min_lane_poses` (5) accepted lane poses since the prior, none of the last 5 lane outcomes ambiguous, sigma across <= 0.03 m, sigma yaw <= 1.5 deg and at least `support_min_share` (0.5) of the last `support_window` (20) counted lane frames giving an accepted lane pose, or a valid marker fit, SHALL confirm it. A lane frame SHALL count once: a lane pose when the tracker handles it (accepted when the gate accepts it, refused otherwise, whatever its points), a frame without a pose (from the lane node's cumulative `frames` and `published` counters) as refused when it had at least `support_min_points` (40) points, a frame the node cannot tell apart in a status covering several frames as a frame only; the order in which a frame's pose and its status arrive SHALL NOT change the count. Without `lane_status_topic` lane poses SHALL make no support entries. A valid marker fit SHALL replace the state unless the position is confirmed. A confirmed position SHALL become unconfirmed when sigma across exceeds 0.08 m, after 4.0 m of driving without an accepted lane pose or marker fit (driven distance counted only when the odometry moved more than 1 cm), or when a full window of such frames has an accepted share below `support_min_share` or the last `support_streak` (5) such frames all gave no accepted lane pose; on the two support rules the state covariance SHALL be widened once by the start sigmas (`start_sigma_xy_m` along and across, `start_sigma_yaw_deg`, rover frame) and the next lane pose SHALL count as a new view. An unconfirmed position SHALL become unknown when a sigma exceeds half the largest lane search window, 20 s after the prior with lane frames arriving and no lane pose accepted, or after 20 s of such frames with the accepted share below `support_min_share`. The covariance SHALL grow with time (`process_sigma_xy_m_per_sqrt_s`, `process_sigma_yaw_deg_per_sqrt_s`) only while the odometry moves: once the odometry has stood within 5 mm and 0.3 deg of its anchor for 2 s, the time term SHALL add nothing until the odometry leaves that anchor, and the first tick after that SHALL add the time of one tick, not that of the stop; the per-metre terms SHALL be unchanged.

#### Scenario: Place start backed by the lines
- **WHEN** the node starts with `start_mode` place and no markers and five lane poses where the rover is arrive
- **THEN** the status SHALL go from `position=unconfirmed;...;state=not_initialised` to `position=confirmed` with `state=initialised`, and course -> map SHALL put the rover at the place meanwhile

#### Scenario: A wrong remembered pose and a marker fit
- **WHEN** the position is unconfirmed from a remembered pose 4 m off and a valid marker fit arrives
- **THEN** the position SHALL be confirmed at the marker fit with `source=markers`

#### Scenario: Lines that stop agreeing
- **WHEN** the position is confirmed and 20 lane frames with enough points arrive of which fewer than half give an accepted lane pose
- **THEN** the position SHALL become unconfirmed and the detail SHALL say how many of the last frames agreed

#### Scenario: Status before pose
- **WHEN** the lane node's status of each frame arrives before that frame's lane pose for 30 frames, every pose accepted, the rover standing
- **THEN** the support share SHALL be `1.00/20` and the pose file SHALL be written at that stop

#### Scenario: A wrong state that refuses the good fits
- **WHEN** the position is confirmed and the last 5 lane frames with enough points gave no accepted lane pose while the share of the last 20 is still above half
- **THEN** the position SHALL become unconfirmed, the detail SHALL say so and that the covariance was widened, and 5 accepted lane poses SHALL confirm it again

#### Scenario: The same view again
- **WHEN** the rover stands still and the lane node sends lane poses of the same view (odometry within `same_view_xy_m` 0.02 m and `same_view_yaw_deg` 1 deg of the last lane pose fused as a new view)
- **THEN** they SHALL count as accepted lane poses, the rover's covariance SHALL NOT go below that of one such pose, and the estimate SHALL NOT move in a direction where it is already more precise than the pose

#### Scenario: Standing for hours
- **WHEN** the position is confirmed and the rover and its odometry stand for 3 h, with lines in view that carry nothing along or with no line in view
- **THEN** the rover's sigmas SHALL stay those of 2 s after the stop, the position SHALL stay confirmed, and a streak of refused lane frames after that SHALL make it unconfirmed, not unknown

#### Scenario: Lines that do not agree
- **WHEN** lane frames arrive for longer than `confirm_timeout_s` after the prior and none gives an accepted lane pose
- **THEN** the position SHALL become unknown, course -> map and the pose SHALL no longer be sent, and the detail SHALL say that the given position does not agree with the lines in view

### Requirement: Start modes and the initial pose
`course_localizer` SHALL take its first position from `start_mode`: `markers` (default; with lane poses off and markers in use the node SHALL behave exactly as before), `place` and `pose` (`start_pose` [x, y, yaw_deg]), `remembered` (the pose file), `auto` (remembered if the file is valid, else markers if in use, else unknown). A prior SHALL have the sigmas `start_sigma_xy_m` (0.10) and `start_sigma_yaw_deg` (10) and SHALL enter the filter through the lever arm from the rover to the odometry origin (state = prior * q^-1, covariance H^-1 Sigma H^-T) once odom -> base is in TF. A PoseWithCovarianceStamped in the course frame on `initial_pose_topic` SHALL set a new prior at any time while the filter runs (all-zero covariance: the default sigmas). `use_markers` false SHALL ignore the landmarks completely; with markers in use only a position from the markers SHALL be dropped by an invalid fit or the labels timeout. The test setting `test_start_error` [along_m, across_m, yaw_deg] SHALL be added to the start prior and shown in the status.

#### Scenario: Labels timeout with a position from a place
- **WHEN** the position came from a place, the lines confirmed it, a marker fit was mixed in and the labels stop
- **THEN** the position SHALL stay confirmed; with a position from the markers (including a place start that a marker fit replaced before it was confirmed) it SHALL become unknown as before

#### Scenario: Initial pose
- **WHEN** an initial pose with an all-zero covariance arrives while the position is unknown
- **THEN** the position SHALL be unconfirmed with `source=initial_pose`, sigma along 0.100 m and sigma yaw 10.00 deg

### Requirement: Remembered course position
With `pose_file` set, `course_localizer` SHALL write the confirmed position (course name, hash of its semantic map, x, y, yaw_deg, the three sigmas, wall time, format) atomically once per stop of 2 s and at shutdown; with `lane_status_topic` set, only when since the stop at least `pose_file_min_lane_frames` (5) counted lane frames gave an accepted lane pose and none counted as refused. The file SHALL be removed once the odometry is more than `remembered_min_sigma_xy_m` or `remembered_min_sigma_yaw_deg` from the odometry at the write; a file present at start SHALL be tied to the first odometry in the same way. `remembered` and `auto` SHALL use the file only when it parses and course name and hash match, with sigmas of at least `remembered_min_sigma_xy_m` (0.05) and `remembered_min_sigma_yaw_deg` (3).

#### Scenario: Restart where it stood
- **WHEN** the node stood confirmed for 2 s with a pose file and is started again with `start_mode` remembered
- **THEN** the position SHALL be unconfirmed at the written pose with `source=remembered` and sigmas of at least 5 cm and 3 deg

#### Scenario: Remembered start after a long stop
- **WHEN** the rover stood confirmed with a pose file for longer than the time noise would need to take sigma along beyond 0.25 m, and the node is then stopped and started again with `start_mode` remembered
- **THEN** the file SHALL hold the sigmas of the stop and the lines in view SHALL confirm the position

#### Scenario: A refused lane frame at the stop
- **WHEN** the rover stands confirmed and one lane frame with enough points since the stop gave no accepted lane pose
- **THEN** no pose file SHALL be written for that stop

#### Scenario: The rover leaves the place of the file
- **WHEN** the pose file was written at a stop (or was present at start) and the odometry then moves 0.2 m
- **THEN** the file SHALL be removed, and a node started next with `start_mode` remembered SHALL be unknown with "no remembered pose" in the detail

#### Scenario: File of another course
- **WHEN** the file's course name or lane map hash differs
- **THEN** the file SHALL not be used and the detail SHALL say why

### Requirement: Lane search as wide as the uncertainty
`lane_marking_localizer` SHALL read the stack's covariance from `course_pose_topic`. With no such message within `course_pose_timeout_s`, or sigma xy <= `acquire_sigma_xy_m` (0.02) and sigma yaw <= `acquire_sigma_yaw_deg` (1), it SHALL run the single fit as before. Otherwise it SHALL search a window of +-2.5 sigma (at most `acquire_max_xy_m` 0.5 and `acquire_max_yaw_deg` 25) with a coarse grid score, refine the best maxima, and publish a pose only for a unique solution with at least 60 % of the points and 40 points on lines: another solution about as good (matched fraction within 0.10) more than 0.10 m across or 3 deg away that is not on the same ridge SHALL give no pose and `acquire=ambiguous`; a second solution on the same ridge SHALL widen the covariance. In both cases the covariance SHALL be widened along its weakest direction to the second moment of the cost profile there (weights exp(-delta cost / (2 s)), s the factor the fit put on its own covariance) when that exceeds the fit's variance by 20 %. Both branches SHALL use only points up to `fit_max_x_m` (2.3 m) ahead of base_link. The reported covariance SHALL come from the fit's information without the m points that contribute most to its weakest direction (m = max(`fit_support_min_points` 3, `fit_support_share` 0.03 x matched points), chosen twice: again after the weakest direction without them is recomputed); the pose SHALL be unchanged by this. The status SHALL carry `mode`, `candidates`, `refined`, `best_fraction`, `second_fraction` and `acquire`.

#### Scenario: Small uncertainty
- **WHEN** the covariance is within the tracking thresholds or no pose message arrives
- **THEN** the pose SHALL be identical to the single fit on the points within `fit_max_x_m`, and so SHALL the covariance where the cost profile is the quadratic the fit describes and the weakest direction rests on more than m points

#### Scenario: One far point carries along
- **WHEN** the lines in view fix across and yaw and a single far point on an oblique segment is all that fixes along
- **THEN** the reported sigma along SHALL be at the weak prior's level (0.5 m) and the pose SHALL be the fit's

#### Scenario: A second minimum close by
- **WHEN** the map has a second line of the same paint 1 cm beyond the one the rover sees and gives the along position
- **THEN** the covariance along SHALL be widened to cover both

#### Scenario: Two places that look the same
- **WHEN** the window holds two equally good places 0.3 m apart across
- **THEN** no pose SHALL be published and the status SHALL say `acquire=ambiguous`

#### Scenario: Wide prior
- **WHEN** the prior is 0.17 m, 0.11 m and 7 deg off and the lines in view fix the pose
- **THEN** the published pose SHALL be within 1 cm and 0.3 deg of the truth

### Requirement: Fused minus fit at the base
With lane poses on, the localizer's status SHALL report how far the fused course position moved the rover from where the marker fit puts it as `fused_minus_fit_along_m` and `fused_minus_fit_across_m`: base_frame's position through the fused `course -> map` minus its position through the fit, both with the newest `map -> odom -> base_frame`, along and across the fused heading of base_frame, and `fused_minus_fit_yaw_deg` as before. The two distances SHALL be empty without a valid fit or without `odom -> base_frame`. The keys `fused_minus_fit_x_m` and `fused_minus_fit_y_m` SHALL no longer be sent.

#### Scenario: Fit turned about the rover
- **WHEN** the fit puts the rover where it is with a heading 2 deg off, and the lines correct the heading
- **THEN** along and across SHALL be within 4 mm of zero although the two `course -> map` transforms are more than 3 cm apart, and `fused_minus_fit_yaw_deg` SHALL be about -2

### Requirement: Stop error at base_link
`lane_deviation.py` SHALL measure Gazebo's true pose of the rover's base_link (the rear axle centre, the rover model's frame; a non-zero offset of the link `<model>/base_link` in pose/info SHALL be applied) and say so in its output. With `--goal X Y YAW_DEG` (course frame) it SHALL report where base_link stood when it ended: `stop_error_along_m` (past the goal positive) and `stop_error_across_m` (left of the goal heading positive) along and across the goal heading, and `stop_error_yaw_deg`, in its table and in its RESULT line.

#### Scenario: Stopped short and to the right
- **WHEN** the rover stands 5 cm short of a goal heading west and 5 cm to the right of it
- **THEN** `stop_error_along_m` SHALL be -0.05 and `stop_error_across_m` -0.05

### Requirement: Course file
A course SHALL be described by one YAML file (format 1, or format 2 of change `add-course-lane-world`, which keeps all of format 1 and adds the road layout) holding its name, its frame (`course`), optionally the pose of the course frame in the simulation world, and its fiducial markers: dictionary, size, detection range and per marker an id greater than zero, the position of the marker face and the direction it faces, in the course frame. Format 1 SHALL refuse lanes and unknown keys.

#### Scenario: Invalid marker id
- **WHEN** a course file lists marker id 0, an id outside the dictionary or an id twice
- **THEN** loading the course SHALL fail with a message naming the marker

#### Scenario: Lanes in a format 1 file
- **WHEN** a course file of format 1 contains `lanes`
- **THEN** loading SHALL fail and say that lanes are reserved for a later format

### Requirement: Generation from one source
The generator SHALL derive the RTAB-Map marker detection settings, the localiser parameters and, in simulation, the Gazebo world with the markers from the course file at launch, into a temporary directory. Generating the settings and the localiser parameters SHALL NOT need OpenCV.

#### Scenario: Settings on a machine without OpenCV
- **WHEN** the settings are generated where `cv2` cannot be imported
- **THEN** the RTAB-Map settings and the localiser parameters SHALL be written

#### Scenario: Simulation world
- **WHEN** a world is generated from a course with a simulation pose and a base world, and the course has no hall (a course with a hall: see `add-course-lane-world`)
- **THEN** the world SHALL be the base world, same world name, plus one static model per marker at the course position mapped into the world, its pattern drawn from the course's dictionary

### Requirement: Course to map alignment
The localiser SHALL fit the transform `course -> map` in 2D (x, y, yaw) from the positions of the landmarks RTAB-Map reports for markers that are in the course file. It SHALL ignore landmark ids that are not in the course file, need at least two markers that agree and a minimum baseline between them, reject a fit whose RMS residual is above a threshold, and leave out a marker that disagrees with the others. Marker orientation SHALL NOT be used. All thresholds SHALL be parameters.

#### Scenario: Two known markers in view
- **WHEN** the rover stands with two known markers 1.0 to 1.2 m in view
- **THEN** the localiser SHALL be initialised within 5 s of RTAB-Map's first update, and the pose of `ackermann/base_link` in `course` SHALL be within 5 cm and 3 degrees of the true pose

#### Scenario: One marker
- **WHEN** RTAB-Map has a landmark for only one known marker
- **THEN** the localiser SHALL stay not initialised until a second known marker has been seen

#### Scenario: Unknown ids
- **WHEN** RTAB-Map reports landmarks whose ids are not in the course file
- **THEN** they SHALL NOT be used and SHALL be listed in the state as unknown

### Requirement: Position known or unknown
The localiser SHALL publish a latched state (`std_msgs/String`, `key=value;...` with `detail` last) that says initialised or not initialised, the markers used and the fit residual. Without its filter (no lane poses, `start_mode` `markers`, `use_markers` true) it SHALL publish TF `course -> map` only while initialised, and SHALL return to not initialised when RTAB-Map's landmarks are gone (reset) or RTAB-Map sends nothing for a timeout. With its filter running the position SHALL be `unknown`, `unconfirmed` or `confirmed`, initialised SHALL mean confirmed, TF `course -> map` SHALL be published while the position is not unknown, and a reset of RTAB-Map or the timeout SHALL take back only a position the markers gave.

#### Scenario: No marker in view
- **WHEN** no known marker has been seen and no other position source is given
- **THEN** the state SHALL be not initialised and no `course -> map` transform SHALL be published

#### Scenario: RTAB-Map reset
- **WHEN** RTAB-Map is reset and its landmarks vanish while the position comes from the markers
- **THEN** the state SHALL become not initialised and `course -> map` SHALL no longer be published

#### Scenario: RTAB-Map re-optimises its map
- **WHEN** the localiser is initialised and RTAB-Map closes a loop or adds a proximity link, which re-optimises its map
- **THEN** the known markers SHALL stay among RTAB-Map's landmarks and the localiser SHALL stay initialised, with the pose still within 5 cm and 3 degrees of the true pose

### Requirement: Light on the rover
The localiser SHALL NOT subscribe to an image topic.

#### Scenario: Subscriptions
- **WHEN** the localiser runs
- **THEN** its input topics SHALL be RTAB-Map's `/labels` (with markers in use) and, with its filter running, `/tf`, `/tf_static`, the initial pose topic and, when they are set, the lane pose and lane status topics; none SHALL be an image topic

### Requirement: RTAB-Map's map stays its own
The course SHALL NOT move RTAB-Map's `map` frame onto the course frame: no `Marker/Priors`, `Optimizer/PriorsIgnored` untouched, and nothing but RTAB-Map publishes `map -> odom`. The markers SHALL enter RTAB-Map's graph as landmarks with position only (`Marker/VarianceOrientationIgnored`), so a marker seen again may correct RTAB-Map's map like a loop closure.

#### Scenario: Standing and a short move
- **WHEN** the rover stands with two markers in view and then turns by 25 degrees, once with the course and once without it on the same world and timeline
- **THEN** `map -> odom` SHALL be within 2 cm and 0.5 degrees between the two runs

### Requirement: Route graph from the lane map
For a course with roads the generator SHALL write `route_graph.geojson` beside the lane map: nodes (frame `course`) along the centre line of every lane and junction connector in driving direction at most 0.25 m apart, directed edges between consecutive nodes, one shared node where a piece ends and its successors begin. A course without roads SHALL get none. A piece that does not end where its successor starts SHALL be refused.

#### Scenario: Reachability and direction
- **WHEN** the graph of the hall course is built
- **THEN** every lane and connector SHALL be on a route from place `start`, no edge SHALL run against its lane's direction, and the route from `start` to `goal_cross` SHALL be `loop/F0`, `J1/through_left`, `cross/F0`

### Requirement: Deviation from the lane centre
A script SHALL measure the true sideways deviation of the rover from the lane centre from Gazebo's pose and the lane map, and print the mean, 95 % and maximum per section type (straight, curve, junction).

#### Scenario: Opposite lane
- **WHEN** the rover heads along a lane's centre line in the opposite direction
- **THEN** the deviation SHALL be measured against the lane it heads along, not the one it is on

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

