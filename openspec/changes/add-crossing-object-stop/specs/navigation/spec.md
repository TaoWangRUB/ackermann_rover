## ADDED Requirements

### Requirement: The lane controller stops for an object coming into its path
With `run_out_watch` true the lane controller FollowLane SHALL follow the hits of the scan on
`run_out_scan_topic` that lie beside the band its footprint sweeps (up to `run_out_width_m` outside
it) and ahead of the footprint's front (up to the scan's reach), in the costmap's frame, from scan
to scan. For a group of hits whose gap to the band shrinks at `run_out_min_speed_mps` or more over
at least `run_out_min_time_s`, and that would enter the band no later than `run_out_time_margin_s`
after the rover has passed its station (and within `run_out_horizon_s`), FollowLane SHALL plan its
obstacle stop before a line across the road at the group's station (beyond the path's end, at the
object's front towards the rover), SHALL hold there, and SHALL drive on once the line is gone. A
group of one scan SHALL NOT be counted where the object's end towards the lane may be hidden: where
none of its hits is more than 0.10 m short of the range limit (`run_out_range_m`, or the scan's own
maximum if that is less); where a hit within 0.10 m of that limit lies more than 0.01 m nearer to
the lane than the nearest hit short of it; or where an end of the group that is less than 0.01 m
farther from the lane than that nearest hit lies on the first or last three rays of the field, or
beside a ray that returns something more than 0.10 m nearer, something below the scan's lowest
range, or no value (one ray without a value alone is looked past). A line SHALL stay for
`run_out_hold_s` after its group last qualified. With lane borrowing on, FollowLane SHALL NOT pass a
stop line through the oncoming lane. With lane borrowing on and an oncoming lane known, FollowLane
SHALL also follow over the whole road every group whose gap to the band shrank so, whether or not it
set a line, and SHALL start no pass while such an object ahead reaches beyond the band on the
oncoming side or moves towards that side. The object SHALL be given up when it has left the road,
when it has left the own lane on the side away from the oncoming lane, when base_link has passed it,
or when it stands and has not been seen for `run_out_horizon_s`. The package default of
`run_out_watch` SHALL be false, and with it false FollowLane SHALL behave exactly as without this
change.

#### Scenario: A walker crosses
- **WHEN** a 0.10 m box walks toward the lane at 0.15 m/s from 0.23 m outside the band while the
  rover approaches at 2.0 m/s and the box comes into the scan's range 2.5 m ahead of the camera
- **THEN** FollowLane SHALL command braking before the box is inside the band, SHALL stop
  without touching it, and SHALL drive on after the box has left the band

#### Scenario: A walker crosses while a pass could start
- **WHEN** lane borrowing is on, no oncoming traffic is assumed and a walker comes from the right
  across the lane ahead
- **THEN** no pass SHALL start while the walker is on the road, and the rover SHALL stop for it and
  drive on in its own lane without touching it

#### Scenario: A standing object beside the lane
- **WHEN** the rover drives past a box that stands beside the lane, on a straight and in a curve
- **THEN** no stop line SHALL be set and the speed SHALL equal the speed without the watch

#### Scenario: A correction of the localisation
- **WHEN** the transform from the path's frame to the costmap's frame jumps by 0.03 m between two
  control cycles while a box stands beside the lane
- **THEN** no stop line SHALL be set

#### Scenario: Package defaults
- **WHEN** the plugin is configured with no parameters set
- **THEN** `run_out_watch` SHALL be false, no scan SHALL be subscribed for it, and every earlier
  closed-loop and plugin test SHALL give the same numbers as before
