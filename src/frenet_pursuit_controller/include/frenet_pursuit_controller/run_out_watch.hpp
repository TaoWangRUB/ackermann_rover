// The run-out watch (ROS-free): FollowLane stops for an object that comes into its path
// (openspec change add-crossing-object-stop, design D1-D5).
//
// The costmap knows where an obstacle is once it is inside the band the footprint sweeps; at
// 2.0 m/s that is too late for a walker that steps in from the side. The watch reads the depth
// scan itself, follows the hits beside the band from scan to scan and puts a stop line across the
// road before an object whose gap to the band shrinks so that it enters the band before the rover
// has passed it. The plugin adds the lines to its collision test, so FollowLane plans its normal
// obstacle stop before them.
//
// Everything is in one frame, the costmap's (odom: no jumps when the localisation corrects the
// map-to-odom transform). Per control cycle the caller gives the reference line ahead of the rover
// in that frame (beginCycle), then the scans queued since the last cycle (addScan), then asks for
// the lines (evaluate).
//
// - A hit counts (D2) when it is within range_m of the sensor, its station on the reference is
//   ahead of the footprint's front, and its distance from the lane centre is between the band (the
//   footprint's half width) and the band plus width_m. The scan's points are first filtered by
//   range and by a box around the reference ahead; only those are projected.
//   D2 limited the stations to collision_check_length_m ahead of base_link; the watch takes every
//   station the cycle's reference covers (the caller gives it out to the scan's reach): the
//   motion is then known 0.2 m earlier, and a line beyond the checked length stops nothing until
//   the plan's check reaches it.
// - Consecutive counted hits less than group_gap_m apart form a group (at least group_min_hits). A
//   group's place is its hit nearest to the lane centre: for a face parallel to the lane that does
//   not change as more of the face comes into view. Where the scan cuts an object, its nearest
//   visible hit moves with the cut, not with the object: a group is not used when a hit within
//   edge_m of the range limit lies more than edge_tolerance_m nearer to the lane than the place
//   (the nearest hit short of it), or when its first or last hit, next to a ray that returns
//   something more than edge_m in front of it, nothing measurable or lies at the field's edge (the
//   first and last three rays), is within edge_tolerance_m as near to the lane as the place: there
//   the object may go on towards the lane behind the cut (simulator 2026-12-12: course markers,
//   0.20 m boards 0.50 m from the lane centre, turned to it, came in at 0.3-0.4 m/s while they
//   entered the 2.5 m range, and on a curve while the shadow of a car the rover followed moved
//   across them). Where the cut lies on the side away from the lane, the place is a true extreme:
//   a walker stepping out from behind a parked van is followed while the van still hides its far
//   side; a face parallel to the lane, whose nearest hit falls anywhere along it with the depth
//   noise, stays in view.
// - Groups are matched from scan to scan to the track whose last place is nearest (within
//   match_m). A track keeps its places (costmap frame) of the last window_s.
// - At each cycle every kept place is projected with the cycle's reference (D3), so a correction
//   of the transform moves all of them together and gives no motion. The approach speed is minus
//   the least-squares slope of the gap (distance from the lane centre less the band). A track is
//   coming in when it spans at least min_time_s with at least min_scans places, the approach speed
//   is at least min_speed_mps and the fitted gap fell by at least min_drop_m over the span.
// - Entry time = the fitted gap now / approach speed; passing time = (the object's station - the
//   rover's + the footprint's rear + pass_extra_m) / max(measured speed, v_min) (D4). A stop line
//   is set when the entry time is at most the passing time plus time_margin_s and at most
//   horizon_s. It crosses the road at the object's station, perpendicular to the reference, out
//   to road_half_width on both sides, and stays hold_s after its track last qualified (D5).
#ifndef FRENET_PURSUIT_CONTROLLER__RUN_OUT_WATCH_HPP_
#define FRENET_PURSUIT_CONTROLLER__RUN_OUT_WATCH_HPP_

#include <deque>
#include <limits>
#include <vector>

#include "frenet_pursuit_controller/reference_line.hpp"
#include "frenet_pursuit_controller/seen_space.hpp"

namespace frenet_pursuit_controller
{

struct RunOutParams
{
  double range_m{2.5};          ///< hits up to this far from the sensor
  double width_m{0.40};         ///< watched strip beside the band
  double window_s{0.35};        ///< places kept per track
  double min_time_s{0.25};      ///< a track spans at least this ...
  int min_scans{6};             ///< ... with at least this many places
  double min_speed_mps{0.06};   ///< lowest approach speed that counts
  double min_drop_m{0.02};      ///< the fitted gap fell at least this much over the span
  double time_margin_s{0.5};    ///< entry up to this long after the rover has passed
  double horizon_s{3.0};        ///< entry at most this far ahead in time
  double hold_s{0.6};           ///< a line stays this long after its track last qualified
  double group_gap_m{0.08};     ///< consecutive hits closer than this are one group
  int group_min_hits{3};
  double match_m{0.15};         ///< a group continues the track whose last place is this near
  double pass_extra_m{0.10};    ///< the rover has passed once its rear is this far beyond
  /// Where the scan cuts an object (see the top of this file): the range limit's zone and the
  /// step in range to an occluder; the lateral tolerance (depth noise).
  double edge_m{0.10};
  double edge_tolerance_m{0.01};
};

/// One station of the reference line in the costmap's frame.
struct RunOutStation
{
  double s{0.0};
  double x{0.0};
  double y{0.0};
};

/// What a control cycle gives the watch.
struct RunOutCycle
{
  /// The reference line ahead, stations in increasing s (at least two to watch anything).
  std::vector<RunOutStation> reference;
  double s_base{0.0};     ///< base_link's station
  double v{0.0};          ///< measured speed
  double v_min{0.30};     ///< the passing time is computed with at least this speed
  double front{0.0};      ///< footprint from base_link: front, rear, half width (the band)
  double rear{0.0};
  double half_width{0.0};
  double road_half_width{0.6};  ///< a line reaches this far either side of the lane centre
};

/// A stop line and the track that set it (for the log).
struct RunOutLine
{
  int track{0};
  Point2 a;
  Point2 b;
  double s{0.0};              ///< the object's station
  double ahead_m{0.0};        ///< from base_link, when last qualified
  double gap_m{0.0};          ///< to the band, fitted, now
  double approach_mps{0.0};
  double entry_s{0.0};        ///< time until it is in the band
  double passing_s{0.0};      ///< time until the rover has passed it
  double t_set{0.0};
  double t_qualified{0.0};
};

/// The lines this cycle set and dropped.
struct RunOutEvents
{
  std::vector<RunOutLine> set;
  std::vector<RunOutLine> gone;
  /// The largest approach speed of a track with enough places this cycle (for tests and the log;
  /// -inf: none).
  double max_approach_mps{-std::numeric_limits<double>::infinity()};
};

class RunOutWatch
{
public:
  explicit RunOutWatch(const RunOutParams & params = RunOutParams())
  : p_(params) {}

  void setParams(const RunOutParams & params) {p_ = params;}
  const RunOutParams & params() const {return p_;}
  /// Forgets tracks and lines.
  void clear();

  /// The cycle's reference and the rover (before the cycle's scans).
  void beginCycle(const RunOutCycle & cycle);
  /// One scan taken at time t from the sensor at (sx, sy) heading syaw (costmap frame).
  void addScan(double t, double sx, double sy, double syaw, const ScanRays & rays);
  /// The lines at time t_now (after the cycle's scans).
  RunOutEvents evaluate(double t_now);

  const std::vector<RunOutLine> & lines() const {return lines_;}
  /// The polygon (costmap frame, vertices in order) touches a stop line.
  bool touches(const std::vector<Point2> & polygon) const;
  /// Number of tracks kept now (for tests and the cost measure).
  std::size_t trackCount() const {return tracks_.size();}
  /// Hits projected in the last addScan (for the cost measure).
  int lastProjected() const {return last_projected_;}

private:
  struct Place
  {
    double t;
    double x;
    double y;
  };
  struct Track
  {
    int id;
    std::deque<Place> places;
  };
  /// Station and signed lateral offset (left positive) of (x, y) on the cycle's reference; false
  /// beyond its ends.
  bool project(double x, double y, double * s, double * d) const;
  /// The reference's point and unit normal (left) at s.
  void pointAt(double s, Point2 * p, Point2 * n) const;

  RunOutParams p_;
  RunOutCycle c_;
  double box_x0_{0.0};
  double box_x1_{0.0};
  double box_y0_{0.0};
  double box_y1_{0.0};
  std::vector<Track> tracks_;
  std::vector<RunOutLine> lines_;
  int next_id_{1};
  int last_projected_{0};
};

/// The reference line's stations from s_from to s_to (clamped to the path, every step metres, the
/// last at s_to) moved into the costmap's frame by (tx, ty, tyaw): what beginCycle takes.
std::vector<RunOutStation> runOutReference(
  const ReferenceLine & ref, double s_from, double s_to, double step, double tx, double ty,
  double tyaw);

}  // namespace frenet_pursuit_controller

#endif  // FRENET_PURSUIT_CONTROLLER__RUN_OUT_WATCH_HPP_
