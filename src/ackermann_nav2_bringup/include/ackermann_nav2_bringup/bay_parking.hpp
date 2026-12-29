// Bay parking without ROS types (openspec change add-bay-parking, "As built"): the bays of the
// course's lane map, the hand-over pose on the lane beside a bay, a small geometric path from
// where the rover stands into the bay, and the check of the parked pose. The behaviour tree nodes
// BayGoal, BayParkingPath and ParkedInBay (plugins/bay_parking_nodes.cpp) and the unit tests use
// the same functions.
//
// The path (planBayPath): Dubins-type pieces of one turning radius, driven forward into a
// perpendicular bay (nose in) and in reverse into a parallel bay:
//   a straight of 0..max_lead_m, then arc - straight - arc (the four Dubins words LSL, LSR, RSL,
//   RSR), ending at the bay's parked pose; for a parallel bay the reverse part may end up to
//   max_pull_m beyond the parked pose (deeper in the bay), and a forward straight then pulls the
//   rover to it (one cusp).
//   For a perpendicular bay where no forward-only path keeps min_clearance_m, one reverse arc
//   from the start comes first (either way, up to max_reverse_deg), then the forward pieces above
//   from where it ends (one cusp; still nose in). Where a forward-only path keeps the margin it
//   is taken as before.
// Of all these candidates the one whose swept outline keeps the largest distance from the edge
// of the region "own lane + bay" wins (ties: the shorter one). A candidate whose outline comes
// closer than min_clearance_m to that edge, or leaves it, is not taken; when none is left the
// path is refused with the reason.
// Beside an occupied bay that is not enough: the controller's collision check, which looks at the
// padded footprint against the costmap's cells, stops the rover on such a path. With a
// ParkPathCheck (park_path_check.hpp) a path into or out of a perpendicular bay is only taken when
// that check stays free along it with room for the rover's tracking error.
#ifndef ACKERMANN_NAV2_BRINGUP__BAY_PARKING_HPP_
#define ACKERMANN_NAV2_BRINGUP__BAY_PARKING_HPP_

#include <string>
#include <vector>

namespace ackermann_nav2_bringup
{

class ParkPathCheck;   // park_path_check.hpp

struct Pose2
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct Point2
{
  double x{0.0};
  double y{0.0};
};

/// A bay of the lane map with the centre line of the lane beside it.
struct Bay
{
  std::string id;
  bool parallel{false};          ///< kind "parallel" (reverse in) or "perpendicular" (nose in)
  std::vector<Point2> polygon;   ///< the bay's painted rectangle (convex)
  Pose2 parked;                  ///< base_link when parked
  std::string lane;              ///< id of the lane piece beside the bay
  std::vector<Point2> lane_centre;   ///< its centre line, in driving direction
  double lane_half_width{0.2};
  /// The junction whose zone the lane piece itself lies in, and the junctions whose zones begin
  /// where it starts / ends along the road (empty: none). handoverPose refuses such a zone.
  std::string lane_junction;
  std::string junction_before;
  std::string junction_after;
  /// The lane beside it for the other direction (the piece's `opposite`); empty: none. Only the
  /// way out uses it (planBayExit).
  std::string oncoming_lane;
  std::vector<Point2> oncoming_centre;   ///< its centre line, in its own driving direction
};

/// The bays of a lane map (course_map's lane_map.json) and its frame. ok() false: error says why.
struct LaneMapBays
{
  std::string frame_id;
  std::vector<Bay> bays;
  std::string error;
  bool ok() const {return error.empty();}
};

/// Reads the bays from the text of a lane_map.json. A bay's lane is the lane piece of the bay's
/// road on the bay's side (right-hand traffic: forward lane for a bay on the right) whose centre
/// line passes nearest to the bay's parked pose.
LaneMapBays parseLaneMapBays(const std::string & json_text);
LaneMapBays loadLaneMapBays(const std::string & path);

/// The bay whose polygon holds (x, y) (edges count as inside), or nullptr.
const Bay * bayAt(const LaneMapBays & map, double x, double y);
const Bay * bayById(const LaneMapBays & map, const std::string & id);

bool insidePolygon(const std::vector<Point2> & polygon, double x, double y);

/// The hand-over pose on the bay's lane centre, heading along the lane: perpendicular_m before
/// the parked pose's projection on the lane (perpendicular bay), parallel_m past it (parallel
/// bay). False (with the reason) when that point is off the lane piece, lies in a junction's zone
/// (the lane map cuts the lanes at the zones' ends: the rover would stop and wait where others
/// cross) or the lane is not straight between the two points (heading change above 0.01 rad).
bool handoverPose(
  const Bay & bay, double perpendicular_m, double parallel_m, Pose2 & out, std::string & error);

/// The rover's outline from base_link (the costmaps' footprint without padding; half width the
/// tyres' outer faces, measured 2026-12-17, 0.087 until then).
struct Outline
{
  double front_m{0.237};
  double rear_m{0.066};
  double half_width_m{0.108};
};

struct BayPathParams
{
  double radius_m{0.45};           ///< every arc; the stack's minimum_turning_radius
  double max_lead_m{0.6};          ///< longest straight before the arcs
  double lead_step_m{0.05};
  double max_pull_m{0.30};         ///< parallel bay: longest forward pull after the reverse part
  double pull_step_m{0.01};
  double min_clearance_m{0.01};    ///< closest the outline may come to the edge of lane + bay
  /// Perpendicular bay, only when no forward-only path keeps min_clearance_m: the reverse arc
  /// before the forward pieces, 1 deg up to this angle. A quarter turn is far more than the lane
  /// allows (from the hand-over pose base_link ends 0.45 m across); the outline check, not this
  /// range, is what limits the arc.
  double max_reverse_deg{90.0};
  double reverse_step_deg{1.0};
  double spacing_m{0.02};          ///< distance between path poses
  Outline outline;
};

struct PathPose2
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};      ///< the rover's heading (not the direction of travel)
  int direction{1};     ///< +1 forward, -1 reverse
};

struct BayPathResult
{
  bool ok{false};
  std::string error;               ///< why there is no path
  std::vector<PathPose2> poses;    ///< first pose = start, last = the bay's parked pose
  /// With a cusp (parallel bay with a forward pull, or perpendicular bay with a reverse arc
  /// first): poses[0..cusp_index] are driven in reverse and poses[cusp_index..] forward; the cusp
  /// pose belongs to both parts. Without one cusp_index is the last index.
  bool has_cusp{false};
  std::size_t cusp_index{0};
  double clearance_m{0.0};         ///< smallest distance of the swept outline from the region's edge
  double length_m{0.0};
  /// Planned with a ParkPathCheck: the path's room to the obstacles' cells (ParkPathCheck::room).
  /// It ranks the paths that keep the allowance and goes to the log; it does not decide whether a
  /// path is taken. Below 0: not looked at.
  double room_m{-1.0};
  /// Another path than without the ParkPathCheck, or none (no_room): the room of the path without
  /// it, the one with the largest lane clearance, chosen without looking at obstacles.
  /// Below 0: the path is the one without it, or not looked at.
  double first_room_m{-1.0};
  /// Not ok because no path inside the region keeps the check's allowance beside the obstacles.
  bool no_room{false};
  std::string description;         ///< pieces and lengths, for the log
  /// planBayExit with the whole road: the swept outline crosses the line to the oncoming lane, by
  /// up to oncoming_m. oncoming_area is the part of the oncoming lane that has to be free then:
  /// its full width beside the whole manoeuvre (a convex quadrangle; lane map's frame).
  bool uses_oncoming_lane{false};
  double oncoming_m{0.0};
  std::vector<Point2> oncoming_area;
};

/// The signed distance of a point from the edge of the region "lane band (the lane centre line
/// +- lane_half_width) or bay polygon": positive inside. Exact up to the sampling of the edge
/// (0.005 m). Exposed for the tests.
class BayRegion
{
public:
  BayRegion(const Bay & bay, double x_min, double x_max, double y_min, double y_max);
  double clearance(double x, double y) const;
  bool inside(double x, double y) const;

private:
  std::vector<Point2> polygon_;
  double half_width_;
  std::vector<Point2> centre_;   // the lane centre's points near the area
  std::vector<Point2> edge_;     // samples of the region's edge
  double laneDistance(double x, double y) const;
  // A grid of clearance values (0.01 m) over the area, read with bilinear interpolation.
  double x0_, y0_, cell_;
  int nx_, ny_;
  std::vector<double> grid_;
  double exactClearance(double x, double y) const;
};

/// The rover's outline at pose (x, y, yaw) sampled along its edges (at most step_m apart).
std::vector<Point2> outlinePoints(const Outline & o, double x, double y, double yaw, double step_m);

/// The path from start into the bay (see the file comment). With a check (the costmap's obstacles)
/// and a perpendicular bay: the same path where it keeps the check's tracking allowance (always
/// without an obstacle near); else, of the same candidates that keep min_clearance_m (forward only
/// and with every reverse arc first), the one with the most room of those that keep the
/// allowance; else no path, error says so. What keeping the allowance tests and what it does not:
/// park_path_check.hpp.
/// A parallel bay's path does not depend on the check: beside a box in the next bay the plan itself
/// is free of the controller's check, and no allowance measured there leaves the path on every
/// position of the costmap's cells, though the rover parked so 3 of 3 times
/// (park_parallel_beside_parked, 2026-12-28; artifacts/ai/open-tasks-sim/wp2c/explore5.txt, explore6.txt).
BayPathResult planBayPath(
  const Pose2 & start, const Bay & bay, const BayPathParams & params,
  const ParkPathCheck * check = nullptr);

/// The way out of a bay (design D8, as built): from start (base_link in the bay, where the rover
/// stands) to exit (a pose on the bay's lane centre heading along the lane; BayExit gives the
/// bay's hand-over pose, where the way in starts). Planned as planBayPath from exit into the bay
/// ending at start, with the same parameters, and driven backwards in time: the same pieces and
/// the same outline rule (inside the own lane + the bay by min_clearance_m), at most one cusp. A
/// perpendicular bay is left backing out (then, when the way in had a reverse arc first, a
/// forward arc onto the lane); a parallel bay forward (before it a short reverse part, the way
/// in's pull). poses[0..cusp_index] are driven in the first part's direction (poses[0].direction),
/// the rest in the other. Not ok: error says why ("no path out of bay ...").
/// D8's exit pose 0.50 m before a perpendicular bay (one reverse arc straight out) does not keep
/// 0.01 m with the outline's half width 0.108 m: the arc's inner side sweeps the bay's corner
/// (best -0.009 m for A2; artifacts/ai/close-open-tasks/bay/geom/exit_probe2_output.txt).
///
/// whole_road true (the tree's BayExit): when no way out fits inside the own lane + the bay, the
/// same search over the whole road + the bay (the line between the two lanes is no edge then; the
/// road's edges and the bay's sides stay, with the same min_clearance_m), as a driver backs out
/// over a free road. The result then says so (uses_oncoming_lane) and which part of the oncoming
/// lane has to be free (oncoming_area); the caller has to check that before the rover moves.
/// A way out inside the own lane is always taken first. The way in (planBayPath) never uses the
/// oncoming lane.
/// check: as in planBayPath, on the way out as it is driven; a way out inside the own lane that does
/// not keep the allowance counts as none.
BayPathResult planBayExit(
  const Pose2 & start, const Pose2 & exit, const Bay & bay, const BayPathParams & params,
  bool whole_road = false, const ParkPathCheck * check = nullptr);

/// Where a pose stands against the bay's parked pose: along and across the parked heading,
/// heading difference (rad, (-pi, pi]).
struct ParkError
{
  double along_m{0.0};
  double across_m{0.0};
  double yaw_rad{0.0};
};
ParkError parkError(const Pose2 & pose, const Bay & bay);

struct ParkLimits
{
  double along_m{0.0};
  double across_m{0.0};
  double yaw_rad{0.0};
};
/// True when |along|, |across| and |yaw| are within the limits; text gives the numbers.
bool parkedWithin(const ParkError & e, const ParkLimits & limits, std::string & text);

double wrapAngle(double a);

/// What the ParkPathCheck found on a planned path, for the log: "" when it was not looked at.
std::string roomText(const BayPathResult & r);

/// What a costmap holds inside an area (its cells whose centre lies in the polygon): Nav2's costs,
/// 254 an obstacle, 255 never seen; every other value is seen and no obstacle.
struct AreaCells
{
  std::size_t cells{0};     ///< of the area's cells, those on the map
  std::size_t off_map{0};   ///< of the area's cells, those outside the map
  std::size_t lethal{0};
  std::size_t unknown{0};
  Point2 first_lethal;      ///< centre of one of them (map frame)
  /// Seen everywhere and nowhere an obstacle.
  bool free() const {return cells > 0 && off_map == 0 && lethal == 0 && unknown == 0;}
};
/// The cells of a costmap (row by row from its origin's corner, axis parallel, as nav2_msgs
/// Costmap) in a convex area given in the map's frame. A data vector of the wrong size: no cells.
AreaCells cellsInArea(
  const std::vector<unsigned char> & data, std::size_t size_x, std::size_t size_y,
  double resolution, double origin_x, double origin_y, const std::vector<Point2> & area);

}  // namespace ackermann_nav2_bringup

#endif  // ACKERMANN_NAV2_BRINGUP__BAY_PARKING_HPP_
