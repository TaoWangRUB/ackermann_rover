// The candidates of a plan as RViz markers (design D8 of add-lane-borrow-pass): why the planner
// chose its end offset. A pure function: candidates in, MarkerArray out.
#ifndef FRENET_PURSUIT_CONTROLLER__CANDIDATE_MARKERS_HPP_
#define FRENET_PURSUIT_CONTROLLER__CANDIDATE_MARKERS_HPP_

#include <array>
#include <cstddef>
#include <vector>

#include "frenet_pursuit_controller/frenet_planner.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace frenet_pursuit_controller
{

/// The markers' header type (std_msgs, which this package does not depend on itself).
using MarkerHeader = decltype(visualization_msgs::msg::Marker::header);

/// How the candidates of one outcome are drawn. The namespace says the outcome, so RViz can switch
/// each kind on and off.
struct CandidateStyle
{
  CandidateOutcome outcome;
  const char * ns;
  float r, g, b, a;
  double width_m;
};

/// The one table from outcome to namespace, colour and line width, in the order of the enum.
const std::array<CandidateStyle, 9> & candidateStyles();

/// The most points one plan hands out at the parameters shipped (the plugin's defaults, the rover's
/// and the simulator's files): every horizon (2 to 8 s every 0.5 s: 13) to every end offset, each
/// with the poses of the checked length.
/// End offsets: the grid across both lanes (0.05 m apart, lane 0.40 m: 11, -0.05 to +0.45 m); the
/// fine fallback's, 0.005 m apart in the two grid cells beside the outermost one without the grid's
/// points (at most 18; on a straight 11 of them lie inside the corridor); and lateral_end_offsets_m
/// (1, the lane centre), planned when none of the others is valid.
/// Poses: the longest checked length (2.2 m in the simulator's files, 2.0 m else) every 0.05 m: 45.
/// A plan on a straight with both lanes blocked has 13 x (11 + 11 + 1) = 299 candidates, 12259
/// points at 2.0 m and 13455 at 2.2 m; without lane borrowing it has 13 and 533.
constexpr std::size_t kMaxCandidatePoints = 13 * (11 + 18 + 1) * 45;

/// The markers of one plan: first one that deletes the earlier ones, then a LINE_STRIP per
/// candidate in the order given, its id its place in that order. At most max_points points: a
/// candidate that no longer fits is left out (counted in left_out); the planner's choice is always
/// drawn.
visualization_msgs::msg::MarkerArray candidateMarkers(
  const std::vector<PlannedCandidate> & candidates, const MarkerHeader & header,
  std::size_t max_points, std::size_t * left_out = nullptr);

}  // namespace frenet_pursuit_controller

#endif  // FRENET_PURSUIT_CONTROLLER__CANDIDATE_MARKERS_HPP_
