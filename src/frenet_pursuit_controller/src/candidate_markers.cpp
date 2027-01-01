#include "frenet_pursuit_controller/candidate_markers.hpp"

#include <algorithm>
#include <utility>

#include "geometry_msgs/msg/point.hpp"
#include "visualization_msgs/msg/marker.hpp"

namespace frenet_pursuit_controller
{

namespace
{

bool isChoice(const PlannedCandidate & c)
{
  return c.outcome == CandidateOutcome::kTaken || c.outcome == CandidateOutcome::kTakenStop ||
         c.outcome == CandidateOutcome::kOverruled;
}

}  // namespace

const std::array<CandidateStyle, 9> & candidateStyles()
{
  // Thin lines (5 mm: end offsets lie 50 mm apart), the planner's choice four times as wide.
  static const std::array<CandidateStyle, 9> styles = {{
    {CandidateOutcome::kTaken, "taken", 0.1f, 0.9f, 0.2f, 1.0f, 0.020},                    // green
    {CandidateOutcome::kTakenStop, "taken_stop", 0.6f, 0.35f, 0.1f, 1.0f, 0.020},          // brown
    {CandidateOutcome::kOverruled, "overruled", 0.9f, 0.2f, 0.9f, 1.0f, 0.020},          // magenta
    {CandidateOutcome::kFreeInBand, "free_inside_clearance", 0.2f, 0.5f, 1.0f, 0.8f,
      0.005},                                                                               // blue
    {CandidateOutcome::kRefusedInBand, "refused_inside_clearance", 0.1f, 0.9f, 0.9f, 0.8f,
      0.005},                                                                               // cyan
    {CandidateOutcome::kCollision, "collision", 0.9f, 0.1f, 0.1f, 0.8f, 0.005},              // red
    {CandidateOutcome::kCorridor, "corridor", 1.0f, 0.6f, 0.0f, 0.8f, 0.005},             // orange
    {CandidateOutcome::kLimits, "limits", 0.9f, 0.9f, 0.1f, 0.8f, 0.005},                 // yellow
    {CandidateOutcome::kNotWalked, "not_walked", 0.6f, 0.6f, 0.6f, 0.4f, 0.005},            // grey
  }};
  return styles;
}

visualization_msgs::msg::MarkerArray candidateMarkers(
  const std::vector<PlannedCandidate> & candidates, const MarkerHeader & header,
  std::size_t max_points, std::size_t * left_out)
{
  using visualization_msgs::msg::Marker;
  visualization_msgs::msg::MarkerArray out;
  out.markers.reserve(candidates.size() + 1);
  Marker clear;
  clear.header = header;
  clear.action = Marker::DELETEALL;
  out.markers.push_back(clear);

  // Room for the choice first, the others in their order after it.
  std::size_t room = max_points;
  for (const PlannedCandidate & c : candidates) {
    if (isChoice(c)) {
      room -= std::min(room, c.points.size());
    }
  }
  std::size_t dropped = 0;
  for (std::size_t i = 0; i < candidates.size(); ++i) {
    const PlannedCandidate & c = candidates[i];
    if (!isChoice(c)) {
      if (c.points.size() > room) {
        ++dropped;
        continue;
      }
      room -= c.points.size();
    }
    const CandidateStyle & style = candidateStyles()[static_cast<std::size_t>(c.outcome)];
    Marker m;
    m.header = header;
    m.ns = style.ns;
    m.id = static_cast<int>(i);
    m.type = Marker::LINE_STRIP;
    m.action = Marker::ADD;
    m.pose.orientation.w = 1.0;
    m.scale.x = style.width_m;
    m.color.r = style.r;
    m.color.g = style.g;
    m.color.b = style.b;
    m.color.a = style.a;
    m.points.reserve(c.points.size());
    for (const Point2 & q : c.points) {
      geometry_msgs::msg::Point p;
      p.x = q.x;
      p.y = q.y;
      m.points.push_back(p);
    }
    out.markers.push_back(std::move(m));
  }
  if (left_out != nullptr) {
    *left_out = dropped;
  }
  return out;
}

}  // namespace frenet_pursuit_controller
