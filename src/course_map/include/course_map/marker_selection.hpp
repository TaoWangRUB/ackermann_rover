// Which markers go into the course fit when it rests only on markers near the rover
// (course_localizer marker_fit_radius_m). No ROS dependencies, so the rule is unit tested
// on its own (test/test_marker_selection.cpp).
#pragma once

#include <cmath>
#include <cstddef>
#include <map>
#include <vector>

#include "course_map/rigid_fit_2d.hpp"

namespace course_map
{

// The correspondences whose landmark (map position) lies within radius_m of the rover's
// position in the map frame. radius_m <= 0 selects all (off). The order is kept.
inline std::vector<Correspondence> select_markers_near(
  const std::vector<Correspondence> & points, const Point2 & rover_map, double radius_m)
{
  if (radius_m <= 0.0) {
    return points;
  }
  std::vector<Correspondence> near;
  for (const auto & p : points) {
    if (std::hypot(p.map.x - rover_map.x, p.map.y - rover_map.y) <= radius_m) {
      near.push_back(p);
    }
  }
  return near;
}

// What a fit rests on when marker_fit_radius_m is active.
enum class FitChoice
{
  kAll,           // radius 0, or the rover's position in the map is not known: every marker
  kNearFresh,     // the near and fresh markers (at least min_markers of them)
  kNoInformation  // fewer than min_markers near and fresh: no new fit
};

struct FitMarkers
{
  FitChoice choice{FitChoice::kAll};
  std::vector<Correspondence> points;  // the markers the fit rests on (all, or the near and fresh)
};

// A marker counts for a fit only while (a) its landmark lies within radius_m of the rover in the
// map AND (b) the rover has driven at most radius_m since the landmark's id first appeared in
// the landmark list (first_seen_m: distance driven at that time; an id without a record counts
// as just seen). Why (b): a landmark seen a lap ago can come close again in a map the drift has
// bent by metres, and a fit on it pulls the position wrong. Standing still the distance does not
// grow, so the start pair stays fresh.
inline FitMarkers choose_fit_markers(
  const std::vector<Correspondence> & points, bool rover_known, const Point2 & rover_map,
  double radius_m, std::size_t min_markers, const std::map<int, double> & first_seen_m,
  double driven_m)
{
  FitMarkers r;
  if (radius_m <= 0.0 || !rover_known) {
    r.choice = FitChoice::kAll;
    r.points = points;
    return r;
  }
  for (const auto & p : select_markers_near(points, rover_map, radius_m)) {
    const auto it = first_seen_m.find(p.id);
    if (it == first_seen_m.end() || driven_m - it->second <= radius_m) {
      r.points.push_back(p);
    }
  }
  r.choice = r.points.size() < min_markers ? FitChoice::kNoInformation : FitChoice::kNearFresh;
  return r;
}

}  // namespace course_map
