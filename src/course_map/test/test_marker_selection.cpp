#include <gtest/gtest.h>

#include <algorithm>
#include <vector>

#include "course_map/marker_selection.hpp"
#include "course_map/rigid_fit_2d.hpp"

using course_map::choose_fit_markers;
using course_map::Correspondence;
using course_map::FitChoice;
using course_map::FitOptions;
using course_map::Point2;
using course_map::fit_course_to_map;
using course_map::Transform2;
using course_map::select_markers_near;

namespace
{

// The measured case of the drift laps: markers 5, 7, 8, 9, 10 lie 20 to 50 m behind the rover
// and, with the odometry drift, 0.3 to 0.5 m off in the map; they agree with each other. The
// fresh pair 11, 12 is 2 m ahead and exact. Course frame = map frame here, rover at (0, 0).
std::vector<Correspondence> drift_case()
{
  std::vector<Correspondence> v;
  const int ids[] = {5, 7, 8, 9, 10};
  const double xs[] = {-20.0, -27.0, -35.0, -42.0, -50.0};
  for (int i = 0; i < 5; ++i) {
    const double y = (i % 2 == 0) ? 0.5 : -0.5;
    v.push_back({ids[i], {xs[i], y}, {xs[i] + 0.3, y + 0.4}});
  }
  v.push_back({11, {2.0, 0.5}, {2.0, 0.5}});
  v.push_back({12, {2.0, -0.5}, {2.0, -0.5}});
  return v;
}

std::vector<int> ids_of(const std::vector<Correspondence> & v)
{
  std::vector<int> r;
  for (const auto & p : v) {
    r.push_back(p.id);
  }
  std::sort(r.begin(), r.end());
  return r;
}

}  // namespace

TEST(MarkerSelection, RadiusZeroIsTodaysFitOnAllMarkers)
{
  const auto pts = drift_case();
  EXPECT_EQ(select_markers_near(pts, Point2{0.0, 0.0}, 0.0).size(), pts.size());
  const auto fit = fit_course_to_map(select_markers_near(pts, Point2{0.0, 0.0}, 0.0), FitOptions{});
  // The five stale markers agree with each other and win by number.
  EXPECT_EQ(fit.used_ids, (std::vector<int>{5, 7, 8, 9, 10}));
}

TEST(MarkerSelection, FarStaleMarkersAreLeftOutAndTheNearPairIsUsed)
{
  const auto pts = drift_case();
  const auto near = select_markers_near(pts, Point2{0.0, 0.0}, 5.0);
  EXPECT_EQ(ids_of(near), (std::vector<int>{11, 12}));
  const auto fit = fit_course_to_map(near, FitOptions{});
  ASSERT_TRUE(fit.valid) << fit.reason;
  EXPECT_EQ(fit.used_ids, (std::vector<int>{11, 12}));
  EXPECT_NEAR(fit.transform.x, 0.0, 1e-6);
  EXPECT_NEAR(fit.transform.y, 0.0, 1e-6);
}

TEST(MarkerSelection, NoneInRangeSelectsNothing)
{
  const auto pts = drift_case();
  EXPECT_TRUE(select_markers_near(pts, Point2{100.0, 0.0}, 5.0).empty());
}

TEST(MarkerSelection, FollowsTheRover)
{
  const auto pts = drift_case();
  // At marker 5 (x -20): it is the only one within 5 m.
  EXPECT_EQ(ids_of(select_markers_near(pts, Point2{-20.0, 0.0}, 5.0)), (std::vector<int>{5}));
}

// choose_fit_markers: near and fresh.

TEST(ChooseFitMarkers, RadiusZeroGivesAll)
{
  const auto pts = drift_case();
  const auto r = choose_fit_markers(pts, true, Point2{0.0, 0.0}, 0.0, 2, {}, 0.0);
  EXPECT_EQ(r.choice, FitChoice::kAll);
  EXPECT_EQ(r.points.size(), pts.size());
}

TEST(ChooseFitMarkers, RoverUnknownGivesAll)
{
  const auto pts = drift_case();
  const auto r = choose_fit_markers(pts, false, Point2{0.0, 0.0}, 5.0, 2, {}, 0.0);
  EXPECT_EQ(r.choice, FitChoice::kAll);
  EXPECT_EQ(r.points.size(), pts.size());
}

TEST(ChooseFitMarkers, NoneInRangeIsNoInformation)
{
  const auto r = choose_fit_markers(drift_case(), true, Point2{100.0, 0.0}, 5.0, 2, {}, 0.0);
  EXPECT_EQ(r.choice, FitChoice::kNoInformation);
  EXPECT_TRUE(r.points.empty());
}

TEST(ChooseFitMarkers, ExactlyOneInRangeIsNoInformation)
{
  const auto r = choose_fit_markers(drift_case(), true, Point2{-20.0, 0.0}, 5.0, 2, {}, 0.0);
  EXPECT_EQ(r.choice, FitChoice::kNoInformation);
}

TEST(ChooseFitMarkers, NearPairSeenALapAgoIsNoInformation)
{
  // The lap-end case: markers 1, 2 at 4 m in the map, first seen 250 m of driving ago.
  std::vector<Correspondence> pts = {{1, {0.0, 0.6}, {3.0, 2.0}}, {2, {0.0, -0.6}, {3.0, 1.0}}};
  const std::map<int, double> first = {{1, 0.0}, {2, 0.0}};
  const auto r = choose_fit_markers(pts, true, Point2{0.0, 1.5}, 5.0, 2, first, 250.0);
  EXPECT_EQ(r.choice, FitChoice::kNoInformation);
  // the same pair 6 m of driving after its first appearance is stale too, 4 m is fresh
  EXPECT_EQ(choose_fit_markers(pts, true, Point2{0.0, 1.5}, 5.0, 2, first, 6.0).choice,
    FitChoice::kNoInformation);
  EXPECT_EQ(choose_fit_markers(pts, true, Point2{0.0, 1.5}, 5.0, 2, first, 4.0).choice,
    FitChoice::kNearFresh);
}

TEST(ChooseFitMarkers, StandingAtTheStartKeepsThePairFresh)
{
  std::vector<Correspondence> pts = {{1, {0.0, 0.6}, {0.0, 0.6}}, {2, {0.0, -0.6}, {0.0, -0.6}}};
  const std::map<int, double> first = {{1, 10.0}, {2, 10.0}};
  EXPECT_EQ(choose_fit_markers(pts, true, Point2{0.0, 0.0}, 5.0, 2, first, 10.0).choice,
    FitChoice::kNearFresh);
}

TEST(ChooseFitMarkers, NearFreshPairIsUsedAndOlderFarMarkersAreLeftOut)
{
  const auto pts = drift_case();
  std::map<int, double> first;
  for (const auto & p : pts) {first[p.id] = (p.id >= 11) ? 95.0 : 0.0;}
  const auto r = choose_fit_markers(pts, true, Point2{0.0, 0.0}, 5.0, 2, first, 100.0);
  EXPECT_EQ(r.choice, FitChoice::kNearFresh);
  EXPECT_EQ(ids_of(r.points), (std::vector<int>{11, 12}));
}
