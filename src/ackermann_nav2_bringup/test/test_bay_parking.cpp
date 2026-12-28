// Bay parking without ROS (bay_parking.hpp): the hall's bays from its lane map, the hand-over
// poses, the path generator (end pose exact, radius, swept outline inside the own lane and the
// bay, direction, at most one cusp, forward only where it fits, refusal) and the parked check.
//
// The fixture test/fixtures/lane_map_hall.json is course_map's lane map of the hall course
// (config/courses/hall.yaml). The swept outline is checked here independently of the generator's
// own clearance grid: every outline point (0.01 m apart) lies within half a lane width of the
// top straight's lane centre (y 2.20, the lane from 2.00 to 2.40) or inside the bay's polygon.
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <string>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>

#include "ackermann_nav2_bringup/bay_parking.hpp"

using ackermann_nav2_bringup::Bay;
using ackermann_nav2_bringup::BayPathParams;
using ackermann_nav2_bringup::BayPathResult;
using ackermann_nav2_bringup::LaneMapBays;
using ackermann_nav2_bringup::Pose2;

namespace
{

constexpr double kLaneY = 2.20;      // centre of the top straight's forward lane (driven toward -x)
constexpr double kLaneHalf = 0.20;
constexpr double kDeg = M_PI / 180.0;

const LaneMapBays & hall()
{
  static const LaneMapBays map = ackermann_nav2_bringup::loadLaneMapBays(HALL_LANE_MAP);
  return map;
}

const Bay & bay(const char * id)
{
  const Bay * b = ackermann_nav2_bringup::bayById(hall(), id);
  if (b == nullptr) {
    throw std::runtime_error(std::string("no bay ") + id);
  }
  return *b;
}

Pose2 handover(const Bay & b)
{
  Pose2 p;
  std::string error;
  if (!ackermann_nav2_bringup::handoverPose(b, 1.00, 0.90, p, error)) {
    throw std::runtime_error(error);
  }
  return p;
}

/// Largest distance by which the swept outline leaves lane + bay (0 when it never does), and
/// where. The lane: the own one, or with lane_y / lane_half another band along the top straight.
double outlineExcess(const BayPathResult & r, const Bay & b, std::string & where,
  double lane_y = kLaneY, double lane_half = kLaneHalf)
{
  ackermann_nav2_bringup::Outline o;
  double worst = 0.0;
  for (const auto & p : r.poses) {
    for (const auto & q : ackermann_nav2_bringup::outlinePoints(o, p.x, p.y, p.yaw, 0.01)) {
      if (std::fabs(q.y - lane_y) <= lane_half + 1e-9 ||
        ackermann_nav2_bringup::insidePolygon(b.polygon, q.x, q.y))
      {
        continue;
      }
      const double excess = std::fabs(q.y - lane_y) - lane_half;   // a lower bound
      if (excess > worst || worst == 0.0) {
        worst = std::max(excess, 1e-9);
        where = "(" + std::to_string(q.x) + ", " + std::to_string(q.y) + ")";
      }
    }
  }
  return worst;
}

/// Turning rate of the path: largest |heading change| / distance between neighbouring poses.
double maxCurvature(const BayPathResult & r)
{
  double k = 0.0;
  for (std::size_t i = 1; i < r.poses.size(); ++i) {
    const double ds = std::hypot(r.poses[i].x - r.poses[i - 1].x, r.poses[i].y - r.poses[i - 1].y);
    if (ds < 1e-9) {
      continue;
    }
    k = std::max(k, std::fabs(ackermann_nav2_bringup::wrapAngle(r.poses[i].yaw - r.poses[i - 1].yaw)) / ds);
  }
  return k;
}

/// Movement along the rover's heading between neighbouring poses, smallest and largest, over
/// poses [from, to].
void alongHeading(const BayPathResult & r, std::size_t from, std::size_t to, double & lo, double & hi)
{
  lo = 1e9;
  hi = -1e9;
  for (std::size_t i = from + 1; i <= to; ++i) {
    const auto & a = r.poses[i - 1];
    const double d = (r.poses[i].x - a.x) * std::cos(a.yaw) + (r.poses[i].y - a.y) * std::sin(a.yaw);
    lo = std::min(lo, d);
    hi = std::max(hi, d);
  }
}

void expectEndsAtParkedPose(const BayPathResult & r, const Bay & b)
{
  ASSERT_FALSE(r.poses.empty());
  EXPECT_NEAR(r.poses.back().x, b.parked.x, 1e-9);
  EXPECT_NEAR(r.poses.back().y, b.parked.y, 1e-9);
  EXPECT_NEAR(ackermann_nav2_bringup::wrapAngle(r.poses.back().yaw - b.parked.yaw), 0.0, 1e-9);
  // The pose before the end leads into it: no jump at the end (the generator's pieces end there
  // up to rounding; the last pose is set to the parked pose exactly).
  const auto & q = r.poses[r.poses.size() - 2];
  EXPECT_LT(std::hypot(q.x - b.parked.x, q.y - b.parked.y), 0.021);
}

struct Start
{
  const char * name;
  double along, across, yaw_deg;   // from the hand-over pose, along and left of its heading
};

Pose2 offset(const Pose2 & h, const Start & s)
{
  const double c = std::cos(h.yaw), n = std::sin(h.yaw);
  return {h.x + s.along * c - s.across * n, h.y + s.along * n + s.across * c, h.yaw + s.yaw_deg * kDeg};
}

// What FollowLane leaves at a hand-over stop (measured in the parkprobe: up to 0.03 m along,
// 0.006 m across, 2.7 deg), and more.
const Start kStarts[] = {
  {"handover", 0.0, 0.0, 0.0},
  {"short_3cm", -0.03, 0.0, 0.0}, {"long_3cm", 0.03, 0.0, 0.0},
  {"left_3cm", 0.0, 0.03, 0.0}, {"right_3cm", 0.0, -0.03, 0.0},
  {"left_4deg", 0.0, 0.0, 4.0}, {"right_4deg", 0.0, 0.0, -4.0},
};

}  // namespace

TEST(BayParking, HallLaneMapHasItsBays)
{
  ASSERT_TRUE(hall().ok()) << hall().error;
  EXPECT_EQ(hall().frame_id, "course");
  ASSERT_EQ(hall().bays.size(), 5u);
  EXPECT_FALSE(bay("A2").parallel);
  EXPECT_TRUE(bay("P1").parallel);
  EXPECT_EQ(bay("A2").lane, "loop/F4");
  EXPECT_EQ(bay("P1").lane, "loop/F4");
  EXPECT_NEAR(bay("A2").lane_half_width, 0.20, 1e-12);
  EXPECT_EQ(bay("A2").oncoming_lane, "loop/B4");
  EXPECT_NEAR(bay("A2").parked.x, -1.82, 1e-9);
  EXPECT_NEAR(bay("A2").parked.y, 2.5895, 1e-9);
}

TEST(BayParking, GoalInABay)
{
  using ackermann_nav2_bringup::bayAt;
  ASSERT_NE(bayAt(hall(), -1.82, 2.5895), nullptr);
  EXPECT_EQ(bayAt(hall(), -1.82, 2.5895)->id, "A2");
  EXPECT_EQ(bayAt(hall(), -1.75, 2.50)->id, "A2");          // 0.10 m off the parked pose
  EXPECT_EQ(bayAt(hall(), -0.1895, 2.56)->id, "P1");
  EXPECT_EQ(bayAt(hall(), -1.63, 2.60)->id, "A1");          // the line between A1 and A2: first bay
  EXPECT_EQ(bayAt(hall(), -1.2168, 2.20), nullptr);         // goal_bays, on the lane
  EXPECT_EQ(bayAt(hall(), -1.82, 2.39), nullptr);           // just before A2's mouth
  EXPECT_EQ(bayAt(hall(), 1.2, 0.0), nullptr);              // goal_cross
}

TEST(BayParking, HandoverPoses)
{
  // Design D2: perpendicular 1.00 m before the bay, parallel 0.90 m past the parked pose.
  const Pose2 a2 = handover(bay("A2"));
  EXPECT_NEAR(a2.x, -0.82, 1e-9);
  EXPECT_NEAR(a2.y, 2.20, 1e-9);
  EXPECT_NEAR(std::fabs(ackermann_nav2_bringup::wrapAngle(a2.yaw)), M_PI, 1e-9);
  const Pose2 p1 = handover(bay("P1"));
  EXPECT_NEAR(p1.x, -1.0895, 1e-9);
  EXPECT_NEAR(p1.y, 2.20, 1e-9);
  // Off the lane piece: refused with the reason.
  Pose2 p;
  std::string error;
  EXPECT_FALSE(ackermann_nav2_bringup::handoverPose(bay("P1"), 1.0, 30.0, p, error));
  EXPECT_NE(error.find("off lane loop/F4"), std::string::npos) << error;
}

TEST(BayParking, HandoverInAJunctionZoneIsRefused)
{
  // The lane map cuts the lanes at the junctions' zones: loop/F4 starts at x 0.1, where the zone
  // of J2 (loop/F3, x 0.1 .. 1.9) ends. A2 moved 1.32 m towards it (parked at x -0.50): its
  // hand-over point 1.00 m before the bay lies at x 0.50, inside the zone.
  Bay near = bay("A2");
  EXPECT_EQ(near.lane_junction, "");
  EXPECT_EQ(near.junction_before, "J2");
  EXPECT_EQ(near.junction_after, "");
  near.parked.x += 1.32;
  for (auto & p : near.polygon) {
    p.x += 1.32;
  }
  Pose2 p;
  std::string error;
  EXPECT_FALSE(ackermann_nav2_bringup::handoverPose(near, 1.00, 0.90, p, error));
  EXPECT_EQ(error, "bay A2: the hand-over point -1.000 m along the lane from the bay is off lane "
    "loop/F4: in or beyond the zone of junction J2, which ends where the lane starts");
  // 0.59 m before the bay (x 0.09) is on the lane again: accepted.
  EXPECT_TRUE(ackermann_nav2_bringup::handoverPose(near, 0.59, 0.90, p, error)) << error;

  // A bay beside the junction itself (its lane piece is the zone's): refused too.
  std::ifstream in(HALL_LANE_MAP);
  nlohmann::json map = nlohmann::json::parse(in);
  for (auto & b : map["bays"]) {
    if (b["id"] == "A2") {
      b["parked_pose"]["x"] = 0.5;
      for (auto & c : b["polygon"]) {
        c[0] = c[0].get<double>() + 2.32;
      }
    }
  }
  const LaneMapBays moved = ackermann_nav2_bringup::parseLaneMapBays(map.dump());
  ASSERT_TRUE(moved.ok()) << moved.error;
  const Bay * b = ackermann_nav2_bringup::bayById(moved, "A2");
  ASSERT_NE(b, nullptr);
  EXPECT_EQ(b->lane, "loop/F3");
  EXPECT_FALSE(ackermann_nav2_bringup::handoverPose(*b, 1.00, 0.90, p, error));
  EXPECT_NE(error.find("lies in the zone of junction J2 (lane loop/F3)"), std::string::npos) << error;

  // Every bay of the hall as it is has its hand-over pose on the lane, outside the zones.
  for (const auto & h : hall().bays) {
    EXPECT_TRUE(ackermann_nav2_bringup::handoverPose(h, 1.00, 0.90, p, error)) << error;
  }
}

class NoseIn : public ::testing::TestWithParam<Start> {};

/// Distance driven in reverse: along the path over poses [0, cusp_index] of a path with a cusp.
double reverseLength(const BayPathResult & r)
{
  double m = 0.0;
  for (std::size_t i = 1; r.has_cusp && i <= r.cusp_index; ++i) {
    m += std::hypot(r.poses[i].x - r.poses[i - 1].x, r.poses[i].y - r.poses[i - 1].y);
  }
  return m;
}

// Nose in: forward only where that keeps the margin, else one reverse arc first (A2 since the
// outline's half width 0.108 m: from the hand-over pose forward only keeps 0.007 m from the lane's
// edge away from the bay). Either way at most one cusp and the last part forward into the bay.
TEST_P(NoseIn, IntoA2InsideLaneAndBay)
{
  const Bay & b = bay("A2");
  const Pose2 start = offset(handover(b), GetParam());
  const BayPathResult r = ackermann_nav2_bringup::planBayPath(start, b, BayPathParams{});
  ASSERT_TRUE(r.ok) << r.error;
  std::cout << "  A2 " << GetParam().name << ": " << r.description << "; reversed " <<
    reverseLength(r) << " m" << std::endl;
  expectEndsAtParkedPose(r, b);
  EXPECT_NEAR(r.poses.front().x, start.x, 1e-9);
  EXPECT_NEAR(r.poses.front().y, start.y, 1e-9);
  EXPECT_LE(maxCurvature(r), 1.0 / 0.45 * (1.0 + 1e-3));   // radius >= 0.45 m
  // At most one cusp: poses [0, cusp_index] in reverse, the rest forward (the cusp pose belongs
  // to both parts and carries the reverse part's direction, as for the parallel bay).
  int changes = 0;
  for (std::size_t i = 1; i < r.poses.size(); ++i) {
    changes += r.poses[i].direction != r.poses[i - 1].direction ? 1 : 0;
  }
  EXPECT_LE(changes, 1);
  const std::size_t forward_from = r.has_cusp ? r.cusp_index : 0;
  for (std::size_t i = 0; i < r.poses.size(); ++i) {
    EXPECT_EQ(r.poses[i].direction, r.has_cusp && i <= r.cusp_index ? -1 : 1) << "pose " << i;
  }
  double lo, hi;
  if (r.has_cusp) {
    ASSERT_GT(r.cusp_index, 0u);
    ASSERT_LT(r.cusp_index, r.poses.size() - 1);
    alongHeading(r, 0, r.cusp_index, lo, hi);
    EXPECT_LT(hi, 0.0);                                    // driven backward up to the cusp
  } else {
    EXPECT_EQ(r.cusp_index, r.poses.size() - 1);
  }
  alongHeading(r, forward_from, r.poses.size() - 1, lo, hi);
  EXPECT_GT(lo, 0.0);                                      // the last part forward: nose in
  std::string where;
  EXPECT_EQ(outlineExcess(r, b, where), 0.0) << "outline leaves lane + bay at " << where;
  EXPECT_GE(r.clearance_m, 0.01);
}

TEST(BayParking, ForwardOnlyWhereItKeepsTheMargin)
{
  // A perpendicular bay where a forward-only path keeps the margin takes it, no reverse arc.
  // 1. A test-local copy of A2 (the course is unchanged), 0.10 m deeper with the parked pose
  //    0.10 m deeper, and 0.10 m wider on A1's side: the last right arc's centre lies 0.10 m
  //    farther from the lane, so the outline's front left corner (0.606 m from it) stays clear of
  //    the lane's edge away from the bay, and the inner side's sweep clears the bay's mouth.
  //    (Only wider, or only deeper, is not enough: measured 2026-12-19, both still reverse first.)
  Bay roomy = bay("A2");
  roomy.polygon = {{-1.53, 2.40}, {-2.01, 2.40}, {-2.01, 3.05}, {-1.53, 3.05}};
  roomy.parked.y += 0.10;
  // 2. A2 itself from 0.03 m left of the hand-over pose (kStarts left_3cm): forward only keeps
  //    0.019 m, and the path is the one the generator gave before the reverse arc was added.
  const Start left = kStarts[3];
  ASSERT_STREQ(left.name, "left_3cm");
  struct Case {const char * name; const Bay & b; Pose2 start;};
  for (const Case & c : {Case{"A2 0.10 m deeper and wider", roomy, handover(bay("A2"))},
      Case{"A2 left_3cm", bay("A2"), offset(handover(bay("A2")), left)}})
  {
    SCOPED_TRACE(c.name);
    const BayPathResult r = ackermann_nav2_bringup::planBayPath(c.start, c.b, BayPathParams{});
    ASSERT_TRUE(r.ok) << r.error;
    std::cout << "  " << c.name << ": " << r.description << std::endl;
    expectEndsAtParkedPose(r, c.b);
    EXPECT_FALSE(r.has_cusp);
    EXPECT_EQ(r.cusp_index, r.poses.size() - 1);
    EXPECT_EQ(r.description.rfind("forward: ", 0), 0u) << r.description;
    for (const auto & p : r.poses) {
      EXPECT_EQ(p.direction, 1);
    }
    double lo, hi;
    alongHeading(r, 0, r.poses.size() - 1, lo, hi);
    EXPECT_GT(lo, 0.0);
    std::string where;
    EXPECT_EQ(outlineExcess(r, c.b, where), 0.0) << "outline leaves lane + bay at " << where;
    EXPECT_GE(r.clearance_m, 0.01);
    if (&c.b != &roomy) {
      EXPECT_EQ(r.description, "forward: left 3.3 deg, straight 0.499, right 93.3 deg (1.258 m, "
        "radius 0.45 m, clearance 0.019 m)");
    }
  }
}

class Parallel : public ::testing::TestWithParam<Start> {};

TEST_P(Parallel, ReverseIntoP1InsideLaneAndBay)
{
  const Bay & b = bay("P1");
  const Pose2 start = offset(handover(b), GetParam());
  const BayPathResult r = ackermann_nav2_bringup::planBayPath(start, b, BayPathParams{});
  ASSERT_TRUE(r.ok) << r.error;
  std::cout << "  P1 " << GetParam().name << ": " << r.description << std::endl;
  expectEndsAtParkedPose(r, b);
  EXPECT_LE(maxCurvature(r), 1.0 / 0.45 * (1.0 + 1e-3));
  // Reverse up to the cusp, then (if any) a forward pull to the parked pose.
  double lo, hi;
  alongHeading(r, 0, r.cusp_index, lo, hi);
  EXPECT_LT(hi, 0.0);
  for (std::size_t i = 0; i <= r.cusp_index; ++i) {
    EXPECT_EQ(r.poses[i].direction, -1);
  }
  if (r.has_cusp) {
    alongHeading(r, r.cusp_index, r.poses.size() - 1, lo, hi);
    EXPECT_GT(lo, 0.0);
    EXPECT_LE(r.poses.size() - 1 - r.cusp_index, 16u);   // at most 0.30 m at 0.02 m
  }
  std::string where;
  EXPECT_EQ(outlineExcess(r, b, where), 0.0) << "outline leaves lane + bay at " << where;
  EXPECT_GE(r.clearance_m, 0.01);
}

INSTANTIATE_TEST_SUITE_P(
  FromTheHandover, NoseIn, ::testing::ValuesIn(kStarts),
  [](const ::testing::TestParamInfo<Start> & i) {return std::string(i.param.name);});
INSTANTIATE_TEST_SUITE_P(
  FromTheHandover, Parallel, ::testing::ValuesIn(kStarts),
  [](const ::testing::TestParamInfo<Start> & i) {return std::string(i.param.name);});

TEST(BayParking, RefusedWhenItCannotFit)
{
  // A parallel bay as long as P1 is but only 0.40 m (the rover is 0.303 m long): no path.
  Bay shortened = bay("P1");
  shortened.polygon = {{0.05, 2.40}, {-0.35, 2.40}, {-0.35, 2.72}, {0.05, 2.72}};
  // The outline centred in it: its centre is (0.237 - 0.066) / 2 ahead of base_link (heading -x).
  shortened.parked.x = -0.15 + 0.0855;
  BayPathResult r = ackermann_nav2_bringup::planBayPath(handover(bay("P1")), shortened, BayPathParams{});
  EXPECT_FALSE(r.ok);
  EXPECT_TRUE(r.poses.empty());
  EXPECT_NE(r.error.find("keeps the rover's outline inside the lane and the bay"), std::string::npos)
    << r.error;
  EXPECT_NE(r.error.find("bay P1"), std::string::npos) << r.error;

  // Nose in from only 0.30 m before A2: no forward path with 0.45 m arcs fits, and none after one
  // reverse arc either.
  Pose2 near = handover(bay("A2"));
  near.x = bay("A2").parked.x + 0.30;
  r = ackermann_nav2_bringup::planBayPath(near, bay("A2"), BayPathParams{});
  EXPECT_FALSE(r.ok);
  EXPECT_FALSE(r.error.empty());
  std::cout << "  refused: " << r.error << std::endl;

  // A perpendicular bay narrower than the rover with its margins: A2 only 0.22 m wide (the
  // rover 0.216 m), parked in the middle: 0.002 m each side, below 0.01 m wherever the path runs.
  // Both searches (forward only, one reverse arc first) are refused, with their best clearance.
  Bay narrow = bay("A2");
  narrow.polygon = {{-1.71, 2.40}, {-1.93, 2.40}, {-1.93, 2.95}, {-1.71, 2.95}};
  r = ackermann_nav2_bringup::planBayPath(handover(bay("A2")), narrow, BayPathParams{});
  EXPECT_FALSE(r.ok);
  EXPECT_TRUE(r.poses.empty());
  EXPECT_NE(r.error.find("keeps the rover's outline inside the lane and the bay"), std::string::npos)
    << r.error;
  EXPECT_NE(r.error.find(" forward only, "), std::string::npos) << r.error;
  EXPECT_NE(r.error.find(" after one reverse arc, needs 0.010 m"), std::string::npos) << r.error;
  EXPECT_LT(r.clearance_m, 0.01);
  std::cout << "  refused: " << r.error << std::endl;
}

// ── leaving a bay (design D8) ────────────────────────────────────────────────────────────────

/// The exit pose (design D8 as built, BayExit's default): the bay's hand-over pose, where the way
/// in starts (1.00 m before a perpendicular bay's parked pose, 0.90 m past a parallel one's).
Pose2 exitOf(const Bay & b)
{
  Pose2 p;
  std::string error;
  if (!ackermann_nav2_bringup::handoverPose(b, 1.00, 0.90, p, error)) {
    throw std::runtime_error(error);
  }
  return p;
}

/// Where the rover may stand when it leaves: the parked pose and what the parking runs left
/// (log/scenario_checks/parking/NOTES.md and tasks.md 6.6, PX4 speed and rate mode: nose in along
/// -0.018..+0.021 m, across <= 0.009 m, heading +12.7..+14.6 deg; parallel along -0.075..+0.020 m,
/// across <= 0.010 m, heading +6.5..+11.2 deg), rounded outward.
struct Parked
{
  const char * name;
  double along, across, yaw_deg;   // from the parked pose, along and left of its heading
};
// Nose in, the poses with a way out that keeps 0.01 m ...
const Parked kParkedNoseIn[] = {
  {"parked", 0.0, 0.0, 0.0}, {"short_2cm_15deg", -0.02, 0.0, 15.0}, {"left_1cm_15deg", 0.0, 0.01, 15.0},
};
// ... and those without one (agent C's probe of 2026-12-26 with this generator and exit pose,
// artifacts/ai/close-open-tasks/bay/geom/exit_probe2_output.txt "exit 1.00 m rev": best clearance
// -0.038, -0.036, -0.153, -0.133 m) inside the own lane + the bay, planBayExit's rule without
// whole_road.
const Parked kParkedNoseInNoWayOut[] = {
  {"deep_2cm_15deg", 0.02, 0.0, 15.0}, {"right_1cm_15deg", 0.0, -0.01, 15.0},
  {"short_2cm_minus15deg", -0.02, 0.0, -15.0}, {"left_1cm_minus15deg", 0.0, 0.01, -15.0},
};
const Parked kParkedParallel[] = {
  {"parked", 0.0, 0.0, 0.0}, {"short_8cm_12deg", -0.08, 0.0, 12.0}, {"deep_2cm_12deg", 0.02, 0.0, 12.0},
  {"left_1cm_12deg", 0.0, 0.01, 12.0}, {"right_1cm_12deg", 0.0, -0.01, 12.0},
};

Pose2 parkedOffset(const Bay & b, const Parked & s)
{
  const double c = std::cos(b.parked.yaw), n = std::sin(b.parked.yaw);
  return {b.parked.x + s.along * c - s.across * n, b.parked.y + s.along * n + s.across * c,
    b.parked.yaw + s.yaw_deg * kDeg};
}

TEST(BayParking, ExitPoses)
{
  const Pose2 a2 = exitOf(bay("A2"));
  EXPECT_NEAR(a2.x, -0.82, 1e-9);   // A2's hand-over pose: 1.00 m before its parked pose (x -1.82)
  EXPECT_NEAR(a2.y, 2.20, 1e-9);
  EXPECT_NEAR(std::fabs(ackermann_nav2_bringup::wrapAngle(a2.yaw)), M_PI, 1e-9);
  const Pose2 p1 = exitOf(bay("P1"));
  EXPECT_NEAR(p1.x, -1.0895, 1e-9);   // P1's hand-over pose
  EXPECT_NEAR(p1.y, 2.20, 1e-9);
}

/// The checks every way out shares: from the rover's pose to the exit pose exactly, radius >= 0.45
/// m, at most one cusp, each part in one direction and moving that way, the parts opposite, the
/// outline inside lane + bay by 0.01 m. first_dir / last_dir: the direction of the part that
/// leaves the rover's pose / ends at the exit pose (0: either).
void expectWayOut(const BayPathResult & r, const Bay & b, const Pose2 & start, const Pose2 & exit,
  int first_dir, int last_dir, double lane_y = kLaneY, double lane_half = kLaneHalf)
{
  ASSERT_TRUE(r.ok) << r.error;
  ASSERT_GE(r.poses.size(), 3u);
  EXPECT_NEAR(r.poses.front().x, start.x, 1e-9);
  EXPECT_NEAR(r.poses.front().y, start.y, 1e-9);
  EXPECT_NEAR(ackermann_nav2_bringup::wrapAngle(r.poses.front().yaw - start.yaw), 0.0, 1e-9);
  EXPECT_NEAR(r.poses.back().x, exit.x, 1e-9);
  EXPECT_NEAR(r.poses.back().y, exit.y, 1e-9);
  EXPECT_NEAR(ackermann_nav2_bringup::wrapAngle(r.poses.back().yaw - exit.yaw), 0.0, 1e-9);
  EXPECT_LE(maxCurvature(r), 1.0 / 0.45 * (1.0 + 1e-3));
  const int d0 = r.poses.front().direction;
  const int d1 = r.has_cusp ? -d0 : d0;
  if (first_dir != 0) {
    EXPECT_EQ(d0, first_dir);
  }
  if (last_dir != 0) {
    EXPECT_EQ(d1, last_dir);
  }
  if (r.has_cusp) {
    ASSERT_GT(r.cusp_index, 0u);
    ASSERT_LT(r.cusp_index, r.poses.size() - 1);
  } else {
    EXPECT_EQ(r.cusp_index, r.poses.size() - 1);
  }
  for (std::size_t i = 0; i < r.poses.size(); ++i) {
    EXPECT_EQ(r.poses[i].direction, i <= r.cusp_index ? d0 : d1) << "pose " << i;
  }
  double lo, hi;
  alongHeading(r, 0, r.cusp_index, lo, hi);
  EXPECT_TRUE(d0 > 0 ? lo > 0.0 : hi < 0.0) << "first part: " << lo << " .. " << hi;
  if (r.has_cusp) {
    alongHeading(r, r.cusp_index, r.poses.size() - 1, lo, hi);
    EXPECT_TRUE(d1 > 0 ? lo > 0.0 : hi < 0.0) << "last part: " << lo << " .. " << hi;
  }
  std::string where;
  EXPECT_EQ(outlineExcess(r, b, where, lane_y, lane_half), 0.0) << "outline leaves lane + bay at " <<
    where;
  EXPECT_GE(r.clearance_m, 0.01);
}

class ExitNoseIn : public ::testing::TestWithParam<Parked> {};

// Out of A2 (parked nose in): first backing out of the bay (design D8: a blind reverse, D7), then,
// when the way in had a reverse arc first, a forward arc to the hand-over pose.
TEST_P(ExitNoseIn, OutOfA2BackingOutOntoTheLane)
{
  const Bay & b = bay("A2");
  const Pose2 start = parkedOffset(b, GetParam());
  const Pose2 exit = exitOf(b);
  const BayPathResult r = ackermann_nav2_bringup::planBayExit(start, exit, b, BayPathParams{});
  std::cout << "  A2 " << GetParam().name << ": " << r.description << r.error << std::endl;
  expectWayOut(r, b, start, exit, -1, 0);
}

class ExitNoseInNoWayOut : public ::testing::TestWithParam<Parked> {};

// Parked deeper or more askew: no way out keeps 0.01 m inside lane + bay with at most one cusp.
// Refused with the reason (the rule is not bent), not driven. (With whole_road, as the tree asks:
// the tests "WholeRoad" below.)
TEST_P(ExitNoseInNoWayOut, RefusedWithTheReason)
{
  const Bay & b = bay("A2");
  const BayPathResult r = ackermann_nav2_bringup::planBayExit(
    parkedOffset(b, GetParam()), exitOf(b), b, BayPathParams{});
  std::cout << "  A2 " << GetParam().name << ": " << r.error << std::endl;
  EXPECT_FALSE(r.ok);
  EXPECT_TRUE(r.poses.empty());
  EXPECT_EQ(r.error.rfind("no path out of bay A2 to the exit pose (-0.820, 2.200, ", 0), 0u) << r.error;
  EXPECT_NE(r.error.find("keeps the rover's outline inside the lane and the bay"), std::string::npos)
    << r.error;
}

class ExitParallel : public ::testing::TestWithParam<Parked> {};

// Out of P1: forward out to the hand-over pose, ahead of the bay (design D8), before it at most a
// short reverse part deeper into the bay (the way in's pull).
TEST_P(ExitParallel, OutOfP1ForwardOntoTheLane)
{
  const Bay & b = bay("P1");
  const Pose2 start = parkedOffset(b, GetParam());
  const Pose2 exit = exitOf(b);
  const BayPathResult r = ackermann_nav2_bringup::planBayExit(start, exit, b, BayPathParams{});
  std::cout << "  P1 " << GetParam().name << ": " << r.description << r.error << std::endl;
  expectWayOut(r, b, start, exit, 0, 1);
}

INSTANTIATE_TEST_SUITE_P(
  FromWhereItParked, ExitNoseIn, ::testing::ValuesIn(kParkedNoseIn),
  [](const ::testing::TestParamInfo<Parked> & i) {return std::string(i.param.name);});
INSTANTIATE_TEST_SUITE_P(
  FromWhereItParked, ExitNoseInNoWayOut, ::testing::ValuesIn(kParkedNoseInNoWayOut),
  [](const ::testing::TestParamInfo<Parked> & i) {return std::string(i.param.name);});
INSTANTIATE_TEST_SUITE_P(
  FromWhereItParked, ExitParallel, ::testing::ValuesIn(kParkedParallel),
  [](const ::testing::TestParamInfo<Parked> & i) {return std::string(i.param.name);});

// ── leaving over the whole road (planBayExit whole_road, as the tree's BayExit asks) ──────────

constexpr double kRoadY = 2.00;      // the top road's centre: the line between its two lanes
constexpr double kRoadHalf = 0.40;   // both lanes: y 1.60 .. 2.40

/// Smallest distance of the swept outline (points 0.01 m apart) from the edge of "whole road + A2",
/// from the edges themselves, not the generator's grid; negative outside.
double roadClearance(const BayPathResult & r, const Bay & b)
{
  const double x_lo = b.polygon[1].x, x_hi = b.polygon[0].x, back = b.polygon[2].y;   // A2's sides
  auto segment = [](double px, double py, double ax, double ay, double bx, double by) {
      const double l2 = (bx - ax) * (bx - ax) + (by - ay) * (by - ay);
      const double t = std::clamp(((px - ax) * (bx - ax) + (py - ay) * (by - ay)) / l2, 0.0, 1.0);
      return std::hypot(px - ax - t * (bx - ax), py - ay - t * (by - ay));
    };
  double worst = 1e9;
  for (const auto & p : r.poses) {
    for (const auto & q : ackermann_nav2_bringup::outlinePoints(
        ackermann_nav2_bringup::Outline{}, p.x, p.y, p.yaw, 0.01))
    {
      double d = std::fabs(q.y - 1.60);
      for (const auto & e : {std::array<double, 4>{x_hi, 2.40, 5.0, 2.40}, {-5.0, 2.40, x_lo, 2.40},
          {x_hi, 2.40, x_hi, back}, {x_lo, 2.40, x_lo, back}, {x_lo, back, x_hi, back}})
      {
        d = std::min(d, segment(q.x, q.y, e[0], e[1], e[2], e[3]));
      }
      const bool inside = (q.y > 1.60 && q.y < 2.40) || (q.x > x_lo && q.x < x_hi && q.y >= 2.40 && q.y < back);
      worst = std::min(worst, inside ? d : -d);
    }
  }
  return worst;
}

/// The poses the eight nose-in runs in A2 ended at (Gazebo truth, PX4 speed and rate mode,
/// stop_error along / across left of heading / yaw): 2026-12-12 x5
/// (log/scenario_checks/parking/NOTES.md), 2026-12-19 (artifacts/ai/d435i-stall/sim_20261219b/),
/// 2026-12-26 park_nose_in and park_and_leave's first act (artifacts/ai/close-open-tasks/bay/sim/
/// R1, R2). own_m: the best clearance inside the own lane + the bay, below the 0.01 m it needs
/// (artifacts/ai/open-tasks-sim/wp2/exit_cause_output.txt).
struct Run
{
  Parked pose;
  double own_m;
};
const Run kRuns[] = {
  {{"sim_20261212_173606", 0.020, 0.001, 14.3}, -0.014},
  {{"sim_20261212_174129", -0.018, -0.009, 14.2}, -0.014},
  {{"sim_20261212_174451", -0.013, -0.009, 12.7}, -0.013},
  {{"sim_20261212_180451", 0.010, -0.001, 14.4}, -0.013},
  {{"sim_20261212_182726", 0.001, -0.004, 13.9}, -0.014},
  {{"sim_20261219_193502", 0.0211, 0.0004, 14.584}, -0.013},
  {{"sim_20261226_park_nose_in", -0.0094, -0.0065, 17.0076}, -0.013},
  {{"sim_20261226_park_and_leave", 0.0150, 0.0002, 15.4859}, -0.014},
};

class WholeRoad : public ::testing::TestWithParam<Run> {};

// Where the rover really parks: no way out inside the own lane + the bay, one over the whole road:
// backing out across the line to the oncoming lane, then a short arc forward to the hand-over pose.
TEST_P(WholeRoad, TheRunsParkedPosesGetAWayOut)
{
  const Bay & b = bay("A2");
  const Pose2 start = parkedOffset(b, GetParam().pose), exit = exitOf(b);
  const BayPathResult own = ackermann_nav2_bringup::planBayExit(start, exit, b, BayPathParams{});
  EXPECT_FALSE(own.ok);
  EXPECT_FALSE(own.uses_oncoming_lane);
  EXPECT_NEAR(own.clearance_m, GetParam().own_m, 0.001);
  const BayPathResult r = ackermann_nav2_bringup::planBayExit(start, exit, b, BayPathParams{}, true);
  std::cout << "  A2 " << GetParam().pose.name << ": " << r.description << r.error << std::endl;
  expectWayOut(r, b, start, exit, -1, 1, kRoadY, kRoadHalf);
  // The clearance it reports is the path's: a sweep that stopped early once passed for a good one.
  EXPECT_GE(roadClearance(r, b), 0.01);
  EXPECT_NEAR(roadClearance(r, b), r.clearance_m, 0.003);
  // It says that and where it uses the oncoming lane (y 1.60 .. 2.00) ...
  EXPECT_TRUE(r.uses_oncoming_lane);
  EXPECT_GT(r.oncoming_m, 0.0);
  EXPECT_LT(r.oncoming_m, 2.0 * kLaneHalf);
  ASSERT_EQ(r.oncoming_area.size(), 4u);
  double x_lo = 1e9, x_hi = -1e9, y_lo = 1e9, y_hi = -1e9;
  for (const auto & p : r.oncoming_area) {
    x_lo = std::min(x_lo, p.x);
    x_hi = std::max(x_hi, p.x);
    y_lo = std::min(y_lo, p.y);
    y_hi = std::max(y_hi, p.y);
  }
  EXPECT_NEAR(y_lo, 1.60, 1e-6);
  EXPECT_NEAR(y_hi, 2.00, 1e-6);
  double deepest = 0.0, forward_deepest = 0.0;
  for (std::size_t i = 0; i < r.poses.size(); ++i) {
    const auto & p = r.poses[i];
    for (const auto & q : ackermann_nav2_bringup::outlinePoints(
        ackermann_nav2_bringup::Outline{}, p.x, p.y, p.yaw, 0.01))
    {
      EXPECT_GE(q.x, x_lo - 1e-6);   // ... over the whole length of the manoeuvre
      EXPECT_LE(q.x, x_hi + 1e-6);
      deepest = std::max(deepest, 2.00 - q.y);
      if (i >= r.cusp_index) {
        forward_deepest = std::max(forward_deepest, 2.00 - q.y);
      }
    }
  }
  EXPECT_NEAR(deepest, r.oncoming_m, 1e-3);
  // Only backing out needs the oncoming lane: at the cusp the rover is back in its own, so one
  // look before it moves is all the tree has to do.
  EXPECT_EQ(forward_deepest, 0.0);
}

INSTANTIATE_TEST_SUITE_P(
  FromWhereItParked, WholeRoad, ::testing::ValuesIn(kRuns),
  [](const ::testing::TestParamInfo<Run> & i) {return std::string(i.param.pose.name);});

TEST(BayParking, WholeRoadIsOnlyTakenWhereTheOwnLaneIsNotEnough)
{
  for (const auto & [id, parked] : {std::pair<const char *, Parked>{"A2", kParkedNoseIn[0]},
      {"A2", kParkedNoseIn[1]}, {"P1", kParkedParallel[0]}, {"P1", kParkedParallel[1]}})
  {
    SCOPED_TRACE(std::string(id) + " " + parked.name);
    const Bay & b = bay(id);
    const Pose2 start = parkedOffset(b, parked);
    const BayPathResult own =
      ackermann_nav2_bringup::planBayExit(start, exitOf(b), b, BayPathParams{});
    const BayPathResult r =
      ackermann_nav2_bringup::planBayExit(start, exitOf(b), b, BayPathParams{}, true);
    ASSERT_TRUE(r.ok) << r.error;
    EXPECT_FALSE(r.uses_oncoming_lane);
    EXPECT_TRUE(r.oncoming_area.empty());
    EXPECT_EQ(r.description, own.description);
    EXPECT_EQ(r.poses.size(), own.poses.size());
  }
}

TEST(BayParking, WholeRoadStillRefusesWhatDoesNotFit)
{
  // The bay's sides and the road's edges keep their 0.01 m: A2 only 0.22 m wide.
  Bay narrow = bay("A2");
  narrow.polygon = {{-1.71, 2.40}, {-1.93, 2.40}, {-1.93, 2.95}, {-1.71, 2.95}};
  BayPathResult r = ackermann_nav2_bringup::planBayExit(
    narrow.parked, exitOf(bay("A2")), narrow, BayPathParams{}, true);
  EXPECT_FALSE(r.ok);
  EXPECT_TRUE(r.poses.empty());
  EXPECT_FALSE(r.uses_oncoming_lane);
  EXPECT_LT(r.clearance_m, 0.01);
  EXPECT_NE(r.error.find("over the whole road (with the oncoming lane) the best clearance is "),
    std::string::npos) << r.error;
  // A road of one lane, and an oncoming lane that is not beside the own one: refused, said why.
  const Pose2 start = parkedOffset(bay("A2"), kRuns[0].pose);
  Bay one_way = bay("A2");
  one_way.oncoming_lane.clear();
  one_way.oncoming_centre.clear();
  r = ackermann_nav2_bringup::planBayExit(start, exitOf(one_way), one_way, BayPathParams{}, true);
  EXPECT_FALSE(r.ok);
  EXPECT_NE(r.error.find("; no oncoming lane beside it"), std::string::npos) << r.error;
  Bay apart = bay("A2");
  for (auto & p : apart.oncoming_centre) {
    p.y -= 0.10;   // a median of 0.10 m
  }
  r = ackermann_nav2_bringup::planBayExit(start, exitOf(apart), apart, BayPathParams{}, true);
  EXPECT_FALSE(r.ok);
  EXPECT_NE(r.error.find("does not lie beside the own one"), std::string::npos) << r.error;
}

TEST(BayParking, CellsInArea)
{
  // A map of 10 x 6 cells of 0.1 m from (1.0, 2.0); the area holds the cells 2..4 x 1..2.
  using ackermann_nav2_bringup::cellsInArea;
  std::vector<unsigned char> data(60, 0);
  const std::vector<ackermann_nav2_bringup::Point2> area{{1.2, 2.1}, {1.5, 2.1}, {1.5, 2.3}, {1.2, 2.3}};
  auto c = cellsInArea(data, 10, 6, 0.1, 1.0, 2.0, area);
  EXPECT_EQ(c.cells, 6u);
  EXPECT_TRUE(c.free());
  data[1 * 10 + 1] = 254;     // beside the area
  data[1 * 10 + 3] = 253;     // an obstacle's inflation is no obstacle
  EXPECT_TRUE(cellsInArea(data, 10, 6, 0.1, 1.0, 2.0, area).free());
  data[2 * 10 + 4] = 254;
  c = cellsInArea(data, 10, 6, 0.1, 1.0, 2.0, area);
  EXPECT_EQ(c.lethal, 1u);
  EXPECT_NEAR(c.first_lethal.x, 1.45, 1e-9);
  EXPECT_NEAR(c.first_lethal.y, 2.25, 1e-9);
  EXPECT_FALSE(c.free());
  data[2 * 10 + 4] = 255;
  c = cellsInArea(data, 10, 6, 0.1, 1.0, 2.0, area);
  EXPECT_EQ(c.unknown, 1u);
  EXPECT_FALSE(c.free());
  // Partly off the map, all off it, or no map: not free.
  c = cellsInArea(data, 10, 6, 0.1, 1.3, 2.0, area);
  EXPECT_EQ(c.off_map, 2u);
  EXPECT_FALSE(c.free());
  EXPECT_FALSE(cellsInArea(data, 10, 6, 0.1, 50.0, 2.0, area).free());
  EXPECT_FALSE(cellsInArea({}, 0, 0, 0.1, 1.0, 2.0, area).free());
}

TEST(BayParking, ExitRefusedWhenItCannotFit)
{
  // A2 only 0.22 m wide (the rover 0.216 m), the rover parked in its middle: no way out keeps
  // 0.01 m from the bay's lines. Refused with the bay, "out of", and the clearance.
  Bay narrow = bay("A2");
  narrow.polygon = {{-1.71, 2.40}, {-1.93, 2.40}, {-1.93, 2.95}, {-1.71, 2.95}};
  const BayPathResult r = ackermann_nav2_bringup::planBayExit(
    narrow.parked, exitOf(bay("A2")), narrow, BayPathParams{});
  EXPECT_FALSE(r.ok);
  EXPECT_TRUE(r.poses.empty());
  EXPECT_EQ(r.error.rfind("no path out of bay A2 to the exit pose (-0.820, 2.200, ", 0), 0u) << r.error;
  EXPECT_NE(r.error.find("keeps the rover's outline inside the lane and the bay"), std::string::npos)
    << r.error;
  std::cout << "  refused: " << r.error << std::endl;
}

TEST(BayParking, ParkedCheck)
{
  using ackermann_nav2_bringup::ParkLimits;
  const Bay & b = bay("A2");   // parked heading +y: along = +y, across = -x
  const ParkLimits limits{0.123, 0.082, 22.0 * kDeg};   // park_nose_in.yaml
  std::string text;
  auto e = ackermann_nav2_bringup::parkError({-1.82 - 0.05, 2.5895 + 0.10, 90.0 * kDeg + 0.1}, b);
  // The lane map writes the parked heading to 6 decimals (1.570796).
  EXPECT_NEAR(e.along_m, 0.10, 1e-6);
  EXPECT_NEAR(e.across_m, 0.05, 1e-6);
  EXPECT_NEAR(e.yaw_rad, 0.1, 1e-6);
  EXPECT_TRUE(ackermann_nav2_bringup::parkedWithin(e, limits, text)) << text;
  e = ackermann_nav2_bringup::parkError({-1.83, 2.20, M_PI}, b);   // on the lane beside the bay
  EXPECT_FALSE(ackermann_nav2_bringup::parkedWithin(e, limits, text));
  EXPECT_EQ(text, "along -0.390 m (limit 0.123), across 0.010 m (limit 0.082), heading 90.0 deg "
    "(limit 22.0)");
}
