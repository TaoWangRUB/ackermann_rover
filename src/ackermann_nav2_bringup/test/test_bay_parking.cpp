// Bay parking without ROS (bay_parking.hpp): the hall's bays from its lane map, the hand-over
// poses, the path generator (end pose exact, radius, swept outline inside the own lane and the
// bay, direction, at most one cusp, forward only where it fits, refusal) and the parked check.
//
// The fixture test/fixtures/lane_map_hall.json is course_map's lane map of the hall course
// (config/courses/hall.yaml). The swept outline is checked here independently of the generator's
// own clearance grid: every outline point (0.01 m apart) lies within half a lane width of the
// top straight's lane centre (y 2.20, the lane from 2.00 to 2.40) or inside the bay's polygon.
#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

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
/// where.
double outlineExcess(const BayPathResult & r, const Bay & b, std::string & where)
{
  ackermann_nav2_bringup::Outline o;
  double worst = 0.0;
  for (const auto & p : r.poses) {
    for (const auto & q : ackermann_nav2_bringup::outlinePoints(o, p.x, p.y, p.yaw, 0.01)) {
      if (std::fabs(q.y - kLaneY) <= kLaneHalf + 1e-9 ||
        ackermann_nav2_bringup::insidePolygon(b.polygon, q.x, q.y))
      {
        continue;
      }
      const double excess = std::fabs(q.y - kLaneY) - kLaneHalf;   // a lower bound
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
