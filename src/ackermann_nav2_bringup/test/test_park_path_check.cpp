// The controller's collision check on a path into or out of a bay before it is driven
// (park_path_check.hpp) and planBayPath / planBayExit with it, on the hall's bays with the cells an
// occupied neighbour bay left on the costmap in park_beside_parked (S6 A2-1, 2026-12-28).
//
// The rule is checked here a second time, independently of ParkPathCheck's own line drawing: the
// padded footprint's edges, sampled 1 mm apart, against the squares of the cells.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <string>
#include <vector>

#include "ackermann_nav2_bringup/bay_parking.hpp"
#include "ackermann_nav2_bringup/park_path_check.hpp"

using ackermann_nav2_bringup::Bay;
using ackermann_nav2_bringup::BayPathParams;
using ackermann_nav2_bringup::BayPathResult;
using ackermann_nav2_bringup::ParkCheckParams;
using ackermann_nav2_bringup::ParkPathCheck;
using ackermann_nav2_bringup::PathPose2;
using ackermann_nav2_bringup::Pose2;
using ackermann_nav2_bringup::planBayExit;
using ackermann_nav2_bringup::planBayPath;
using ackermann_nav2_bringup::roomText;

namespace
{

constexpr double kDeg = M_PI / 180.0;
constexpr double kRes = 0.05;
constexpr int kSize = 200;            // cells per side; the origin's corner at (-5, -5)
constexpr double kOrigin = -5.0;

const Bay & bay(const char * id)
{
  static const auto map = ackermann_nav2_bringup::loadLaneMapBays(HALL_LANE_MAP);
  const Bay * b = ackermann_nav2_bringup::bayById(map, id);
  if (b == nullptr) {
    throw std::runtime_error(std::string("no bay ") + id);
  }
  return *b;
}

/// A costmap and the pose of the lane map's frame in it.
struct Cells
{
  std::vector<unsigned char> data = std::vector<unsigned char>(kSize * kSize, 0);
  // From A2-1's last costmap: how its cells lie in the lane map's frame (0.48 deg, 24 / 16 mm).
  Pose2 frame{-0.02439, -0.01621, -0.008421};

  void set(int i, int j) {data[(j + kSize / 2) * kSize + i + kSize / 2] = 254;}
  bool lethal(double x, double y) const
  {
    const double c = std::cos(frame.yaw), s = std::sin(frame.yaw);
    const int i = static_cast<int>(std::floor((frame.x + c * x - s * y - kOrigin) / kRes));
    const int j = static_cast<int>(std::floor((frame.y + s * x + c * y - kOrigin) / kRes));
    return data[j * kSize + i] == 254;
  }
  /// Every cell an axis-parallel box in the lane map's frame touches.
  void box(double x0, double x1, double y0, double y1)
  {
    const double c = std::cos(frame.yaw), s = std::sin(frame.yaw);
    for (double x = x0; x <= x1 + 1e-9; x += 0.004) {
      for (double y = y0; y <= y1 + 1e-9; y += 0.004) {
        set(static_cast<int>(std::floor((frame.x + c * x - s * y) / kRes)),
          static_cast<int>(std::floor((frame.y + s * x + c * y) / kRes)));
      }
    }
  }
  /// The cells of the box in A3 (left of A2, seen from the lane) and of the one in A1, as recorded:
  /// the faces the camera saw.
  static Cells recorded(bool a1, bool a3)
  {
    Cells m;
    for (int i = -46; a3 && i <= -42; ++i) {m.set(i, 50);}
    for (int j = 50; a3 && j <= 56; ++j) {m.set(-42, j);}
    for (int i = -30; a1 && i <= -27; ++i) {m.set(i, 50);}
    for (int j = 50; a1 && j <= 54; ++j) {m.set(-27, j);}
    return m;
  }
  ParkPathCheck check(double offset_m = 0.010, double heading_deg = 3.0) const
  {
    ParkCheckParams p;
    p.offset_m = offset_m;
    p.heading_rad = heading_deg * kDeg;
    return ParkPathCheck(data, kSize, kSize, kRes, kOrigin, kOrigin, frame, p);
  }
};

/// The padded footprint's edge at a pose lies on an obstacle's cell (samples 1 mm apart).
bool onObstacle(const Cells & m, const Pose2 & p)
{
  ackermann_nav2_bringup::Outline o;
  o.front_m += 0.05;
  o.rear_m += 0.05;
  o.half_width_m += 0.05;
  const auto edge = ackermann_nav2_bringup::outlinePoints(o, p.x, p.y, p.yaw, 0.001);
  return std::any_of(edge.begin(), edge.end(), [&](const auto & q) {return m.lethal(q.x, q.y);});
}

/// The path's own poses with every combination of the errors keep off the obstacles.
bool posesKeep(const Cells & m, const BayPathResult & r, double offset_m, double heading_deg)
{
  for (const auto & p : r.poses) {
    for (double o : {-offset_m, 0.0, offset_m}) {
      for (double h : {-heading_deg, 0.0, heading_deg}) {
        if (onObstacle(m, {p.x - o * std::sin(p.yaw), p.y + o * std::cos(p.yaw), p.yaw + h * kDeg})) {
          return false;
        }
      }
    }
  }
  return true;
}

void expectSamePath(const BayPathResult & a, const BayPathResult & b)
{
  ASSERT_EQ(a.ok, b.ok) << a.error << b.error;
  EXPECT_EQ(a.description, b.description);
  EXPECT_EQ(a.has_cusp, b.has_cusp);
  EXPECT_EQ(a.cusp_index, b.cusp_index);
  EXPECT_EQ(a.clearance_m, b.clearance_m);
  EXPECT_EQ(a.uses_oncoming_lane, b.uses_oncoming_lane);
  ASSERT_EQ(a.poses.size(), b.poses.size());
  for (std::size_t i = 0; i < a.poses.size(); ++i) {   // bit for bit
    EXPECT_EQ(a.poses[i].x, b.poses[i].x);
    EXPECT_EQ(a.poses[i].y, b.poses[i].y);
    EXPECT_EQ(a.poses[i].yaw, b.poses[i].yaw);
    EXPECT_EQ(a.poses[i].direction, b.poses[i].direction);
  }
}

constexpr double kOutOffset = 0.030, kOutHeading = 6.0;   // BayExit's allowance (m, deg)

const Pose2 kRunStart{-0.824, 2.206, -177.9 * kDeg};   // where A2-1's path into A2 was planned
const Pose2 kHandover{-0.82, 2.20, M_PI};
const Pose2 kIntoA2[] = {kRunStart, kHandover, {-0.810, 2.204, -178.2 * kDeg},
  {-0.79, 2.20, M_PI}, {-0.85, 2.20, M_PI}, {-0.82, 2.17, M_PI}, {-0.82, 2.23, M_PI}};

}  // namespace

TEST(ParkPathCheck, StopsWhereTheRunWasStopped)
{
  // park_beside_parked, A2-1: the first "detected collision ahead" of the way into A2 with the
  // rover believed at (-1.737, 2.319, 128.3 deg); and today's plan itself, without any tracking
  // error, is stopped at 7 poses of its last arc.
  const Cells m = Cells::recorded(true, true);
  const ParkPathCheck check = m.check();
  ASSERT_TRUE(check.ok());
  const BayPathResult r = planBayPath(kRunStart, bay("A2"), BayPathParams{});
  ASSERT_TRUE(r.ok) << r.error;
  ASSERT_TRUE(r.has_cusp);
  const std::size_t end = r.poses.size() - 1;
  EXPECT_TRUE(check.stops({-1.737, 2.319, 128.3 * kDeg}, r.poses, r.cusp_index, end));
  int stopped = 0;
  for (std::size_t i = r.cusp_index; i <= end; ++i) {
    stopped += check.stops({r.poses[i].x, r.poses[i].y, r.poses[i].yaw}, r.poses, r.cusp_index, end);
  }
  EXPECT_EQ(stopped, 7);
  EXPECT_FALSE(check.keepsAllowance(r));
  EXPECT_FALSE(m.check(0.0, 0.0).keepsAllowance(r));
  EXPECT_LT(check.room(r), 0.005);
  // The same pose without the box: free.
  EXPECT_FALSE(Cells().check().stops({-1.737, 2.319, 128.3 * kDeg}, r.poses, r.cusp_index, end));
}

TEST(ParkPathCheck, InscribedAndUnknownCellsDoNotStop)
{
  // The cells that stop the run above, with other costs. 253 (inscribed): no stop, as in Nav2. 255
  // (unknown): no stop here, which is this code as it stands and not Nav2's rule: its check stops at
  // 255 on a costmap that does not track unknown space. The local costmap does not track it
  // (nav2_params.yaml) and so never holds a 255.
  const Cells lethal = Cells::recorded(true, true);
  const BayPathResult r = planBayPath(kRunStart, bay("A2"), BayPathParams{});
  ASSERT_TRUE(r.ok) << r.error;
  const Pose2 stopped{-1.737, 2.319, 128.3 * kDeg};
  const std::size_t end = r.poses.size() - 1;
  EXPECT_TRUE(lethal.check().stops(stopped, r.poses, r.cusp_index, end));
  for (int cost : {1, 252, 253, 255}) {
    Cells m = lethal;
    std::replace(m.data.begin(), m.data.end(), static_cast<unsigned char>(254),
      static_cast<unsigned char>(cost));
    const ParkPathCheck check = m.check();
    EXPECT_FALSE(check.stops(stopped, r.poses, r.cusp_index, end)) << cost;
    EXPECT_TRUE(check.keepsAllowance(r)) << cost;
    EXPECT_DOUBLE_EQ(check.room(r), 1.0) << cost;   // kFar: no obstacle anywhere
  }
}

TEST(ParkPathCheck, WithoutUsableCellsItIsNotOk)
{
  const ParkCheckParams p;
  const std::vector<unsigned char> data(100, 0);
  EXPECT_TRUE(ParkPathCheck(data, 10, 10, 0.05, 0.0, 0.0, Pose2{}, p).ok());
  EXPECT_FALSE(ParkPathCheck(data, 10, 11, 0.05, 0.0, 0.0, Pose2{}, p).ok());
  EXPECT_FALSE(ParkPathCheck(data, 10, 10, 0.0, 0.0, 0.0, Pose2{}, p).ok());
  EXPECT_FALSE(ParkPathCheck({}, 0, 0, 0.05, 0.0, 0.0, Pose2{}, p).ok());
}

TEST(ParkPathCheck, FreeNeighboursLeaveEveryPathAsItWas)
{
  // No obstacle, and one across the road and one 1.2 m farther along it (nowhere near the paths).
  Cells far;
  far.box(-1.5, -1.3, 1.45, 1.55);
  far.box(-3.4, -3.2, 2.5, 2.7);
  const Cells none;
  const ParkPathCheck in[] = {none.check(), far.check()},
    out[] = {none.check(kOutOffset, kOutHeading), far.check(kOutOffset, kOutHeading)};
  // What stays free with `far` stays free without any obstacle: `none` for one start is enough.
  for (const auto & s : kIntoA2) {
    const BayPathResult today = planBayPath(s, bay("A2"), BayPathParams{});
    for (const ParkPathCheck & check : in) {
      if (&check == &in[0] && &s != &kIntoA2[0]) {
        continue;
      }
      const BayPathResult r = planBayPath(s, bay("A2"), BayPathParams{}, &check);
      expectSamePath(r, today);
      EXPECT_TRUE(check.covers(r));
      EXPECT_GT(r.room_m, 0.10);         // looked at and said in the log
      EXPECT_LT(r.first_room_m, 0.0);    // the path is the one without a check
    }
  }
  for (double yaw : {90.0, 92.0, 107.0}) {   // 107: the way out that needs the whole road
    const Pose2 parked{-1.8135, 2.5801, yaw * kDeg};
    const BayPathResult today = planBayExit(parked, kHandover, bay("A2"), BayPathParams{}, true);
    EXPECT_LT(today.room_m, 0.0);
    EXPECT_EQ(roomText(today), "");
    for (const ParkPathCheck & check : out) {
      if (&check == &out[0] && yaw < 100.0) {
        continue;
      }
      const BayPathResult r = planBayExit(parked, kHandover, bay("A2"), BayPathParams{}, true, &check);
      expectSamePath(r, today);
      EXPECT_GT(r.room_m, 0.10);
    }
  }
}

TEST(ParkPathCheck, TheCellsOfTheControllersCostmapDecide)
{
  // park_beside_parked, run C2 of 2026-12-28, recorded (artifacts/ai/open-tasks-sim/wp2d/a2.txt): the
  // cells of the two boxes on both costmaps when the path into A2 was planned, each in its own frame.
  // The global grid lies half a cell off the local one, so the face of the box in A3 (x -2.092) is at
  // -2.075 there and at -2.050 on the controller's grid. Read from the global one the rule kept the
  // path; the controller's check, on the local one, stopped the rover 0.28 m before its end.
  const Pose2 start{-0.8175, 2.2045, -3.109};
  const BayPathResult today = planBayPath(start, bay("A2"), BayPathParams{});
  ASSERT_TRUE(today.ok) << today.error;
  auto cells = [](Pose2 frame, double origin_x, double origin_y, int i0, int i1, int i2, int i3, int j0,
      int j_a3, int j_a1, int column_a1) {
      std::vector<unsigned char> data(kSize * kSize, 0);
      auto set = [&](int i, int j) {data[j * kSize + i] = 254;};
      for (int i = i0; i <= i1; ++i) {set(i, j0);}   // A3's face to the lane, then its side to A2
      for (int j = j0; j <= j_a3; ++j) {set(i1, j);}
      for (int i = i2; i <= i3; ++i) {set(i, j0);}   // A1's
      for (int j = j0 + 1; j <= j_a1; ++j) {set(column_a1, j);}
      return ParkPathCheck(data, kSize, kSize, kRes, origin_x, origin_y, frame, ParkCheckParams{});
    };
  const ParkPathCheck global = cells({2.3000, 2.2005, 0.014 * kDeg}, -4.075, -1.875,
      81, 85, 96, 99, 131, 138, 137, 100);
  const ParkPathCheck local = cells({2.3020, 2.2015, 0.047 * kDeg}, -2.50, 0.40,
      49, 54, 65, 69, 86, 92, 92, 69);
  const BayPathResult on_global = planBayPath(start, bay("A2"), BayPathParams{}, &global);
  expectSamePath(on_global, today);
  EXPECT_NEAR(on_global.room_m, 0.0236, 0.001);
  EXPECT_NE(roomText(on_global).find("room to the obstacles' cells 0.02"), std::string::npos)
    << roomText(on_global);
  EXPECT_NE(roomText(on_global).find("path as without obstacles"), std::string::npos);
  EXPECT_EQ(local.room(today), 0.0);
  const BayPathResult on_local = planBayPath(start, bay("A2"), BayPathParams{}, &local);
  EXPECT_FALSE(on_local.ok);
  EXPECT_TRUE(on_local.no_room);
  EXPECT_EQ(on_local.first_room_m, 0.0);
  EXPECT_NE(on_local.error.find(" paths inside the own lane and the bay (the one with the largest lane "
    "clearance, chosen without looking at obstacles, has 0.000 m of room)"), std::string::npos) <<
    on_local.error;
  // Where the controller stopped it: believed 4.5 mm beside the path and 1.6 deg off it, inside the
  // allowance (0.010 m, 3 deg); the local costmap of that moment (the course placement has turned
  // against odom by 0.48 deg since the planning, the box stands on the same column of cells).
  const ParkPathCheck then = cells({2.2792, 2.1843, -0.430 * kDeg}, -3.40, 0.55,
      68, 72, 84, 87, 83, 89, 87, 87);
  const Pose2 stopped{-1.742, 2.328, 126.8 * kDeg};
  EXPECT_TRUE(then.stops(stopped, today.poses, today.cusp_index, today.poses.size() - 1));
  EXPECT_FALSE(global.stops(stopped, today.poses, today.cusp_index, today.poses.size() - 1));
}

TEST(ParkPathCheck, CoversOnlyWhatTheCostmapReachesOver)
{
  // A window around the rover: 8 m (the local costmap) holds the whole way into A2, 1.6 m does not.
  const BayPathResult r = planBayPath(kHandover, bay("A2"), BayPathParams{});
  ASSERT_TRUE(r.ok);
  for (const auto & [cells, covered] : {std::pair<int, bool>{160, true}, {32, false}}) {
    const double half = 0.5 * cells * kRes;
    const ParkPathCheck check(std::vector<unsigned char>(cells * cells, 0), cells, cells, kRes,
      kHandover.x - half, kHandover.y - half, Pose2{}, ParkCheckParams{});
    ASSERT_TRUE(check.ok());
    EXPECT_EQ(check.covers(r), covered) << cells;
  }
  EXPECT_FALSE(Cells().check().covers(BayPathResult{}));
}

TEST(ParkPathCheck, OccupiedNeighbourOnTheInnerSide)
{
  // A1 (the last arc turns round its side): today's path in has the room, seen faces or whole box.
  Cells whole = Cells::recorded(true, false);
  whole.box(-1.44 - 0.108, -1.44 + 0.108, 2.5235, 2.8265);
  // `whole` holds every cell of the seen faces: what stays free with it stays free with those, so
  // they are looked at for one start only.
  const Cells both[] = {Cells::recorded(true, false), whole};
  for (std::size_t k = 0; k < both[0].data.size(); ++k) {
    ASSERT_LE(both[0].data[k], whole.data[k]);
  }
  for (const auto & s : kIntoA2) {
    const BayPathResult today = planBayPath(s, bay("A2"), BayPathParams{});
    for (const Cells & m : both) {
      if (&m == &both[0] && &s != &kIntoA2[0]) {
        continue;
      }
      const ParkPathCheck in = m.check();
      const BayPathResult r = planBayPath(s, bay("A2"), BayPathParams{}, &in);
      expectSamePath(r, today);
      EXPECT_TRUE(posesKeep(m, r, 0.010, 3.0));
    }
  }
  const Pose2 parked = bay("A2").parked;
  // The way out as today beside the faces the camera saw. Beside every cell of the box it does not
  // keep the way out's allowance (it would with 0.025 m and 3 deg), and the one that does goes over
  // the line to the oncoming lane.
  const BayPathResult today = planBayExit(parked, kHandover, bay("A2"), BayPathParams{}, true);
  EXPECT_FALSE(today.uses_oncoming_lane);
  const ParkPathCheck seen = both[0].check(kOutOffset, kOutHeading);
  expectSamePath(planBayExit(parked, kHandover, bay("A2"), BayPathParams{}, true, &seen), today);
  const ParkPathCheck all = whole.check(kOutOffset, kOutHeading);
  EXPECT_FALSE(all.keepsAllowance(today));
  EXPECT_TRUE(whole.check(0.025, 3.0).keepsAllowance(today));
  const BayPathResult other = planBayExit(parked, kHandover, bay("A2"), BayPathParams{}, true, &all);
  ASSERT_TRUE(other.ok) << other.error;
  EXPECT_TRUE(other.uses_oncoming_lane);
  EXPECT_TRUE(all.keepsAllowance(other));
  EXPECT_TRUE(posesKeep(whole, other, kOutOffset, kOutHeading));
}

TEST(ParkPathCheck, OccupiedNeighbourOnTheOuterSideIsRefused)
{
  // A3 (the padded front left corner sweeps past it), alone and with A1: today's path is the one
  // the controller stopped, and no other path inside the own lane and the bay leaves room.
  for (bool a1 : {false, true}) {
    const Cells m = Cells::recorded(a1, true);
    const ParkPathCheck check = m.check();
    // What A3's cells alone refuse stays refused with A1's too: one start is enough there.
    for (const auto & s : a1 ? std::vector<Pose2>{kIntoA2[0]} :
      std::vector<Pose2>{kIntoA2[0], kIntoA2[1], kIntoA2[2]})
    {
      const BayPathResult today = planBayPath(s, bay("A2"), BayPathParams{});
      ASSERT_TRUE(today.ok);
      EXPECT_FALSE(posesKeep(m, today, 0.010, 3.0));
      const BayPathResult r = planBayPath(s, bay("A2"), BayPathParams{}, &check);
      EXPECT_FALSE(r.ok) << r.description;
      EXPECT_TRUE(r.no_room);
      EXPECT_TRUE(r.poses.empty());
      EXPECT_NE(r.error.find("leaves room beside the obstacles on the costmap"), std::string::npos)
        << r.error;
      EXPECT_NE(r.error.find("0.010 m beside the path and 3.0 deg off it"), std::string::npos)
        << r.error;
    }
  }
}

TEST(ParkPathCheck, AnotherPathIsTakenWhereItKeepsTheAllowance)
{
  // With the whole road for a lane (a test-local bay: the way in never uses the oncoming lane) there
  // is a path past the box in A3, with 7.5 mm and 2.25 deg to spare.
  Bay road = bay("A2");
  for (auto & p : road.lane_centre) {
    p.y -= 0.20;
  }
  road.lane_half_width = 0.40;
  const Cells m = Cells::recorded(true, true);
  const ParkPathCheck check = m.check(0.0075, 2.25);
  const BayPathResult today = planBayPath(kRunStart, road, BayPathParams{});
  const BayPathResult r = planBayPath(kRunStart, road, BayPathParams{}, &check);
  ASSERT_TRUE(today.ok);
  ASSERT_TRUE(r.ok) << r.error;
  std::cout << "  " << r.description << std::endl;
  EXPECT_FALSE(check.keepsAllowance(today));
  EXPECT_TRUE(check.keepsAllowance(r));
  EXPECT_TRUE(posesKeep(m, r, 0.0075, 2.25));
  EXPECT_GT(r.room_m, 0.02);
  EXPECT_NEAR(r.room_m, check.room(r), 1e-12);
  EXPECT_NEAR(r.first_room_m, check.room(today), 1e-12);
  EXPECT_NE(roomText(r).find("another path than without obstacles"), std::string::npos) << roomText(r);
  EXPECT_GE(r.clearance_m, 0.01);
  EXPECT_NEAR(r.poses.back().x, road.parked.x, 1e-9);
  EXPECT_NEAR(r.poses.back().y, road.parked.y, 1e-9);
}

TEST(ParkPathCheck, TheKeptPathWithTheMostRoomIsTaken)
{
  // The same search with one reverse arc and one lead straight to choose from finds single candidates
  // of the whole one. Three that keep the allowance: after 20, 22 and 24 deg in reverse. The whole
  // search takes the one with the most room to the cells (22 deg), not the one with more lane
  // clearance, a shorter path and an earlier turn in the search (20 deg), nor a later one (24 deg).
  Bay road = bay("A2");
  for (auto & p : road.lane_centre) {
    p.y -= 0.20;
  }
  road.lane_half_width = 0.40;
  const ParkPathCheck check = Cells::recorded(true, true).check(0.0075, 2.25);
  const BayPathResult taken = planBayPath(kRunStart, road, BayPathParams{}, &check);
  ASSERT_TRUE(taken.ok) << taken.error;
  auto only = [&](double reverse_deg) {
      BayPathParams p;
      p.max_reverse_deg = p.reverse_step_deg = reverse_deg;
      p.max_lead_m = p.lead_step_m = 0.55;
      return planBayPath(kRunStart, road, p, &check);
    };
  const BayPathResult r20 = only(20.0), r22 = only(22.0), r24 = only(24.0);
  for (const BayPathResult * r : {&r20, &r22, &r24}) {
    ASSERT_TRUE(r->ok) << r->error;
    EXPECT_TRUE(check.keepsAllowance(*r)) << r->description;
    EXPECT_LE(r->room_m, taken.room_m + 1e-9) << r->description;
  }
  EXPECT_NEAR(r22.room_m, taken.room_m, 1e-9);
  EXPECT_EQ(r22.description, taken.description);
  EXPECT_LT(r20.room_m, taken.room_m - 0.005);
  EXPECT_LT(r24.room_m, taken.room_m - 0.002);
  EXPECT_GT(r20.clearance_m, taken.clearance_m + 0.005);
  EXPECT_LT(r20.length_m, taken.length_m - 0.02);
}

TEST(ParkPathCheck, WayOutBesideAnOccupiedBay)
{
  // Beside a box in A3 the way out of before is stopped as it starts. With 10 mm of room there is one
  // over the line to the oncoming lane; with the 30 mm and 6 deg of backing out there is none.
  const Cells m = Cells::recorded(false, true);
  const Pose2 parked = bay("A2").parked;
  const BayPathResult today = planBayExit(parked, kHandover, bay("A2"), BayPathParams{}, true);
  ASSERT_TRUE(today.ok);
  EXPECT_FALSE(today.uses_oncoming_lane);
  EXPECT_FALSE(m.check(0.0, 0.0).keepsAllowance(today));

  const ParkPathCheck small = m.check(0.010);
  const BayPathResult r = planBayExit(parked, kHandover, bay("A2"), BayPathParams{}, true, &small);
  ASSERT_TRUE(r.ok) << r.error;
  std::cout << "  " << r.description << std::endl;
  EXPECT_TRUE(r.uses_oncoming_lane);
  EXPECT_FALSE(r.oncoming_area.empty());
  EXPECT_TRUE(small.keepsAllowance(r));
  EXPECT_TRUE(posesKeep(m, r, 0.010, 3.0));
  EXPECT_NE(r.description.find("no room beside the obstacles"), std::string::npos) << r.description;
  EXPECT_FALSE(planBayExit(parked, kHandover, bay("A2"), BayPathParams{}, false, &small).ok);

  const ParkPathCheck wide = m.check(kOutOffset, kOutHeading);
  const BayPathResult none = planBayExit(parked, kHandover, bay("A2"), BayPathParams{}, true, &wide);
  EXPECT_FALSE(none.ok);
  EXPECT_TRUE(none.no_room);
  EXPECT_NE(none.error.find("; over the whole road: "), std::string::npos) << none.error;
  // Each search says where it ran: the own lane first, then the whole road.
  const std::size_t own = none.error.find(" paths inside the own lane and the bay ");
  ASSERT_NE(own, std::string::npos) << none.error;
  EXPECT_NE(none.error.find(" paths inside the whole road and the bay ", own), std::string::npos) <<
    none.error;
}

TEST(ParkPathCheck, ParallelBaysKeepTheirPath)
{
  // park_parallel_beside_parked: the box in P2, on this and on shifted cells, from the starts of the
  // four recorded ways into P1. The plan itself is free of the check, and the check never changes it
  // (nor where it would refuse: a box moved against the hand-over pose).
  const Pose2 starts[] = {{-1.079, 2.202, -178.9 * kDeg}, {-1.087, 2.200, -179.5 * kDeg},
    {-1.091, 2.201, -179.4 * kDeg}, {-1.097, 2.200, -179.6 * kDeg}};
  // The paths without a check do not depend on the cells: planned once. With the check each shift is
  // planned from one of the starts, each start on four shifts.
  std::size_t shift = 0;
  std::vector<BayPathResult> todays;
  for (const auto & s : starts) {
    todays.push_back(planBayPath(s, bay("P1"), BayPathParams{}));
    ASSERT_TRUE(todays.back().ok);
  }
  for (double dx : {0.0, 0.012, 0.025, 0.037}) {
    for (double dy : {0.0, 0.012, 0.025, 0.037}) {
      Cells m;
      m.frame.x += dx;
      m.frame.y += dy;
      m.box(-0.925 - 0.1515, -0.925 + 0.1515, 2.56 - 0.108, 2.56 + 0.108);
      const ParkPathCheck check = m.check(), plan = m.check(0.0, 0.0);
      for (std::size_t k = 0; k < todays.size(); ++k) {
        EXPECT_TRUE(plan.keepsAllowance(todays[k])) << "cells moved by " << dx << ", " << dy;
      }
      const std::size_t k = (shift + shift / 4) % 4;   // not always the same start for one dy
      ++shift;
      expectSamePath(planBayPath(starts[k], bay("P1"), BayPathParams{}, &check), todays[k]);
    }
  }
  Cells near;
  near.box(-1.20, -0.90, 2.33, 2.40);
  const ParkPathCheck check = near.check();
  const BayPathResult today = planBayPath(starts[0], bay("P1"), BayPathParams{});
  EXPECT_FALSE(check.keepsAllowance(today));
  expectSamePath(planBayPath(starts[0], bay("P1"), BayPathParams{}, &check), today);
}
