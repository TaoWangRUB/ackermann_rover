// A plan's candidates for display (design D8 of add-lane-borrow-pass): handing them out changes
// nothing about the plan, their outcomes agree with the plan's counts, and the markers built from
// them.
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "frenet_pursuit_controller/candidate_markers.hpp"
#include "frenet_pursuit_controller/frenet_planner.hpp"
#include "frenet_pursuit_controller/frenet_pursuit.hpp"
#include "obstacles.hpp"

using namespace frenet_pursuit_controller;  // NOLINT
using visualization_msgs::msg::Marker;

namespace
{

/// Lane borrowing with the hall's lane geometry, at the rover's 0.30 m/s.
FrenetPursuitParams params()
{
  FrenetPursuitParams p;
  p.planner.speed.v_max = 0.30;
  p.planner.speed.v_min = 0.30;
  p.borrow.enabled = true;
  p.borrow.lane_width_m = 0.40;
  p.borrow.line_width_m = 0.02;
  p.borrow.oncoming_speed_mps = 0.0;
  return p;
}

std::vector<Point2> straight(double length)
{
  std::vector<Point2> pts;
  const int n = static_cast<int>(std::lround(length / 0.05));
  for (int i = 0; i <= n; ++i) {
    pts.push_back({0.05 * i, 0.0});
  }
  return pts;
}

/// 4.5 m of a circle of this radius from the origin along x, to the left (side 1) or right (-1).
std::vector<Point2> arc(double radius, double side)
{
  std::vector<Point2> pts;
  for (double s = 0.0; s <= 4.5 + 1e-9; s += 0.05) {
    pts.push_back({radius * std::sin(s / radius), side * radius * (1.0 - std::cos(s / radius))});
  }
  return pts;
}

/// A lane (12 m along x unless given) with the lane corridor, a costmap and a planner.
struct Bench
{
  ReferenceLine ref;
  LaneCorridor corridor;
  FrenetPlanner planner;
  obstacles::Grid grid{-1.0, -2.0, 13.0, 2.0};
  CollisionFn contact;
  CollisionFn band;

  explicit Bench(
    const FrenetPursuitParams & p = params(), const std::vector<Point2> & path = straight(12.0))
  : planner(p.planner)
  {
    EXPECT_EQ(ref.build(path, ReferenceLineParams{}), "");
    corridor.build(ref, p.borrow, true);
    EXPECT_TRUE(corridor.active());
    const obstacles::Footprint band_fp = obstacles::footprint(p.borrow.pass_clearance_m);
    contact = [this](double x, double y, double yaw) {return grid.footprintHits(x, y, yaw);};
    band = [this, band_fp](double x, double y, double yaw) {
        return grid.footprintHits(x, y, yaw, band_fp);
      };
  }
  Bench(const Bench &) = delete;
  Bench & operator=(const Bench &) = delete;
};

FrenetState at(double s, double d = 0.0, double dd = 0.0)
{
  FrenetState f;
  f.s = s;
  f.d = d;
  f.dd = dd;
  f.v = 0.30;
  return f;
}

/// A box in the own lane, its near face 1.6 m ahead of s 1.0.
obstacles::Rect ownBox() {return obstacles::box(2.7, 0.0, 0.0, 0.2, 0.2);}
/// A wall across both lanes there.
obstacles::Rect wall() {return obstacles::box(2.625, 0.2, 0.0, 0.05, 2.0);}

/// Exactly equal, NaN equal to NaN.
void expectSame(double a, double b, const char * what)
{
  EXPECT_TRUE(a == b || (std::isnan(a) && std::isnan(b))) << what << ": " << a << " / " << b;
}

void expectSame(const Trajectory & a, const Trajectory & b)
{
  EXPECT_EQ(a.valid, b.valid);
  expectSame(a.s0, b.s0, "s0");
  expectSame(a.S, b.S, "S");
  expectSame(a.T, b.T, "T");
  expectSame(a.s_horizon, b.s_horizon, "s_horizon");
  expectSame(a.d_end, b.d_end, "d_end");
  expectSame(a.cost, b.cost, "cost");
  expectSame(a.max_abs_kappa, b.max_abs_kappa, "max_abs_kappa");
  EXPECT_EQ(a.feasible, b.feasible);
  EXPECT_EQ(a.obstacle_stop, b.obstacle_stop);
  expectSame(a.s_collision, b.s_collision, "s_collision");
  EXPECT_EQ(a.road_stop, b.road_stop);
  EXPECT_EQ(a.view_stop, b.view_stop);
  EXPECT_EQ(a.wait_stop, b.wait_stop);
  EXPECT_EQ(a.wait_cap, b.wait_cap);
  for (int i = 0; i < 6; ++i) {
    expectSame(a.lat.a[i], b.lat.a[i], "quintic coefficient");
  }
  expectSame(a.lat.length, b.lat.length, "quintic length");
  ASSERT_EQ(a.profile.valid(), b.profile.valid());
  if (a.profile.valid()) {
    expectSame(a.profile.sStart(), b.profile.sStart(), "profile start");
    expectSame(a.profile.sStop(), b.profile.sStop(), "profile stop");
    expectSame(a.profile.sEnd(), b.profile.sEnd(), "profile end");
    for (double s = a.profile.sStart(); s <= a.profile.sEnd(); s += 0.05) {
      expectSame(a.profile.speedAt(s), b.profile.speedAt(s), "profile speed");
    }
  }
}

void expectSame(const PlanStats & a, const PlanStats & b)
{
  EXPECT_EQ(a.candidates, b.candidates);
  EXPECT_EQ(a.evaluated, b.evaluated);
  EXPECT_EQ(a.feasible, b.feasible);
  EXPECT_EQ(a.collision_checks, b.collision_checks);
  EXPECT_EQ(a.corridor_rejections, b.corridor_rejections);
  EXPECT_EQ(a.own_offsets_only, b.own_offsets_only);
  EXPECT_EQ(a.own_lane_blocked, b.own_lane_blocked);
  expectSame(a.first_contact_s, b.first_contact_s, "first_contact_s");
  EXPECT_EQ(a.band_checks, b.band_checks);
  EXPECT_EQ(a.band_counted, b.band_counted);
  EXPECT_EQ(a.band_poses, b.band_poses);
  EXPECT_EQ(a.move_out_rejections, b.move_out_rejections);
  EXPECT_EQ(a.way_back_band_refusals, b.way_back_band_refusals);
  EXPECT_EQ(a.move_out_band_refusals, b.move_out_band_refusals);
  EXPECT_EQ(a.fine_fallbacks, b.fine_fallbacks);
  EXPECT_EQ(a.fine_taken, b.fine_taken);
  EXPECT_EQ(a.fine_candidates, b.fine_candidates);
}

int count(const std::vector<PlannedCandidate> & cs, CandidateOutcome o)
{
  return static_cast<int>(std::count_if(cs.begin(), cs.end(),
    [o](const PlannedCandidate & c) {return c.outcome == o;}));
}

std::size_t pointsOf(const std::vector<PlannedCandidate> & cs)
{
  std::size_t n = 0;
  for (const auto & c : cs) {
    n += c.points.size();
  }
  return n;
}

/// The planner's choice, free or stopped on.
bool chosen(CandidateOutcome o)
{
  return o == CandidateOutcome::kTaken || o == CandidateOutcome::kTakenStop;
}

const PlannedCandidate * taken(const std::vector<PlannedCandidate> & cs)
{
  const auto it = std::find_if(cs.begin(), cs.end(),
      [](const PlannedCandidate & c) {return chosen(c.outcome);});
  return it == cs.end() ? nullptr : &*it;
}

/// One plan's situation.
struct Case
{
  std::string name;
  std::function<void(Bench &)> scene;
  FrenetState start;
  bool with_corridor{true};
  bool allow_borrow{true};
  bool collision{true};
  CollisionFn band;   // empty: the bench's
};

std::vector<Case> cases()
{
  const auto empty = [](Bench &) {};
  const auto box = [](Bench & b) {b.grid.add(ownBox());};
  const auto both = [](Bench & b) {b.grid.add(wall());};
  std::vector<Case> out;
  out.push_back({"free lane", empty, at(1.0), true, false, true, {}});
  out.push_back({"box, no borrow allowed", box, at(1.0), true, false, true, {}});
  out.push_back({"box, moving out", box, at(1.0), true, true, true, {}});
  out.push_back({"box, every move out inside the band", box, at(1.0), true, true, true,
      [](double, double y, double) {return y > 0.15;}});
  out.push_back({"both lanes blocked", both, at(1.0), true, true, true, {}});
  out.push_back({"way back, partly inside the band", empty, at(1.0, 0.35), true, true, true,
      [](double, double y, double) {return y < 0.18;}});
  out.push_back({"own lane, every pose inside the band", empty, at(1.0), true, false, true,
      [](double, double, double) {return true;}});
  out.push_back({"over the road's edge", empty, at(1.0, -0.039, -0.25), true, false, true, {}});
  out.push_back({"no corridor, box", box, at(1.0, 0.02), false, true, true, {}});
  out.push_back({"no corridor, no collision check", empty, at(1.0, 0.10), false, true, false, {}});
  return out;
}

Trajectory planCase(
  const Case & c, const Bench & b, PlanStats * stats, std::vector<PlannedCandidate> * candidates)
{
  return b.planner.plan(b.ref, c.start, 0.30, b.ref.length(),
           c.collision ? b.contact : CollisionFn(), stats,
           c.with_corridor ? &b.corridor : nullptr, c.allow_borrow, c.band ? c.band : b.band,
           candidates);
}

/// n candidates of these outcomes, two points each, the i-th at y = i.
std::vector<PlannedCandidate> made(const std::vector<CandidateOutcome> & outcomes)
{
  std::vector<PlannedCandidate> out;
  for (std::size_t i = 0; i < outcomes.size(); ++i) {
    PlannedCandidate c;
    c.outcome = outcomes[i];
    const double y = static_cast<double>(i);
    c.points = {{0.0, y}, {1.0, y}};
    out.push_back(c);
  }
  return out;
}

MarkerHeader header()
{
  MarkerHeader h;
  h.frame_id = "course";
  h.stamp.sec = 12;
  h.stamp.nanosec = 345u;
  return h;
}

}  // namespace

// The finish condition: the same plan and the same counts, exactly, with collecting on and off.
TEST(PlanCandidates, CollectingChangesNothingAboutThePlan)
{
  std::set<CandidateOutcome> seen;
  for (const Case & c : cases()) {
    SCOPED_TRACE(c.name);
    Bench b;
    c.scene(b);
    PlanStats off_stats;
    PlanStats on_stats;
    std::vector<PlannedCandidate> candidates(3);   // what an earlier plan left is cleared
    const Trajectory off = planCase(c, b, &off_stats, nullptr);
    const Trajectory on = planCase(c, b, &on_stats, &candidates);
    expectSame(off, on);
    expectSame(off_stats, on_stats);
    std::printf("[candidates] %s: d_end %+.3f m, %zu candidates (%zu points):", c.name.c_str(),
      on.d_end, candidates.size(), pointsOf(candidates));
    for (const CandidateStyle & s : candidateStyles()) {
      if (count(candidates, s.outcome) > 0) {
        std::printf(" %d %s", count(candidates, s.outcome), s.ns);
        seen.insert(s.outcome);
      }
    }
    std::printf("\n");
    // Every candidate of the plan, and the one it took.
    const int own = static_cast<int>(b.planner.params().lateral_end_offsets_m.size()) * 13;
    EXPECT_EQ(static_cast<int>(candidates.size()),
      on_stats.candidates + on_stats.fine_candidates + (on_stats.own_offsets_only ? own : 0));
    // One choice, and whether it is free or the rover stops on it.
    EXPECT_EQ(count(candidates, CandidateOutcome::kTaken), on.obstacle_stop ? 0 : 1);
    EXPECT_EQ(count(candidates, CandidateOutcome::kTakenStop), on.obstacle_stop ? 1 : 0);
    ASSERT_NE(taken(candidates), nullptr);
    EXPECT_EQ(taken(candidates)->d_end, on.d_end);
    const auto & pts = taken(candidates)->points;
    ASSERT_EQ(pts.size(), 41u);   // the checked length, 2.0 m every 0.05 m
    for (std::size_t i = 0; i < pts.size(); ++i) {
      const CartesianState q = on.cartesian(b.ref, c.start.s + 0.05 * static_cast<double>(i));
      EXPECT_NEAR(pts[i].x, q.x, 1e-9);
      EXPECT_NEAR(pts[i].y, q.y, 1e-9);
    }
  }
  // Between them the situations show every outcome the planner gives (kOverruled is the
  // controller's: TheHeldPlanInsteadOfTheChoiceIsMarked).
  for (const CandidateStyle & s : candidateStyles()) {
    if (s.outcome != CandidateOutcome::kOverruled) {
      EXPECT_EQ(seen.count(s.outcome), 1u) << s.ns;
    }
  }
}

// The outcomes agree with the plan's own counts: a box in the own lane, the plan moves out.
TEST(PlanCandidates, OutcomesMatchTheStats)
{
  Bench b;
  b.grid.add(ownBox());
  PlanStats st;
  std::vector<PlannedCandidate> cs;
  const Trajectory t = b.planner.plan(b.ref, at(1.0), 0.30, b.ref.length(), b.contact, &st,
      &b.corridor, true, b.band, &cs);
  ASSERT_FALSE(st.own_offsets_only);
  ASSERT_EQ(st.fine_candidates, 0);
  ASSERT_FALSE(st.band_counted);
  EXPECT_GE(t.d_end, 0.30);
  ASSERT_EQ(static_cast<int>(cs.size()), st.candidates);
  EXPECT_EQ(count(cs, CandidateOutcome::kNotWalked), st.candidates - st.evaluated);
  EXPECT_EQ(count(cs, CandidateOutcome::kLimits),
    st.evaluated - st.feasible + st.move_out_rejections);
  EXPECT_EQ(count(cs, CandidateOutcome::kCorridor), st.corridor_rejections);
  EXPECT_EQ(count(cs, CandidateOutcome::kRefusedInBand),
    st.move_out_band_refusals + st.way_back_band_refusals);
  EXPECT_GT(count(cs, CandidateOutcome::kCollision), 0);
  EXPECT_GT(count(cs, CandidateOutcome::kLimits), 0);
  EXPECT_GT(count(cs, CandidateOutcome::kNotWalked), 0);
}

// Nothing is free: the choice is told apart from a free one (no corridor, a box: 13 candidates).
TEST(PlanCandidates, AChoiceThatIsItselfInContactIsMarked)
{
  Bench b;
  b.grid.add(ownBox());
  std::vector<PlannedCandidate> cs;
  const Trajectory t = b.planner.plan(b.ref, at(1.0, 0.02), 0.30, b.ref.length(), b.contact,
      nullptr, nullptr, true, CollisionFn(), &cs);
  ASSERT_TRUE(t.obstacle_stop);
  ASSERT_EQ(cs.size(), 13u);
  EXPECT_EQ(count(cs, CandidateOutcome::kTakenStop), 1);
  EXPECT_EQ(count(cs, CandidateOutcome::kCollision), 12);
}

// A candidate whose body leaves the corridor: the start is over the own lane's edge line, so the
// candidates of the corridor and of the lane-centre plan after it leave the road.
TEST(PlanCandidates, LeavingTheCorridorIsNamed)
{
  Bench b;
  PlanStats st;
  std::vector<PlannedCandidate> cs;
  const Trajectory t = b.planner.plan(b.ref, at(1.0, -0.039, -0.25), 0.30, b.ref.length(),
      b.contact, &st, &b.corridor, false, b.band, &cs);
  ASSERT_TRUE(st.own_offsets_only);
  ASSERT_TRUE(t.road_stop);
  // Of the lane-centre plan's candidates (the last 13) the taken one is the one that gets furthest;
  // the others leave the road too.
  EXPECT_EQ(count(cs, CandidateOutcome::kTaken), 0);
  EXPECT_EQ(count(cs, CandidateOutcome::kTakenStop), 1);
  int own_corridor = 0;
  ASSERT_GE(cs.size(), 13u);
  for (std::size_t i = cs.size() - 13; i < cs.size(); ++i) {
    own_corridor += cs[i].outcome == CandidateOutcome::kCorridor ? 1 : 0;
  }
  EXPECT_EQ(own_corridor, 12);
  EXPECT_EQ(count(cs, CandidateOutcome::kCollision), 0);
}

// Both lanes of a straight blocked, at the two shipped checked lengths (2.2 m: the simulator's). The
// cap holds it. A right-hand curve has more: TheCapHoldsOnCurves.
TEST(PlanCandidates, TheLargestPlanFitsTheCap)
{
  for (const double length : {2.0, 2.2}) {
    FrenetPursuitParams p = params();
    p.planner.collision_check_length_m = length;
    Bench b(p);
    b.grid.add(wall());
    PlanStats st;
    std::vector<PlannedCandidate> cs;
    b.planner.plan(b.ref, at(1.0), 0.30, b.ref.length(), b.contact, &st, &b.corridor, true, b.band,
      &cs);
    std::printf("[candidates] both lanes blocked, checked length %.1f m: %d on the grid, %d fine, "
      "%zu in all, %zu points (cap %zu)\n", length, st.candidates, st.fine_candidates, cs.size(),
      pointsOf(cs), kMaxCandidatePoints);
    EXPECT_EQ(st.candidates, 143);
    EXPECT_EQ(cs.size(), 299u);
    EXPECT_EQ(pointsOf(cs), length < 2.1 ? 12259u : 13455u);
    EXPECT_LE(pointsOf(cs), kMaxCandidatePoints);
    std::size_t left_out = 99;
    const auto msg = candidateMarkers(cs, header(), kMaxCandidatePoints, &left_out);
    EXPECT_EQ(left_out, 0u);
    EXPECT_EQ(msg.markers.size(), 300u);
  }
}

// On a curve the outermost grid offset, and with it the number of fine offsets, differs from a
// straight's. Both lanes blocked 1 m ahead: the message stays within the cap and has the choice.
TEST(PlanCandidates, TheCapHoldsOnCurves)
{
  struct Curve {const char * name; double radius; double side;};
  for (const Curve & c : {Curve{"right, radius 1.5 m", 1.5, -1.0},
      Curve{"right, radius 1.0 m", 1.0, -1.0}, Curve{"left, radius 1.5 m", 1.5, 1.0}})
  {
    for (const double length : {2.0, 2.2}) {
      SCOPED_TRACE(c.name);
      FrenetPursuitParams p = params();
      p.planner.collision_check_length_m = length;
      Bench b(p, arc(c.radius, c.side));
      const CollisionFn beyond = [&c](double x, double y, double) {
          double a = std::atan2(x, c.radius - c.side * y);   // the angle travelled on the circle
          a += a < -0.5 ? 2.0 * M_PI : 0.0;
          return c.radius * a > 2.0;
        };
      PlanStats st;
      std::vector<PlannedCandidate> cs;
      const Trajectory t = b.planner.plan(b.ref, at(1.0), 0.30, b.ref.length(), beyond, &st,
          &b.corridor, true, beyond, &cs);
      ASSERT_TRUE(t.obstacle_stop);
      std::size_t left_out = 0;
      const auto msg = candidateMarkers(cs, header(), kMaxCandidatePoints, &left_out);
      std::size_t points = 0;
      int choices = 0;
      for (const Marker & m : msg.markers) {
        points += m.points.size();
        choices += m.ns == "taken_stop" ? 1 : 0;
      }
      std::printf("[candidates] %s, checked length %.1f m: %d on the grid, %d fine, %zu in all, "
        "%zu points; drawn %zu (cap %zu), %zu left out\n", c.name, length, st.candidates,
        st.fine_candidates, cs.size(), pointsOf(cs), points, kMaxCandidatePoints, left_out);
      EXPECT_LE(points, kMaxCandidatePoints);
      EXPECT_EQ(choices, 1);
    }
  }
}

// The controller cycle: two controllers on the same poses, one collecting. The box is confirmed as
// a block and passed; every command and every count is the same.
TEST(PlanCandidates, CollectingChangesNoCommand)
{
  Bench b;
  b.grid.add(ownBox());
  FrenetPursuitParams p = params();
  p.borrow.confirm_s = 0.5;
  FrenetPursuit off(p);
  FrenetPursuit on(p);
  on.collectCandidates(true);
  ASSERT_EQ(off.setPath(straight(8.0)), "");
  ASSERT_EQ(on.setPath(straight(8.0)), "");
  Pose2 pose{0.3, 0.0, 0.0};
  double v = 0.0;
  double w = 0.0;
  int plans = 0;
  int borrows = 0;
  for (int i = 0; i < 300; ++i) {
    const double t = 0.1 * i;
    const StepResult a = off.step(pose, v, w, b.contact, t, b.band);
    const StepResult c = on.step(pose, v, w, b.contact, t, b.band);
    ASSERT_EQ(a.status, StepStatus::kOk);
    ASSERT_EQ(c.status, StepStatus::kOk);
    ASSERT_EQ(a.replan, c.replan);
    ASSERT_EQ(a.v, c.v);
    ASSERT_EQ(a.yaw_rate, c.yaw_rate);
    ASSERT_EQ(a.curvature, c.curvature);
    ASSERT_EQ(a.borrowing, c.borrowing);
    expectSame(a.plan_stats, c.plan_stats);
    expectSame(off.trajectory(), on.trajectory());
    EXPECT_TRUE(off.candidates().empty());
    if (c.replan != ReplanReason::kNone) {
      ++plans;
      const auto & cs = on.candidates();
      EXPECT_EQ(static_cast<int>(cs.size()), c.plan_stats.candidates +
        c.plan_stats.fine_candidates + (c.plan_stats.own_offsets_only ? 13 : 0));
      const bool other = c.held_kept || c.held_stop;
      const bool stop = on.trajectory().obstacle_stop;
      EXPECT_EQ(count(cs, CandidateOutcome::kTaken), other || stop ? 0 : 1);
      EXPECT_EQ(count(cs, CandidateOutcome::kTakenStop), !other && stop ? 1 : 0);
      EXPECT_EQ(count(cs, CandidateOutcome::kOverruled), other ? 1 : 0);
      if (!other) {
        ASSERT_NE(taken(cs), nullptr);
        EXPECT_EQ(taken(cs)->d_end, on.trajectory().d_end);
      }
      borrows += c.borrow_started ? 1 : 0;
    }
    v = a.v;
    w = a.yaw_rate;
    for (int k = 0; k < 10; ++k) {
      pose.x += 0.01 * v * std::cos(pose.yaw);
      pose.y += 0.01 * v * std::sin(pose.yaw);
      pose.yaw += 0.01 * w;
    }
    if (HasFailure()) {
      break;
    }
  }
  std::printf("[candidates] two controllers past a box: %d plans, %d borrows, end x %.2f m\n",
    plans, borrows, pose.x);
  EXPECT_GE(borrows, 1);
  EXPECT_GT(pose.x, 3.2);
}

// The planner takes a move out, the controller refuses the pass (D20: its sight for oncoming
// traffic would reach beyond the path's end): the choice is marked as overruled.
TEST(PlanCandidates, TheHeldPlanInsteadOfTheChoiceIsMarked)
{
  Bench b;
  b.grid.add(ownBox());
  FrenetPursuitParams p = params();
  p.borrow.confirm_s = 0.0;
  p.borrow.oncoming_speed_mps = 0.5;
  p.replan_every_n_cycles = 1;
  FrenetPursuit core(p);
  core.collectCandidates(true);
  ASSERT_EQ(core.setPath(straight(6.5)), "");
  const ViewFn seen = [](double, double, double) {return true;};
  StepResult r;
  for (int i = 0; i < 3 && !r.sight_not_seen; ++i) {
    r = core.step({1.0, 0.0, 0.0}, 0.30, 0.0, b.contact, 0.1 * i, b.band, seen, seen);
    ASSERT_EQ(r.status, StepStatus::kOk);
  }
  ASSERT_TRUE(r.sight_not_seen);
  const auto & cs = core.candidates();
  EXPECT_EQ(count(cs, CandidateOutcome::kTaken) + count(cs, CandidateOutcome::kTakenStop), 0);
  ASSERT_EQ(count(cs, CandidateOutcome::kOverruled), 1);
  for (const PlannedCandidate & c : cs) {
    if (c.outcome == CandidateOutcome::kOverruled) {
      EXPECT_GT(c.d_end, 0.2);
    }
  }
  EXPECT_EQ(core.trajectory().d_end, 0.0);
}

// A pass is under way and a re-plan finds nothing valid (here: contact everywhere but on the held
// trajectory): the held pass is kept, or stopped on where it is blocked further ahead. Either way the
// planner's choice, a stop on the lane-centre plan, is not what is driven.
TEST(PlanCandidates, AHeldPassKeptOrStoppedOnOverrulesTheChoice)
{
  for (const bool blocked_ahead : {false, true}) {
    SCOPED_TRACE(blocked_ahead);
    Bench b;
    b.grid.add(ownBox());
    FrenetPursuitParams p = params();
    p.borrow.confirm_s = 0.0;
    p.borrow.give_up_blocked_move_out = false;
    p.replan_every_n_cycles = 1;
    FrenetPursuit core(p);
    core.collectCandidates(true);
    ASSERT_EQ(core.setPath(straight(8.0)), "");
    StepResult r;
    for (int i = 0; i < 3 && !r.borrow_started; ++i) {
      r = core.step({1.0, 0.0, 0.0}, 0.30, 0.0, b.contact, 0.1 * i, b.band);
    }
    ASSERT_TRUE(r.borrow_started);
    EXPECT_EQ(count(core.candidates(), CandidateOutcome::kTaken), 1);
    const Trajectory held = core.trajectory();
    const CollisionFn off_it = [&held, blocked_ahead](double x, double y, double) {
        return std::fabs(y - held.d(x)) > 0.0005 || (blocked_ahead && x > 2.4);
      };
    const double x = 1.22;   // between two horizons of the first plan: no candidate is the held one
    r = core.step({x, held.d(x), std::atan(held.dd(x))}, 0.30, 0.0, off_it, 0.5, b.band);
    ASSERT_EQ(r.held_kept, !blocked_ahead);
    ASSERT_EQ(r.held_stop, blocked_ahead);
    EXPECT_EQ(count(core.candidates(), CandidateOutcome::kOverruled), 1);
    EXPECT_EQ(taken(core.candidates()), nullptr);
  }
}

// A race plan has no candidates here: those of the plain plan before it are gone.
TEST(PlanCandidates, ARacePlanLeavesNone)
{
  FrenetPursuitParams p;
  p.planner.speed.v_max = 2.0;
  p.planner.speed.v_min = 0.30;
  p.race.enabled = true;
  p.replan_every_n_cycles = 1;
  FrenetPursuit core(p);
  core.collectCandidates(true);
  ASSERT_EQ(core.setPath(straight(12.0)), "");
  StepResult r = core.step({1.0, 0.0, 0.0}, 2.0, 0.0, CollisionFn(), 0.0);
  ASSERT_FALSE(r.race_plan);
  EXPECT_EQ(core.candidates().size(), 13u);
  const auto line = std::make_shared<RaceLine>();
  for (const Point2 & q : straight(12.0)) {
    line->x.push_back(q.x);
    line->y.push_back(q.y);
    line->d.push_back(0.0);
  }
  core.setRaceLine(line);
  r = core.step({1.1, 0.0, 0.0}, 2.0, 0.0, CollisionFn(), 0.1);
  ASSERT_TRUE(r.race_plan);
  EXPECT_TRUE(core.candidates().empty());
  EXPECT_EQ(candidateMarkers(core.candidates(), header(), kMaxCandidatePoints).markers.size(), 1u);
}

TEST(CandidateMarkers, TheTableHasEveryOutcomeOnceInTheEnumsOrder)
{
  std::set<std::string> names;
  for (std::size_t i = 0; i < candidateStyles().size(); ++i) {
    const CandidateStyle & s = candidateStyles()[i];
    EXPECT_EQ(static_cast<std::size_t>(s.outcome), i);
    names.insert(s.ns);
    EXPECT_GT(s.a, 0.0f);
    EXPECT_GT(s.width_m, 0.0);
  }
  EXPECT_EQ(names.size(), candidateStyles().size());
  // The last enumerator: a new one after it needs a row (and this line).
  EXPECT_EQ(static_cast<std::size_t>(CandidateOutcome::kNotWalked) + 1, candidateStyles().size());
}

TEST(CandidateMarkers, AnEmptyPlanOnlyDeletesTheEarlierMarkers)
{
  std::size_t left_out = 99;
  const auto msg = candidateMarkers({}, header(), kMaxCandidatePoints, &left_out);
  ASSERT_EQ(msg.markers.size(), 1u);
  EXPECT_EQ(msg.markers[0].action, Marker::DELETEALL);
  EXPECT_EQ(msg.markers[0].header, header());
  EXPECT_EQ(left_out, 0u);
}

TEST(CandidateMarkers, OneStripPerCandidateNamedByItsOutcome)
{
  std::vector<CandidateOutcome> outcomes;
  for (const CandidateStyle & s : candidateStyles()) {
    outcomes.push_back(s.outcome);
  }
  outcomes.push_back(CandidateOutcome::kCollision);
  const auto msg = candidateMarkers(made(outcomes), header(), kMaxCandidatePoints);
  ASSERT_EQ(msg.markers.size(), outcomes.size() + 1);
  EXPECT_EQ(msg.markers[0].action, Marker::DELETEALL);
  std::set<std::pair<std::string, int>> keys;
  for (std::size_t i = 0; i < outcomes.size(); ++i) {
    const Marker & m = msg.markers[i + 1];
    const CandidateStyle & s = candidateStyles()[static_cast<std::size_t>(outcomes[i])];
    EXPECT_EQ(m.action, Marker::ADD);
    EXPECT_EQ(m.type, Marker::LINE_STRIP);
    EXPECT_EQ(m.header, header());
    EXPECT_EQ(m.ns, s.ns);
    EXPECT_EQ(m.color.r, s.r);
    EXPECT_EQ(m.color.g, s.g);
    EXPECT_EQ(m.color.b, s.b);
    EXPECT_EQ(m.color.a, s.a);
    EXPECT_EQ(m.scale.x, s.width_m);
    EXPECT_EQ(m.pose.orientation.w, 1.0);
    keys.insert({m.ns, m.id});
    ASSERT_EQ(m.points.size(), 2u);
    EXPECT_EQ(m.points[0].x, 0.0);
    EXPECT_EQ(m.points[1].x, 1.0);
    EXPECT_EQ(m.points[1].y, static_cast<double>(i));
  }
  EXPECT_EQ(keys.size(), outcomes.size());   // no two markers replace each other
}

TEST(CandidateMarkers, TheChoiceStandsOut)
{
  const auto msg = candidateMarkers(made({CandidateOutcome::kCollision, CandidateOutcome::kTaken,
        CandidateOutcome::kNotWalked}), header(), kMaxCandidatePoints);
  ASSERT_EQ(msg.markers.size(), 4u);
  EXPECT_EQ(msg.markers[2].ns, "taken");
  EXPECT_GT(msg.markers[2].scale.x, msg.markers[1].scale.x);
  EXPECT_GT(msg.markers[2].scale.x, msg.markers[3].scale.x);
}

TEST(CandidateMarkers, TheCapLeavesOutOthersNeverTheChoice)
{
  // Two points each; room for three: the choice (the last one) and the first two others.
  const auto cs = made({CandidateOutcome::kCollision, CandidateOutcome::kLimits,
        CandidateOutcome::kCorridor, CandidateOutcome::kCollision, CandidateOutcome::kTaken});
  std::size_t left_out = 0;
  const auto msg = candidateMarkers(cs, header(), 6, &left_out);
  EXPECT_EQ(left_out, 2u);
  ASSERT_EQ(msg.markers.size(), 4u);
  EXPECT_EQ(msg.markers[1].ns, "collision");
  EXPECT_EQ(msg.markers[2].ns, "limits");
  EXPECT_EQ(msg.markers[3].ns, "taken");
  EXPECT_EQ(msg.markers[3].id, 4);
  // The same for a choice the rover stops on.
  const auto stop = candidateMarkers(made({CandidateOutcome::kCollision,
        CandidateOutcome::kTakenStop}), header(), 0);
  ASSERT_EQ(stop.markers.size(), 2u);
  EXPECT_EQ(stop.markers[1].ns, "taken_stop");
  EXPECT_EQ(stop.markers[1].scale.x, msg.markers[3].scale.x);
  // No room at all: still the choice.
  const auto least = candidateMarkers(cs, header(), 0, &left_out);
  EXPECT_EQ(left_out, 4u);
  ASSERT_EQ(least.markers.size(), 2u);
  EXPECT_EQ(least.markers[1].ns, "taken");
}

// What collecting costs with both lanes of a straight blocked (299 candidates; a right-hand curve
// has more): the plan without and with it, and building the message. Printed, not held to a limit;
// the numbers go into the comment at FrenetPursuitController::publishCandidates.
TEST(CandidateMarkers, CostOfCollecting)
{
  Bench b;
  b.grid.add(wall());
  const auto plan = [&b](std::vector<PlannedCandidate> * cs) {
      PlanStats st;
      b.planner.plan(b.ref, at(1.0), 0.30, b.ref.length(), b.contact, &st, &b.corridor, true,
        b.band, cs);
      return st.evaluated;
    };
  const auto us = [](const std::function<void()> & f) {
      const auto t0 = std::chrono::steady_clock::now();
      f();
      return std::chrono::duration<double, std::micro>(
        std::chrono::steady_clock::now() - t0).count();
    };
  std::vector<double> off, on, build;
  std::vector<PlannedCandidate> cs;
  int evaluated = 0;
  std::size_t markers = 0;
  for (int i = 0; i < 300; ++i) {   // alternating, so a slow stretch of the machine hits both
    off.push_back(us([&]() {evaluated += plan(nullptr);}));
    on.push_back(us([&]() {evaluated += plan(&cs);}));
    build.push_back(us([&]() {
        markers += candidateMarkers(cs, header(), kMaxCandidatePoints).markers.size();
      }));
  }
  const auto print = [](const char * what, std::vector<double> a) {
      std::sort(a.begin(), a.end());
      std::printf("[candidate markers time] %-20s median %6.0f us, worst %6.0f us (%zu runs)\n",
        what, a[a.size() / 2], a.back(), a.size());
    };
  std::printf("[candidate markers time] %zu candidates, %zu points\n", cs.size(), pointsOf(cs));
  print("plan, not collecting", off);
  print("plan, collecting", on);
  print("building the message", build);
  EXPECT_GT(evaluated, 0);
  EXPECT_EQ(markers, 300u * 300u);
}
