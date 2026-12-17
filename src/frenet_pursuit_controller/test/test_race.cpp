// Race sampling round the offline race line (race_planner.hpp; SIMULATOR ONLY): off by default,
// a rover beside the line in the hairpin, the room, and the choice by time. The race line is the
// course_map package's CSV of race_original (RACE_LINE_CSV).
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#include "frenet_pursuit_controller/frenet.hpp"
#include "frenet_pursuit_controller/frenet_planner.hpp"
#include "frenet_pursuit_controller/frenet_pursuit.hpp"
#include "frenet_pursuit_controller/race_planner.hpp"
#include "frenet_pursuit_controller/speed_profile.hpp"

using namespace frenet_pursuit_controller;  // NOLINT

namespace
{

PlannerParams raceParams(double v_max)
{
  PlannerParams p;
  p.speed.v_max = v_max;
  p.speed.v_min = 0.30;
  p.speed.accel_max = 3.0;
  p.speed.decel_max = 3.0;
  p.speed.lateral_accel_max = 3.0;
  p.speed.stop_approach_m = 0.5;
  p.speed.max_length_m = v_max * 8.0 + 1.0;
  p.max_curvature = 1.0 / 0.45;
  p.collision_check_length_m = 2.2;
  return p;
}

struct Lap
{
  std::shared_ptr<RaceLine> line{std::make_shared<RaceLine>()};
  Lap() {EXPECT_EQ(line->load(RACE_LINE_CSV), "");}

  /// The reference line over the race line's samples from index a to b (0.1 m apart).
  ReferenceLine ref(std::size_t a, std::size_t b) const
  {
    std::vector<Point2> pts;
    for (std::size_t i = a; i <= b; ++i) {
      pts.push_back({line->x[i], line->y[i]});
    }
    ReferenceLine r;
    EXPECT_EQ(r.build(pts, ReferenceLineParams{}), "");
    return r;
  }
};

}  // namespace

TEST(RaceLineCsv, LoadsAndMatches)
{
  Lap lap;
  EXPECT_GT(lap.line->x.size(), 2500u);
  const ReferenceLine ref = lap.ref(1900, 2150);   // the hairpin and its straights
  RacePath path;
  double dev = 1.0;
  ASSERT_TRUE(matchRaceLine(ref, *lap.line, &path, &dev));
  EXPECT_LT(dev, 0.005);   // the spline through the samples lies on the line
  // The curvature column is the race line's own (the spline's is noisy): the hairpin is about 1 1/m.
  ASSERT_TRUE(path.hasKappa());
  double kmax = 0.0;
  for (const double k : path.kappa) {kmax = std::max(kmax, std::fabs(k));}
  EXPECT_GT(kmax, 0.9);
  EXPECT_LT(kmax, 1.1);
  EXPECT_LE(std::fabs(path.at(10.0)), 0.1 + 1e-6);
}

TEST(SpeedProfileCurvature, StraightMatchesTheReferenceBuild)
{
  std::vector<Point2> pts;
  for (double x = 0.0; x <= 60.0; x += 0.05) {pts.push_back({x, 0.0});}
  ReferenceLine ref;
  ASSERT_EQ(ref.build(pts, ReferenceLineParams{}), "");
  const SpeedProfileParams sp = raceParams(5.0).speed;
  SpeedProfile a, b;
  a.build(ref, 0.0, 1.0, 5.0, 40.0, sp);
  const int n = 400;
  b.build(std::vector<double>(n + 1, 0.0), std::vector<double>(n + 1, 1.0), 0.0, 0.1, 1.0, 5.0, 40.0, sp);
  EXPECT_NEAR(b.timeAt(20.0), a.timeAt(20.0), 0.02);
  EXPECT_NEAR(b.speedAt(10.0), a.speedAt(10.0), 0.05);
  // A path that is longer than its reference line takes longer.
  SpeedProfile c;
  c.build(std::vector<double>(n + 1, 0.0), std::vector<double>(n + 1, 1.2), 0.0, 0.1, 1.0, 5.0, 40.0, sp);
  EXPECT_GT(c.timeAt(20.0), b.timeAt(20.0));
}

TEST(RacePlan, HairpinRoverBesideTheLine)
{
  Lap lap;
  const ReferenceLine ref = lap.ref(1930, 2130);
  RacePath path;
  double dev = 0;
  ASSERT_TRUE(matchRaceLine(ref, *lap.line, &path, &dev));
  FrenetPlanner planner(raceParams(5.0));
  RaceParams rp;
  rp.enabled = true;
  // On the hairpin's first half (s 195-200 of the lap, 5 m into the reference line).
  FrenetState st;
  st.s = 7.0;
  st.v = 1.8;
  const double o = path.at(st.s);
  st.d = (o + 0.08 <= rp.half_room_m) ? 0.08 : -0.08;   // 0.08 m beside the race line
  Trajectory out;
  RacePlanInfo info;
  const auto t0 = std::chrono::steady_clock::now();
  const bool ok = planner.planRace(rp, path, ref, st, 5.0, ref.length(), 0.0, CollisionFn(), &out, &info, true);
  const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
  ASSERT_TRUE(ok);
  EXPECT_GT(info.within_limits, 0);
  EXPECT_FALSE(info.least_violation);
  // 8 horizons x (the race line + lround(2 half_room_m / uniform_step_m) + 1 = 13 end offsets):
  // 112 (128 with half_room_m 0.147 before 2026-12-17).
  EXPECT_EQ(info.candidates, 112);
  // D12: within the lane border (lane_limit_m) along the whole manoeuvre and a little beyond it,
  // and the manoeuvre ENDS within the band (half_room_m) of the lane centre. In this fixture both
  // bounds hold by the way the candidates are generated (guards on the sampling); the refusal rule
  // itself is held by JustPastTheBandButWithinTheBorderTakesANormalRacePlan.
  for (double x = 0.0; x <= out.S + 2.0; x += 0.05) {
    EXPECT_LE(std::fabs(out.d(st.s + x) + path.at(st.s + x)), rp.lane_limit_m + 1e-6) << x;
  }
  EXPECT_LE(std::fabs(out.d_end + path.at(st.s + out.S)), rp.half_room_m + 1e-6);
  EXPECT_LE(out.max_abs_kappa, 1.0 / 0.45 + 1e-9);
  EXPECT_TRUE(out.profile.valid());
  // It comes back towards the line: the end offset is nearer to it than the start.
  EXPECT_LT(std::fabs(out.d_end), std::fabs(st.d));
  RecordProperty("plan_us", static_cast<int>(us));
  EXPECT_LT(us, 10000.0) << "planning time in a Debug build or a loaded machine may be higher";
}

TEST(RacePlan, SamplesBeyondTheRoomAreInvalid)
{
  Lap lap;
  const ReferenceLine ref = lap.ref(1930, 2130);
  RacePath path;
  double dev = 0;
  ASSERT_TRUE(matchRaceLine(ref, *lap.line, &path, &dev));
  FrenetPlanner planner(raceParams(5.0));
  RaceParams rp;
  rp.enabled = true;
  FrenetState st;
  st.s = 7.0;
  st.v = 1.8;
  // The rover is outside the room: every candidate starts there and is invalid. 3 mm past the
  // border (0.176 + 0.003; 0.20 with the border 0.197 m used until 2026-12-17).
  st.d = 0.179 - path.at(st.s);
  Trajectory out;
  RacePlanInfo info;
  // No candidate is within the limits: the one of least violation is taken (and it is the same
  // for all, the room violated at the start), not refused.
  EXPECT_TRUE(planner.planRace(rp, path, ref, st, 5.0, ref.length(), 0.0, CollisionFn(), &out, &info, true));
  EXPECT_EQ(info.within_limits, 0);
  EXPECT_TRUE(info.least_violation);
  // D12: the border is the limit (0.179 m is 3 mm past it): the excess over it is small, the reach
  // violation (1.8 m/s is too fast for the hairpin from a lane offset of 0.179 m) is the larger part (before D12: room).
  EXPECT_FALSE(info.least_violation_room);
  ASSERT_EQ(info.log.size(), 112u);   // the candidates above
  int selected = 0;
  for (const auto & c : info.log) {
    EXPECT_FALSE(c.valid);
    EXPECT_EQ(c.reason, "room");
    selected += c.selected ? 1 : 0;
  }
  EXPECT_EQ(selected, 1);
  // Heading hard at the edge: the candidates that overshoot are invalid, the others stay inside.
  st.d = rp.half_room_m - 0.01 - path.at(st.s);
  st.dd = 0.4;
  info = RacePlanInfo();
  planner.planRace(rp, path, ref, st, 5.0, ref.length(), 0.0, CollisionFn(), &out, &info, true);
  int room = 0;
  for (const auto & c : info.log) {
    room += c.reason == "room" ? 1 : 0;
  }
  EXPECT_GT(room, 0);
}

TEST(RacePlan, LowerTimeWinsWithoutTheLineWeight)
{
  Lap lap;
  const ReferenceLine ref = lap.ref(1930, 2130);
  RacePath path;
  double dev = 0;
  ASSERT_TRUE(matchRaceLine(ref, *lap.line, &path, &dev));
  FrenetPlanner planner(raceParams(5.0));
  RaceParams rp;
  rp.enabled = true;
  rp.w_line = 0.0;
  rp.w_switch = 0.0;
  rp.w_jerk = 0.0;
  FrenetState st;
  st.s = 5.0;
  st.v = 3.0;
  Trajectory out;
  RacePlanInfo info;
  ASSERT_TRUE(planner.planRace(rp, path, ref, st, 5.0, ref.length(), 0.0, CollisionFn(), &out, &info, true));
  double best = 1e9;
  const RaceCandidateInfo * sel = nullptr;
  int n_valid = 0;
  for (const auto & c : info.log) {
    if (c.valid) {
      ++n_valid;
      best = std::min(best, c.time_s);
    }
    if (c.selected) {sel = &c;}
  }
  ASSERT_NE(sel, nullptr);
  EXPECT_GT(n_valid, 1);
  EXPECT_NEAR(sel->time_s, best, 1e-9);
}

// D13: the shipped race cost has no time term (race_w_time 0). A rover on the race line, within
// reach of the line's speed profile, gets a plan that ends on the line, at stations in a bend and
// in the hairpin. With the time term of 1.0 a candidate that cuts the corner is faster and some
// station gets a plan that ends off the line, so the first half can fail when the weight is wrong.
TEST(RacePlan, WithoutTheTimeTermARoverOnTheLineEndsOnTheLine)
{
  Lap lap;
  struct Place {std::size_t a, b; std::vector<double> stations;};
  const std::vector<Place> places{
    {1930, 2130, {2.0, 4.0, 6.0, 7.0, 8.0, 10.0, 12.0}},   // the hairpin
    {500, 1100, {2.0, 5.0, 10.0, 20.0, 30.0, 40.0}}};      // the esses and the turns round them
  int off_line_with_time = 0;
  int stations = 0;
  for (const auto & pl : places) {
    const ReferenceLine ref = lap.ref(pl.a, pl.b);
    RacePath path;
    double dev = 0;
    ASSERT_TRUE(matchRaceLine(ref, *lap.line, &path, &dev));
    FrenetPlanner planner(raceParams(5.0));
    for (const double s : pl.stations) {
      RaceParams rp;
      rp.enabled = true;
      rp.w_time = 0.0;
      FrenetState st;
      st.s = s;
      st.d = 0.0;   // on the race line: ref is the spline through its samples, d the offset from ref
      st.v = 1.0;
      Trajectory probe;
      ASSERT_TRUE(planner.planRace(rp, path, ref, st, 5.0, ref.length(), 0.0, CollisionFn(), &probe)) << s;
      // 1.0 m/s is within reach everywhere here (the line's ceiling is at least about 1.7 m/s), so
      // the probe leaves the speed at 1.0 m/s.
      st.v = std::min(1.0, 0.9 * probe.profile.maxStartSpeed());   // within reach of the line's profile
      Trajectory t;
      RacePlanInfo info;
      ASSERT_TRUE(planner.planRace(rp, path, ref, st, 5.0, ref.length(), 0.0, CollisionFn(), &t, &info)) << s;
      ++stations;
      EXPECT_FALSE(info.least_violation) << s;
      EXPECT_NEAR(t.d_end, 0.0, 1e-9) << "w_time 0, station " << s << " m of " << pl.a;
      rp.w_time = 1.0;
      Trajectory t1;
      ASSERT_TRUE(planner.planRace(rp, path, ref, st, 5.0, ref.length(), 0.0, CollisionFn(), &t1)) << s;
      if (std::fabs(t1.d_end) > 1e-9) {
        ++off_line_with_time;
        std::printf("w_time 1.0: station %.1f m of the section from sample %zu ends %.3f m off the line\n",
          s, pl.a, t1.d_end);
      }
    }
  }
  EXPECT_GT(stations, 5);
  // Of the stations that end off the line with the time term, the hairpin ones (10 to 17 mm) are
  // the clear effect.
  EXPECT_GT(off_line_with_time, 0) << "no station shows the time term: the test cannot tell the weights apart";
}

TEST(RaceOff, DefaultGivesTheSamePlanAsBefore)
{
  Lap lap;
  const ReferenceLine ref0 = lap.ref(1930, 2130);
  std::vector<Point2> pts;
  for (std::size_t i = 1930; i <= 2130; ++i) {pts.push_back({lap.line->x[i], lap.line->y[i]});}
  FrenetPursuitParams params;
  params.planner = raceParams(5.0);
  EXPECT_FALSE(params.race.enabled);
  FrenetPursuit a(params), b(params);
  b.setRaceLine(lap.line);   // known but not enabled
  ASSERT_EQ(a.setPath(pts), "");
  ASSERT_EQ(b.setPath(pts), "");
  Pose2 pose{pts[3].x, pts[3].y, std::atan2(pts[4].y - pts[3].y, pts[4].x - pts[3].x)};
  const StepResult ra = a.step(pose, 1.0, 0.0, CollisionFn(), 0.0);
  const StepResult rb = b.step(pose, 1.0, 0.0, CollisionFn(), 0.0);
  EXPECT_FALSE(rb.race_plan);
  EXPECT_FALSE(rb.race_fallback);
  EXPECT_EQ(ra.v, rb.v);
  EXPECT_EQ(ra.curvature, rb.curvature);
  EXPECT_EQ(a.trajectory().d_end, b.trajectory().d_end);
  EXPECT_EQ(a.trajectory().cost, b.trajectory().cost);
}

namespace
{

/// One step of a drive, the values that do not depend on the wall clock.
struct DriveRecord
{
  StepStatus status;
  double v, yaw_rate, curvature, angular, s, lateral_error, heading_error, s_speed, remaining, d_end;
  ReplanReason replan;
  bool race_plan, race_fallback, obstacle_stop;
  bool valid;
  double traj_s0, traj_S, traj_T, traj_s_horizon, traj_d_end, traj_cost, traj_max_abs_kappa;
  double pose_x, pose_y, pose_yaw;
};

/// Drive a kinematic vehicle along pts for `metres`: commands every 0.05 s, the pose follows the
/// commanded speed and curvature exactly. An obstacle (a disc beside the path) is added when
/// `obstacle` is set so that the re-plans have something to choose against.
std::vector<DriveRecord> drive(
  FrenetPursuit & core, const std::vector<Point2> & pts, double metres, bool obstacle)
{
  Pose2 pose{pts[3].x, pts[3].y, std::atan2(pts[4].y - pts[3].y, pts[4].x - pts[3].x)};
  const Point2 box{pts[60].x + 0.1, pts[60].y + 0.1};
  CollisionFn collides;
  if (obstacle) {
    collides = [box](double x, double y, double) {
        return std::hypot(x - box.x, y - box.y) < 0.6;
      };
  }
  std::vector<DriveRecord> rec;
  double v = 1.0, yaw_rate = 0.0, t = 0.0, run = 0.0;
  const double dt = 0.05;
  while (run < metres && rec.size() < 2000) {
    const StepResult r = core.step(pose, v, yaw_rate, collides, t);
    const Trajectory & tr = core.trajectory();
    rec.push_back(
      {r.status, r.v, r.yaw_rate, r.curvature, r.angular, r.s, r.lateral_error, r.heading_error,
        r.s_speed, r.remaining, r.d_end, r.replan, r.race_plan, r.race_fallback,
        r.stopping_for_obstacle, tr.valid, tr.s0, tr.S, tr.T, tr.s_horizon, tr.d_end, tr.cost,
        tr.max_abs_kappa, pose.x, pose.y, pose.yaw});
    v = r.v;
    yaw_rate = r.yaw_rate;
    pose.x += v * std::cos(pose.yaw) * dt;
    pose.y += v * std::sin(pose.yaw) * dt;
    pose.yaw += yaw_rate * dt;
    run += v * dt;
    t += dt;
  }
  return rec;
}

}  // namespace

// The user's rule: without the race switch nothing differs. A FrenetPursuit that was given a race
// line but runs with race.enabled false drives exactly like one that never saw a race line: same
// commands, same chosen trajectory, bit for bit, over several re-plans (exact doubles).
TEST(RaceOff, KnownRaceLineChangesNothingOverADrive)
{
  Lap lap;
  std::vector<Point2> pts;
  for (std::size_t i = 1930; i <= 2230; ++i) {pts.push_back({lap.line->x[i], lap.line->y[i]});}
  for (const bool obstacle : {false, true}) {
    FrenetPursuitParams params;
    params.planner = raceParams(5.0);
    ASSERT_FALSE(params.race.enabled);
    FrenetPursuit a(params), b(params);
    b.setRaceLine(lap.line);   // known but not enabled
    ASSERT_EQ(a.setPath(pts), "");
    ASSERT_EQ(b.setPath(pts), "");
    const auto ra = drive(a, pts, 6.0, obstacle);
    const auto rb = drive(b, pts, 6.0, obstacle);
    ASSERT_EQ(ra.size(), rb.size());
    int replans = 0;
    bool moved = false;
    for (std::size_t i = 0; i < ra.size(); ++i) {
      const DriveRecord & x = ra[i];
      const DriveRecord & y = rb[i];
      SCOPED_TRACE("obstacle " + std::to_string(obstacle) + ", step " + std::to_string(i));
      EXPECT_EQ(x.status, y.status);
      EXPECT_EQ(x.v, y.v);
      EXPECT_EQ(x.yaw_rate, y.yaw_rate);
      EXPECT_EQ(x.curvature, y.curvature);
      EXPECT_EQ(x.angular, y.angular);
      EXPECT_EQ(x.s, y.s);
      EXPECT_EQ(x.lateral_error, y.lateral_error);
      EXPECT_EQ(x.heading_error, y.heading_error);
      EXPECT_EQ(x.s_speed, y.s_speed);
      EXPECT_EQ(x.remaining, y.remaining);
      EXPECT_EQ(x.d_end, y.d_end);
      EXPECT_EQ(x.replan, y.replan);
      EXPECT_EQ(x.obstacle_stop, y.obstacle_stop);
      EXPECT_EQ(x.valid, y.valid);
      EXPECT_EQ(x.traj_s0, y.traj_s0);
      EXPECT_EQ(x.traj_S, y.traj_S);
      EXPECT_EQ(x.traj_T, y.traj_T);
      EXPECT_EQ(x.traj_s_horizon, y.traj_s_horizon);
      EXPECT_EQ(x.traj_d_end, y.traj_d_end);
      EXPECT_EQ(x.traj_cost, y.traj_cost);
      EXPECT_EQ(x.traj_max_abs_kappa, y.traj_max_abs_kappa);
      EXPECT_EQ(x.pose_x, y.pose_x);
      EXPECT_EQ(x.pose_y, y.pose_y);
      EXPECT_EQ(x.pose_yaw, y.pose_yaw);
      EXPECT_FALSE(y.race_plan);
      EXPECT_FALSE(y.race_fallback);
      if (x.replan != ReplanReason::kNone) {++replans;}
      if (x.v > 0.0) {moved = true;}
    }
    EXPECT_GE(replans, 3) << "the drive must contain several re-plans (obstacle " << obstacle << ")";
    EXPECT_TRUE(moved);
  }
}

TEST(RaceOn, PathOffTheLineIsRefusedOnce)
{
  Lap lap;
  std::vector<Point2> pts;
  for (std::size_t i = 1930; i <= 2130; ++i) {pts.push_back({lap.line->x[i] + 0.2, lap.line->y[i]});}
  FrenetPursuitParams params;
  params.planner = raceParams(5.0);
  params.race.enabled = true;
  FrenetPursuit core(params);
  core.setRaceLine(lap.line);
  ASSERT_EQ(core.setPath(pts), "");
  Pose2 pose{pts[3].x, pts[3].y, std::atan2(pts[4].y - pts[3].y, pts[4].x - pts[3].x)};
  const StepResult r1 = core.step(pose, 1.0, 0.0, CollisionFn(), 0.0);
  EXPECT_FALSE(r1.race_error.empty());
  EXPECT_FALSE(r1.race_plan);
  const StepResult r2 = core.step(pose, 1.0, 0.0, CollisionFn(), 0.1);
  EXPECT_TRUE(r2.race_error.empty());
}

namespace
{

/// The peak of v^2 |kappa| (m/s^2) of the planned trajectory over the first 3 m, v of its speed
/// profile and kappa of its path.
double peakSideways(const Trajectory & t, const ReferenceLine & ref, double s0)
{
  double peak = 0.0;
  for (double s = s0; s <= s0 + 3.0; s += 0.05) {
    const double v = t.profile.speedAt(s);
    peak = std::max(peak, v * v * std::fabs(t.cartesian(ref, s).kappa));
  }
  return peak;
}

}  // namespace

TEST(RacePlan, BlockedCandidateIsNotChosenAndAllBlockedGivesNoPlan)
{
  Lap lap;
  const ReferenceLine ref = lap.ref(1930, 2130);
  RacePath path;
  double dev = 0;
  ASSERT_TRUE(matchRaceLine(ref, *lap.line, &path, &dev));
  FrenetPlanner planner(raceParams(5.0));
  RaceParams rp;
  rp.enabled = true;
  FrenetState st;
  st.s = 5.0;
  st.v = 3.0;
  Trajectory free_plan;
  ASSERT_TRUE(planner.planRace(rp, path, ref, st, 5.0, ref.length(), 0.0, CollisionFn(), &free_plan));
  // A post on the cheapest candidate's way, 1.5 m ahead: that candidate is not taken.
  const CartesianState post = free_plan.cartesian(ref, st.s + 1.5);
  const CollisionFn blocked = [&](double x, double y, double) {
      return std::hypot(x - post.x, y - post.y) < 0.03;
    };
  Trajectory plan;
  RacePlanInfo info;
  ASSERT_TRUE(planner.planRace(rp, path, ref, st, 5.0, ref.length(), 0.0, blocked, &plan, &info, true));
  EXPECT_GT(info.rejected_collision, 0);
  EXPECT_FALSE(info.least_violation);
  EXPECT_TRUE(plan.d_end != free_plan.d_end || plan.T != free_plan.T);
  for (double s = st.s; s <= st.s + 2.2; s += 0.01) {
    const CartesianState c = plan.cartesian(ref, s);
    EXPECT_GE(std::hypot(c.x - post.x, c.y - post.y), 0.03) << s;
  }
  // Everything blocked: no plan (the caller plans as before), whatever the violation.
  const CollisionFn all = [](double, double, double) {return true;};
  EXPECT_FALSE(planner.planRace(rp, path, ref, st, 5.0, ref.length(), 0.0, all, &plan, &info));
  EXPECT_FALSE(info.least_violation);
  // A blocked least-violation candidate is not taken either.
  st.d = 0.20 - path.at(st.s);
  EXPECT_FALSE(planner.planRace(rp, path, ref, st, 5.0, ref.length(), 0.0, all, &plan, &info));
}

TEST(RacePlan, LeastViolationWhenTheRoverIsOffCentreOrTooFast)
{
  Lap lap;
  const ReferenceLine ref = lap.ref(1930, 2130);
  RacePath path;
  double dev = 0;
  ASSERT_TRUE(matchRaceLine(ref, *lap.line, &path, &dev));
  FrenetPlanner planner(raceParams(5.0));
  RaceParams rp;
  rp.enabled = true;
  FrenetState st;
  st.s = 7.0;
  st.v = 1.8;
  // On a straight, 0.20 m off the lane centre (the border is 0.176 m): the least violation is the
  // start offset itself over the border, and the room is its larger part.
  {
    const ReferenceLine sref = lap.ref(1000, 1300);
    RacePath spath;
    ASSERT_TRUE(matchRaceLine(sref, *lap.line, &spath, &dev));
    FrenetState s0;
    s0.s = 5.0;
    s0.v = 3.0;
    s0.d = 0.20 - spath.at(s0.s);
    Trajectory t0;
    RacePlanInfo i0;
    ASSERT_TRUE(planner.planRace(rp, spath, sref, s0, 5.0, sref.length(), 0.0, CollisionFn(), &t0, &i0));
    EXPECT_TRUE(i0.least_violation);
    EXPECT_TRUE(i0.least_violation_room);
    EXPECT_NEAR(i0.least_violation_value, 0.20 / rp.lane_limit_m - 1.0, 1e-6);
  }
  // In the hairpin, 0.16 m off the lane centre: every candidate is beyond reach at 1.8 m/s (on the
  // line the same speed gets a valid plan: HairpinRoverBesideTheLine), and none is refused for room
  // (D12: 0.16 m is inside the border). Its peak sideways acceleration is below plan()'s.
  st.d = 0.16 - path.at(st.s);
  Trajectory plan, plain;
  RacePlanInfo info;
  ASSERT_TRUE(planner.planRace(rp, path, ref, st, 5.0, ref.length(), 0.0, CollisionFn(), &plan, &info));
  EXPECT_EQ(info.within_limits, 0);
  EXPECT_TRUE(info.least_violation);
  EXPECT_FALSE(info.least_violation_room);
  EXPECT_EQ(info.rejected_room, 0);
  EXPECT_LE(plan.max_abs_kappa, 1.0 / 0.45 + 1e-9);
  PlanStats stats;
  plain = planner.plan(ref, st, 5.0, ref.length(), CollisionFn(), &stats);
  ASSERT_TRUE(plain.valid);
  const double lv_reach = peakSideways(plan, ref, st.s);
  const double pl_reach = peakSideways(plain, ref, st.s);
  RecordProperty("peak_sideways_least_violation_reach", static_cast<int>(lv_reach * 100));
  RecordProperty("peak_sideways_plain_reach", static_cast<int>(pl_reach * 100));
  std::printf("hairpin at 0.16 m, beyond reach: least violation peak v^2 kappa %.2f m/s^2, plan() %.2f m/s^2\n",
    lv_reach, pl_reach);
  EXPECT_LT(lv_reach, pl_reach);

  // 0.5 m/s above the speed the hairpin's profile can be reached from, on the lane centre: the
  // reach is the violation.
  FrenetState fast;
  fast.s = 7.0;
  fast.d = -path.at(fast.s);
  fast.v = 0.0;
  {
    // the highest start speed a candidate can reach (the race line itself) plus 0.5 m/s
    RacePlanInfo i0;
    Trajectory t0;
    fast.v = 1.0;
    ASSERT_TRUE(planner.planRace(rp, path, ref, fast, 5.0, ref.length(), 0.0, CollisionFn(), &t0, &i0));
    fast.v = t0.profile.maxStartSpeed() + 0.5;
  }
  Trajectory plan2;
  RacePlanInfo info2;
  ASSERT_TRUE(planner.planRace(rp, path, ref, fast, 5.0, ref.length(), 0.0, CollisionFn(), &plan2, &info2));
  EXPECT_TRUE(info2.least_violation);
  EXPECT_FALSE(info2.least_violation_room);
  EXPECT_GT(info2.least_violation_value, 0.0);
  const Trajectory plain2 = planner.plan(ref, fast, 5.0, ref.length(), CollisionFn(), &stats);
  ASSERT_TRUE(plain2.valid);
  const double lv_fast = peakSideways(plan2, ref, fast.s);
  const double pl_fast = peakSideways(plain2, ref, fast.s);
  std::printf("too fast (%.2f m/s): least violation peak v^2 kappa %.2f m/s^2, plan() %.2f m/s^2\n",
    fast.v, lv_fast, pl_fast);
  RecordProperty("peak_sideways_least_violation_fast", static_cast<int>(lv_fast * 100));
  RecordProperty("peak_sideways_plain_fast", static_cast<int>(pl_fast * 100));
  EXPECT_LT(lv_fast, pl_fast);
}

namespace
{

/// Largest |lane offset| of base_link along the plan from s0 over `length` metres.
double laneExcursion(
  const Trajectory & t, const RacePath & path, double s0, double length)
{
  double worst = 0.0;
  for (double s = s0; s <= s0 + length; s += 0.02) {
    worst = std::max(worst, std::fabs(t.d(s) + path.at(s)));
  }
  return worst;
}

}  // namespace

// In this fixture (rover on the lane centre at hairpin s = 7 m) no candidate reaches the border
// (with the border 0.197 m and the room 0.147 m used until 2026-12-17 all stayed within about
// 0.186 m; not measured again with 0.176 / 0.126) and every candidate is beyond reach: a rover too fast for every
// candidate still gets a plan of least violation that stays within the border. The rule "none that
// leaves the track while one can stay on it" itself is held by
// NothingThatLeavesTheTrackIsTakenWhileOneCanStayOnIt.
TEST(RaceLeastViolation, RoverInTheRoomButTooFastStaysWithinTheBorder)
{
  Lap lap;
  const ReferenceLine ref = lap.ref(1930, 2130);
  RacePath path;
  double dev = 0;
  ASSERT_TRUE(matchRaceLine(ref, *lap.line, &path, &dev));
  FrenetPlanner planner(raceParams(5.0));
  RaceParams rp;
  rp.enabled = true;
  FrenetState fast;
  fast.s = 7.0;
  fast.d = -path.at(fast.s);
  fast.v = 1.0;
  Trajectory t0;
  ASSERT_TRUE(planner.planRace(rp, path, ref, fast, 5.0, ref.length(), 0.0, CollisionFn(), &t0));
  fast.v = t0.profile.maxStartSpeed() + 0.5;
  Trajectory plan;
  RacePlanInfo info;
  ASSERT_TRUE(planner.planRace(rp, path, ref, fast, 5.0, ref.length(), 0.0, CollisionFn(), &plan, &info));
  ASSERT_TRUE(info.least_violation);
  EXPECT_LE(laneExcursion(plan, path, fast.s, 2.2), rp.lane_limit_m + 1e-6);
}

// While a candidate can stay on the track, none that leaves it is taken: with those that stay
// blocked there is no plan (plan() then stops for what blocks them). Without the lane limit the
// same block leaves a candidate that goes round it beyond the limit.
TEST(RaceLeastViolation, NothingThatLeavesTheTrackIsTakenWhileOneCanStayOnIt)
{
  Lap lap;
  const ReferenceLine ref = lap.ref(1930, 2130);
  RacePath path;
  double dev = 0;
  ASSERT_TRUE(matchRaceLine(ref, *lap.line, &path, &dev));
  FrenetPlanner planner(raceParams(5.0));
  RaceParams rp;
  rp.enabled = true;
  const double limit = rp.lane_limit_m;
  FrenetState st;
  st.s = 7.0;
  st.v = 1.8;
  // On the track, outside the room (0.126 < 0.159 < 0.176; 0.18 with the room 0.147 m and the
  // border 0.197 m used until 2026-12-17, shifted by the half width's 0.021 m).
  st.d = 0.159 - path.at(st.s);
  ASSERT_LT(0.159, limit);
  ASSERT_GT(0.159, rp.half_room_m);
  // The steepest heading out (of a few) from which a candidate can still stay on the track while
  // another is beyond the limit for at least 0.15 m (three steps of the collision check).
  double s_lo = 0.0, s_hi = 0.0;
  bool found = false;
  for (const double dd : {0.10, 0.08, 0.06, 0.04, 0.02}) {
    st.dd = dd;
    Trajectory free_plan;
    RacePlanInfo log;
    if (!planner.planRace(rp, path, ref, st, 5.0, ref.length(), 0.0, CollisionFn(), &free_plan, &log, true) ||
      !log.least_violation || laneExcursion(free_plan, path, st.s, 2.2) > limit)
    {
      continue;   // none can stay on the track from here
    }
    const RaceCandidateInfo * out = nullptr;   // the candidate that leaves the track furthest
    for (const auto & c : log.log) {
      if (c.reason != "curvature" && c.lane_excursion > limit && (!out || c.lane_excursion > out->lane_excursion)) {
        out = &c;
      }
    }
    if (!out) {
      continue;
    }
    const QuinticPolynomial lat = QuinticPolynomial::fit(st.d, st.dd, st.ddd, out->d_end, 0.0, 0.0, out->S);
    s_lo = s_hi = 0.0;
    for (double x = 0.0; x <= 2.2; x += 0.005) {
      if (std::fabs((x > out->S ? out->d_end : lat.p(x)) + path.at(st.s + x)) > limit + 0.003) {
        s_lo = s_lo > 0.0 ? s_lo : st.s + x;
        s_hi = st.s + x;
      }
    }
    if (s_hi - s_lo > 0.15) {
      found = true;
      break;
    }
  }
  ASSERT_TRUE(found) << "no start of the scan has a candidate that stays on the track and one that leaves it";
  std::printf("heading out %.2f: a candidate is beyond the limit from s %.2f to %.2f m\n", st.dd, s_lo, s_hi);
  Trajectory plan;
  RacePlanInfo info;
  // A post over the track's whole width on that stretch: whatever stays on the track meets it.
  const CollisionFn post = [&](double x, double y, double) {
      const auto pr = ref.project(x, y, st.s, ref.length());
      return pr.s >= s_lo && pr.s <= s_hi && std::fabs(pr.d + path.at(pr.s)) <= limit + 0.001;
    };
  EXPECT_FALSE(planner.planRace(rp, path, ref, st, 5.0, ref.length(), 0.0, post, &plan, &info));
  RaceParams loose = rp;
  loose.lane_limit_m = 1.0;   // the rule off
  ASSERT_TRUE(planner.planRace(loose, path, ref, st, 5.0, ref.length(), 0.0, post, &plan, &info));
  EXPECT_GT(laneExcursion(plan, path, st.s, 2.2), limit);
}

// The selected candidate's lane excursion is at most that of every candidate within reach (up to
// the ranking's quantum, lane_limit_m * 1e-6), and the within-reach candidates differ in
// excursion, so the comparison can fail.
static void expectLeastExcursionWithinReach(const RacePlanInfo & info, const RaceParams & rp)
{
  const RaceCandidateInfo * sel = nullptr;
  for (const auto & c : info.log) {
    if (c.selected) {sel = &c;}
  }
  ASSERT_NE(sel, nullptr);
  EXPECT_TRUE(sel->reach_evaluated && sel->within_reach)
    << "the selected candidate is itself within reach, whatever its excursion";
  const double quantum = rp.lane_limit_m * 1e-6;
  int n = 0;
  double lo = 1e9, hi = -1e9;
  for (const auto & c : info.log) {
    if (!c.reach_evaluated || !c.within_reach) {continue;}
    ++n;
    lo = std::min(lo, c.lane_excursion);
    hi = std::max(hi, c.lane_excursion);
    EXPECT_LE(sel->lane_excursion, c.lane_excursion + quantum) << "candidate " << c.id;
  }
  std::printf("within reach: %d candidates, excursion %.4f to %.4f m, selected %.4f m\n", n, lo, hi,
    sel->lane_excursion);
  EXPECT_GE(n, 2);
  EXPECT_GT(hi - lo, 0.001);
}

// On the track but so close to its edge and heading out that no candidate can stay on it: the
// least excursion among the candidates within reach is taken, not plan(), which comes back more
// slowly.
TEST(RaceLeastViolation, RoverThatCannotStayOnTheTrackGetsLessExcursionThanThePlainPlan)
{
  Lap lap;
  const ReferenceLine ref = lap.ref(1930, 2130);
  RacePath path;
  double dev = 0;
  ASSERT_TRUE(matchRaceLine(ref, *lap.line, &path, &dev));
  FrenetPlanner planner(raceParams(5.0));
  RaceParams rp;
  rp.enabled = true;
  FrenetState st;
  st.s = 7.0;
  // Heading out so that no candidate can stay on the track, and slow enough that seven are within
  // reach (excursions 0.216 to 0.235 m). From 1.6 m/s up none is within reach at this heading.
  st.v = 1.55;
  st.d = 0.159 - path.at(st.s);   // 0.18 before 2026-12-17 (see the test before)
  st.dd = 0.2;
  ASSERT_LT(0.159, rp.lane_limit_m);
  Trajectory plan;
  RacePlanInfo info;
  ASSERT_TRUE(planner.planRace(rp, path, ref, st, 5.0, ref.length(), 0.0, CollisionFn(), &plan, &info, true));
  ASSERT_TRUE(info.least_violation);
  const double least = laneExcursion(plan, path, st.s, 2.2);
  EXPECT_GT(least, rp.lane_limit_m);   // the least excursion within reach is taken: none can stay
  expectLeastExcursionWithinReach(info, rp);
  PlanStats stats;
  const Trajectory plain = planner.plan(ref, st, 5.0, ref.length(), CollisionFn(), &stats);
  ASSERT_TRUE(plain.valid);
  const double plain_exc = laneExcursion(plain, path, st.s, 2.2);
  std::printf("heading out at 0.159 m: least violation reaches %.3f m, plan() %.3f m\n", least, plain_exc);
  EXPECT_LT(least, plain_exc);
}

// The same start as the test before, but at 1.8 m/s and dd 0.25: no candidate stays on the track
// and none is within reach (the grip does not allow the start speed on any of them), so planRace
// takes the candidate of least reach violation, whatever its excursion. It still leaves the track
// less far than plan().
TEST(RaceLeastViolation, RoverThatCannotStayOnTheTrackAndIsBeyondEveryReachStillGetsLessExcursionThanThePlainPlan)
{
  Lap lap;
  const ReferenceLine ref = lap.ref(1930, 2130);
  RacePath path;
  double dev = 0;
  ASSERT_TRUE(matchRaceLine(ref, *lap.line, &path, &dev));
  FrenetPlanner planner(raceParams(5.0));
  RaceParams rp;
  rp.enabled = true;
  FrenetState st;
  st.s = 7.0;
  st.v = 1.8;
  st.d = 0.159 - path.at(st.s);   // 0.18 before 2026-12-17 (see the tests before)
  st.dd = 0.25;
  ASSERT_LT(0.159, rp.lane_limit_m);
  Trajectory plan;
  RacePlanInfo info;
  ASSERT_TRUE(planner.planRace(rp, path, ref, st, 5.0, ref.length(), 0.0, CollisionFn(), &plan, &info, true));
  ASSERT_TRUE(info.least_violation);
  int within = 0;
  for (const auto & c : info.log) {
    if (c.reach_evaluated && c.within_reach) {++within;}
  }
  EXPECT_EQ(within, 0) << "this test drives the branch where no candidate is within reach";
  const double least = laneExcursion(plan, path, st.s, 2.2);
  EXPECT_GT(least, rp.lane_limit_m);   // none can stay on the track
  PlanStats stats;
  const Trajectory plain = planner.plan(ref, st, 5.0, ref.length(), CollisionFn(), &stats);
  ASSERT_TRUE(plain.valid);
  const double plain_exc = laneExcursion(plain, path, st.s, 2.2);
  std::printf("heading out at 0.159 m, beyond every reach: least violation reaches %.3f m, plan() %.3f m\n",
    least, plain_exc);
  EXPECT_LT(least, plain_exc);
}

// D11: a rover beyond the border takes, among the candidates within reach, the one of least
// excursion. The rover starts 0.25 m off, beyond the border, so every candidate is refused for room
// and logged with that reason; planRace evaluates them again for curvature and reach and records
// the reach in the log entry (reach_evaluated, within_reach; a curvature violator has none). The
// comparison is against the candidates within reach only. The ranking quantises the room violation
// (excursion / lane_limit_m - 1) to 1e-6, so "least excursion" holds up to lane_limit_m * 1e-6.
// The reach-first order itself is held by
// PastTheBorderTakesAReachableCandidateNotTheFastestWayBack.
TEST(RaceLeastViolation, RoverAlreadyOutsideTheTrackGetsTheLeastExcursionWithinReach)
{
  Lap lap;
  const ReferenceLine sref = lap.ref(1000, 1300);
  RacePath spath;
  double dev = 0;
  ASSERT_TRUE(matchRaceLine(sref, *lap.line, &spath, &dev));
  FrenetPlanner planner(raceParams(5.0));
  RaceParams rp;
  rp.enabled = true;
  FrenetState s0;
  s0.s = 5.0;
  s0.v = 3.0;
  s0.d = 0.25 - spath.at(s0.s);
  // Heading out, so the candidates within reach differ in excursion (0.273 to 0.282 m); with dd 0
  // every one of them has the start offset, 0.250 m, and there is nothing to compare.
  s0.dd = 0.1;
  Trajectory plan;
  RacePlanInfo info;
  ASSERT_TRUE(planner.planRace(rp, spath, sref, s0, 5.0, sref.length(), 0.0, CollisionFn(), &plan, &info, true));
  ASSERT_TRUE(info.least_violation);
  const RaceCandidateInfo * sel = nullptr;
  for (const auto & c : info.log) {
    if (c.selected) {sel = &c;}
  }
  ASSERT_NE(sel, nullptr);
  EXPECT_LE(s0.v, plan.profile.maxStartSpeed() + rp.speed_tolerance_mps);   // the selected is within reach
  EXPECT_TRUE(sel->reach_evaluated);
  EXPECT_TRUE(sel->within_reach);
  const double quantum = rp.lane_limit_m * 1e-6;   // the ranking's quantum of the room violation
  int eligible = 0;
  for (const auto & c : info.log) {
    if (!c.reach_evaluated || !c.within_reach) {continue;}   // beyond reach, or a curvature violator
    ++eligible;
    EXPECT_LE(sel->lane_excursion, c.lane_excursion + quantum) << "candidate " << c.id;
  }
  EXPECT_GE(eligible, 2);
  EXPECT_GE(sel->lane_excursion, 0.25 - 1e-6);
  expectLeastExcursionWithinReach(info, rp);
}

TEST(SpeedProfileCurvature, TooFewStationsOrMismatchedLengthsGiveNoProfile)
{
  const SpeedProfileParams sp = raceParams(5.0).speed;
  SpeedProfile prof;
  prof.build(std::vector<double>{}, std::vector<double>{}, 0.0, 0.1, 1.0, 5.0, 100.0, sp);
  EXPECT_FALSE(prof.valid());
  prof.build(std::vector<double>{0.0}, std::vector<double>{1.0}, 0.0, 0.1, 1.0, 5.0, 100.0, sp);
  EXPECT_FALSE(prof.valid());
  prof.build(std::vector<double>(10, 0.0), std::vector<double>(9, 1.0), 0.0, 0.1, 1.0, 5.0, 100.0, sp);
  EXPECT_FALSE(prof.valid());
  prof.build(std::vector<double>(10, 0.0), std::vector<double>(10, 1.0), 0.0, 0.1, 1.0, 5.0, 100.0, sp);
  EXPECT_TRUE(prof.valid());
}

TEST(SpeedProfileCurvature, CombinedLimitKeepsTheFrictionCircle)
{
  Lap lap;
  ASSERT_TRUE(lap.line->k.size() == lap.line->x.size());
  // The esses and the turns round them (s 50-110 m of the lap), the race line's own curvature.
  const std::size_t a = 500, b = 1100;
  std::vector<double> kappa(lap.line->k.begin() + a, lap.line->k.begin() + b);
  std::vector<double> lf(kappa.size(), 1.0);
  const double ds = 0.1;
  const SpeedProfileParams base = raceParams(10.0).speed;
  const auto worst = [&](bool combined) {
      SpeedProfileParams sp = base;
      sp.combined_accel = combined;
      SpeedProfile prof;
      prof.build(kappa, lf, 0.0, ds, 6.0, 10.0, 1000.0, sp);
      double w = 0.0;
      for (std::size_t i = 0; i + 1 < kappa.size(); ++i) {
        const double v0 = prof.speedAt(static_cast<double>(i) * ds);
        const double v1 = prof.speedAt(static_cast<double>(i + 1) * ds);
        const double acc = (v1 * v1 - v0 * v0) / (2.0 * ds);
        // The pass that set the step took the known (lower speed) end: the start of an
        // acceleration, the end of a braking.
        const std::size_t j = acc >= 0.0 ? i : i + 1;
        const double v = acc >= 0.0 ? v0 : v1;
        const double lat = v * v * std::fabs(kappa[j]) / sp.lateral_accel_max;
        const double lon = acc / sp.accel_max;
        w = std::max(w, std::sqrt(lat * lat + lon * lon));
      }
      return w;
    };
  const double with = worst(true);
  const double without = worst(false);
  std::printf("friction circle over the esses: combined %.3f, plain %.3f\n", with, without);
  EXPECT_LE(with, 1.02);
  EXPECT_GT(without, 1.05);   // the check can fail: without it the circle is left
}

TEST(RaceLineCsv, RefusesBadValues)
{
  const std::string good = RACE_LINE_CSV;
  const std::string dir = ::testing::TempDir();
  const auto write = [&](const std::string & name, const std::string & body) {
      const std::string path = dir + "/" + name;
      std::ofstream(path) << body;
      return path;
    };
  const std::string head = "s_m,d_m,x_m,y_m,heading_rad,curvature_1pm,speed_mps,time_s\n";
  const std::string row = "0.0,0.0,1.0,2.0,0.0,0.0,1.0,0.0\n";
  RaceLine ok;
  EXPECT_EQ(ok.load(write("ok.csv", head + row + row + row)), "");
  for (const char * bad : {"abc", "", "nan", "inf", "1.0x"}) {
    RaceLine l;
    const std::string r = "0.0,0.0,1.0," + std::string(bad) + ",0.0,0.0,1.0,0.0\n";
    const std::string err = l.load(write("bad.csv", head + row + r + row));
    EXPECT_NE(err.find("not a finite number"), std::string::npos) << bad << ": " << err;
  }
  RaceLine missing;
  EXPECT_NE(missing.load(dir + "/no_such_file.csv"), "");
  RaceLine few;
  EXPECT_NE(few.load(write("few.csv", head + row)), "");
}

// The least violation by reach first, then room (design D11, 10 m/s lap of 2026-12-15: a rover
// 0.003 m beyond the room took the candidate that dives back fastest, 11 m/s^2 sideways at 6.4
// m/s). The room is a margin for tracking error, the grip is physical.
namespace
{

/// Reproduces the offset and speed of the rover of the 10 m/s lap of 2026-12-15 (not its place) on
/// the race line's first 250 samples at s = 7 m (a straight), `past` metres beyond the offset `from` (half_room_m, or lane_limit_m).
struct JustOutside
{
  Lap lap;
  ReferenceLine ref{lap.ref(0, 250)};
  RacePath path;
  FrenetPlanner planner{raceParams(10.0)};
  RaceParams rp;
  FrenetState st;
  double from{0.0};
  double past{0.003};
  JustOutside()
  {
    double dev = 0;
    EXPECT_TRUE(matchRaceLine(ref, *lap.line, &path, &dev));
    rp.enabled = true;
    st.s = 7.0;
    from = rp.half_room_m;
  }
  bool plan(double v, Trajectory * t, RacePlanInfo * info)
  {
    st.v = v;
    st.d = from + past - path.at(st.s);
    return planner.planRace(rp, path, ref, st, 10.0, ref.length(), 0.0, CollisionFn(), t, info);
  }
};

}  // namespace

// D12: the lane border is the hard limit. A rover 0.003 m past the band the plans end in, within
// the border, gets a normal race plan that ends in the band (10 m/s lap of 2026-12-15).
TEST(RaceLeastViolation, JustPastTheBandButWithinTheBorderTakesANormalRacePlan)
{
  JustOutside f;
  Trajectory t;
  RacePlanInfo info;
  ASSERT_TRUE(f.plan(6.5, &t, &info));
  EXPECT_FALSE(info.least_violation);
  EXPECT_LE(f.st.v, t.profile.maxStartSpeed() + f.rp.speed_tolerance_mps);
  EXPECT_LE(laneExcursion(t, f.path, f.st.s, 2.2), f.rp.lane_limit_m);
  EXPECT_LE(std::fabs(t.d_end + f.path.at(t.s0 + t.S)), f.rp.half_room_m + 1e-6);
  EXPECT_GE(t.profile.speedAt(f.st.s), f.st.v - f.rp.speed_tolerance_mps);
}

// Beyond the border every candidate is refused for room and the least violation takes reach first,
// then the excess (design D11): a reachable plan, not the fastest way back (11 m/s^2 sideways at
// 6.4 m/s).
TEST(RaceLeastViolation, PastTheBorderTakesAReachableCandidateNotTheFastestWayBack)
{
  JustOutside f;
  f.from = f.rp.lane_limit_m;
  Trajectory t;
  RacePlanInfo info;
  ASSERT_TRUE(f.plan(6.5, &t, &info));
  EXPECT_TRUE(info.least_violation);
  EXPECT_LE(f.st.v, t.profile.maxStartSpeed() + f.rp.speed_tolerance_mps);   // no reach violation
}
