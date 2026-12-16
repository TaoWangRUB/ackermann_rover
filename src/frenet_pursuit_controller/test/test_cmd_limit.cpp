// race.cmd_decel (task 6.3, design add-race-track): the speed command of FrenetPursuit falls by at
// most cmd_decel x the time passed since the last command (on the clock the caller gives) where it
// follows a plan's profile; the stop branches, a rising command, a slower fall, race off, the first
// command after reset() and the first after a cycle that gave no command are untouched. The core is driven cycle by cycle on the course_map package's race line with a point
// vehicle that does exactly what is commanded (speed, yaw rate).
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "frenet_pursuit_controller/frenet_pursuit.hpp"
#include "frenet_pursuit_controller/race_planner.hpp"

using namespace frenet_pursuit_controller;  // NOLINT

namespace
{

constexpr double kDt = 0.05;       // the control period of the drives below
constexpr double kLimit = 6.0;     // the race file's value

PlannerParams planner(double v_max)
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

struct Course
{
  std::shared_ptr<RaceLine> line{std::make_shared<RaceLine>()};
  Course() {EXPECT_EQ(line->load(RACE_LINE_CSV), "");}

  /// The race line's samples from index a to b (0.1 m apart) as a path.
  std::vector<Point2> path(std::size_t a, std::size_t b) const
  {
    std::vector<Point2> pts;
    for (std::size_t i = a; i <= b; ++i) {
      pts.push_back({line->x[i], line->y[i]});
    }
    return pts;
  }
};

FrenetPursuitParams params(bool race, double cmd_decel, double v_max)
{
  FrenetPursuitParams p;
  p.planner = planner(v_max);
  p.control_period_s = kDt;
  p.race.enabled = race;
  p.race.cmd_decel = cmd_decel;
  // The race session's steering and timing (nav2_params_sim_race.yaml), for a point vehicle that
  // does what it is commanded after the speed latency.
  p.steering_law = SteeringLaw::kFeedforwardFeedback;
  p.yaw_rate_speed = YawRateSpeed::kPredicted;
  p.fffb.length_time_s = 0.284;
  p.fffb.length_max_m = 2.13;
  p.fffb.damping = 0.71;
  p.pursuit.lookahead_time_s = 0.40;
  p.pursuit.lookahead_max_m = 3.0;
  p.pursuit.latency_s = 0.05;
  p.pursuit.speed_latency_s = 0.10;
  p.pursuit.speed_hold_periods = 1.0;
  return p;
}

struct Cycle
{
  double v;            // the command
  double remaining;
  bool race_plan;
  ReplanReason replan;
  StepStatus status;
  double lat, head, yawr, curv;
};

/// A point vehicle follows the commanded speed and yaw rate exactly (or, with fixed_speed >= 0,
/// goes at that speed whatever is commanded). `before(i, core)` is called before cycle i (a place
/// to change the speed limit). n cycles.
std::vector<Cycle> drive(
  FrenetPursuit & core, const std::vector<Point2> & pts, double v0, int n,
  const std::function<void(int, FrenetPursuit &)> & before = nullptr, double fixed_speed = -1.0)
{
  Pose2 pose{pts[3].x, pts[3].y, std::atan2(pts[4].y - pts[3].y, pts[4].x - pts[3].x)};
  std::vector<Cycle> rec;
  double v = v0, yaw_rate = 0.0;
  for (int i = 0; i < n; ++i) {
    if (before) {before(i, core);}
    const StepResult r = core.step(pose, v, yaw_rate, CollisionFn(), i * kDt);
    rec.push_back({r.v, r.remaining, r.race_plan, r.replan, r.status, r.lateral_error, r.heading_error, r.yaw_rate, r.curvature});
    v = fixed_speed >= 0.0 ? fixed_speed : r.v;   // fixed_speed: a rover that ignores the command
    yaw_rate = r.yaw_rate;
    pose.x += v * std::cos(pose.yaw) * kDt;
    pose.y += v * std::sin(pose.yaw) * kDt;
    pose.yaw += yaw_rate * kDt;
  }
  return rec;
}

}  // namespace


namespace
{

/// The largest fall of the command between two cycles, and the cycle it ends at.
double largestFall(const std::vector<Cycle> & c, std::size_t from = 1, std::size_t * at = nullptr)
{
  double fall = 0.0;
  for (std::size_t i = std::max<std::size_t>(from, 1); i < c.size(); ++i) {
    if (c[i - 1].v - c[i].v > fall) {
      fall = c[i - 1].v - c[i].v;
      if (at) {*at = i;}
    }
  }
  return fall;
}

constexpr int kEvent = 30;   // the cycle at which the speed limit drops below the command

/// The race profile from 8 m/s down to 6 m/s at once: a straight at the race speed, the speed
/// limit lowered by 2.0 m/s at cycle kEvent (a new plan, whose profile lies 2.0 m/s below the
/// command in force at the read point).
std::vector<Cycle> dropOfTwo(bool race, double cmd_decel)
{
  Course c;
  FrenetPursuit core(params(race, cmd_decel, 8.0));
  core.setRaceLine(c.line);
  const auto pts = c.path(60, 540);
  EXPECT_EQ(core.setPath(pts), "");
  return drive(core, pts, 6.0, 80,
      [](int i, FrenetPursuit & k) {if (i == kEvent) {k.setSpeedLimit(6.0);}});
}

}  // namespace

TEST(CmdLimit, ProfileTwoBelowTheCommandIsFollowedByARamp)
{
  const auto off = dropOfTwo(true, 0.0);
  const auto on = dropOfTwo(true, kLimit);
  ASSERT_EQ(off.size(), on.size());
  // Before the event the two drives are the same.
  for (int i = 0; i < kEvent; ++i) {EXPECT_EQ(off[i].v, on[i].v) << i;}
  EXPECT_NEAR(off[kEvent - 1].v, 8.0, 1e-9);
  // Without the limit: the whole 2.0 m/s in one cycle (today's behaviour).
  EXPECT_NEAR(off[kEvent - 1].v - off[kEvent].v, 2.0, 0.05);
  EXPECT_GT(off[kEvent - 1].v - off[kEvent].v, 3.0 * kLimit * kDt);
  EXPECT_NEAR(off[kEvent].v, 6.0, 1e-9);
  // With it: at most the limit per cycle, in every cycle, until it meets the profile.
  int ramp_cycles = 0;
  for (std::size_t i = 1; i < on.size(); ++i) {
    EXPECT_LE(on[i - 1].v - on[i].v, kLimit * kDt + 1e-9) << "cycle " << i;
    if (on[i - 1].v - on[i].v > 0.5 * kLimit * kDt) {++ramp_cycles;}
  }
  EXPECT_GE(ramp_cycles, 6);   // 2.0 / 0.3 cycles
  EXPECT_NEAR(on[kEvent].v, 8.0 - kLimit * kDt, 1e-9);
  // It meets the profile (the unlimited drive's command, the speed limit) and stays there.
  std::size_t met = on.size();
  for (std::size_t i = kEvent; i < on.size(); ++i) {
    if (on[i].v <= 6.0 + 1e-9) {met = i; break;}
  }
  ASSERT_LT(met, on.size());
  EXPECT_LE(met, static_cast<std::size_t>(kEvent) + 8);
  for (std::size_t i = met; i < on.size(); ++i) {EXPECT_NEAR(on[i].v, 6.0, 1e-9) << i;}
}

TEST(CmdLimit, RaceOffGivesTheSameCommandsWhateverTheValue)
{
  // The same drop without the race switch: the value 6.0 changes no command.
  const auto off = dropOfTwo(false, 0.0);
  const auto on = dropOfTwo(false, kLimit);
  ASSERT_EQ(off.size(), on.size());
  for (std::size_t i = 0; i < off.size(); ++i) {EXPECT_EQ(off[i].v, on[i].v) << i;}
  // and the drop is there to be limited: the plain plan falls by the whole 2.0 m/s too.
  EXPECT_GT(largestFall(off), 3.0 * kLimit * kDt);
}

namespace
{

/// From the straight into the bend of the race line, braking at decel_max 3.0 m/s^2 (a fall of
/// 0.15 m/s per cycle, half the limit) and on to the stop at the end of the path.
std::vector<Cycle> intoTheBend(
  double cmd_decel, double fixed_speed = -1.0, std::size_t end_index = 1500, int n = 400)
{
  Course c;
  FrenetPursuit core(params(true, cmd_decel, 8.0));
  core.setRaceLine(c.line);
  const auto pts = c.path(1000, end_index);
  EXPECT_EQ(core.setPath(pts), "");
  return drive(core, pts, 3.0, n, nullptr, fixed_speed);
}

std::size_t firstZero(const std::vector<Cycle> & c)
{
  for (std::size_t i = 1; i < c.size(); ++i) {
    if (c[i].v == 0.0 && c[i - 1].v > 0.0) {return i;}
  }
  return c.size();
}

}  // namespace

TEST(CmdLimit, RisingCommandAndSlowerFallPassUnchanged)
{
  const auto off = intoTheBend(0.0);
  const auto on = intoTheBend(kLimit);
  ASSERT_EQ(off.size(), on.size());
  // The cycles up to the first fall of the unlimited drive beyond the limit (a new plan in the
  // bend, which the limit holds back; the two drives differ from there on): the drive rises
  // (accel_max), holds 8 m/s, and brakes into the bend at about decel_max.
  std::size_t first_over = off.size();
  for (std::size_t i = 1; i < off.size(); ++i) {
    if (off[i - 1].v - off[i].v > kLimit * kDt) {first_over = i; break;}
  }
  ASSERT_LT(first_over, off.size()) << "the drive is meant to have one fall beyond the limit";
  double top = 0.0, rise = 0.0, low = 1e9, fall = 0.0;
  for (std::size_t i = 1; i < first_over; ++i) {
    top = std::max(top, off[i].v);
    rise = std::max(rise, off[i].v - off[i - 1].v);
    fall = std::max(fall, off[i - 1].v - off[i].v);
    low = std::min(low, off[i].v);
    EXPECT_EQ(off[i].v, on[i].v) << "cycle " << i;
    EXPECT_EQ(off[i].race_plan, on[i].race_plan) << "cycle " << i;
  }
  EXPECT_GT(top, 7.9);
  EXPECT_GT(rise, 0.1);
  EXPECT_LT(low, 3.0);            // braked from 8 m/s into the bend
  EXPECT_GT(fall, 0.10);          // at about decel_max x the period (0.15)
  EXPECT_LT(fall, kLimit * kDt);
  EXPECT_GT(first_over, 100u);
  // The one fall beyond the limit is held to it by the limit.
  EXPECT_GT(off[first_over - 1].v - off[first_over].v, kLimit * kDt);
  EXPECT_LE(on[first_over - 1].v - on[first_over].v, kLimit * kDt + 1e-9);
}

TEST(CmdLimit, StopAtTheEndOfThePathIsAtTheSameCycleAndZero)
{
  // 1. A rover that brakes as commanded.
  {
    const auto off = intoTheBend(0.0, -1.0, 1330);   // the straight before the bend
    const auto on = intoTheBend(kLimit, -1.0, 1330);
    const std::size_t a = firstZero(off), b = firstZero(on);
    ASSERT_LT(a, off.size()) << "the drive must reach the stop";
    EXPECT_EQ(a, b);
    EXPECT_EQ(on[b].v, 0.0);
    EXPECT_EQ(off[a].v, 0.0);
    EXPECT_LE(largestFall(off, 1), kLimit * kDt);   // no fall the limit would hold back before it
    for (std::size_t i = 0; i < a; ++i) {EXPECT_EQ(off[i].v, on[i].v) << "cycle " << i;}
  }
  // 2. The path is cut 1.0 m ahead of a rover that goes at 8 m/s (a rover that ignores the
  // command, so that the two runs see the same poses): the stop is within half a cycle's travel
  // at once, with the command of the cycle before at 8.0. A limit applied to the stop would
  // command 7.7.
  {
    Course c;
    const auto pts = c.path(60, 540);
    const std::size_t cut = 3 + 4 * kEvent + 10;   // 0.4 m of travel per cycle, 0.1 m per sample
    std::vector<std::vector<Cycle>> runs;
    for (const double lim : {0.0, kLimit}) {
      FrenetPursuit core(params(true, lim, 8.0));
      core.setRaceLine(c.line);
      ASSERT_EQ(core.setPath(pts), "");
      runs.push_back(drive(core, pts, 8.0, kEvent + 20,
        [&](int i, FrenetPursuit & k) {
          if (i == kEvent) {
            EXPECT_EQ(k.setPath(std::vector<Point2>(pts.begin(), pts.begin() + cut)), "");
          }
        }, 8.0));
    }
    const auto & off = runs[0];
    const auto & on = runs[1];
    EXPECT_EQ(off[kEvent - 1].v, 8.0);
    EXPECT_EQ(on[kEvent - 1].v, 8.0);
    EXPECT_EQ(off[kEvent].v, 0.0);
    EXPECT_EQ(on[kEvent].v, 0.0);
    for (std::size_t i = 0; i < off.size(); ++i) {EXPECT_EQ(off[i].v, on[i].v) << "cycle " << i;}
  }
}

TEST(CmdLimit, FirstCommandAfterResetIsNotHeldUpByTheRunBefore)
{
  Course c;
  const auto pts = c.path(60, 540);
  const Pose2 pose{pts[3].x, pts[3].y, std::atan2(pts[4].y - pts[3].y, pts[4].x - pts[3].x)};
  // A run at 8 m/s with the limit on; its last command is 8.0.
  FrenetPursuit core(params(true, kLimit, 8.0));
  core.setRaceLine(c.line);
  ASSERT_EQ(core.setPath(pts), "");
  const auto run = drive(core, pts, 6.0, 30);
  ASSERT_NEAR(run.back().v, 8.0, 1e-9);
  // A new run, as the plugin starts one: reset(), the path again, the rover standing near the
  // start at 1 m/s.
  core.reset();
  ASSERT_EQ(core.setPath(pts), "");
  const StepResult first = core.step(pose, 1.0, 0.0, CollisionFn(), 0.0);
  // The same first cycle of a controller that never ran, without the limit.
  FrenetPursuit fresh(params(true, 0.0, 8.0));
  fresh.setRaceLine(c.line);
  ASSERT_EQ(fresh.setPath(pts), "");
  const StepResult expect = fresh.step(pose, 1.0, 0.0, CollisionFn(), 0.0);
  EXPECT_EQ(first.status, StepStatus::kOk);
  EXPECT_EQ(first.v, expect.v);
  // The run before commanded far more than one cycle of the limit above it: a command held up by
  // it would be about 8.0 - 0.3.
  EXPECT_LT(first.v, run.back().v - kLimit * kDt - 1.0);
  // The cycle after is limited from the new run's own command.
  const StepResult second = core.step(pose, first.v, 0.0, CollisionFn(), kDt);
  const StepResult second_expect = fresh.step(pose, first.v, 0.0, CollisionFn(), kDt);
  EXPECT_EQ(second.v, second_expect.v);
}

namespace
{

/// Like drive(), with the controller's clock given: cycle i is called at the time the periods
/// before it add up to (period_of(i) is the time since cycle i - 1; cycle 0 is at 0), and
/// perturb(i, pose) may move the pose the controller is shown (the vehicle itself goes on).
/// The vehicle travels one nominal cycle (kDt) per call whatever the clock says, so that the
/// pose stays inside the controller's search window across a long interval.
std::vector<Cycle> driveClock(
  FrenetPursuit & core, const std::vector<Point2> & pts, double v0, int n,
  const std::function<double(int)> & period_of,
  const std::function<void(int, FrenetPursuit &)> & before = nullptr,
  const std::function<void(int, Pose2 &)> & perturb = nullptr, double fixed_speed = -1.0)
{
  Pose2 pose{pts[3].x, pts[3].y, std::atan2(pts[4].y - pts[3].y, pts[4].x - pts[3].x)};
  std::vector<Cycle> rec;
  double v = v0, yaw_rate = 0.0, t = 0.0;
  for (int i = 0; i < n; ++i) {
    t += i > 0 ? period_of(i) : 0.0;
    if (before) {before(i, core);}
    Pose2 shown = pose;
    if (perturb) {perturb(i, shown);}
    const StepResult r = core.step(shown, v, yaw_rate, CollisionFn(), t);
    rec.push_back({r.v, r.remaining, r.race_plan, r.replan, r.status, r.lateral_error, r.heading_error, r.yaw_rate, r.curvature});
    v = fixed_speed >= 0.0 ? fixed_speed : r.v;
    yaw_rate = r.yaw_rate;
    pose.x += v * std::cos(pose.yaw) * kDt;
    pose.y += v * std::sin(pose.yaw) * kDt;
    pose.yaw += yaw_rate * kDt;
  }
  return rec;
}

/// A fixed-period clock drop: at 8 m/s with the speed limit set to `new_limit` at cycle kEvent.
std::vector<Cycle> dropAtPeriod(double cmd_decel, double period, double new_limit)
{
  Course c;
  FrenetPursuit core(params(true, cmd_decel, 8.0));   // control_period_s stays kDt
  core.setRaceLine(c.line);
  const auto pts = c.path(60, 540);
  EXPECT_EQ(core.setPath(pts), "");
  return driveClock(core, pts, 6.0, 80, [period](int) {return period;},
      [new_limit](int i, FrenetPursuit & k) {if (i == kEvent) {k.setSpeedLimit(new_limit);}});
}

}  // namespace

TEST(CmdLimit, CommandAfterAGapWithoutACommandIsNotHeldUpByTheOldOne)
{
  // The controller reports no path, off path or needs reversing, and gives no command, for g
  // cycles; the plan then in force lies 2.0 m/s below the last command before the gap (the speed
  // limit was lowered meanwhile). The first command after the gap is the one without the limit.
  struct Gap {const char * what; int g; bool reversed;};
  for (const Gap gap : {Gap{"off path, 1 cycle", 1, false}, Gap{"off path, 2 cycles", 2, false},
      Gap{"needs reversing, 1 cycle", 1, true}, Gap{"needs reversing, 2 cycles", 2, true}})
  {
    SCOPED_TRACE(gap.what);
    std::vector<std::vector<Cycle>> runs;
    for (const double lim : {0.0, kLimit}) {
      Course c;
      FrenetPursuit core(params(true, lim, 8.0));
      core.setRaceLine(c.line);
      const auto pts = c.path(60, 540);
      ASSERT_EQ(core.setPath(pts), "");
      // a rover that ignores the command, so that both runs see the same poses
      runs.push_back(driveClock(core, pts, 8.0, 50, [](int) {return kDt;},
        [](int i, FrenetPursuit & k) {if (i == kEvent) {k.setSpeedLimit(6.0);}},
        [&](int i, Pose2 & p) {
          if (i >= kEvent && i < kEvent + gap.g) {
            if (gap.reversed) {p.yaw += M_PI;} else {p.y += 50.0;}
          }
        }, 8.0));
    }
    const auto & off = runs[0];
    const auto & on = runs[1];
    const std::size_t first = kEvent + gap.g;   // the first cycle after the gap
    for (std::size_t i = kEvent; i < first; ++i) {
      EXPECT_EQ(on[i].status, gap.reversed ? StepStatus::kNeedsReversing : StepStatus::kOffPath);
      EXPECT_EQ(off[i].status, on[i].status);
    }
    EXPECT_EQ(on[kEvent - 1].v, 8.0);
    EXPECT_EQ(on[first].status, StepStatus::kOk);
    EXPECT_NEAR(off[first].v, 6.0, 1e-9);   // the plan in force: the new speed limit
    // The old command less one limit's fall in a period is far above that: a command held up by
    // the run before the gap would be there, so the test can fail.
    EXPECT_GT((on[kEvent - 1].v - kLimit * kDt) - off[first].v, 1.0);
    for (std::size_t i = first; i < off.size(); ++i) {EXPECT_EQ(on[i].v, off[i].v) << "cycle " << i;}
  }
}

TEST(CmdLimit, FallPerCycleIsTheLimitTimesTheTimePassedNotTheControlPeriod)
{
  // Explicit times at a period of 0.02 s and of 0.10 s, control_period_s staying 0.05 s: every
  // fall during the ramp is 6.0 x the time since the cycle before. (A fall of the limit times 0.05
  // s, the control period, would be 0.30 in both.)
  for (const double period : {0.02, 0.10}) {
    SCOPED_TRACE(period);
    const auto on = dropAtPeriod(kLimit, period, 6.0);
    const auto off = dropAtPeriod(0.0, period, 6.0);
    EXPECT_NEAR(off[kEvent - 1].v - off[kEvent].v, 2.0, 0.05);   // the drop is there to limit
    int binding = 0;
    for (std::size_t i = kEvent; i < on.size() && on[i].v > 6.0 + 1e-9; ++i) {
      EXPECT_NEAR(on[i - 1].v - on[i].v, kLimit * period, 1e-9) << "cycle " << i;
      ++binding;
    }
    EXPECT_GE(binding, 3);
    EXPECT_NEAR(on.back().v, 6.0, 1e-9);
  }
}

TEST(CmdLimit, OneLongIntervalAllowsTheLongerFallInThatCycleOnly)
{
  // 0.05 s periods, but the call at cycle kEvent + 2 comes 0.5 s after the one before it, in the
  // middle of a fall of 5.0 m/s (to the speed limit 3.0): that cycle falls 6.0 x 0.5, the next
  // 6.0 x 0.05.
  Course c;
  std::vector<std::vector<Cycle>> runs;
  for (const double lim : {0.0, kLimit}) {
    FrenetPursuit core(params(true, lim, 8.0));
    core.setRaceLine(c.line);
    const auto pts = c.path(60, 540);
    ASSERT_EQ(core.setPath(pts), "");
    runs.push_back(driveClock(core, pts, 6.0, 80,
        [](int i) {return i == kEvent + 2 ? 0.5 : kDt;},
        [](int i, FrenetPursuit & k) {if (i == kEvent) {k.setSpeedLimit(3.0);}}));
  }
  const auto & off = runs[0];
  const auto & on = runs[1];
  EXPECT_GT(off[kEvent - 1].v - off[kEvent].v, 4.0);   // the whole drop at once without the limit
  const std::size_t k = kEvent + 2;
  EXPECT_NEAR(on[k - 1].v - on[k].v, kLimit * 0.5, 1e-9);
  EXPECT_NEAR(on[k].v - on[k + 1].v, kLimit * kDt, 1e-9);
  EXPECT_NEAR(on[kEvent - 1].v - on[kEvent].v, kLimit * kDt, 1e-9);
  EXPECT_NEAR(on[kEvent].v - on[kEvent + 1].v, kLimit * kDt, 1e-9);
}

TEST(CmdLimit, RiseBeyondTheLimitPerCycleIsNotHeldBack)
{
  // A rover that holds 8 m/s whatever is commanded (the same poses in both drives). The speed
  // limit goes to 3.0 at kEvent and back to 8.0 at kEvent + 20, when the limited command has
  // reached the 3.0 too (5.0 m/s at 0.3 per cycle: 17 cycles): the plan then in force starts
  // above it, and the command rises by more than 6.0 x the period in one cycle, with and
  // without the limit.
  std::vector<std::vector<Cycle>> runs;
  for (const double lim : {0.0, kLimit}) {
    Course c;
    FrenetPursuit core(params(true, lim, 8.0));
    core.setRaceLine(c.line);
    const auto pts = c.path(60, 540);
    ASSERT_EQ(core.setPath(pts), "");
    runs.push_back(driveClock(core, pts, 8.0, 70, [](int) {return kDt;},
        [](int i, FrenetPursuit & k) {
          if (i == kEvent) {k.setSpeedLimit(3.0);}
          if (i == kEvent + 20) {k.setSpeedLimit(8.0);}
        }, nullptr, 8.0));
  }
  const auto & off = runs[0];
  const auto & on = runs[1];
  std::size_t at = 0;
  double rise = 0.0;
  for (std::size_t i = kEvent + 1; i < off.size(); ++i) {
    if (off[i].v - off[i - 1].v > rise) {rise = off[i].v - off[i - 1].v; at = i;}
  }
  EXPECT_GT(rise, 2.0 * kLimit * kDt);   // such a rise exists in the unlimited drive
  EXPECT_EQ(at, static_cast<std::size_t>(kEvent) + 20);
  EXPECT_NEAR(on[at - 1].v, 3.0, 1e-9);   // the limited command was down at the new plan's start
  EXPECT_NEAR(off[at - 1].v, 3.0, 1e-9);
  EXPECT_GT(on[at].v - on[at - 1].v, 2.0 * kLimit * kDt);   // and it rises by the same
  // The two drives' plans start from histories that differ by the earlier ramp (1e-9 m/s here);
  // a rise held to the limit would be 0.4 m/s lower.
  for (std::size_t i = at; i < off.size(); ++i) {EXPECT_NEAR(on[i].v, off[i].v, 1e-6) << "cycle " << i;}
}
