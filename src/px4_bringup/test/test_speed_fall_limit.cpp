// Copyright 2026, Tao Wang. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause
//
// The limit on how fast the speed setpoint falls (speed_fall_limit.hpp). Plain C++, no ROS.

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "px4_bringup/speed_fall_limit.hpp"

using px4_bringup::LimitTimeBase;
using px4_bringup::SpeedFallLimit;

namespace
{
constexpr double kDt = 1.0 / 30.0;
constexpr double kDecel = 6.0;

// Runs the limit at the commanded value until it has settled there.
void settle(SpeedFallLimit & l, double v, double w)
{
  for (int i = 0; i < 10; ++i) {
    l.update(v, w, kDt);
  }
}
}  // namespace

TEST(SpeedFallLimit, OffPassesEverythingUnchanged)
{
  SpeedFallLimit l(0.0);
  const std::vector<double> v = {0.0, 8.0, 8.0, 0.0, -3.0, 5.0, 0.0};
  for (double x : v) {
    const auto r = l.update(x, 0.3 * x, kDt);
    EXPECT_EQ(r.speed, x);
    EXPECT_EQ(r.yaw_rate, 0.3 * x);
    EXPECT_FALSE(r.limited);
  }
}

TEST(SpeedFallLimit, RiseIsNeverLimited)
{
  SpeedFallLimit l(kDecel);
  for (double v = 0.0; v <= 10.0; v += 2.5) {
    const auto r = l.update(v, 0.1 * v, kDt);
    EXPECT_EQ(r.speed, v);
    EXPECT_FALSE(r.limited);
  }
}

TEST(SpeedFallLimit, RiseDoesNotUseUpTheAllowance)
{
  SpeedFallLimit l(kDecel);
  l.update(2.0, 0.0, kDt);
  l.update(8.0, 0.0, kDt);
  // a fall of the whole allowance (0.6) in the next call passes unlimited
  const auto r = l.update(8.0 - 0.6, 0.0, kDt);
  EXPECT_FALSE(r.limited);
  EXPECT_EQ(r.speed, 8.0 - 0.6);
}

TEST(SpeedFallLimit, StepToZeroBecomesARamp)
{
  SpeedFallLimit l(kDecel);
  settle(l, 8.0, 0.0);
  auto r = l.update(0.0, 0.0, kDt);
  EXPECT_TRUE(r.limited);
  EXPECT_GE(r.speed, 8.0 - 0.6 - 1e-9);
  double prev = r.speed;
  int calls = 1;
  while (r.speed > 0.0 && calls < 1000) {
    r = l.update(0.0, 0.0, kDt);
    EXPECT_LE(r.speed, prev);
    if (r.speed > 0.0) {
      EXPECT_NEAR(prev - r.speed, kDecel * kDt, 1e-9);
    }
    prev = r.speed;
    ++calls;
  }
  EXPECT_NEAR(calls * kDt, (8.0 - 0.6) / kDecel, 3 * kDt);
  EXPECT_FALSE(r.limited && r.speed != 0.0);
  EXPECT_NEAR(r.speed, 0.0, 1e-9);
}

TEST(SpeedFallLimit, StaircaseOfALimitedRampPassesUnchanged)
{
  // 0.3 m/s every 0.05 s is 6.0 m/s^2 on average; updates come at 1/30 s in between.
  SpeedFallLimit l(kDecel);
  settle(l, 8.0, 0.0);
  double t = 0.0;
  for (int i = 0; t < 1.5; ++i, t += kDt) {
    const double cmd = 8.0 - 0.3 * std::floor(t / 0.05 + 1e-9);
    const auto r = l.update(cmd, 0.0, kDt);
    EXPECT_FALSE(r.limited) << "t=" << t;
    EXPECT_EQ(r.speed, cmd);
  }
}

TEST(SpeedFallLimit, CommandedCurvatureIsKept)
{
  {
    SpeedFallLimit l(kDecel);
    settle(l, 8.0, 0.8);
    for (int i = 0; i < 100; ++i) {
      const auto r = l.update(0.0, 0.0, kDt);
      if (r.limited) {EXPECT_NEAR(r.yaw_rate, 0.1 * r.speed, 1e-9);}
    }
  }
  {
    SpeedFallLimit l(kDecel);
    settle(l, 8.0, 0.8);
    bool any = false;
    for (int i = 0; i < 100; ++i) {
      const auto r = l.update(3.0, 0.6, kDt);
      if (r.limited) {
        any = true;
        // the curvature before the fall (0.1), not the one of the command that fell
        EXPECT_NEAR(r.yaw_rate, 0.1 * r.speed, 1e-9);
      }
    }
    EXPECT_TRUE(any);
    // once the setpoint has reached 3 the command (3, 0.6) passes
    const auto r = l.update(3.0, 0.6, kDt);
    EXPECT_FALSE(r.limited);
    EXPECT_EQ(r.speed, 3.0);
    EXPECT_EQ(r.yaw_rate, 0.6);
  }
}

TEST(SpeedFallLimit, StopThroughTheSmootherKeepsTheCurvatureBeforeTheFall)
{
  // Nav2's velocity smoother ramps speed and yaw rate on their own: the curvature of the
  // falling commands decays to 0 before the limit engages.
  SpeedFallLimit l(kDecel);
  settle(l, 8.0, 0.4);
  double v = 8.0;
  double w = 0.4;
  double t_cmd = 0.0;
  double t_lim = 0.0;
  int limited = 0;
  for (int i = 0; i < 2000 && (v > 0.0 || w > 0.0 || limited == 0 || i < 5); ++i) {
    t_lim += 1.0 / 68.0;
    while (t_cmd + 0.022 <= t_lim && (v > 0.0 || w > 0.0)) {
      t_cmd += 0.022;
      v = std::max(0.0, v - 0.3);
      w = std::max(0.0, w - 0.16);
    }
    const auto r = l.update(v, w, 1.0 / 68.0);
    if (r.limited) {
      ++limited;
      EXPECT_NEAR(r.yaw_rate, 0.05 * r.speed, 1e-9);
    }
    if (v == 0.0 && w == 0.0 && r.speed == 0.0) {break;}
  }
  EXPECT_GT(limited, 10);
}

TEST(SpeedFallLimit, ABendEnteredAfterBrakingKeepsItsCurvature)
{
  // The command falls from (8, 0) to (3.4641, 0.866) (curvature 0.25 at the end) in steps of
  // 0.15 m/s every 0.05 s, holds for 0.5 s, then goes to zero. The braking is within the
  // limit, then the stop sees the bend.
  const double dt = 1.0 / 68.0;
  const double v_end = 3.4641016151377544;  // sqrt(12): a_lat = 3.0 at curvature 0.25
  const double w_end = 0.25 * v_end;
  SpeedFallLimit l(kDecel);
  double v = 8.0;
  double w = 0.0;
  const int steps = static_cast<int>(std::ceil((8.0 - v_end) / 0.15));
  const double dw = w_end / steps;
  for (int i = 0; i < 20; ++i) {
    EXPECT_FALSE(l.update(8.0, 0.0, dt).limited);
  }
  for (int k = 1; k <= steps; ++k) {
    v = std::max(v_end, 8.0 - 0.15 * k);
    w = dw * k;
    for (double tk = 0.0; tk < 0.05 - 1e-9; tk += dt) {
      EXPECT_FALSE(l.update(v, w, dt).limited) << "k=" << k;
    }
  }
  for (double tk = 0.0; tk < 0.5; tk += dt) {
    EXPECT_FALSE(l.update(v_end, w_end, dt).limited);
  }
  double prev = v_end;
  int limited = 0;
  for (int i = 0; i < 300; ++i) {
    const auto r = l.update(0.0, 0.0, dt);
    if (r.limited) {
      if (limited == 0) {
        EXPECT_NEAR(v_end - r.speed, std::sqrt(27.0) * px4_bringup::kFallAllowanceS, 1e-6);
      }
      ++limited;
      EXPECT_NEAR(r.yaw_rate, 0.25 * r.speed, 1e-6);
    }
    prev = r.speed;
    if (r.speed == 0.0) {break;}
  }
  EXPECT_GT(limited, 5);
  EXPECT_EQ(prev, 0.0);
}

TEST(SpeedFallLimit, ASlowlyFallingCommandInABendKeepsItsCurvature)
{
  // curvature 0.2, speed falling 1 m/s^2 (0.05 m/s every 0.05 s) for 1 s, then zero
  const double dt = 1.0 / 68.0;
  SpeedFallLimit l(kDecel);
  double t = 0.0;
  for (; t < 1.0; t += dt) {
    const double v = 5.0 - 0.05 * std::floor(t / 0.05 + 1e-9);
    EXPECT_FALSE(l.update(v, 0.2 * v, dt).limited) << "t=" << t;
  }
  int limited = 0;
  for (int i = 0; i < 300; ++i) {
    const auto r = l.update(0.0, 0.0, dt);
    if (r.limited) {
      ++limited;
      EXPECT_NEAR(r.yaw_rate, 0.2 * r.speed, 1e-6);
    }
    if (r.speed == 0.0) {break;}
  }
  EXPECT_GT(limited, 5);
}

TEST(SpeedFallLimit, FrictionCircleShrinksTheFallInABend)
{
  // curvature 0.25 at 3.4641 m/s: a_lat = 3.0, so sqrt(36 - 9) = 5.196 m/s^2 is allowed
  const double v0 = 3.4641016151377544;
  SpeedFallLimit l(kDecel);
  settle(l, v0, 0.25 * v0);
  // the first fall uses the allowance: its cap is 5.196 x 0.1 s
  auto r = l.update(0.0, 0.0, kDt);
  ASSERT_TRUE(r.limited);
  EXPECT_NEAR(v0 - r.speed, std::sqrt(27.0) * px4_bringup::kFallAllowanceS, 1e-9);
  // from then on the fall per call is the friction circle at the last setpoint x dt, and it
  // grows towards 6.0 x dt as the speed falls
  double last_fall = 0.0;
  for (int i = 0; i < 200 && r.speed > 0.5; ++i) {
    const double prev = r.speed;
    const double a_lat = 0.25 * prev * prev;
    r = l.update(0.0, 0.0, kDt);
    const double fall = prev - r.speed;
    EXPECT_NEAR(fall, std::sqrt(36.0 - a_lat * a_lat) * kDt, 1e-9);
    EXPECT_GE(fall, last_fall - 1e-12);
    EXPECT_LT(fall, kDecel * kDt);
    last_fall = fall;
  }
  EXPECT_GT(last_fall, 5.9 * kDt);
}

TEST(SpeedFallLimit, FrictionCircleFloorIsHalfOfMaxDecel)
{
  // a_lat = 0.5 x 4^2 = 8 > 6: the fall per call is max_decel / 2 x dt
  SpeedFallLimit l(kDecel);
  settle(l, 4.0, 2.0);
  auto r = l.update(0.0, 0.0, kDt);
  double prev = r.speed;
  r = l.update(0.0, 0.0, kDt);
  ASSERT_TRUE(r.limited);
  EXPECT_NEAR(prev - r.speed, 0.5 * kDecel * kDt, 1e-9);
}

TEST(SpeedFallLimit, NegativeMaxDecelIsOff)
{
  SpeedFallLimit l(-2.0);
  EXPECT_FALSE(l.enabled());
  const auto r = l.update(0.0, 0.0, kDt);
  EXPECT_FALSE(r.limited);
}

TEST(LimitTimeBase, AdvancingClockGivesItsStep)
{
  LimitTimeBase t;
  EXPECT_EQ(t.step(0.05, 1000000000), 0.0);  // first value: origin
  EXPECT_NEAR(t.step(0.05, 1020000000), 0.02, 1e-12);
  EXPECT_NEAR(t.step(0.05, 1050000000), 0.03, 1e-12);
  EXPECT_FALSE(t.fallback());
}

TEST(LimitTimeBase, NoClockEverGivesZeroForHalfASecondThenNodeTime)
{
  LimitTimeBase t;
  double sum = 0.0;
  int zeros = 0;
  for (int i = 0; i < 40; ++i) {
    const double s = t.step(0.05, -1);
    if (s == 0.0) {++zeros; EXPECT_FALSE(t.fallback());} else {
      EXPECT_DOUBLE_EQ(s, 0.05);
      EXPECT_TRUE(t.fallback());
    }
    sum += s;
  }
  EXPECT_EQ(zeros, 10);  // 0.5 s of node time
  EXPECT_NEAR(sum, 30 * 0.05, 1e-12);
}

TEST(LimitTimeBase, ClockStopsThenResumes)
{
  LimitTimeBase t;
  int64_t c = 1000000000;
  t.step(0.05, c);
  c += 50000000;
  EXPECT_NEAR(t.step(0.05, c), 0.05, 1e-12);
  double sum = 0.0;
  for (int i = 0; i < 20; ++i) {
    sum += t.step(0.05, c);
                                                       }  // stands for 1 s
  EXPECT_TRUE(t.fallback());
  EXPECT_NEAR(sum, 0.5, 1e-9);
  c += 10000000;  // resumes
  EXPECT_NEAR(t.step(0.05, c), 0.01, 1e-12);
  EXPECT_FALSE(t.fallback());
  EXPECT_EQ(t.step(0.05, c), 0.0);
}

TEST(LimitTimeBase, ClockBackwardsGivesZeroOnceAndIsTheNewOrigin)
{
  LimitTimeBase t;
  t.step(0.05, 5000000000);
  t.step(0.05, 5100000000);
  EXPECT_EQ(t.step(0.05, 1000000000), 0.0);
  EXPECT_NEAR(t.step(0.05, 1030000000), 0.03, 1e-12);
}

TEST(SpeedFallLimit, ReachesZeroWithAClockThatNeverArrives)
{
  SpeedFallLimit l(kDecel);
  LimitTimeBase tb;
  const double dt_node = 1.0 / 20.0;
  // settle at 8 with the node's time (the clock is fine before it stops)
  int64_t c = 0;
  for (int i = 0; i < 10; ++i) {
    c += 50000000;
    l.update(8.0, 0.0, tb.step(dt_node, c));
  }
  // the clock stops: never again an advance
  double t = 0.0;
  double speed = 8.0;
  while (speed > 0.0 && t < 10.0) {
    t += dt_node;
    speed = l.update(0.0, 0.0, tb.step(dt_node, c)).speed;
  }
  EXPECT_EQ(speed, 0.0);
  EXPECT_LE(t, 0.5 + 8.0 / 6.0 + 0.2);
}

TEST(SpeedFallLimit, ReachesZeroWithNoClockAtAll)
{
  SpeedFallLimit l(kDecel);
  LimitTimeBase tb;
  const double dt_node = 1.0 / 20.0;
  for (int i = 0; i < 10; ++i) {
    l.update(8.0, 0.0, tb.step(dt_node, -1));
                                                                         }
  double t = 0.0;
  double speed = 8.0;
  while (speed > 0.0 && t < 10.0) {
    t += dt_node;
    speed = l.update(0.0, 0.0, tb.step(dt_node, -1)).speed;
  }
  EXPECT_EQ(speed, 0.0);
  EXPECT_LE(t, 0.5 + 8.0 / 6.0 + 0.2);
}

TEST(SpeedFallLimit, ChangeOfSignRampsToZeroFirst)
{
  SpeedFallLimit l(kDecel);
  settle(l, 2.0, 0.0);
  bool limited = false;
  double last = 2.0;
  for (int i = 0; i < 100; ++i) {
    const auto r = l.update(-1.0, 0.0, kDt);
    limited = limited || r.limited;
    if (r.speed <= 0.0 && last > 0.0) {
      // the last positive output before the first one <= 0 is within one step of zero
      EXPECT_LE(last, kDecel * kDt + 1e-9);
    }
    if (r.speed == -1.0) {break;}
    EXPECT_GE(r.speed, 0.0);
    EXPECT_LE(r.speed, last);
    last = r.speed;
  }
  EXPECT_TRUE(limited);
  const auto r = l.update(-1.0, 0.0, kDt);
  EXPECT_EQ(r.speed, -1.0);
  EXPECT_FALSE(r.limited);
}

TEST(SpeedFallLimit, ReverseMirrorsForward)
{
  SpeedFallLimit f(kDecel);
  SpeedFallLimit b(kDecel);
  settle(f, 8.0, 0.8);
  settle(b, -8.0, -0.8);
  for (int i = 0; i < 60; ++i) {
    const auto rf = f.update(0.0, 0.0, kDt);
    const auto rb = b.update(0.0, 0.0, kDt);
    EXPECT_NEAR(rb.speed, -rf.speed, 1e-9);
    EXPECT_NEAR(rb.yaw_rate, -rf.yaw_rate, 1e-9);
    EXPECT_EQ(rb.limited, rf.limited);
  }
}

TEST(SpeedFallLimit, ZeroTimeStepDoesNotRefillTheAllowance)
{
  SpeedFallLimit l(kDecel);
  settle(l, 8.0, 0.0);
  const auto r1 = l.update(0.0, 0.0, 0.0);  // allowance was full: 0.6
  EXPECT_NEAR(r1.speed, 7.4, 1e-9);
  const auto r2 = l.update(0.0, 0.0, 0.0);
  EXPECT_TRUE(r2.limited);
  EXPECT_NEAR(r2.speed, 7.4, 1e-9);
  const auto r3 = l.update(0.0, 0.0, 0.0);
  EXPECT_NEAR(r3.speed, 7.4, 1e-9);
}

TEST(SpeedFallLimit, RiseAfterALimitedStretchPasses)
{
  SpeedFallLimit l(kDecel);
  settle(l, 8.0, 0.0);
  for (int i = 0; i < 100; ++i) {
    l.update(0.0, 0.0, kDt);
                                                         }
  const auto r = l.update(5.0, 0.0, kDt);
  EXPECT_FALSE(r.limited);
  EXPECT_EQ(r.speed, 5.0);
}

TEST(SpeedFallLimit, NotFiniteCommandIsAStopByTheRamp)
{
  SpeedFallLimit l(kDecel);
  settle(l, 5.0, 0.5);
  const double nan = std::nan("");
  auto r = l.update(nan, 0.5, kDt);
  EXPECT_TRUE(r.limited);
  EXPECT_LE(r.speed, 5.0);
  double prev = r.speed;
  for (int i = 0; i < 200 && prev > 0.0; ++i) {
    r = l.update(nan, nan, kDt);
    EXPECT_TRUE(std::isfinite(r.speed) && std::isfinite(r.yaw_rate));
    EXPECT_LE(r.speed, prev);
    prev = r.speed;
  }
  EXPECT_EQ(r.speed, 0.0);
  SpeedFallLimit s(kDecel);
  const auto z = s.update(nan, nan, nan);
  EXPECT_EQ(z.speed, 0.0);
  EXPECT_EQ(z.yaw_rate, 0.0);
}

TEST(SpeedFallLimit, CurvatureOfARiseIsHeldForAStopRightAfter)
{
  SpeedFallLimit l(kDecel);
  l.update(2.0, 1.0, kDt);
  l.update(1.4, 0.7, kDt);
  l.update(5.0, 0.0, kDt);   // a rise on a straight
  for (int i = 0; i < 5; ++i) {
    const auto r = l.update(0.0, 0.0, kDt);
    EXPECT_TRUE(r.limited);
    EXPECT_EQ(r.yaw_rate, 0.0);
  }
}

TEST(LimitTimeBase, ClockValueDuringFallbackKeepsTheNodeStep)
{
  LimitTimeBase t;
  for (int i = 0; i < 20; ++i) {
    t.step(0.05, -1);
  }
  ASSERT_TRUE(t.fallback());
  EXPECT_EQ(t.step(0.05, 1000000000), 0.05);
  for (int i = 0; i < 5; ++i) {
    EXPECT_EQ(t.step(0.05, 1000000000), 0.05);
  }
}
