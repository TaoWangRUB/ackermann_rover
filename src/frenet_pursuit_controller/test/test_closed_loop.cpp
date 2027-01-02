// Closed loop in an ideal model: kinematic bicycle at the rear axle, speed and
// steering each with a 0.10 s delay and a 0.15 s first-order lag (assumed;
// phase B measures the real ones), pose noise of 2 mm and 0.003 rad, speed and
// yaw-rate noise, and a 3 cm sideways step of the vehicle in mid-straight
// (to the controller the same input as a 3 cm localisation correction).
//
// Targets: |sideways error| 95 % <= 2 cm on straights, <= 4 cm in turns,
// max <= 6 cm; curvature never beyond the limit; stop within 3 cm of the
// path end; never backwards; commanded speed never between 0 and v_min.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "closed_loop.hpp"

using namespace closed_loop;  // NOLINT

namespace
{

Scenario lap()
{
  Scenario s;
  s.name = "lap";
  // Forward loop lane once around (F0 again at the end), 26.4 m.
  s.route = hall::route({"loop/F0", "loop/F1", "loop/F2", "loop/F3", "loop/F4", "loop/F0"});
  // Step in the middle of the straight F3 (2.6 + 1.8 + 8.11 + 0.9).
  s.step_at_s = 13.41;
  return s;
}

Scenario junctionsA()
{
  Scenario s;
  s.name = "junctions A (left 1.10, right 0.70)";
  s.route = hall::route({"loop/F0", "J1/through_left", "cross/F0", "J2/side_right", "loop/B2",
      "loop/B1"});
  return s;
}

Scenario junctionsB()
{
  Scenario s;
  s.name = "junctions B (right 0.70, left 1.10)";
  s.route = hall::route({"loop/B2", "J1/through_right", "cross/F0", "J2/side_left", "loop/F4",
      "loop/F0"});
  return s;
}

Scenario straightOffset(double heading_deg)
{
  Scenario s;
  s.name = "straight 0.10 m " + std::to_string(static_cast<int>(heading_deg)) + " deg";
  s.route = {hall::straight(0.0, 0.0, 0.0, 10.0)};
  s.start_lateral = 0.10;
  s.start_heading = heading_deg * M_PI / 180.0;
  s.step_at_s = 6.0;   // after the capture, mid-straight
  return s;
}

SimConfig defaults(unsigned seed = 1)
{
  SimConfig c;
  c.seed = seed;
  return c;
}

void expectTargets(const Scenario & sc, const Result & r)
{
  SCOPED_TRACE(sc.name);
  EXPECT_TRUE(r.finished);
  EXPECT_LE(r.straight.p95, 0.02);
  if (r.turn.n > 0) {
    EXPECT_LE(r.turn.p95, 0.04);
  }
  EXPECT_LE(r.all.max, 0.06);
  EXPECT_EQ(r.cmd_over_curvature, 0);
  EXPECT_EQ(r.cmd_negative, 0);
  EXPECT_EQ(r.cmd_between_zero_and_min, 0);
  EXPECT_LE(std::fabs(r.stop_along), 0.03);
  EXPECT_LE(std::fabs(r.stop_lateral), 0.03);
  if (sc.step_at_s > 0.0) {
    // The 3 cm localisation step is driven out: back within 1 cm within 0.6 m.
    EXPECT_GT(r.step_settle, 0.0);
    EXPECT_LE(r.step_settle, 0.6);
  }
}

std::vector<Scenario> allScenarios()
{
  return {straightOffset(10.0), straightOffset(-10.0), lap(), junctionsA(), junctionsB()};
}

}  // namespace

TEST(ClosedLoop, TargetsInTheIdealModel)
{
  for (const auto & sc : allScenarios()) {
    for (unsigned seed : {1u, 2u, 3u}) {
      const Result r = run(sc, defaults(seed));
      print(sc.name + " seed " + std::to_string(seed), r);
      if (sc.start_lateral != 0.0) {
        std::printf("    capture: |e| < 2 cm after %.2f m, overshoot %.1f cm\n",
          r.capture_distance, 100 * r.overshoot);
      }
      if (sc.step_at_s >= 0.0) {
        std::printf("    3 cm step: peak %.1f cm, back within 1 cm after %.2f m\n",
          100 * r.step_peak, r.step_settle);
      }
      expectTargets(sc, r);
    }
  }
}

TEST(ClosedLoop, TimePerCycle)
{
  std::vector<double> plan, track;
  for (const auto & sc : allScenarios()) {
    const Result r = run(sc, defaults());
    plan.insert(plan.end(), r.plan_us.begin(), r.plan_us.end());
    track.insert(track.end(), r.track_us.begin(), r.track_us.end());
  }
  const Stats p = summarise(plan);
  const Stats t = summarise(track);
  std::printf("[time] planning cycles: %d, mean %.1f us, p95 %.1f us, max %.1f us\n",
    p.n, p.mean, p.p95, p.max);
  std::printf("[time] tracking cycles: %d, mean %.1f us, p95 %.1f us, max %.1f us\n",
    t.n, t.mean, t.p95, t.max);
  EXPECT_GT(p.n, 0);
  EXPECT_GT(t.n, 0);
}

// Item 4 of the brief: the same closed-loop model with one thing changed.
TEST(ClosedLoop, Comparisons)
{
  struct Variant
  {
    std::string label;
    double rate_hz;
    int every;
    bool always_measured;
    double latency;
  };
  const std::vector<Variant> variants = {
    {"default: 10 Hz, every 5, latency 0.25", 10.0, 5, false, 0.25},
    {"re-plan every cycle", 10.0, 1, false, 0.25},
    {"every cycle, from measured", 10.0, 1, true, 0.25},
    {"every 5, from measured", 10.0, 5, true, 0.25},
    {"latency comp. off (0)", 10.0, 5, false, 0.0},
    {"latency half (0.125)", 10.0, 5, false, 0.125},
    {"latency double (0.5)", 10.0, 5, false, 0.5},
    {"steering 0.125, speed 0.25", 10.0, 5, false, -0.125},
    {"20 Hz, every 5 (0.25 s)", 20.0, 5, false, 0.25},
    {"20 Hz, every 10 (0.5 s)", 20.0, 10, false, 0.25},
  };
  for (const auto & sc : allScenarios()) {
    std::printf("--- %s\n", sc.name.c_str());
    for (const auto & v : variants) {
      SimConfig c = defaults();
      c.control_rate_hz = v.rate_hz;
      c.controller.replan_every_n_cycles = v.every;
      // Negative: steering latency |v.latency| with the speed (stop) latency left at 0.25.
      c.controller.pursuit.latency_s = std::fabs(v.latency);
      if (v.latency < 0.0) {
        c.controller.pursuit.speed_latency_s = 0.25;
      }
      if (v.always_measured) {
        c.controller.start_from_held_max_lateral_error_m = -1.0;
        c.controller.start_from_held_max_heading_error_rad = -1.0;
      }
      const Result r = run(sc, c);
      print(v.label, r);
      EXPECT_EQ(r.cmd_negative, 0);
      EXPECT_EQ(r.cmd_between_zero_and_min, 0);
    }
  }
}

// The drive's real delay and lag are measured in phase B; how the defaults
// fare if they differ (speed latency set to the plant's delay + lag, so the
// stop is right; the steering latency is the variable).
TEST(ClosedLoop, PlantMismatch)
{
  const std::vector<std::pair<double, double>> plants = {
    {0.05, 0.10}, {0.05, 0.15}, {0.10, 0.15}, {0.20, 0.15}, {0.10, 0.30}, {0.20, 0.30}};
  for (const auto & [delay, lag] : plants) {
    for (const double lat : {0.10, 0.25}) {
      for (const auto & sc : {junctionsA(), junctionsB()}) {
        SimConfig c = defaults();
        c.vehicle.speed_delay_s = c.vehicle.steer_delay_s = delay;
        c.vehicle.speed_lag_s = c.vehicle.steer_lag_s = lag;
        c.controller.pursuit.latency_s = lat;
        c.controller.pursuit.speed_latency_s = delay + lag;
        char label[96];
        std::snprintf(label, sizeof(label), "plant %.2f+%.2f, latency_s %.2f, %s", delay, lag, lat,
          sc.name.substr(0, 11).c_str());
        const Result r = run(sc, c);
        print(label, r);
        EXPECT_EQ(r.cmd_negative, 0);
        EXPECT_EQ(r.cmd_between_zero_and_min, 0);
      }
    }
  }
}

// Not a target check: what happens when the drive maps a yaw-rate command to a fixed
// steering angle per rad/s whatever the speed (PX4 RoverManual as px4_bringup drives it,
// 0.4 rad per 1 rad/s per the comment in nav2_params.yaml), instead of realising the
// commanded curvature. Informs phase B.
TEST(ClosedLoop, YawRateToFixedSteeringDrive)
{
  for (const double v_max : {0.5, 0.3}) {
    for (const auto & sc : allScenarios()) {
      SimConfig c = defaults();
      c.vehicle.steer_per_yaw_rate = 0.4;
      c.controller.planner.speed.v_max = v_max;
      char label[128];
      std::snprintf(label, sizeof(label), "fixed steering/yaw rate, %.1f m/s, %s", v_max,
        sc.name.substr(0, 23).c_str());
      const Result r = run(sc, c);
      print(label, r);
      EXPECT_EQ(r.cmd_negative, 0);
      EXPECT_EQ(r.cmd_between_zero_and_min, 0);
      EXPECT_EQ(r.cmd_over_curvature, 0);
    }
  }
}

// The same drive with the controller's steering output (angular command = steering for the
// curvature / steering per unit): the targets hold again, also with the plant's gain 8 % off the
// controller's value either way (the simulator's left and right turns differ by about that).
TEST(ClosedLoop, SteeringOutputForAFixedSteeringDrive)
{
  for (const double plant_gain : {0.345, 0.32, 0.37}) {
    for (const auto & sc : allScenarios()) {
      SimConfig c = defaults();
      c.vehicle.steer_per_yaw_rate = plant_gain;
      c.controller.angular_output = AngularOutput::kSteering;
      c.controller.steering_per_angular_command = 0.345;
      c.controller.wheel_base_m = 0.174;
      char label[128];
      std::snprintf(label, sizeof(label), "steering output 0.345, plant %.3f, %s", plant_gain,
        sc.name.substr(0, 23).c_str());
      const Result r = run(sc, c);
      print(label, r);
      expectTargets(sc, r);
    }
  }
}

TEST(ClosedLoop, StopsBeforeAnObstacleOnTheLane)
{
  Scenario sc;
  sc.name = "obstacle";
  sc.route = {hall::straight(0.0, 0.0, 0.0, 8.0)};
  // A box across the lane from x = 4.0 to 4.3; the vehicle is a 0.22 m circle
  // around the rear axle (like the costmap's robot_radius).
  sc.collides = [](double x, double y, double) {
      const double cx = std::clamp(x, 4.0, 4.3);
      const double cy = std::clamp(y, -0.3, 0.3);
      return std::hypot(x - cx, y - cy) < 0.22;
    };
  sc.t_max = 40.0;
  Pose2 final_pose;
  const Result r = run(sc, defaults(), &final_pose);
  std::printf("[obstacle] stopped at x %.3f m (contact at x %.3f m), clearance proxy %s\n",
    final_pose.x, 4.0 - 0.22, r.min_obstacle_clearance > 0.0 ? "never touched" : "TOUCHED");
  EXPECT_GT(r.min_obstacle_clearance, 0.0);
  EXPECT_LT(final_pose.x, 4.0 - 0.22);
  EXPECT_GT(final_pose.x, 4.0 - 0.22 - 0.3);  // stops near it, not far away
  EXPECT_EQ(r.cmd_negative, 0);
  EXPECT_EQ(r.cmd_between_zero_and_min, 0);
}

TEST(ClosedLoop, ReversingIsRefused)
{
  FrenetPursuit ctrl;
  // A path that turns back on itself.
  std::vector<Point2> pts;
  for (int i = 0; i <= 40; ++i) {
    pts.push_back({0.05 * i, 0.0});
  }
  for (int i = 39; i >= 0; --i) {
    pts.push_back({0.05 * i, 0.0});
  }
  EXPECT_NE(ctrl.setPath(pts), "");
  EXPECT_FALSE(ctrl.hasPath());
  // A forward path, the rover facing the other way.
  pts.resize(41);
  ASSERT_EQ(ctrl.setPath(pts), "");
  const StepResult r = ctrl.step({0.5, 0.0, M_PI}, 0.0, 0.0, CollisionFn{});
  EXPECT_EQ(r.status, StepStatus::kNeedsReversing);
  EXPECT_DOUBLE_EQ(r.v, 0.0);
}

// A lane goal inside a curve: the lane trees cut the route path where the goal projects onto it
// (ackermann_nav2_bringup EndPathAtGoal), so the path ends on a chord between two route nodes,
// with the chord's heading. The reference line then bends from the arc at the last node onto
// the chord within the last few centimetres (curvature up to about 4 1/m there at radius 0.70 m),
// but the commands stay within the curvature limit and the rover stops at the cut. The goal
// checker compares the rover's heading with the chord's: up to about 12 deg apart (inside the
// lane goal checker's 0.35 rad). Bounds: the stop spread of this controller (about 3 cm short
// also where a straight is cut), not tuned to the cut.
TEST(ClosedLoop, StopsWhereAPathCutInsideACurveEnds)
{
  const auto conn = hall::route({"J2/side_right"});   // right turn, radius 0.70 m
  const auto & c0 = conn.front().segments.front();
  Scenario sc;
  sc.route.push_back(hall::straight(c0.x - 2.0 * std::cos(c0.yaw), c0.y - 2.0 * std::sin(c0.yaw),
    c0.yaw, 2.0));
  sc.route.insert(sc.route.end(), conn.begin(), conn.end());
  const auto end = hall::pieceAt(conn.back(), conn.back().length());
  sc.route.push_back(hall::straight(end.x, end.y, end.theta, 2.0));
  const auto full = hall::routePath(sc.route);

  // Cut 1 cm after a node, mid-chord, near the next node and late in the arc.
  for (const double s_cut : {2.23, 2.33, 2.45, 2.55, 2.75, 3.05}) {
    sc.path.clear();
    double s = 0.0;
    sc.path.push_back(full.front());
    for (std::size_t i = 1; i < full.size(); ++i) {
      const double l = std::hypot(full[i].x - full[i - 1].x, full[i].y - full[i - 1].y);
      if (s + l >= s_cut) {
        const double t = (s_cut - s) / l;
        sc.path.push_back({full[i - 1].x + t * (full[i].x - full[i - 1].x),
            full[i - 1].y + t * (full[i].y - full[i - 1].y)});
        break;
      }
      s += l;
      sc.path.push_back(full[i]);
    }
    Pose2 p;
    const Result r = run(sc, defaults(), &p);
    const Point2 a = sc.path[sc.path.size() - 2];
    const Point2 b = sc.path.back();
    const double th = std::atan2(b.y - a.y, b.x - a.x);
    const double along = std::cos(th) * (p.x - b.x) + std::sin(th) * (p.y - b.y);
    const double across = -std::sin(th) * (p.x - b.x) + std::cos(th) * (p.y - b.y);
    const double dyaw = normalizeAngle(p.yaw - th);
    std::printf("[cut] at s %.2f m: stop %+.1f cm along, %+.1f cm across the chord, heading %+.1f "
      "deg from it, |k| commanded max %.2f\n", s_cut, 100 * along, 100 * across,
      dyaw * 180.0 / M_PI, r.max_cmd_curvature);
    SCOPED_TRACE(s_cut);
    EXPECT_TRUE(r.finished);
    EXPECT_LE(std::fabs(along), 0.035);
    EXPECT_LE(std::fabs(across), 0.02);
    EXPECT_LT(std::fabs(dyaw), 0.35);
    EXPECT_EQ(r.cmd_over_curvature, 0);
    EXPECT_EQ(r.cmd_negative, 0);
  }
}

namespace
{

// plan1 (2026-12-12): a drive like PX4's Rover Speed Rate on the simulator's motor drive: it closes
// the yaw rate at its own speed (VehicleModelParams::yaw_rate_closed), the speed follows after
// 0.05 s with a lag of 0.16 s (speed loop t90 0.37 s measured), the steering 0.05 s + 0.03 s, and
// after a zero speed command the motor brakes alone (0.485 s): PX4 without RA_STOP_BRAKE (the
// simulator before add-sim-speed-rate-drive D14, a firmware without the option; the simulator's
// drive with it is simPlant() in sim_speed_params.hpp). The 2 m/s profile of the simulator.
// Not modelled: PX4's feed-forward with the throttle's speed (over-steer while braking).
SimConfig speedRateDrive()
{
  SimConfig c = defaults();
  c.vehicle.yaw_rate_closed = true;
  c.vehicle.max_steer_rad = 0.5236;
  c.vehicle.speed_delay_s = 0.05;
  c.vehicle.speed_lag_s = 0.16;
  c.vehicle.speed_lag_at_zero_s = 0.485;
  c.vehicle.steer_delay_s = 0.05;
  c.vehicle.steer_lag_s = 0.03;
  auto & sp = c.controller.planner.speed;
  sp.v_max = 2.0;
  sp.v_min = 0.30;
  sp.accel_max = 3.0;
  sp.decel_max = 3.0;
  sp.lateral_accel_max = 1.0;
  sp.stop_approach_m = 0.5;
  c.controller.planner.lateral_length_speed_mps = 0.30;
  c.controller.pursuit.lookahead_time_s = 0.8;
  c.controller.pursuit.lookahead_max_m = 0.6;
  c.controller.pursuit.latency_s = 0.10;
  c.controller.pursuit.speed_latency_s = 0.10;
  c.controller.pursuit.speed_hold_periods = 1.0;
  return c;
}

}  // namespace

TEST(ClosedLoop, SpeedRateDriveStopRunOn)
{
  // H4: after the zero command the motor brakes alone (0.485 s, PX4 without RA_STOP_BRAKE): from the
  // approach speed 0.30 m/s the drive runs on about 0.15 m; stop_run_on_s commands the zero that
  // much earlier (0.45 there; 0.21 with RA_STOP_BRAKE, the simulator's file).
  Scenario sc;
  sc.name = "stop on a straight";
  sc.route = {hall::straight(0.0, 0.0, 0.0, 6.0)};
  sc.t_max = 40.0;
  SimConfig c0 = speedRateDrive();
  SimConfig c1 = speedRateDrive();
  c1.controller.pursuit.stop_run_on_s = 0.45;
  sc.on_result = [](double t, const StepResult & r) {
      static double last_v = 1.0;
      if (r.v <= 0.0 && last_v > 0.0) {
        std::printf("[speed rate drive stop] zero at t %.2f s %.3f s_speed %.3f remaining %.3f\n",
          t, r.s, r.s_speed, r.remaining);
      }
      last_v = r.v;
    };
  const Result r0 = run(sc, c0);
  const Result r1 = run(sc, c1);
  std::printf("[speed rate drive stop] along: run-on 0 %+.3f m, run-on 0.45 s %+.3f m\n",
    r0.stop_along, r1.stop_along);
  EXPECT_GT(r0.stop_along, 0.08);
  EXPECT_LE(std::fabs(r1.stop_along), 0.04);
}

TEST(ClosedLoop, SpeedRateDriveBrakesGentlyForCurvesAndHardForObstacles)
{
  // plan1: the simulator brakes for curves and path ends at 1.5 m/s^2 (PX4's Rover Speed Rate
  // steers badly while braking) and for obstacles at 3.0 (max_obstacle_decel_mps2): a box that the
  // controller sees only within collision_check_length_m (2.2 m) ahead is stopped for from 2 m/s.
  SpeedProfileParams sp;
  sp.decel_max = 1.5;
  EXPECT_DOUBLE_EQ(sp.forObstacle().decel_max, 1.5);
  sp.obstacle_decel_max = 3.0;
  EXPECT_DOUBLE_EQ(sp.forObstacle().decel_max, 3.0);
  EXPECT_DOUBLE_EQ(sp.forObstacle().accel_max, sp.accel_max);

  Scenario sc;
  sc.name = "box ahead at 2 m/s";
  sc.route = {hall::straight(0.0, 0.0, 0.0, 14.0)};
  sc.t_max = 40.0;
  const auto box = [](double x, double y, double) {
      const double cx = std::clamp(x, 9.0, 9.3);
      const double cy = std::clamp(y, -0.3, 0.3);
      return std::hypot(x - cx, y - cy) < 0.22;
    };
  sc.collides = box;
  for (const double obstacle_decel : {0.0, 3.0}) {
    SimConfig c = speedRateDrive();
    c.controller.planner.speed.decel_max = 1.5;
    c.controller.planner.speed.obstacle_decel_max = obstacle_decel;
    c.controller.planner.collision_check_length_m = 2.2;
    c.controller.planner.obstacle_stop_margin_m = 0.15;
    Pose2 final_pose;
    const Result r = run(sc, c, &final_pose);
    std::printf("[speed rate drive box] decel 1.5, obstacle decel %.1f: top speed %.2f m/s, stopped "
      "at x %.3f (contact at %.3f), %s\n", obstacle_decel, r.top_speed_straight, final_pose.x,
      9.0 - 0.22, r.min_obstacle_clearance > 0.0 ? "never touched" : "TOUCHED");
    if (obstacle_decel > 0.0) {
      EXPECT_GT(r.top_speed_straight, 1.9);
      EXPECT_GT(r.min_obstacle_clearance, 0.0);
      EXPECT_LT(final_pose.x, 9.0 - 0.22);
    }
  }
}

// A standing rover that gets its path again (stop_run_on_s, the rule "not being driven yet" in
// frenet_pursuit.hpp). Nav2's controller server resets its controllers after every goal, a failed
// one included, and the lane tree then sends the path again.
namespace
{

// A straight with the rover standing on it, and an obstacle the footprint meets from contact_x on
// (base_link's station; infinity: none), over the whole width or only up to contact_y to the left.
// borrow: lane borrowing with the hall's lanes, without oncoming traffic.
struct Standing
{
  explicit Standing(double run_on, bool borrow = false)
  : ctrl(params(run_on, borrow)) {}

  static FrenetPursuitParams params(double run_on, bool borrow)
  {
    FrenetPursuitParams p = defaults().controller;
    p.control_period_s = 0.05;
    p.pursuit.stop_run_on_s = run_on;
    p.borrow.enabled = borrow;
    p.borrow.lane_width_m = 0.40;
    p.borrow.line_width_m = 0.02;
    p.borrow.oncoming_speed_mps = 0.0;
    return p;
  }

  void path(double length) {
    EXPECT_EQ(ctrl.setPath(hall::routePath({hall::straight(0.0, 0.0, 0.0, length)})), "");
  }

  StepResult step(const Pose2 & pose, double v, const ViewFn & in_view = {})
  {
    t += 0.05;
    return ctrl.step(pose, v, 0.0,
        [this](double px, double py, double) {return px >= contact_x && py < contact_y;}, t, {},
        in_view);
  }

  double command(double x, double v) {return step({x, 0.0, 0.0}, v).v;}

  FrenetPursuit ctrl;
  double contact_x{std::numeric_limits<double>::infinity()};
  double contact_y{std::numeric_limits<double>::infinity()};
  double t{0.0};
};

}  // namespace

TEST(StandingRover, StaysBeforeAnObstacleAfterAReset)
{
  Standing s(0.45);
  s.path(6.0);
  // The check finds the contact at 2.15 m (every 0.05 m from the rover), the stop is 0.10 m before
  // it: 0.05 m ahead, less than the 0.135 m the rover would run on from v_min.
  s.contact_x = 2.13;
  for (int i = 0; i < 12; ++i) {   // over several re-plans
    EXPECT_DOUBLE_EQ(s.command(2.0, 0.0), 0.0);
  }
  s.ctrl.reset();
  s.path(6.0);
  EXPECT_DOUBLE_EQ(s.command(2.0, 0.0), 0.0);
  // Another path without a reset (a new goal while the rover stands): the same.
  s.path(5.0);
  EXPECT_DOUBLE_EQ(s.command(2.0, 0.0), 0.0);
  // The obstacle moves on by more than obstacle_restart_distance_m: the rover drives again.
  s.contact_x = 2.33;
  double v = 0.0;
  for (int i = 0; i < 6; ++i) {
    v = std::max(v, s.command(2.0, 0.0));
  }
  EXPECT_GT(v, 0.0);
}

TEST(StandingRover, WithoutARunOnStartsAsBefore)
{
  // stop_run_on_s 0, the default and the rover's: 0.05 m to the stop is driven, also after a reset.
  Standing s(0.0);
  s.path(6.0);
  s.contact_x = 2.13;
  EXPECT_DOUBLE_EQ(s.command(2.0, 0.0), 0.30);
  s.ctrl.reset();
  s.path(6.0);
  EXPECT_DOUBLE_EQ(s.command(2.0, 0.0), 0.30);
}

TEST(StandingRover, APathChangedWhileDrivingKeepsTheMeasuredSpeed)
{
  // Just started (0.02 m/s measured, v_min commanded) and given another path: still driven.
  Standing s(0.45);
  s.path(6.0);
  s.contact_x = 2.43;
  EXPECT_DOUBLE_EQ(s.command(2.0, 0.0), 0.30);
  s.contact_x = 2.13;
  s.path(5.0);
  EXPECT_DOUBLE_EQ(s.command(2.0, 0.02), 0.30);
}

TEST(StandingRover, DrivesTheLastCentimetresToAGoalAfterAReset)
{
  // 0.12 m short of the goal, a little more than the lane goal checker's 0.10 m: no obstacle, so
  // the rover starts; otherwise it would stand there and the goal could never be reached.
  const double goal = 3.0;
  Standing s(0.45);
  VehicleModel veh(speedRateDrive().vehicle);
  veh.reset({goal - 0.12, 0.0, 0.0});
  s.path(goal);
  EXPECT_DOUBLE_EQ(s.command(goal - 0.12, 0.0), 0.30);
  s.ctrl.reset();
  s.path(goal);
  for (int i = 0; i < 100; ++i) {
    veh.command(0.05 * i, s.command(veh.pose().x, veh.speed()), 0.0);
    veh.advanceTo(0.05 * (i + 1));
  }
  std::printf("[standing] goal 0.12 m ahead after a reset: stood %+.3f m along\n",
    veh.pose().x - goal);
  EXPECT_LT(std::fabs(veh.pose().x - goal), 0.10);
}

TEST(StandingRover, DrivesTheLastCentimetresToAWaitPointAfterAReset)
{
  // Both lanes blocked: the stop is the wait point (D18), here 0.08 m ahead, nearer than the run-on
  // from v_min (0.135 m). It keeps its rule: driven to.
  Standing s(0.45, true);
  s.contact_x = 2.08 + LaneBorrowParams{}.wait_gap_m;
  for (int i = 0; i < 2; ++i) {
    s.path(10.0);
    const StepResult r = s.step({2.0, 0.0, 0.0}, 0.0);
    EXPECT_TRUE(r.wait_point);
    EXPECT_NEAR(r.remaining, 0.08, 0.005);
    EXPECT_GT(r.v, 0.0);
    s.ctrl.reset();
  }
}

TEST(StandingRover, DrivesTheLastCentimetresToTheLaneEdgeForTheView)
{
  // A pass whose move out has not been seen stops at the lane edge (D17). That is an obstacle stop
  // too once the move out is blocked with the body just outside its lane; and a cycle that gave no
  // command (turned too far) makes the rover "not being driven" in the middle of it.
  const ViewFn unseen = [](double, double, double) {return false;};
  Standing s(0.45, true);
  s.path(10.0);
  s.contact_x = 3.1;
  s.contact_y = 0.27;   // the own lane only
  StepResult r;
  for (int i = 0; i < 40 && std::isnan(r.s_commit); ++i) {   // confirm_s 1.0 s, then the pass
    r = s.step({2.0, 0.0, 0.0}, 0.0, unseen);
  }
  ASSERT_FALSE(std::isnan(r.s_commit));
  const double commit = r.s_commit;
  s.contact_y = std::numeric_limits<double>::infinity();   // now the oncoming lane as well
  const Pose2 near_edge{commit - 0.08, 0.07, 0.0};
  bool held_stop = false;
  for (int i = 0; i < 6; ++i) {   // over a re-plan
    held_stop = s.step(near_edge, 0.0, unseen).held_stop || held_stop;
  }
  ASSERT_TRUE(held_stop);
  ASSERT_EQ(s.step({near_edge.x, near_edge.y, 1.3}, 0.0, unseen).status,
    StepStatus::kNeedsReversing);
  r = s.step(near_edge, 0.0, unseen);
  EXPECT_TRUE(r.stopping_for_obstacle);
  EXPECT_NEAR(r.s_commit, commit, 1e-6);
  EXPECT_NEAR(r.remaining, 0.08, 0.005);
  EXPECT_GT(r.v, 0.0);
}

namespace
{

struct BoxRun
{
  double first_gap{0.0};        ///< box face less body front at the first stop
  double least_gap{0.0};
  double standing_move{0.0};    ///< farthest move in a retry that follows a wait (rover standing)
  double after_backup{0.0};     ///< farthest ahead of the first stop in a retry after a back-up
  double forward_after_stop{0.0};   ///< farthest ahead of the first stop, over everything
};

// stop_for_box_abort in one dimension: a box that stays; each FollowPath fails after 10 s standing
// (Nav2's progress check), the server resets the controller, the lane tree waits 5 s or backs up
// (in turns, six times) and sends the path again.
// Modelled: the drive with the speed rise of the profile; the collision monitor's approach zone as
// a ratio on the speed command (the time to contact at the commanded speed, in steps of 0.1 s, over
// its 1.2 s: nav2_params.yaml FootprintApproach; its formula is taken from Nav2's documentation);
// costmap cells (the lethal cell up to one cell, 0.05 m, nearer than the box). Not modelled: the
// smoother, the scan's noise, the coasting after the back-up (the simulator backed up 0.34 m).
BoxRun boxThatStays(const SimConfig & cfg, double backup_m, unsigned seed)
{
  const double body = 0.237, outline = 0.287;   // body front; footprint front (padding 0.05 m)
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> cell(0.0, 0.05);
  std::normal_distribution<double> n01(0.0, 1.0);
  const double contact = 3.0 + cell(rng);       // base_link where the footprint meets the cell
  const double face = contact + outline + cell(rng);

  FrenetPursuitParams cp = cfg.controller;
  const double dt = 1.0 / cfg.control_rate_hz;
  cp.control_period_s = dt;
  FrenetPursuit ctrl(cp);
  const auto path = hall::routePath({hall::straight(0.0, 0.0, 0.0, 6.0)});
  VehicleModel veh(cfg.vehicle);
  veh.reset({1.0 + cell(rng), 0.0, 0.0});
  const CollisionFn collides = [contact](double x, double, double) {return x >= contact;};

  double t = 0.0, x_max = 0.0;
  const auto advance = [&](double v, double w) {
      veh.command(t, v, w);
      t += dt;
      veh.advanceTo(t);
      x_max = std::max(x_max, veh.pose().x);
    };
  const auto stand = [&](double duration) {
      for (const double end = t + duration; t < end; ) {
        advance(0.0, 0.0);
      }
    };
  const auto followPath = [&]() {
      EXPECT_EQ(ctrl.setPath(path), "");
      double still_since = t, x_still = veh.pose().x;
      while (t - still_since < 10.0) {
        const Pose2 p = veh.pose();
        const Pose2 meas{p.x + cfg.pose_noise_m * n01(rng), p.y, p.yaw};
        const StepResult r = ctrl.step(meas, veh.speed() + cfg.speed_noise_mps * n01(rng),
            veh.yawRate(), collides, t);
        double ratio = 1.0;
        for (double tc = 0.0; r.v > 0.0 && tc < 1.2; tc += 0.1) {
          if (p.x + outline + r.v * tc >= face) {
            ratio = tc / 1.2;
            break;
          }
        }
        advance(r.v * ratio, r.angular * ratio);
        if (std::fabs(veh.pose().x - x_still) > 0.01) {
          x_still = veh.pose().x;
          still_since = t;
        }
      }
      ctrl.reset();
    };

  BoxRun out;
  followPath();
  const double first = veh.pose().x;
  out.first_gap = face - body - first;
  for (int retry = 0; retry < 6; ++retry) {
    const bool wait = retry % 2 == 0;
    if (wait) {
      stand(5.0);
    } else {
      veh.displace(-backup_m, 0.0);
      stand(2.0);
    }
    const double before = veh.pose().x;
    followPath();
    if (wait) {
      out.standing_move = std::max(out.standing_move, veh.pose().x - before);
    } else {
      out.after_backup = std::max(out.after_backup, veh.pose().x - first);
    }
  }
  out.forward_after_stop = x_max - first;
  out.least_gap = face - body - x_max;
  return out;
}

// The drive at 0.30 m/s with the motor braking alone: PX4's RO_SPEED_P 0.1, the speed rises with
// about 0.42 s (the simulator's run of 2026-12-29, the start after a back-up).
SimConfig roverProfile(double run_on)
{
  SimConfig c = defaults();
  c.vehicle = speedRateDrive().vehicle;
  c.vehicle.speed_lag_s = 0.42;
  c.controller.planner.speed.v_max = 0.30;
  c.controller.pursuit.latency_s = 0.15;
  c.controller.pursuit.speed_latency_s = 0.15;
  c.controller.pursuit.stop_run_on_s = run_on;
  return c;
}

// The 2 m/s profile with PX4's standstill brake (nav2_params_sim_speed.yaml).
SimConfig simulatorProfile()
{
  SimConfig c = speedRateDrive();
  c.vehicle.speed_lag_at_zero_s = 0.16;
  c.controller.planner.obstacle_stop_margin_m = 0.15;
  c.controller.planner.collision_check_length_m = 2.2;
  c.controller.pursuit.latency_s = 0.05;
  c.controller.pursuit.stop_run_on_s = 0.21;
  return c;
}

// Prints what places runs give per controller rate, and returns the farthest move of a rover that
// stood when it got its path again.
double boxPlaces(const std::string & name, SimConfig c, double backup_m, int places)
{
  double worst = 0.0;
  for (const double period : {0.03, 0.05, 0.10}) {   // sim time: real-time factors 0.3, 0.5, 1
    c.control_rate_hz = 1.0 / period;
    double gap_min = 9.0, gap_max = 0.0, least = 9.0, move = 0.0, after = 0.0, forward = 0.0;
    int moved = 0, over = 0, over_standing = 0;
    for (int i = 0; i < places; ++i) {
      const BoxRun b = boxThatStays(c, backup_m, 1 + i);
      gap_min = std::min(gap_min, b.first_gap);
      gap_max = std::max(gap_max, b.first_gap);
      least = std::min(least, b.least_gap);
      move = std::max(move, b.standing_move);
      after = std::max(after, b.after_backup);
      forward = std::max(forward, b.forward_after_stop);
      moved += b.standing_move > 0.01;
      over += b.forward_after_stop > 0.05;
      over_standing += b.forward_after_stop > 0.05 && b.after_backup <= 0.05;
    }
    std::printf("[box stays] %s, back-up %.2f m, period %.2f s, %d places: nose gap %.3f..%.3f m, "
      "least %.3f; standing retries move in %d, by at most %.3f m; ahead of the first stop at "
      "most %.3f m (after a back-up %.3f), above 0.05 m in %d, %d of them not after a back-up\n",
      name.c_str(), backup_m, period, places, gap_min, gap_max, least, moved, move, forward, after,
      over, over_standing);
    worst = std::max(worst, move);
  }
  return worst;
}

}  // namespace

TEST(StandingRover, DoesNotMoveOnTowardsABoxThatStays)
{
  // 20 places of the box: over one step of the collision check and one costmap cell.
  EXPECT_LT(boxPlaces("rover profile, 0.45", roverProfile(0.45), 0.30, 20), 0.01);
  EXPECT_LT(boxPlaces("simulator profile, 0.21", simulatorProfile(), 0.30, 20), 0.01);
}

// Numbers only: more places, both lengths of the back-up (asked for, and as driven), and the rover
// profile without the run-on.
TEST(StandingRover, DISABLED_BoxThatStaysSweep)
{
  for (const double backup : {0.30, 0.34}) {
    boxPlaces("rover profile, 0", roverProfile(0.0), backup, 400);
    boxPlaces("rover profile, 0.45", roverProfile(0.45), backup, 400);
    boxPlaces("simulator profile, 0.21", simulatorProfile(), backup, 400);
  }
}
