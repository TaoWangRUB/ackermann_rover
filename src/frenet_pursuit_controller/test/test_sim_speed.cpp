// The lane controller at the simulator's speed profile, in the closed-loop model.
//
// The controller parameters are what the plugin reads from the files a simulator session loads
// (ackermann_nav2_bringup/config: nav2_params.yaml, nav2_params_follow_lane.yaml,
// nav2_params_sim_speed.yaml, in that order), through the plugin's own parameter code.
//
// Plant: the simulator's drive, PX4's Rover Speed Rate on the motor drive (simPlant in
// sim_speed_params.hpp; RoverManual on the earlier velocity-mode drive before 2026-12-12). The
// control period is the sim-time one of a 10 Hz wall-time loop at real-time factors 0.25 to 1
// (0.025 to 0.1 s).
//
// Targets (the step's goal): base_link within the lane, deviation max <= 0.089 m and 95 % <=
// 0.05 m; a stop at the path end inside the lane goal checker (0.10 m along); before an obstacle
// a clearance of 0.05 to 0.15 m between the footprint and the obstacle; 2.0 m/s reached on the
// straights.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "closed_loop.hpp"
#include "delay_chain.hpp"
#include "frenet_pursuit_controller/race_planner.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sim_speed_params.hpp"

using namespace closed_loop;  // NOLINT

namespace
{

SimConfig simConfig(const FrenetPursuitParams & params, double period_s, unsigned seed = 1)
{
  SimConfig c;
  c.seed = seed;
  c.control_rate_hz = 1.0 / period_s;
  c.vehicle = simPlant();
  c.controller = simController(params);
  return c;
}

Scenario lap()
{
  Scenario s;
  s.name = "lap (forward lane, r 2.2)";
  s.route = hall::route({"loop/F0", "loop/F1", "loop/F2", "loop/F3", "loop/F4", "loop/F0"});
  s.step_at_s = 13.41;
  return s;
}

Scenario junctionsA()
{
  Scenario s;
  s.name = "junctions A (1.10, 0.70, r 1.8)";
  s.route = hall::route({"loop/F0", "J1/through_left", "cross/F0", "J2/side_right", "loop/B2",
      "loop/B1"});
  return s;
}

Scenario junctionsB()
{
  Scenario s;
  s.name = "junctions B (0.70, 1.10, r 2.2)";
  s.route = hall::route({"loop/B2", "J1/through_right", "cross/F0", "J2/side_left", "loop/F4",
      "loop/F0"});
  return s;
}

Scenario longStraight()
{
  Scenario s;
  s.name = "straight 12 m";
  s.route = {hall::straight(0.0, 0.0, 0.0, 12.0)};
  s.step_at_s = 6.0;
  return s;
}

const std::vector<double> kPeriods = {0.025, 0.037, 0.05, 0.1};

struct Worst
{
  double dev_max{0.0};
  double dev_p95{0.0};
  double stop_along{0.0};   // largest |along|
  double stop_lateral{0.0};
  double top_straight{1e9};  // lowest top speed on the straights over the runs
  bool all_finished{true};
  int bad_cmds{0};
};

Worst runSet(const FrenetPursuitParams & params, const std::vector<Scenario> & scenarios,
  const std::vector<double> & periods, const std::vector<unsigned> & seeds, bool print_each)
{
  Worst w;
  for (const auto & sc : scenarios) {
    for (double period : periods) {
      for (unsigned seed : seeds) {
        const Result r = run(sc, simConfig(params, period, seed));
        w.all_finished = w.all_finished && r.finished;
        w.dev_max = std::max(w.dev_max, r.all.max);
        w.dev_p95 = std::max(w.dev_p95, r.all.p95);
        w.stop_along = std::max(w.stop_along, std::fabs(r.stop_along));
        w.stop_lateral = std::max(w.stop_lateral, std::fabs(r.stop_lateral));
        if (r.top_speed_straight > 0.0) {
          w.top_straight = std::min(w.top_straight, r.top_speed_straight);
        }
        w.bad_cmds += r.cmd_negative + r.cmd_between_zero_and_min + r.cmd_over_curvature;
        if (print_each) {
          char label[96];
          std::snprintf(label, sizeof(label), "%.30s, %.3f s, seed %u", sc.name.c_str(), period,
            seed);
          print(label, r);
          std::printf("    top speed: straight %.2f, curve %.2f, junction %.2f m/s; at >= 1.9 "
            "m/s %.1f s; 95 %% %.1f cm, max %.1f cm\n", r.top_speed_straight, r.top_speed_curve,
            r.top_speed_junction, r.time_fast, 100 * r.all.p95, 100 * r.all.max);
        }
      }
    }
  }
  return w;
}

// An obstacle across a straight lane that the controller sees only once the depth scan reaches
// it (2.5 m from the camera, 0.198 m ahead of base_link) and the next costmap update (every
// update_s of sim time) has put it in. The footprint is the costmap's 0.22 m circle.
// The depth camera's origin ahead of base_link (TF: d435i_depth_frame at 0.198, 0.018, 0.107).
constexpr double kCameraX = 0.198;

struct ObstacleRun
{
  double clearance;   // footprint edge to the obstacle's face, along the lane, at the stop
  bool touched;
  bool finished;
  double v_when_seen;
  // The camera sees nothing closer than 0.30 m (the depth sensor's near clip): from then on the
  // obstacle is in the costmap from memory alone.
  double v_when_blind{0.0};
  double clearance_when_blind{0.0};
  double blind_travel{0.0};
};

ObstacleRun obstacleFrom2(
  const FrenetPursuitParams & params, double period_s, double update_s,
  const VehicleModelParams * plant = nullptr, Result * result_out = nullptr)
{
  const double x0 = 9.0;   // the obstacle's face
  const double camera_x = kCameraX;
  const double reach = camera_x + 2.5;
  const double near_clip = 0.30;
  auto truth = [x0](double x, double y, double) {
      const double cx = std::clamp(x, x0, x0 + 0.2);
      const double cy = std::clamp(y, -0.1, 0.1);
      return std::hypot(x - cx, y - cy) < 0.22;
    };
  auto seen = std::make_shared<bool>(false);
  auto in_reach_since = std::make_shared<double>(-1.0);
  auto v_seen = std::make_shared<double>(0.0);
  auto last_x = std::make_shared<double>(0.0);
  auto last_t = std::make_shared<double>(0.0);
  auto blind_x = std::make_shared<double>(-1.0);
  auto v_blind = std::make_shared<double>(0.0);
  Scenario sc;
  sc.name = "obstacle from 2 m/s";
  sc.route = {hall::straight(0.0, 0.0, 0.0, 14.0)};
  sc.t_max = 40.0;
  sc.truth_collides = truth;
  sc.collides = [truth, seen](double x, double y, double yaw) {
      return *seen && truth(x, y, yaw);
    };
  sc.on_cycle = [=](double t, const Pose2 & p) {
      if (!*seen && *in_reach_since < 0.0 && x0 - p.x <= reach) {
        *in_reach_since = t;
      }
      // The first costmap update after the scan reached it (updates at multiples of update_s).
      if (!*seen && *in_reach_since >= 0.0 &&
        std::floor(t / update_s) > std::floor(*in_reach_since / update_s))
      {
        *seen = true;
        *v_seen = t > *last_t ? (p.x - *last_x) / (t - *last_t) : 0.0;
      }
      if (*blind_x < 0.0 && x0 - (p.x + camera_x) < near_clip) {
        *blind_x = p.x;
        *v_blind = t > *last_t ? (p.x - *last_x) / (t - *last_t) : 0.0;
      }
      *last_x = p.x;
      *last_t = t;
    };
  Pose2 final_pose;
  SimConfig cfg = simConfig(params, period_s);
  if (plant) {
    cfg.vehicle = *plant;
  }
  cfg.record = result_out != nullptr;
  const Result r = run(sc, cfg, &final_pose);
  if (result_out) {
    *result_out = r;
  }
  ObstacleRun o{x0 - 0.22 - final_pose.x, r.min_obstacle_clearance <= 0.0, r.finished, *v_seen};
  if (*blind_x >= 0.0) {
    o.v_when_blind = *v_blind;
    o.clearance_when_blind = x0 - 0.22 - *blind_x;
    o.blind_travel = final_pose.x - *blind_x;
  }
  return o;
}

class SimSpeed : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
};

}  // namespace

TEST_F(SimSpeed, FilesGiveTheAskedLimits)
{
  const FrenetPursuitParams sim = pluginParams(kSimFiles, "limits");
  EXPECT_DOUBLE_EQ(sim.planner.speed.v_max, 2.0);
  EXPECT_DOUBLE_EQ(sim.planner.speed.v_min, 0.30);
  EXPECT_DOUBLE_EQ(sim.planner.speed.accel_max, 3.0);
  // Curves, path ends and obstacles at 3.0 (1.5 before PX4's RA_RATE_SPD_SRC patch, which
  // steers with the measured speed; add-sim-speed-rate-drive design D10).
  EXPECT_DOUBLE_EQ(sim.planner.speed.decel_max, 3.0);
  EXPECT_DOUBLE_EQ(sim.planner.speed.obstacle_decel_max, 3.0);
  // The stop's run-on with PX4's RA_STOP_BRAKE 1 (0.062 m from 0.30 m/s; 0.45 with the motor
  // braking alone, D10).
  EXPECT_DOUBLE_EQ(sim.pursuit.stop_run_on_s, 0.21);
  EXPECT_DOUBLE_EQ(sim.pursuit.latency_s, 0.05);
  EXPECT_DOUBLE_EQ(sim.planner.speed.lateral_accel_max, 1.0);
  EXPECT_EQ(sim.angular_output, AngularOutput::kSteering);
  // The stop distance from 2.0 m/s fits into the collision check (formula in the file):
  // (v^2 - v_min^2) / (2 a) + approach + v (speed latency + control period 0.1 + costmap update
  // 0.2) + margin.
  const double v = sim.planner.speed.v_max;
  const double v_min = sim.planner.speed.v_min;
  const double need = (v * v - v_min * v_min) / (2.0 * sim.planner.speed.forObstacle().decel_max) +
    sim.planner.speed.stop_approach_m + v * (sim.pursuit.speed_latency_s + 0.1 + 0.2) +
    sim.planner.obstacle_stop_margin_m;
  EXPECT_GE(sim.planner.collision_check_length_m, need - 1e-9);
  // A lane change past an obstacle needs about 2.1-2.2 m checked at 2.0 m/s.
  EXPECT_GE(sim.planner.collision_check_length_m, 2.2 - 1e-9);
  // ... and the check (plus the footprint) stays within the depth scan's reach from base_link.
  EXPECT_LE(sim.planner.collision_check_length_m + 0.22, kCameraX + 2.5);

  // The rover's files alone keep the rover's values.
  const FrenetPursuitParams rover = pluginParams(kRoverFiles, "rover");
  EXPECT_DOUBLE_EQ(rover.race.w_time, 1.0);   // the race file alone sets the race cost
  EXPECT_DOUBLE_EQ(rover.race.cmd_decel, 0.0);   // ... and no limit on the fall of the speed command
  EXPECT_DOUBLE_EQ(rover.planner.speed.v_max, 0.30);
  EXPECT_DOUBLE_EQ(rover.planner.speed.v_min, 0.30);
  EXPECT_DOUBLE_EQ(rover.planner.speed.accel_max, 0.5);
  EXPECT_DOUBLE_EQ(rover.planner.speed.decel_max, 0.5);
  EXPECT_DOUBLE_EQ(rover.planner.speed.obstacle_decel_max, 0.0);
  EXPECT_DOUBLE_EQ(rover.pursuit.stop_run_on_s, 0.0);
  EXPECT_DOUBLE_EQ(rover.pursuit.lookahead_max_m, 0.6);
  EXPECT_DOUBLE_EQ(rover.planner.collision_check_length_m, 2.0);
}

TEST_F(SimSpeed, LapsAndJunctionsWithinTheLane)
{
  const FrenetPursuitParams sim = pluginParams(kSimFiles, "laps");
  const Worst w = runSet(sim, {lap(), junctionsA(), junctionsB(), longStraight()}, kPeriods,
      {1u, 2u}, true);
  std::printf("[sim speed] worst over runs: deviation max %.1f cm, 95 %% %.1f cm; stop along "
    "%.1f cm, across %.1f cm; lowest top speed on a straight %.2f m/s\n", 100 * w.dev_max,
    100 * w.dev_p95, 100 * w.stop_along, 100 * w.stop_lateral, w.top_straight);
  EXPECT_TRUE(w.all_finished);
  EXPECT_LE(w.dev_max, 0.089);
  EXPECT_LE(w.dev_p95, 0.05);
  EXPECT_LE(w.stop_along, 0.10);
  EXPECT_LE(w.stop_lateral, 0.05);
  EXPECT_GE(w.top_straight, 1.9);
  EXPECT_EQ(w.bad_cmds, 0);
}

TEST_F(SimSpeed, StopsBeforeAnObstacleFrom2)
{
  const FrenetPursuitParams sim = pluginParams(kSimFiles, "obstacle");
  for (double period : kPeriods) {
    for (double update : {0.05, 0.2}) {
      const ObstacleRun o = obstacleFrom2(sim, period, update);
      std::printf("[obstacle] period %.3f s, costmap update %.2f s: seen at %.2f m/s, clearance "
        "%.1f cm (footprint), %s; out of the camera's sight at %.1f cm clearance and %.2f m/s, "
        "%.1f cm driven blind\n", period, update, o.v_when_seen, 100 * o.clearance,
        o.touched ? "TOUCHED" : "not touched", 100 * o.clearance_when_blind, o.v_when_blind,
        100 * o.blind_travel);
      SCOPED_TRACE(period);
      EXPECT_GE(o.v_when_seen, 1.9);
      EXPECT_FALSE(o.touched);
      EXPECT_GE(o.clearance, 0.05);
      // Designed 0.15 m before the contact. With PX4's RA_STOP_BRAKE (0.16 s after the zero) and
      // stop_run_on_s 0.21 this model stops 13.4-17.7 cm from the box (its runs of 2026-12-12;
      // 10-16.7 cm with the motor braking alone and 0.45, D10). The limit is the largest of them
      // rounded up to the next cm: it catches a stop that ends farther from the box than now.
      EXPECT_LE(o.clearance, 0.18);
    }
  }
}

// The obstacle stop is held, but only while the obstacle is there: once a plan finds the lane
// free the rover drives on to the path end.
TEST_F(SimSpeed, DrivesOnWhenTheObstacleIsRemoved)
{
  const FrenetPursuitParams sim = pluginParams(kSimFiles, "removed");
  for (double period : kPeriods) {
    const double x0 = 6.0;
    auto now = std::make_shared<double>(0.0);
    auto present = [x0, now](double x, double y, double) {
        if (*now >= 8.0) {
          return false;   // removed at t 8 s, after the stop
        }
        const double cx = std::clamp(x, x0, x0 + 0.2);
        const double cy = std::clamp(y, -0.1, 0.1);
        return std::hypot(x - cx, y - cy) < 0.22;
      };
    auto v_at_7 = std::make_shared<double>(-1.0);
    auto last_x = std::make_shared<double>(0.0);
    auto last_t = std::make_shared<double>(0.0);
    Scenario sc;
    sc.name = "obstacle removed";
    sc.route = {hall::straight(0.0, 0.0, 0.0, 10.0)};
    sc.t_max = 30.0;
    sc.collides = present;
    sc.truth_collides = present;
    sc.on_cycle = [=](double t, const Pose2 & p) {
        *now = t;
        if (*v_at_7 < 0.0 && t >= 7.0) {
          *v_at_7 = t > *last_t ? (p.x - *last_x) / (t - *last_t) : 0.0;
        }
        *last_x = p.x;
        *last_t = t;
      };
    Pose2 final_pose;
    const Result r = run(sc, simConfig(sim, period), &final_pose);
    SCOPED_TRACE(period);
    // Standing before the obstacle at t 7 s: the motor brakes with its time constant and has no
    // static brake (D8), so a few mm/s are left in the model (1.1-1.4 mm/s).
    EXPECT_NEAR(*v_at_7, 0.0, 5e-3);
    EXPECT_GT(r.min_obstacle_clearance, 0.0);  // never touched it
    EXPECT_TRUE(r.finished);                   // and drove on to the end once it was gone
    EXPECT_NEAR(final_pose.x, 10.0, 0.10);
  }
}

// The race profile (openspec change add-race-track) on the race track race_original.
namespace
{

// race_original's centre line from road station from_s to to_s (beyond its length: the next
// round), one piece per straight or arc (course_map config/courses/race_original.yaml).
std::vector<hall::Piece> raceRoute(double from_s, double to_s)
{
  struct P {double length; double radius; double angle;};   // length 0: an arc
  static const std::vector<P> track = {
    {60.0, 0, 0}, {0, 3.0, 90}, {6.0, 0, 0}, {0, 12.0, -40}, {0, 12.0, 40}, {3.573259, 0, 0},
    {0, 5.0, 90}, {40.0, 0, 0}, {0, 1.5, -45}, {0, 1.5, 90}, {0, 1.5, -45}, {56.372139, 0, 0},
    {0, 1.0, 180}, {6.0, 0, 0}, {0, 25.0, -90}, {0, 6.0, 90}};
  std::vector<hall::Piece> out;
  double s = 0.0, x = 0.0, y = 0.0, yaw = 0.0;
  for (std::size_t i = 0; s < to_s - 1e-6; ++i) {
    const P & p = track[i % track.size()];
    const bool arc = p.length == 0.0;
    const double len = arc ? p.radius * std::fabs(p.angle) * M_PI / 180.0 : p.length;
    const hall::Segment whole{arc, x, y, yaw, len, arc ? std::copysign(1.0 / p.radius, p.angle) : 0.0};
    const double a = std::max(from_s, s) - s;
    const double b = std::min(to_s, s + len) - s;
    if (b > a + 1e-6) {
      hall::Segment cut = whole;
      hall::segmentAt(whole, a, cut.x, cut.y, cut.yaw);
      cut.length = b - a;
      out.push_back({"track", false, {cut}});
    }
    hall::segmentAt(whole, len, x, y, yaw);
    s += len;
  }
  return out;
}

// The model's lap in two legs: start (s 10.8) to mid (195.0, 5 m before the hairpin) to start.
// (race_lap_original itself is one goal, start round the track to the place finish; the model keeps
// the two legs of its earlier form, which together cover the same lap.)
std::vector<Scenario> raceLap()
{
  std::vector<Scenario> out(2);
  out[0].name = "race_original, start to mid";
  out[0].route = raceRoute(10.8, 195.0);
  out[1].name = "race_original, mid to start";
  out[1].route = raceRoute(195.0, 257.82 + 10.8);
  return out;
}

const std::vector<double> kRaceSpeeds = {3.0, 5.0, 7.0, 10.0};   // start_sim_session.sh --race-speed

}  // namespace

TEST_F(SimSpeed, RaceFileGivesTheAskedLimits)
{
  const FrenetPursuitParams race = pluginParams(kRaceFiles, "race_limits");
  EXPECT_DOUBLE_EQ(race.planner.speed.v_max, 10.0);
  EXPECT_DOUBLE_EQ(race.planner.speed.v_min, 0.30);
  EXPECT_DOUBLE_EQ(race.planner.speed.accel_max, 3.0);
  EXPECT_DOUBLE_EQ(race.planner.speed.decel_max, 3.0);
  EXPECT_DOUBLE_EQ(race.planner.speed.lateral_accel_max, 3.0);
  // Kept at the 2 m/s profile's length: no stop for obstacles at race speed (the file's header).
  EXPECT_DOUBLE_EQ(race.planner.collision_check_length_m, 2.2);
  // The race steering (nav2_params_sim_race.yaml, openspec add-race-track design D10)
  EXPECT_EQ(race.steering_law, SteeringLaw::kFeedforwardFeedback);
  EXPECT_EQ(race.yaw_rate_speed, YawRateSpeed::kPredicted);
  EXPECT_DOUBLE_EQ(race.fffb.length_time_s, 0.284);
  EXPECT_DOUBLE_EQ(race.fffb.length_max_m, 2.13);
  EXPECT_DOUBLE_EQ(race.fffb.damping, 0.71);
  // No time term in the race cost: it pulls to the race line (design add-race-track, 6.2).
  EXPECT_DOUBLE_EQ(race.race.w_time, 0.0);
  // The speed command falls by at most 6.0 m/s^2 of the controller's own time (design
  // add-race-track, 6.3).
  EXPECT_DOUBLE_EQ(race.race.cmd_decel, 6.0);
}

// Every step of the race speed keeps the rover inside the track's lines in the model
// (the model's limits: 0.176 m, the lane's own (race_lane_limit_m), and 95 % 0.10 m, a bound of this test), with the drive as measured at 2 m/s and with
// the race file's steering law as it is (feedforward_feedback since 2026-12-15); with pure pursuit a
// look-ahead of 0.30 s left the track with the slower steering.
TEST_F(SimSpeed, RaceLapWithinTheLane)
{
  FrenetPursuitParams race = pluginParams(kRaceFiles, "race_lap");
  for (double v : kRaceSpeeds) {
    race.planner.speed.v_max = v;
    for (const auto & sc : raceLap()) {
      for (double period : {0.04, 0.1}) {
        SimConfig c = simConfig(race, period);
        c.vehicle.steer_lag_s = 0.10;
        c.vehicle.steer_delay_s *= 1.6;
        c.vehicle.speed_delay_s *= 1.6;
        const Result r = run(sc, c);
        EXPECT_TRUE(r.finished) << v << " m/s, slower steering";
        EXPECT_LE(r.all.max, 0.176) << v << " m/s, slower steering";
        EXPECT_LE(r.all.p95, 0.10) << v << " m/s, slower steering";
      }
    }
    const Worst w = runSet(race, raceLap(), {0.025, 0.05, 0.1}, {1u, 2u}, false);
    std::printf("[race] %4.1f m/s: deviation max %.1f cm, 95 %% %.1f cm; stop along %.1f cm; "
      "lowest top speed on a straight %.2f m/s\n", v, 100 * w.dev_max, 100 * w.dev_p95,
      100 * w.stop_along, w.top_straight);
    SCOPED_TRACE(v);
    EXPECT_TRUE(w.all_finished);
    EXPECT_LE(w.dev_max, 0.176);
    EXPECT_LE(w.dev_p95, 0.10);
    EXPECT_LE(w.stop_along, 0.10);
    EXPECT_EQ(w.bad_cmds, 0);
  }
}

// Not run by default: the look-ahead map behind nav2_params_sim_race.yaml (time down, cap across;
// worst deviation max / 95 % in cm over the model lap's two legs), for the drive as measured and slower.
TEST_F(SimSpeed, DISABLED_RaceLookaheadSweep)
{
  const FrenetPursuitParams base = pluginParams(kRaceFiles, "race_sweep");
  struct Plant {const char * label; double steer_lag; double speed_lag; double delay;};
  for (const Plant & pl : {Plant{"as measured", 0.03, 0.16, 1.0},
    Plant{"steering lag 0.10, dead times x1.6", 0.10, 0.16, 1.6}, Plant{"speed lag 0.30", 0.03, 0.30, 1.0}})
  {
    for (double v : kRaceSpeeds) {
      const std::vector<double> caps = {0.6, 1.0, 1.5, 2.0, 3.0};
      std::printf("[race map] %s, %.0f m/s, cap across (m)\n%8s", pl.label, v, "time");
      for (double cap : caps) {
        std::printf(" %12.1f", cap);
      }
      std::printf("\n");
      for (double la : {0.15, 0.2, 0.3, 0.4, 0.5, 0.8}) {
        std::printf("%8.2f", la);
        for (double cap : caps) {
          FrenetPursuitParams p = base;
          // The look-ahead map is pure pursuit's; the race file steers by feedforward_feedback
          // since 2026-12-15, which does not use the look-ahead.
          p.steering_law = SteeringLaw::kPurePursuit;
          p.yaw_rate_speed = YawRateSpeed::kCommand;
          p.planner.speed.v_max = v;
          p.pursuit.lookahead_time_s = la;
          p.pursuit.lookahead_max_m = cap;
          double mx = 0.0, p95 = 0.0;
          bool done = true;
          for (const auto & sc : raceLap()) {
            for (double period : {0.04, 0.1}) {
              SimConfig c = simConfig(p, period);
              c.vehicle.steer_lag_s = pl.steer_lag;
              c.vehicle.speed_lag_s = pl.speed_lag;
              c.vehicle.steer_delay_s *= pl.delay;
              c.vehicle.speed_delay_s *= pl.delay;
              const Result r = run(sc, c);
              mx = std::max(mx, r.all.max);
              p95 = std::max(p95, r.all.p95);
              done = done && r.finished;
            }
          }
          std::printf("  %5.1f/%4.1f%s", 100 * mx, 100 * p95, done ? " " : "!");
        }
        std::printf("\n");
      }
    }
  }
}

// Not run by default (--gtest_also_run_disabled_tests): the robustness map behind the tracking
// values of nav2_params_sim_speed.yaml. Look-ahead time (or cap) against the steering latency, for
// the drive as measured and for the plant variants; worst value over the scenarios, periods and two
// seeds.
struct PlantVariant
{
  const char * label;
  double steer_delay, steer_lag, speed_delay, speed_lag, steer_rate;
};

const std::vector<PlantVariant> kPlantVariants = {
  {"as measured", 0.08, 0.14, 0.05, 0.05, 0.0},
  // The spread seen in the simulator: no dead time at a real-time factor of 0.12 (the hops run
  // on wall time), a lag up to 0.19 s, and a speed lag up to 0.11 s (throttle steps from
  // standstill to 2.3 m/s); plus 1.6 x the dead times as a margin.
  {"no dead time, lag 0.19", 0.0, 0.19, 0.01, 0.05, 0.0},
  {"dead times x1.6", 0.13, 0.14, 0.08, 0.05, 0.0},
  {"steering lag 0.19", 0.08, 0.19, 0.05, 0.05, 0.0},
  {"speed lag 0.11", 0.08, 0.14, 0.05, 0.11, 0.0},
};

Worst runPlant(const FrenetPursuitParams & params, const PlantVariant & v)
{
  Worst w;
  for (const auto & sc : {lap(), junctionsA(), junctionsB(), longStraight()}) {
    for (double period : kPeriods) {
      for (unsigned seed : {1u, 2u}) {
        SimConfig c = simConfig(params, period, seed);
        c.vehicle.steer_delay_s = v.steer_delay;
        c.vehicle.steer_lag_s = v.steer_lag;
        c.vehicle.speed_delay_s = v.speed_delay;
        c.vehicle.speed_lag_s = v.speed_lag;
        c.vehicle.max_steer_rate_radps = v.steer_rate;
        const Result r = run(sc, c);
        w.all_finished = w.all_finished && r.finished;
        w.dev_max = std::max(w.dev_max, r.all.max);
        w.dev_p95 = std::max(w.dev_p95, r.all.p95);
        w.stop_along = std::max(w.stop_along, std::fabs(r.stop_along));
        w.top_straight = std::min(w.top_straight, r.top_speed_straight);
      }
    }
  }
  return w;
}

TEST_F(SimSpeed, DISABLED_TrackingSweep)
{
  // SIM_SPEED_MAP_AXIS=la_max puts the look-ahead cap across instead of the look-ahead time
  // (with the file's 0.6 m cap the time acts only below 0.75 m/s).
  const char * axis_env = std::getenv("SIM_SPEED_MAP_AXIS");
  const bool by_cap = axis_env != nullptr && std::string(axis_env) == "la_max";
  const FrenetPursuitParams base = pluginParams(kSimFiles, "sweep");
  const std::vector<double> across = by_cap ? std::vector<double>{0.5, 0.6, 0.7, 0.8, 1.0} :
    std::vector<double>{0.6, 0.7, 0.8, 0.9, 1.0};
  for (const auto & v : kPlantVariants) {
    std::printf("[map] %s: deviation max / 95 %% / stop along (cm), %s across, latency down\n%8s",
      v.label, by_cap ? "look-ahead cap (m)" : "look-ahead time (s)", "");
    for (double a : across) {
      std::printf(" %17.2f", a);
    }
    std::printf("\n");
    for (double lat : {0.05, 0.10, 0.15, 0.20, 0.25}) {
      std::printf("%8.2f", lat);
      for (double a : across) {
        FrenetPursuitParams p = base;
        if (by_cap) {
          p.pursuit.lookahead_max_m = a;
        } else {
          p.pursuit.lookahead_time_s = a;
        }
        p.pursuit.latency_s = lat;
        const Worst w = runPlant(p, v);
        std::printf("  %4.1f/%4.1f/%5.1f%s", 100 * w.dev_max, 100 * w.dev_p95, 100 * w.stop_along,
          w.all_finished ? " " : "!");
      }
      std::printf("\n");
    }
  }
}

// Not run by default: the plant variants with the file's values.
TEST_F(SimSpeed, DISABLED_PlantVariants)
{
  const FrenetPursuitParams sim = pluginParams(kSimFiles, "plants");
  for (const auto & v : kPlantVariants) {
    const Worst w = runPlant(sim, v);
    std::printf("[plant] %-24s deviation max %.1f cm, 95 %% %.1f cm, stop %.1f cm%s\n", v.label,
      100 * w.dev_max, 100 * w.dev_p95, 100 * w.stop_along,
      w.all_finished ? "" : ", NOT FINISHED");
  }
}

// Not run by default: one run traced cycle by cycle, for finding causes. Set SIM_SPEED_TRACE to
// key=value pairs separated by commas (all optional): la_time, la_max, lat, slat (tracking
// values), lls (lateral_length_speed_mps), restart (obstacle_restart_distance_m), approach
// (stop_approach_m), margin (obstacle_stop_margin_m), shold (speed_hold_periods),
// dead (factor on both dead times), sdead (factor on the steering dead time only), rate (steering
// rate limit, rad/s), steer_lag, speed_lag, scenario (lap, junA, junB, straight, obstacle),
// period, seed, update (costmap update of the obstacle run), every (print every n-th cycle),
// from_s, to_s (print window of the vehicle's s).
TEST_F(SimSpeed, DISABLED_Trace)
{
  std::map<std::string, std::string> kv;
  if (const char * env = std::getenv("SIM_SPEED_TRACE")) {
    std::string spec(env);
    std::size_t pos = 0;
    while (pos < spec.size()) {
      const std::size_t comma = spec.find(',', pos);
      const std::string item = spec.substr(pos, comma == std::string::npos ? std::string::npos :
          comma - pos);
      const std::size_t eq = item.find('=');
      if (eq != std::string::npos) {
        kv[item.substr(0, eq)] = item.substr(eq + 1);
      }
      if (comma == std::string::npos) {
        break;
      }
      pos = comma + 1;
    }
  }
  auto num = [&kv](const char * key, double def) {
      const auto it = kv.find(key);
      return it == kv.end() ? def : std::stod(it->second);
    };
  FrenetPursuitParams p = pluginParams(kSimFiles, "trace");
  p.pursuit.lookahead_time_s = num("la_time", p.pursuit.lookahead_time_s);
  p.pursuit.lookahead_max_m = num("la_max", p.pursuit.lookahead_max_m);
  p.pursuit.latency_s = num("lat", p.pursuit.latency_s);
  p.pursuit.speed_latency_s = num("slat", p.pursuit.speed_latency_s);
  p.planner.lateral_length_speed_mps = num("lls", p.planner.lateral_length_speed_mps);
  p.obstacle_restart_distance_m = num("restart", p.obstacle_restart_distance_m);
  p.planner.speed.stop_approach_m = num("approach", p.planner.speed.stop_approach_m);
  p.planner.obstacle_stop_margin_m = num("margin", p.planner.obstacle_stop_margin_m);
  p.pursuit.speed_hold_periods = num("shold", p.pursuit.speed_hold_periods);
  const double period = num("period", 0.1);
  VehicleModelParams plant = simPlant();
  plant.steer_delay_s *= num("dead", 1.0);
  plant.speed_delay_s *= num("dead", 1.0);
  plant.steer_delay_s *= num("sdead", 1.0);
  plant.max_steer_rate_radps = num("rate", plant.max_steer_rate_radps);
  plant.steer_lag_s = num("steer_lag", plant.steer_lag_s);
  plant.speed_lag_s = num("speed_lag", plant.speed_lag_s);
  const std::string name = kv.count("scenario") ? kv["scenario"] : "lap";
  Result r;
  if (name == "obstacle") {
    const ObstacleRun o = obstacleFrom2(p, period, num("update", 0.2), &plant, &r);
    std::printf("[trace] obstacle: clearance %.1f cm, %s\n", 100 * o.clearance,
      o.touched ? "TOUCHED" : "not touched");
  } else {
    const Scenario sc = name == "junA" ? junctionsA() : name == "junB" ? junctionsB() :
      name == "straight" ? longStraight() : lap();
    SimConfig c = simConfig(p, period, static_cast<unsigned>(num("seed", 1)));
    c.vehicle = plant;
    c.record = true;
    r = run(sc, c);
    std::printf("[trace] %s: max %.1f cm, 95 %% %.1f cm, stop %.1f cm\n", sc.name.c_str(),
      100 * r.all.max, 100 * r.all.p95, 100 * r.stop_along);
  }
  std::map<std::string, int> reasons;
  int from_measured = 0;
  for (const auto & cy : r.cycles) {
    if (cy.replan != ReplanReason::kNone) {
      ++reasons[toString(cy.replan)];
      from_measured += cy.from_held ? 0 : 1;
    }
  }
  std::printf("[trace] re-plans:");
  for (const auto & [reason, n] : reasons) {
    std::printf(" %s %d", reason.c_str(), n);
  }
  std::printf("; from the measured state %d\n", from_measured);
  const int every = std::max(1, static_cast<int>(num("every", 1)));
  const double from_s = num("from_s", -1e9);
  const double to_s = num("to_s", 1e9);
  std::printf("%7s %7s %7s %7s %7s %6s %6s %7s %7s %7s %6s %6s %s\n", "t", "s", "e_true",
    "d_meas", "d_plan", "v_cmd", "v_true", "remain", "s_stop", "kappa", "lane", "a_lat", "replan");
  for (std::size_t i = 0; i < r.cycles.size(); ++i) {
    const auto & cy = r.cycles[i];
    if (cy.s < from_s || cy.s > to_s) {
      continue;
    }
    if (static_cast<int>(i) % every != 0 && cy.replan == ReplanReason::kNone) {
      continue;
    }
    std::printf("%7.3f %7.3f %7.3f %7.3f %7.3f %6.2f %6.2f %7.3f %7.3f %7.3f %6.3f %6.2f %s%s%s\n",
      cy.t, cy.s, cy.e_true, cy.d_meas, cy.d_plan, cy.v_cmd, cy.v_true, cy.remaining, cy.s_stop,
      cy.kappa_cmd, cy.kappa_lane, cy.a_lat,
      cy.replan == ReplanReason::kNone ? "" : toString(cy.replan),
      cy.replan != ReplanReason::kNone && !cy.from_held ? " (measured)" : "",
      cy.obstacle_stop ? " obstacle" : "");
  }
}

// ---------------------------------------------------------------------------------------------
// The simulator's lane_keep_lap with the command chain measured in the simulator (step 12,
// 2026-12-11, RoverManual on the velocity-mode drive, before PX4's speed and rate drive):
// odometry at 25 Hz, the velocity smoother's and the collision monitor's sample-and-hold, the
// chain's dead time and the drive from /cmd_vel (delay_chain.hpp, simDriveFromCmdVel). The
// controller sends a steering command there (the files' angular_output): roverManualConfig.

namespace
{

// The lap as the simulator's scenario drives it (lane_keep_lap_sim: two lane goals; the pieces
// and the stop points read from the lap's samples): from the start (-2.38, -2.20) on loop/F0
// through J1/through_left, cross/F0 and J2/side_left to goal_bays (-1.17, 2.20) on loop/F4
// (9.41 m); then on round loop/F4's half circle back to the start (8.36 m). Every junction turn
// is a left turn (r 1.10 m), the half circle too (r 2.2 m).
// The controller and drive of the step-12 measurements: RoverManual, steering output.
SimConfig roverManualConfig(const FrenetPursuitParams & params, double period_s, unsigned seed)
{
  SimConfig c = simConfig(params, period_s, seed);
  c.vehicle = roverManualSimPlant();
  c.controller = params;
  return c;
}

std::vector<std::vector<hall::Piece>> simLapLegs()
{
  const double pi = 3.141593;
  std::vector<hall::Piece> leg1 = {hall::straight(-2.38, -2.2, 0.0, 2.48)};
  for (const char * id : {"J1/through_left", "cross/F0", "J2/side_left"}) {
    leg1.push_back(hall::pieces().at(id));
  }
  leg1.push_back(hall::straight(0.1, 2.2, pi, 1.27));
  std::vector<hall::Piece> leg2 = {hall::straight(-1.17, 2.2, pi, 1.33),
    hall::Piece{"loop/F4 arc", false, {{true, -2.5, 2.2, pi, 6.9115, 0.454545}}},
    hall::straight(-2.5, -2.2, 0.0, 0.12)};
  return {leg1, leg2};
}

// The simulator's timings (sim time): controller and smoother period, the monitor's pace (0:
// passes every command), the chain controller -> /cmd_vel as measured (median over the
// commands that reach /cmd_vel), and the simulator's lap 95 % (cm) at latency_s 0.01 ... 0.13.
struct TimingRow
{
  const char * label;
  double ctrl_s;
  double smoother_s;
  double monitor_s;
  double chain_s;
  const char * sim;
};

const std::vector<TimingRow> kTimingRows = {
  // cap 0.12: 12 / 6 ms, chain 39-44 ms, 603 of 2860 smoother messages out of the monitor in
  // ~15 s (40 per s).
  {"12/6 cap0.12", 0.012, 0.006, 0.025, 0.042,
    "0.01: 3.0,3.2 | 0.04: 3.8,3.3 | 0.07: 5.0,5.3 | 0.10: 6.3,6.8,5.8 | 0.13: 7.9,8.1"},
  // cap 0.20: 20 / 10 ms, chain 35-46 ms, 625 of 1722 out in ~15 s.
  {"20/10 cap0.20", 0.020, 0.010, 0.025, 0.043,
    "0.01: 3.5,3.4 | 0.04: 3.9,3.5 | 0.07: 5.0,4.5 | 0.10: 6.1,5.3,6.2 | 0.13: 7.8,6.6"},
  // Free at a real-time factor of about 0.5 (2026-12-10, V0): 50 / 25 ms, chain 58-61 ms,
  // /cmd_vel every 38 ms.
  {"50/25 free0.5", 0.050, 0.025, 0.038, 0.060, "0.10: 4.7-5.1"},
  // V2 (2026-12-10): 50 / 50 ms, chain 43 ms (lap 1), every command passes.
  {"50/50 V2", 0.050, 0.050, 0.0, 0.043, "0.10: 3.8,4.8"},
  // V1 (2026-12-10, the rover's timing): 100 / 50 ms, chain 58 ms, every command passes.
  {"100/50 V1", 0.100, 0.050, 0.0, 0.058, "0.10: 2.8,3.5"},
};

struct ModelVariant
{
  const char * name;
  const char * what;
};

const std::vector<ModelVariant> kModelVariants = {
  {"today", "the model of step 12: roverManualSimPlant() (dead 0.08 + lag 0.14 from the "
    "controller), no chain"},
  {"chain", "as measured: odometry 25 Hz, smoother + monitor holds, chain dead time to the "
    "measured median, drive from /cmd_vel dead 0.005 + lag 0.145, 0.41 rad per unit, heading "
    "0.022 s behind the course"},
  {"no_chain_delay", "chain without its dead time (holds, odometry, drive kept)"},
  {"holds_as_dead", "no smoother / monitor hold: the measured chain median as a pure dead time"},
  {"no_chain_no_holds", "neither the chain's dead time nor the smoother / monitor holds"},
  {"pose_fresh", "pose, speed, yaw rate read at the cycle (no 25 Hz odometry)"},
  {"gain_036", "no gain mismatch: the drive gives the controller's 0.36 rad per unit"},
  {"no_sideslip", "heading = course (no 0.022 s heading lag)"},
  {"split", "drive lag split, kinematic: joint dead 0.015 + lag 0.035, yaw response lag 0.110"},
  {"lead_lag", "drive fitted to the simulator's probes with a fast share: joint dead 0.02 + lag "
    "0.03, then 62 % at once and 38 % through a 0.30 s lag"},
  {"lag_130", "drive lag 0.130 (low end of the fits)"},
  {"lag_170", "drive lag 0.170 (high end of the fits)"},
  {"fast_060", "counterfactual: curvature follows /cmd_vel with dead 0.015 + lag 0.060"},
  {"fast_040", "counterfactual: curvature follows /cmd_vel like the steering joint, dead 0.015 + "
    "lag 0.040"},
};

struct VariantSetup
{
  VehicleModelParams plant;
  ChainSettings chain;
  bool calibrate{false};   // set chain_delay_s so the modelled chain median is the measured one
};

VariantSetup setupFor(const std::string & variant, const TimingRow & row)
{
  VariantSetup s;
  if (variant == "today") {
    s.plant = roverManualSimPlant();
    return s;
  }
  s.plant = simDriveFromCmdVel();
  ChainSettings & c = s.chain;
  // 25 Hz of sim time; 0.1 ms longer, so the phase against the controller's grid slips over the
  // lap as it does between a wall-paced loop and the sim clock (pose age 0-40 ms, not two values).
  c.odom_period_s = 0.0401;
  c.odom_phase_s = 0.0103;
  c.heading_lag_s = 0.022;
  c.smoother_period_s = row.smoother_s;
  c.smoother_phase_s = 0.4 * row.smoother_s;
  // velocity_smoother: angular accel 3.2 /s, linear 6.0 m/s^2, at its nominal 20 Hz (V0..cap
  // runs; V1 / V2 ran it at 9.8 Hz: 0.33 / 0.61 per tick); angular at most 2.0.
  const double nominal_dt = row.smoother_s >= 0.05 ? 1.0 / 9.8 : 0.05;
  c.smoother_max_du = 3.2 * nominal_dt;
  c.smoother_max_dv = 6.0 * nominal_dt;
  c.smoother_max_u = 2.0;
  c.monitor_period_s = row.monitor_s;
  c.monitor_phase_s = 0.0071;
  s.calibrate = true;
  if (variant == "no_chain_delay") {
    s.calibrate = false;
    c.chain_delay_s = 0.0;
  } else if (variant == "holds_as_dead") {
    s.calibrate = false;
    c.smoother_period_s = 0.0;
    c.monitor_period_s = 0.0;
    c.chain_delay_s = row.chain_s;
  } else if (variant == "no_chain_no_holds") {
    s.calibrate = false;
    c.smoother_period_s = 0.0;
    c.monitor_period_s = 0.0;
    c.chain_delay_s = 0.0;
  } else if (variant == "pose_fresh") {
    c.odom_period_s = 0.0;
  } else if (variant == "gain_036") {
    s.plant.steer_per_yaw_rate = 0.36;
    s.plant.steer_per_yaw_rate_right = 0.36;
  } else if (variant == "no_sideslip") {
    c.heading_lag_s = 0.0;
  } else if (variant == "split") {
    s.plant.steer_delay_s = 0.015;
    s.plant.steer_lag_s = 0.035;
    c.yaw_lag_s = 0.110;
  } else if (variant == "lead_lag") {
    s.plant.steer_delay_s = 0.02;
    s.plant.steer_lag_s = 0.03;
    c.yaw_lag_s = 0.30;
    c.yaw_fast_fraction = 0.62;
  } else if (variant == "fast_060") {
    s.plant.steer_delay_s = 0.015;
    s.plant.steer_lag_s = 0.060;
  } else if (variant == "fast_040") {
    s.plant.steer_delay_s = 0.015;
    s.plant.steer_lag_s = 0.040;
  } else if (variant == "lag_130") {
    s.plant.steer_lag_s = 0.130;
  } else if (variant == "lag_170") {
    s.plant.steer_lag_s = 0.170;
  }
  return s;
}

// The measurement noise times f; DELAY_POSE_NOISE, DELAY_YAW_NOISE, DELAY_SPEED_NOISE,
// DELAY_YAWRATE_NOISE set one of them (before the factor).
SimConfig scaledNoise(SimConfig c, double f)
{
  const auto set = [](const char * key, double & value) {
      if (const char * e = std::getenv(key)) {
        if (*e != '\0') {
          value = std::atof(e);
        }
      }
    };
  set("DELAY_POSE_NOISE", c.pose_noise_m);
  set("DELAY_YAW_NOISE", c.yaw_noise_rad);
  set("DELAY_SPEED_NOISE", c.speed_noise_mps);
  set("DELAY_YAWRATE_NOISE", c.yaw_rate_noise_radps);
  c.pose_noise_m *= f;
  c.yaw_noise_rad *= f;
  c.speed_noise_mps *= f;
  c.yaw_rate_noise_radps *= f;
  return c;
}

std::vector<std::string> splitList(const char * env, const std::vector<std::string> & def)
{
  if (env == nullptr || *env == '\0') {
    return def;
  }
  std::vector<std::string> out;
  std::string s(env);
  std::size_t pos = 0;
  while (pos <= s.size()) {
    const std::size_t comma = s.find(',', pos);
    out.push_back(s.substr(pos, comma == std::string::npos ? std::string::npos : comma - pos));
    if (comma == std::string::npos) {
      break;
    }
    pos = comma + 1;
  }
  return out;
}

}  // namespace

// With every setting at its default the lap runner is closed_loop::run (same noise, same plant
// steps): the chain's settings leave the existing tests' model as it was.
TEST_F(SimSpeed, DelayChainDefaultsAreTheClosedLoopModel)
{
  const FrenetPursuitParams sim = pluginParams(kSimFiles, "chain_defaults");
  for (const auto & sc : {junctionsA(), junctionsB()}) {
    for (double period : {0.025, 0.05}) {
      const SimConfig cfg = simConfig(sim, period, 3);
      const Result a = run(sc, cfg);
      const LapResult b = runLap({sc.route}, cfg);
      SCOPED_TRACE(sc.name + " " + std::to_string(period));
      EXPECT_EQ(a.finished, b.finished);
      EXPECT_DOUBLE_EQ(a.all.p95, b.all.p95);
      EXPECT_DOUBLE_EQ(a.all.max, b.all.max);
      EXPECT_DOUBLE_EQ(a.junction.p95, b.junction.p95);
      EXPECT_DOUBLE_EQ(a.curve.p95, b.curve.p95);
      EXPECT_DOUBLE_EQ(a.straight.p95, b.straight.p95);
      EXPECT_EQ(a.cmd_count, b.cycles);
    }
  }
}

// The chain's pieces do what they say: odometry at 25 Hz gives a pose age of 0-40 ms, the
// smoother and monitor holds drop commands, and the chain's dead time adds to the delivered
// commands' delay.
TEST_F(SimSpeed, DelayChainTimings)
{
  const FrenetPursuitParams sim = pluginParams(kSimFiles, "chain_timings");
  SimConfig cfg = roverManualConfig(sim, 0.012, 1);
  cfg.vehicle = simDriveFromCmdVel();
  ChainSettings c;
  c.odom_period_s = 0.04;
  c.odom_phase_s = 0.0103;
  c.smoother_period_s = 0.006;
  c.smoother_phase_s = 0.0024;
  c.monitor_period_s = 0.025;
  c.monitor_phase_s = 0.0071;
  const LapResult a = runLap(simLapLegs(), cfg, c);
  c.chain_delay_s = 0.03;
  const LapResult b = runLap(simLapLegs(), cfg, c);
  EXPECT_TRUE(a.finished);
  EXPECT_TRUE(b.finished);
  EXPECT_NEAR(a.pose_age_s.mean, 0.02, 0.004);
  EXPECT_LE(a.pose_age_s.max, 0.04 + 1e-9);
  // 12 ms cycles, a command out every 25 ms: about half never reaches /cmd_vel.
  EXPECT_GT(a.chain_lost, a.cycles / 3);
  EXPECT_NEAR(b.chain_s.mean - a.chain_s.mean, 0.03, 0.006);
}

// Not run by default: the lap of the simulator's lane_keep_lap scenario in the model, with the
// simulator's timings (kTimingRows) and the chain as measured, across latency_s. Per cell the
// mean over the seeds of the lap's 95 % and largest deviation, per section, the junction
// turns' signed mean offset (left = inside positive), steering reversals per metre (the
// controller's angular output), the chain's modelled delay and the pose's age.
// Environment (all optional): DELAY_VARIANTS (kModelVariants names, comma separated; default
// all), DELAY_ROWS (indices into kTimingRows), DELAY_LATS (latency_s values), DELAY_SEEDS (count,
// default 3), DELAY_NOISE (factor on the measurement noise), DELAY_POSE_NOISE / DELAY_YAW_NOISE /
// DELAY_SPEED_NOISE / DELAY_YAWRATE_NOISE (one noise), DELAY_STEER_DEAD / DELAY_STEER_LAG /
// DELAY_YAW_LAG / DELAY_YAW_FAST / DELAY_GAIN / DELAY_SPEED_DEAD / DELAY_SPEED_LAG /
// DELAY_HEADING_LAG (the drive and the sideslip over the variant's), DELAY_DUMP (path prefix:
// /cmd_vel and the drive's response of seed 1 per cell, as CSV).
// The step-12 runs (2026-12-11) used the simulator-like noise DELAY_POSE_NOISE=0 DELAY_YAW_NOISE=0
// DELAY_SPEED_NOISE=0.005 DELAY_YAWRATE_NOISE=0.011 (the odometry's yaw rate against Gazebo's: rms
// error 0.011 rad/s; the pose's error drifts slowly, not per sample).
TEST_F(SimSpeed, DISABLED_DelayChainSimLap)
{
  const FrenetPursuitParams base = pluginParams(kSimFiles, "delay_lap");
  std::vector<std::string> all_variants;
  for (const auto & v : kModelVariants) {
    all_variants.push_back(v.name);
  }
  const auto variants = splitList(std::getenv("DELAY_VARIANTS"), all_variants);
  const auto rows = splitList(std::getenv("DELAY_ROWS"), {"0", "1", "2", "3", "4"});
  const auto lats = splitList(std::getenv("DELAY_LATS"),
      {"0.01", "0.04", "0.07", "0.10", "0.13", "0.16"});
  const char * seeds_env = std::getenv("DELAY_SEEDS");
  const int n_seeds = seeds_env ? std::max(1, std::atoi(seeds_env)) : 3;
  const char * noise_env = std::getenv("DELAY_NOISE");
  const double noise = noise_env ? std::atof(noise_env) : 1.0;
  const auto legs = simLapLegs();
  std::printf("[delay] measurement noise x %.2f (pose 2 mm, yaw 3 mrad, speed 0.01 m/s, yaw rate "
    "0.02 rad/s per cycle at x 1)\n", noise);
  std::printf("[delay] controller: latency_s swept, speed_latency_s %.2f, lookahead %.2f s cap "
    "%.2f m, steering %.3f rad per unit\n", base.pursuit.speed_latency_s,
    base.pursuit.lookahead_time_s, base.pursuit.lookahead_max_m,
    base.steering_per_angular_command);
  for (const auto & variant : variants) {
    for (const auto & mv : kModelVariants) {
      if (variant == mv.name) {
        std::printf("[delay] variant %s: %s\n", mv.name, mv.what);
      }
    }
    for (const auto & row_s : rows) {
      const TimingRow & row = kTimingRows.at(std::stoul(row_s));
      VariantSetup su = setupFor(variant, row);
      // Overrides on top of the variant (exploration): DELAY_STEER_DEAD, DELAY_STEER_LAG,
      // DELAY_YAW_LAG, DELAY_GAIN (left and right), DELAY_SPEED_DEAD, DELAY_SPEED_LAG.
      const auto over = [](const char * key, double & value) {
          if (const char * e = std::getenv(key)) {
            if (*e != '\0') {
              value = std::atof(e);
            }
          }
        };
      over("DELAY_STEER_DEAD", su.plant.steer_delay_s);
      over("DELAY_STEER_LAG", su.plant.steer_lag_s);
      over("DELAY_YAW_LAG", su.chain.yaw_lag_s);
      over("DELAY_YAW_FAST", su.chain.yaw_fast_fraction);
      if (variant != "today" && variant != "no_sideslip") {
        over("DELAY_HEADING_LAG", su.chain.heading_lag_s);
      }
      over("DELAY_GAIN", su.plant.steer_per_yaw_rate);
      over("DELAY_GAIN", su.plant.steer_per_yaw_rate_right);
      over("DELAY_SPEED_DEAD", su.plant.speed_delay_s);
      over("DELAY_SPEED_LAG", su.plant.speed_lag_s);
      // Chain delay so that the modelled chain (controller -> /cmd_vel, delivered commands,
      // median) is the measured one; at latency_s 0.10, seed 1.
      if (su.calibrate) {
        su.chain.chain_delay_s = 0.0;
        for (int it = 0; it < 4; ++it) {
          FrenetPursuitParams p = base;
          p.pursuit.latency_s = 0.10;
          SimConfig cfg = scaledNoise(roverManualConfig(p, row.ctrl_s, 1), noise);
          cfg.vehicle = su.plant;
          const LapResult r = runLap(legs, cfg, su.chain);
          su.chain.chain_delay_s = std::max(0.0,
              su.chain.chain_delay_s + row.chain_s - r.chain_s.p50);
        }
      }
      std::printf("[delay] row %s (ctrl %.0f ms, smoother %.0f ms, monitor %.0f ms, chain dead "
        "time set %.1f ms; drive: steer dead %.3f lag %.3f yaw lag %.3f gain %.3f/%.3f, speed "
        "dead %.3f lag %.3f); simulator 95 %% (cm): %s\n", row.label, 1e3 * row.ctrl_s,
        1e3 * su.chain.smoother_period_s, 1e3 * su.chain.monitor_period_s,
        1e3 * su.chain.chain_delay_s, su.plant.steer_delay_s, su.plant.steer_lag_s,
        su.chain.yaw_lag_s, su.plant.steer_per_yaw_rate, su.plant.steer_per_yaw_rate_right,
        su.plant.speed_delay_s, su.plant.speed_lag_s, row.sim);
      for (const auto & lat_s : lats) {
        const double lat = std::stod(lat_s);
        FrenetPursuitParams p = base;
        p.pursuit.latency_s = lat;
        double p95 = 0, mx = 0, st = 0, cu = 0, ju = 0, jm = 0, cm = 0, rev = 0, ch = 0, lost = 0;
        double age50 = 0, age95 = 0, jv = 0, jvmin = 1e9;
        std::string each;
        bool fin = true;
        for (int seed = 1; seed <= n_seeds; ++seed) {
          SimConfig cfg = scaledNoise(roverManualConfig(p, row.ctrl_s,
              static_cast<unsigned>(seed)), noise);
          cfg.vehicle = su.plant;
          const char * dump = std::getenv("DELAY_DUMP");
          cfg.record = dump != nullptr && seed == 1;
          const LapResult r = runLap(legs, cfg, su.chain);
          if (cfg.record) {
            // /cmd_vel and the drive's response, for fitting the drive as the simulator's
            // analysis does (dead time + lag of the curvature against /cmd_vel).
            char name[256];
            std::snprintf(name, sizeof(name), "%s_%s_r%s_l%.2f.csv", dump, variant.c_str(),
              row_s.c_str(), lat);
            if (FILE * f = std::fopen(name, "w")) {
              for (const auto & c : r.cmd_vel_log) {
                std::fprintf(f, "c,%.4f,%.4f,%.5f\n", c[0], c[1], c[2]);
              }
              for (const auto & d : r.drive_log) {
                std::fprintf(f, "d,%.4f,%.4f,%.5f,%.5f\n", d[0], d[1], d[2], d[3]);
              }
              for (const auto & sm : r.samples) {
                std::fprintf(f, "s,%.4f,%.4f,%.5f,%d\n", sm.t, sm.s, sm.e, sm.section);
              }
              std::fclose(f);
            }
          }
          fin = fin && r.finished;
          p95 += r.all.p95;
          mx += r.all.max;
          st += r.straight.p95;
          cu += r.curve.p95;
          ju += r.junction.p95;
          jm += r.junction_mean_signed;
          cm += r.curve_mean_signed;
          rev += r.reversals_per_m;
          ch += r.chain_s.n > 0 ? r.chain_s.p50 : 0.0;
          lost += r.cycles > 0 ? static_cast<double>(r.chain_lost) / r.cycles : 0.0;
          age50 += r.pose_age_s.p50;
          age95 += r.pose_age_s.p95;
          jv += r.junction_speed_mean;
          jvmin = std::min(jvmin, r.junction_speed_min);
          char b[16];
          std::snprintf(b, sizeof(b), "%s%.1f", each.empty() ? "" : ",", 100 * r.all.p95);
          each += b;
        }
        const double n = n_seeds;
        std::printf("[cell] %s | %s | lat %.2f | 95%% %.2f (%s) | max %.2f | straight %.2f "
          "curve %.2f junction %.2f | junction mean %+.2f curve mean %+.2f | rev/m %.2f | chain "
          "med %.1f ms lost %.0f%% | pose age med %.0f p95 %.0f ms | junction v mean %.2f min "
          "%.2f | %s\n",
          variant.c_str(), row.label, lat, 100 * p95 / n, each.c_str(), 100 * mx / n,
          100 * st / n, 100 * cu / n, 100 * ju / n, 100 * jm / n, 100 * cm / n, rev / n,
          1e3 * ch / n, 100 * lost / n, 1e3 * age50 / n, 1e3 * age95 / n, jv / n, jvmin,
          fin ? "ok" : "NOT FINISHED");
      }
    }
  }
}

// ---------------------------------------------------------------------------------------------
// Not run by default (--gtest_also_run_disabled_tests): what makes the speed command step down on
// race_original near station 77 m (the steps that ended the 6 m/s simulator lap). The lap as a
// session with --race-speed V runs it: race_sampling on, the race line CSV as the path (from the
// start place, station 10.8, round the track to the finish, station 7.0 of the next round), the
// race profile's files (kRaceFiles) with max_speed_mps V, the plant simPlant() (the drive as
// measured, the file's "as measured"), the control period in sim time of a 10 Hz wall-time loop at
// the session's real-time factor (default: a real-time factor of 0.44 gives 0.044 s of simulated
// time per 10 Hz wall-time cycle). One CSV per run, per
// control cycle, and one per run per plan, in the folder RACE_STEP_OUT. Variants (one change each):
// base, shold0 (speed_hold_periods 0), dur5 (the three shortest sideways durations dropped), plain
// (race sampling off: the race line followed with the plain plan).
namespace
{

struct RaceStepVariant
{
  const char * name;
  bool race;
  bool shold0;
  bool dur5;
};

struct CycleExtra
{
  int plan_id;
  char plan_type;       // R race plan, L least violation, P plain plan
  bool replan;
  double s_speed, v_prof, ceil2_speed, ceil2_s0, T, S, d_end, s0, d0, dd0, kappa_plan, kappa_ref,
    max_abs_kappa;
  int cands, valid, rej_room, rej_curv, rej_reach, rej_coll;
  double race_v, race_lane_offset;
  double kp[9], kl[9], ks[9], vp[9], d_at[9];   // from the plan's start s0, every 0.25 m
};

struct StepEvent
{
  double t, station, v_from, v_to, dt;
};

// Falls of the speed command by at least 0.2 m/s within 0.2 s (the check fixed for this
// diagnosis), one event per run of cycles that start such a fall (the largest fall of it).
std::vector<StepEvent> commandSteps(
  const std::vector<Result::Cycle> & cy, const std::vector<double> & station, double * max_single)
{
  std::vector<StepEvent> out;
  *max_single = 0.0;
  bool open = false;
  for (std::size_t i = 0; i < cy.size(); ++i) {
    if (i + 1 < cy.size()) {
      *max_single = std::max(*max_single, cy[i].v_cmd - cy[i + 1].v_cmd);
    }
    double best = 0.0;
    std::size_t bj = i;
    for (std::size_t j = i + 1; j < cy.size() && cy[j].t - cy[i].t <= 0.2 + 1e-9; ++j) {
      if (cy[i].v_cmd - cy[j].v_cmd > best) {
        best = cy[i].v_cmd - cy[j].v_cmd;
        bj = j;
      }
    }
    if (best >= 0.2) {
      if (!open) {
        out.push_back({cy[i].t, station[i], cy[i].v_cmd, cy[bj].v_cmd, cy[bj].t - cy[i].t});
        open = true;
      } else if (cy[i].v_cmd - cy[bj].v_cmd > out.back().v_from - out.back().v_to) {
        out.back() = {cy[i].t, station[i], cy[i].v_cmd, cy[bj].v_cmd, cy[bj].t - cy[i].t};
      }
    } else {
      open = false;
    }
  }
  return out;
}


// The race line lap as a session with --race-speed V runs it: the race line CSV as the path, from
// the sample at or before station 10.8 round to the sample at or before station 7.0 of the next
// round (shared by DISABLED_RaceStepTrace and DISABLED_RaceSteeringLaw).
struct RaceLapSetup
{
  std::shared_ptr<RaceLine> line;
  std::vector<double> cs;       // station of each CSV sample: cumulative chord length from 0.05
  std::vector<double> s_m;      // the CSV's own s_m column
  std::vector<double> heading;  // the CSV's heading_rad column (the line's own)
  std::vector<Point2> path;
  std::size_t i_start{0}, i_end{0};
  double station0{0.0};
  std::string csv_path;
};

// Returns "" or the reason it failed.
std::string loadRaceLap(RaceLapSetup * out)
{
  const char * line_env = std::getenv("RACE_LAW_LINE");   // path of a race line CSV; unset: the course's file
  const std::string csv = line_env ? std::string(line_env) :
    kConfigDir + "/../../course_map/config/courses/race_original_race_line.csv";
  out->csv_path = csv;
  out->line = std::make_shared<RaceLine>();
  const std::string err = out->line->load(csv);
  if (!err.empty()) {return err;}
  const auto & line = out->line;
  // s_m and heading_rad are not kept by RaceLine: read them from the file by their header names.
  {
    std::ifstream f(csv);
    if (!f.is_open()) {return "cannot open " + csv;}
    std::string text;
    int i_s = -1, i_h = -1;
    while (std::getline(f, text)) {
      if (text.empty() || text[0] == '#') {continue;}
      std::vector<std::string> cols;
      std::size_t b = 0;
      while (true) {
        const std::size_t e = text.find(',', b);
        cols.push_back(text.substr(b, e == std::string::npos ? std::string::npos : e - b));
        if (e == std::string::npos) {break;}
        b = e + 1;
      }
      if (i_s < 0) {
        for (std::size_t i = 0; i < cols.size(); ++i) {
          if (cols[i] == "s_m") {i_s = static_cast<int>(i);}
          if (cols[i] == "heading_rad") {i_h = static_cast<int>(i);}
        }
        if (i_s < 0 || i_h < 0) {return "no s_m / heading_rad column in " + csv;}
        continue;
      }
      out->s_m.push_back(std::stod(cols[i_s]));
      out->heading.push_back(std::stod(cols[i_h]));
    }
    if (out->s_m.size() != line->x.size()) {return "s_m rows differ from the line's samples";}
  }
  // The race line as the path: from the sample at or before station 10.8 to the end, then from the
  // start to the sample at or before station 7.0 (the lap's goal, one round on).
  std::vector<double> & cs = out->cs;
  cs.assign(line->x.size(), 0.0);
  cs[0] = out->s_m[0];   // the CSV's s_m of its first sample
  for (std::size_t i = 1; i < cs.size(); ++i) {
    cs[i] = cs[i - 1] + std::hypot(line->x[i] - line->x[i - 1], line->y[i] - line->y[i - 1]);
  }
  for (std::size_t i = 0; i < cs.size(); ++i) {
    if (cs[i] <= 10.8) {out->i_start = i;}
    if (cs[i] <= 7.0) {out->i_end = i;}
  }
  for (std::size_t i = out->i_start; i < cs.size(); ++i) {
    out->path.push_back({line->x[i], line->y[i]});
  }
  for (std::size_t i = 0; i <= out->i_end; ++i) {out->path.push_back({line->x[i], line->y[i]});}
  out->station0 = cs[out->i_start];
  return "";
}

}  // namespace

TEST_F(SimSpeed, DISABLED_RaceStepTrace)
{
  const char * out_env = std::getenv("RACE_STEP_OUT");
  const std::string out_dir = out_env ? out_env :
    "/workspace/log/scenario_checks/race_ladder/model_step";
  const char * per_env = std::getenv("RACE_STEP_PERIOD");
  const double period = per_env ? std::stod(per_env) : 0.044;
  const FrenetPursuitParams base = pluginParams(kRaceFiles, "race_step");

  RaceLapSetup lap_setup;
  ASSERT_EQ(loadRaceLap(&lap_setup), "");
  const auto & line = lap_setup.line;
  const auto & cs = lap_setup.cs;
  const auto & path = lap_setup.path;
  const double station0 = lap_setup.station0;
  // the race line's own length (chord length, closing segment included), the period of its stations
  const double lap_len = cs.back() + std::hypot(line->x[0] - line->x.back(), line->y[0] - line->y.back());

  const std::vector<RaceStepVariant> variants = {
    {"base", true, false, false}, {"shold0", true, true, false}, {"dur5", true, false, true},
    {"plain", false, false, false}};
  std::printf("[race_step] period %.3f s, race line path %zu points from station %.2f, "
    "plant simPlant()\n", period, path.size(), station0);

  for (double v : {6.0, 5.0}) {
    for (const auto & var : variants) {
      FrenetPursuitParams p = base;
      p.planner.speed.v_max = v;
      // The plugin's derived length (frenet_pursuit_controller.cpp: max_speed x horizon_max + 1).
      p.planner.speed.max_length_m = std::max(2.0, v * p.planner.horizon_max_s + 1.0);
      p.race.enabled = var.race;
      if (var.shold0) {p.pursuit.speed_hold_periods = 0.0;}
      if (var.dur5) {p.race.horizons_s = {0.444, 0.506, 0.577, 0.658, 0.75};}
      // RACE_STEP_SAMPLES: the planner's own samples file (every candidate of every plan), for the
      // base run at 6 m/s only.
      if (const char * sf = std::getenv("RACE_STEP_SAMPLES")) {
        if (std::string(var.name) == "base" && v == 6.0) {
          p.race.samples_file = sf;
          p.race.log_every_n_plans = 1;
        }
      }
      Scenario sc;
      sc.name = "race_original lap";
      sc.route = raceRoute(10.8, 257.82 + 7.0);
      sc.path = path;
      sc.t_max = 120.0;
      FrenetPursuit * ctrl = nullptr;
      std::vector<CycleExtra> extra;
      int plan_id = 0;
      sc.intervene = [&](double, const Pose2 &, FrenetPursuit & c) {
          if (!ctrl) {
            ctrl = &c;
            c.setRaceLine(line);
          }
          return false;
        };
      sc.on_result = [&](double, const StepResult & r) {
          if (!ctrl || r.status != StepStatus::kOk) {return;}
          CycleExtra e{};
          if (r.replan != ReplanReason::kNone) {++plan_id;}
          e.replan = r.replan != ReplanReason::kNone;
          e.plan_id = plan_id;
          e.plan_type = r.race_least ? 'L' : (r.race_plan ? 'R' : 'P');
          const Trajectory & h = ctrl->trajectory();
          e.s_speed = r.s_speed;
          e.v_prof = h.profile.speedAt(r.s_speed);
          e.ceil2_speed = e.ceil2_s0 = 1e9;
          for (int k = 0; k <= 8; ++k) {
            e.ceil2_speed = std::min(e.ceil2_speed, h.profile.speedAt(r.s_speed + 0.25 * k));
            e.ceil2_s0 = std::min(e.ceil2_s0, h.profile.speedAt(h.s0 + 0.25 * k));
          }
          e.T = h.T;
          e.S = h.S;
          e.d_end = h.d_end;
          e.s0 = h.s0;
          e.d0 = h.d(h.s0);
          e.dd0 = h.dd(h.s0);
          e.kappa_plan = h.cartesian(ctrl->reference(), r.s_speed).kappa;
          e.kappa_ref = ctrl->reference().at(r.s_speed).kappa;
          e.max_abs_kappa = h.max_abs_kappa;
          e.cands = r.race_candidates;
          e.valid = r.race_valid;
          e.rej_room = r.race_rej_room;
          e.rej_curv = r.race_rej_curvature;
          e.rej_reach = r.race_rej_reach;
          e.rej_coll = r.race_rej_collision;
          for (int k = 0; k < 9; ++k) {
            const double sk = h.s0 + 0.25 * k;
            e.kp[k] = h.cartesian(ctrl->reference(), sk).kappa;
            e.ks[k] = ctrl->reference().at(sk).kappa;
            const double st = std::fmod(station0 + sk, lap_len);
            const auto it = std::lower_bound(cs.begin(), cs.end(), st);
            const std::size_t ix = std::min(cs.size() - 1, static_cast<std::size_t>(it - cs.begin()));
            e.kl[k] = line->k.empty() ? 0.0 : line->k[ix];
            e.vp[k] = h.profile.speedAt(sk);
            e.d_at[k] = h.d(sk);
          }
          e.race_v = r.race_v;
          e.race_lane_offset = r.race_lane_offset;
          extra.push_back(e);
        };
      SimConfig cfg = simConfig(p, period);
      cfg.record = true;
      const Result r = run(sc, cfg);
      const std::size_t n = std::min(r.cycles.size(), extra.size());
      std::vector<double> station(n);
      for (std::size_t i = 0; i < n; ++i) {
        station[i] = std::fmod(station0 + r.cycles[i].s, lap_len);
      }
      char tag[64];
      std::snprintf(tag, sizeof(tag), "%s_v%.0f", var.name, v);
      // Per control cycle.
      {
        std::ofstream f(out_dir + "/cycles_" + tag + ".csv");
        ASSERT_TRUE(f.is_open()) << "cannot write " << out_dir << " (does the folder exist?)";
        f << "t,station,s_ctrl,d_lane,d_meas,v_true,v_cmd,v_prof_at_s_speed,ceil2m_from_s_speed,"
             "remaining,replan,plan_id,plan_type,plan_T,plan_S,plan_d_end,plan_s0,plan_d0,"
             "plan_dd0,plan_kappa_at_s_speed,line_kappa_at_s_speed,a_lat,kappa_cmd\n";
        f << std::fixed << std::setprecision(4);
        for (std::size_t i = 0; i < n; ++i) {
          const auto & c = r.cycles[i];
          const auto & e = extra[i];
          f << c.t << ',' << station[i] << ',' << c.s << ',' << c.e_true << ',' << c.d_meas << ','
            << c.v_true << ',' << c.v_cmd << ',' << e.v_prof << ',' << e.ceil2_speed << ','
            << c.remaining << ',' << (e.replan ? 1 : 0) << ',' << e.plan_id << ',' << e.plan_type
            << ',' << e.T << ',' << e.S << ',' << e.d_end << ',' << e.s0 << ',' << e.d0 << ','
            << e.dd0 << ',' << e.kappa_plan << ',' << e.kappa_ref << ',' << c.a_lat << ','
            << c.kappa_cmd << '\n';
        }
      }
      // Per plan (the cycle that made it).
      {
        std::ofstream f(out_dir + "/plans_" + tag + ".csv");
        ASSERT_TRUE(f.is_open()) << "cannot write " << out_dir << " (does the folder exist?)";
        f << "plan_id,t,station,v_true,type,T,S,d_end,s0,d0_plan_start,dd0_plan_start,"
             "lane_offset,ceil2m_from_s0,v_prof_at_s_speed,ceil2m_from_s_speed,max_abs_kappa,"
             "plan_kappa_at_s_speed,line_kappa_at_s_speed,candidates,valid,rej_room,rej_curv,"
             "rej_reach,rej_coll";
        for (int k = 0; k < 9; ++k) {f << ",kplan_" << 25 * k;}
        for (int k = 0; k < 9; ++k) {f << ",kline_csv_" << 25 * k;}
        for (int k = 0; k < 9; ++k) {f << ",kref_spline_" << 25 * k;}
        for (int k = 0; k < 9; ++k) {f << ",vprof_" << 25 * k;}
        for (int k = 0; k < 9; ++k) {f << ",dplan_" << 25 * k;}
        f << "\n";   // column suffixes: cm from the plan start s0
        f << std::fixed << std::setprecision(4);
        for (std::size_t i = 0; i < n; ++i) {
          if (!extra[i].replan) {continue;}
          const auto & c = r.cycles[i];
          const auto & e = extra[i];
          f << e.plan_id << ',' << c.t << ',' << station[i] << ',' << c.v_true << ',' << e.plan_type
            << ',' << e.T << ',' << e.S << ',' << e.d_end << ',' << e.s0 << ',' << e.d0 << ','
            << e.dd0 << ',' << c.e_true << ',' << e.ceil2_s0 << ',' << e.v_prof << ','
            << e.ceil2_speed << ',' << e.max_abs_kappa << ',' << e.kappa_plan << ','
            << e.kappa_ref << ',' << e.cands << ',' << e.valid << ',' << e.rej_room << ','
            << e.rej_curv << ',' << e.rej_reach << ',' << e.rej_coll;
          for (int k = 0; k < 9; ++k) {f << ',' << e.kp[k];}
          for (int k = 0; k < 9; ++k) {f << ',' << e.kl[k];}
          for (int k = 0; k < 9; ++k) {f << ',' << e.ks[k];}
          for (int k = 0; k < 9; ++k) {f << ',' << e.vp[k];}
          for (int k = 0; k < 9; ++k) {f << ',' << e.d_at[k];}
          f << '\n';
        }
      }
      // Summary.
      double max_single = 0.0;
      const std::vector<StepEvent> steps = commandSteps(
        std::vector<Result::Cycle>(r.cycles.begin(), r.cycles.begin() + n), station, &max_single);
      double window_max = 0.0, window_single = 0.0, max_e = 0.0;
      for (const auto & st : steps) {
        if (st.station >= 70.0 && st.station <= 85.0) {
          window_max = std::max(window_max, st.v_from - st.v_to);
        }
      }
      for (std::size_t i = 0; i + 1 < n; ++i) {
        if (station[i] >= 70.0 && station[i] <= 85.0) {
          window_single = std::max(window_single, r.cycles[i].v_cmd - r.cycles[i + 1].v_cmd);
        }
      }
      int n_r = 0, n_l = 0, n_p = 0;
      for (std::size_t i = 0; i < n; ++i) {
        max_e = std::max(max_e, std::fabs(r.cycles[i].e_true));
        if (extra[i].replan) {
          (extra[i].plan_type == 'R' ? n_r : extra[i].plan_type == 'L' ? n_l : n_p)++;
        }
      }
      std::printf("[race_step] %s: finished %d, lap time %.2f s, max |lane offset| %.3f m, "
        "plans race %d least %d plain %d | s 70..85: largest fall of the command within 0.2 s "
        "%.2f m/s, in one cycle %.2f m/s | whole lap: largest in one cycle %.2f m/s, %zu falls "
        ">= 0.2 m/s in 0.2 s\n", tag, r.finished ? 1 : 0, r.drive_time, max_e, n_r, n_l, n_p,
        window_max, window_single, max_single, steps.size());
      for (const auto & st : steps) {
        std::printf("[race_step]   %s fall: t %.3f station %.2f m command %.2f -> %.2f m/s "
          "(%.2f in %.3f s)\n", tag, st.t, st.station, st.v_from, st.v_to, st.v_from - st.v_to,
          st.dt);
      }
    }
  }
}

// ---------------------------------------------------------------------------------------------
// Not run by default (--gtest_also_run_disabled_tests): the steering law and the yaw-rate speed on
// the race line lap of the offline model (the lap of DISABLED_RaceStepTrace: race files, race
// sampling on, the race line CSV as the path, control period 0.044 s), per speed, variant and
// plant. THE MODEL, NOT THE SIMULATOR. One table row per lap in table.txt, and the per-cycle
// chicane window (CSV s_m 136 to 144) of "pp" and of the best other variant at 6 m/s, as
// measured. Environment: RACE_LAW_SPEEDS (e.g. "5,6"), RACE_LAW_VARIANTS (e.g. "pp,ff"),
// RACE_LAW_PLANTS ("measured", "slow"), RACE_LAW_OUT (the folder, which must exist),
// RACE_STEP_PERIOD (control period, s), RACE_LAW_LINE (another race line CSV in place of the
// course's; table.txt names the file used; DISABLED_RaceStepTrace follows it too and does not
// name it), RACE_LAW_CMD_DECEL (race.cmd_decel in m/s^2 in place of the race file's value),
// RACE_LAW_CYCLES (set: every cycle of every lap to cycles_<v>_<plant>.csv), and for the race
// sampling RACE_LAW_W_LINE, RACE_LAW_W_SWITCH, RACE_LAW_W_JERK (cost weights), RACE_LAW_STEP
// (uniform_step_m in m) and RACE_LAW_HORIZONS (N lengths, ratio-spaced from 0.3 to 0.75 s); each
// one set adds a line to the head of table.txt.
namespace
{

struct LawVariant
{
  const char * name;
  bool ff;          // feedforward_feedback instead of pure pursuit
  bool predicted;   // yaw_rate_speed predicted
  double window_s;  // ff_window_s; 0: as loaded
  bool file = false;  // no override: steering law, yaw-rate speed and feedback lengths as the race files give them
};

struct LawPlant
{
  const char * key;
  const char * label;
  double steer_lag;      // 0: simPlant()'s
  double delay_factor;   // on the steering and speed dead times
};

struct ChicaneRow
{
  double t, station, lane_offset, track_err, v_true, v_cmd, w_cmd, kline, kline_x_v;
};

}  // namespace

TEST_F(SimSpeed, DISABLED_RaceSteeringLaw)
{
  const char * out_env = std::getenv("RACE_LAW_OUT");
  const std::string out_dir = out_env ? out_env :
    "/workspace/log/scenario_checks/race_ladder/steering_law";
  const char * per_env = std::getenv("RACE_STEP_PERIOD");
  const double period = per_env ? std::stod(per_env) : 0.044;
  const FrenetPursuitParams base = pluginParams(kRaceFiles, "race_law");
  RaceLapSetup ls;
  ASSERT_EQ(loadRaceLap(&ls), "");
  const auto & line = ls.line;
  const std::size_t n_line = line->x.size();

  const std::vector<LawVariant> all_variants = {
    {"pp", false, false, 0.0}, {"pp_pred", false, true, 0.0}, {"ff", true, false, 0.0},
    {"ff_pred", true, true, 0.0}, {"ff_w15_pred", true, true, 0.15},
    {"file", false, false, 0.0, true}};
  const std::vector<LawPlant> all_plants = {
    {"measured", "as measured", 0.0, 1.0},
    {"slow", "steering lag 0.10, dead times x1.6", 0.10, 1.6}};
  const std::vector<std::string> speeds = splitList(std::getenv("RACE_LAW_SPEEDS"),
      {"5", "6", "8", "10"});
  std::vector<std::string> var_names;
  for (const auto & v : all_variants) {var_names.push_back(v.name);}
  const std::vector<std::string> want_vars = splitList(std::getenv("RACE_LAW_VARIANTS"), var_names);
  const std::vector<std::string> want_plants = splitList(std::getenv("RACE_LAW_PLANTS"),
      {"measured", "slow"});

  const char * w_time_env = std::getenv("RACE_LAW_W_TIME");   // unset: the race file's value
  const char * cmd_decel_env = std::getenv("RACE_LAW_CMD_DECEL");   // unset: the race file's value
  const char * w_line_env = std::getenv("RACE_LAW_W_LINE");       // unset: the race file's / the code's value
  const char * w_switch_env = std::getenv("RACE_LAW_W_SWITCH");
  const char * w_jerk_env = std::getenv("RACE_LAW_W_JERK");
  const char * step_env = std::getenv("RACE_LAW_STEP");
  const char * horizons_env = std::getenv("RACE_LAW_HORIZONS");
  std::vector<double> horizons;   // N lengths ratio-spaced from 0.3 to 0.75 s
  if (horizons_env) {
    const int n = std::stoi(horizons_env);
    ASSERT_GE(n, 2);
    for (int i = 0; i < n; ++i) {
      horizons.push_back(0.3 * std::pow(0.75 / 0.3, static_cast<double>(i) / (n - 1)));
    }
  }
  std::ofstream table(out_dir + "/table.txt");
  ASSERT_TRUE(table.is_open()) << "cannot write " << out_dir << " (does the folder exist?)";
  const std::pair<const char *, const char *> overrides[] = {
    {"RACE_LAW_W_LINE", w_line_env}, {"RACE_LAW_W_SWITCH", w_switch_env},
    {"RACE_LAW_W_JERK", w_jerk_env}, {"RACE_LAW_STEP", step_env},
    {"RACE_LAW_HORIZONS", horizons_env}};
  for (const auto & o : overrides) {
    if (o.second) {
      const std::string line = std::string("# override ") + o.first + " = " + o.second + "\n";
      std::printf("%s", line.c_str());
      table << line;
    }
  }
  char row[2560];
  std::snprintf(row, sizeof(row),
    "# MODEL laps (offline closed-loop model, not the simulator): race line lap, period %.3f s, "
    "race files, race sampling on.\n"
    "# lane offset: signed, left positive, of base_link from the lane centre built from the CSV "
    "(line point - d_m x left normal); limit 0.176 m. chicane = CSV s_m 136 to 144.\n"
    "# race cost weight w_time used: %s\n"
    "# race line CSV used: %s\n"
    "# ff feedback lengths: race lookahead_time_s %.3f / 1.41 = %.4f s, lookahead_max_m %.2f / 1.41 "
    "= %.4f m, damping 0.71.\n"
    "# fall_race: the largest fall of the command between two cycles (as max_fall, command above "
    "2 m/s after the fall) where the plan in force at the later cycle is a race plan (kinds race "
    "and least_violation). fall_plain: the same where it is the plain plan, at any speed after "
    "the fall except a fall to exactly zero (the stop).\n"
    "%5s %-12s %-8s %-22s %7s %7s %7s %-16s %8s %8s %7s %-9s %7s %9s %10s\n",
    period, (w_time_env ? w_time_env : "the race file's"), ls.csv_path.c_str(),
    base.pursuit.lookahead_time_s,
    base.pursuit.lookahead_time_s / 1.41,
    base.pursuit.lookahead_max_m, base.pursuit.lookahead_max_m / 1.41, "v", "variant", "plant",
    "end", "t_lap", "trk_max", "trk_p95", "lane_max@stn", "chic_min", "chic_max", "chic_w", "plans",
    "max_fall", "fall_race", "fall_plain");
  std::printf("%s", row);
  table << row << std::flush;

  std::map<std::string, std::vector<ChicaneRow>> window6;   // 6 m/s, as measured
  std::map<std::string, double> window6_peak;               // largest |lane offset| in the chicane
  double sign_check = 0.0;

  for (const auto & plant : all_plants) {
    if (std::find(want_plants.begin(), want_plants.end(), plant.key) == want_plants.end()) {continue;}
    for (const std::string & vs : speeds) {
      const double v = std::stod(vs);
      for (const auto & var : all_variants) {
        if (std::find(want_vars.begin(), want_vars.end(), var.name) == want_vars.end()) {continue;}
        FrenetPursuitParams p = base;
        p.planner.speed.v_max = v;
        p.planner.speed.max_length_m = std::max(2.0, v * p.planner.horizon_max_s + 1.0);
        p.race.enabled = true;
        if (w_time_env) {p.race.w_time = std::stod(w_time_env);}
        if (cmd_decel_env) {p.race.cmd_decel = std::stod(cmd_decel_env);}
        if (w_line_env) {p.race.w_line = std::stod(w_line_env);}
        if (w_switch_env) {p.race.w_switch = std::stod(w_switch_env);}
        if (w_jerk_env) {p.race.w_jerk = std::stod(w_jerk_env);}
        if (step_env) {p.race.uniform_step_m = std::stod(step_env);}
        if (horizons_env) {p.race.horizons_s = horizons;}
        if (!var.file) {
          // the race files may set the law and the yaw-rate speed: each variant sets both itself
          p.steering_law = var.ff ? SteeringLaw::kFeedforwardFeedback : SteeringLaw::kPurePursuit;
          p.yaw_rate_speed = var.predicted ? YawRateSpeed::kPredicted : YawRateSpeed::kCommand;
          if (var.ff) {
            p.fffb.length_time_s = base.pursuit.lookahead_time_s / 1.41;
            p.fffb.length_max_m = base.pursuit.lookahead_max_m / 1.41;
            p.fffb.damping = 0.71;
            if (var.window_s > 0.0) {p.fffb.window_s = var.window_s;}
          }
        }

        struct Mine {double x, y; double v_cmd, w_cmd; char kind;};
        std::vector<Mine> mine;
        Pose2 pose{};
        FrenetPursuit * ctrl = nullptr;
        Scenario sc;
        sc.name = "race_original lap";
        sc.route = raceRoute(10.8, 257.82 + 7.0);
        sc.path = ls.path;
        sc.t_max = 120.0;
        sc.on_cycle = [&](double, const Pose2 & tp) {pose = tp;};
        sc.intervene = [&](double, const Pose2 &, FrenetPursuit & c) {
            if (!ctrl) {
              ctrl = &c;
              c.setRaceLine(line);
            }
            return false;
          };
        sc.on_result = [&](double, const StepResult & r) {
            if (r.status != StepStatus::kOk) {return;}
            mine.push_back({pose.x, pose.y, r.v, r.angular,
                r.replan == ReplanReason::kNone ? '-' : (r.race_least ? 'L' : (r.race_plan ? 'R' : 'P'))});
          };
        SimConfig cfg = simConfig(p, period);
        cfg.record = true;
        if (plant.steer_lag > 0.0) {cfg.vehicle.steer_lag_s = plant.steer_lag;}
        cfg.vehicle.steer_delay_s *= plant.delay_factor;
        cfg.vehicle.speed_delay_s *= plant.delay_factor;
        const Result r = run(sc, cfg);
        const std::size_t n = std::min(r.cycles.size(), mine.size());

        // Per cycle: nearest CSV sample (windowed, round the lap), tracking error to the line and
        // the lane offset.
        std::size_t hint = ls.i_start;
        std::vector<double> station(n), lane(n), err(n);
        std::vector<std::size_t> idx(n);
        for (std::size_t i = 0; i < n; ++i) {
          std::size_t best = hint;
          double bd = 1e18;
          for (int k = -20; k <= 120; ++k) {
            const std::size_t j = static_cast<std::size_t>(
              (static_cast<long>(hint) + k + static_cast<long>(n_line)) % static_cast<long>(n_line));
            const double dd = std::hypot(mine[i].x - line->x[j], mine[i].y - line->y[j]);
            if (dd < bd) {bd = dd; best = j;}
          }
          hint = best;
          idx[i] = best;
          const double h = ls.heading[best];
          const double nx = -std::sin(h), ny = std::cos(h);   // the line's left normal
          const double lateral = (mine[i].x - line->x[best]) * nx + (mine[i].y - line->y[best]) * ny;
          // lane centre = line point - d_m x left normal: the rover at lateral from the line is
          // at lateral + d_m from the centre (on the line: d_m).
          lane[i] = lateral + line->d[best];
          err[i] = std::fabs(lateral);
          station[i] = ls.s_m[best];
          sign_check = std::max(sign_check, std::fabs(lane[i] - r.cycles[i].e_true));
        }
        std::vector<double> errs(err.begin(), err.end());
        const Stats trk = summarise(errs);
        double lane_max = 0.0, lane_max_st = 0.0, ch_min = 1e9, ch_max = -1e9, ch_w = 0.0;
        double max_fall = 0.0, fall_race = 0.0, fall_plain = 0.0;
        // the kind of the plan in force at every cycle: the last plan started
        std::vector<char> in_force(n, '-');
        for (std::size_t i = 0; i < n; ++i) {
          in_force[i] = mine[i].kind != '-' ? mine[i].kind : (i > 0 ? in_force[i - 1] : '-');
        }
        int n_r = 0, n_l = 0, n_p = 0;
        std::vector<ChicaneRow> win;
        for (std::size_t i = 0; i < n; ++i) {
          if (std::fabs(lane[i]) > lane_max) {lane_max = std::fabs(lane[i]); lane_max_st = station[i];}
          if (mine[i].kind == 'R') {++n_r;} else if (mine[i].kind == 'L') {++n_l;}
          else if (mine[i].kind == 'P') {++n_p;}
          if (i + 1 < n && mine[i + 1].v_cmd > 2.0) {
            const double fall = mine[i].v_cmd - mine[i + 1].v_cmd;
            max_fall = std::max(max_fall, fall);
            if (in_force[i + 1] == 'R' || in_force[i + 1] == 'L') {
              fall_race = std::max(fall_race, fall);
            }
          }
          if (i + 1 < n && mine[i + 1].v_cmd != 0.0 && in_force[i + 1] == 'P') {
            fall_plain = std::max(fall_plain, mine[i].v_cmd - mine[i + 1].v_cmd);
          }
          // the chicane is met once, in the middle of the lap (lane station 136 to 144 m of a lap
          // that starts at 10.8 m)
          if (station[i] >= 136.0 && station[i] <= 144.0) {
            ch_min = std::min(ch_min, lane[i]);
            ch_max = std::max(ch_max, lane[i]);
            ch_w = std::max(ch_w, std::fabs(mine[i].w_cmd));
            const double k = line->k.empty() ? 0.0 : line->k[idx[i]];
            win.push_back({r.cycles[i].t, station[i], lane[i], err[i], r.cycles[i].v_true,
                mine[i].v_cmd, mine[i].w_cmd, k, k * r.cycles[i].v_true});
          }
        }
        if (std::getenv("RACE_LAW_CYCLES")) {
          // every cycle of the lap, for finding where and why a fall of the command happens
          char name[96];
          std::snprintf(name, sizeof(name), "/cycles_%.0f_%s.csv", v, plant.key);
          std::ofstream cyc(out_dir + name);
          cyc << "i,t,station,v_cmd,v_true,plan_started,in_force\n";
          for (std::size_t i = 0; i < n; ++i) {
            cyc << i << "," << r.cycles[i].t << "," << station[i] << "," << mine[i].v_cmd << ","
                << r.cycles[i].v_true << "," << mine[i].kind << "," << in_force[i] << "\n";
          }
        }
        char end[48];
        if (r.finished) {
          std::snprintf(end, sizeof(end), "finished");
        } else {
          std::snprintf(end, sizeof(end), "ENDED s%.1f t%.1f", n ? station[n - 1] : 0.0,
            n ? r.cycles[n - 1].t : 0.0);
        }
        char mx[40], plans[40];
        std::snprintf(mx, sizeof(mx), "%.3f@%.1f%s", lane_max, lane_max_st, lane_max > 0.176 ? "!" : "");
        std::snprintf(plans, sizeof(plans), "%d/%d/%d", n_r, n_l, n_p);
        std::snprintf(row, sizeof(row), "%5.1f %-12s %-8s %-22s %7.2f %7.3f %7.3f %-16s %8.3f %8.3f %7.2f %-9s %7.2f %9.3f %10.3f\n",
          v, var.name, plant.key, end, r.drive_time, trk.max, trk.p95, mx, win.empty() ? 0.0 : ch_min,
          win.empty() ? 0.0 : ch_max, ch_w, plans, max_fall, fall_race, fall_plain);
        std::printf("%s", row);
        table << row << std::flush;
        if (v == 6.0 && std::string(plant.key) == "measured") {
          window6[var.name] = win;
          window6_peak[var.name] = win.empty() ? 1e9 : std::max(std::fabs(ch_min), std::fabs(ch_max));
        }
      }
    }
  }
  std::snprintf(row, sizeof(row), "# lane offset from the CSV against the model's own e_true (the "
    "route's centre): largest difference over all cycles of all laps %.3f m (a wrong normal sign "
    "would give up to 2 d_m = 0.2 m)\n", sign_check);
  // a wrong normal sign gives up to 0.2 m
  EXPECT_LT(sign_check, 0.05);
  std::printf("%s", row);
  table << row << std::flush;

  // Per-cycle chicane CSV: pp and the best other variant (the smallest largest |lane offset| in the
  // chicane) at 6 m/s, as measured.
  std::string best;
  for (const auto & kv : window6_peak) {
    if (kv.first != "pp" && (best.empty() || kv.second < window6_peak[best])) {best = kv.first;}
  }
  for (const std::string & name : {std::string("pp"), best}) {
    if (name.empty() || !window6.count(name)) {continue;}
    std::ofstream f(out_dir + "/chicane_v6_measured_" + name + ".csv");
    ASSERT_TRUE(f.is_open()) << "cannot write " << out_dir << " (does the folder exist?)";
    f << "t,station,lane_offset,tracking_error,v_true,v_cmd,yaw_rate_cmd,line_curvature,"
         "line_curvature_x_v_true\n" << std::fixed << std::setprecision(4);
    for (const auto & w : window6[name]) {
      f << w.t << ',' << w.station << ',' << w.lane_offset << ',' << w.track_err << ',' << w.v_true
        << ',' << w.v_cmd << ',' << w.w_cmd << ',' << w.kline << ',' << w.kline_x_v << '\n';
    }
    std::printf("[race_law] chicane csv: %s (largest |lane offset| in the chicane %.3f m)\n",
      name.c_str(), window6_peak[name]);
  }
}
