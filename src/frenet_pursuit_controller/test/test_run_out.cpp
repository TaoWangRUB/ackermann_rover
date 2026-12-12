// The run-out watch in the closed loop (openspec change add-crossing-object-stop, task 3.3): the
// two crossing scenarios of the simulator (driving_scenarios crossing_box_nearside and
// crossing_box_behind_parked) at the simulator's speed profile, with the command chain and the
// camera model.
//
// The route: from the place check_one_b on the east half circle (course (4.11, -1.50), heading
// 47 deg) round it, along the top straight (y 2.20, heading west) to the middle of the west half
// circle (13.56 m), as the scenarios' route. The walker (a 0.10 m box) starts when the rover has
// driven the scenario's trigger distance and walks to y 1.40 at 0.15 m/s; behind_parked has the
// van (0.50 x 0.20 m) in bay P1 that hides it.
//
// The controller: the files a simulator session loads (sim_speed_params.hpp), with the yaw-rate
// output of drive mode speed_rate; the plant: PX4's Rover Speed Rate as measured (simPlant). The
// chain (delay_chain.hpp): odometry at 25 Hz, the velocity smoother at 20 Hz of wall time (half
// the control period of sim time) with its limits (6.0 m/s^2: 0.30 m/s per tick); simPlant's
// dead times were measured from the controller's output, so they are cut here by the smoother's
// mean hold (half its period), which the chain now models. The collision monitor is not modelled.
// The costmap: the camera model's (30 Hz scans, marks up to 2.5 m, an update every second control
// cycle: 5 Hz of wall time beside the 10 Hz loop) with ray-tracing clearing as Nav2's obstacle
// layer does it (clearing: True, raytrace_max_range 3.0 m): the cells a moving box leaves are
// cleared once a ray passes through them, as in the simulator; a ray without a return clears up
// to that range (the hall's walls give the simulator's scan a return there). The blind-zone hold
// layer of the stack is not modelled. The watch runs as in the plugin: per control cycle the
// reference ahead (the controller's own reference line, built from the same path), the scans
// since the last cycle, then its lines join the collision test.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>
#include <vector>

#include "camera_model.hpp"
#include "closed_loop.hpp"
#include "delay_chain.hpp"
#include "frenet_pursuit_controller/run_out_watch.hpp"
#include "obstacles.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sim_speed_params.hpp"

using namespace closed_loop;  // NOLINT

namespace
{

constexpr double kLaneY = 2.20;   // the top straight's lane centre (forward lane, heading west)

std::vector<hall::Piece> crossingRoute()
{
  const double k = 1.0 / 2.2;
  const double th0 = 47.0 * M_PI / 180.0;
  return {
    hall::Piece{"east half circle from check_one_b", false, {
        {true, 2.5 + 2.2 * std::sin(th0), -2.2 * std::cos(th0), th0, (M_PI - th0) * 2.2, k},
        {false, 2.5, 2.2, M_PI, 0.6, 0.0}}},
    hall::pieces().at("loop/F3"),
    hall::Piece{"loop/F4 to the west half circle's middle", false, {
        {false, 0.1, 2.2, M_PI, 2.6, 0.0},
        {true, -2.5, 2.2, M_PI, 2.2 * M_PI / 2.0, k}}},
  };
}

struct Crossing
{
  std::string name;
  double trigger_m{0.0};            ///< the rover's driven distance at the walker's start
  double walker_x{0.0};
  double walker_y{0.0};
  std::vector<obstacles::Rect> standing;
  bool walks{true};
};

Crossing nearside()
{
  return {"nearside", 4.40, -0.50, 2.62, {}, true};
}

Crossing behindParked()
{
  return {"behind parked", 5.07, -0.595, 2.56, {obstacles::box(-0.275, 2.56, 0.0, 0.50, 0.20)},
    true};
}

struct Out
{
  bool finished{false};
  bool started{false};
  double t0{-1.0};              ///< the walker's start
  // Times after t0; distances along the lane from base_link to the walker's centre.
  double t_line{-1.0};
  double line_dist{0.0};
  double line_gap{0.0};
  double t_band{-1.0};          ///< the walker's near face enters the band (0.137 m)
  double band_dist{0.0};
  double t_cmd_brake{-1.0};     ///< the speed command first falls below 1.95 m/s after t0
  double cmd_brake_dist{0.0};
  double t_brake{-1.0};         ///< the true speed first falls below 1.85 m/s after 1.95
  double brake_dist{0.0};
  double brake_face{0.0};       ///< the walker's near face from the lane centre then
  double v_top{0.0};
  double min_body{1e9};         ///< the judge's clearance: the rover's outline to the walker
  double t_min_body{-1.0};
  double v_min_body{0.0};
  double t_stand{-1.0};         ///< the first standstill (true speed below 0.01) after t0
  double stand_body{1e9};
  double t_drive_on{-1.0};      ///< then the true speed above 0.1 again
  double walker_face_drive_on{0.0};  ///< the walker's far face from the lane centre then
  int lines_set{0};
  double max_approach_standing{-1e9};   ///< the largest approach before the walker starts
  double min_standing_body{1e9};        ///< the outline to the standing boxes
  LapResult lap;
};

SimConfig chainConfig(double period, unsigned seed)
{
  SimConfig c;
  c.seed = seed;
  c.control_rate_hz = 1.0 / period;
  c.vehicle = simPlant();
  const double hold = 0.5 * (0.5 * period);
  c.vehicle.speed_delay_s = std::max(0.0, c.vehicle.speed_delay_s - hold);
  c.vehicle.steer_delay_s = std::max(0.0, c.vehicle.steer_delay_s - hold);
  static const FrenetPursuitParams files = pluginParams(kSimFiles, "run_out");
  c.controller = simController(files);
  return c;
}

ChainSettings simChain(double period)
{
  ChainSettings ch;
  ch.odom_period_s = 0.04;
  ch.smoother_period_s = 0.5 * period;
  ch.smoother_max_dv = 6.0 * 0.05;
  ch.smoother_max_du = 3.2 * 0.05;
  ch.smoother_max_u = 2.0;
  return ch;
}

/// scan_latency_s: a scan reaches the costmap and the watch this long (sim time) after it was
/// taken (its stamp stays the time it was taken); costmap_latency_s: the costmap's marks only.
Out runCrossing(
  const Crossing & sc, bool watch_on, double period, unsigned seed, double scan_latency_s = 0.0,
  double costmap_latency_s = 0.0)
{
  Out out;
  const auto route = crossingRoute();
  const SimConfig cfg = chainConfig(period, seed);
  ReferenceLine ref;
  ref.build(hall::routePath(route), cfg.controller.reference);
  camera::CameraParams cp;
  cp.clear_by_rays = true;
  // RUN_OUT_SCAN_HZ: another scan rate (sim time) for runs by hand (the simulator delivered 17-23
  // scans per sim second on 2026-12-12, not the camera's 30).
  if (const char * hz = std::getenv("RUN_OUT_SCAN_HZ")) {
    cp.scan_period_s = 1.0 / std::atof(hz);
  }
  auto cam = std::make_shared<camera::CameraModel>(cp);
  auto watch = std::make_shared<RunOutWatch>();
  const obstacles::Footprint fp = obstacles::footprint();
  const auto walkerAt = [&sc, &out](double t) {
      double y = sc.walker_y;
      if (sc.walks && out.started) {
        y = std::max(1.40, sc.walker_y - 0.15 * (t - out.t0));
      }
      return obstacles::box(sc.walker_x, y, 0.0, 0.10, 0.10);
    };
  const auto present = [&](double t) {
      std::vector<obstacles::Rect> b = sc.standing;
      b.push_back(walkerAt(t));
      return b;
    };
  // Scans taken and not yet delivered (scan_latency_s): time, base_link, the boxes then.
  struct Taken
  {
    double t;
    Pose2 base;
    std::vector<obstacles::Rect> boxes;
  };
  std::vector<Taken> taken;
  double next_scan = 0.0;
  // The costmap's own lag (costmap_latency_s): a second camera whose costmap marks the scans
  // that much later.
  auto late = std::make_shared<camera::CameraModel>(cp);
  std::vector<Taken> taken_late;
  double driven = 0.0;
  Pose2 last{0.0, 0.0, 0.0};
  bool have_last = false;
  int cycles = 0;
  double s_hint = -1.0;

  LapHooks hooks;
  const auto costmapOf = [&]() -> const obstacles::Grid & {
      return costmap_latency_s > 0.0 ? late->costmap() : cam->costmap();
    };
  hooks.collides = [&](double x, double y, double yaw) {
      return costmapOf().footprintHits(x, y, yaw) ||
             (watch_on && watch->touches(camera::footprintPolygon(x, y, yaw)));
    };
  hooks.on_cycle = [&](double t, const Pose2 & truth, const Pose2 & meas, double v_meas) {
      (void)truth;
      if (cycles++ % 2 == 0) {
        cam->updateCostmap();
        late->updateCostmap();
      }
      // The watch as the plugin runs it (always run: with it off its lines are only counted).
      const auto pr = s_hint < 0.0 ? ref.project(meas.x, meas.y, ref.sMin(), 2.0) :
        ref.project(meas.x, meas.y, s_hint - 0.3, s_hint + 1.0);
      s_hint = pr.s;
      RunOutCycle c;
      c.reference = runOutReference(ref, pr.s, pr.s + 3.0, 0.05, 0.0, 0.0, 0.0);
      c.s_base = pr.s;
      c.v = v_meas;
      c.v_min = cfg.controller.planner.speed.v_min;
      c.front = fp.front;
      c.rear = fp.rear;
      c.half_width = fp.half_width;
      watch->beginCycle(c);
      for (const auto & q : cam->queued()) {
        watch->addScan(q.t, q.sensor.x, q.sensor.y, q.sensor.yaw, q.rays);
      }
      cam->updateSeen();
      const RunOutEvents ev = watch->evaluate(t);
      if (!out.started) {
        out.max_approach_standing = std::max(out.max_approach_standing, ev.max_approach_mps);
      }
      for (const auto & l : ev.set) {
        ++out.lines_set;
        if (out.started && out.t_line < 0.0) {
          const obstacles::Rect w = walkerAt(t);
          out.t_line = t - out.t0;
          out.line_dist = meas.x - w.cx;
          out.line_gap = l.gap_m;
        }
      }
    };
  Pose2 last_true{0.0, 0.0, 0.0};
  double v_cmd_top = 0.0;
  hooks.on_result = [&](double t, const StepResult & r) {
      if (!out.started) {
        return;
      }
      v_cmd_top = std::max(v_cmd_top, r.v);
      if (out.t_cmd_brake < 0.0 && v_cmd_top >= 1.99 && r.v < 1.95) {
        out.t_cmd_brake = t - out.t0;
        out.cmd_brake_dist = last_true.x - walkerAt(t).cx;
      }
    };
  hooks.on_sample = [&](double t, const Pose2 & p, double v) {
      last_true = p;
      if (have_last) {
        driven += std::hypot(p.x - last.x, p.y - last.y);
      }
      last = p;
      have_last = true;
      if (!out.started && sc.walks && driven >= sc.trigger_m) {
        out.started = true;
        out.t0 = t;
      }
      if (t >= next_scan - 1e-9) {
        next_scan += cp.scan_period_s;
        taken.push_back({t, p, present(t)});
        taken_late.push_back({t, p, present(t)});
      }
      while (!taken.empty() && taken.front().t + scan_latency_s <= t + 1e-9) {
        cam->scan(taken.front().t, taken.front().base, taken.front().boxes);
        taken.erase(taken.begin());
      }
      while (!taken_late.empty() &&
        taken_late.front().t + scan_latency_s + costmap_latency_s <= t + 1e-9)
      {
        late->scan(taken_late.front().t, taken_late.front().base, taken_late.front().boxes);
        late->updateSeen();
        taken_late.erase(taken_late.begin());
      }
      const obstacles::Rect w = walkerAt(t);
      const obstacles::Rect body = obstacles::body(p);
      for (const auto & b : sc.standing) {
        out.min_standing_body = std::min(out.min_standing_body, obstacles::distance(body, b));
      }
      if (!out.started) {
        return;
      }
      const double rel = t - out.t0;
      const double face = w.cy - w.hw - kLaneY;
      if (out.t_band < 0.0 && face <= fp.half_width) {
        out.t_band = rel;
        out.band_dist = p.x - w.cx;
      }
      out.v_top = std::max(out.v_top, v);
      if (out.t_brake < 0.0 && out.v_top >= 1.95 && v < 1.85) {
        out.t_brake = rel;
        out.brake_dist = p.x - w.cx;
        out.brake_face = face;
      }
      const double c = obstacles::distance(body, w);
      if (c < out.min_body) {
        out.min_body = c;
        out.t_min_body = rel;
        out.v_min_body = v;
      }
      if (out.t_brake >= 0.0 && out.t_stand < 0.0 && v < 0.01) {
        out.t_stand = rel;
        out.stand_body = c;
      }
      if (out.t_stand >= 0.0 && out.t_drive_on < 0.0 && v > 0.1) {
        out.t_drive_on = rel;
        out.walker_face_drive_on = w.cy + w.hw - kLaneY;
      }
    };
  out.lap = runLap({route}, cfg, simChain(period), 60.0, LapStart(), hooks);
  out.finished = out.lap.finished;
  return out;
}

std::string num(double v, const char * fmt = "%5.2f")
{
  if (v < -0.5) {
    return "  -  ";
  }
  char b[32];
  std::snprintf(b, sizeof(b), fmt, v);
  return b;
}

void print(const std::string & label, const Out & o)
{
  std::printf("[run-out %s] %s | line t0+%s s at %s m (gap %.3f) | band entry t0+%s s at %.2f m "
    "| command below 1.95 t0+%s s at %.2f m | speed below 1.85 t0+%s s at %.2f m, face %+.3f m, "
    "top %.2f m/s | closest t0+%s s: outline "
    "%+.3f m at %.2f m/s | standing t0+%s s, outline %.3f m | drive on t0+%s s (walker's far face "
    "%+.2f m) | lines %d | largest approach before the walker %+.3f m/s\n", label.c_str(),
    o.finished ? "goal" : "NO GOAL", num(o.t_line).c_str(), num(o.line_dist).c_str(), o.line_gap,
    num(o.t_band).c_str(), o.band_dist, num(o.t_cmd_brake).c_str(), o.cmd_brake_dist,
    num(o.t_brake).c_str(), o.brake_dist, o.brake_face,
    o.v_top, num(o.t_min_body).c_str(), o.min_body, o.v_min_body, num(o.t_stand).c_str(),
    o.stand_body, num(o.t_drive_on).c_str(), o.walker_face_drive_on, o.lines_set,
    o.max_approach_standing);
}

const double kPeriods[] = {0.025, 0.037, 0.05, 0.1};

class RunOutClosedLoop : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
};

}  // namespace

// The walker crosses (both scenarios), 2.0 m/s, at control periods of real-time factors 0.25 to 1
// and three seeds, with the scans reaching the stack at once and 0.2 s after they were taken. The
// 0.2 s: with it the model without the watch brakes as the simulator did in round 6 (the speed
// below 1.85 m/s with base_link 0.35-0.50 m before the walker, its near face 0.09-0.10 m from the
// lane centre, t0 + 1.79-1.87 s; simulator 0.32-0.48 m, 0.09-0.10 m, t0 + 1.80-1.90 s) and touches
// it; with the scans at once it brakes 0.3 m earlier (DISABLED_LatencySweep). With the watch: a
// line before the walker is in the band, no contact, at least the scenarios' 0.05 m
// (min_clearance_m) between the outline and the walker, and the goal reached after the walker has
// crossed. Without it: printed, not held.
TEST_F(RunOutClosedLoop, CrossingWalkerIsStoppedFor)
{
  for (const Crossing & sc : {nearside(), behindParked()}) {
    for (const double latency : {0.0, 0.2}) {
      for (const double period : kPeriods) {
        for (const unsigned seed : {1u, 2u, 3u}) {
          char label[96];
          std::snprintf(label, sizeof(label), "%s, scan latency %.1f s, period %.3f s, seed %u",
            sc.name.c_str(), latency, period, seed);
          const Out off = runCrossing(sc, false, period, seed, latency);
          print(std::string(label) + ", watch off", off);
          const Out on = runCrossing(sc, true, period, seed, latency);
          print(std::string(label) + ", watch on ", on);
          SCOPED_TRACE(label);
          EXPECT_TRUE(on.finished);
          ASSERT_GE(on.t_line, 0.0);
          EXPECT_LT(on.t_line, on.t_band);
          EXPECT_GE(on.min_body, 0.05);
          EXPECT_GE(on.t_drive_on, 0.0);
        }
      }
    }
  }
}

// The same route past the standing van in bay P1 and a box beside the east half circle (outside
// the curve, its face 0.26 m from the lane centre), no walker: no line, and the lap's numbers the
// same as with the watch off.
TEST_F(RunOutClosedLoop, StandingBoxesGiveNoLineAndTheSameLap)
{
  Crossing sc = behindParked();
  sc.walks = false;
  sc.walker_x = 50.0;   // out of the way
  sc.standing.push_back(obstacles::box(2.5 + 2.2 * std::cos(0.3) + 0.36 * std::cos(0.3),
    2.2 * std::sin(0.3) + 0.36 * std::sin(0.3), 0.3 + M_PI / 2.0, 0.50, 0.20));
  for (const double period : kPeriods) {
    for (const unsigned seed : {1u, 2u}) {
      char label[96];
      std::snprintf(label, sizeof(label), "standing boxes, period %.3f s, seed %u", period, seed);
      const Out off = runCrossing(sc, false, period, seed);
      const Out on = runCrossing(sc, true, period, seed);
      std::printf("[run-out %s] watch off: %s, lane max %.1f cm, drive %.2f m | watch on: %s, lane "
        "max %.1f cm, drive %.2f m, lines %d, largest approach %+.3f m/s, outline to the boxes "
        "%.3f m\n", label, off.finished ? "goal" : "NO GOAL", 100 * off.lap.all.max,
        off.lap.driven_m, on.finished ? "goal" : "NO GOAL", 100 * on.lap.all.max,
        on.lap.driven_m, on.lines_set, on.max_approach_standing, on.min_standing_body);
      SCOPED_TRACE(label);
      EXPECT_TRUE(on.finished);
      EXPECT_EQ(on.lines_set, 0);
      EXPECT_EQ(on.lap.all.max, off.lap.all.max);
      EXPECT_EQ(on.lap.driven_m, off.lap.driven_m);
      EXPECT_EQ(on.lap.stop_along, off.lap.stop_along);
    }
  }
}

// Not run by default: the crossing with the scans (and, apart, the costmap's marks) reaching the
// stack later than taken, for the comparison with the simulator (round 6: braking only with
// base_link 0.3-0.5 m before the walker, the speed falling 0.25-0.35 s after the band entry).
// RUN_OUT_LATENCIES: scan latencies (s, comma separated, default 0,0.1,0.2,0.3);
// RUN_OUT_COSTMAP_LATENCY: the costmap's own (s, default 0).
TEST_F(RunOutClosedLoop, DISABLED_LatencySweep)
{
  std::vector<double> lat = {0.0, 0.1, 0.2, 0.3};
  if (const char * e = std::getenv("RUN_OUT_LATENCIES")) {
    lat.clear();
    std::string str(e);
    std::size_t pos = 0;
    while (pos < str.size()) {
      const std::size_t c = str.find(',', pos);
      lat.push_back(std::atof(str.substr(pos, c - pos).c_str()));
      pos = c == std::string::npos ? str.size() : c + 1;
    }
  }
  const double cm = std::getenv("RUN_OUT_COSTMAP_LATENCY") ?
    std::atof(std::getenv("RUN_OUT_COSTMAP_LATENCY")) : 0.0;
  for (const Crossing & sc : {nearside(), behindParked()}) {
    for (const double l : lat) {
      for (const double period : {0.037, 0.05}) {
        for (const unsigned seed : {1u, 2u}) {
          char label[128];
          std::snprintf(label, sizeof(label), "%s, scan latency %.2f s, costmap %.2f s, period "
            "%.3f s, seed %u", sc.name.c_str(), l, cm, period, seed);
          print(std::string(label) + ", watch off", runCrossing(sc, false, period, seed, l, cm));
          print(std::string(label) + ", watch on ", runCrossing(sc, true, period, seed, l, cm));
        }
      }
    }
  }
}
