// The run-out watch alone (run_out_watch.hpp; openspec change add-crossing-object-stop, task 2.2):
// the rover moves along the lane centre at a fixed speed, the camera model (camera_model.hpp)
// casts its rays against the boxes present every 1/30 s, and every control period the watch gets
// the cycle's reference, the scans since the last cycle and is asked for its lines. The costmap's
// frame is the course frame unless a case moves the reference (a correction of the localisation).
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>
#include <random>
#include <vector>

#include "camera_model.hpp"
#include "frenet_pursuit_controller/run_out_watch.hpp"
#include "hall_routes.hpp"
#include "obstacles.hpp"

using frenet_pursuit_controller::Point2;
using frenet_pursuit_controller::Pose2;
using frenet_pursuit_controller::ReferenceLine;
using frenet_pursuit_controller::ReferenceLineParams;
using frenet_pursuit_controller::RunOutCycle;
using frenet_pursuit_controller::RunOutEvents;
using frenet_pursuit_controller::RunOutWatch;

namespace
{

struct Case
{
  std::vector<hall::Piece> route;
  double s_start{0.0};
  double v{2.0};
  /// The boxes present at time t (course frame).
  std::function<std::vector<obstacles::Rect>(double t)> boxes;
  double t_end{2.0};
  double period{0.1};
  /// The path -> costmap transform at time t (none: identity).
  std::function<void(double t, double * tx, double * ty, double * tyaw)> transform;
  /// The rover stops at this time (v 0 from then on; < 0: never).
  double stop_at{-1.0};
  /// Depth noise: a normal error of this standard deviation on every return (0: none).
  double range_noise_m{0.0};
  /// D20: the cycle names the oncoming lane's side (left), lane geometry of the hall.
  bool oncoming{false};
};

struct Out
{
  double t_first_track{-1.0};
  double t_first_line{-1.0};
  double ahead_at_line{0.0};
  double gap_at_line{0.0};
  double approach_at_line{0.0};
  double t_last_line{-1.0};    ///< last cycle with a line
  int lines_set{0};
  std::vector<double> line_s;   ///< the stations of the lines set
  double max_approach{-1e9};
  double mean_us{0.0};
  double max_us{0.0};
  int cycles{0};
  int max_projected{0};
  // D20: strips set, the first one's closing speed and front ahead of base_link, and whether, at
  // the first cycle with a strip, the footprint (base_link 1.0 m ahead along the lane) touches it
  // in the own lane at the body's outermost place (0.083 m left) and in the oncoming lane (0.40 m).
  int strips_set{0};
  double t_first_strip{-1.0};
  double strip_closing{0.0};
  double strip_ahead{0.0};
  int strip_touches_own{-1};
  int strip_touches_oncoming{-1};
};

const obstacles::Footprint kFp = obstacles::footprint();

Out run(const Case & c)
{
  ReferenceLine ref;
  EXPECT_TRUE(ref.build(hall::routePath(c.route), ReferenceLineParams{}).empty());
  RunOutWatch watch;
  camera::CameraModel cam;
  Out out;
  double s = c.s_start;
  double v = c.v;
  double next_cycle = 0.0;
  double us_sum = 0.0;
  struct Scan
  {
    double t;
    Pose2 sensor;
    frenet_pursuit_controller::ScanRays rays;
  };
  std::vector<Scan> queued;
  std::mt19937 rng(7);
  std::normal_distribution<double> noise(0.0, 1.0);
  const double dt = 0.001;
  for (double t = 0.0; t <= c.t_end + 1e-9; t += dt) {
    if (c.stop_at >= 0.0 && t >= c.stop_at) {
      v = 0.0;
    }
    const auto q = ref.at(s);
    const Pose2 base{q.x, q.y, q.theta};
    if (cam.due(t)) {
      cam.scan(t, base, c.boxes(t));
      queued.push_back({t, cam.sensor(), cam.rays()});
      if (c.range_noise_m > 0.0) {
        for (auto & r : queued.back().rays.ranges) {
          if (std::isfinite(r)) {
            r += static_cast<float>(c.range_noise_m * noise(rng));
          }
        }
      }
    }
    if (t >= next_cycle - 1e-9) {
      next_cycle += c.period;
      double tx = 0.0, ty = 0.0, tyaw = 0.0;
      if (c.transform) {
        c.transform(t, &tx, &ty, &tyaw);
      }
      const auto t0 = std::chrono::steady_clock::now();
      RunOutCycle cy;
      cy.reference = frenet_pursuit_controller::runOutReference(ref, s, s + 3.0, 0.05, tx, ty,
          tyaw);
      cy.s_base = s;
      cy.v = v;
      cy.front = kFp.front;
      cy.rear = kFp.rear;
      cy.half_width = kFp.half_width;
      if (c.oncoming) {
        cy.oncoming = true;
        cy.oncoming_left = true;
        cy.road_half_width = 1.5 * 0.40 + 0.02;
      }
      watch.beginCycle(cy);
      for (const auto & sc : queued) {
        watch.addScan(sc.t, sc.sensor.x, sc.sensor.y, sc.sensor.yaw, sc.rays);
        out.max_projected = std::max(out.max_projected, watch.lastProjected());
        if (out.t_first_track < 0.0 && watch.trackCount() > 0) {
          out.t_first_track = sc.t;
        }
      }
      queued.clear();
      const RunOutEvents ev = watch.evaluate(t);
      const double us = std::chrono::duration<double, std::micro>(
        std::chrono::steady_clock::now() - t0).count();
      us_sum += us;
      out.max_us = std::max(out.max_us, us);
      ++out.cycles;
      out.max_approach = std::max(out.max_approach, ev.max_approach_mps);
      out.lines_set += static_cast<int>(ev.set.size());
      for (const auto & l : ev.set) {
        out.line_s.push_back(l.s);
      }
      if (!ev.set.empty() && out.t_first_line < 0.0) {
        out.t_first_line = t;
        out.ahead_at_line = ev.set.front().ahead_m;
        out.gap_at_line = ev.set.front().gap_m;
        out.approach_at_line = ev.set.front().approach_mps;
      }
      if (!watch.lines().empty()) {
        out.t_last_line = t;
      }
      out.strips_set += static_cast<int>(ev.strips_set.size());
      if (!ev.strips_set.empty() && out.t_first_strip < 0.0) {
        out.t_first_strip = t;
        out.strip_closing = ev.strips_set.front().closing_mps;
        out.strip_ahead = ev.strips_set.front().ahead_m;
        const auto at = [&](double d) {
            const auto r = ref.at(s + 1.0);
            const auto poly = camera::footprintPolygon(r.x - d * std::sin(r.theta),
                r.y + d * std::cos(r.theta), r.theta);
            return watch.touches(poly) ? 1 : 0;
          };
        out.strip_touches_own = at(0.083);
        out.strip_touches_oncoming = at(0.40);
      }
    }
    s += v * dt;
  }
  out.mean_us = out.cycles > 0 ? us_sum / out.cycles : 0.0;
  return out;
}

void print(const char * label, const Out & o)
{
  std::printf("[run-out watch] %-34s first track %5.2f s, first line %5.2f s (%.2f m ahead, gap "
    "%.3f m, %.3f m/s), lines set %d, last line %5.2f s, largest approach %+.3f m/s; %d cycles, "
    "%.0f us mean, %.0f us max, up to %d points projected per scan\n", label, o.t_first_track,
    o.t_first_line, o.ahead_at_line, o.gap_at_line, o.approach_at_line, o.lines_set,
    o.t_last_line, o.max_approach, o.cycles, o.mean_us, o.max_us, o.max_projected);
}

// A straight lane along x at y 0, 12 m.
std::vector<hall::Piece> straightLane() {return {hall::straight(0.0, 0.0, 0.0, 12.0)};}

/// A walker: a 0.10 m box at x, its near face gap0 from the band (the footprint's half width) on
/// the left, walking toward the lane at u (negative: away) from t_go until t_stop.
std::function<std::vector<obstacles::Rect>(double)> walker(
  double x, double gap0, double u, double t_go = 0.0, double t_stop = 1e9)
{
  const double y0 = kFp.half_width + gap0 + 0.05;
  return [x, y0, u, t_go, t_stop](double t) {
           const double moved = u * std::max(0.0, std::min(t, t_stop) - t_go);
           return std::vector<obstacles::Rect>{obstacles::box(x, y0 - moved, 0.0, 0.10, 0.10)};
         };
}

}  // namespace

// The spec's walker: 0.23 m outside the band, 0.15 m/s toward the lane, the rover at 2.0 m/s
// from base_link 3.2 m before it (out of the scan's range): a line within 0.35 s of the first
// scan that counted it, before it is in the band, with the rover at least 1.9 m before it.
TEST(RunOutWatch, WalkerSetsALineWithinItsWindow)
{
  for (const double period : {0.025, 0.05, 0.1}) {
    Case c;
    c.route = straightLane();
    c.s_start = 1.8;
    c.period = period;
    c.boxes = walker(5.0, 0.233, 0.15);
    c.t_end = 1.4;
    const Out o = run(c);
    char label[64];
    std::snprintf(label, sizeof(label), "walker, period %.3f s", period);
    print(label, o);
    SCOPED_TRACE(label);
    ASSERT_GE(o.t_first_track, 0.0);
    ASSERT_GE(o.t_first_line, 0.0);
    EXPECT_LE(o.t_first_line - o.t_first_track, 0.35 + 1e-9);
    // Not yet in the band: its gap then is positive.
    EXPECT_GT(o.gap_at_line, 0.0);
    EXPECT_GT(0.233 - 0.15 * o.t_first_line, 0.0);
    EXPECT_GE(o.ahead_at_line, 1.9);
    EXPECT_NEAR(o.approach_at_line, 0.15, 0.03);
    EXPECT_EQ(o.lines_set, 1);
  }
}

// A standing box beside the lane seen from the moving camera: on the straight (the P1 van of the
// crossing scenarios: 0.50 x 0.20 m, inner face 0.26 m from the lane centre) and in the half
// circle (r 2.2 m), outside and inside the curve: no line.
TEST(RunOutWatch, StandingBoxGivesNoLine)
{
  struct S
  {
    const char * name;
    std::vector<hall::Piece> route;
    double s_start;
    obstacles::Rect box;
  };
  // The half circle from (2.5, -2.2) round (2.5, 0) to (2.5, 2.2); a box at 90 deg of it, its
  // inner face 0.26 m from the lane centre, outside (r 2.46 + 0.1) and inside (r 1.94 - 0.1).
  const auto arc = hall::route({"loop/F2"});
  const std::vector<S> cases = {
    {"van on the straight", straightLane(), 1.0, obstacles::box(5.0, 0.36, 0.0, 0.50, 0.20)},
    {"van on the straight, right", straightLane(), 1.0,
      obstacles::box(5.0, -0.36, 0.0, 0.50, 0.20)},
    {"box outside the curve", arc, 0.0, obstacles::box(2.5 + 2.56, 0.0, M_PI / 2, 0.50, 0.20)},
    {"box inside the curve", arc, 0.0, obstacles::box(2.5 + 1.84, 0.0, M_PI / 2, 0.50, 0.20)},
    {"small box outside the curve", arc, 0.0,
      obstacles::box(2.5 + 2.46 + 0.05, 0.0, 0.0, 0.10, 0.10)},
    // A course marker (the simulator's marker 19): a 0.20 m board 0.50 m from the lane centre,
    // turned 16 deg to the lane, both ways; it enters the scan's range and leaves its field.
    {"marker board +16 deg", straightLane(), 1.0,
      obstacles::box(5.0, 0.50, 16.0 * M_PI / 180.0, 0.20, 0.02)},
    {"marker board -16 deg", straightLane(), 1.0,
      obstacles::box(5.0, 0.50, -16.0 * M_PI / 180.0, 0.20, 0.02)},
  };
  for (const auto & sc : cases) {
    for (const double v : {0.3, 1.0, 2.0}) {
      Case c;
      c.route = sc.route;
      c.s_start = sc.s_start;
      c.v = v;
      const obstacles::Rect b = sc.box;
      c.boxes = [b](double) {return std::vector<obstacles::Rect>{b};};
      c.t_end = std::min(20.0, 6.0 / v);
      const Out o = run(c);
      char label[96];
      std::snprintf(label, sizeof(label), "%s, %.1f m/s", sc.name, v);
      print(label, o);
      SCOPED_TRACE(label);
      EXPECT_GE(o.t_first_track, 0.0);   // it was watched
      EXPECT_EQ(o.lines_set, 0);
    }
  }
}

// crossing_box_behind_parked's geometry with depth noise (0.005 m): a walker 0.02 m behind a van
// parked beside the lane (inner face 0.26 m from the centre) steps out towards the lane at 0.15 m/s
// while the rover comes at 2.0 m/s. The van's face is parallel to the lane, so with the noise its
// nearest hit falls anywhere along it, also at the range limit, and the walker is in the same group
// of hits (simulator 2026-12-12, x_cbp1: the line came only 0.63 m before the walker). A line for
// the walker before it is in the band and at least 1.5 m ahead, every line at the walker or at the
// van's end beside it (the noise moves the group's place between them, which can break the track,
// and the new track sets a line of its own); none for the van alone.
TEST(RunOutWatch, WalkerBesideAParkedVanWithDepthNoise)
{
  const obstacles::Rect van = obstacles::box(5.25, 0.36, 0.0, 0.50, 0.20);
  for (const unsigned walks : {1u, 0u}) {
    Case c;
    c.route = straightLane();
    c.s_start = 1.4;
    c.range_noise_m = 0.005;
    const auto w = walker(4.93, 0.173, walks ? 0.15 : 0.0);
    c.boxes = [van, w](double t) {
        auto b = w(t);
        b.push_back(van);
        return b;
      };
    c.t_end = 1.3;
    const Out o = run(c);
    print(walks ? "walker beside the van, noise" : "van and standing walker, noise", o);
    SCOPED_TRACE(walks ? "walker" : "standing");
    if (walks) {
      ASSERT_GE(o.t_first_line, 0.0);
      EXPECT_GT(o.gap_at_line, 0.0);
      EXPECT_GE(o.ahead_at_line, 1.5);
      for (const double ls : o.line_s) {
        EXPECT_GE(ls, 4.83);   // the walker: x 4.88 .. 4.98, the van from x 5.00
        EXPECT_LE(ls, 5.05);
      }
    } else {
      EXPECT_EQ(o.lines_set, 0);
    }
  }
}

// follow_slow_box's half circle: the rover follows a slow car (0.30 x 0.20 m) 2 m ahead in the lane
// at 0.5 m/s past the course markers 5 and 6 outside the curve (0.20 m boards turned to face the
// lane before them, 0.50 m from the lane centre). The car hides the markers and its shadow moves
// across them (simulator 2026-12-12, y_fsb: two false lines there). No line.
TEST(RunOutWatch, MarkersBehindACarAheadGiveNoLine)
{
  const auto arc = hall::route({"loop/F2"});
  ReferenceLine ref;
  ASSERT_TRUE(ref.build(hall::routePath(arc), ReferenceLineParams{}).empty());
  const auto marker = [](double x, double y, double facing_deg) {
      return obstacles::box(x, y, (facing_deg + 90.0) * M_PI / 180.0, 0.20, 0.02);
    };
  const std::vector<obstacles::Rect> markers = {marker(3.77, 2.38, -63.9),
    marker(3.11, 2.63, -49.0), marker(4.71, -1.55, -161.0), marker(5.04, -0.92, -145.9)};
  for (const double gap : {1.5, 2.0, 2.5}) {
    Case c;
    c.route = arc;
    c.s_start = 0.0;
    c.v = 0.5;
    c.t_end = 14.0;
    c.boxes = [ref, markers, gap](double t) {
        auto b = markers;
        const auto q = ref.at(gap + 0.15 + 0.5 * t);
        b.push_back(obstacles::box(q.x, q.y, q.theta, 0.30, 0.20));
        return b;
      };
    char label[64];
    std::snprintf(label, sizeof(label), "markers behind a car %.1f m ahead", gap);
    const Out o = run(c);
    print(label, o);
    SCOPED_TRACE(label);
    EXPECT_EQ(o.lines_set, 0);
  }
}

// A walker going away from the lane, and one passing beside it along the lane: no line.
TEST(RunOutWatch, ObjectGoingAwayGivesNoLine)
{
  Case c;
  c.route = straightLane();
  c.s_start = 1.8;
  c.boxes = walker(5.0, 0.05, -0.15);
  c.t_end = 1.4;
  const Out o = run(c);
  print("walker going away", o);
  EXPECT_GE(o.t_first_track, 0.0);
  EXPECT_EQ(o.lines_set, 0);
  EXPECT_LT(o.max_approach, 0.0);
}

// The path -> costmap transform jumps by 0.03 m sideways (a correction of the localisation)
// while the van stands beside the lane, at every phase of the track: no line.
TEST(RunOutWatch, TransformJumpGivesNoLine)
{
  for (const double t_jump : {0.30, 0.45, 0.60, 0.75, 0.90}) {
    for (const double dy : {0.03, -0.03}) {
      Case c;
      c.route = straightLane();
      c.s_start = 1.0;
      const obstacles::Rect b = obstacles::box(5.0, 0.36, 0.0, 0.50, 0.20);
      c.boxes = [b](double) {return std::vector<obstacles::Rect>{b};};
      c.t_end = 2.0;
      c.transform = [t_jump, dy](double t, double * tx, double * ty, double * tyaw) {
          *tx = 0.0;
          *ty = t >= t_jump ? dy : 0.0;
          *tyaw = 0.0;
        };
      const Out o = run(c);
      char label[64];
      std::snprintf(label, sizeof(label), "jump %+.2f m at %.2f s", dy, t_jump);
      print(label, o);
      SCOPED_TRACE(label);
      EXPECT_EQ(o.lines_set, 0);
    }
  }
}

// A walker that stops beside the band (its face 0.05 m from it) with the rover standing 2 m
// before it: the line is set while it walks and is gone within the window plus the hold after
// it stopped.
TEST(RunOutWatch, WalkerThatStopsLosesItsLineAfterTheHold)
{
  Case c;
  c.route = straightLane();
  c.s_start = 3.0;
  c.v = 0.0;
  // From 0.233 m to 0.05 m: 1.22 s at 0.15 m/s.
  const double t_stop = (0.233 - 0.05) / 0.15;
  c.boxes = walker(5.0, 0.233, 0.15, 0.0, t_stop);
  c.t_end = 4.0;
  const Out o = run(c);
  print("walker stops beside the band", o);
  ASSERT_GE(o.t_first_line, 0.0);
  EXPECT_LT(o.t_first_line, t_stop);
  const RunOutWatch w;
  EXPECT_GE(o.t_last_line, t_stop);
  EXPECT_LE(o.t_last_line, t_stop + w.params().window_s + w.params().hold_s + 0.1 + 1e-9);
}

// The cost per control cycle (10 Hz, three scans of 640 rays each): the walker, and a wall along
// the lane inside the watched strip (every ray that reaches it is projected), at 2.0 m/s.
TEST(RunOutWatch, CostPerCycle)
{
  Case c;
  c.route = straightLane();
  c.s_start = 1.0;
  c.boxes = [](double) {
      return std::vector<obstacles::Rect>{obstacles::box(6.0, 0.30, 0.0, 10.0, 0.05),
      obstacles::box(5.0, -0.40, 0.0, 0.10, 0.10)};
    };
  c.t_end = 3.0;
  const Out o = run(c);
  print("wall beside the lane (cost)", o);
  // A bound far above the measure (a few hundred microseconds expected): it catches a watch that
  // projects every ray against every station without its filters.
  EXPECT_LT(o.mean_us, 5000.0);
}

// ------------------------------------------------------------------------------------------------
// Oncoming traffic (add-lane-borrow-pass D20, design A): with the oncoming lane's side given, a
// track on that side whose front closes on the rover along the lane blocks the oncoming lane
// before it; nothing else does.

namespace
{

/// A 0.30 x 0.20 m car in the lane 0.40 m left (or right) of the own lane's centre, its centre at
/// x0 at time 0, moving along x at u (negative: towards the rover).
std::function<std::vector<obstacles::Rect>(double)> car(double x0, double u, double y = 0.40)
{
  return [x0, u, y](double t) {
           return std::vector<obstacles::Rect>{obstacles::box(x0 + u * t, y, 0.0, 0.30, 0.20)};
         };
}

Out oncomingRun(double v, std::function<std::vector<obstacles::Rect>(double)> boxes,
  double period, bool oncoming = true)
{
  Case c;
  c.route = straightLane();
  c.s_start = 1.0;
  c.v = v;
  c.period = period;
  c.boxes = std::move(boxes);
  c.t_end = 2.0;
  c.oncoming = oncoming;
  return run(c);
}

}  // namespace

// A car 3.2 m ahead in the oncoming lane at 0.5 m/s towards the rover (0.5 m/s): a strip within
// the watch's window once it is in range, its closing speed about 0.5 m/s; it blocks the oncoming
// lane before the car and not the own lane.
TEST(RunOutWatchOncoming, ClosingCarBlocksTheOncomingLaneBeforeIt)
{
  for (const double period : {0.025, 0.05, 0.1}) {
    const Out o = oncomingRun(0.5, car(1.0 + 3.2, -0.5), period);
    std::printf("[run-out oncoming] closing car, period %.3f s: first strip %.2f s, %.2f m "
      "ahead, closing %.3f m/s, strips set %d, lines set %d; footprint at 0.083 m touches %d, at "
      "0.40 m %d\n", period, o.t_first_strip, o.strip_ahead, o.strip_closing, o.strips_set,
      o.lines_set, o.strip_touches_own, o.strip_touches_oncoming);
    SCOPED_TRACE(period);
    ASSERT_GE(o.t_first_strip, 0.0);
    EXPECT_NEAR(o.strip_closing, 0.5, 0.1);
    EXPECT_EQ(o.strip_touches_own, 0);
    EXPECT_EQ(o.strip_touches_oncoming, 1);
    EXPECT_EQ(o.lines_set, 0);
  }
}

// No strip for a car that stands (rover at 0.5 and 2.0 m/s), one that drives away, one closing on
// the own lane's other side, or without the oncoming side given.
TEST(RunOutWatchOncoming, NoStripWithoutAClosingCarInTheOncomingLane)
{
  for (const double period : {0.025, 0.1}) {
    SCOPED_TRACE(period);
    EXPECT_EQ(oncomingRun(0.5, car(3.5, 0.0), period).strips_set, 0);
    EXPECT_EQ(oncomingRun(2.0, car(5.5, 0.0), period).strips_set, 0);
    EXPECT_EQ(oncomingRun(0.5, car(3.5, 0.5), period).strips_set, 0);
    EXPECT_EQ(oncomingRun(0.5, car(4.2, -0.5, -0.40), period).strips_set, 0);
    EXPECT_EQ(oncomingRun(0.5, car(4.2, -0.5), period, false).strips_set, 0);
  }
}
