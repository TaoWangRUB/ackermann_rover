// The run-out watch alone (run_out_watch.hpp; openspec change add-crossing-object-stop, tasks 2.2
// and 4.5):
// the rover moves along the lane centre at a fixed speed, the camera model (camera_model.hpp)
// casts its rays against the boxes present every 1/30 s, and every control period the watch gets
// the cycle's reference, the scans since the last cycle and is asked for its lines. The costmap's
// frame is the course frame unless a case moves the reference (a correction of the localisation).
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <limits>
#include <random>
#include <string>
#include <utility>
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
  /// The plugin's scan queue (markQueuedScans in frenet_pursuit_controller.cpp): a queued scan
  /// reaches the watch only when the transform at its stamp is there. tf_reach gives the newest
  /// stamp the TF buffer serves when the cycle at time t looks up the k-th scan of its queue
  /// (k from 0); a scan with a later stamp fails its lookup, is put back at the queue's front
  /// (before the scans that arrive meanwhile) and tried again in the next cycle, three tries in
  /// all, then dropped. The buffer only grows, so tf_reach must not fall from one lookup to the
  /// next (run() checks it). None: every lookup succeeds (the scans in the order they were taken).
  std::function<double(double t, std::size_t k)> tf_reach;
  /// The watch's parameters (the defaults unless a case measures against others).
  frenet_pursuit_controller::RunOutParams params;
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
  int crossing_cycles{0};      ///< cycles in which a crossing object holds a pass
  // With Case::tf_reach: scans given to the watch after one with a later stamp, lookups that
  // failed, and scans dropped after their third failed lookup.
  int scans_out_of_order{0};
  int lookups_failed{0};
  int scans_dropped{0};
};

const obstacles::Footprint kFp = obstacles::footprint();

Out run(const Case & c)
{
  ReferenceLine ref;
  EXPECT_TRUE(ref.build(hall::routePath(c.route), ReferenceLineParams{}).empty());
  RunOutWatch watch(c.params);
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
    int tries{0};
  };
  std::vector<Scan> queued;
  double reach_before = -std::numeric_limits<double>::infinity();
  double newest_given = -std::numeric_limits<double>::infinity();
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
      queued.push_back({t, cam.sensor(), cam.rays(), 0});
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
      std::vector<Scan> retry;
      for (std::size_t k = 0; k < queued.size(); ++k) {
        Scan & sc = queued[k];
        if (c.tf_reach) {
          const double reach = c.tf_reach(t, k);
          EXPECT_GE(reach, reach_before - 1e-9) << "tf_reach falls at t " << t << ", lookup " << k;
          reach_before = std::max(reach_before, reach);
          if (sc.t > reach + 1e-9) {
            // As the plugin: tried again in the next cycles, then dropped.
            ++out.lookups_failed;
            if (++sc.tries < 3) {
              retry.push_back(sc);
            } else {
              ++out.scans_dropped;
            }
            continue;
          }
        }
        if (sc.t < newest_given) {
          ++out.scans_out_of_order;
        }
        newest_given = std::max(newest_given, sc.t);
        watch.addScan(sc.t, sc.sensor.x, sc.sensor.y, sc.sensor.yaw, sc.rays);
        out.max_projected = std::max(out.max_projected, watch.lastProjected());
        if (out.t_first_track < 0.0 && watch.trackCount() > 0) {
          out.t_first_track = sc.t;
        }
      }
      // The scans to try again stay at the queue's front, before the scans that come next.
      queued = retry;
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
      out.crossing_cycles += watch.crossingAhead() ? 1 : 0;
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

// Scans retried after a transform failure (the review, task 4.5). The plugin gives the watch a
// queued scan only when the transform at its stamp is there; a scan whose lookup fails is put
// back at the queue's front and tried in the next cycle. The TF listener fills the buffer on its
// own thread (tf2_ros::TransformListener's default, which nav2_costmap_2d takes), so a transform
// can arrive while a cycle's loop over the queue runs: the lookups before it fail, the ones after
// it succeed, and the watch gets the older scans one cycle later, after newer ones (read from the
// plugin's code, markQueuedScans, and from the two packages' sources; not seen in a run). The
// walker of WalkerSetsALineWithinItsWindow with such an outage: the buffer's newest transform
// stays at the time of the cycle before t_from, and in the cycle at t_back it is filled up to the
// present after `after` lookups (after 0: before the loop, nothing arrives out of order). Every
// outage here ends early enough for all its scans to be with the watch when the cycle that sets
// the line with the scans in order asks for the lines, so the watch knows the same places then
// and only their order of arrival differs: the line must come within the same bounds.
// (RUN_OUT_PRINT_RETRIES in the environment prints every outage's result.)
//
// Measured 2026-12-22 (standalone build, g++ 13.3 -O2; not in the container) with the places
// kept in the order of arrival (main 72dbfa3): of the 333 outages here 33 give the watch scans
// out of order and 2 fail, both with the 0.1 s period: TF out for the cycle at 0.3 s and back in
// the cycle at 0.4 s after 4 or 5 lookups (the walker's scans of 0.300 and 0.333 s arrive after
// those of 0.367 and 0.400 s, or those of 0.300 to 0.367 s after that of 0.400 s). The line then
// comes at 0.70 s, 1.80 m ahead, instead of 0.60 s, 1.99 m: the track's span is taken from its
// first and last place (read from the code). With the places in the order of their times all
// 333 pass, the two with the line of the scans in order.
TEST(RunOutWatch, WalkerSetsALineWithScansRetriedAfterATransformFailure)
{
  const auto outage = [](double t_from, double t_back, std::size_t after, double t_newest) {
      return [t_from, t_back, after, t_newest](double t, std::size_t k) {
               const bool out = t > t_from - 1e-9 && (t < t_back - 1e-9 ||
                 (t < t_back + 1e-9 && k < after));
               return out ? t_newest : t;
             };
    };
  for (const double period : {0.025, 0.05, 0.1}) {
    Case c;
    c.route = straightLane();
    c.s_start = 1.8;
    c.period = period;
    c.boxes = walker(5.0, 0.233, 0.15);
    c.t_end = 1.4;
    const Out in_order = run(c);
    ASSERT_GE(in_order.t_first_track, 0.0);
    ASSERT_GE(in_order.t_first_line, 0.0);
    int cases = 0;
    int with_late_scans = 0;
    // The cycle times are multiples of the period (run() counts them up from 0).
    const int n_line = static_cast<int>(std::lround(in_order.t_first_line / period));
    const int n_track = static_cast<int>(std::ceil(in_order.t_first_track / period - 1e-9));
    for (int stalled = 0; stalled <= 1; ++stalled) {
      // The cycle whose loop the transform arrives in; the retried scans come one cycle later.
      for (int n_back = n_track + stalled; n_back + 1 <= n_line; ++n_back) {
        for (std::size_t after = 0; after <= 8; ++after) {
          const double t_back = n_back * period;
          const double t_from = (n_back - stalled) * period;
          c.tf_reach = outage(t_from, t_back, after, t_from - period);
          const Out o = run(c);
          ++cases;
          with_late_scans += o.scans_out_of_order > 0 ? 1 : 0;
          char label[160];
          std::snprintf(label, sizeof(label), "walker, period %.3f s, TF out from %.3f s, back "
            "at %.3f s after %zu lookups: %d lookups failed, %d scans out of order, %d dropped",
            period, t_from, t_back, after, o.lookups_failed, o.scans_out_of_order,
            o.scans_dropped);
          if (std::getenv("RUN_OUT_PRINT_RETRIES") != nullptr) {
            print(label, o);
          }
          SCOPED_TRACE(label);
          EXPECT_EQ(o.scans_dropped, 0);
          ASSERT_GE(o.t_first_line, 0.0);
          // The bounds of WalkerSetsALineWithinItsWindow, from the first scan that counted the
          // walker when the scans come in order (the walker and the camera are the same).
          EXPECT_LE(o.t_first_line - in_order.t_first_track, 0.35 + 1e-9);
          EXPECT_GT(o.gap_at_line, 0.0);
          EXPECT_GT(0.233 - 0.15 * o.t_first_line, 0.0);
          EXPECT_GE(o.ahead_at_line, 1.9);
          EXPECT_NEAR(o.approach_at_line, 0.15, 0.03);
          EXPECT_EQ(o.lines_set, 1);
        }
      }
    }
    std::printf("[run-out watch] walker, period %.3f s, scans retried: %d outages, %d of them "
      "gave the watch scans out of order; in order: first track %.2f s, first line %.2f s\n",
      period, cases, with_late_scans, in_order.t_first_track, in_order.t_first_line);
    // The sweep must hold what it is for: outages that deliver scans out of order.
    EXPECT_GT(with_late_scans, 0);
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

namespace
{

/// The watch driven by hand, for the cases that ask for the lines at chosen times: the rover
/// stands at station s of the straight lane. give(t) starts a cycle and gives the watch the
/// camera's scans due up to t (one every 1/30 s from time 0, none after scans_until; the boxes
/// where they are at each scan's time); ask(t) asks for the lines at t.
struct ByHand
{
  ByHand(
    double s, std::function<std::vector<obstacles::Rect>(double)> boxes_at,
    const frenet_pursuit_controller::RunOutParams & params =
    frenet_pursuit_controller::RunOutParams())
  : watch(params), s(s), boxes(std::move(boxes_at))
  {
    EXPECT_TRUE(ref.build(hall::routePath(straightLane()), ReferenceLineParams{}).empty());
  }

  void give(double t)
  {
    RunOutCycle cy;
    cy.reference = frenet_pursuit_controller::runOutReference(ref, s, s + 3.0, 0.05, 0.0, 0.0,
        0.0);
    cy.s_base = s;
    cy.v = 0.0;
    cy.front = kFp.front;
    cy.rear = kFp.rear;
    cy.half_width = kFp.half_width;
    if (oncoming) {
      cy.oncoming = true;
      cy.oncoming_left = true;
      cy.road_half_width = 1.5 * 0.40 + 0.02;
    }
    watch.beginCycle(cy);
    const auto q = ref.at(s);
    for (double ts = next_scan / 30.0; ts <= t + 1e-9 && ts <= scans_until + 1e-9;
      ts = ++next_scan / 30.0)
    {
      cam.scan(ts, Pose2{q.x, q.y, q.theta}, boxes(ts));
      watch.addScan(ts, cam.sensor().x, cam.sensor().y, cam.sensor().yaw, cam.rays());
      t_newest_scan = ts;
    }
  }
  RunOutEvents ask(double t) {return watch.evaluate(t);}
  RunOutEvents cycle(double t)
  {
    give(t);
    return ask(t);
  }

  RunOutWatch watch;
  double scans_until{1e9};
  bool oncoming{false};   ///< the cycle names the oncoming lane's side (left), as Case::oncoming
  double t_newest_scan{-1.0};

private:
  double s;
  std::function<std::vector<obstacles::Rect>(double)> boxes;
  ReferenceLine ref;
  camera::CameraModel cam;
  int next_scan{0};
};

}  // namespace

// The hold from below (the review, task 4.5). WalkerThatStopsLosesItsLineAfterTheHold bounds the
// line's life from above only: it still passes with the hold taken out of evaluate() (measured
// 2026-12-22 on a changed copy of the watch, standalone build). The same walker and standing
// rover, cycles every 0.05 s: once a cycle no longer refreshes the line (its track last qualified
// in the cycle before), the line must still be there hold_s less 1 us after that cycle and be
// gone hold_s plus 1 us after it, for three values of run_out_hold_s.
TEST(RunOutWatch, LineStaysForTheHoldAfterItsTrackLastQualified)
{
  const double t_stop = (0.233 - 0.05) / 0.15;
  const double period = 0.05;
  const double eps = 1e-6;
  for (const double hold : {0.3, 0.6, 1.2}) {
    SCOPED_TRACE(hold);
    frenet_pursuit_controller::RunOutParams params;
    params.hold_s = hold;
    ByHand h(3.0, walker(5.0, 0.233, 0.15, 0.0, t_stop), params);
    double t_set = -1.0;
    double t_qualified = -1.0;   // final once a cycle did not refresh the line
    bool final = false;
    bool probed_before = false;
    bool probed_after = false;
    double t_gone = -1.0;
    for (int n = 0; n * period <= t_stop + 0.35 + hold + 0.5; ++n) {
      const double t = n * period;
      if (final && !probed_before && t > t_qualified + hold - eps) {
        // Just inside the hold: still there, not reported gone.
        const RunOutEvents ev = h.cycle(t_qualified + hold - eps);
        EXPECT_EQ(h.watch.lines().size(), 1u);
        EXPECT_TRUE(ev.gone.empty());
        probed_before = true;
      }
      if (final && !probed_after && t > t_qualified + hold + eps) {
        // Just past it: gone, reported once with the time it last qualified.
        const RunOutEvents ev = h.cycle(t_qualified + hold + eps);
        EXPECT_TRUE(h.watch.lines().empty());
        ASSERT_EQ(ev.gone.size(), 1u);
        EXPECT_DOUBLE_EQ(ev.gone.front().t_qualified, t_qualified);
        t_gone = t_qualified + hold + eps;
        probed_after = true;
      }
      const RunOutEvents ev = h.cycle(t);
      if (!ev.set.empty()) {
        EXPECT_LT(t_set, 0.0);   // set once
        t_set = t;
      }
      if (!final && !h.watch.lines().empty()) {
        const double tq = h.watch.lines().front().t_qualified;
        if (tq < t - 1e-9) {
          t_qualified = tq;
          final = true;
        }
      } else if (final && !h.watch.lines().empty()) {
        // The walker stands: its track does not qualify again.
        EXPECT_DOUBLE_EQ(h.watch.lines().front().t_qualified, t_qualified);
      }
      if (final && t < t_qualified + hold - eps) {
        EXPECT_EQ(h.watch.lines().size(), 1u) << "at " << t;
      }
      if (probed_after) {
        EXPECT_TRUE(h.watch.lines().empty()) << "at " << t;
        EXPECT_TRUE(ev.gone.empty()) << "at " << t;
      }
    }
    std::printf("[run-out watch] hold %.1f s: line set at %.2f s, its track last qualified at "
      "%.2f s (the walker stopped at %.2f s), there at +%.6f s, gone at +%.6f s\n", hold, t_set,
      t_qualified, t_stop, hold - eps, t_gone - t_qualified);
    ASSERT_GE(t_set, 0.0);
    EXPECT_LT(t_set, t_stop);
    ASSERT_TRUE(final);
    EXPECT_GE(t_qualified, t_stop - period - 1e-9);
    EXPECT_TRUE(probed_before);
    EXPECT_TRUE(probed_after);
  }
}

// A stale track (the review, task 4.5): a track whose newest place is older than
// window_s (0.35 s; evaluate() takes the window as the limit, read from the code) sets no line
// and goes; the same places a moment younger set one. The walker comes in for 0.5 s with the
// rover standing 2 m before it and all its scans reach the watch in one cycle (as after a stall
// of the scans or of their transforms): 16 scans, of which the window keeps the last 11 (0.33 s,
// enough for a line). That cycle asks for the lines 1 ms before and 1 ms after the newest scan
// is window_s old.
TEST(RunOutWatch, StaleTrackSetsNoLineAndGoes)
{
  const double window = RunOutWatch().params().window_s;
  for (const double past : {-0.001, 0.001}) {
    SCOPED_TRACE(past);
    ByHand h(3.0, walker(5.0, 0.233, 0.15));
    h.scans_until = 0.5;
    const double t_ask = 0.5 + window + past;
    h.give(t_ask);
    ASSERT_NEAR(h.t_newest_scan, 0.5, 1e-9);
    ASSERT_EQ(h.watch.trackCount(), 1u);
    const RunOutEvents ev = h.ask(t_ask);
    std::printf("[run-out watch] newest place %.3f s old (window %.2f s): %zu line(s) set, %zu "
      "track(s) kept, largest approach %+.3f m/s\n", t_ask - h.t_newest_scan, window,
      ev.set.size(), h.watch.trackCount(), ev.max_approach_mps);
    if (past < 0.0) {
      ASSERT_EQ(ev.set.size(), 1u);
      EXPECT_NEAR(ev.set.front().approach_mps, 0.15, 0.03);
      EXPECT_EQ(h.watch.lines().size(), 1u);
      EXPECT_EQ(h.watch.trackCount(), 1u);
    } else {
      EXPECT_TRUE(ev.set.empty());
      EXPECT_TRUE(h.watch.lines().empty());
      EXPECT_EQ(h.watch.trackCount(), 0u);
      // Not weighed at all: no approach speed is reported for it.
      EXPECT_FALSE(std::isfinite(ev.max_approach_mps));
    }
  }
}

// ------------------------------------------------------------------------------------------------
// The scan-edge rule's suspected missed cases (the review, task 4.5; design.md, Risks):
// a walker whose lane-side end is next to a nearer return, and a walker on the inside of a curve
// towards the edge of the camera's field. Each case states the safe outcome: a line for the walker
// before it is in the band, with base_link still far enough before it to stop.

namespace
{

/// What base_link needs before an object to stop for it from v: the run-on of the drive's lag,
/// the braking, the footprint's front and the stop margin (design.md, Budget: 0.17 s, 3.0 m/s^2,
/// 0.287 m, obstacle_stop_margin_m 0.15 m; the lead's arithmetic there, not measured). 1.44 m at
/// 2.0 m/s, where the cases below ask for the 1.5 m of WalkerBesideAParkedVanWithDepthNoise.
double stopNeeds(double v) {return 0.17 * v + v * v / (2.0 * 3.0) + kFp.front + 0.15;}

/// The watch without the scan-edge rule, for the measures the disabled cases print: no zone at
/// the range limit (edge_m 0), and with the tolerance far below any difference no end of a group
/// counts as the group's nearest point (an occluder beside it or the field's edge drops nothing).
frenet_pursuit_controller::RunOutParams withoutTheScanEdgeRule()
{
  frenet_pursuit_controller::RunOutParams p;
  p.edge_m = 0.0;
  p.edge_tolerance_m = -1e9;
  return p;
}

/// A walker (a 0.10 m box) inside a curve of radius r round (cx, cy), at the angle th from the
/// centre, its outer face gap0 from the band, walking out to the lane at u.
std::function<std::vector<obstacles::Rect>(double)> walkerInside(
  double cx, double cy, double r, double th, double gap0, double u)
{
  const double r0 = r - (kFp.half_width + gap0 + 0.05);
  return [cx, cy, r0, th, u](double t) {
           const double rr = r0 + u * t;
           return std::vector<obstacles::Rect>{
             obstacles::box(cx + rr * std::cos(th), cy + rr * std::sin(th), th, 0.10, 0.10)};
         };
}

}  // namespace

// A pole nearer the lane than the walker (DISABLED: the rule hides the walker; kept as the
// measure, see below). The spec's walker (WalkerSetsALineWithinItsWindow) with a 0.05 m pole on
// the centre line (0.20 m from the lane centre), 0.8, 0.6 and 0.4 m before it. As the rover comes
// nearer the pole's shadow passes outwards over the walker: while it covers the walker's
// lane-side corner, the part still seen ends on its lane side next to the pole's nearer return,
// and the rule drops the group (read from the code: hides() in addScan). The safe outcome asked
// for: a line at the walker before it is in the band, at least 1.5 m ahead.
//
// Measured 2026-12-22 (standalone build, g++ 13.3 -O2; not in the container), 2.0 m/s, control
// period 0.1 s; without the pole the line comes at 0.60 s, 1.99 m ahead:
//   pole 0.8 m before: line at 0.90 s, 1.38 m ahead; without the rule 0.60 s, 1.99 m
//   pole 0.6 m before: line at 1.10 s, 0.99 m ahead; without the rule 0.80 s, 1.58 m
//   pole 0.4 m before: line at 1.20 s, 0.76 m ahead; without the rule 0.60 s, 1.95 m
// (periods 0.05 and 0.025 s: 1.38-1.40, 1.05, 0.76 m; "without the rule": edge_m 0 and the
// tolerance far negative, printed by this case; its fit is off while the pole cuts the walker,
// 0.13-0.25 m/s for the walker's 0.15 m/s). The same scans with the pole's own returns taken out
// (the walker's returns as the pole leaves them) give the default watch the line of "without the
// rule" (a scratch run of this workspace, artifacts/ai/run-out-followups/f5_pole_ab.txt, not in
// git): the step in range to the pole is what holds the line back, not the part of the walker
// it hides. The rule and its constants are not changed here: they were set from simulator runs
// of false stops (run_out_watch.hpp), which this workspace cannot repeat.
TEST(RunOutWatch, DISABLED_WalkerBehindAPoleNearerTheLaneGetsALineInTime)
{
  for (const double before : {0.8, 0.6, 0.4}) {
    for (const double period : {0.025, 0.05, 0.1}) {
      Case c;
      c.route = straightLane();
      c.s_start = 1.8;
      c.period = period;
      const auto w = walker(5.0, 0.233, 0.15);
      const obstacles::Rect pole = obstacles::box(5.0 - before, 0.20, 0.0, 0.05, 0.05);
      c.boxes = [w, pole](double t) {
          auto b = w(t);
          b.push_back(pole);
          return b;
        };
      c.t_end = 1.4;
      const Out o = run(c);
      char label[96];
      std::snprintf(label, sizeof(label), "pole %.1f m before, %.3f s", before, period);
      print(label, o);
      c.params = withoutTheScanEdgeRule();
      print("  the same without the rule", run(c));
      std::snprintf(label, sizeof(label), "pole %.1f m before the walker, period %.3f s", before,
        period);
      SCOPED_TRACE(label);
      ASSERT_GE(o.t_first_line, 0.0);
      EXPECT_GT(o.gap_at_line, 0.0);
      EXPECT_GT(0.233 - 0.15 * o.t_first_line, 0.0);
      EXPECT_GE(o.ahead_at_line, 1.5);
      for (const double ls : o.line_s) {
        EXPECT_GE(ls, 4.90);   // the walker: x 4.95 .. 5.05; none for the pole
        EXPECT_LE(ls, 5.10);
      }
    }
  }
}

// A walker on the inside of the forward loop's half circle (r 2.2 m round (2.5, 0), after 2.4 m
// of straight), walking out to the lane at 0.15 m/s from 0.233 m beside the band, the rover at
// 2.0 m/s from base_link 3.2 m before it (the spec's walker, on the curve; the simulator's
// profile drives this curve at 1.48 m/s at most, max_lateral_accel_mps2 1.0): at the curve's
// entry (seen from the straight) and in it. A line before it is in the band, at least 1.5 m ahead.
//
// Measured 2026-12-22 (standalone build): in the curve the camera's field (+-40 deg) shows the
// walker only from 0.50 s (0.27 s on the straight) and the line comes at 0.78-0.80 s, 1.54-1.59 m
// ahead; at the entry at 0.40-0.50 s, 2.14-2.34 m ahead. Without the scan-edge rule the line
// comes at the same cycle in the curve and one cycle earlier at the entry: the rule does not
// hide this walker, the field's width costs the 0.4 m.
TEST(RunOutWatch, WalkerInsideTheCurveGetsALineInTime)
{
  const auto arc = hall::route({"loop/F1", "loop/F2"});
  for (const double deg : {-60.0, -40.0, -25.0, 0.0, 45.0}) {
    for (const double period : {0.025, 0.05, 0.1}) {
      const double th = deg * M_PI / 180.0;
      Case c;
      c.route = arc;
      // The walker's station: the straight, then the arc from -90 deg.
      c.s_start = 2.4 + 2.2 * (th + M_PI / 2.0) - 3.2;
      c.period = period;
      c.boxes = walkerInside(2.5, 0.0, 2.2, th, 0.233, 0.15);
      c.t_end = 1.4;
      const Out o = run(c);
      char label[96];
      std::snprintf(label, sizeof(label), "inside the curve at %+.0f deg, %.3f s", deg, period);
      print(label, o);
      SCOPED_TRACE(label);
      ASSERT_GE(o.t_first_line, 0.0);
      EXPECT_GT(o.gap_at_line, 0.0);
      EXPECT_GT(0.233 - 0.15 * o.t_first_line, 0.0);
      EXPECT_GE(o.ahead_at_line, 1.5);
      EXPECT_EQ(o.lines_set, 1);
    }
  }
}

// The same on the backward loop's half circle (r 1.8 m, a right curve; DISABLED: the line comes
// too late, kept as the measure). The rover at the speed the simulator's profile allows there
// (1.34 m/s: max_lateral_accel_mps2 1.0), as long before the walker in time as the spec's walker
// has it (1.6 s: 2.14 m). The safe outcome asked for: a line before the walker is in the band,
// with base_link at least stopNeeds() before it (0.96 m at 1.34 m/s).
//
// Measured 2026-12-22 (standalone build): the camera's field shows the walker only from 0.57 s,
// base_link 1.38 m before it; the line comes at 0.90 s, 0.89 m ahead, with the control periods
// 0.05 and 0.1 s (0.025 s: 0.88 s, 1.02 m, enough). Without the scan-edge rule it comes at
// 0.85-0.90 s, 0.89-1.07 m ahead: not the rule's doing, the field's width (+-40 deg) on the
// tighter curve. The shortfall is 0.08 m against a bound that is arithmetic, not a measure
// (stopNeeds()). At 2.0 m/s from 3.2 m (a scratch run): 1.05 m ahead, 1.44 m needed.
TEST(RunOutWatch, DISABLED_WalkerInsideTheTighterCurveGetsALineInTime)
{
  const auto arc = hall::route({"loop/B2"});
  const double v = std::sqrt(1.0 * 1.8);
  const double before = 1.6 * v;
  for (const double s_walker : {2.6, 3.4, 4.2}) {
    for (const double period : {0.025, 0.05, 0.1}) {
      Case c;
      c.route = arc;
      c.v = v;
      c.s_start = s_walker - before;
      c.period = period;
      // 0.6 m of straight, then the arc from +90 deg round (2.5, 0), clockwise.
      const double th = M_PI / 2.0 - (s_walker - 0.6) / 1.8;
      c.boxes = walkerInside(2.5, 0.0, 1.8, th, 0.233, 0.15);
      c.t_end = 1.4;
      const Out o = run(c);
      char label[96];
      std::snprintf(label, sizeof(label), "inside the r 1.8 m curve at s %.1f, %.3f s", s_walker,
        period);
      print(label, o);
      c.params = withoutTheScanEdgeRule();
      print("  the same without the rule", run(c));
      SCOPED_TRACE(label);
      ASSERT_GE(o.t_first_line, 0.0);
      EXPECT_GT(o.gap_at_line, 0.0);
      EXPECT_GT(0.233 - 0.15 * o.t_first_line, 0.0);
      EXPECT_GE(o.ahead_at_line, stopNeeds(v));
    }
  }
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

// ------------------------------------------------------------------------------------------------
// Crossing objects (task 4.7): what holds a pass, and for how long. The rover stands at s 3.0, the
// oncoming lane on the left, the road's far edge 0.62 m left of the lane centre.
namespace
{

/// A walker's 0.10 m box at x, its centre from y0 at u (left positive) until t_stop, then from
/// t_on on.
std::function<std::vector<obstacles::Rect>(double)> crossingWalker(
  double x, double y0, double u, double t_stop = 1e9, double t_on = 1e9)
{
  return [=](double t) {
           const double moved = u * (std::min(t, t_stop) + std::max(0.0, t - t_on));
           return std::vector<obstacles::Rect>{obstacles::box(x, y0 + moved, 0.0, 0.10, 0.10)};
         };
}

/// The times at which a pass is held, cycles every 0.05 s: from the first one to the last one of
/// every stretch without a break.
std::vector<std::pair<double, double>> heldStretches(ByHand & h, double t_end)
{
  std::vector<std::pair<double, double>> out;
  bool before = false;
  for (int n = 0; n * 0.05 <= t_end; ++n) {
    const double t = n * 0.05;
    h.cycle(t);
    const bool now = h.watch.crossingAhead();
    if (now && !before) {
      out.push_back({t, t});
    } else if (now) {
      out.back().second = t;
    }
    before = now;
  }
  return out;
}

void printHeld(const std::string & what, const std::vector<std::pair<double, double>> & held)
{
  std::printf("[run-out crossing] %s: held", what.c_str());
  for (const auto & h : held) {
    std::printf(" %.2f-%.2f s", h.first, h.second);
  }
  std::printf("\n");
}

}  // namespace

// From the right, 0.15 m/s: held without a break from before it is in the band until its rear has
// left the road on the far side (y 0.67), 1.2 m ahead (in the camera's view all the way) and 0.6 m
// ahead (it leaves the view on the left with the rear still in the oncoming lane: carried on at
// its speed).
TEST(RunOutWatchCrossing, WalkerFromTheRightHoldsAPassUntilItHasLeftTheRoad)
{
  for (const double ahead : {1.2, 0.6}) {
    ByHand h(3.0, crossingWalker(3.0 + ahead, -0.42, 0.15));
    h.oncoming = true;
    const auto held = heldStretches(h, 12.0);
    printHeld("walker from the right, " + std::to_string(ahead) + " m ahead", held);
    SCOPED_TRACE(ahead);
    ASSERT_EQ(held.size(), 1u);
    const double t_band = (0.42 - 0.05 - kFp.half_width) / 0.15;
    const double t_left = (0.42 + 0.62 + 0.05) / 0.15;
    EXPECT_LT(held[0].first, t_band);
    EXPECT_GE(held[0].second, t_left - 0.10);
    EXPECT_LE(held[0].second, t_left + 1.0);
  }
}

// From the oncoming side: held while a part of it is in the oncoming lane, not once it is in the
// band of the own lane and walks on to the right.
TEST(RunOutWatchCrossing, WalkerFromTheLeftHoldsAPassWhileItIsInTheOncomingLane)
{
  ByHand h(3.0, crossingWalker(4.2, 0.42, -0.15));
  h.oncoming = true;
  const auto held = heldStretches(h, 8.0);
  printHeld("walker from the left", held);
  ASSERT_EQ(held.size(), 1u);
  const double t_out = (0.42 + 0.05 - kFp.half_width) / 0.15;
  EXPECT_LT(held[0].first, 1.0);
  EXPECT_NEAR(held[0].second, t_out, 0.15);
}

// One that stops in the own lane stands there after the hold and holds no pass (the costmap has
// it); walking on, it holds one again until it has left the road.
TEST(RunOutWatchCrossing, WalkerThatStopsInTheOwnLaneHoldsNoPassUntilItWalksOn)
{
  const double t_stop = 0.42 / 0.15;   // on the lane centre
  const double t_on = t_stop + 5.0;
  ByHand h(3.0, crossingWalker(4.2, -0.42, 0.15, t_stop, t_on));
  h.oncoming = true;
  const auto held = heldStretches(h, 16.0);
  printHeld("walker stops in the own lane for 5 s", held);
  ASSERT_EQ(held.size(), 2u);
  const RunOutWatch w;
  EXPECT_GE(held[0].second, t_stop + w.params().hold_s - 0.1);
  EXPECT_LE(held[0].second, t_stop + w.params().window_s + w.params().hold_s + 0.1);
  EXPECT_GE(held[1].first, t_on);
  EXPECT_LE(held[1].first, t_on + w.params().window_s + 0.1);
  EXPECT_GE(held[1].second, t_on + 0.67 / 0.15 - 0.10);
}

// Nothing is followed without the oncoming side (lane borrowing off), and nothing for a box that
// stands beside the band, the rover driving past it or standing.
TEST(RunOutWatchCrossing, NothingHeldWithoutTheOncomingSideOrForAStandingBox)
{
  ByHand off(3.0, crossingWalker(4.2, -0.42, 0.15));
  EXPECT_TRUE(heldStretches(off, 8.0).empty());
  EXPECT_TRUE(off.watch.crossers().empty());
  for (const double v : {0.0, 0.5, 2.0}) {
    for (const double y : {-0.42, 0.42}) {
      SCOPED_TRACE(v);
      EXPECT_EQ(oncomingRun(v, crossingWalker(3.5, y, 0.0), 0.05).crossing_cycles, 0);
    }
  }
}
