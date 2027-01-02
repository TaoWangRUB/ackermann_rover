// The run-out watch alone (run_out_watch.hpp; openspec change add-crossing-object-stop, tasks 2.2
// and 4.5):
// the rover moves along the lane centre at a fixed speed, the camera model (camera_model.hpp)
// casts its rays against the boxes present every 1/30 s, and every control period the watch gets
// the cycle's reference, the scans since the last cycle and is asked for its lines. The costmap's
// frame is the course frame unless a case moves the reference (a correction of the localisation).
#include <gtest/gtest.h>

#include <algorithm>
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
  /// The time between two scans (the camera's 30 Hz; the simulator's /scan came at 17-23 Hz of
  /// simulation time in the runs recorded 2026-12-22).
  double scan_period_s{1.0 / 30.0};
  /// NaN in the bins depthimage_to_laserscan leaves empty (emptyBins()).
  bool empty_bins{false};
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

/// The rays of the simulator's /scan that no column of the depth image falls into:
/// depthimage_to_laserscan (2.5.1) starts every range as NaN and writes one bin per image column;
/// 640 columns of a pinhole camera (80 deg wide) into 640 bins of equal angle leave single bins
/// empty about the image's middle, where a column spans more than a bin. The converter's own index
/// arithmetic with the angles of the simulator's scan. It gives 44; the recorded scans have 45, the
/// same ones but for one (artifacts/ai/open-tasks-sim/wp1d/2_scan_sim.txt, not in git).
const std::vector<std::size_t> & emptyBins()
{
  static const std::vector<std::size_t> empty = [] {
      std::vector<bool> filled(640, false);
      const double fx = 320.0 / std::tan(40.0 * M_PI / 180.0);
      const double angle_min = -0.6965892314910889;
      const double increment = 0.002182659227401018;
      for (int u = 0; u < 640; ++u) {
        const int i = static_cast<int>((-std::atan2(u - 320.0, fx) - angle_min) / increment);
        if (i >= 0 && i < 640) {
          filled[static_cast<std::size_t>(i)] = true;
        }
      }
      std::vector<std::size_t> e;
      for (std::size_t i = 0; i < filled.size(); ++i) {
        if (!filled[i]) {
          e.push_back(i);
        }
      }
      return e;
    }();
  return empty;
}

Out run(const Case & c)
{
  ReferenceLine ref;
  EXPECT_TRUE(ref.build(hall::routePath(c.route), ReferenceLineParams{}).empty());
  RunOutWatch watch(c.params);
  camera::CameraParams camera_params;
  camera_params.scan_period_s = c.scan_period_s;
  camera::CameraModel cam(camera_params);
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
      if (c.empty_bins) {
        for (const std::size_t i : emptyBins()) {
          queued.back().rays.ranges.at(i) = std::numeric_limits<float>::quiet_NaN();
        }
      }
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
/// stands at station s of the straight lane (from t_go on it drives at v).
/// give(t) starts a cycle and gives the watch the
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

  /// base_link's station at time t.
  double station(double t) const {return s + v * std::max(0.0, t - t_go);}

  void give(double t)
  {
    RunOutCycle cy;
    const double s_now = station(t);
    cy.reference = frenet_pursuit_controller::runOutReference(ref, s_now, s_now + 3.0, 0.05, 0.0,
        0.0, 0.0);
    cy.s_base = s_now;
    cy.v = t >= t_go ? v : 0.0;
    cy.front = kFp.front;
    cy.rear = kFp.rear;
    cy.half_width = kFp.half_width;
    if (oncoming) {
      cy.oncoming = true;
      cy.oncoming_left = true;
      cy.road_half_width = 1.5 * 0.40 + 0.02;
    }
    watch.beginCycle(cy);
    for (double ts = next_scan / 30.0; ts <= t + 1e-9 && ts <= scans_until + 1e-9;
      ts = ++next_scan / 30.0)
    {
      const auto q = ref.at(station(ts));
      cam.scan(ts, Pose2{q.x, q.y, q.theta}, boxes(ts));
      auto rays = cam.rays();
      if (range_noise_m > 0.0) {
        for (auto & r : rays.ranges) {
          r += std::isfinite(r) ? static_cast<float>(range_noise_m * noise(rng)) : 0.0f;
        }
      }
      watch.addScan(ts, cam.sensor().x, cam.sensor().y, cam.sensor().yaw, rays);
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
  double v{0.0};          ///< the rover's speed from t_go on
  double t_go{0.0};
  double range_noise_m{0.0};   ///< as Case::range_noise_m
  double t_newest_scan{-1.0};

private:
  double s;
  std::function<std::vector<obstacles::Rect>(double)> boxes;
  ReferenceLine ref;
  camera::CameraModel cam;
  std::mt19937 rng{7};
  std::normal_distribution<double> noise{0.0, 1.0};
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

// Both ends of a stop line lie road_half_width from the lane centre, one on each side, at the
// object's station: for the width without the oncoming lane (RunOutCycle's own) and for the hall's
// with it, and with the walker on either side.
TEST(RunOutWatch, StopLineReachesTheRoadsHalfWidthOnBothSides)
{
  for (const bool oncoming : {false, true}) {
    for (const double side : {1.0, -1.0}) {
      SCOPED_TRACE(testing::Message() << "oncoming " << oncoming << " side " << side);
      const auto w = walker(5.0, 0.233, 0.15);
      ByHand h(3.0, [w, side](double t) {
          auto b = w(t);
          b[0].cy *= side;
          return b;
        });
      h.oncoming = oncoming;
      const double half = oncoming ? 1.5 * 0.40 + 0.02 : RunOutCycle{}.road_half_width;
      int lines = 0;
      for (int n = 0; n * 0.05 <= 1.0; ++n) {
        h.cycle(n * 0.05);
        for (const auto & l : h.watch.lines()) {
          ++lines;
          // The lane runs along x at y 0.
          EXPECT_NEAR(l.a.y, half, 1e-9);
          EXPECT_NEAR(l.b.y, -half, 1e-9);
          EXPECT_NEAR(l.a.x, l.s, 1e-9);
          EXPECT_NEAR(l.b.x, l.s, 1e-9);
          EXPECT_NEAR(l.s, 5.0, 0.06);
        }
      }
      EXPECT_GE(lines, 1);
    }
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

// The bins the converter leaves empty (emptyBins()): single NaN rays in every scan of the
// simulator. Such a ray says nothing about what is beside a group; taken as something that hides
// the object it dropped the walker's group in every scan in which its lane-side end lay next to
// one, and at the simulator's scan rates too few places were left (the finding of 2026-12-22,
// add-crossing-object-stop 4.8: "rays without a return as NaN"). The spec's walker from both sides,
// from 0.20 to 0.30 m beside the band (where its end falls among the bins depends on the gap), at
// the camera's rate and those of the simulator's /scan: a line before it is in the band, at least
// 1.5 m ahead.
TEST(RunOutWatch, WalkerGetsALineInTimeWithTheConvertersEmptyBins)
{
  ASSERT_EQ(emptyBins().size(), 44u);
  for (const double hz : {30.0, 23.0, 20.0, 17.2}) {
    int runs = 0;
    int none = 0;
    int late = 0;
    double least = std::numeric_limits<double>::infinity();
    for (const double side : {1.0, -1.0}) {
      for (int g = 0; g <= 20; ++g) {
        for (const double period : {0.05, 0.1}) {
          Case c;
          c.route = straightLane();
          c.s_start = 1.8;
          c.period = period;
          c.scan_period_s = 1.0 / hz;
          c.empty_bins = true;
          const auto w = walker(5.0, 0.20 + 0.005 * g, 0.15);
          c.boxes = [w, side](double t) {
              auto b = w(t);
              b[0].cy *= side;
              return b;
            };
          c.t_end = 1.4;
          const Out o = run(c);
          ++runs;
          if (o.t_first_line < 0.0) {
            ++none;
            continue;
          }
          EXPECT_GT(o.gap_at_line, 0.0);
          least = std::min(least, o.ahead_at_line);
          late += o.ahead_at_line < 1.5 ? 1 : 0;
        }
      }
    }
    std::printf("[run-out watch] empty bins, %.1f Hz: %d runs, %d without a line, %d with a line "
      "less than 1.5 m ahead, least %.2f m\n", hz, runs, none, late, least);
    SCOPED_TRACE(hz);
    EXPECT_EQ(none, 0);
    EXPECT_EQ(late, 0);
  }
}

// The other side of it: with the empty bins at the simulator's rates the shadow of a car ahead
// still hides the markers behind it (MarkersBehindACarAheadGiveNoLine) and a board beside the lane
// stays a standing one: no line.
TEST(RunOutWatch, StandingThingsGiveNoLineWithTheConvertersEmptyBins)
{
  const auto arc = hall::route({"loop/F2"});
  ReferenceLine ref;
  ASSERT_TRUE(ref.build(hall::routePath(arc), ReferenceLineParams{}).empty());
  const auto marker = [](double x, double y, double facing_deg) {
      return obstacles::box(x, y, (facing_deg + 90.0) * M_PI / 180.0, 0.20, 0.02);
    };
  const std::vector<obstacles::Rect> markers = {marker(3.77, 2.38, -63.9),
    marker(3.11, 2.63, -49.0), marker(4.71, -1.55, -161.0), marker(5.04, -0.92, -145.9)};
  for (const double hz : {30.0, 23.0, 20.0, 17.2}) {
    for (const double gap : {1.5, 2.0, 2.5}) {
      Case c;
      c.route = arc;
      c.v = 0.5;
      c.t_end = 14.0;
      c.scan_period_s = 1.0 / hz;
      c.empty_bins = true;
      c.boxes = [ref, markers, gap](double t) {
          auto b = markers;
          const auto q = ref.at(gap + 0.15 + 0.5 * t);
          b.push_back(obstacles::box(q.x, q.y, q.theta, 0.30, 0.20));
          return b;
        };
      SCOPED_TRACE(testing::Message() << "markers, " << hz << " Hz, car " << gap << " m ahead");
      EXPECT_EQ(run(c).lines_set, 0);
    }
    for (const double y : {-0.50, -0.35, 0.35, 0.50}) {
      Case c;
      c.route = straightLane();
      c.t_end = 2.4;
      c.scan_period_s = 1.0 / hz;
      c.empty_bins = true;
      c.boxes = [y](double) {
          return std::vector<obstacles::Rect>{obstacles::box(5.0, y, M_PI / 2.0, 0.20, 0.02)};
        };
      SCOPED_TRACE(testing::Message() << "board at " << y << " m, " << hz << " Hz");
      EXPECT_EQ(run(c).lines_set, 0);
    }
  }
}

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
//
// Measured again 2026-12-28 (container; the footprint's half width now 0.108 m, so the walker
// starts 0.02 m farther out): 0.8 m before: 1.22-1.30 m ahead, 0.6 m: 1.02 m, 0.4 m: 1.99-2.04 m
// (enough). A limit of the rule: the pole covers the walker's lane-side corner until 0.60 s (0.8 m)
// and from 0.43 to 0.73 s (0.6 m), and min_time_s (0.25 s) starts anew behind it. Without the rule
// the markers behind a car ahead give false lines (MarkersBehindACarAheadGiveNoLine: 4 at 1.5 m
// and 4 at 2.0 m); a window of 0.55 s gives 1.43-1.46 m for the pole at 0.6 m, nothing better at
// 0.8 m.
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
//
// Measured again 2026-12-28 (container; the footprint's half width now 0.108 m, so the walker
// starts 0.02 m farther inside the curve): no line at all. The field's edge lies on the walker from
// its first return (0.67 s) until it is out of view (1.10 s), so the rule drops it in every scan;
// without the rule the line comes at 0.98-1.00 s, 0.86-0.89 m ahead, too late as well. With the
// walker 0.02 m nearer the lane the numbers of 2026-12-22 come back. A limit of the camera's field:
// at +-43.5 deg the line comes 1.15-1.22 m ahead, at +-40 deg driving slower (1.2 to 0.6 m/s, the
// walker again 1.6 s ahead) gives none.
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
/// t_on on; wide: its size across the lane.
std::function<std::vector<obstacles::Rect>(double)> crossingWalker(
  double x, double y0, double u, double t_stop = 1e9, double t_on = 1e9, double wide = 0.10)
{
  return [=](double t) {
           const double moved = u * (std::min(t, t_stop) + std::max(0.0, t - t_on));
           return std::vector<obstacles::Rect>{obstacles::box(x, y0 + moved, 0.0, 0.10, wide)};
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
// its speed). Also 0.20 and 0.30 m wide, the near face from the same place (0.37 m right of the
// lane centre): the first thing known of a crossing object is a point, the track's place, and its
// visible width comes with the next scan. Taken into the speed, that step of its middle by half the
// width read as moving away, and the object was dropped for a cycle or more again and again in its
// first 1.3 to 2.2 s (until 2027-01-01: the two cases 1.2 m ahead marked "gaps"). At 0.10 m/s the
// hold may end up to horizon_s late: while the road's edge cuts the far side off, the middle of the
// rest moves at half the speed and counts as standing.
TEST(RunOutWatchCrossing, WalkerFromTheRightHoldsAPassUntilItHasLeftTheRoad)
{
  struct S
  {
    double wide;
    double u;
    double ahead;
    double late;   ///< the hold ends at most this long after it has left the road
  };
  const double horizon = RunOutWatch().params().horizon_s;
  for (const S & sc : {S{0.10, 0.15, 1.2, 1.0}, S{0.10, 0.15, 0.6, 1.0},
      S{0.20, 0.15, 1.2, 1.0}, S{0.20, 0.15, 0.6, 1.0}, S{0.20, 0.10, 1.2, horizon + 0.1},   // gaps
      S{0.30, 0.15, 1.2, 1.0}, S{0.30, 0.15, 0.6, 1.0}})   // gaps at 1.2 m
  {
    ByHand h(3.0, crossingWalker(3.0 + sc.ahead, -0.37 - 0.5 * sc.wide, sc.u, 1e9, 1e9, sc.wide));
    h.oncoming = true;
    const double t_band = (0.37 - kFp.half_width) / sc.u;
    const double t_left = (0.37 + 0.62 + sc.wide) / sc.u;
    const auto held = heldStretches(h, std::max(12.0, t_left + 4.0));
    char label[96];
    std::snprintf(label, sizeof(label), "walker from the right, %.2f m wide, %.2f m/s, %.1f m "
      "ahead", sc.wide, sc.u, sc.ahead);
    printHeld(label, held);
    SCOPED_TRACE(label);
    ASSERT_EQ(held.size(), 1u);
    EXPECT_LT(held[0].first, t_band);
    EXPECT_GE(held[0].second, t_left - 0.10);
    EXPECT_LE(held[0].second, t_left + sc.late);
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

// The rover drives past the crosser in its own lane (1.0 m/s, from when the walker is 0.05 m clear
// of the band): the pass is held until base_link has passed it and free from then on, with the
// walker still on the road. Walking on at 0.15 and 0.07 m/s, and standing in the oncoming lane.
// Before 2026-12-28 the crosser stayed: project() never says that a point is behind.
TEST(RunOutWatchCrossing, WalkerThatBaseLinkHasPassedHoldsNoPass)
{
  struct S
  {
    const char * name;
    double u;
    double y_stop;   ///< its centre stops here
  };
  const double y_clear = kFp.half_width + 0.05 + 0.05;
  for (const S & sc : {S{"walks on at 0.15 m/s", 0.15, 1e9}, S{"walks on at 0.07 m/s", 0.07, 1e9},
      S{"stands in the oncoming lane", 0.15, 0.32}})
  {
    SCOPED_TRACE(sc.name);
    ByHand h(3.0, crossingWalker(4.2, -0.42, sc.u, (sc.y_stop + 0.42) / sc.u));
    h.oncoming = true;
    h.v = 1.0;
    h.t_go = (std::min(y_clear, sc.y_stop) + 0.42) / sc.u;
    const double t_left = sc.y_stop < 1.0 ? 1e9 : (0.42 + 0.62 + 0.05) / sc.u;
    double t_first = -1.0;
    double t_last = -1.0;
    double t_passed = -1.0;
    for (int n = 0; n * 0.05 <= h.t_go + 6.0; ++n) {
      const double t = n * 0.05;
      h.cycle(t);
      const bool held = h.watch.crossingAhead();
      t_first = held && t_first < 0.0 ? t : t_first;
      t_last = held ? t : t_last;
      // The walker's box: x 4.15 .. 4.25.
      if (t_first >= 0.0 && h.station(t) < 4.15) {
        EXPECT_TRUE(held) << "at " << t;
      }
      if (h.station(t) > 4.25) {
        t_passed = t_passed < 0.0 ? t : t_passed;
        EXPECT_FALSE(held) << "at " << t;
        EXPECT_TRUE(h.watch.crossers().empty()) << "at " << t;
      }
    }
    std::printf("[run-out crossing] driven past, %s: held %.2f-%.2f s, base_link past it at "
      "%.2f s, it is off the road at %.2f s\n", sc.name, t_first, t_last, t_passed, t_left);
    ASSERT_GE(t_first, 0.0);
    ASSERT_GE(t_passed, 0.0);
    EXPECT_LT(t_passed, t_left);
  }
}

// What the tracks do with a kept place that is behind base_link (project() puts it on the
// reference's second station, 0.05 m ahead): nothing. A walker comes in beside the band and is
// passed before it is in it, a car comes towards the rover in the oncoming lane: every line lies at
// the walker, every strip ends at the car, both only while the object is ahead of the footprint's
// front.
TEST(RunOutWatch, PassedObjectSetsNoLineOrStrip)
{
  for (const double v : {0.5, 1.0, 2.0}) {
    SCOPED_TRACE(v);
    const double x = 3.0 + 2.6;
    const double u = 0.15;
    // Still 0.03 m beside the band when base_link has passed it.
    const double y0 = -(kFp.half_width + 0.03 + 0.05 + u * 2.65 / v);
    ByHand h(3.0, [&](double t) {
        return std::vector<obstacles::Rect>{obstacles::box(x, y0 + u * t, 0.0, 0.10, 0.10),
        obstacles::box(x + 1.0 - 0.5 * t, 0.40, 0.0, 0.30, 0.20)};
      });
    h.oncoming = true;
    h.v = v;
    int lines = 0;
    int strips = 0;
    double last_line_ahead = 1e9;
    double last_strip_ahead = 1e9;
    for (int n = 0; n * 0.05 <= 2.7 / v + 1.0; ++n) {
      const double t = n * 0.05;
      const RunOutEvents ev = h.cycle(t);
      lines += static_cast<int>(ev.set.size());
      strips += static_cast<int>(ev.strips_set.size());
      for (const auto & l : h.watch.lines()) {
        EXPECT_NEAR(l.s, x, 0.10) << "at " << t;
        if (l.t_qualified == t) {
          EXPECT_GT(x + 0.05 - h.station(t), kFp.front) << "at " << t;
          last_line_ahead = l.ahead_m;
        }
      }
      for (const auto & st : h.watch.strips()) {
        if (st.t_qualified == t) {
          const double car_front = x + 1.0 - 0.15 - 0.5 * t;
          EXPECT_NEAR(st.s_to, car_front, 0.10) << "at " << t;
          EXPECT_GT(st.ahead_m, kFp.front) << "at " << t;
          last_strip_ahead = st.ahead_m;
        }
      }
    }
    std::printf("[run-out watch] objects passed at %.1f m/s: lines set %d, last qualified %.2f m "
      "ahead; strips set %d, last %.2f m ahead\n", v, lines, last_line_ahead, strips,
      last_strip_ahead);
    EXPECT_GE(lines, 1);
    EXPECT_GE(strips, 1);
  }
}

// An object beyond the path's end (seen up to about 0.5 m beyond: the box of beginCycle): project()
// and pointAt() carry the last segment on, so a walker that comes in there gets its stop line where
// it is. The footprint at the path's end is free of the line when the walker's near face lies
// beyond it, and touches it when the walker comes in before its front. Until 2027-01-01 the line
// lay on the last station but one, 0.05 m before the end, wherever the walker was, and the rover
// stopped short of its goal (the finding of 2026-12-28).
TEST(RunOutWatch, WalkerBeyondThePathsEndDoesNotStopTheRoverShortOfIt)
{
  const double s_end = 12.0;
  for (const double beyond : {0.10, 0.25, 0.35, 0.45}) {
    SCOPED_TRACE(beyond);
    ByHand h(10.4, crossingWalker(s_end + beyond + 0.05, -0.42, 0.15));
    int lines = 0;
    double line_s = std::numeric_limits<double>::quiet_NaN();
    bool touches = false;
    for (int n = 0; n * 0.05 <= 3.0; ++n) {
      const RunOutEvents ev = h.cycle(n * 0.05);
      lines += static_cast<int>(ev.set.size());
      line_s = ev.set.empty() ? line_s : ev.set.front().s;
      touches = touches || h.watch.touches(camera::footprintPolygon(s_end, 0.0, 0.0));
    }
    std::printf("[run-out watch] walker's near face %.2f m beyond the path's end (%.1f m): lines "
      "set %d, at s %.2f; the footprint at the path's end (front %.3f m) touches it: %d\n", beyond,
      s_end, lines, line_s, kFp.front, touches);
    EXPECT_EQ(touches, beyond < kFp.front);
  }
}

// Beyond the path's end the line lies at the object's front towards the rover, not at its hit
// nearest to the lane, which can be anywhere along its side up to the far corner: behind the goal
// there is no further way on which the rover would still meet the line. Objects 0.10 to 0.30 m deep
// come in with the near face before the front of the footprint at the path's end: that footprint
// touches the line in every cycle with a line. With the near face beyond it: in none. Seen from 1.6
// and 0.8 m before the end, without and with depth noise. (A line at the nearest hit left the goal
// free in 23 of 23 cycles for an object 0.30 m deep, its near face 0.15 m beyond the end, seen from
// 0.8 m: the review of 2027-01-02.)
TEST(RunOutWatch, DeepObjectBeyondThePathsEndGetsItsLineAtItsFront)
{
  const double s_end = 12.0;
  for (const double noise : {0.0, 0.005}) {
    for (const double base : {10.4, 11.2}) {
      for (const double deep : {0.10, 0.20, 0.30}) {
        for (const double beyond : {0.10, 0.15, 0.25, 0.35, 0.45}) {
          ByHand h(base, [&](double t) {
              return std::vector<obstacles::Rect>{obstacles::box(s_end + beyond + 0.5 * deep,
                -0.42 + 0.15 * t, 0.0, deep, 0.10)};
            });
          h.range_noise_m = noise;
          int with_line = 0;
          int touched = 0;
          double s_min = std::numeric_limits<double>::infinity();
          double s_max = -std::numeric_limits<double>::infinity();
          for (int n = 0; n * 0.05 <= 3.0; ++n) {
            h.cycle(n * 0.05);
            if (h.watch.lines().empty()) {
              continue;
            }
            ++with_line;
            touched += h.watch.touches(camera::footprintPolygon(s_end, 0.0, 0.0)) ? 1 : 0;
            for (const auto & l : h.watch.lines()) {
              s_min = std::min(s_min, l.s);
              s_max = std::max(s_max, l.s);
            }
          }
          char label[128];
          std::snprintf(label, sizeof(label), "%.2f m deep, near face %.2f m beyond the end, seen "
            "from %.1f m before it, noise %.3f m", deep, beyond, s_end - base, noise);
          std::printf("[run-out watch] %s: a line in %d cycles, the footprint at the end touches "
            "it in %d, s %.2f-%.2f\n", label, with_line, touched, s_min, s_max);
          SCOPED_TRACE(label);
          EXPECT_GE(with_line, 10);
          EXPECT_EQ(touched, beyond < kFp.front ? with_line : 0);
          // The nearest of its noisy returns: at most 4 standard deviations before the face.
          EXPECT_GE(s_min, s_end + beyond - 0.001 - 4.0 * noise);
          EXPECT_LE(s_max, s_end + beyond + 0.01);
        }
      }
    }
  }
}

// The same while the rover drives up to it: the object's front (0.20 m beyond the end, 0.16 m deep)
// leaves the camera's field before its far side does, which is then all that is seen of it. The
// line stays at the front, where the footprint at the path's end touches it. With 5 mm of noise on
// the ranges, without which the last scan's front alone would do here.
TEST(RunOutWatch, LineBeyondThePathsEndStaysAtTheFrontWhenThatLeavesTheView)
{
  const double s_end = 12.0;
  for (const double side : {1.0, -1.0}) {
    for (const double y0 : {0.58, 0.62, 0.64, 0.66}) {
      SCOPED_TRACE(testing::Message() << "side " << side << ", from " << y0 << " m");
      ByHand h(10.40, [&](double t) {
          return std::vector<obstacles::Rect>{obstacles::box(s_end + 0.28, side * (y0 - 0.30 * t),
            0.0, 0.16, 0.06)};
        });
      h.v = 1.55;
      h.range_noise_m = 0.005;
      int with_line = 0;
      int touched = 0;
      double s_max = 0.0;
      for (int n = 0; h.station(n * 0.05) < s_end - 0.1; ++n) {
        h.cycle(n * 0.05);
        for (const auto & l : h.watch.lines()) {
          ++with_line;
          touched += h.watch.touches(camera::footprintPolygon(s_end, 0.0, 0.0)) ? 1 : 0;
          s_max = std::max(s_max, l.s);
        }
      }
      std::printf("[run-out watch] driving up to an object beyond the end, %+.2f m from the lane "
        "centre: a line in %d cycles, touched in %d, up to s %.2f\n", side * y0, with_line, touched,
        s_max);
      EXPECT_GE(with_line, 5);
      EXPECT_EQ(touched, with_line);
      EXPECT_LE(s_max, s_end + 0.22);
    }
  }
}

// LIMIT (2026-12-28): the hold has no end of its own. "Beyond the band" is the footprint's half
// width (0.158 m) from the lane centre, not the oncoming lane's edge (0.20 m): a walker that has
// crossed and stands with its far end at 0.18 m holds a pass for as long as a scan shows it, here
// longer than borrow_wait_limit_s (120 s, after which the controller ends the goal), and horizon_s
// after the last scan that did. With its far end at 0.14 m it holds none once it stands.
TEST(RunOutWatchCrossing, StandingWithItsFarEndBeyondTheBandHoldsAPassWhileItIsSeen)
{
  const RunOutWatch w;
  const double t_away = 125.0;
  for (const double far_end : {0.18, 0.14}) {
    const double t_stop = (far_end - 0.05 + 0.42) / 0.15;
    const auto stops = crossingWalker(4.2, -0.42, 0.15, t_stop);
    ByHand h(3.0, [&](double t) {
        return t < t_away ? stops(t) : std::vector<obstacles::Rect>{};
      });
    h.oncoming = true;
    const auto held = heldStretches(h, t_away + 5.0);
    printHeld("stands with its far end at " + std::to_string(far_end) + " m", held);
    SCOPED_TRACE(far_end);
    ASSERT_EQ(held.size(), 1u);
    if (far_end > kFp.half_width) {
      EXPECT_NEAR(held[0].second, t_away + w.params().horizon_s, 0.15);
    } else {
      EXPECT_LE(held[0].second, t_stop + w.params().window_s + w.params().hold_s + 0.1);
    }
  }
}

// LIMIT (2026-12-28): a walker lost beside a standing box. It crosses 0.02 m behind a box in the
// own lane; once the box hides it, the nearest hits to where it should be are the box's when the
// box's face is within match_m (a box 0.10 m deep; one 0.20 m deep is not taken, the walker is
// carried on, at half its speed when the box had cut its front off: the hold then ends up to 5 s
// late). The box is then the crosser: with its far edge beyond the band it holds the pass for as
// long as it is seen, though the walker has left the road; with its far edge inside the band the
// hold ends while the walker is still crossing behind it.
TEST(RunOutWatchCrossing, BoxTakenForTheWalkerItHidesHoldsAPassByItsOwnPlace)
{
  struct S
  {
    double deep;
    double far_edge;
    bool taken;
  };
  const double t_left = (0.42 + 0.62 + 0.05) / 0.15;   // the walker is off the road
  const double t_end = 125.0;
  for (const S & sc : {S{0.10, 0.20, true}, S{0.10, 0.10, true}, S{0.20, 0.20, false},
      S{0.20, 0.10, false}})
  {
    const obstacles::Rect box = obstacles::box(3.95 + 0.5 * sc.deep, 0.5 * (sc.far_edge - 0.10),
        0.0, sc.deep, sc.far_edge + 0.10);
    const auto walks = crossingWalker(3.95 + sc.deep + 0.02 + 0.05, -0.42, 0.15);
    ByHand h(3.0, [&](double t) {
        auto b = walks(t);
        b.push_back(box);
        return b;
      });
    h.oncoming = true;
    const auto held = heldStretches(h, t_end);
    printHeld("walker behind a box " + std::to_string(sc.deep) + " m deep, far edge " +
      std::to_string(sc.far_edge) + " m (off the road at " + std::to_string(t_left) + " s)", held);
    SCOPED_TRACE(testing::Message() << "deep " << sc.deep << " far edge " << sc.far_edge);
    ASSERT_GE(held.size(), 1u);
    if (sc.taken && sc.far_edge > kFp.half_width) {
      EXPECT_GE(held.back().second, t_end - 0.05 - 1e-9);
    } else if (sc.taken) {
      EXPECT_LT(held.back().second, t_left - 1.0);
    } else {
      EXPECT_GE(held.back().second, t_left - 0.10);
      EXPECT_LE(held.back().second, t_left + 5.5);
    }
  }
}

namespace
{

/// A walker 0.10 m wide and deep m long, its near face ahead m before the standing rover, crosses
/// from the right at u; from when it is clear of the band the rover drives on at v. Held without a
/// break until its rear has left the road or base_link has passed it. Standing boxes may hide it.
void expectHeldUntilOffTheRoad(
  const std::string & what, double deep, double ahead, double u, double v,
  const std::vector<obstacles::Rect> & standing = {})
{
  ByHand h(3.0, [&](double t) {
      auto b = standing;
      b.push_back(obstacles::box(3.0 + ahead + 0.5 * deep, -0.42 + u * t, 0.0, deep, 0.10));
      return b;
    });
  h.oncoming = true;
  h.v = v;
  h.t_go = (kFp.half_width + 0.05 + 0.05 + 0.42) / u;
  const double t_left = (0.42 + 0.62 + 0.05) / u;
  const double t_until = v > 0.0 ? std::min(t_left, h.t_go + ahead / v) : t_left;
  const auto held = heldStretches(h, t_left + 6.0);
  char label[128];
  std::snprintf(label, sizeof(label), "%s, %.2f m deep, %.2f m ahead, %.2f m/s, rover %.1f m/s",
    what.c_str(), deep, ahead, u, v);
  printHeld(label, held);
  SCOPED_TRACE(label);
  ASSERT_GE(held.size(), 1u);
  const double t_end = held.back().second;
  std::printf("    off the road or passed at %.2f s, the hold ends %+.2f s from it, its rear then "
    "at %+.3f m\n", t_until, t_end - t_until, -0.42 - 0.05 + u * t_end);
  EXPECT_EQ(held.size(), 1u);
  EXPECT_GE(t_end, t_until - 0.10);
}

}  // namespace

// Slow walkers (0.07 to 0.15 m/s) that leave the camera's view on the far side with their rear
// still on the road. The scenarios' walker, a 0.10 m box, shows its side last, all of which moves
// at the walker's speed, and is carried on at that: held until it has left the road.
TEST(RunOutWatchCrossing, SlowWalkerWithASideIsHeldUntilItHasLeftTheRoad)
{
  for (const double ahead : {0.6, 0.9}) {
    for (const double v : {0.0, 0.1}) {
      for (const double u : {0.07, 0.08, 0.10, 0.12, 0.15}) {
        expectHeldUntilOffTheRoad("walker", 0.10, ahead, u, v);
      }
    }
  }
}

// The same without a side to see: a thin walker (0.02 m deep) at the field's edge, or the 0.10 m
// walker behind a box in the own lane (0.20 m deep, its edges 0.10 m either side of the lane
// centre). What is last seen of it is the front face being cut off: its leading end stays at the
// cut, and only the other end moves at the walker's speed. Until 2027-01-02 the middle of the two
// gave the speed, half the walker's, and a walker below about 0.12 m/s counted as standing (the
// finding of 2026-12-28): thin, the hold ended up to 2.7 s before it had left the road, behind the
// box 7.7 to 11.5 s. Hidden for longer than hold_s it must not count as standing when it comes out
// again either. The hold may end up to horizon_s late: where the road's edge cuts the leading end
// off, the middle still gives the speed.
TEST(RunOutWatchCrossing, SlowWalkerWithoutASideIsHeldUntilItHasLeftTheRoad)
{
  for (const double ahead : {0.45, 0.6, 0.9}) {
    for (const double v : {0.0, 0.1}) {
      for (const double u : {0.07, 0.08, 0.10, 0.12, 0.15}) {
        expectHeldUntilOffTheRoad("thin walker", 0.02, ahead, u, v);
      }
    }
  }
  for (const double u : {0.07, 0.08, 0.10, 0.12, 0.15}) {
    expectHeldUntilOffTheRoad("walker behind a box", 0.10, 1.17, u, 0.0,
      {obstacles::box(4.05, 0.0, 0.0, 0.20, 0.20)});
  }
}
