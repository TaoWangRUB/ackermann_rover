// The filter on course -> ref (course_map/course_map_filter.hpp; ref = odom
// in course_localizer): marker fits by covariance intersection and lane
// poses; it converges to the lines across the lane, keeps the markers along
// it, repeated fits do not outvote the lines, and its gate rejects a lane
// pose far off.

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>

#include "course_map/course_map_filter.hpp"

using course_map::compose;
using course_map::CourseMapFilter;
using course_map::FilterOptions;
using course_map::Mat3;
using course_map::Point2;
using course_map::Transform2;

namespace
{

constexpr double kDeg = M_PI / 180.0;

Mat3 diag(double sx, double sy, double syaw)
{
  return {sx * sx, 0, 0, 0, sy * sy, 0, 0, 0, syaw * syaw};
}

}  // namespace

TEST(CourseMapFilter, StartsAtTheFitAndFollowsFits)
{
  CourseMapFilter f;
  EXPECT_FALSE(f.initialised());
  const Transform2 fit{1.0, -2.0, 0.3};
  f.update_fit(fit, diag(0.05, 0.05, 1.0 * kDeg), 0.0);
  ASSERT_TRUE(f.initialised());
  EXPECT_DOUBLE_EQ(f.state().x, 1.0);
  EXPECT_DOUBLE_EQ(f.state().y, -2.0);
  EXPECT_DOUBLE_EQ(f.state().yaw, 0.3);
  EXPECT_NEAR(f.covariance()[0], 0.0025, 1e-12);
  // Predict widens P.
  f.predict(10.0);
  EXPECT_NEAR(f.covariance()[0], 0.0025 + FilterOptions{}.q_xy * 10.0, 1e-12);
  // The same fit again: state stays, and P comes back to R, not below it
  // (covariance intersection: the repeated fit is no new information).
  for (int i = 0; i < 50; ++i) {
    f.update_fit(fit, diag(0.05, 0.05, 1.0 * kDeg), 10.0 + i);
    EXPECT_NEAR(f.state().x, 1.0, 1e-12);
    EXPECT_GE(f.covariance()[0], 0.0025 - 1e-12);
    EXPECT_GE(f.covariance()[8], std::pow(1.0 * kDeg, 2) - 1e-15);
  }
  // With nothing but fits, P is about R: a fit 4 cm off is taken whole,
  // as the fit alone would be.
  const double w = f.update_fit(Transform2{1.04, -2.0, 0.3}, diag(0.05, 0.05, 1.0 * kDeg), 61.0);
  EXPECT_NEAR(w, 0.0, 1e-9);
  EXPECT_NEAR(f.state().x, 1.04, 1e-9);
  f.reset();
  EXPECT_FALSE(f.initialised());
}

TEST(CourseMapFilter, RepeatedFitsDoNotOutvoteTheLines)
{
  // The markers put course -> ref 3 cm off in y and 1.7 deg off in yaw (what
  // the sim showed); RTAB-Map repeats that fit once a second while the lines
  // see the truth 4 times a second. Before, with a Kalman update per fit,
  // P fell to the fits' level and the gate threw the lines out.
  const Transform2 truth{0.5, -0.2, 10.0 * kDeg};
  const Transform2 fit{0.5, -0.17, 11.7 * kDeg};
  const Mat3 R = diag(0.05, 0.05, 1.0 * kDeg);
  CourseMapFilter f;
  f.update_fit(fit, R, 0.0);
  int accepted = 0, rejected = 0;
  double t = 0.0;
  for (int k = 0; k < 120; ++k) {
    for (int j = 0; j < 4; ++j) {
      t += 0.25;
      // the rover drives a 4 m square in the course frame, heading along it
      const double s = std::fmod(0.3 * t, 16.0);
      const int side = static_cast<int>(s / 4.0);
      const double u = s - 4.0 * side;
      const double xs[4] = {u, 4.0, 4.0 - u, 0.0}, ys[4] = {0.0, u, 4.0, 4.0 - u};
      const Transform2 rover{xs[side] - 2.0, ys[side] - 2.0, side * M_PI / 2.0};
      const Transform2 q = compose(course_map::inverse(truth), rover);
      // the lines fix across and yaw; along is open (0.5 m)
      const double c = std::cos(rover.yaw), sn = std::sin(rover.yaw);
      const double sa = 0.5, sc = 0.005;
      const Mat3 Rz{c * c * sa * sa + sn * sn * sc * sc, c * sn * (sa * sa - sc * sc), 0,
        c * sn * (sa * sa - sc * sc), sn * sn * sa * sa + c * c * sc * sc, 0, 0, 0,
        std::pow(0.2 * kDeg, 2)};
      const auto up = f.update_lane(rover, Rz, q, t);
      (up.accepted ? accepted : rejected)++;
    }
    f.update_fit(fit, R, t);
  }
  EXPECT_EQ(rejected, 0);
  EXPECT_NEAR(f.state().x, truth.x, 0.01);
  EXPECT_NEAR(f.state().y, truth.y, 0.01);
  EXPECT_NEAR(std::remainder(f.state().yaw - truth.yaw, 2 * M_PI), 0.0, 0.2 * kDeg);
}

TEST(CourseMapFilter, ComposeAndInverse)
{
  const Transform2 a{1.0, -2.0, 30.0 * kDeg}, b{0.5, 0.25, -50.0 * kDeg};
  const Transform2 ab = compose(a, b);
  const Transform2 back = compose(ab, course_map::inverse(b));
  EXPECT_NEAR(back.x, a.x, 1e-12);
  EXPECT_NEAR(back.y, a.y, 1e-12);
  EXPECT_NEAR(back.yaw, a.yaw, 1e-12);
  const Transform2 id = compose(a, course_map::inverse(a));
  EXPECT_NEAR(id.x, 0.0, 1e-12);
  EXPECT_NEAR(id.y, 0.0, 1e-12);
  EXPECT_NEAR(id.yaw, 0.0, 1e-12);
}

TEST(CourseMapFilter, LanePosesCorrectAcrossTheLaneAndLeaveAlong)
{
  // True course -> map; the markers say 8 cm off in y and 3 cm in x. The
  // rover drives along course x (heading 0 in the course frame), so the
  // lines fix y (across) and yaw but not x (along).
  const Transform2 truth{0.5, -0.2, 10.0 * kDeg};
  const Transform2 fit{0.53, -0.12, 10.0 * kDeg};
  CourseMapFilter f;
  f.update_fit(fit, diag(0.05, 0.05, 1.0 * kDeg), 0.0);
  int accepted = 0;
  for (int i = 0; i < 20; ++i) {
    const double t = 0.25 * (i + 1);
    // base_link in map: moving along course x at 0.3 m/s
    const Transform2 course_pose{-2.3 + 0.3 * t, -2.2, 0.0};
    const double c = std::cos(truth.yaw), s = std::sin(truth.yaw);
    const double dx = course_pose.x - truth.x, dy = course_pose.y - truth.y;
    const Transform2 q{c * dx + s * dy, -s * dx + c * dy, course_pose.yaw - truth.yaw};
    ASSERT_NEAR(compose(truth, q).x, course_pose.x, 1e-12);
    const auto up = f.update_lane(course_pose, diag(0.5, 0.005, 0.2 * kDeg), q, t);
    accepted += up.accepted ? 1 : 0;
  }
  EXPECT_EQ(accepted, 20);
  // Across (course y of the rover at its last position) converged to the lines.
  const double c = std::cos(truth.yaw), s = std::sin(truth.yaw);
  const Transform2 last_course{-2.3 + 0.3 * 5.0, -2.2, 0.0};
  const Transform2 q{c * (last_course.x - truth.x) + s * (last_course.y - truth.y),
    -s * (last_course.x - truth.x) + c * (last_course.y - truth.y), -truth.yaw};
  const Transform2 est = compose(f.state(), q);
  EXPECT_NEAR(est.y, last_course.y, 0.005);
  EXPECT_NEAR(std::remainder(est.yaw - last_course.yaw, 2 * M_PI), 0.0, 0.2 * kDeg);
  // Along stays where the markers put it (3 cm), give or take.
  EXPECT_NEAR(est.x - last_course.x, 0.03, 0.02);
}

TEST(CourseMapFilter, GateRejectsALanePoseFarOff)
{
  CourseMapFilter f;
  const Transform2 fit{0.0, 0.0, 0.0};
  f.update_fit(fit, diag(0.05, 0.05, 1.0 * kDeg), 0.0);
  const Transform2 q{1.0, 0.0, 0.0};
  // 0.5 m across with 1 cm sigma: far outside 99 %.
  auto up = f.update_lane(Transform2{1.0, 0.5, 0.0}, diag(0.5, 0.01, 0.2 * kDeg), q, 0.1);
  EXPECT_FALSE(up.accepted);
  EXPECT_GT(up.mahalanobis2, 11.345);
  EXPECT_NEAR(up.innovation[1], 0.5, 1e-9);
  EXPECT_DOUBLE_EQ(f.state().y, 0.0);
  // 3 cm across is accepted (within the markers' 5 cm).
  up = f.update_lane(Transform2{1.0, 0.03, 0.0}, diag(0.5, 0.01, 0.2 * kDeg), q, 0.2);
  EXPECT_TRUE(up.accepted);
  EXPECT_GT(f.state().y, 0.02);
  // Not initialised: nothing happens.
  CourseMapFilter g;
  up = g.update_lane(Transform2{1.0, 0.03, 0.0}, diag(0.5, 0.01, 0.2 * kDeg), q, 0.2);
  EXPECT_FALSE(up.accepted);
  EXPECT_FALSE(g.initialised());
}

TEST(CourseMapFilter, YawLeverArm)
{
  // The rover 4 m from the map origin: a yaw error of T moves it sideways;
  // a lane pose with yaw fixes yaw and position together.
  const Transform2 truth{0.0, 0.0, 0.0};
  CourseMapFilter f;
  f.update_fit(Transform2{0.0, 0.0, 1.0 * kDeg}, diag(0.05, 0.05, 1.0 * kDeg), 0.0);
  const Transform2 q{4.0, 0.0, 0.0};
  for (int i = 0; i < 10; ++i) {
    f.update_lane(compose(truth, q), diag(0.5, 0.005, 0.1 * kDeg), q, 0.1 * (i + 1));
  }
  const Transform2 est = compose(f.state(), q);
  EXPECT_NEAR(est.y, 0.0, 0.005);
  EXPECT_NEAR(f.state().yaw, 0.0, 0.15 * kDeg);
}

TEST(CourseMapFilter, MotionNoiseGrowsWithDistanceAndTurnsAboutTheRover)
{
  // The rover 5 m from the ref origin, heading along course y. One metre
  // driven: the rover's course position gets the along / across variances
  // per metre, not 5 m times the heading noise; its heading the heading noise.
  FilterOptions o;
  CourseMapFilter f(o);
  f.update_fit(Transform2{0.0, 0.0, 0.0}, diag(0.001, 0.001, 0.01 * kDeg), 0.0);
  const Mat3 P0 = f.covariance();
  const Transform2 q{5.0, 0.0, M_PI / 2.0};
  f.predict_motion(q, 0.0);   // no distance, no change
  for (int i = 0; i < 9; ++i) {
    EXPECT_DOUBLE_EQ(f.covariance()[static_cast<std::size_t>(i)], P0[static_cast<std::size_t>(i)]);
  }
  f.predict_motion(q, 1.0);
  const Mat3 & P = f.covariance();
  // Rover position in course = (x, y) + R(yaw) q: Jacobian rows (1, 0, -qy'), (0, 1, qx').
  const double Hx[3] = {1.0, 0.0, -0.0}, Hy[3] = {0.0, 1.0, 5.0};
  auto quad = [&](const double a[3], const double b[3], const Mat3 & M) {
      double v = 0.0;
      for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
          v += a[i] * M[static_cast<std::size_t>(3 * i + j)] * b[j];
        }
      }
      return v;
    };
  // Heading along course y: along = y, across = x.
  EXPECT_NEAR(quad(Hy, Hy, P) - quad(Hy, Hy, P0), o.q_along_per_m, 1e-12);
  EXPECT_NEAR(quad(Hx, Hx, P) - quad(Hx, Hx, P0), o.q_across_per_m, 1e-12);
  EXPECT_NEAR(P[8] - P0[8], o.q_yaw_per_m, 1e-15);
  // T itself (at the ref origin, 5 m away) swings by 5 m times the heading.
  EXPECT_NEAR(P[4] - P0[4], o.q_across_per_m * 0.0 + o.q_along_per_m + 25.0 * o.q_yaw_per_m, 1e-12);
}

// A prior on the rover's pose (change add-marker-free-course-start): the
// state is prior * q^-1 and its covariance carries the lever arm from the
// rover to the ref origin, so the rover's own pose has exactly the prior's
// covariance and a lane pose right after it is weighed against that.
TEST(CourseMapFilter, PriorThroughTheLeverArm)
{
  const Transform2 prior{2.0, 1.0, 30.0 * kDeg};
  const Mat3 prior_cov = course_map::cov_from_rover_sigmas(0.10, 0.05, 10.0 * kDeg, prior.yaw);
  const Transform2 q{3.0, -4.0, -20.0 * kDeg};   // ref -> base, 5 m from the ref origin
  Transform2 T;
  Mat3 P;
  course_map::state_from_prior(prior, prior_cov, q, T, P);
  const Transform2 b = compose(T, q);
  EXPECT_NEAR(b.x, prior.x, 1e-12);
  EXPECT_NEAR(b.y, prior.y, 1e-12);
  EXPECT_NEAR(std::remainder(b.yaw - prior.yaw, 2 * M_PI), 0.0, 1e-12);
  // The state's position is 5 m of lever arm away: its x, y variance
  // includes 5 m times the 10 deg yaw sigma.
  EXPECT_GT(P[0] + P[4], prior_cov[0] + prior_cov[4] + 25.0 * prior_cov[8] * 0.9);
  // Back to the rover: the prior's covariance exactly.
  Transform2 b2;
  Mat3 C;
  course_map::base_from_state(T, P, q, b2, C);
  for (int i = 0; i < 9; ++i) {
    EXPECT_NEAR(C[static_cast<std::size_t>(i)], prior_cov[static_cast<std::size_t>(i)], 1e-12) << i;
  }
  const auto s = course_map::rover_sigmas(C, prior.yaw);
  EXPECT_NEAR(s.along, 0.10, 1e-9);
  EXPECT_NEAR(s.across, 0.05, 1e-9);
  EXPECT_NEAR(s.yaw, 10.0 * kDeg, 1e-9);
  // A lane pose 8 cm across with 5 mm sigma right after the prior: the
  // innovation is weighed against the prior's 5 cm across (accepted), and
  // the update moves the rover, not just T about the ref origin.
  CourseMapFilter f;
  f.init(T, P, 0.0);
  const double c = std::cos(prior.yaw), sn = std::sin(prior.yaw);
  const Transform2 z{prior.x - sn * 0.08, prior.y + c * 0.08, prior.yaw};
  const auto up = f.update_lane(z, course_map::cov_from_rover_sigmas(0.5, 0.005, 0.2 * kDeg, prior.yaw), q, 0.0);
  EXPECT_TRUE(up.accepted);
  EXPECT_NEAR(up.mahalanobis2, 0.08 * 0.08 / (0.05 * 0.05 + 0.005 * 0.005), 0.05);
  const Transform2 after = compose(f.state(), q);
  EXPECT_NEAR(-sn * (after.x - prior.x) + c * (after.y - prior.y), 0.08 * 0.05 * 0.05 / (0.05 * 0.05 + 0.005 * 0.005),
    1e-4);
}

namespace
{

// A + eps I positive definite (Sylvester: its leading principal minors > 0).
bool psd(const Mat3 & A, double eps)
{
  const double a = A[0] + eps, e = A[4] + eps, k = A[8] + eps;
  const double m1 = a;
  const double m2 = a * e - A[1] * A[3];
  const double m3 = a * (e * k - A[5] * A[7]) - A[1] * (A[3] * k - A[5] * A[6]) + A[2] * (A[3] * A[7] - e * A[6]);
  return m1 > 0.0 && m2 > 0.0 && m3 > 0.0;
}

Mat3 minus(const Mat3 & A, const Mat3 & B)
{
  Mat3 r;
  for (std::size_t i = 0; i < 9; ++i) {
    r[i] = A[i] - B[i];
  }
  return r;
}

}  // namespace

TEST(CourseMapFilter, TheSameViewIsNeverBelowEitherAndAddsNothingTwice)
{
  // A state with correlations (5 m of lever arm) and a lane pose that is
  // better across and in yaw, worse along: after the same-view fusion the
  // covariance is below both (in the state space), the state keeps along
  // and moves across nearly to the pose (variance 100 times the pose's:
  // gain 99 / 101); the same pose again changes nothing.
  const Transform2 base{2.0, 1.0, 30.0 * kDeg};
  const Transform2 q{3.0, -4.0, -20.0 * kDeg};
  Transform2 T;
  Mat3 P;
  course_map::state_from_prior(base, course_map::cov_from_rover_sigmas(0.05, 0.05, 3.0 * kDeg, base.yaw), q, T, P);
  CourseMapFilter f;
  f.init(T, P, 0.0);
  const double c = std::cos(base.yaw), s = std::sin(base.yaw);
  // 0.15 m along, 0.02 m across off
  const Transform2 z{base.x + c * 0.15 - s * 0.02, base.y + s * 0.15 + c * 0.02, base.yaw};
  const Mat3 Rz = course_map::cov_from_rover_sigmas(0.20, 0.005, 0.2 * kDeg, base.yaw);
  const auto up = f.update_lane(z, Rz, q, 0.0, true);
  ASSERT_TRUE(up.accepted);
  EXPECT_TRUE(up.same_view);
  EXPECT_EQ(up.view_directions, 2);   // across and yaw
  Transform2 Zs;
  Mat3 Rs;
  course_map::state_from_prior(z, Rz, q, Zs, Rs);
  const Mat3 Pn = f.covariance();
  EXPECT_TRUE(psd(minus(P, Pn), 1e-12));
  EXPECT_TRUE(psd(minus(Rs, Pn), 1e-12));
  Transform2 b;
  Mat3 C;
  course_map::base_from_state(f.state(), Pn, q, b, C);
  const auto sg = course_map::rover_sigmas(C, b.yaw);
  EXPECT_NEAR(sg.along, 0.05, 0.002);
  EXPECT_NEAR(sg.across, 0.005, 0.0005);
  EXPECT_NEAR(sg.yaw, 0.2 * kDeg, 0.02 * kDeg);
  // along stays (well under a centimetre), across moves to the pose
  EXPECT_LT(std::abs(c * (b.x - base.x) + s * (b.y - base.y)), 0.01);
  EXPECT_NEAR(-s * (b.x - base.x) + c * (b.y - base.y), 0.02, 0.002);
  const Transform2 before = f.state();
  const auto again = f.update_lane(z, Rz, q, 0.0, true);
  EXPECT_TRUE(again.accepted);
  EXPECT_EQ(again.view_directions, 0);
  EXPECT_NEAR(f.state().x, before.x, 1e-12);
  EXPECT_NEAR(f.state().y, before.y, 1e-12);
  EXPECT_NEAR(f.state().yaw, before.yaw, 1e-12);
}

TEST(CourseMapFilter, TimeDriftOffAddsNothingAndKeepsTheClock)
{
  // Phase J: with the time drift off predict adds nothing but advances the
  // clock; the updates at a later stamp add nothing for the time either;
  // turned on again only the time after that counts.
  const FilterOptions o;
  CourseMapFilter f(o);
  const Transform2 fit{1.0, -2.0, 0.3};
  f.update_fit(fit, diag(0.05, 0.05, 1.0 * kDeg), 0.0);
  ASSERT_TRUE(f.time_drift());
  f.set_time_drift(false);
  const Mat3 P0 = f.covariance();
  f.predict(100.0);
  for (std::size_t i = 0; i < 9; ++i) {
    EXPECT_EQ(f.covariance()[i], P0[i]) << i;
  }
  f.set_time_drift(true);
  f.predict(101.0);
  EXPECT_NEAR(f.covariance()[0], P0[0] + o.q_xy * 1.0, 1e-15);
  EXPECT_NEAR(f.covariance()[4], P0[4] + o.q_xy * 1.0, 1e-15);
  EXPECT_NEAR(f.covariance()[8], P0[8] + o.q_yaw * 1.0, 1e-15);

  // Updates at a later stamp with the drift off: the same result as a filter
  // without time noise.
  FilterOptions no_time = o;
  no_time.q_xy = 0.0;
  no_time.q_yaw = 0.0;
  CourseMapFilter a(o), b(no_time);
  a.update_fit(fit, diag(0.05, 0.05, 1.0 * kDeg), 0.0);
  b.update_fit(fit, diag(0.05, 0.05, 1.0 * kDeg), 0.0);
  a.set_time_drift(false);
  const Transform2 q{0.4, -0.2, 0.35};
  const Transform2 z = compose(compose(fit, q), Transform2{0.0, 0.003, 0.001});
  const Mat3 Rz = diag(0.5, 0.005, 0.2 * kDeg);
  const auto ua = a.update_lane(z, Rz, q, 50.0);
  const auto ub = b.update_lane(z, Rz, q, 50.0);
  EXPECT_EQ(ua.accepted, ub.accepted);
  a.update_fit(fit, diag(0.05, 0.05, 1.0 * kDeg), 80.0);
  b.update_fit(fit, diag(0.05, 0.05, 1.0 * kDeg), 80.0);
  for (std::size_t i = 0; i < 9; ++i) {
    EXPECT_DOUBLE_EQ(a.covariance()[i], b.covariance()[i]) << i;
  }
  EXPECT_DOUBLE_EQ(a.state().x, b.state().x);
  EXPECT_DOUBLE_EQ(a.state().y, b.state().y);
  EXPECT_DOUBLE_EQ(a.state().yaw, b.state().yaw);
}

namespace
{

// The rover at q = (60, 0) in the ref frame, true transform identity; its covariance in rover
// terms (along u, across, yaw) as the transform's: P = J S J^T, J = [[I, -perp(q)], [0, 1]].
struct PointCase
{
  // turn (rad): the same case with the course frame turned about its origin.
  PointCase(double ux, double uy, double sigma_along, double turn_rad = 0.0)
  : u{ux, uy}, turn(turn_rad)
  {
    const double a2 = sigma_along * sigma_along, c2 = 0.004 * 0.004, y2 = std::pow(0.28 * kDeg, 2);
    const double S[9] = {a2 * ux * ux + c2 * uy * uy, (a2 - c2) * ux * uy, 0,
      (a2 - c2) * ux * uy, a2 * uy * uy + c2 * ux * ux, 0, 0, 0, y2};
    const double J[9] = {1, 0, 0, 0, 1, -60.0, 0, 0, 1};   // -perp(q) = (0, -60)
    double P[9] = {};
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) {
        for (int k = 0; k < 3; ++k) {
          for (int l = 0; l < 3; ++l) {
            P[3 * i + j] += J[3 * i + k] * S[3 * k + l] * J[3 * j + l];
          }
        }
      }
    }
    // In the turned frame: state (0, 0, turn), covariance G P G^T with G = diag(R(turn), 1).
    const double c = std::cos(turn), s = std::sin(turn);
    const double G[9] = {c, -s, 0, s, c, 0, 0, 0, 1};
    double Pt[9] = {};
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) {
        for (int k = 0; k < 3; ++k) {
          for (int l = 0; l < 3; ++l) {
            Pt[3 * i + j] += G[3 * i + k] * P[3 * k + l] * G[3 * j + l];
          }
        }
      }
    }
    f.init(Transform2{0, 0, turn}, Mat3{Pt[0], Pt[1], Pt[2], Pt[3], Pt[4], Pt[5], Pt[6], Pt[7], Pt[8]}, 0.0);
    p = Point2{60.0 + 2.0 * ux, 2.0 * uy};
    const Point2 zu{p.x + 0.10 * ux, p.y + 0.10 * uy};
    z = Point2{c * zu.x - s * zu.y, s * zu.x + c * zu.y};
  }
  // How far the rover's position (state applied to q = (60, 0)) moved, in the unturned frame.
  Point2 rover() const
  {
    const auto & x = f.state();
    const double c = std::cos(turn), s = std::sin(turn);
    const double dx = x.x + std::cos(x.yaw) * 60.0 - c * 60.0, dy = x.y + std::sin(x.yaw) * 60.0 - s * 60.0;
    return {c * dx + s * dy, -s * dx + c * dy};
  }
  double along() const {return rover().x * u[0] + rover().y * u[1];}
  double across() const {return -rover().x * u[1] + rover().y * u[0];}
  double yaw_change() const {return f.state().yaw - turn;}
  // u^T of the rover position's covariance: position = translation + R q, d/dyaw along u = 60 u_y.
  double along_var() const
  {
    const double c = std::cos(turn), s = std::sin(turn);
    const double v[3] = {c * u[0] - s * u[1], s * u[0] + c * u[1], 60.0 * u[1]};
    double var = 0.0;
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) {
        var += v[i] * f.covariance()[static_cast<std::size_t>(3 * i + j)] * v[j];
      }
    }
    return var;
  }
  CourseMapFilter f;
  double u[2];
  double turn;
  Point2 p, z;
};

}  // namespace

TEST(CourseMapFilter, PointMeasurementMovesTheRoverTheSameOnEveryLane)
{
  PointCase radial(1, 0, 0.15), tangential(0, 1, 0.15);
  radial.f.update_point(radial.z, radial.p, 0.05, 0.0);
  tangential.f.update_point(tangential.z, tangential.p, 0.05, 0.0);
  RecordProperty("along_radial", std::to_string(radial.along()));
  RecordProperty("along_tangential", std::to_string(tangential.along()));
  for (const PointCase * c : {&radial, &tangential}) {
    EXPECT_GE(c->along(), 0.05);
    EXPECT_LT(std::abs(c->across()), 0.002);
    EXPECT_LT(std::abs(c->f.state().yaw) / kDeg, 0.01);
  }
  EXPECT_NEAR(radial.along(), tangential.along(), 0.002);
  // The same measurement again is not new information: the rover stays where the first one
  // put it (short of the measurement) and the variance stays above the marker's.
  const double first = tangential.along();
  for (int i = 0; i < 20; ++i) {
    tangential.f.update_point(tangential.z, tangential.p, 0.05, 0.0);
  }
  EXPECT_NEAR(tangential.along(), first, 1e-4);
  EXPECT_LT(tangential.along(), 0.10);
  EXPECT_GE(tangential.along_var(), std::pow(0.05, 2));
}

// What is taken follows the sigma the filter states at the marker: nothing while its
// variance there (along plus across) is at most 3 marker variances; with the few millimetres
// across of a rover on its lane that is 0.087 m along, and above it (r - 3) / (r - 1) of the
// residual, r = (sigma along / marker sigma)^2. So the drift setting along has to be honest:
// a 1 % drift over 25 m is 0.25 m.
TEST(CourseMapFilter, PointMeasurementShareFollowsTheStatedSigmaAlong)
{
  PointCase low(0, 1, 0.08), honest(0, 1, 0.25);
  EXPECT_EQ(low.f.update_point(low.z, low.p, 0.05, 0.0), 1.0);
  EXPECT_LT(honest.f.update_point(honest.z, honest.p, 0.05, 0.0), 1.0);
  EXPECT_NEAR(honest.along(), 0.10 * 22.0 / 24.0, 0.005);
  EXPECT_LT(std::abs(honest.f.state().yaw) / kDeg, 0.01);
}

TEST(CourseMapFilter, PointMeasurementTakesNothingFromAWorseMarker)
{
  PointCase c(0, 1, 0.02);
  const Transform2 x = c.f.state();
  const Mat3 P = c.f.covariance();
  EXPECT_EQ(c.f.update_point(c.z, c.p, 0.05, 0.0), 1.0);
  EXPECT_EQ(c.f.state().x, x.x);
  EXPECT_EQ(c.f.state().y, x.y);
  EXPECT_EQ(c.f.state().yaw, x.yaw);
  EXPECT_EQ(c.f.covariance(), P);
}

// The terms with sin(yaw) of the measurement count only where the course frame is turned
// against the odometry's: the same case in turned coordinates gives the same step.
TEST(CourseMapFilter, PointMeasurementIsTheSameInATurnedCourseFrame)
{
  PointCase ref(0, 1, 0.15);
  ref.f.update_point(ref.z, ref.p, 0.05, 0.0);
  for (const double turn : {0.5, 2.0, -2.5}) {
    PointCase c(0, 1, 0.15, turn);
    EXPECT_LT(c.f.update_point(c.z, c.p, 0.05, 0.0), 1.0) << turn;
    EXPECT_NEAR(c.along(), ref.along(), 1e-5) << turn;
    EXPECT_NEAR(c.across(), ref.across(), 1e-5) << turn;
    EXPECT_NEAR(c.yaw_change(), ref.yaw_change(), 1e-6) << turn;
    EXPECT_NEAR(c.along_var(), ref.along_var(), 1e-6) << turn;
  }
}

// The first fit on new markers is independent of everything in the filter: a Kalman update
// takes it whole (a 0.08 m state against a 0.05 m marker), the same fit again is not new.
TEST(CourseMapFilter, PointMeasurementOfNewMarkersIsTakenAsIndependent)
{
  const double expected = 0.10 * 0.08 * 0.08 / (0.08 * 0.08 + 0.05 * 0.05);
  const double var = 1.0 / (1.0 / (0.08 * 0.08) + 1.0 / (0.05 * 0.05));
  PointCase c(0, 1, 0.08);
  EXPECT_EQ(c.f.update_point(c.z, c.p, 0.05, 0.0, true), 0.0);
  std::printf(
    "independent: along %.5f (expected %.5f) across %.6f var %.6g (expected %.6g) yaw %.5f deg\n",
    c.along(), expected, c.across(), c.along_var(), var, c.yaw_change() / kDeg);
  EXPECT_NEAR(c.along(), expected, 0.02 * expected);
  EXPECT_LT(std::abs(c.across()), 0.001);
  EXPECT_NEAR(c.along_var(), var, 0.02 * var);
  EXPECT_LT(std::abs(c.yaw_change()) / kDeg, 0.02);
  const double first = c.along();
  EXPECT_EQ(c.f.update_point(c.z, c.p, 0.05, 0.0, false), 1.0);
  EXPECT_NEAR(c.along(), first, 1e-9);

  PointCase t(0, 1, 0.08, 2.0);
  EXPECT_EQ(t.f.update_point(t.z, t.p, 0.05, 0.0, true), 0.0);
  std::printf("independent, turned 2.0 rad: along %.5f\n", t.along());
  EXPECT_NEAR(t.along(), expected, 0.02 * expected);

  // A marker off across the lane (the heading is x): the lines hold across and the heading.
  PointCase a(1, 0, 0.08);
  a.z = Point2{a.p.x, a.p.y + 0.05};
  EXPECT_EQ(a.f.update_point(a.z, a.p, 0.05, 0.0, true), 0.0);
  const double moved = std::hypot(a.rover().x, a.rover().y);
  std::printf("independent, 0.05 m across: moved %.6f m, yaw %.5f deg\n", moved, a.yaw_change() / kDeg);
  EXPECT_LT(moved, 0.005);
  EXPECT_LT(std::abs(a.yaw_change()) / kDeg, 0.15);
}

// Both components of the point are fused: an isotropic 0.08 m state, the point at the ref
// origin (no lever for the heading), 0.05 m off in a 3-4-5 direction.
TEST(CourseMapFilter, PointMeasurementOfNewMarkersMovesTheStateInBothDirections)
{
  CourseMapFilter f;
  f.init(Transform2{0.0, 0.0, 0.0}, Mat3{0.0064, 0, 0, 0, 0.0064, 0, 0, 0, 1e-6}, 0.0);
  EXPECT_EQ(f.update_point(Point2{0.03, 0.04}, Point2{0.0, 0.0}, 0.05, 0.0, true), 0.0);
  const double gain = 0.0064 / (0.0064 + 0.0025);
  std::printf("both directions: x %.6f (expected %.6f) y %.6f (expected %.6f)\n",
    f.state().x, gain * 0.03, f.state().y, gain * 0.04);
  EXPECT_NEAR(f.state().x, gain * 0.03, 1e-7);
  EXPECT_NEAR(f.state().y, gain * 0.04, 1e-7);
}

// The independent update is gated on its Mahalanobis distance (point_gate_chi2 9.21). A fit
// 0.5 m off along the lane against a sure filter (0.055 m: d2 = 45, and 0.12 m: d2 = 14.8) is
// not taken whole: it gives exactly what covariance intersection gives. Against an unsure
// filter (0.27 m: d2 = 3.3) it is taken.
TEST(CourseMapFilter, PointMeasurementOfNewMarkersIsGated)
{
  auto off = [](PointCase & c) {c.z = Point2{c.p.x + 0.5 * c.u[0], c.p.y + 0.5 * c.u[1]};};
  for (const double sigma : {0.055, 0.12}) {
    PointCase gated(0, 1, sigma), ci(0, 1, sigma);
    off(gated);
    off(ci);
    const double w_gated = gated.f.update_point(gated.z, gated.p, 0.05, 0.0, true);
    const double w_ci = ci.f.update_point(ci.z, ci.p, 0.05, 0.0, false);
    std::printf("gate, sigma %.3f: weight of the old state %.4f (CI %.4f), along %.4f (CI %.4f)\n",
      sigma, w_gated, w_ci, gated.along(), ci.along());
    EXPECT_GT(w_gated, 0.0) << sigma;
    EXPECT_EQ(w_gated, w_ci) << sigma;
    EXPECT_EQ(gated.along(), ci.along()) << sigma;
    EXPECT_EQ(gated.along_var(), ci.along_var()) << sigma;
  }
  PointCase sure(0, 1, 0.055);
  off(sure);
  sure.f.update_point(sure.z, sure.p, 0.05, 0.0, true);
  EXPECT_LT(std::abs(sure.along()), 0.02);   // 0.27 m without the gate (probe 2026-12-16)

  PointCase unsure(0, 1, 0.27);
  off(unsure);
  EXPECT_EQ(unsure.f.update_point(unsure.z, unsure.p, 0.05, 0.0, true), 0.0);
  const double expected = 0.5 * 0.27 * 0.27 / (0.27 * 0.27 + 0.05 * 0.05);
  std::printf("gate, sigma 0.270: along %.4f (expected %.4f)\n", unsure.along(), expected);
  EXPECT_NEAR(unsure.along(), expected, 0.02 * expected);
}

TEST(CourseMapFilter, PointMeasurementThatIsNotANumberIsNone)
{
  PointCase c(0, 1, 0.25);
  const Transform2 x = c.f.state();
  const Mat3 P = c.f.covariance();
  const double nan = std::numeric_limits<double>::quiet_NaN(), inf = std::numeric_limits<double>::infinity();
  EXPECT_EQ(c.f.update_point(Point2{nan, c.z.y}, c.p, 0.05, 0.0), 1.0);
  EXPECT_EQ(c.f.update_point(c.z, Point2{c.p.x, inf}, 0.05, 0.0), 1.0);
  EXPECT_EQ(c.f.state().x, x.x);
  EXPECT_EQ(c.f.state().y, x.y);
  EXPECT_EQ(c.f.state().yaw, x.yaw);
  EXPECT_EQ(c.f.covariance(), P);
}

namespace
{

// R = (prior + data)^-1 of the lane matcher in a frame turned by `heading`: prior 0.5 m in x and y and
// 10 deg in yaw, data across the heading 0.0043 m, yaw 0.28 deg, along 1 / sigma_along^2 (0 = nothing).
Mat3 matcher_covariance(double heading, double data_along)
{
  const double prior_xy = 1.0 / (0.5 * 0.5), prior_yaw = 1.0 / std::pow(10.0 * kDeg, 2);
  const double along = 1.0 / (prior_xy + data_along);
  const double across = 1.0 / (prior_xy + 1.0 / (0.0043 * 0.0043));
  const double yaw = 1.0 / (prior_yaw + 1.0 / std::pow(0.28 * kDeg, 2));
  return course_map::cov_from_rover_sigmas(std::sqrt(along), std::sqrt(across), std::sqrt(yaw), heading);
}

}  // namespace

TEST(CourseMapFilter, LanePosePriorTakenOutLeavesWhatTheLinesSay)
{
  const double heading = 30.0 * kDeg;
  const Mat3 R = matcher_covariance(heading, 0.0);
  auto check_symmetric = [](const Mat3 & M) {
      EXPECT_NEAR(M[1], M[3], 1e-15);
      EXPECT_NEAR(M[2], M[6], 1e-15);
      EXPECT_NEAR(M[5], M[7], 1e-15);
    };
  const Mat3 W = course_map::without_position_prior(R, 0.5);
  const auto s = course_map::rover_sigmas(W, heading);
  EXPECT_GE(s.along, 50.0);
  EXPECT_NEAR(s.across, 0.0043, 0.01 * 0.0043);
  EXPECT_NEAR(s.yaw, 0.28 * kDeg, 0.01 * 0.28 * kDeg);
  check_symmetric(W);
  // The lines say something along the lane too (30 mm).
  const Mat3 W2 = course_map::without_position_prior(matcher_covariance(heading, 1.0 / (0.03 * 0.03)), 0.5);
  EXPECT_NEAR(course_map::rover_sigmas(W2, heading).along, 0.03, 0.01 * 0.03);
  check_symmetric(W2);
  // A covariance the lane node widened (times 3): along is none, across grows with the root of 3.
  Mat3 R3 = R;
  for (auto & v : R3) {
    v *= 3.0;
  }
  const auto s3 = course_map::rover_sigmas(course_map::without_position_prior(R3, 0.5), heading);
  EXPECT_GE(s3.along, 50.0);
  EXPECT_NEAR(s3.across, std::sqrt(3.0) * 0.0043, 0.02 * std::sqrt(3.0) * 0.0043);
  // Off: R as it is.
  EXPECT_EQ(course_map::without_position_prior(R, 0.0), R);
}

TEST(CourseMapFilter, LanePosePriorTakenOutKeepsCorrelatedAcrossAndHeading)
{
  // As a lane pose comes: lines on a straight seen 0.5 to 2.0 m ahead, each point measuring the
  // across offset plus its distance ahead times the heading (rows (0, 1, L) in the rover frame,
  // 10 mm), so across and heading are strongly correlated. Information in (across, yaw):
  // [[a, b], [b, c]].
  const double w = 1.0 / (0.01 * 0.01), prior_xy = 1.0 / (0.5 * 0.5), prior_yaw = 1.0 / std::pow(10.0 * kDeg, 2);
  double a = 0.0, b = 0.0, c = 0.0;
  for (const double L : {0.5, 1.0, 1.5, 2.0}) {
    a += w;
    b += w * L;
    c += w * L * L;
  }
  // Rover-frame covariance: the along variance, and the inverse of the (across, yaw) information.
  auto cov = [](double along, double ia, double ib, double ic) {
      const double det = ia * ic - ib * ib;
      return Mat3{along, 0, 0, 0, ic / det, -ib / det, 0, -ib / det, ia / det};
    };
  auto turned = [](const Mat3 & M, double h) {   // G M G^T, G = diag(R(h), 1)
      const double G[9] = {std::cos(h), -std::sin(h), 0, std::sin(h), std::cos(h), 0, 0, 0, 1};
      Mat3 out{};
      for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
          for (int k = 0; k < 3; ++k) {
            for (int l = 0; l < 3; ++l) {
              out[static_cast<std::size_t>(3 * i + j)] +=
                G[3 * i + k] * M[static_cast<std::size_t>(3 * k + l)] * G[3 * j + l];
            }
          }
        }
      }
      return out;
    };
  const double h = 30.0 * kDeg;
  const Mat3 published = turned(cov(1.0 / prior_xy, a + prior_xy, b, c + prior_yaw), h);
  const Mat3 want = cov(0.0, a, b, c + prior_yaw);   // the lines and the yaw prior alone
  ASSERT_LT(want[5] / std::sqrt(want[4] * want[8]), -0.9);
  const Mat3 got = turned(course_map::without_position_prior(published, 0.5), -h);
  EXPECT_GE(got[0], 50.0 * 50.0);
  EXPECT_NEAR(got[4], want[4], 1e-3 * want[4]);
  EXPECT_NEAR(got[5], want[5], 1e-3 * std::abs(want[5]));
  EXPECT_NEAR(got[8], want[8], 1e-3 * want[8]);
}

TEST(CourseMapFilter, LanePosesOnAStraightDoNotMakeAlongSurer)
{
  // 40 lane poses 0.7 m apart on a straight, each the filter's own estimate of the rover (zero
  // innovation) with the matcher's covariance and nothing from the lines along the lane. With the
  // matcher's prior in it every pose is a new measurement of 0.5 m along and the filter's sigma along
  // stays near a fixed value; without it the sigma along follows the odometry's drift.
  auto run = [](bool prior_out) {
      FilterOptions o;
      o.q_along_per_m = 0.053 * 0.053;
      CourseMapFilter f(o);
      f.update_fit(Transform2{0.0, 0.0, 0.0}, diag(0.05, 0.05, 1.0 * kDeg), 0.0);
      Transform2 q{0.0, 0.0, 0.0};
      for (int i = 0; i < 40; ++i) {
        q.x += 0.7;
        f.predict_motion(q, 0.7);
        const Transform2 z = compose(f.state(), q);
        Mat3 R = matcher_covariance(z.yaw, 0.0);
        if (prior_out) {
          R = course_map::without_position_prior(R, 0.5);
        }
        f.update_lane(z, R, q, 0.0);
      }
      Transform2 b;
      Mat3 C;
      course_map::base_from_state(f.state(), f.covariance(), q, b, C);
      return course_map::rover_sigmas(C, b.yaw).along;
    };
  const double with_prior = run(false), without_prior = run(true);
  std::printf("sigma along: with the prior %.4f m, without %.4f m\n", with_prior, without_prior);
  EXPECT_LT(with_prior, 0.17);
  const double expect = std::sqrt(0.05 * 0.05 + 0.053 * 0.053 * 28.0);
  EXPECT_NEAR(without_prior, expect, 0.05 * expect);
}
