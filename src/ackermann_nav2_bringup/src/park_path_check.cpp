#include "ackermann_nav2_bringup/park_path_check.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <vector>

namespace ackermann_nav2_bringup
{

namespace
{

constexpr unsigned char kLethal = 254;

double pointSegment(const Point2 & p, const Point2 & a, const Point2 & b)
{
  const double dx = b.x - a.x, dy = b.y - a.y, l2 = dx * dx + dy * dy;
  const double t = l2 > 0.0 ? std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / l2, 0.0, 1.0) : 0.0;
  return std::hypot(p.x - a.x - t * dx, p.y - a.y - t * dy);
}

double side(const Point2 & a, const Point2 & b, const Point2 & c)
{
  return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

double segmentSegment(const Point2 & p, const Point2 & q, const Point2 & a, const Point2 & b)
{
  if (side(p, q, a) * side(p, q, b) < 0.0 && side(a, b, p) * side(a, b, q) < 0.0) {
    return 0.0;
  }
  return std::min({pointSegment(p, a, b), pointSegment(q, a, b), pointSegment(a, p, q),
      pointSegment(b, p, q)});
}

/// The padded footprint's corners at a pose (Nav2's padFootprint moves each corner outwards by the
/// padding in x and in y).
std::array<Point2, 4> corners(const ParkCheckParams & prm, const Pose2 & p)
{
  const double f = prm.outline.front_m + prm.padding_m, r = prm.outline.rear_m + prm.padding_m;
  const double h = prm.outline.half_width_m + prm.padding_m;
  const double c = std::cos(p.yaw), s = std::sin(p.yaw);
  const std::array<Point2, 4> body{{{f, h}, {f, -h}, {-r, -h}, {-r, h}}};   // nav2_params.yaml's order
  std::array<Point2, 4> out;
  for (std::size_t i = 0; i < 4; ++i) {
    out[i] = {p.x + body[i].x * c - body[i].y * s, p.y + body[i].x * s + body[i].y * c};
  }
  return out;
}

}  // namespace

ParkPathCheck::ParkPathCheck(
  const std::vector<unsigned char> & data, std::size_t size_x, std::size_t size_y,
  double resolution, double origin_x, double origin_y, const Pose2 & to_costmap,
  const ParkCheckParams & params)
: params_(params)
{
  if (!(resolution > 0.0) || size_x == 0 || size_y == 0 || data.size() != size_x * size_y ||
    !(params.speed_mps > 0.0) || !(params.lookahead_m > 0.0))
  {
    return;
  }
  ok_ = true;
  data_ = data;
  nx_ = static_cast<long>(size_x);
  ny_ = static_cast<long>(size_y);
  res_ = resolution;
  ox_ = origin_x;
  oy_ = origin_y;
  frame_ = to_costmap;
  reach_ = std::hypot(
    std::max(params.outline.front_m, params.outline.rear_m) + params.padding_m,
    params.outline.half_width_m + params.padding_m);
  for (long j = 0; j < ny_; ++j) {
    for (long i = 0; i < nx_; ++i) {
      if (lethal(i, j)) {
        obstacles_.push_back({ox_ + (static_cast<double>(i) + 0.5) * res_,
            oy_ + (static_cast<double>(j) + 0.5) * res_});
      }
    }
  }
}

bool ParkPathCheck::lethal(long i, long j) const
{
  // Off the map is no obstacle here: covers() tells whether the path stays on it.
  return i >= 0 && j >= 0 && i < nx_ && j < ny_ &&
         data_[static_cast<std::size_t>(j * nx_ + i)] == kLethal;
}

Pose2 ParkPathCheck::toCostmap(const Pose2 & p) const
{
  const double c = std::cos(frame_.yaw), s = std::sin(frame_.yaw);
  return {frame_.x + c * p.x - s * p.y, frame_.y + s * p.x + c * p.y, frame_.yaw + p.yaw};
}

bool ParkPathCheck::nearObstacle(const Pose2 & p) const
{
  const double d = reach_ + 2.0 * res_, d2 = d * d;   // a line of cells strays at most one cell
  return std::any_of(obstacles_.begin(), obstacles_.end(), [&](const Point2 & o) {
             return (o.x - p.x) * (o.x - p.x) + (o.y - p.y) * (o.y - p.y) < d2;
           });
}

bool ParkPathCheck::touches(const Pose2 & p) const
{
  if (!nearObstacle(p)) {
    return false;
  }
  const auto poly = corners(params_, p);
  std::array<long, 4> cx, cy;
  for (std::size_t k = 0; k < 4; ++k) {
    cx[k] = static_cast<long>(std::floor((poly[k].x - ox_) / res_));
    cy[k] = static_cast<long>(std::floor((poly[k].y - oy_) / res_));
  }
  for (std::size_t k = 0; k < 4; ++k) {
    // nav2_util::LineIterator between the corners' cells. The direction matters, a line back can take
    // other cells: footprintCost draws the closing edge from the first corner to the last one.
    const std::size_t first = k < 3 ? k : 0, last = k < 3 ? k + 1 : 3;
    long x = cx[first], y = cy[first];
    const long x1 = cx[last], y1 = cy[last];
    const long dx = std::labs(x1 - x), dy = std::labs(y1 - y);
    const long sx = x1 >= x ? 1 : -1, sy = y1 >= y ? 1 : -1;
    const bool along_x = dx >= dy;
    const long den = along_x ? dx : dy, add = along_x ? dy : dx;
    long num = den / 2;
    for (long n = 0; n <= den; ++n) {
      if (lethal(x, y)) {
        return true;
      }
      num += add;
      if (num >= den) {
        num -= den;
        (along_x ? y : x) += along_x ? sy : sx;
      }
      (along_x ? x : y) += along_x ? sx : sy;
    }
  }
  return false;
}

double ParkPathCheck::distance(const Pose2 & p) const
{
  double best = kFar;
  const auto poly = corners(params_, p);
  const double h = 0.5 * res_;
  for (const auto & o : obstacles_) {
    if (std::hypot(o.x - p.x, o.y - p.y) - reach_ - res_ > best) {
      continue;
    }
    const std::array<Point2, 4> cell{{{o.x + h, o.y + h}, {o.x - h, o.y + h}, {o.x - h, o.y - h},
      {o.x + h, o.y - h}}};
    for (std::size_t i = 0; i < 4; ++i) {
      for (std::size_t j = 0; j < 4; ++j) {
        best = std::min(best,
            segmentSegment(poly[i], poly[(i + 1) % 4], cell[j], cell[(j + 1) % 4]));
      }
    }
  }
  return best;
}

std::vector<Pose2> ParkPathCheck::projection(
  const Pose2 & rover, const std::vector<PathPose2> & path, std::size_t from, std::size_t to) const
{
  const double c = std::cos(rover.yaw), s = std::sin(rover.yaw);
  auto local = [&](std::size_t i) {
      const double dx = path[i].x - rover.x, dy = path[i].y - rover.y;
      return Point2{dx * c + dy * s, -dx * s + dy * c};
    };
  // transformGlobalPlan: from the pose nearest to the rover on, always two poses or more.
  std::size_t begin = from;
  double nearest = std::numeric_limits<double>::infinity();
  for (std::size_t i = from; i <= to; ++i) {
    const double d = std::hypot(path[i].x - rover.x, path[i].y - rover.y);
    if (d < nearest) {
      nearest = d;
      begin = i;
    }
  }
  if (begin == to && to > from) {
    begin = to - 1;
  }
  // getLookAheadPoint: where the path leaves the circle around the rover, else its last pose.
  const double look = params_.lookahead_m;
  Point2 carrot = local(to);
  Point2 before{};
  for (std::size_t i = begin; i <= to; ++i) {
    const Point2 p = local(i);
    if (std::hypot(p.x, p.y) >= look) {
      carrot = p;
      if (i > begin) {
        const double dx = p.x - before.x, dy = p.y - before.y;
        const double a = dx * dx + dy * dy, b = 2.0 * (before.x * dx + before.y * dy);
        const double q = before.x * before.x + before.y * before.y - look * look;
        const double t = (-b + std::sqrt(std::max(0.0, b * b - 4.0 * a * q))) / (2.0 * a);
        carrot = {before.x + t * dx, before.y + t * dy};
      }
      break;
    }
    before = p;
  }
  const double d2 = carrot.x * carrot.x + carrot.y * carrot.y;
  const double curvature = d2 > 0.001 ? 2.0 * carrot.y / d2 : 0.0;   // calculateCurvature
  const double v = carrot.x >= 0.0 ? params_.speed_mps : -params_.speed_mps;   // allow_reversing
  const double w = v * curvature, reach = std::sqrt(d2);
  // isCollisionImminent: position first with the old heading, then the heading.
  Pose2 at = toCostmap(rover);
  const Pose2 start = at;
  std::vector<Pose2> out{at};
  const double dt = res_ / std::fabs(v);
  int i = 1;
  while (i * dt < params_.horizon_s) {
    ++i;
    at.x += dt * v * std::cos(at.yaw);
    at.y += dt * v * std::sin(at.yaw);
    at.yaw += dt * w;
    if (std::hypot(at.x - start.x, at.y - start.y) > reach) {
      break;
    }
    out.push_back(at);
  }
  return out;
}

bool ParkPathCheck::stops(
  const Pose2 & rover, const std::vector<PathPose2> & path, std::size_t from, std::size_t to) const
{
  const auto poses = projection(rover, path, from, to);
  return std::any_of(poses.begin(), poses.end(), [&](const Pose2 & p) {return touches(p);});
}

namespace
{

/// The parts of a path: poses [0, cusp_index] and [cusp_index, last].
template<typename F>
bool allParts(const BayPathResult & r, const F & holds)
{
  if (r.poses.empty()) {
    return false;
  }
  return holds(std::size_t{0}, r.cusp_index) &&
         (!r.has_cusp || holds(r.cusp_index, r.poses.size() - 1));
}

}  // namespace

bool ParkPathCheck::keepsAllowance(const BayPathResult & r) const
{
  return allParts(r, [&](std::size_t from, std::size_t to) {
             for (std::size_t i = from; i <= to; ++i) {
               const PathPose2 & p = r.poses[i];
               for (double o : {0.0, params_.offset_m, -params_.offset_m}) {
                 for (double h : {0.0, params_.heading_rad, -params_.heading_rad}) {
                   const Pose2 rover{p.x - o * std::sin(p.yaw), p.y + o * std::cos(p.yaw), p.yaw + h};
                   if (stops(rover, r.poses, from, to)) {
                     return false;
                   }
                 }
               }
             }
             return true;
           });
}

bool ParkPathCheck::covers(const BayPathResult & r) const
{
  // A projected pose is at most the look-ahead distance from the rover's, a corner reach_ from it.
  const double d = params_.lookahead_m + params_.offset_m + reach_;
  return !r.poses.empty() && std::all_of(r.poses.begin(), r.poses.end(), [&](const PathPose2 & q) {
             const Pose2 p = toCostmap({q.x, q.y, q.yaw});
             return p.x - d >= ox_ && p.y - d >= oy_ &&
                    p.x + d <= ox_ + static_cast<double>(nx_) * res_ &&
                    p.y + d <= oy_ + static_cast<double>(ny_) * res_;
           });
}

double ParkPathCheck::room(const BayPathResult & r) const
{
  double best = kFar;
  allParts(r, [&](std::size_t from, std::size_t to) {
      for (std::size_t i = from; i <= to; ++i) {
        for (const auto & p : projection({r.poses[i].x, r.poses[i].y, r.poses[i].yaw}, r.poses, from, to)) {
          best = std::min(best, distance(p));
        }
      }
      return true;
    });
  return best;
}

}  // namespace ackermann_nav2_bringup
