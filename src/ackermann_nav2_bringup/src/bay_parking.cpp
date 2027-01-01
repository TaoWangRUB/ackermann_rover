#include "ackermann_nav2_bringup/bay_parking.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "ackermann_nav2_bringup/park_path_check.hpp"

namespace ackermann_nav2_bringup
{

namespace
{

constexpr double kTwoPi = 2.0 * M_PI;

double segmentDistance(double px, double py, const Point2 & a, const Point2 & b)
{
  const double dx = b.x - a.x, dy = b.y - a.y;
  const double l2 = dx * dx + dy * dy;
  double t = l2 > 0.0 ? ((px - a.x) * dx + (py - a.y) * dy) / l2 : 0.0;
  t = std::clamp(t, 0.0, 1.0);
  return std::hypot(px - a.x - t * dx, py - a.y - t * dy);
}

double polylineDistance(const std::vector<Point2> & line, double x, double y)
{
  double best = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i + 1 < line.size(); ++i) {
    best = std::min(best, segmentDistance(x, y, line[i], line[i + 1]));
  }
  if (line.size() == 1) {
    best = std::hypot(x - line[0].x, y - line[0].y);
  }
  return best;
}

double polygonEdgeDistance(const std::vector<Point2> & poly, double x, double y)
{
  double best = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < poly.size(); ++i) {
    best = std::min(best, segmentDistance(x, y, poly[i], poly[(i + 1) % poly.size()]));
  }
  return best;
}

double signedArea(const std::vector<Point2> & poly)
{
  double a = 0.0;
  for (std::size_t i = 0; i < poly.size(); ++i) {
    const Point2 & p = poly[i];
    const Point2 & q = poly[(i + 1) % poly.size()];
    a += p.x * q.y - q.x * p.y;
  }
  return 0.5 * a;
}

std::string fmt(double v, int decimals = 3)
{
  std::ostringstream s;
  s.setf(std::ios::fixed);
  s.precision(decimals);
  s << v;
  return s.str();
}

// One piece of a path in the direction of travel: an arc (turn +1 left, -1 right; value = angle)
// or a straight (turn 0; value = length).
struct Piece
{
  int turn{0};
  double value{0.0};
};

Pose2 advance(const Pose2 & p, const Piece & piece, double s, double radius)
{
  if (piece.turn == 0) {
    return {p.x + s * std::cos(p.yaw), p.y + s * std::sin(p.yaw), p.yaw};
  }
  const double d = piece.turn;
  const double h = p.yaw + d * s / radius;
  return {p.x + d * radius * (std::sin(h) - std::sin(p.yaw)),
    p.y - d * radius * (std::cos(h) - std::cos(p.yaw)), h};
}

double pieceLength(const Piece & piece, double radius)
{
  return piece.turn == 0 ? piece.value : piece.value * radius;
}

/// arc - straight - arc from p0 to p1 (headings of travel) with turns d1, d2. False: no such path.
bool dubins(const Pose2 & p0, const Pose2 & p1, int d1, int d2, double r, Piece out[3])
{
  const double c1x = p0.x - d1 * r * std::sin(p0.yaw), c1y = p0.y + d1 * r * std::cos(p0.yaw);
  const double c2x = p1.x - d2 * r * std::sin(p1.yaw), c2y = p1.y + d2 * r * std::cos(p1.yaw);
  const double vx = c2x - c1x, vy = c2y - c1y;
  const double dist = std::hypot(vx, vy);
  const double phi = std::atan2(vy, vx);
  double theta = phi, length = dist;
  if (d1 != d2) {
    if (dist < 1e-12) {
      return false;
    }
    const double s = (d1 - d2) * r / dist;
    if (std::fabs(s) > 1.0) {
      return false;
    }
    theta = phi + std::asin(s);
    length = dist * std::cos(theta - phi);
  }
  auto positive = [](double a) {
      a = std::fmod(a, kTwoPi);
      return a < 0.0 ? a + kTwoPi : a;
    };
  double a1 = positive(d1 * (theta - p0.yaw));
  double a2 = positive(d2 * (p1.yaw - theta));
  // An angle that is a full turn up to rounding is none.
  if (a1 > kTwoPi - 1e-9) {a1 = 0.0;}
  if (a2 > kTwoPi - 1e-9) {a2 = 0.0;}
  out[0] = {d1, a1};
  out[1] = {0, std::max(0.0, length)};
  out[2] = {d2, a2};
  return true;
}

/// Poses of travel along the pieces from p, at most spacing apart, each piece's end exact.
std::vector<Pose2> samplePieces(
  const Pose2 & p, const std::vector<Piece> & pieces, double radius, double spacing)
{
  std::vector<Pose2> out{p};
  Pose2 at = p;
  for (const auto & piece : pieces) {
    const double length = pieceLength(piece, radius);
    if (length < 1e-9) {
      continue;
    }
    const int n = std::max(1, static_cast<int>(std::ceil(length / spacing - 1e-9)));
    for (int k = 1; k <= n; ++k) {
      out.push_back(advance(at, piece, length * k / n, radius));
    }
    at = out.back();
  }
  return out;
}

std::string pieceText(const Piece & p)
{
  if (p.turn == 0) {
    return "straight " + fmt(p.value);
  }
  return std::string(p.turn > 0 ? "left " : "right ") + fmt(p.value * 180.0 / M_PI, 1) + " deg";
}

}  // namespace

double wrapAngle(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}

bool insidePolygon(const std::vector<Point2> & poly, double x, double y)
{
  if (poly.size() < 3) {
    return false;
  }
  if (polygonEdgeDistance(poly, x, y) < 1e-9) {
    return true;
  }
  bool in = false;
  for (std::size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
    const Point2 & a = poly[i];
    const Point2 & b = poly[j];
    if ((a.y > y) != (b.y > y) && x < (b.x - a.x) * (y - a.y) / (b.y - a.y) + a.x) {
      in = !in;
    }
  }
  return in;
}

LaneMapBays parseLaneMapBays(const std::string & json_text)
{
  LaneMapBays out;
  nlohmann::json j;
  try {
    j = nlohmann::json::parse(json_text);
  } catch (const std::exception & e) {
    out.error = std::string("not JSON: ") + e.what();
    return out;
  }
  try {
    out.frame_id = j.value("frame_id", std::string());
    const double lane_width = j.at("style").at("lane_width").get<double>();
    struct LanePiece
    {
      std::string id, road, direction, junction, opposite;
      std::vector<Point2> centre;
    };
    // junction and opposite are null where a piece has none.
    auto text = [](const nlohmann::json & piece, const char * key) {
        const auto it = piece.find(key);
        return it != piece.end() && it->is_string() ? it->get<std::string>() : std::string();
      };
    std::vector<LanePiece> lanes;
    for (const auto & p : j.at("pieces")) {
      if (p.value("kind", std::string()) != "lane") {
        continue;
      }
      LanePiece lp{p.at("id").get<std::string>(), p.value("road", std::string()),
        p.value("direction", std::string()), text(p, "junction"), text(p, "opposite"), {}};
      for (const auto & c : p.at("centre")) {
        lp.centre.push_back({c.at(0).get<double>(), c.at(1).get<double>()});
      }
      lanes.push_back(std::move(lp));
    }
    for (const auto & b : j.value("bays", nlohmann::json::array())) {
      Bay bay;
      bay.id = b.at("id").get<std::string>();
      const std::string kind = b.at("kind").get<std::string>();
      if (kind != "parallel" && kind != "perpendicular") {
        out.error = "bay " + bay.id + ": unknown kind '" + kind + "'";
        return out;
      }
      bay.parallel = kind == "parallel";
      for (const auto & c : b.at("polygon")) {
        bay.polygon.push_back({c.at(0).get<double>(), c.at(1).get<double>()});
      }
      const auto & pp = b.at("parked_pose");
      bay.parked = {pp.at("x").get<double>(), pp.at("y").get<double>(), pp.at("yaw").get<double>()};
      bay.lane_half_width = 0.5 * lane_width;
      const std::string road = b.value("road", std::string());
      // Right-hand traffic: the forward lane is right of the road's centre line.
      const std::string direction = b.value("side", std::string("right")) == "right" ?
        "forward" : "backward";
      double best = std::numeric_limits<double>::infinity();
      const LanePiece * own = nullptr;
      for (const auto & lp : lanes) {
        if (lp.road != road || lp.direction != direction || lp.centre.size() < 2) {
          continue;
        }
        const double d = polylineDistance(lp.centre, bay.parked.x, bay.parked.y);
        if (d < best) {
          best = d;
          bay.lane = lp.id;
          bay.lane_centre = lp.centre;
          own = &lp;
        }
      }
      if (bay.lane.empty()) {
        out.error = "bay " + bay.id + ": no " + direction + " lane of road '" + road + "' beside it";
        return out;
      }
      bay.lane_junction = own->junction;
      auto same = [](const Point2 & a, const Point2 & b) {
          return std::hypot(a.x - b.x, a.y - b.y) < 1e-3;   // the map is written in 0.1 mm
        };
      for (const auto & lp : lanes) {
        if (lp.centre.empty()) {
          continue;
        }
        if (lp.id == own->opposite) {
          bay.oncoming_lane = lp.id;
          bay.oncoming_centre = lp.centre;
        }
        if (lp.road == road && lp.direction == direction && !lp.junction.empty()) {
          if (same(lp.centre.back(), own->centre.front())) {
            bay.junction_before = lp.junction;
          }
          if (same(lp.centre.front(), own->centre.back())) {
            bay.junction_after = lp.junction;
          }
        }
      }
      if (bay.polygon.size() < 3) {
        out.error = "bay " + bay.id + ": polygon with fewer than 3 points";
        return out;
      }
      out.bays.push_back(std::move(bay));
    }
  } catch (const std::exception & e) {
    out.error = std::string("lane map without the expected keys: ") + e.what();
  }
  return out;
}

LaneMapBays loadLaneMapBays(const std::string & path)
{
  std::ifstream in(path);
  if (!in.good()) {
    LaneMapBays out;
    out.error = "cannot read the lane map '" + path + "'";
    return out;
  }
  std::stringstream text;
  text << in.rdbuf();
  LaneMapBays out = parseLaneMapBays(text.str());
  if (!out.ok()) {
    out.error = path + ": " + out.error;
  }
  return out;
}

const Bay * bayAt(const LaneMapBays & map, double x, double y)
{
  for (const auto & b : map.bays) {
    if (insidePolygon(b.polygon, x, y)) {
      return &b;
    }
  }
  return nullptr;
}

const Bay * bayById(const LaneMapBays & map, const std::string & id)
{
  for (const auto & b : map.bays) {
    if (b.id == id) {
      return &b;
    }
  }
  return nullptr;
}

bool handoverPose(
  const Bay & bay, double perpendicular_m, double parallel_m, Pose2 & out, std::string & error)
{
  const auto & c = bay.lane_centre;
  if (c.size() < 2) {
    error = "bay " + bay.id + ": lane " + bay.lane + " has no centre line";
    return false;
  }
  const std::string beside_junction = "bay " + bay.id + ": the hand-over point " +
    fmt(bay.parallel ? parallel_m : -perpendicular_m) + " m along the lane from the bay ";
  if (!bay.lane_junction.empty()) {
    error = beside_junction + "lies in the zone of junction " + bay.lane_junction + " (lane " +
      bay.lane + ")";
    return false;
  }
  // Stations along the centre line and the parked pose's projection.
  std::vector<double> s(c.size(), 0.0);
  for (std::size_t i = 1; i < c.size(); ++i) {
    s[i] = s[i - 1] + std::hypot(c[i].x - c[i - 1].x, c[i].y - c[i - 1].y);
  }
  double best = std::numeric_limits<double>::infinity(), s_bay = 0.0;
  for (std::size_t i = 0; i + 1 < c.size(); ++i) {
    const double dx = c[i + 1].x - c[i].x, dy = c[i + 1].y - c[i].y;
    const double l2 = dx * dx + dy * dy;
    if (l2 <= 0.0) {
      continue;
    }
    const double t = std::clamp(
      ((bay.parked.x - c[i].x) * dx + (bay.parked.y - c[i].y) * dy) / l2, 0.0, 1.0);
    const double d = std::hypot(bay.parked.x - c[i].x - t * dx, bay.parked.y - c[i].y - t * dy);
    if (d < best) {
      best = d;
      s_bay = s[i] + t * std::sqrt(l2);
    }
  }
  const double target = bay.parallel ? s_bay + parallel_m : s_bay - perpendicular_m;
  if (target < 0.0 || target > s.back()) {
    error = beside_junction + "is off lane " + bay.lane;
    const std::string & junction = target < 0.0 ? bay.junction_before : bay.junction_after;
    if (!junction.empty()) {
      error += ": in or beyond the zone of junction " + junction + ", which " +
        (target < 0.0 ? "ends where the lane starts" : "starts where the lane ends");
    }
    return false;
  }
  auto headingAt = [&](double st, Point2 & p) {
      std::size_t i = 0;
      while (i + 2 < c.size() && s[i + 1] < st) {
        ++i;
      }
      const double l = s[i + 1] - s[i];
      const double t = l > 0.0 ? (st - s[i]) / l : 0.0;
      p = {c[i].x + t * (c[i + 1].x - c[i].x), c[i].y + t * (c[i + 1].y - c[i].y)};
      return std::atan2(c[i + 1].y - c[i].y, c[i + 1].x - c[i].x);
    };
  Point2 p_bay, p_hand;
  const double h_bay = headingAt(s_bay, p_bay);
  const double h_hand = headingAt(target, p_hand);
  // Straight between the two: every segment between them has the same heading.
  const double s_lo = std::min(s_bay, target), s_hi = std::max(s_bay, target);
  for (std::size_t i = 0; i + 1 < c.size(); ++i) {
    if (s[i + 1] < s_lo || s[i] > s_hi || s[i + 1] - s[i] <= 0.0) {
      continue;
    }
    const double h = std::atan2(c[i + 1].y - c[i].y, c[i + 1].x - c[i].x);
    if (std::fabs(wrapAngle(h - h_bay)) > 0.01) {
      error = "bay " + bay.id + ": lane " + bay.lane + " is not straight between the bay and the "
        "hand-over point";
      return false;
    }
  }
  out = {p_hand.x, p_hand.y, h_hand};
  return true;
}

// ── the region "own lane + bay" ────────────────────────────────────────────────────────────

BayRegion::BayRegion(const Bay & bay, double x_min, double x_max, double y_min, double y_max)
: polygon_(bay.polygon), half_width_(bay.lane_half_width)
{
  constexpr double kEdgeStep = 0.005;
  constexpr double kEps = 1e-4;
  // The lane centre's segments near the area (1 m around it), so that the band's edge reaches
  // beyond the area and its cut ends are no edge.
  const auto & c = bay.lane_centre;
  for (std::size_t i = 0; i + 1 < c.size(); ++i) {
    auto near = [&](const Point2 & p) {
        return p.x > x_min - 1.0 && p.x < x_max + 1.0 && p.y > y_min - 1.0 && p.y < y_max + 1.0;
      };
    if (near(c[i]) || near(c[i + 1])) {
      if (centre_.empty() || centre_.back().x != c[i].x || centre_.back().y != c[i].y) {
        centre_.push_back(c[i]);
      }
      centre_.push_back(c[i + 1]);
    }
  }
  const double half = bay.lane_half_width;
  for (std::size_t i = 0; i + 1 < centre_.size(); ++i) {
    const Point2 & a = centre_[i];
    const Point2 & b = centre_[i + 1];
    const double l = std::hypot(b.x - a.x, b.y - a.y);
    if (l <= 0.0) {
      continue;
    }
    const double nx = -(b.y - a.y) / l, ny = (b.x - a.x) / l;
    const int n = std::max(1, static_cast<int>(std::ceil(l / kEdgeStep)));
    for (int side : {1, -1}) {
      for (int k = 0; k <= n; ++k) {
        const Point2 p{a.x + (b.x - a.x) * k / n + side * half * nx,
          a.y + (b.y - a.y) * k / n + side * half * ny};
        // On the seam with the bay: outside the band lies the bay, so no edge of the region.
        if (!insidePolygon(bay.polygon, p.x + side * kEps * nx, p.y + side * kEps * ny) &&
          polylineDistance(centre_, p.x, p.y) >= half - 1e-9)
        {
          edge_.push_back(p);
        }
      }
    }
  }
  const auto & poly = bay.polygon;
  const double orient = signedArea(poly) >= 0.0 ? 1.0 : -1.0;   // +1 counter-clockwise
  for (std::size_t i = 0; i < poly.size(); ++i) {
    const Point2 & a = poly[i];
    const Point2 & b = poly[(i + 1) % poly.size()];
    const double l = std::hypot(b.x - a.x, b.y - a.y);
    if (l <= 0.0) {
      continue;
    }
    const double nx = orient * (b.y - a.y) / l, ny = -orient * (b.x - a.x) / l;   // outward
    const int n = std::max(1, static_cast<int>(std::ceil(l / kEdgeStep)));
    for (int k = 0; k <= n; ++k) {
      const Point2 p{a.x + (b.x - a.x) * k / n, a.y + (b.y - a.y) * k / n};
      if (polylineDistance(centre_, p.x + kEps * nx, p.y + kEps * ny) >= half) {
        edge_.push_back(p);
      }
    }
  }
  // The grid over the area.
  cell_ = 0.01;
  x0_ = x_min;
  y0_ = y_min;
  nx_ = std::max(2, static_cast<int>(std::ceil((x_max - x_min) / cell_)) + 1);
  ny_ = std::max(2, static_cast<int>(std::ceil((y_max - y_min) / cell_)) + 1);
  grid_.resize(static_cast<std::size_t>(nx_) * static_cast<std::size_t>(ny_));
  for (int iy = 0; iy < ny_; ++iy) {
    for (int ix = 0; ix < nx_; ++ix) {
      grid_[static_cast<std::size_t>(iy) * nx_ + ix] =
        exactClearance(x0_ + ix * cell_, y0_ + iy * cell_);
    }
  }
}

double BayRegion::laneDistance(double x, double y) const
{
  return polylineDistance(centre_, x, y);
}

bool BayRegion::inside(double x, double y) const
{
  return laneDistance(x, y) < half_width_ || insidePolygon(polygon_, x, y);
}

double BayRegion::exactClearance(double x, double y) const
{
  double d = std::numeric_limits<double>::infinity();
  for (const auto & p : edge_) {
    d = std::min(d, (x - p.x) * (x - p.x) + (y - p.y) * (y - p.y));
  }
  d = std::sqrt(d);
  return inside(x, y) ? d : -d;
}

double BayRegion::clearance(double x, double y) const
{
  const double fx = (x - x0_) / cell_, fy = (y - y0_) / cell_;
  const int ix = static_cast<int>(std::floor(fx)), iy = static_cast<int>(std::floor(fy));
  if (ix < 0 || iy < 0 || ix + 1 >= nx_ || iy + 1 >= ny_) {
    return exactClearance(x, y);
  }
  const double tx = fx - ix, ty = fy - iy;
  auto g = [&](int i, int j) {return grid_[static_cast<std::size_t>(j) * nx_ + i];};
  return (1 - ty) * ((1 - tx) * g(ix, iy) + tx * g(ix + 1, iy)) +
         ty * ((1 - tx) * g(ix, iy + 1) + tx * g(ix + 1, iy + 1));
}

std::vector<Point2> outlinePoints(const Outline & o, double x, double y, double yaw, double step_m)
{
  const Point2 corners[4] = {{o.front_m, o.half_width_m}, {o.front_m, -o.half_width_m},
    {-o.rear_m, -o.half_width_m}, {-o.rear_m, o.half_width_m}};
  const double c = std::cos(yaw), s = std::sin(yaw);
  std::vector<Point2> out;
  for (int i = 0; i < 4; ++i) {
    const Point2 & a = corners[i];
    const Point2 & b = corners[(i + 1) % 4];
    const int n = std::max(1, static_cast<int>(std::ceil(std::hypot(b.x - a.x, b.y - a.y) / step_m)));
    for (int k = 0; k < n; ++k) {
      const double u = a.x + (b.x - a.x) * k / n, v = a.y + (b.y - a.y) * k / n;
      out.push_back({x + u * c - v * s, y + u * s + v * c});
    }
  }
  return out;
}

// ── the path ──────────────────────────────────────────────────────────────────────────────

namespace
{

/// A path into a bay turned round in time: the way out from its end to its start.
BayPathResult turnedRound(const BayPathResult & in)
{
  BayPathResult out;
  const std::size_t n = in.poses.size();
  out.poses.reserve(n);
  for (std::size_t i = n; i-- > 0;) {
    PathPose2 p = in.poses[i];
    p.direction = -p.direction;   // a part driven forward on the way in is driven in reverse out
    out.poses.push_back(p);
  }
  // in: poses[0..c] first part, [c..n-1] second; out: the second part first, ending at n-1-c.
  out.has_cusp = in.has_cusp;
  out.cusp_index = in.has_cusp ? n - 1 - in.cusp_index : n - 1;
  if (out.has_cusp) {
    // The cusp pose belongs to both parts and carries the first part's direction.
    out.poses[out.cusp_index].direction = out.poses.front().direction;
  }
  return out;
}

/// Where a search ran, for the text of a refusal.
constexpr const char * kOwnLane = "the own lane and the bay";
constexpr const char * kWholeRoad = "the whole road and the bay";

/// planBayPath; way_out: the check looks at the path as planBayExit drives it (turned round);
/// searched: the region `bay` stands for (kOwnLane, kWholeRoad).
BayPathResult planPath(
  const Pose2 & start, const Bay & bay, const BayPathParams & prm, const ParkPathCheck * check,
  bool way_out, const char * searched)
{
  BayPathResult res;   // with a check: first_room_m is kept to the end
  if (bay.parallel) {
    check = nullptr;   // the allowance is a perpendicular bay's (bay_parking.hpp)
  }
  auto driven = [&](const BayPathResult & in) {return way_out ? turnedRound(in) : in;};
  if (check != nullptr) {
    // The path without a look at obstacles first: where it keeps the allowance it is the answer.
    res = planPath(start, bay, prm, nullptr, way_out, searched);
    if (!res.ok) {
      return res;
    }
    const BayPathResult first = driven(res);
    const double room = check->room(first);
    if (check->keepsAllowance(first)) {
      res.room_m = room;
      return res;
    }
    res = BayPathResult();
    res.first_room_m = room;
  }
  const double r = prm.radius_m;
  const double flip = bay.parallel ? M_PI : 0.0;   // heading of travel = rover heading + flip
  // The area of the grid: the bay and the start, with room for the outline around them.
  double x_min = start.x, x_max = start.x, y_min = start.y, y_max = start.y;
  for (const auto & p : bay.polygon) {
    x_min = std::min(x_min, p.x);
    x_max = std::max(x_max, p.x);
    y_min = std::min(y_min, p.y);
    y_max = std::max(y_max, p.y);
  }
  const double grow = prm.outline.front_m + prm.outline.rear_m + 0.3;
  BayRegion region(bay, x_min - grow, x_max + grow, y_min - grow, y_max + grow);
  constexpr double kOutlineStep = 0.03;

  // Two clearances within this are a tie (tryWords takes the shorter path then).
  constexpr double kTie = 1e-6;
  // Smallest clearance of the outline along travel poses (rover heading = travel + flip); stops
  // early once it is below `floor` by more than a tie. An unfinished sweep must never look like
  // a tie: until 2026-12-28 it stopped at any value below the floor, and a candidate whose sweep
  // stopped within 1e-6 of it won as the shorter path with the rest of it unchecked (a way out of
  // A2 reported at 0.032 m cut the bay's corner by 0.031 m).
  auto sweep = [&](const std::vector<Pose2> & travel, double add_yaw, double floor) {
      double m = std::numeric_limits<double>::infinity();
      for (const auto & p : travel) {
        for (const auto & q : outlinePoints(prm.outline, p.x, p.y, p.yaw + add_yaw, kOutlineStep)) {
          m = std::min(m, region.clearance(q.x, q.y));
          if (m < floor - kTie) {
            return m;
          }
        }
      }
      return m;
    };

  const Pose2 p0{start.x, start.y, start.yaw + flip};
  const int n_lead = static_cast<int>(std::floor(prm.max_lead_m / prm.lead_step_m + 1e-9));
  const int n_pull = bay.parallel ?
    static_cast<int>(std::floor(prm.max_pull_m / prm.pull_step_m + 1e-9)) : 0;
  struct Best
  {
    bool found{false};
    double clearance{-std::numeric_limits<double>::infinity()};
    double room{-1.0};      // with a check: ParkPathCheck::room of a path that keeps the allowance
    double length{0.0};
    std::vector<Piece> pieces;
    double pull{0.0};
    Piece reverse{0, 0.0};   // perpendicular bay: the reverse arc before the pieces (value 0: none)
  };
  // The poses and the pieces' text of a candidate.
  auto build = [&](const Best & b) {
      BayPathResult res;
      std::ostringstream d;
      auto describe = [&](const std::vector<Piece> & pieces) {
          bool first = true;
          for (const auto & pc : pieces) {
            if (pieceLength(pc, r) < 1e-9) {
              continue;
            }
            d << (first ? "" : ", ") << pieceText(pc);
            first = false;
          }
        };
      if (b.reverse.value > 0.0) {
        // Perpendicular bay, reverse first: the arc in reverse up to the cusp, then forward.
        const Pose2 back{start.x, start.y, start.yaw + M_PI};
        for (const auto & p : samplePieces(back, {b.reverse}, r, prm.spacing_m)) {
          res.poses.push_back({p.x, p.y, wrapAngle(p.yaw + M_PI), -1});
        }
        res.poses.front() = {start.x, start.y, wrapAngle(start.yaw), -1};
        res.has_cusp = true;
        res.cusp_index = res.poses.size() - 1;
        const PathPose2 & c = res.poses.back();
        const Pose2 cusp{c.x, c.y, c.yaw};
        const std::vector<Pose2> fwd = samplePieces(cusp, b.pieces, r, prm.spacing_m);
        for (std::size_t i = 1; i < fwd.size(); ++i) {
          res.poses.push_back({fwd[i].x, fwd[i].y, wrapAngle(fwd[i].yaw), 1});
        }
        d << "reverse: " << pieceText(b.reverse) << "; then forward: ";
        describe(b.pieces);
      } else {
        // The chosen path's poses.
        const int dir1 = bay.parallel ? -1 : 1;
        for (const auto & p : samplePieces(p0, b.pieces, r, prm.spacing_m)) {
          res.poses.push_back({p.x, p.y, wrapAngle(p.yaw + flip), dir1});
        }
        res.poses.front() = {start.x, start.y, wrapAngle(start.yaw), dir1};
        d << (bay.parallel ? "reverse: " : "forward: ");
        describe(b.pieces);
        if (b.pull > 0.0) {
          res.has_cusp = true;
          res.cusp_index = res.poses.size() - 1;
          const Pose2 end{res.poses.back().x, res.poses.back().y, bay.parked.yaw};
          res.poses.back().yaw = bay.parked.yaw;
          const int n = std::max(1, static_cast<int>(std::ceil(b.pull / prm.spacing_m)));
          for (int k = 1; k <= n; ++k) {
            const double f = static_cast<double>(k) / n;
            res.poses.push_back({end.x + f * (bay.parked.x - end.x), end.y + f * (bay.parked.y - end.y),
                bay.parked.yaw, 1});
          }
          d << "; then forward: straight " << fmt(b.pull);
        } else {
          res.cusp_index = res.poses.size() - 1;
        }
      }
      // The end is the parked pose itself (the pieces end there up to rounding).
      res.poses.back().x = bay.parked.x;
      res.poses.back().y = bay.parked.y;
      res.poses.back().yaw = wrapAngle(bay.parked.yaw);
      res.description = d.str();
      return res;
    };
  // The pieces from `from` (heading of travel; rover heading = travel + add_yaw) to `end`: a
  // straight of 0..max_lead_m, then the four Dubins words. A candidate's clearance is the smaller
  // of `before` (the parts driven before or after it) and its own sweep; its length counts
  // `extra` more. It replaces `b` by D3's rule: larger clearance, ties to the shorter path. With a
  // check: of the candidates that keep min_clearance_m and the allowance the one with the most
  // room to the obstacles, ties to the shorter one.
  std::size_t inside = 0;      // with a check: candidates that keep min_clearance_m
  auto floorOf = [&](const Best & b) {return check != nullptr ? prm.min_clearance_m : b.clearance;};
  auto tryWords = [&](const Pose2 & from, const Pose2 & end, double add_yaw, double before,
      double extra, Best & b, double pull, const Piece & reverse) {
      for (int il = 0; il <= n_lead; ++il) {
        const double lead = il * prm.lead_step_m;
        const Pose2 q0 = advance(from, {0, lead}, lead, r);
        for (int d1 : {1, -1}) {
          for (int d2 : {1, -1}) {
            Piece w[3];
            if (!dubins(q0, end, d1, d2, r, w) || w[0].value > M_PI || w[2].value > M_PI) {
              continue;   // no such path, or a loop
            }
            std::vector<Piece> pieces{{0, lead}, w[0], w[1], w[2]};
            double length = extra;
            for (const auto & pc : pieces) {
              length += pieceLength(pc, r);
            }
            const double m = std::min(before,
                sweep(samplePieces(from, pieces, r, prm.spacing_m), add_yaw, floorOf(b)));
            if (check != nullptr) {
              if (m < prm.min_clearance_m) {
                continue;
              }
              ++inside;
              Best c;
              c.found = true;
              c.clearance = m;
              c.length = length;
              c.pieces = pieces;
              c.pull = pull;
              c.reverse = reverse;
              const BayPathResult path = driven(build(c));
              if (check->keepsAllowance(path)) {
                c.room = check->room(path);
                if (c.room > b.room + kTie ||
                  (std::fabs(c.room - b.room) <= kTie && length < b.length))
                {
                  b = c;
                }
              }
              continue;
            }
            if (!b.found || m > b.clearance + kTie ||
              (std::fabs(m - b.clearance) <= kTie && length < b.length))
            {
              b.found = true;
              b.clearance = m;
              b.length = length;
              b.pieces = pieces;
              b.pull = pull;
              b.reverse = reverse;
            }
          }
        }
      }
    };

  Best best;
  for (int ip = 0; ip <= n_pull; ++ip) {
    const double pull = ip * prm.pull_step_m;
    // Where the first part ends: the parked pose, or `pull` farther in the direction of travel.
    const Pose2 end{bay.parked.x + pull * std::cos(bay.parked.yaw + flip),
      bay.parked.y + pull * std::sin(bay.parked.yaw + flip), bay.parked.yaw + flip};
    double pull_clearance = std::numeric_limits<double>::infinity();
    if (pull > 0.0) {
      // The forward pull: rover heading = parked heading, from `end` to the parked pose.
      std::vector<Pose2> pts;
      const int n = std::max(1, static_cast<int>(std::ceil(pull / prm.spacing_m)));
      for (int k = 0; k <= n; ++k) {
        const double f = static_cast<double>(k) / n;
        pts.push_back({end.x + f * (bay.parked.x - end.x), end.y + f * (bay.parked.y - end.y),
            bay.parked.yaw});
      }
      pull_clearance = sweep(pts, 0.0, best.clearance);
      if (pull_clearance < best.clearance) {
        continue;
      }
    }
    tryWords(p0, end, flip, pull_clearance, pull, best, pull, {0, 0.0});
  }

  // A perpendicular bay without a forward-only path that keeps the margin: one reverse arc from
  // the start (either way, 1 deg steps), then the same forward pieces from where it ends (one
  // cusp). The outline check limits the arc, not the range of angles.
  Best reverse_first;
  if (check != nullptr) {
    reverse_first = best;   // both kinds compete for the most room
  }
  const bool try_reverse = !bay.parallel &&
    (check != nullptr || !best.found || best.clearance < prm.min_clearance_m);
  if (try_reverse) {
    const Pose2 back{start.x, start.y, start.yaw + M_PI};   // heading of travel in reverse
    const Pose2 parked{bay.parked.x, bay.parked.y, bay.parked.yaw};
    const int n_rev = static_cast<int>(
      std::floor(prm.max_reverse_deg / prm.reverse_step_deg + 1e-9));
    for (int d : {1, -1}) {
      for (int ia = 1; ia <= n_rev; ++ia) {
        const Piece arc{d, ia * prm.reverse_step_deg * M_PI / 180.0};
        const std::vector<Pose2> pts = samplePieces(back, {arc}, r, prm.spacing_m);
        const double arc_clearance = sweep(pts, M_PI, floorOf(reverse_first));
        if (arc_clearance < floorOf(reverse_first)) {
          continue;
        }
        const Pose2 cusp{pts.back().x, pts.back().y, pts.back().yaw - M_PI};   // rover heading
        tryWords(cusp, parked, 0.0, arc_clearance, pieceLength(arc, r), reverse_first, 0.0, arc);
      }
    }
  }

  const std::string where = "into bay " + bay.id + " (" + (bay.parallel ? "parallel, reverse" :
    "perpendicular, nose in") + ") from (" + fmt(start.x) + ", " + fmt(start.y) + ", " +
    fmt(start.yaw * 180.0 / M_PI, 1) + " deg)";
  if (check != nullptr) {
    if (try_reverse) {
      best = reverse_first;
    }
    if (!best.found) {
      const ParkCheckParams & c = check->params();
      res.error = "no path " + where + " leaves room beside the obstacles on the costmap: the parking "
        "controller's collision check has to stay free with the rover up to " + fmt(c.offset_m) +
        " m beside the path and " + fmt(c.heading_rad * 180.0 / M_PI, 1) + " deg off it, and it does "
        "on none of the " + std::to_string(inside) + " paths inside " + searched + " (the one with the "
        "largest lane clearance, chosen without looking at obstacles, has " + fmt(res.first_room_m) +
        " m of room)";
      res.no_room = true;
      return res;
    }
  } else if (reverse_first.found && reverse_first.clearance >= prm.min_clearance_m) {
    best = reverse_first;
  } else if (try_reverse) {
    if (!best.found && !reverse_first.found) {
      res.error = "no path " + where + ": no arc-straight-arc path with radius " + fmt(r, 2) +
        " m, forward only or after one reverse arc";
      return res;
    }
    auto text = [](const Best & b) {return b.found ? fmt(b.clearance) + " m" : std::string("none");};
    res.error = "no path " + where + " keeps the rover's outline inside the lane and the bay: "
      "best clearance " + text(best) + " forward only, " + text(reverse_first) +
      " after one reverse arc, needs " + fmt(prm.min_clearance_m) + " m";
    res.clearance_m = std::max(best.found ? best.clearance : -1e9,
        reverse_first.found ? reverse_first.clearance : -1e9);
    return res;
  }
  if (!best.found) {
    res.error = "no path " + where + ": no arc-straight-arc path with radius " + fmt(r, 2) + " m";
    return res;
  }
  if (best.clearance < prm.min_clearance_m) {
    res.error = "no path " + where + " keeps the rover's outline inside the lane and the bay: "
      "best clearance " + fmt(best.clearance) + " m, needs " + fmt(prm.min_clearance_m) + " m";
    res.clearance_m = best.clearance;
    return res;
  }

  const double first_room = res.first_room_m;
  res = build(best);
  res.ok = true;
  res.first_room_m = first_room;
  res.clearance_m = best.clearance;
  res.length_m = best.length;
  std::ostringstream d;
  d << res.description << " (" << fmt(best.length) << " m, radius " << fmt(r, 2) << " m, clearance " <<
    fmt(best.clearance) << " m)";
  res.room_m = best.room;
  res.description = d.str();
  return res;
}

/// planBayExit inside one region (bay.lane_centre +- lane_half_width, and the bay), named by searched.
BayPathResult exitInRegion(
  const Pose2 & start, const Pose2 & exit, const Bay & bay, const BayPathParams & params,
  const ParkPathCheck * check, const char * searched)
{
  // The way in from the exit pose that ends where the rover stands, then turned round in time.
  // planBayPath has at most one cusp (a parallel bay's pull or a perpendicular bay's reverse arc
  // first), so the way out has too.
  Bay here = bay;
  here.parked = start;
  const BayPathResult in = planPath(exit, here, params, check, true, searched);
  BayPathResult out;
  const std::string where = "no path out of bay " + bay.id + " to the exit pose (" + fmt(exit.x) +
    ", " + fmt(exit.y) + ", " + fmt(exit.yaw * 180.0 / M_PI, 1) + " deg)";
  if (!in.ok) {
    out.error = where + ": " + in.error;
    out.clearance_m = in.clearance_m;
    out.no_room = in.no_room;
    return out;
  }
  out = turnedRound(in);
  out.poses.front() = {start.x, start.y, wrapAngle(start.yaw), out.poses.front().direction};
  out.poses.back() = {exit.x, exit.y, wrapAngle(exit.yaw), out.poses.back().direction};
  out.ok = true;
  out.clearance_m = in.clearance_m;
  out.length_m = in.length_m;
  out.room_m = in.room_m;
  out.first_room_m = in.first_room_m;
  out.description = "out of bay " + bay.id + " to (" + fmt(exit.x) + ", " + fmt(exit.y) + ", " +
    fmt(exit.yaw * 180.0 / M_PI, 1) + " deg), the way in from there driven backwards: " +
    in.description;
  return out;
}

/// The point and heading of a polyline (two points or more) at a station (clamped to its ends).
Pose2 poseAt(const std::vector<Point2> & c, double station)
{
  double left = std::max(0.0, station);
  for (std::size_t i = 0; i + 1 < c.size(); ++i) {
    const double dx = c[i + 1].x - c[i].x, dy = c[i + 1].y - c[i].y;
    const double l = std::hypot(dx, dy);
    if (l > 0.0 && (left <= l || i + 2 == c.size())) {
      const double t = std::min(left / l, 1.0);
      return {c[i].x + t * dx, c[i].y + t * dy, std::atan2(dy, dx)};
    }
    left -= l;
  }
  return {c.back().x, c.back().y, 0.0};
}

/// Station of the nearest point of a polyline and the signed offset from it (positive left).
void project(const std::vector<Point2> & c, double x, double y, double & station, double & left)
{
  double best = std::numeric_limits<double>::infinity(), s = 0.0;
  station = left = 0.0;
  for (std::size_t i = 0; i + 1 < c.size(); ++i) {
    const double dx = c[i + 1].x - c[i].x, dy = c[i + 1].y - c[i].y;
    const double l = std::hypot(dx, dy);
    if (l <= 0.0) {
      continue;
    }
    const double d = segmentDistance(x, y, c[i], c[i + 1]);
    if (d < best) {
      best = d;
      station = s + std::clamp(((x - c[i].x) * dx + (y - c[i].y) * dy) / l, 0.0, l);
      left = std::copysign(d, dx * (y - c[i].y) - dy * (x - c[i].x));
    }
    s += l;
  }
}

/// The polyline moved to its left by d (each point along the normal of its neighbours' chord).
std::vector<Point2> movedLeft(const std::vector<Point2> & c, double d)
{
  std::vector<Point2> out;
  for (std::size_t i = 0; i < c.size(); ++i) {
    const Point2 & a = c[i > 0 ? i - 1 : 0];
    const Point2 & b = c[std::min(i + 1, c.size() - 1)];
    const double l = std::hypot(b.x - a.x, b.y - a.y);
    out.push_back(l > 0.0 ?
      Point2{c[i].x - d * (b.y - a.y) / l, c[i].y + d * (b.x - a.x) / l} : c[i]);
  }
  return out;
}

}  // namespace

BayPathResult planBayPath(
  const Pose2 & start, const Bay & bay, const BayPathParams & params, const ParkPathCheck * check)
{
  return planPath(start, bay, params, check, false, kOwnLane);
}

BayPathResult planBayExit(
  const Pose2 & start, const Pose2 & exit, const Bay & bay, const BayPathParams & params,
  bool whole_road, const ParkPathCheck * check)
{
  BayPathResult own = exitInRegion(start, exit, bay, params, check, kOwnLane);
  if (own.ok || !whole_road) {
    return own;
  }
  // The oncoming lane has to lie beside the own one, line to line, at the bay: seen from it, the
  // own lane's centre one lane width to the left (right-hand traffic, opposite directions).
  if (bay.lane_centre.size() < 2 || bay.oncoming_centre.size() < 2) {
    own.error += "; no oncoming lane beside it";
    return own;
  }
  double s_bay = 0.0, s_oncoming = 0.0, left = 0.0;
  project(bay.lane_centre, bay.parked.x, bay.parked.y, s_bay, left);
  const Pose2 beside = poseAt(bay.lane_centre, s_bay);
  project(bay.oncoming_centre, beside.x, beside.y, s_oncoming, left);
  if (std::fabs(left - 2.0 * bay.lane_half_width) > 0.01) {
    own.error += "; the oncoming lane " + bay.oncoming_lane + " does not lie beside the own one";
    return own;
  }
  Bay road = bay;
  road.lane_centre = movedLeft(bay.lane_centre, bay.lane_half_width);
  road.lane_half_width = 2.0 * bay.lane_half_width;
  BayPathResult out = exitInRegion(start, exit, road, params, check, kWholeRoad);
  if (!out.ok) {
    own.error += !out.no_room ? "; over the whole road (with the oncoming lane) the best "
      "clearance is " + fmt(out.clearance_m) + " m" : "; over the whole road: " + out.error;
    own.clearance_m = std::max(own.clearance_m, out.clearance_m);
    return own;
  }
  // How far over the line, and the stretch of road the outline sweeps.
  double s_lo = std::numeric_limits<double>::infinity(), s_hi = -s_lo;
  for (const auto & p : out.poses) {
    for (const auto & q : outlinePoints(params.outline, p.x, p.y, p.yaw, 0.01)) {
      double s = 0.0, l = 0.0;
      project(bay.lane_centre, q.x, q.y, s, l);
      s_lo = std::min(s_lo, s);
      s_hi = std::max(s_hi, s);
      out.oncoming_m = std::max(out.oncoming_m, l - bay.lane_half_width);
    }
  }
  if (out.oncoming_m > 0.0) {
    out.uses_oncoming_lane = true;
    // The lane is straight here (handoverPose refuses it otherwise): two ends give the area.
    const double w = bay.lane_half_width;
    const Pose2 a = poseAt(bay.lane_centre, s_lo), b = poseAt(bay.lane_centre, s_hi);
    auto leftOf = [](const Pose2 & p, double d) {
        return Point2{p.x - d * std::sin(p.yaw), p.y + d * std::cos(p.yaw)};
      };
    out.oncoming_area = {leftOf(a, w), leftOf(b, w), leftOf(b, 3.0 * w), leftOf(a, 3.0 * w)};
  }
  out.description += "; over the line to the oncoming lane " + bay.oncoming_lane + " by up to " +
    fmt(out.oncoming_m) + " m (inside the own lane: " + (!own.no_room ? "best clearance " +
    fmt(own.clearance_m) + " m" : std::string("no room beside the obstacles")) + ")";
  return out;
}

AreaCells cellsInArea(
  const std::vector<unsigned char> & data, std::size_t size_x, std::size_t size_y,
  double resolution, double origin_x, double origin_y, const std::vector<Point2> & area)
{
  AreaCells out;
  if (area.size() < 3 || !(resolution > 0.0) || size_x == 0 || size_y == 0 ||
    data.size() != size_x * size_y)
  {
    return out;
  }
  double x_lo = area[0].x, x_hi = x_lo, y_lo = area[0].y, y_hi = y_lo;
  for (const auto & p : area) {
    x_lo = std::min(x_lo, p.x);
    x_hi = std::max(x_hi, p.x);
    y_lo = std::min(y_lo, p.y);
    y_hi = std::max(y_hi, p.y);
  }
  const auto index = [&](double v, double origin) {
      return static_cast<long>(std::floor((v - origin) / resolution));
    };
  for (long j = index(y_lo, origin_y); j <= index(y_hi, origin_y); ++j) {
    for (long i = index(x_lo, origin_x); i <= index(x_hi, origin_x); ++i) {
      const Point2 at{origin_x + (static_cast<double>(i) + 0.5) * resolution,
        origin_y + (static_cast<double>(j) + 0.5) * resolution};
      if (!insidePolygon(area, at.x, at.y)) {
        continue;
      }
      if (i < 0 || j < 0 || i >= static_cast<long>(size_x) || j >= static_cast<long>(size_y)) {
        ++out.off_map;
        continue;
      }
      ++out.cells;
      const unsigned char cost =
        data[static_cast<std::size_t>(j) * size_x + static_cast<std::size_t>(i)];
      if (cost == 254) {
        if (out.lethal++ == 0) {
          out.first_lethal = at;
        }
      } else if (cost == 255) {
        ++out.unknown;
      }
    }
  }
  return out;
}

std::string roomText(const BayPathResult & r)
{
  if (r.room_m < 0.0) {
    return "";
  }
  return "; room to the obstacles' cells " + std::string(r.room_m >= ParkPathCheck::kFar ?
           "more than " : "") + fmt(r.room_m) + " m, " + (r.first_room_m < 0.0 ?
         "path as without obstacles" : "another path than without obstacles (that one: " +
         fmt(r.first_room_m) + " m)");
}

ParkError parkError(const Pose2 & pose, const Bay & bay)
{
  const double dx = pose.x - bay.parked.x, dy = pose.y - bay.parked.y;
  const double c = std::cos(bay.parked.yaw), s = std::sin(bay.parked.yaw);
  return {c * dx + s * dy, -s * dx + c * dy, wrapAngle(pose.yaw - bay.parked.yaw)};
}

bool parkedWithin(const ParkError & e, const ParkLimits & l, std::string & text)
{
  const bool ok = std::fabs(e.along_m) <= l.along_m && std::fabs(e.across_m) <= l.across_m &&
    std::fabs(e.yaw_rad) <= l.yaw_rad;
  text = "along " + fmt(e.along_m) + " m (limit " + fmt(l.along_m) + "), across " +
    fmt(e.across_m) + " m (limit " + fmt(l.across_m) + "), heading " +
    fmt(e.yaw_rad * 180.0 / M_PI, 1) + " deg (limit " + fmt(l.yaw_rad * 180.0 / M_PI, 1) + ")";
  return ok;
}

}  // namespace ackermann_nav2_bringup
