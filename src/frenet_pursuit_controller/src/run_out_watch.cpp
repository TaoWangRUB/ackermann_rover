#include "frenet_pursuit_controller/run_out_watch.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "frenet_pursuit_controller/lane_corridor.hpp"

namespace frenet_pursuit_controller
{

namespace
{

double cross(double ax, double ay, double bx, double by) {return ax * by - ay * bx;}

/// The segments p1-p2 and q1-q2 meet (touching counts).
bool segmentsMeet(const Point2 & p1, const Point2 & p2, const Point2 & q1, const Point2 & q2)
{
  const double d1 = cross(q2.x - q1.x, q2.y - q1.y, p1.x - q1.x, p1.y - q1.y);
  const double d2 = cross(q2.x - q1.x, q2.y - q1.y, p2.x - q1.x, p2.y - q1.y);
  const double d3 = cross(p2.x - p1.x, p2.y - p1.y, q1.x - p1.x, q1.y - p1.y);
  const double d4 = cross(p2.x - p1.x, p2.y - p1.y, q2.x - p1.x, q2.y - p1.y);
  if (((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0)) &&
    ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0)))
  {
    return true;
  }
  // Touching or collinear: an end point on the other segment.
  const auto on = [](const Point2 & a, const Point2 & b, const Point2 & c, double d) {
      return std::fabs(d) < 1e-12 && c.x >= std::min(a.x, b.x) - 1e-12 &&
             c.x <= std::max(a.x, b.x) + 1e-12 && c.y >= std::min(a.y, b.y) - 1e-12 &&
             c.y <= std::max(a.y, b.y) + 1e-12;
    };
  return on(q1, q2, p1, d1) || on(q1, q2, p2, d2) || on(p1, p2, q1, d3) || on(p1, p2, q2, d4);
}

/// The two polygons overlap or touch (edges meet, or one holds a vertex of the other).
bool polygonsMeet(const std::vector<Point2> & a, const std::vector<Point2> & b)
{
  for (std::size_t i = 0; i < a.size(); ++i) {
    const Point2 & p1 = a[i];
    const Point2 & p2 = a[(i + 1) % a.size()];
    for (std::size_t j = 0; j < b.size(); ++j) {
      if (segmentsMeet(p1, p2, b[j], b[(j + 1) % b.size()])) {
        return true;
      }
    }
  }
  return pointInPolygon(a, b.front().x, b.front().y) || pointInPolygon(b, a.front().x, a.front().y);
}

}  // namespace

void RunOutWatch::clear()
{
  tracks_.clear();
  lines_.clear();
  strips_.clear();
  crossers_.clear();
  crosser_extents_.clear();
}

void RunOutWatch::beginCycle(const RunOutCycle & cycle)
{
  c_ = cycle;
  // The box around the reference ahead, as wide as the watched strip: the scan's points outside
  // it are dropped before any projection.
  const double w = c_.oncoming ? std::max(c_.road_half_width, c_.half_width + p_.width_m) :
    c_.half_width + p_.width_m;
  box_x0_ = box_y0_ = std::numeric_limits<double>::infinity();
  box_x1_ = box_y1_ = -std::numeric_limits<double>::infinity();
  for (const auto & q : c_.reference) {
    box_x0_ = std::min(box_x0_, q.x - w);
    box_x1_ = std::max(box_x1_, q.x + w);
    box_y0_ = std::min(box_y0_, q.y - w);
    box_y1_ = std::max(box_y1_, q.y + w);
  }
}

bool RunOutWatch::project(double x, double y, double * s, double * d) const
{
  const auto & r = c_.reference;
  double best = std::numeric_limits<double>::infinity();
  bool found = false;
  for (std::size_t i = 0; i + 1 < r.size(); ++i) {
    const double vx = r[i + 1].x - r[i].x;
    const double vy = r[i + 1].y - r[i].y;
    const double l2 = vx * vx + vy * vy;
    if (l2 < 1e-12) {
      continue;
    }
    const double u = ((x - r[i].x) * vx + (y - r[i].y) * vy) / l2;
    // Before the reference's start the first segment is left out. With three stations or more the
    // segment after it then takes the point, held at its start: a point behind base_link gets the
    // second station (its distance is still that from the line). Only a reference of two stations
    // returns false. evaluate() uses no track whose last place is at most the footprint's front
    // ahead; the crossing objects ask behindBase(). Beyond the reference's end the last segment is
    // carried on: the point is as near to it as to its end, its station lies past the end.
    if (i == 0 && u < 0.0) {
      continue;
    }
    const bool beyond = i + 2 == r.size() && u > 1.0;
    const double uc = std::clamp(u, 0.0, 1.0);
    const double px = r[i].x + uc * vx;
    const double py = r[i].y + uc * vy;
    const double dist2 = (x - px) * (x - px) + (y - py) * (y - py);
    if (dist2 < best) {
      best = dist2;
      *s = r[i].s + (beyond ? u : uc) * (r[i + 1].s - r[i].s);
      *d = cross(vx, vy, x - r[i].x, y - r[i].y) / std::sqrt(l2);
      found = true;
    }
  }
  return found;
}

bool RunOutWatch::behindBase(const Point2 & q) const
{
  const auto & r = c_.reference;
  double s = 0.0, d = 0.0;
  if (project(q.x, q.y, &s, &d) && s > r[1].s + 1e-9) {
    return false;   // beside a later part of the path (one that turns back): ahead
  }
  const double vx = r[1].x - r[0].x;
  const double vy = r[1].y - r[0].y;
  const double l = std::max(1e-12, std::hypot(vx, vy));
  return r[0].s + ((q.x - r[0].x) * vx + (q.y - r[0].y) * vy) / l < c_.s_base;
}

void RunOutWatch::pointAt(double s, Point2 * p, Point2 * n) const
{
  const auto & r = c_.reference;
  std::size_t i = 0;
  while (i + 2 < r.size() && r[i + 1].s < s) {
    ++i;
  }
  const double ds = r[i + 1].s - r[i].s;
  // Above 1 only past the last station: the last segment carried on, as in project().
  const double u = ds > 1e-12 ? std::max(0.0, (s - r[i].s) / ds) : 0.0;
  const double vx = r[i + 1].x - r[i].x;
  const double vy = r[i + 1].y - r[i].y;
  const double l = std::max(1e-12, std::hypot(vx, vy));
  *p = {r[i].x + u * vx, r[i].y + u * vy};
  *n = {-vy / l, vx / l};
}

void RunOutWatch::addScan(double t, double sx, double sy, double syaw, const ScanRays & rays)
{
  last_projected_ = 0;
  if (c_.reference.size() < 2) {
    return;
  }
  struct Group
  {
    int hits{0};
    Point2 last;
    // The nearest hit to the lane centre short of the range limit (the place) and the nearest
    // near the range limit; the distance from the lane centre of the group's first and last hit,
    // and whether something cuts the group there (an occluder in front, the field's edge).
    Point2 place;
    double place_d{std::numeric_limits<double>::infinity()};
    double edge_d{std::numeric_limits<double>::infinity()};
    double first_d{0.0};
    double last_d{0.0};
    bool first_cut{false};
    bool last_cut{false};
    // The hit with the smallest station (D20).
    Point2 front;
    double front_s{std::numeric_limits<double>::infinity()};
  };
  std::vector<Group> groups;
  Group cur;
  const std::size_t n = rays.ranges.size();
  // The ray before (or after) ray k returns something in front of its hit at range r (more than
  // edge_m nearer) or nothing measurable (too near for the sensor), or ray k lies at the field's
  // edge (its first or last three rays): part of the object may be hidden there. One ray alone
  // without a value (NaN) says nothing: depthimage_to_laserscan leaves the bins empty that no image
  // column falls into (single ones, about the image's middle), so the ray behind it is asked.
  const auto hides = [&](std::size_t k, bool before, double r) {
      if (before ? k <= 2 : k + 3 >= n) {
        return true;
      }
      double rj = static_cast<double>(rays.ranges[before ? k - 1 : k + 1]);
      if (std::isnan(rj)) {
        rj = static_cast<double>(rays.ranges[before ? k - 2 : k + 2]);
      }
      return std::isnan(rj) || rj < rays.range_min || rj < r - p_.edge_m;
    };
  std::size_t last_k = 0;
  double last_r = 0.0;
  const auto finish = [&]() {
      if (cur.hits > 0) {
        cur.last_cut = hides(last_k, false, last_r);
      }
      // The object may go on towards the lane beyond the scan's edge: where a hit near the range
      // limit lies nearer to the lane than the place, or where the group's end at an occluder or
      // the field's edge is (about) its nearest point. Else the place is a true extreme of it.
      const double tol = p_.edge_tolerance_m;
      if (cur.hits >= p_.group_min_hits && std::isfinite(cur.place_d) &&
        cur.edge_d >= cur.place_d - tol && !(cur.first_cut && cur.first_d < cur.place_d + tol) &&
        !(cur.last_cut && cur.last_d < cur.place_d + tol))
      {
        groups.push_back(cur);
      }
      cur = Group{};
    };
  const double reach = std::min(p_.range_m, rays.range_max);
  const double band = c_.half_width;
  const double outer = c_.half_width + p_.width_m;
  const double s_front = c_.s_base + c_.front;
  const bool follow = !crossers_.empty();
  std::vector<RoadHit> road_hits;
  for (std::size_t k = 0; k < n; ++k) {
    const double r = static_cast<double>(rays.ranges[k]);
    if (!std::isfinite(r) || r < rays.range_min || r > reach) {
      continue;
    }
    const double a = syaw + rays.angle_min + static_cast<double>(k) * rays.angle_increment;
    const double x = sx + r * std::cos(a);
    const double y = sy + r * std::sin(a);
    if (x < box_x0_ || x > box_x1_ || y < box_y0_ || y > box_y1_) {
      continue;
    }
    double s = 0.0;
    double d = 0.0;
    ++last_projected_;
    if (!project(x, y, &s, &d)) {
      continue;
    }
    const double ad = std::fabs(d);
    if (follow && ad <= c_.road_half_width) {
      road_hits.push_back(RoadHit{{x, y}, d, k, r});
    }
    if (s <= s_front) {
      continue;
    }
    if (ad < band || ad > outer) {
      continue;
    }
    if (cur.hits > 0 && std::hypot(x - cur.last.x, y - cur.last.y) >= p_.group_gap_m) {
      finish();
    }
    if (cur.hits == 0) {
      cur.first_d = ad;
      cur.first_cut = hides(k, true, r);
    }
    ++cur.hits;
    if (s < cur.front_s) {
      cur.front_s = s;
      cur.front = {x, y};
    }
    cur.last = {x, y};
    cur.last_d = ad;
    last_k = k;
    last_r = r;
    if (r > reach - p_.edge_m) {
      cur.edge_d = std::min(cur.edge_d, ad);
    } else if (ad < cur.place_d) {
      cur.place_d = ad;
      cur.place = {x, y};
    }
  }
  finish();
  if (follow) {
    followCrossers(t, road_hits, hides);
  }

  // Each group continues the nearest track not yet continued by this scan, or starts one.
  std::vector<bool> used(tracks_.size(), false);
  for (const auto & g : groups) {
    int best = -1;
    double best_d = p_.match_m;
    for (std::size_t j = 0; j < tracks_.size(); ++j) {
      if (used[j] || tracks_[j].places.empty()) {
        continue;
      }
      const Place & q = tracks_[j].places.back();
      const double dist = std::hypot(g.place.x - q.x, g.place.y - q.y);
      if (dist < best_d) {
        best_d = dist;
        best = static_cast<int>(j);
      }
    }
    if (best >= 0) {
      // In time order: the plugin gives a scan whose transform was not there yet in a later
      // cycle, after newer ones. The first and the last place are then still the oldest and the
      // newest (the span, the window, the next match and the track's age are taken from them).
      auto & places = tracks_[static_cast<std::size_t>(best)].places;
      auto at = places.end();
      while (at != places.begin() && (at - 1)->t > t) {
        --at;
      }
      places.insert(at, Place{t, g.place.x, g.place.y, g.front.x, g.front.y});
      used[static_cast<std::size_t>(best)] = true;
    } else {
      tracks_.push_back(Track{next_id_++, {{t, g.place.x, g.place.y, g.front.x, g.front.y}}});
      used.push_back(true);
    }
  }
  // Places older than the window go; a track without places goes.
  for (auto & tr : tracks_) {
    while (!tr.places.empty() && tr.places.front().t < t - p_.window_s - 1e-9) {
      tr.places.pop_front();
    }
  }
  tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(),
    [](const Track & tr) {return tr.places.empty();}), tracks_.end());
}

RunOutEvents RunOutWatch::evaluate(double t_now)
{
  RunOutEvents ev;
  // Tracks whose last place is older than the window (the object left the watched strip, or no
  // scan came) go.
  tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(),
    [&](const Track & tr) {return tr.places.back().t < t_now - p_.window_s - 1e-9;}),
    tracks_.end());
  if (c_.reference.size() >= 2) {
    for (const auto & tr : tracks_) {
      if (static_cast<int>(tr.places.size()) < p_.min_scans) {
        continue;
      }
      if (c_.oncoming) {
        oncomingStrip(tr, t_now, &ev);
      }
      // Every kept place with this cycle's reference (D3).
      double n = 0.0, st = 0.0, sg = 0.0;
      std::vector<std::pair<double, double>> tg;
      tg.reserve(tr.places.size());
      double s_obj = 0.0;
      bool have_last = false;
      for (const auto & q : tr.places) {
        double s = 0.0;
        double d = 0.0;
        if (!project(q.x, q.y, &s, &d)) {
          continue;
        }
        const double gap = std::fabs(d) - c_.half_width;
        tg.push_back({q.t, gap});
        n += 1.0;
        st += q.t;
        sg += gap;
        s_obj = s;
        have_last = &q == &tr.places.back();
      }
      if (!have_last || static_cast<int>(tg.size()) < p_.min_scans) {
        continue;
      }
      const double span = tg.back().first - tg.front().first;
      if (span < p_.min_time_s - 1e-9) {
        continue;
      }
      const double tm = st / n;
      const double gm = sg / n;
      double num = 0.0, den = 0.0;
      for (const auto & [t, g] : tg) {
        num += (t - tm) * (g - gm);
        den += (t - tm) * (t - tm);
      }
      if (den < 1e-12) {
        continue;
      }
      const double approach = -num / den;
      ev.max_approach_mps = std::max(ev.max_approach_mps, approach);
      if (approach < p_.min_speed_mps || approach * span < p_.min_drop_m - 1e-12) {
        continue;
      }
      const double ahead = s_obj - c_.s_base;
      if (ahead <= c_.front) {
        continue;
      }
      if (c_.oncoming) {
        double s_place = 0.0, d_place = 0.0;
        project(tr.places.back().x, tr.places.back().y, &s_place, &d_place);
        startCrosser(tr.places.back(), d_place > 0.0 ? -approach : approach);
      }
      const double gap_now = std::max(0.0, gm - approach * (t_now - tm));
      const double entry = gap_now / approach;
      const double passing = (ahead + c_.rear + p_.pass_extra_m) / std::max(c_.v, c_.v_min);
      if (entry > passing + p_.time_margin_s || entry > p_.horizon_s) {
        continue;
      }
      auto it = std::find_if(lines_.begin(), lines_.end(),
          [&tr](const RunOutLine & l) {return l.track == tr.id;});
      const bool fresh = it == lines_.end();
      if (fresh) {
        lines_.push_back(RunOutLine{});
        it = lines_.end() - 1;
        it->track = tr.id;
        it->t_set = t_now;
      }
      // The line lies at the place, the hit nearest to the lane, which can be anywhere along the
      // object's side; the stop margin and the rover's further way cover that. Beyond the
      // reference's end there is no further way: there it lies at the object's front towards the
      // rover, the nearest of the kept ones (close to the object the camera's field loses the front
      // before the rest). The tests above keep the place's station: with the front's, an object
      // could fail them (ahead, passing) and set no line.
      double s_line = s_obj;
      if (s_obj > c_.reference.back().s) {
        for (const auto & q : tr.places) {
          double s = 0.0, d = 0.0;
          if (project(q.fx, q.fy, &s, &d)) {
            s_line = std::min(s_line, s);
          }
        }
      }
      Point2 p, nrm;
      pointAt(s_line, &p, &nrm);
      const double w = c_.road_half_width;
      it->a = {p.x + w * nrm.x, p.y + w * nrm.y};
      it->b = {p.x - w * nrm.x, p.y - w * nrm.y};
      it->s = s_line;
      it->ahead_m = s_line - c_.s_base;
      it->gap_m = gap_now;
      it->approach_mps = approach;
      it->entry_s = entry;
      it->passing_s = passing;
      it->t_qualified = t_now;
      if (fresh) {
        ev.set.push_back(*it);
      }
    }
  }
  for (auto it = lines_.begin(); it != lines_.end(); ) {
    if (it->t_qualified < t_now - p_.hold_s - 1e-9) {
      ev.gone.push_back(*it);
      it = lines_.erase(it);
    } else {
      ++it;
    }
  }
  for (auto it = strips_.begin(); it != strips_.end(); ) {
    if (it->t_qualified < t_now - p_.hold_s - 1e-9 || !c_.oncoming) {
      ev.strips_gone.push_back(*it);
      it = strips_.erase(it);
    } else {
      ++it;
    }
  }
  evaluateCrossers(t_now);
  return ev;
}

bool RunOutWatch::crossingAhead() const
{
  return std::any_of(crossers_.begin(), crossers_.end(),
           [](const RunOutCrosser & x) {return x.holds_pass;});
}

void RunOutWatch::startCrosser(const Place & at, double speed_mps)
{
  // One followed already: its track qualified again.
  for (std::size_t i = 0; i < crossers_.size(); ++i) {
    const Extent & e = crosser_extents_[i].back();
    if (std::min(std::hypot(at.x - e.right.x, at.y - e.right.y),
      std::hypot(at.x - e.left.x, at.y - e.left.y)) < p_.match_m)
    {
      crossers_[i].t_moving = std::max(crossers_[i].t_moving, at.t);
      return;
    }
  }
  RunOutCrosser x;
  x.id = next_id_++;
  x.speed_mps = speed_mps;
  x.t_seen = x.t_moving = at.t;
  crossers_.push_back(x);
  crosser_extents_.push_back({Extent{at.t, {at.x, at.y}, {at.x, at.y}, true}});
}

void RunOutWatch::followCrossers(
  double t, const std::vector<RoadHit> & hits,
  const std::function<bool(std::size_t, bool, double)> & hides)
{
  for (std::size_t i = 0; i < crossers_.size(); ++i) {
    auto & extents = crosser_extents_[i];
    const Extent last = extents.back();
    if (t <= last.t) {
      continue;   // a scan given late (retried after a TF failure): newer ones showed it already
    }
    // Where it should be by now: the middle of what was last seen, on at its speed.
    const Point2 mid{0.5 * (last.right.x + last.left.x), 0.5 * (last.right.y + last.left.y)};
    double s = 0.0, d = 0.0;
    if (!project(mid.x, mid.y, &s, &d)) {
      continue;
    }
    Point2 p, nrm;
    pointAt(s, &p, &nrm);
    const double moved = crossers_[i].speed_mps * (t - last.t);
    const Point2 at{mid.x + moved * nrm.x, mid.y + moved * nrm.y};
    // The nearest group of hits (as D2's groups, over the whole road).
    double best = p_.match_m;
    Extent seen;
    bool found = false;
    for (std::size_t a = 0; a < hits.size(); ) {
      std::size_t b = a + 1;
      while (b < hits.size() &&
        std::hypot(hits[b].p.x - hits[b - 1].p.x, hits[b].p.y - hits[b - 1].p.y) < p_.group_gap_m)
      {
        ++b;
      }
      if (static_cast<int>(b - a) >= p_.group_min_hits) {
        double dist = std::numeric_limits<double>::infinity();
        std::size_t right = a, left = a;
        for (std::size_t k = a; k < b; ++k) {
          dist = std::min(dist, std::hypot(hits[k].p.x - at.x, hits[k].p.y - at.y));
          right = hits[k].d < hits[right].d ? k : right;
          left = hits[k].d > hits[left].d ? k : left;
        }
        if (dist < best) {
          best = dist;
          seen = Extent{t, hits[right].p, hits[left].p};
          found = true;
          // An end is cut off where the group's first or last hit in the scan is (about) that end
          // and something hides what is beside it (the rule of the tracks' groups in addScan).
          const double tol = p_.edge_tolerance_m;
          for (const bool first : {true, false}) {
            const RoadHit & end = hits[first ? a : b - 1];
            if (hides(end.k, first, end.r)) {
              seen.right_cut = seen.right_cut || end.d < hits[right].d + tol;
              seen.left_cut = seen.left_cut || end.d > hits[left].d - tol;
            }
          }
        }
      }
      a = b;
    }
    if (found) {
      // Out of sight for longer than the window it was not seen to stand: that time does not count.
      if (t - last.t > p_.window_s + 1e-9) {
        crossers_[i].t_moving += t - last.t;
      }
      extents.push_back(seen);
      while (extents.front().t < t - p_.window_s - 1e-9) {
        extents.pop_front();
      }
    }
  }
}

void RunOutWatch::evaluateCrossers(double t_now)
{
  if (!c_.oncoming || c_.reference.size() < 2) {
    crossers_.clear();
    crosser_extents_.clear();
    return;
  }
  const double side = c_.oncoming_left ? 1.0 : -1.0;
  for (std::size_t i = 0; i < crossers_.size(); ) {
    RunOutCrosser & x = crossers_[i];
    const auto & extents = crosser_extents_[i];
    // Every kept extent with this cycle's reference (as D3).
    double n = 0.0, st = 0.0, sd = 0.0;
    std::vector<std::pair<double, double>> td;
    td.reserve(extents.size());
    bool on_reference = false;
    // An end that the scan cut off moves with the cut, not with the object: when that happened to
    // one of them within the window, the other one alone gives the speed.
    const bool right_cut = std::any_of(extents.begin(), extents.end(),
        [](const Extent & e) {return e.right_cut;});
    const bool left_cut = std::any_of(extents.begin(), extents.end(),
        [](const Extent & e) {return e.left_cut;});
    for (const auto & e : extents) {
      double s0 = 0.0, d0 = 0.0, s1 = 0.0, d1 = 0.0;
      on_reference = project(e.right.x, e.right.y, &s0, &d0) &&
        project(e.left.x, e.left.y, &s1, &d1);
      if (!on_reference) {
        continue;
      }
      // The seed is a point, not its width: in the fit, the step to the middle of the first width
      // seen would read as a motion.
      if (!e.seed) {
        td.push_back({e.t, left_cut == right_cut ? 0.5 * (d0 + d1) : left_cut ? d0 : d1});
        n += 1.0;
        st += e.t;
        sd += td.back().second;
      }
      x.s = 0.5 * (s0 + s1);
      x.d_right = std::min(d0, d1);
      x.d_left = std::max(d0, d1);
    }
    x.t_seen = extents.back().t;
    if (static_cast<int>(td.size()) >= p_.min_scans &&
      td.back().first - td.front().first >= p_.min_time_s - 1e-9)
    {
      double num = 0.0, den = 0.0;
      for (const auto & [t, d] : td) {
        num += (t - st / n) * (d - sd / n);
        den += (t - st / n) * (t - st / n);
      }
      // Slower than that: its last speed stays for hold_s, then it stands.
      const double speed = num / std::max(1e-12, den);
      if (std::fabs(speed) >= p_.min_speed_mps) {
        x.speed_mps = speed;
        x.t_moving = std::max(x.t_moving, x.t_seen);
      }
    }
    const bool stands = x.t_seen - x.t_moving > p_.hold_s;
    if (stands) {
      x.speed_mps = 0.0;
    }
    const double on = x.speed_mps * std::max(0.0, t_now - x.t_seen);
    x.d_right += on;
    x.d_left += on;
    x.ahead_m = x.s - c_.s_base;
    // Its near and far end and its speed, counted towards the oncoming lane.
    const double e_near = side > 0.0 ? x.d_right : -x.d_left;
    const double e_far = side > 0.0 ? x.d_left : -x.d_right;
    const double v = side * x.speed_mps;
    const bool left_road = e_near > c_.road_half_width;
    const bool left_own_lane = e_far < -c_.half_width && v <= 0.0;
    const bool lost = stands && t_now - x.t_seen > p_.horizon_s;
    // base_link has passed it: both ends of what was last seen of it are behind.
    const bool passed = behindBase(extents.back().right) && behindBase(extents.back().left);
    if (!on_reference || passed || left_road || left_own_lane || lost) {
      crossers_.erase(crossers_.begin() + static_cast<std::ptrdiff_t>(i));
      crosser_extents_.erase(crosser_extents_.begin() + static_cast<std::ptrdiff_t>(i));
      continue;
    }
    x.holds_pass = e_far > c_.half_width || v > 0.0;
    ++i;
  }
}

void RunOutWatch::oncomingStrip(const Track & tr, double t_now, RunOutEvents * ev)
{
  // The front's stations with this cycle's reference, and the place's side now.
  double n = 0.0, st = 0.0, ss = 0.0;
  std::vector<std::pair<double, double>> ts;
  ts.reserve(tr.places.size());
  double s_front = 0.0;
  double d_place = 0.0;
  bool have_last = false;
  for (const auto & q : tr.places) {
    double s = 0.0, d = 0.0, sp = 0.0, dp = 0.0;
    if (!project(q.fx, q.fy, &s, &d) || !project(q.x, q.y, &sp, &dp)) {
      continue;
    }
    ts.push_back({q.t, s});
    n += 1.0;
    st += q.t;
    ss += s;
    s_front = s;
    d_place = dp;
    have_last = &q == &tr.places.back();
  }
  if (!have_last || static_cast<int>(ts.size()) < p_.min_scans) {
    return;
  }
  if ((d_place > 0.0) != c_.oncoming_left) {
    return;   // on the own lane's outer side, not the oncoming lane's
  }
  const double span = ts.back().first - ts.front().first;
  if (span < p_.min_time_s - 1e-9) {
    return;
  }
  const double tm = st / n;
  const double sm = ss / n;
  double num = 0.0, den = 0.0;
  for (const auto & [t, s] : ts) {
    num += (t - tm) * (s - sm);
    den += (t - tm) * (t - tm);
  }
  if (den < 1e-12) {
    return;
  }
  const double closing = -num / den;
  const double ahead = s_front - c_.s_base;
  if (closing < p_.min_speed_mps || closing * span < p_.min_drop_m - 1e-12 || ahead <= c_.front) {
    return;
  }
  auto it = std::find_if(strips_.begin(), strips_.end(),
      [&tr](const RunOutStrip & x) {return x.track == tr.id;});
  const bool fresh = it == strips_.end();
  if (fresh) {
    strips_.push_back(RunOutStrip{});
    it = strips_.end() - 1;
    it->track = tr.id;
    it->t_set = t_now;
  }
  // From base_link's station to the front, every 0.10 m: the inner edge out, the outer edge back.
  const double side = c_.oncoming_left ? 1.0 : -1.0;
  const double d_in = std::fabs(d_place);
  const double d_out = std::max(d_in + 0.05, c_.road_half_width);
  std::vector<Point2> inner, outer;
  const int k = std::max(1, static_cast<int>(std::ceil(ahead / 0.10)));
  for (int i = 0; i <= k; ++i) {
    const double s = c_.s_base + ahead * i / k;
    Point2 p, nrm;
    pointAt(s, &p, &nrm);
    inner.push_back({p.x + side * d_in * nrm.x, p.y + side * d_in * nrm.y});
    outer.push_back({p.x + side * d_out * nrm.x, p.y + side * d_out * nrm.y});
  }
  it->polygon = inner;
  it->polygon.insert(it->polygon.end(), outer.rbegin(), outer.rend());
  it->x0 = it->y0 = std::numeric_limits<double>::infinity();
  it->x1 = it->y1 = -std::numeric_limits<double>::infinity();
  for (const auto & q : it->polygon) {
    it->x0 = std::min(it->x0, q.x);
    it->x1 = std::max(it->x1, q.x);
    it->y0 = std::min(it->y0, q.y);
    it->y1 = std::max(it->y1, q.y);
  }
  it->s_from = c_.s_base;
  it->s_to = s_front;
  it->d_inner = d_in;
  it->closing_mps = closing;
  it->ahead_m = ahead;
  it->t_qualified = t_now;
  if (fresh) {
    ev->strips_set.push_back(*it);
  }
}

bool RunOutWatch::touches(const std::vector<Point2> & polygon) const
{
  if ((lines_.empty() && strips_.empty()) || polygon.size() < 3) {
    return false;
  }
  if (!strips_.empty()) {
    double x0 = polygon[0].x, x1 = x0, y0 = polygon[0].y, y1 = y0;
    for (const auto & q : polygon) {
      x0 = std::min(x0, q.x);
      x1 = std::max(x1, q.x);
      y0 = std::min(y0, q.y);
      y1 = std::max(y1, q.y);
    }
    for (const auto & st : strips_) {
      if (x1 < st.x0 || x0 > st.x1 || y1 < st.y0 || y0 > st.y1) {
        continue;
      }
      if (polygonsMeet(polygon, st.polygon)) {
        return true;
      }
    }
  }
  for (const auto & l : lines_) {
    if (pointInPolygon(polygon, l.a.x, l.a.y)) {
      return true;
    }
    for (std::size_t i = 0; i < polygon.size(); ++i) {
      if (segmentsMeet(l.a, l.b, polygon[i], polygon[(i + 1) % polygon.size()])) {
        return true;
      }
    }
  }
  return false;
}

std::vector<RunOutStation> runOutReference(
  const ReferenceLine & ref, double s_from, double s_to, double step, double tx, double ty,
  double tyaw)
{
  std::vector<RunOutStation> out;
  const double a = std::max(0.0, s_from);
  const double b = std::min(ref.length(), s_to);
  if (!ref.valid() || !(step > 0.0) || b <= a) {
    return out;
  }
  const double c = std::cos(tyaw);
  const double sn = std::sin(tyaw);
  const int n = static_cast<int>(std::ceil((b - a) / step - 1e-9));
  out.reserve(static_cast<std::size_t>(n) + 1);
  for (int i = 0; i <= n; ++i) {
    const double s = std::min(b, a + i * step);
    const RefPoint q = ref.at(s);
    out.push_back({s, tx + c * q.x - sn * q.y, ty + sn * q.x + c * q.y});
  }
  return out;
}

}  // namespace frenet_pursuit_controller
