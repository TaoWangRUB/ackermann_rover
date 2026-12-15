#include "frenet_pursuit_controller/frenet_planner.hpp"
#include "frenet_pursuit_controller/race_planner.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace frenet_pursuit_controller
{

std::string RaceLine::load(const std::string & path)
{
  std::ifstream f(path);
  if (!f) {
    return "cannot open " + path;
  }
  d.clear();
  k.clear();
  x.clear();
  y.clear();
  std::string line;
  int ix = -1, iy = -1, id = -1, ik = -1;
  while (std::getline(f, line)) {
    if (line.empty() || line[0] == '#') {
      continue;
    }
    std::vector<std::string> cols;
    std::stringstream ss(line);
    std::string c;
    while (std::getline(ss, c, ',')) {
      cols.push_back(c);
    }
    if (ix < 0) {   // the header row
      for (std::size_t i = 0; i < cols.size(); ++i) {
        if (cols[i] == "x_m") {ix = static_cast<int>(i);}
        if (cols[i] == "y_m") {iy = static_cast<int>(i);}
        if (cols[i] == "d_m") {id = static_cast<int>(i);}
        if (cols[i] == "curvature_1pm") {ik = static_cast<int>(i);}
      }
      if (ix < 0 || iy < 0 || id < 0) {
        return path + ": the header needs the columns d_m, x_m, y_m";
      }
      continue;
    }
    const auto need = static_cast<std::size_t>(std::max(std::max(ix, ik), std::max(iy, id)));
    if (cols.size() <= need) {
      return path + ": a row has too few columns";
    }
    // Every value is a finite number: a text, a blank or nan/inf is refused with its place.
    auto number = [&](int col, double * out) {
        const std::string & s = cols[static_cast<std::size_t>(col)];
        char * end = nullptr;
        *out = std::strtod(s.c_str(), &end);
        return end != s.c_str() && std::isfinite(*out) &&
               std::string(end).find_first_not_of(" \t\r") == std::string::npos;
      };
    double vd = 0.0, vx = 0.0, vy = 0.0, vk = 0.0;
    if (!number(id, &vd) || !number(ix, &vx) || !number(iy, &vy) || (ik >= 0 && !number(ik, &vk))) {
      return path + ": row " + std::to_string(x.size() + 1) +
             " has a value that is not a finite number";
    }
    d.push_back(vd);
    x.push_back(vx);
    y.push_back(vy);
    if (ik >= 0) {
      k.push_back(vk);
    }
  }
  if (!valid()) {
    return path + ": fewer than 3 samples";
  }
  return "";
}

double RacePath::at(double s) const
{
  if (o.empty()) {
    return 0.0;
  }
  const double f = (s - s_begin) / ds;
  if (f <= 0.0) {
    return o.front();
  }
  const auto i = static_cast<std::size_t>(f);
  if (i + 1 >= o.size()) {
    return o.back();
  }
  const double t = f - static_cast<double>(i);
  return o[i] + t * (o[i + 1] - o[i]);
}

namespace
{
double interpTable(const std::vector<double> & v, double s_begin, double ds, double s)
{
  if (v.empty()) {
    return 0.0;
  }
  const double f = (s - s_begin) / ds;
  if (f <= 0.0) {
    return v.front();
  }
  const auto i = static_cast<std::size_t>(f);
  if (i + 1 >= v.size()) {
    return v.back();
  }
  const double t = f - static_cast<double>(i);
  return v[i] + t * (v[i + 1] - v[i]);
}
}  // namespace

double RacePath::kappaAt(double s) const {return interpTable(kappa, s_begin, ds, s);}

double RacePath::dkappaAt(double s) const {return interpTable(dkappa, s_begin, ds, s);}

bool matchRaceLine(
  const ReferenceLine & ref, const RaceLine & line, RacePath * out, double * max_dev)
{
  if (!line.valid() || !ref.valid()) {
    return false;
  }
  const auto & table = ref.table();
  const std::size_t n = line.x.size();
  RacePath rp;
  rp.s_begin = ref.sMin();
  rp.ds = table.size() > 1 ? table[1].s - table[0].s : 0.02;
  rp.o.assign(table.size(), 0.0);
  const bool with_k = line.k.size() == line.x.size();
  if (with_k) {
    rp.kappa.assign(table.size(), 0.0);
  }
  double worst = 0.0;
  std::size_t guess = n;   // n: no guess yet
  // Distance of (px, py) to the chord i -> i + 1 (the lap closes), and the offset there.
  const auto chord = [&](std::size_t i, double px, double py, double * off, double * kap) {
      const std::size_t j = (i + 1) % n;
      const double ax = line.x[i], ay = line.y[i];
      const double bx = line.x[j] - ax, by = line.y[j] - ay;
      const double len2 = bx * bx + by * by;
      const double t = len2 > 1e-12 ?
        std::min(1.0, std::max(0.0, ((px - ax) * bx + (py - ay) * by) / len2)) : 0.0;
      *off = line.d[i] + t * (line.d[j] - line.d[i]);
      *kap = with_k ? line.k[i] + t * (line.k[j] - line.k[i]) : 0.0;
      return std::hypot(px - (ax + t * bx), py - (ay + t * by));
    };
  double first_off = 0.0, last_off = 0.0;
  std::size_t first_i = table.size(), last_i = 0;
  for (std::size_t k = 0; k < table.size(); ++k) {
    if (table[k].s < 0.0 || table[k].s > ref.length()) {
      continue;
    }
    double best = std::numeric_limits<double>::max(), off = 0.0, kap = 0.0;
    std::size_t bi = 0;
    const auto scan = [&](std::size_t from, std::size_t count) {
        for (std::size_t m = 0; m < count; ++m) {
          const std::size_t i = (from + m) % n;
          double o = 0.0, kp = 0.0;
          const double dist = chord(i, table[k].x, table[k].y, &o, &kp);
          if (dist < best) {
            best = dist;
            off = o;
            kap = kp;
            bi = i;
          }
        }
      };
    if (guess < n) {
      scan((guess + n - 40) % n, 120);   // the path runs along the line: a window round the last match
    }
    if (guess >= n || best > 0.02) {
      best = std::numeric_limits<double>::max();
      scan(0, n);
    }
    guess = bi;
    rp.o[k] = off;
    if (with_k) {
      rp.kappa[k] = kap;
    }
    worst = std::max(worst, best);
    if (first_i == table.size()) {
      first_i = k;
      first_off = off;
    }
    last_i = k;
    last_off = off;
  }
  for (std::size_t k = 0; k < table.size(); ++k) {
    if (k < first_i) {rp.o[k] = first_off;}
    if (k > last_i) {rp.o[k] = last_off;}
  }
  if (with_k) {
    const double kf = rp.kappa[first_i < table.size() ? first_i : 0];
    const double kl = rp.kappa[last_i];
    for (std::size_t k = 0; k < table.size(); ++k) {
      if (k < first_i) {rp.kappa[k] = kf;}
      if (k > last_i) {rp.kappa[k] = kl;}
    }
    rp.dkappa.assign(table.size(), 0.0);
    for (std::size_t k = 1; k + 1 < table.size(); ++k) {
      rp.dkappa[k] = (rp.kappa[k + 1] - rp.kappa[k - 1]) / (2.0 * rp.ds);
    }
  }
  *out = rp;
  if (max_dev) {
    *max_dev = worst;
  }
  return true;
}

namespace
{

struct RaceCand
{
  RaceCandidateInfo info;
  QuinticPolynomial lat;
  SpeedProfile profile;
  double max_kappa{0.0};
  double room_violation{0.0};    // max(0, max |lane offset| / lane limit - 1)
  double reach_violation{0.0};   // max(0, (v_start / ceiling)^2 - 1)
  double excursion{0.0};         // max |lane offset| over the checked length
  bool curvature_ok{true};
  double violation() const {return room_violation + reach_violation;}
};

}  // namespace

bool FrenetPlanner::planRace(
  const RaceParams & rp, const RacePath & path, const ReferenceLine & ref,
  const FrenetState & start, double v_target, double s_path_end, double prev_d_end,
  const CollisionFn & collides, Trajectory * out, RacePlanInfo * info, bool want_log) const
{
  const SpeedProfileParams & sp = params_.speed;
  const double vt = std::max(sp.v_min, std::min(v_target, sp.v_max));
  const double dec = std::max(1e-3, sp.decel_max);
  const double s0 = start.s;
  // The grid of the speed profiles: braking from the target speed to a stop, 1.5 times, plus 5 m.
  double t_max = 0.0;
  for (const double T : rp.horizons_s) {
    t_max = std::max(t_max, T);
  }
  // ... and at least as far as the longest candidate reaches at the current speed.
  const double len = std::min(sp.max_length_m,
      std::max(1.5 * vt * vt / (2.0 * dec) + 5.0, std::max(start.v, sp.v_min) * t_max));
  const double s_end = std::min(s0 + len, s_path_end);
  if (!path.valid() || s_end - s0 < 1.0) {
    return false;
  }
  const int n = std::max(3, static_cast<int>(std::ceil((s_end - s0) / rp.profile_step_m - 1e-9)));
  const double step = (s_end - s0) / n;
  const auto un = static_cast<std::size_t>(n);
  std::vector<RefPoint> r(un + 1);
  std::vector<double> o(un + 1);
  for (std::size_t i = 0; i <= un; ++i) {
    const double s = s0 + static_cast<double>(i) * step;
    r[i] = ref.at(s);
    if (path.hasKappa()) {   // the race line's own curvature, not the spline's
      r[i].kappa = path.kappaAt(s);
      r[i].dkappa = path.dkappaAt(s);
    }
    o[i] = path.at(s);
  }
  const double span = s_end - s0;
  const double l_cost = std::min(span, std::max(rp.min_cost_length_m, start.v * t_max));
  const double l_check = std::min(span, std::max(l_cost, params_.collision_check_length_m));
  const auto idx_of = [&](double l) {
      return std::min(un, static_cast<std::size_t>(std::ceil(l / step - 1e-9)));
    };
  const std::size_t i_cost = idx_of(l_cost);
  const double t_ref = l_cost / vt;
  const double half = std::max(1e-3, rp.half_room_m);
  const double v_ref = std::max(start.v, sp.v_min);

  std::vector<RaceCand> cands;      // within every limit
  std::vector<RaceCand> lv;         // rejected for room or reach: the least violation candidates
  struct Spec {int id; double T; double S; double d1;};
  std::vector<Spec> room_rejected;  // evaluated further only if no candidate is within the limits
  std::vector<double> kappa(un + 1), lf(un + 1);
  int id = 0;
  int rej_room = 0, rej_curv = 0, rej_reach = 0, rej_coll = 0, checks = 0;
  std::vector<RaceCandidateInfo> rejected_log;
  const auto log_rejected = [&](RaceCandidateInfo ci, const char * why) {
      ci.reason = why;
      const std::string w(why);
      rej_room += w == "room" ? 1 : 0;
      rej_curv += w == "curvature" ? 1 : 0;
      rej_reach += w == "reach" ? 1 : 0;
      if (info && want_log) {
        rejected_log.push_back(std::move(ci));
      }
    };
  // Evaluates a candidate. Returns "" (within every limit), "room" (the path leaves the lane limit),
  // "curvature" or "reach"; the room violation is always set; with stop_at_room a room violation ends the evaluation there.
  const auto evaluate = [&](const Spec & sc, bool stop_at_room, RaceCand * c) {
      RaceCandidateInfo & ci = c->info;
      ci.id = sc.id;
      ci.T = sc.T;
      ci.S = sc.S;
      ci.d_end = sc.d1;
      const double S = sc.S, d1 = sc.d1;
      c->lat = QuinticPolynomial::fit(start.d, start.dd, start.ddd, d1, 0.0, 0.0, S);
      const QuinticPolynomial & lat = c->lat;
      const auto d_at = [&](std::size_t i, double * dd, double * ddd) {
          const double x = static_cast<double>(i) * step;
          if (x > S) {
            *dd = 0.0;
            *ddd = 0.0;
            return d1;
          }
          *dd = lat.dp(x);
          *ddd = lat.ddp(x);
          return lat.p(x);
        };
      // The room, at every station of the checked length and the cost distance.
      const std::size_t i_check = std::max(i_cost, idx_of(std::max(l_check, S)));
      double worst = 0.0;
      for (std::size_t i = 0; i <= i_check; ++i) {
        double dd, ddd;
        worst = std::max(worst, std::fabs(d_at(i, &dd, &ddd) + o[i]));
      }
      c->excursion = worst;
      ci.lane_excursion = worst;
      // The lane border is the hard limit of the whole path; half_room_m is only the band the plans
      // end in and the scale of the costs.
      const double limit = std::max(1e-3, rp.lane_limit_m);
      c->room_violation = worst <= limit + 1e-6 ? 0.0 : worst / limit - 1.0;
      if (c->room_violation > 0.0 && stop_at_room) {
        return "room";
      }
      double max_k = 0.0, line_sum = 0.0;
      for (std::size_t i = 0; i <= un; ++i) {
        double dd, ddd;
        const double d = d_at(i, &dd, &ddd);
        kappa[i] = frenetCurvature(r[i], d, dd, ddd);
        const double one = 1.0 - r[i].kappa * d;
        lf[i] = std::sqrt(one * one + dd * dd);
        if (i <= i_check) {
          max_k = std::max(max_k, std::fabs(kappa[i]));
        }
        if (i <= i_cost) {
          line_sum += d * d;
        }
      }
      c->max_kappa = max_k;
      c->curvature_ok = !(params_.max_curvature > 0.0 && max_k > params_.max_curvature);
      if (!c->curvature_ok) {
        return "curvature";
      }
      c->profile.build(kappa, lf, s0, step, start.v, vt, s_path_end, sp);
      const double ceiling = c->profile.maxStartSpeed();
      c->reach_violation = start.v > ceiling ?
        std::max(0.0, (start.v / std::max(ceiling, 1e-3)) * (start.v / std::max(ceiling, 1e-3)) - 1.0) : 0.0;
      const double t = c->profile.timeAt(s0 + l_cost);
      const double J = lat.jerkSquaredIntegral() * S * S * S;
      const double sw = (d1 - prev_d_end) / half;
      ci.time_s = t;
      ci.cost = rp.w_time * t / t_ref +
        rp.w_line * line_sum / static_cast<double>(i_cost + 1) / (half * half) +
        rp.w_switch * sw * sw + rp.w_jerk * J;
      ci.reach_evaluated = true;
      ci.within_reach = !(start.v > ceiling + rp.speed_tolerance_mps);
      if (!ci.within_reach) {
        return "reach";
      }
      ci.valid = true;
      return "";
    };
  for (const double T : rp.horizons_s) {
    const double S = std::min(std::max(rp.min_length_m, v_ref * T), span);
    const double o_e = path.at(s0 + S);
    std::vector<double> ends{0.0};
    const int cnt = static_cast<int>(std::lround(2.0 * half / rp.uniform_step_m)) + 1;
    const double a = -half - o_e, b = half - o_e;
    for (int j = 0; j < cnt; ++j) {
      ends.push_back(cnt > 1 ? a + (b - a) * j / (cnt - 1) : 0.5 * (a + b));
    }
    for (const double d1 : ends) {
      const Spec sc{id++, T, S, d1};
      RaceCand c;
      const std::string why = evaluate(sc, true, &c);
      if (why.empty()) {
        cands.push_back(std::move(c));
      } else if (why == "room") {
        room_rejected.push_back(sc);
        log_rejected(c.info, "room");
      } else if (why == "reach") {
        lv.push_back(c);
        log_rejected(c.info, "reach");
      } else {
        log_rejected(c.info, "curvature");
      }
    }
  }
  const int total = id;
  const double check_to = std::min(s0 + params_.collision_check_length_m, s_path_end);
  // The first of the candidates in the order of ord whose trajectory is free of collisions.
  const auto make_traj = [&](const RaceCand & c) {
      Trajectory t;
      t.valid = true;
      t.s0 = s0;
      t.S = c.info.S;
      t.T = c.info.T;
      t.d_end = c.info.d_end;
      t.cost = c.info.cost;
      t.max_abs_kappa = c.max_kappa;
      t.feasible = true;
      t.lat = c.lat;
      t.profile = c.profile;
      t.s_horizon = std::max(s0, t.profile.sAtTime(t.T));
      return t;
    };
  const auto pick = [&](std::vector<RaceCand> & v, const std::vector<std::size_t> & ord, Trajectory * best) {
      for (const std::size_t k : ord) {
        RaceCand & c = v[k];
        const Trajectory t = make_traj(c);
        if (!std::isinf(firstCollision(ref, t, s0, check_to, collides, &checks))) {
          c.info.valid = false;
          c.info.reason = "collision";
          ++rej_coll;
          continue;
        }
        c.info.selected = true;
        *best = t;
        return true;
      }
      return false;
    };
  // The order of choice: exact comparison of keys quantised to 1e-6, the index last (a strict
  // weak ordering, the same on every run).
  const auto q = [](double x) {return std::llround(x * 1e6);};
  // A reach violation counts only beyond speed_tolerance_mps, as for a refusal.
  const auto reach_key = [&](const RaceCand & c) {
      return start.v > c.profile.maxStartSpeed() + rp.speed_tolerance_mps ?
             q(c.reach_violation) : 0LL;
    };
  const auto sorted_by = [&](const std::vector<RaceCand> & v, bool by_violation) {
      std::vector<std::size_t> ord(v.size());
      for (std::size_t i = 0; i < ord.size(); ++i) {
        ord[i] = i;
      }
      std::sort(ord.begin(), ord.end(), [&](std::size_t a, std::size_t b) {
          if (by_violation) {
            // Reach first, then the excess over the lane limit, then cost: the grip is physical,
            // the candidate that dives back fastest asked 11 m/s^2 sideways at 6.4 m/s in the
            // 10 m/s lap of 2026-12-15 and the rover spun.
            const auto ka = std::make_tuple(reach_key(v[a]), q(v[a].room_violation), q(v[a].info.cost), a);
            const auto kb = std::make_tuple(reach_key(v[b]), q(v[b].room_violation), q(v[b].info.cost), b);
            return ka < kb;
          }
          return std::make_pair(q(v[a].info.cost), a) < std::make_pair(q(v[b].info.cost), b);
        });
      return ord;
    };
  Trajectory best;
  bool found = pick(cands, sorted_by(cands, false), &best);
  bool least = false;
  bool least_room = false;
  double least_violation = 0.0;
  if (!found) {
    // Least violation: among the candidates rejected for room (the path leaves the lane limit) or
    // reach, the smallest violation (reach first, since the grip is physical, then the excess over
    // the lane limit, then cost), collision-checked like the others;
    // curvature violators are never taken. A rover within lane_limit_m takes none that leaves it
    // while one that stays within it exists: if those are all blocked there is no plan here, and
    // plan() stops for what blocks them. If none can stay within it (close to the edge and heading
    // out), among the candidates within reach the least excursion is taken, as for a rover already beyond it: plan() is not bound to
    // the limit either and comes back more slowly. If none is within reach, the one of least
    // reach violation is taken, whatever its excursion.
    for (const Spec & sc : room_rejected) {
      RaceCand c;
      const std::string why = evaluate(sc, false, &c);
      if (why != "curvature") {
        // The reach was evaluated now: the log entry of the room refusal records it (nothing else).
        for (auto & ci : rejected_log) {
          if (ci.id == c.info.id) {
            ci.reach_evaluated = c.info.reach_evaluated;
            ci.within_reach = c.info.within_reach;
          }
        }
        lv.push_back(std::move(c));
      }
    }
    const bool inside = std::fabs(start.d + o[0]) <= rp.lane_limit_m;
    if (inside) {
      std::vector<RaceCand> kept;
      for (auto & c : lv) {
        if (c.excursion <= rp.lane_limit_m) {
          kept.push_back(std::move(c));
        }
      }
      // One that stays within the limit exists among these, or among the candidates within
      // every limit, which are all blocked at this point.
      const bool one_stays = !kept.empty() || std::any_of(cands.begin(), cands.end(),
          [&](const RaceCand & c) {return c.excursion <= rp.lane_limit_m;});
      if (one_stays) {   // with kept empty nothing was moved out of lv
        lv = std::move(kept);
      }
    }
    const std::vector<std::size_t> ord = sorted_by(lv, true);
    found = pick(lv, ord, &best);
    if (found) {
      least = true;
      for (const auto & c : lv) {
        if (c.info.selected) {
          least_room = q(c.room_violation) >= reach_key(c);
          least_violation = c.violation();
        }
      }
    }
  }
  if (info) {
    info->candidates = total;
    info->within_limits = static_cast<int>(cands.size());
    info->d_end = found ? best.d_end : 0.0;
    info->collision_checks = checks;
    info->rejected_room = rej_room;
    info->rejected_curvature = rej_curv;
    info->rejected_reach = rej_reach;
    info->rejected_collision = rej_coll;
    info->least_violation = least;
    info->least_violation_room = least_room;
    info->least_violation_value = least_violation;
    if (want_log) {
      for (auto & c : cands) {
        info->log.push_back(c.info);
      }
      for (auto & ci : rejected_log) {
        info->log.push_back(ci);
      }
      // The least violation candidate that was taken: its entry (rejected for room or reach) is
      // marked as selected.
      if (least) {
        for (const auto & c : lv) {
          if (c.info.selected) {
            for (auto & ci : info->log) {
              if (ci.id == c.info.id) {
                ci.selected = true;
              }
            }
          }
        }
      }
      std::sort(info->log.begin(), info->log.end(),
        [](const RaceCandidateInfo & a, const RaceCandidateInfo & b) {return a.id < b.id;});
      for (auto & ci : info->log) {
        // 60 points along the candidate, over its manoeuvre or the cost distance, the longer.
        const double l = std::min(span, std::max(ci.S, l_cost));
        const QuinticPolynomial lat = QuinticPolynomial::fit(start.d, start.dd, start.ddd, ci.d_end, 0.0, 0.0, ci.S);
        for (int k = 0; k < 60; ++k) {
          const double x = l * k / 59.0;
          ci.points.push_back(ref.toCartesian(s0 + x, x > ci.S ? ci.d_end : lat.p(x)));
        }
      }
    }
  }
  if (!found) {
    return false;
  }
  *out = best;
  return true;
}

}  // namespace frenet_pursuit_controller
