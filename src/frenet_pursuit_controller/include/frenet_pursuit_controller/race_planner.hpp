// Race sampling round an offline race line (SIMULATOR ONLY, off by default; ROS-free).
//
// The path the controller follows is the race line (the route graph's nodes lie on it). Every
// reference sample knows its offset from the lane centre (RacePath, from the nearest race line
// point). FrenetPlanner::planRace tries, round the path, quintic lateral offsets d(s) from the
// start state to end offsets within the room that is left to the rover (the band |lane offset| <=
// half_room_m): the end offset 0 is the race line itself. Unlike plan(), each candidate gets its
// own speed profile from its own path curvature, so a candidate that cuts a corner is faster.
// Valid: the path within lane_limit_m (the lane border) over the checked length, within the curvature limit, its
// speed profile reachable from the current speed by braking, free of collisions over the checked
// length. The cheapest valid candidate wins. If none is valid, the free candidate of least
// violation is taken (reach violation first, then the excess over the lane border, then cost: a
// plan beyond the grip cannot be driven, one a little past the border can (10 m/s lap of
// 2026-12-15); one that curves too much never; while the rover is within lane_limit_m, none that
// leaves it as long as one that stays within it exists); if none is left, or the path ends within
// the last metre, planRace returns false and the caller plans as before. There is one sideways
// horizon, the longest of horizons_s: the cost is taken over max(v T_max, min length); the border is checked over the longest of that cost
// length, the collision check length and the manoeuvre (S).
#ifndef FRENET_PURSUIT_CONTROLLER__RACE_PLANNER_HPP_
#define FRENET_PURSUIT_CONTROLLER__RACE_PLANNER_HPP_

#include <string>
#include <vector>

#include "frenet_pursuit_controller/reference_line.hpp"

namespace frenet_pursuit_controller
{

struct RaceParams
{
  bool enabled{false};
  /// The band the plans end in (m): the end offsets are sampled within it and the costs are scaled
  /// by it. It is the lane border less 0.05 m for the tracking error (measured up to 0.059 m), so a
  /// plan ends where the rover can drift without leaving the lane. Not a wall: see lane_limit_m.
  double half_room_m{0.147};
  /// The lane border, the hard limit of a plan: the largest |offset of base_link from the lane
  /// centre| that keeps the body on the track (0.325 - 0.015 - 0.087 - 0.026). A candidate whose
  /// path is beyond it anywhere over the checked length is refused for room. While the rover
  /// itself is within it, a least-violation candidate that leaves it is not taken while one that
  /// stays within it exists; a rover close to the edge and heading out may get a plan that passes it.
  double lane_limit_m{0.197};
  /// The path may be this far from the race line anywhere, else it is not driven as a race line.
  double max_off_line_m{0.05};
  /// One sideways horizon, H = the longest: 0.75 s, the time a quintic over the whole room needs at
  /// 3 m/s^2 sideways; calculated laps get no faster with a longer one. 8 lengths, ratio-spaced over
  /// 0.3..H: the fewest whose choice costs at most 1 % more (p95) than a dense grid's. The long view
  /// for braking is the speed profile's, not this one's.
  std::vector<double> horizons_s{0.3, 0.342, 0.39, 0.444, 0.506, 0.577, 0.658, 0.75};
  double min_length_m{0.5};
  /// End offsets: the race line (0) plus positions this far apart over the whole room that is left
  /// ([-half - o_e, +half - o_e], both edges included; round(2 half / step) + 1 of them). The step
  /// is the rover's p95 tracking error on the lane centre at 5 m/s.
  double uniform_step_m{0.021};
  /// Cost over the distance max(min_cost_length_m, v * T_max) with T_max the longest horizon, the
  /// same for all candidates; the room is checked over the same distance (at least the collision
  /// check length), so one sideways horizon T_max is all there is.
  double min_cost_length_m{2.0};
  /// Terms scaled to be comparable: time as the share of the time at the target speed, the
  /// distance from the race line as mean(d^2) / half_room^2, the switch of the end offset as
  /// ((d_end - previous d_end) / half_room)^2, the jerk of the quintic as J S^3 (a tie-breaker).
  double w_time{1.0};
  double w_line{0.3};
  double w_switch{0.1};
  double w_jerk{0.01};
  /// Grid of the candidates' speed profiles and their length: braking from the target speed to
  /// a stop (1.5 x) plus 5 m, or the longest candidate's reach, at most the speed profile's max_length_m.
  double profile_step_m{0.1};
  /// A candidate's profile is reachable when the start speed is at most the profile's ceiling
  /// plus this (grid and speed tracking noise).
  double speed_tolerance_mps{0.1};
  /// Where the controller follows a plan's profile, the speed command falls by at most this per
  /// second of the node clock (simulated time in a simulator session) since the last command
  /// (m/s^2); 0: no limit. The controller (FrenetPursuit::step), not the planner, reads it.
  double cmd_decel{0.0};
  /// With a samples file, the candidates of every n-th plan are appended to it.
  std::string samples_file;
  int log_every_n_plans{5};
};

/// The offline race line: course frame, one row per sample of the closed lap.
struct RaceLine
{
  std::vector<double> d;   ///< offset from the lane centre (left positive)
  std::vector<double> k;   ///< curvature of the line (1/m, left positive), empty without the column curvature_1pm
  std::vector<double> x;
  std::vector<double> y;
  bool valid() const {return x.size() >= 3;}
  /// Reads the CSV of tools/raceline_map.py ('#' lines, a header, columns s_m,d_m,x_m,y_m,..., and
  /// curvature_1pm if present).
  /// Returns an empty string, or the reason.
  std::string load(const std::string & path);
};

/// Offset from the lane centre of every sample of a reference line's table.
struct RacePath
{
  double s_begin{0.0};
  double ds{0.02};
  std::vector<double> o;
  /// Curvature of the race line at every sample and its derivative d kappa / d s (central
  /// differences over the table); empty when the CSV has no curvature column (the reference
  /// line's own curvature is then used).
  std::vector<double> kappa;
  std::vector<double> dkappa;
  bool valid() const {return !o.empty();}
  bool hasKappa() const {return !kappa.empty() && kappa.size() == o.size();}
  double at(double s) const;
  double kappaAt(double s) const;
  double dkappaAt(double s) const;
};

/// Offsets of the reference line's samples (s in [0, length]; the extensions take the end values)
/// from the nearest race line point; max_dev: the largest distance of a sample from the race
/// line. False if the line is invalid.
bool matchRaceLine(const ReferenceLine & ref, const RaceLine & line, RacePath * out, double * max_dev);

/// One candidate of a plan, for the samples file and the tests.
struct RaceCandidateInfo
{
  int id{0};
  bool valid{false};
  std::string reason;     ///< "" (valid), room, curvature, reach or collision
  double cost{0.0};
  double lane_excursion{0.0};   ///< largest |lane offset| of base_link over the checked length (m)
  bool selected{false};
  double T{0.0};
  double S{0.0};
  double d_end{0.0};
  double time_s{0.0};     ///< time to cover the cost distance
  /// Whether the reach was evaluated for this candidate (not for those refused for room before the
  /// least-violation block, nor for curvature violators) and, if so, whether the start speed is
  /// within speed_tolerance_mps of the profile's ceiling (the notion of the ranking key).
  bool reach_evaluated{false};
  bool within_reach{false};
  std::vector<Point2> points;   ///< 60 points along it, path frame (when the log is asked for)
};

struct RacePlanInfo
{
  int candidates{0};
  /// Candidates within the room, curvature and reach limits (the collision check stops at the
  /// first free one in the order of cost, so it is not counted here).
  int within_limits{0};
  /// No candidate was within the limits and free: the one of least violation was taken.
  bool least_violation{false};
  /// Decided by the ranking key: the room part (excess over the lane border) against the reach
  /// part, counted only beyond speed_tolerance_mps; ties go to room.
  bool least_violation_room{false};
  /// The chosen candidate's room violation (path excess over lane_limit_m, relative) plus its raw
  /// reach violation ((v_start / ceiling)^2 - 1); not the ranking key (which counts reach only
  /// beyond speed_tolerance_mps).
  double least_violation_value{0.0};
  double d_end{0.0};
  int collision_checks{0};   ///< poses checked against the costmap
  /// Candidates rejected, by reason (a candidate is counted once, at its first reason).
  int rejected_room{0};
  int rejected_curvature{0};
  int rejected_reach{0};
  int rejected_collision{0};
  std::vector<RaceCandidateInfo> log;   ///< filled when the caller asks for it
};

}  // namespace frenet_pursuit_controller

#endif  // FRENET_PURSUIT_CONTROLLER__RACE_PLANNER_HPP_
