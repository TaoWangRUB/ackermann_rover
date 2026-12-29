// The collision check that guards a path into a bay, run on the path before it is driven
// (openspec change add-bay-parking). No ROS types.
//
// The controller ParkPath is Nav2's Regulated Pure Pursuit with its collision check: every cycle it
// projects its command in steps of one costmap cell up to the look-ahead point and stops the rover
// when the padded footprint's edge touches a lethal cell. planBayPath's rule (the outline without
// padding, 0.01 m inside the own lane and the bay) says nothing about that check: beside an
// occupied bay its path into A2 left 5 mm between the padded footprint and the neighbour's cells,
// and the check stopped a rover without any tracking error at 7 of 38 poses of the last arc
// (park_beside_parked, 2026-12-28; artifacts/ai/open-tasks-sim/wp2c/part1.md).
//
// ParkPathCheck is that check (Nav2 1.3.11: collision_checker.cpp isCollisionImminent,
// footprint_collision_checker.cpp footprintCost, regulated_pure_pursuit_controller.cpp
// getLookAheadPoint) on a costmap's cells. Which costmap matters: it has to be the controller's own
// (/local_costmap/get_costmap). The global costmap holds the same obstacles on other cells: its grid
// starts where RTAB-Map's map starts, half a cell (0.025 m) off the local one's in both axes, and
// the face of the box in A3 stood 0.025 m farther from the path there. Read from the global costmap
// this check left the path 0.024 m of room and kept it; the controller's cells left it none and
// stopped the rover (park_beside_parked, 4 of 5 runs of 2026-12-28; the recorded one:
// artifacts/ai/open-tasks-sim/wp2d/).
//
// A path "keeps the allowance" when the check stays free from every pose of it (0.02 m apart) with
// the rover in nine places there: every combination of 0 and +-offset_m across with 0 and
// +-heading_rad. That is what is tested, and no more: a rover between two poses, or off the path by
// less than the limits, can still be stopped. In a desk sample of 150 kept ways into A2 with
// at most 0.06 m of room, 62 had such a state inside the allowance, always between two poses, at most
// 0.15 % of a path's states; no recorded run was stopped by one
// (artifacts/ai/open-tasks-sim/review_bay_parking/findings.md, finding 4).
#ifndef ACKERMANN_NAV2_BRINGUP__PARK_PATH_CHECK_HPP_
#define ACKERMANN_NAV2_BRINGUP__PARK_PATH_CHECK_HPP_

#include <cmath>
#include <cstddef>
#include <vector>

#include "ackermann_nav2_bringup/bay_parking.hpp"

namespace ackermann_nav2_bringup
{

struct ParkCheckParams
{
  Outline outline;             ///< the costmaps' footprint without padding (nav2_params.yaml)
  double padding_m{0.05};      ///< the costmaps' footprint_padding (nav2_params.yaml)
  double lookahead_m{0.20};    ///< ParkPath lookahead_dist (nav2_params_bay_parking.yaml)
  double speed_mps{0.30};      ///< ParkPath desired_linear_vel
  double horizon_s{1.0};       ///< ParkPath max_allowed_time_to_collision_up_to_carrot
  /// The tracking allowance: how far the rover may be beside the path and turned against it. The
  /// default is the way into a perpendicular bay, from the runs into A2 of 2026-12-28 (PX4 speed
  /// and rate mode, simulator profile; 492 control cycles on the last arc of six runs,
  /// artifacts/ai/open-tasks-sim/wp2c/p1_3_errors.txt): 95 % of the cycles were within 8.0 mm and
  /// 2.9 deg (largest 9.3 mm, 4.1 deg), rounded up. A seventh run is left out of that sample: s4/R3,
  /// 95 % within 18.6 mm and 7.5 deg (largest 19.6 mm, 8.0 deg). It was driven before the yaw rate
  /// rule divided by the speed behind the collision monitor (park_path_controller.hpp), beside a
  /// parked rover where the monitor slowed it. The way out has its own allowance (BayExit's ports).
  /// Not measured on the rover.
  double offset_m{0.010};
  double heading_rad{3.0 * M_PI / 180.0};
};

class ParkPathCheck
{
public:
  /// data: Nav2's costs row by row from the origin's corner (nav2_msgs Costmap), 254 = obstacle.
  /// to_costmap: the pose of the path's frame (the lane map's) in the costmap's frame.
  /// A data vector of the wrong size, no positive resolution: ok() false.
  ParkPathCheck(
    const std::vector<unsigned char> & data, std::size_t size_x, std::size_t size_y,
    double resolution, double origin_x, double origin_y, const Pose2 & to_costmap,
    const ParkCheckParams & params);

  bool ok() const {return ok_;}
  const ParkCheckParams & params() const {return params_;}

  /// The controller's check for a rover at `rover` (in the path's frame) that follows poses
  /// [from, to] of a path (one direction): true when it would stop the rover.
  bool stops(
    const Pose2 & rover, const std::vector<PathPose2> & path, std::size_t from, std::size_t to) const;

  /// Whether every pose of the path (a part before and one after the cusp, each driven on its own)
  /// keeps the allowance: the nine combinations of the file comment at the path's own poses, nothing
  /// between them.
  bool keepsAllowance(const BayPathResult & path) const;

  /// Whether the costmap reaches over everything the check can look at along the path: beyond its
  /// edge there may be an obstacle nobody knows of (the controller's costmap is a window around the
  /// rover).
  bool covers(const BayPathResult & path) const;

  /// The least distance between the padded footprint's edge and an obstacle's cell (a square) over
  /// the poses the check looks at along the path, without tracking error; 0 when it touches one;
  /// kFar where no obstacle is nearer than that. planBayPath ranks the paths that keep the allowance
  /// by it and the log says it; it does not decide whether a path is taken.
  double room(const BayPathResult & path) const;
  static constexpr double kFar = 1.0;

private:
  bool lethal(long i, long j) const;
  /// The footprint's edge at a pose (costmap frame) touches an obstacle's cell.
  bool touches(const Pose2 & p) const;
  double distance(const Pose2 & p) const;
  bool nearObstacle(const Pose2 & p) const;
  Pose2 toCostmap(const Pose2 & p) const;
  /// The poses the check looks at (costmap frame), the rover's own first.
  std::vector<Pose2> projection(
    const Pose2 & rover, const std::vector<PathPose2> & path, std::size_t from, std::size_t to) const;

  bool ok_{false};
  ParkCheckParams params_;
  std::vector<unsigned char> data_;
  long nx_{0}, ny_{0};
  double res_{0.0}, ox_{0.0}, oy_{0.0};
  Pose2 frame_;
  double reach_{0.0};              // the padded footprint's farthest corner from base_link
  std::vector<Point2> obstacles_;  // centres of the lethal cells, costmap frame
};

}  // namespace ackermann_nav2_bringup

#endif  // ACKERMANN_NAV2_BRINGUP__PARK_PATH_CHECK_HPP_
