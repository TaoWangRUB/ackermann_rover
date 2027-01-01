// ParkPathController: Nav2's Regulated Pure Pursuit for bay parking (nav2_params_bay_parking.yaml,
// controller ParkPath), with one change to its command: driving forward, the yaw rate belongs to
// the speed the rover has, not to the speed it was asked for.
//
// Why. Regulated Pure Pursuit sends linear.x = 0.30 m/s and angular.z = 0.30 * k for the
// curvature k it steers at. With drive_mode speed_rate PX4 holds that yaw rate, forward by feedback
// on the measured one, while the speed sags on the tight arc into a bay: measured 0.13 to 0.20 m/s
// in eight nose-in runs in the simulator. The curvature driven is yaw rate / speed, so the rover
// turned at up to 2.7 1/m where the path has 2.2 (radius 0.45 m), cut the arc by about 2 cm and
// swung out again at its end: parked 13 to 17 deg askew. With the rule ten nose-in parks ended 0.9 to
// 3.3 deg askew (simulator, 2026-12-28; artifacts/ai/open-tasks-sim/ s4: 1.87, 1.67, 1.92, 1.40; s6:
// 0.95; s11: 1.09, 0.90, 2.92; s13: 3.29, 1.89). Evidence and the desk model:
// artifacts/ai/open-tasks-sim/wp2/ (arc_profile_output.txt, park_variants_output.txt).
//
// The rule (yawRateAtSpeed): angular.z = k * v with v the measured forward speed (the odometry
// twist the controller server passes in), at least 0 and at most the commanded speed, so the
// command never turns harder than Regulated Pure Pursuit's own. In reverse nothing is changed:
// PX4 has no yaw rate feedback there and its feed-forward counts a speed below 0.3 m/s
// (RA_RATE_SPD_MIN) as 0.3, so 0.30 * k already is the wheel angle of k.
//
// Behind this controller the collision monitor multiplies linear.x and angular.z by one ratio r
// when it slows the rover. That keeps the curvature of a command whose yaw rate belongs to its own
// speed; this one's belongs to the measured speed, and r * k * v at speed v is the curvature r * k:
// slowed to 0.42 beside a parked rover, the rover turned at 1.5 1/m where 2.2 was planned and ran
// 17 mm wide (park_beside_parked, 2026-12-28;
// artifacts/ai/open-tasks-sim/wp2b/b1_replay.txt). So the rule divides by the speed PX4 was last
// asked for behind the monitor (r * 0.30), read back from the drive's command topic: in steady state
// the yaw rate that arrives is k * v again. Without a recent command there, or while it is zero, it
// divides by this controller's own speed (r = 1).
// The command read back has passed the velocity smoother as well as the monitor. While the smoother
// ramps the speed up, its ramp reads like a slow-down by the monitor: for two to three control cycles
// in the base profile the yaw rate is not k * v. It is never above Regulated Pure Pursuit's own.
//
// Everything else is Regulated Pure Pursuit's: its parameters, topics, plan handling and its
// collision check, which looks at its own command (0.30 m/s, 0.30 * k: the arc of curvature k)
// before this rule and stops the rover as before.
//
// What this rule does not cure: the stop between two parked rovers in park_beside_parked
// (error 104). That path is stopped by the collision check with no tracking error at all, because
// it has no room on this controller's costmap; the planner now takes a path only with room there
// (park_path_check.hpp; design D11 item 4 of add-bay-parking).
#ifndef ACKERMANN_NAV2_BRINGUP__PARK_PATH_CONTROLLER_HPP_
#define ACKERMANN_NAV2_BRINGUP__PARK_PATH_CONTROLLER_HPP_

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.hpp"

namespace ackermann_nav2_bringup
{

/// The yaw rate to send for a command (linear, angular) at the measured forward speed (rule
/// above). driven: the speed PX4 is asked for behind the collision monitor; not above 0, not finite
/// or above linear counts as linear (not slowed). A measured speed that is not finite counts as the
/// commanded one: the command unchanged. Never more than angular.
inline double yawRateAtSpeed(
  double linear, double angular, double measured, double driven = 0.0)
{
  if (!(linear > 0.0) || !std::isfinite(measured)) {
    return angular;
  }
  const double asked = driven > 0.0 && driven < linear ? driven : linear;
  return angular * std::clamp(measured, 0.0, asked) / asked;
}

class ParkPathController
  : public nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController
{
public:
  /// Topic (TwistStamped) of the command as it leaves the collision monitor for the drive. A name
  /// of its own, because the controller server's cmd_vel is remapped to cmd_vel_nav:
  /// nav2_bringup.launch.py maps it to cmd_vel.
  static constexpr const char * kDriveCommandTopic = "park_path/drive_command";
  /// A drive command older than this (wall time) is not used, as in the monitor's steering adapter.
  static constexpr double kDriveCommandTimeoutS = 0.5;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
  void cleanup() override;

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;

private:
  /// linear.x of the newest drive command, 0 without a recent one.
  double driveSpeed();

  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr drive_sub_;
  std::mutex drive_mutex_;   // the subscription and the control loop run on different threads
  double drive_speed_{0.0};
  std::chrono::steady_clock::time_point drive_time_{};
};

}  // namespace ackermann_nav2_bringup

#endif  // ACKERMANN_NAV2_BRINGUP__PARK_PATH_CONTROLLER_HPP_
