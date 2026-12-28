// ParkPathController: Nav2's Regulated Pure Pursuit for bay parking (nav2_params_bay_parking.yaml,
// controller ParkPath), with one change to its command: driving forward, the yaw rate belongs to
// the speed the rover has, not to the speed it was asked for.
//
// Why. Regulated Pure Pursuit sends linear.x = 0.30 m/s and angular.z = 0.30 * k for the
// curvature k it steers at. With drive_mode speed_rate PX4 holds that yaw rate, forward by feedback
// on the measured one, while the speed sags on the tight arc into a bay: measured 0.13 to 0.20 m/s
// in eight nose-in runs in the simulator. The curvature driven is yaw rate / speed, so the rover
// turned at up to 2.7 1/m where the path has 2.2 (radius 0.45 m), cut the arc by about 2 cm and
// swung out again at its end: parked 13 to 17 deg askew, and between two parked rovers the
// projected arc touched the neighbour (error 104). Evidence and the desk model:
// artifacts/ai/open-tasks-sim/wp2/ (arc_profile_output.txt, park_variants_output.txt).
//
// The rule (yawRateAtSpeed): angular.z = k * v with v the measured forward speed (the odometry
// twist the controller server passes in), at least 0 and at most the commanded speed, so the
// command never turns harder than Regulated Pure Pursuit's own. In reverse nothing is changed:
// PX4 has no yaw rate feedback there and its feed-forward counts a speed below 0.3 m/s
// (RA_RATE_SPD_MIN) as 0.3, so 0.30 * k already is the wheel angle of k.
//
// Everything else is Regulated Pure Pursuit's: its parameters, topics, plan handling and its
// collision check, which looks at its own command (0.30 m/s, 0.30 * k: the arc of curvature k)
// before this rule and stops the rover as before.
#ifndef ACKERMANN_NAV2_BRINGUP__PARK_PATH_CONTROLLER_HPP_
#define ACKERMANN_NAV2_BRINGUP__PARK_PATH_CONTROLLER_HPP_

#include <algorithm>
#include <cmath>

#include "nav2_regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.hpp"

namespace ackermann_nav2_bringup
{

/// The yaw rate to send for a command (linear, angular) at the measured forward speed (rule
/// above). A measured speed that is not finite counts as the commanded one: the command unchanged.
inline double yawRateAtSpeed(double linear, double angular, double measured)
{
  if (!(linear > 0.0) || !std::isfinite(measured)) {
    return angular;
  }
  return angular * std::clamp(measured, 0.0, linear) / linear;
}

class ParkPathController
  : public nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController
{
public:
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;
};

}  // namespace ackermann_nav2_bringup

#endif  // ACKERMANN_NAV2_BRINGUP__PARK_PATH_CONTROLLER_HPP_
