// ParkPathController (rule and reason: park_path_controller.hpp).

#include "ackermann_nav2_bringup/park_path_controller.hpp"

#include "pluginlib/class_list_macros.hpp"

namespace ackermann_nav2_bringup
{

geometry_msgs::msg::TwistStamped ParkPathController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * goal_checker)
{
  auto cmd = RegulatedPurePursuitController::computeVelocityCommands(pose, velocity, goal_checker);
  cmd.twist.angular.z =
    yawRateAtSpeed(cmd.twist.linear.x, cmd.twist.angular.z, velocity.linear.x);
  return cmd;
}

}  // namespace ackermann_nav2_bringup

PLUGINLIB_EXPORT_CLASS(ackermann_nav2_bringup::ParkPathController, nav2_core::Controller)
