// StopDistanceGoalChecker (rule and parameters: stop_distance_goal_checker.hpp).

#include "ackermann_nav2_bringup/stop_distance_goal_checker.hpp"

#include <cmath>
#include <limits>

#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace ackermann_nav2_bringup
{

void StopDistanceGoalChecker::initialize(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  const std::string & plugin_name,
  const std::shared_ptr<nav2_costmap_2d::Costmap2DROS>/*costmap_ros*/)
{
  plugin_name_ = plugin_name;
  auto node = parent.lock();

  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".xy_goal_tolerance", rclcpp::ParameterValue(0.018));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".run_on_s", rclcpp::ParameterValue(0.207));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".stateful", rclcpp::ParameterValue(true));

  node->get_parameter(plugin_name + ".xy_goal_tolerance", xy_goal_tolerance_);
  node->get_parameter(plugin_name + ".run_on_s", run_on_s_);
  node->get_parameter(plugin_name + ".stateful", stateful_);

  parameters_handle_ = node->add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & parameters) {
      return onParameters(parameters);
    });
}

void StopDistanceGoalChecker::reset()
{
  reached_ = false;
  last_speed_ = 0.0;
}

double StopDistanceGoalChecker::toleranceAt(double speed) const
{
  return xy_goal_tolerance_ + std::abs(speed) * run_on_s_;
}

bool StopDistanceGoalChecker::isGoalReached(
  const geometry_msgs::msg::Pose & query_pose, const geometry_msgs::msg::Pose & goal_pose,
  const geometry_msgs::msg::Twist & velocity)
{
  // A speed that is not a number (a broken odometry message) counts as standstill: the part
  // still ends within xy_goal_tolerance, it never runs on for want of a tolerance.
  const double speed = std::hypot(velocity.linear.x, velocity.linear.y);
  last_speed_ = std::isfinite(speed) ? speed : 0.0;
  if (stateful_ && reached_) {
    return true;
  }
  const double distance = std::hypot(
    query_pose.position.x - goal_pose.position.x, query_pose.position.y - goal_pose.position.y);
  const bool reached = distance <= toleranceAt(last_speed_);
  if (stateful_ && reached) {
    reached_ = true;
  }
  return reached;
}

bool StopDistanceGoalChecker::getTolerances(
  geometry_msgs::msg::Pose & pose_tolerance,
  geometry_msgs::msg::Twist & vel_tolerance)
{
  // As PositionGoalChecker: x/y given, no heading (identity), nothing else measured.
  const double invalid = std::numeric_limits<double>::lowest();
  const double xy = toleranceAt(last_speed_);
  pose_tolerance.position.x = xy;
  pose_tolerance.position.y = xy;
  pose_tolerance.position.z = invalid;
  pose_tolerance.orientation.x = 0.0;
  pose_tolerance.orientation.y = 0.0;
  pose_tolerance.orientation.z = 0.0;
  pose_tolerance.orientation.w = 1.0;
  vel_tolerance.linear.x = invalid;
  vel_tolerance.linear.y = invalid;
  vel_tolerance.linear.z = invalid;
  vel_tolerance.angular.x = invalid;
  vel_tolerance.angular.y = invalid;
  vel_tolerance.angular.z = invalid;
  return true;
}

rcl_interfaces::msg::SetParametersResult StopDistanceGoalChecker::onParameters(
  const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  for (const auto & parameter : parameters) {
    const auto & name = parameter.get_name();
    if (name.find(plugin_name_ + ".") != 0) {
      continue;
    }
    if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
      if (name == plugin_name_ + ".xy_goal_tolerance") {
        xy_goal_tolerance_ = parameter.as_double();
      } else if (name == plugin_name_ + ".run_on_s") {
        run_on_s_ = parameter.as_double();
      }
    } else if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
      if (name == plugin_name_ + ".stateful") {
        stateful_ = parameter.as_bool();
      }
    }
  }
  return result;
}

}  // namespace ackermann_nav2_bringup

PLUGINLIB_EXPORT_CLASS(ackermann_nav2_bringup::StopDistanceGoalChecker, nav2_core::GoalChecker)
