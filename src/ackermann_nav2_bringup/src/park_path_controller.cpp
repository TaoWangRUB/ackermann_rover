// ParkPathController (rule and reason: park_path_controller.hpp).

#include "ackermann_nav2_bringup/park_path_controller.hpp"

#include <memory>
#include <string>
#include <utility>

#include "pluginlib/class_list_macros.hpp"

namespace ackermann_nav2_bringup
{

void ParkPathController::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  RegulatedPurePursuitController::configure(parent, std::move(name), tf, costmap_ros);
  drive_sub_ = parent.lock()->create_subscription<geometry_msgs::msg::TwistStamped>(
    kDriveCommandTopic, rclcpp::QoS(1),
    [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr msg) {
      std::lock_guard<std::mutex> lock(drive_mutex_);
      drive_speed_ = msg->twist.linear.x;
      drive_time_ = std::chrono::steady_clock::now();
    });
}

void ParkPathController::cleanup()
{
  drive_sub_.reset();
  RegulatedPurePursuitController::cleanup();
}

double ParkPathController::driveSpeed()
{
  std::lock_guard<std::mutex> lock(drive_mutex_);
  const double age_s = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - drive_time_).count();
  return age_s <= kDriveCommandTimeoutS ? drive_speed_ : 0.0;
}

geometry_msgs::msg::TwistStamped ParkPathController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * goal_checker)
{
  auto cmd = RegulatedPurePursuitController::computeVelocityCommands(pose, velocity, goal_checker);
  cmd.twist.angular.z = yawRateAtSpeed(
    cmd.twist.linear.x, cmd.twist.angular.z, velocity.linear.x, driveSpeed());
  return cmd;
}

}  // namespace ackermann_nav2_bringup

PLUGINLIB_EXPORT_CLASS(ackermann_nav2_bringup::ParkPathController, nav2_core::Controller)
