// ParkPathController (rule and reason: park_path_controller.hpp).

#include "ackermann_nav2_bringup/park_path_controller.hpp"

#include <cstdio>
#include <memory>
#include <string>
#include <utility>

#include "nav2_core/controller_exceptions.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace ackermann_nav2_bringup
{

void ParkPathController::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  RegulatedPurePursuitController::configure(parent, std::move(name), tf, costmap_ros);
  clock_ = parent.lock()->get_clock();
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

void ParkPathController::reset()
{
  standing_since_.reset();
  RegulatedPurePursuitController::reset();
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
  const rclcpp::Time now = clock_->now();
  const rclcpp::Time pose_time(pose.header.stamp, now.get_clock_type());
  const double pose_age_s = (now - pose_time).seconds();
  const double limit_s = [this]() {   // the base class takes the same mutex below
      std::lock_guard<std::mutex> lock(param_handler_->getMutex());
      return params_->transform_tolerance;
    }();
  if (pose_time.nanoseconds() != 0 && pose_age_s > limit_s) {
    char text[120];
    std::snprintf(text, sizeof(text), "ParkPathController: the rover's pose is %.2f s old (limit %.2f s): "
      "the odometry has stopped", pose_age_s, limit_s);
    throw nav2_core::ControllerTFError(text);
  }
  auto cmd = RegulatedPurePursuitController::computeVelocityCommands(pose, velocity, goal_checker);
  double measured = velocity.linear.x;
  if (cmd.twist.linear.x > 0.0 && measured <= 0.0) {
    if (!standing_since_ || now < *standing_since_) {   // the simulator's clock can start again
      standing_since_ = now;
    }
    if ((now - *standing_since_).seconds() > kStandstillLimitS) {
      measured = cmd.twist.linear.x;
    }
  } else {
    standing_since_.reset();
  }
  cmd.twist.angular.z = yawRateAtSpeed(
    cmd.twist.linear.x, cmd.twist.angular.z, measured, driveSpeed());
  return cmd;
}

}  // namespace ackermann_nav2_bringup

PLUGINLIB_EXPORT_CLASS(ackermann_nav2_bringup::ParkPathController, nav2_core::Controller)
