// StopDistanceGoalChecker: a Nav2 goal checker (nav2_core::GoalChecker) meant to end a path where
// the rover comes to rest, not where the stop is sent (bay parking, design D5 of the openspec
// change add-bay-parking).
//
// Reached when the distance in x/y from the robot to the goal is at most
//
//     xy_goal_tolerance + |v| * run_on_s
//
// with |v| the linear speed of the velocity the controller server passes in (the odometry
// twist: hypot of linear.x and linear.y, so reverse counts by its magnitude). Position only, the
// heading is not checked (like nav2_controller::PositionGoalChecker). After the stop the rover
// runs on about |v| * run_on_s, so a part driven at full speed ends early by its run-on and a
// short part, not yet up to speed, ends close to its end. The run-on is taken as proportional to
// the speed; it is measured at 0.30 m/s only (once at 0.115 m/s, still accelerating, the rover ran
// on 0.035 m, more than the 0.024 m this gives). A speed that is not finite counts as 0.
//
// Parameters (under the plugin name, as Nav2's goal checkers declare them; changeable at run
// time): xy_goal_tolerance (m, default 0.018), run_on_s (s, default 0.207: the run-on of 0.062 m
// after a stop from 0.30 m/s, divided by that speed), stateful (default true: once reached it
// stays reached until reset(), which the controller server calls for every new path).
//
// getTolerances() gives the tolerance at the speed of the last isGoalReached() call (speed 0
// before the first call and after reset(), i.e. 0.018 m): 0.080 m at 0.30 m/s with the defaults.
#ifndef ACKERMANN_NAV2_BRINGUP__STOP_DISTANCE_GOAL_CHECKER_HPP_
#define ACKERMANN_NAV2_BRINGUP__STOP_DISTANCE_GOAL_CHECKER_HPP_

#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav2_core/goal_checker.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace ackermann_nav2_bringup
{

class StopDistanceGoalChecker : public nav2_core::GoalChecker
{
public:
  StopDistanceGoalChecker() = default;
  ~StopDistanceGoalChecker() override = default;

  void initialize(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    const std::string & plugin_name,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void reset() override;

  bool isGoalReached(
    const geometry_msgs::msg::Pose & query_pose, const geometry_msgs::msg::Pose & goal_pose,
    const geometry_msgs::msg::Twist & velocity) override;

  bool getTolerances(
    geometry_msgs::msg::Pose & pose_tolerance,
    geometry_msgs::msg::Twist & vel_tolerance) override;

  // The x/y tolerance at a linear speed (m/s, its magnitude is used).
  double toleranceAt(double speed) const;

  double xyGoalTolerance() const {return xy_goal_tolerance_;}
  double runOnS() const {return run_on_s_;}
  bool stateful() const {return stateful_;}

private:
  rcl_interfaces::msg::SetParametersResult onParameters(
    const std::vector<rclcpp::Parameter> & parameters);

  std::string plugin_name_;
  double xy_goal_tolerance_{0.018};
  double run_on_s_{0.207};
  bool stateful_{true};
  bool reached_{false};
  double last_speed_{0.0};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameters_handle_;
};

}  // namespace ackermann_nav2_bringup

#endif  // ACKERMANN_NAV2_BRINGUP__STOP_DISTANCE_GOAL_CHECKER_HPP_
