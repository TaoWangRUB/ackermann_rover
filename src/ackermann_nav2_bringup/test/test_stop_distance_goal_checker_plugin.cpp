// StopDistanceGoalChecker loaded by name through pluginlib, as the controller server loads its
// goal checkers (pluginlib::ClassLoader<nav2_core::GoalChecker>("nav2_core",
// "nav2_core::GoalChecker"), createUniqueInstance(<plugin parameter>), initialize(node, name)).
// This test does not link the plugin library: the class comes from the installed plugin
// description (goal_checker_plugins.xml). ROS_DOMAIN_ID 74, this machine only (CMakeLists.txt).

#include <gtest/gtest.h>

#include <memory>
#include <string>

#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav2_core/goal_checker.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace
{

geometry_msgs::msg::Pose pose(double x)
{
  geometry_msgs::msg::Pose p;
  p.position.x = x;
  p.orientation.w = 1.0;
  return p;
}

geometry_msgs::msg::Twist speed(double vx)
{
  geometry_msgs::msg::Twist v;
  v.linear.x = vx;
  return v;
}

TEST(Plugin, LoadsByNameAsTheControllerServerLoadsIt)
{
  pluginlib::ClassLoader<nav2_core::GoalChecker> loader("nav2_core", "nav2_core::GoalChecker");
  const std::string type = "ackermann_nav2_bringup::StopDistanceGoalChecker";
  ASSERT_TRUE(loader.isClassAvailable(type));
  EXPECT_EQ(loader.getClassPackage(type), "ackermann_nav2_bringup");
  auto checker = loader.createUniqueInstance(type);
  ASSERT_NE(checker, nullptr);

  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("park_goal_checker.stateful", false)});
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
    "stop_distance_goal_checker_plugin_test", options);
  checker->initialize(node, "park_goal_checker", nullptr);
  EXPECT_DOUBLE_EQ(node->get_parameter("park_goal_checker.xy_goal_tolerance").as_double(), 0.018);
  EXPECT_DOUBLE_EQ(node->get_parameter("park_goal_checker.run_on_s").as_double(), 0.207);
  // 0.079 m from the goal: reached at 0.30 m/s (tolerance 0.080), not at standstill (0.018).
  EXPECT_TRUE(checker->isGoalReached(pose(0.079), pose(0.0), speed(0.30)));
  EXPECT_TRUE(checker->isGoalReached(pose(0.079), pose(0.0), speed(-0.30)));
  EXPECT_FALSE(checker->isGoalReached(pose(0.079), pose(0.0), speed(0.0)));
}

}  // namespace

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
