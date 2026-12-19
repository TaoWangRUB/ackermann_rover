// StopDistanceGoalChecker (bay parking's park_goal_checker): the rule with poses and speeds set by
// hand and its parameters read from a lifecycle node under the plugin name. Loading it through
// pluginlib: test_stop_distance_goal_checker_plugin.cpp. ROS_DOMAIN_ID 74, this machine only
// (CMakeLists.txt); nothing is published.

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "ackermann_nav2_bringup/stop_distance_goal_checker.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

using ackermann_nav2_bringup::StopDistanceGoalChecker;

namespace
{

const char kPlugin[] = "park_goal_checker";

geometry_msgs::msg::Pose pose(double x, double y)
{
  geometry_msgs::msg::Pose p;
  p.position.x = x;
  p.position.y = y;
  p.orientation.w = 1.0;
  return p;
}

geometry_msgs::msg::Twist speed(double vx, double vy = 0.0)
{
  geometry_msgs::msg::Twist v;
  v.linear.x = vx;
  v.linear.y = vy;
  return v;
}

std::shared_ptr<rclcpp_lifecycle::LifecycleNode> makeNode(
  const std::string & name, const std::vector<rclcpp::Parameter> & overrides = {})
{
  rclcpp::NodeOptions options;
  options.parameter_overrides(overrides);
  return std::make_shared<rclcpp_lifecycle::LifecycleNode>(name, options);
}

class Checker : public ::testing::Test
{
protected:
  void init(const std::vector<rclcpp::Parameter> & overrides = {})
  {
    node_ = makeNode("stop_distance_goal_checker_test", overrides);
    checker_.initialize(node_, kPlugin, nullptr);
  }

  // A goal at the origin, the robot `d` away along a diagonal (x and y both count).
  bool reachedAt(double d, double vx, double vy = 0.0)
  {
    const double s = d / std::sqrt(2.0);
    return checker_.isGoalReached(pose(s, -s), pose(0.0, 0.0), speed(vx, vy));
  }

  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node_;
  StopDistanceGoalChecker checker_;
};

TEST_F(Checker, DefaultsAreTheDesignValues)
{
  init();
  EXPECT_DOUBLE_EQ(checker_.xyGoalTolerance(), 0.018);
  EXPECT_DOUBLE_EQ(checker_.runOnS(), 0.207);
  EXPECT_TRUE(checker_.stateful());
  // At the parking speed the old fixed tolerance (PositionGoalChecker, 0.08 m).
  EXPECT_NEAR(checker_.toleranceAt(0.30), 0.080, 1e-3);
  EXPECT_NEAR(checker_.toleranceAt(-0.30), 0.080, 1e-3);
}

TEST_F(Checker, AtStandstillReachedWithinTheToleranceOnly)
{
  init({rclcpp::Parameter("park_goal_checker.stateful", false)});
  EXPECT_TRUE(reachedAt(0.0, 0.0));
  EXPECT_TRUE(reachedAt(0.0179, 0.0));
  EXPECT_FALSE(reachedAt(0.0181, 0.0));
  EXPECT_FALSE(reachedAt(0.050, 0.0));
}

TEST_F(Checker, AtTheParkingSpeedReachedWithinTheOldTolerance)
{
  // 0.018 + 0.30 * 0.207 = 0.0801 m: where PositionGoalChecker with 0.08 m ended a part.
  init({rclcpp::Parameter("park_goal_checker.stateful", false)});
  EXPECT_TRUE(reachedAt(0.079, 0.30));
  EXPECT_TRUE(reachedAt(0.0800, 0.30));
  EXPECT_FALSE(reachedAt(0.0803, 0.30));
  EXPECT_FALSE(reachedAt(0.086, 0.30));
}

TEST_F(Checker, ReverseCountsByItsMagnitude)
{
  init({rclcpp::Parameter("park_goal_checker.stateful", false)});
  for (double d : {0.010, 0.040, 0.079, 0.0800, 0.0803, 0.086, 0.2}) {
    EXPECT_EQ(reachedAt(d, -0.30), reachedAt(d, 0.30)) << d;
  }
  // A sideways component counts too (hypot of linear.x and linear.y).
  EXPECT_TRUE(reachedAt(0.0800, 0.18, -0.24));
  EXPECT_FALSE(reachedAt(0.0803, 0.18, -0.24));
}

TEST_F(Checker, BetweenStandstillAndFullSpeedTheToleranceGrowsWithTheSpeed)
{
  // The 0.086 m reverse part of 2026-12-19: not reached at the start, reached once the rover is
  // close enough to come to rest at the end at its speed.
  init({rclcpp::Parameter("park_goal_checker.stateful", false)});
  EXPECT_FALSE(reachedAt(0.086, 0.0));
  EXPECT_FALSE(reachedAt(0.050, -0.10));   // tolerance 0.0387
  EXPECT_TRUE(reachedAt(0.038, -0.10));
}

TEST_F(Checker, StatefulStaysReachedUntilReset)
{
  init();
  EXPECT_FALSE(reachedAt(0.050, 0.0));
  EXPECT_TRUE(reachedAt(0.010, 0.0));
  // The rover runs on past the end and away from it: still reached.
  EXPECT_TRUE(reachedAt(0.500, 0.0));
  EXPECT_TRUE(reachedAt(0.500, 0.30));
  checker_.reset();
  EXPECT_FALSE(reachedAt(0.500, 0.0));
  EXPECT_FALSE(reachedAt(0.050, 0.0));
}

// A speed that is not finite (a broken odometry message) counts as standstill: the part still
// ends within xy_goal_tolerance (a NaN tolerance would never end it).
TEST_F(Checker, SpeedThatIsNotFiniteCountsAsStandstill)
{
  init({rclcpp::Parameter("park_goal_checker.stateful", false)});
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  EXPECT_TRUE(reachedAt(0.0179, nan));
  EXPECT_FALSE(reachedAt(0.0181, nan));
  EXPECT_TRUE(reachedAt(0.0179, inf));
  EXPECT_FALSE(reachedAt(0.0181, 0.0, inf));
}

TEST_F(Checker, NotStatefulJudgesEveryCallAfresh)
{
  init({rclcpp::Parameter("park_goal_checker.stateful", false)});
  EXPECT_TRUE(reachedAt(0.010, 0.0));
  EXPECT_FALSE(reachedAt(0.500, 0.0));
  EXPECT_TRUE(reachedAt(0.010, 0.0));
}

TEST_F(Checker, ParametersAreReadFromTheNodeUnderThePluginName)
{
  init({rclcpp::Parameter("park_goal_checker.xy_goal_tolerance", 0.03),
      rclcpp::Parameter("park_goal_checker.run_on_s", 0.5),
      rclcpp::Parameter("park_goal_checker.stateful", false)});
  EXPECT_DOUBLE_EQ(checker_.xyGoalTolerance(), 0.03);
  EXPECT_DOUBLE_EQ(checker_.runOnS(), 0.5);
  EXPECT_FALSE(checker_.stateful());
  EXPECT_TRUE(node_->has_parameter("park_goal_checker.run_on_s"));
  EXPECT_TRUE(reachedAt(0.129, 0.2));    // 0.03 + 0.2 * 0.5 = 0.13
  EXPECT_FALSE(reachedAt(0.131, 0.2));

  // Changed at run time, as Nav2's checkers allow.
  const auto results = node_->set_parameters({
      rclcpp::Parameter("park_goal_checker.xy_goal_tolerance", 0.018),
      rclcpp::Parameter("park_goal_checker.run_on_s", 0.207),
      rclcpp::Parameter("park_goal_checker.stateful", true)});
  for (const auto & r : results) {
    EXPECT_TRUE(r.successful);
  }
  EXPECT_DOUBLE_EQ(checker_.xyGoalTolerance(), 0.018);
  EXPECT_DOUBLE_EQ(checker_.runOnS(), 0.207);
  EXPECT_TRUE(checker_.stateful());
}

TEST_F(Checker, TolerancesAreThoseAtTheLastSpeed)
{
  init();
  geometry_msgs::msg::Pose pose_tolerance;
  geometry_msgs::msg::Twist vel_tolerance;
  ASSERT_TRUE(checker_.getTolerances(pose_tolerance, vel_tolerance));
  EXPECT_DOUBLE_EQ(pose_tolerance.position.x, 0.018);   // no speed seen yet
  EXPECT_DOUBLE_EQ(pose_tolerance.position.y, 0.018);
  EXPECT_DOUBLE_EQ(pose_tolerance.orientation.w, 1.0);
  EXPECT_EQ(vel_tolerance.linear.x, std::numeric_limits<double>::lowest());

  reachedAt(1.0, -0.30);
  ASSERT_TRUE(checker_.getTolerances(pose_tolerance, vel_tolerance));
  EXPECT_NEAR(pose_tolerance.position.x, 0.080, 1e-3);
  EXPECT_NEAR(pose_tolerance.position.y, 0.080, 1e-3);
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
