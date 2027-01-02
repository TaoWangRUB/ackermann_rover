// ParkPathController (park_path_controller.hpp): the rule alone, and the plugin against Nav2's
// Regulated Pure Pursuit on the same pose, path, parameters and costmap; and ParkPathCheck, the copy
// of Regulated Pure Pursuit's collision check the planner uses (park_path_check.hpp), against the
// original. Both controllers are
// loaded by name through pluginlib as the controller server loads them (this test does not link
// the plugin library). ROS_DOMAIN_ID 76, this machine only (CMakeLists.txt).

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_core/controller_exceptions.hpp"
#include "nav2_core/goal_checker.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/buffer.h"

#include "ackermann_nav2_bringup/park_path_check.hpp"
#include "ackermann_nav2_bringup/park_path_controller.hpp"

using ackermann_nav2_bringup::yawRateAtSpeed;

namespace
{

constexpr double kRadius = 0.45;   // the parking path's arcs

TEST(YawRateAtSpeed, TheCurvatureIsKeptAtTheMeasuredSpeed)
{
  const double k = -1.0 / kRadius;
  EXPECT_NEAR(yawRateAtSpeed(0.30, 0.30 * k, 0.15), 0.15 * k, 1e-12);   // on the arc
  EXPECT_NEAR(yawRateAtSpeed(0.30, 0.30 * k, 0.30), 0.30 * k, 1e-12);
  EXPECT_NEAR(yawRateAtSpeed(0.30, 0.30 * k, 0.33), 0.30 * k, 1e-12);   // never harder than asked
  EXPECT_EQ(yawRateAtSpeed(0.30, 0.30 * k, 0.0), 0.0);                  // standing: no turn yet
  EXPECT_EQ(yawRateAtSpeed(0.30, 0.30 * k, -0.02), 0.0);                // still rolling back
}

TEST(YawRateAtSpeed, UnchangedInReverseStoppedAndWithoutASpeed)
{
  EXPECT_EQ(yawRateAtSpeed(-0.30, 0.66, -0.15), 0.66);
  EXPECT_EQ(yawRateAtSpeed(-0.30, 0.66, 0.0), 0.66);
  EXPECT_EQ(yawRateAtSpeed(0.0, 0.5, 0.2), 0.5);
  EXPECT_EQ(yawRateAtSpeed(0.30, 0.66, std::numeric_limits<double>::quiet_NaN()), 0.66);
}

TEST(YawRateAtSpeed, TheCurvatureSurvivesTheCollisionMonitorsRatio)
{
  // Nav2's collision monitor multiplies linear.x and angular.z by one ratio. What reaches PX4 must
  // still be curvature * measured speed (park_beside_parked, 2026-12-28: it was 0.42 of that).
  const double k = -1.0 / kRadius;
  for (const double ratio : {1.0, 11.0 / 12.0, 0.75, 5.0 / 12.0}) {
    const double driven = 0.30 * ratio;
    for (const double measured : {0.0, 0.4 * driven, 0.8 * driven, driven}) {
      const double sent = yawRateAtSpeed(0.30, 0.30 * k, measured, driven);
      EXPECT_NEAR(ratio * sent, k * measured, 1e-12) << ratio << ", " << measured;
      EXPECT_LE(std::fabs(sent), std::fabs(0.30 * k) + 1e-12);
    }
    // Still faster than asked (just slowed): never harder than Regulated Pure Pursuit's own.
    EXPECT_NEAR(yawRateAtSpeed(0.30, 0.30 * k, 0.30, driven), 0.30 * k, 1e-12);
  }
  // No drive command, one of zero, of the way back or above this one: as if not slowed.
  for (const double driven : {0.0, -0.30, 0.50, std::numeric_limits<double>::quiet_NaN()}) {
    EXPECT_NEAR(yawRateAtSpeed(0.30, 0.30 * k, 0.15, driven), 0.15 * k, 1e-12) << driven;
  }
}

/// A goal checker that is never reached (Regulated Pure Pursuit asks it for its tolerances only).
class NeverReached : public nav2_core::GoalChecker
{
public:
  void initialize(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr &, const std::string &,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS>) override {}
  void reset() override {}
  bool isGoalReached(
    const geometry_msgs::msg::Pose &, const geometry_msgs::msg::Pose &,
    const geometry_msgs::msg::Twist &) override {return false;}
  bool getTolerances(geometry_msgs::msg::Pose & p, geometry_msgs::msg::Twist &) override
  {
    p.position.x = 0.08;
    return true;
  }
};

class AgainstRegulatedPurePursuit : public ::testing::Test
{
protected:
  void SetUp() override
  {
    costmap_ = std::make_shared<nav2_costmap_2d::Costmap2DROS>("park_test_costmap");
    costmap_->set_parameter({"plugins", std::vector<std::string>{}});
    costmap_->set_parameter({"width", 6});
    costmap_->set_parameter({"height", 6});
    costmap_->set_parameter({"origin_x", -3.0});
    costmap_->set_parameter({"origin_y", -3.0});
    costmap_->set_parameter({"resolution", 0.05});
    costmap_->set_parameter({"footprint",
        "[[0.237, 0.108], [0.237, -0.108], [-0.066, -0.108], [-0.066, 0.108]]"});
    costmap_->set_parameter({"footprint_padding", 0.05});
    costmap_->on_configure(rclcpp_lifecycle::State());
    rclcpp::NodeOptions options;
    std::vector<rclcpp::Parameter> overrides{{"controller_frequency", 10.0}};
    for (const std::string n : {"rpp", "park"}) {   // nav2_params_bay_parking.yaml
      overrides.push_back({n + ".desired_linear_vel", 0.30});
      overrides.push_back({n + ".lookahead_dist", 0.20});
      overrides.push_back({n + ".min_approach_linear_velocity", 0.30});
      overrides.push_back({n + ".use_regulated_linear_velocity_scaling", false});
      overrides.push_back({n + ".use_cost_regulated_linear_velocity_scaling", false});
      overrides.push_back({n + ".use_rotate_to_heading", false});
      overrides.push_back({n + ".allow_reversing", true});
      overrides.push_back({n + ".use_collision_detection", true});
      overrides.push_back({n + ".max_allowed_time_to_collision_up_to_carrot", 1.0});
      overrides.push_back({n + ".max_robot_pose_search_dist", 2.0});
    }
    options.parameter_overrides(overrides);
    // The controller server's remappings with bay_parking (nav2_bringup.launch.py).
    options.arguments({"--ros-args", "-r", "cmd_vel:=cmd_vel_nav", "-r",
        std::string(ackermann_nav2_bringup::ParkPathController::kDriveCommandTopic) + ":=cmd_vel"});
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>("park_path_controller_test", options);
    tf_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    tf_->setUsingDedicatedThread(true);
    geometry_msgs::msg::TransformStamped t;   // the rover at the map's origin
    t.header.frame_id = "map";
    t.child_frame_id = "base_link";
    t.transform.rotation.w = 1.0;
    tf_->setTransform(t, "test", true);
    rpp_ = loader_.createSharedInstance(
      "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController");
    ASSERT_EQ(loader_.getClassPackage("ackermann_nav2_bringup::ParkPathController"),
      "ackermann_nav2_bringup");
    park_ = loader_.createSharedInstance("ackermann_nav2_bringup::ParkPathController");
    rpp_->configure(node_, "rpp", tf_, costmap_);
    park_->configure(node_, "park", tf_, costmap_);
    rpp_->activate();
    park_->activate();
  }

  void TearDown() override
  {
    for (auto * c : {&rpp_, &park_}) {
      if (*c) {
        (*c)->deactivate();
        (*c)->cleanup();
        c->reset();
      }
    }
    costmap_->on_cleanup(rclcpp_lifecycle::State());
  }

  /// The parking arc from the rover's pose: to the right driving forward (dir 1), or the same
  /// circle driven backwards (dir -1).
  void setArc(int dir)
  {
    nav_msgs::msg::Path p;
    p.header.frame_id = "map";
    for (int i = 0; i <= 30; ++i) {
      const double a = -dir * i * 0.02 / kRadius;   // heading
      geometry_msgs::msg::PoseStamped s;
      s.header = p.header;
      s.pose.position.x = -kRadius * std::sin(a);
      s.pose.position.y = -kRadius * (1.0 - std::cos(a));
      s.pose.orientation.z = std::sin(a / 2);
      s.pose.orientation.w = std::cos(a / 2);
      p.poses.push_back(s);
    }
    rpp_->setPlan(p);
    park_->setPlan(p);
  }

  /// The rover at a pose in the map frame: TF and the pose the controller server hands over.
  geometry_msgs::msg::PoseStamped putRover(double x, double y, double yaw)
  {
    geometry_msgs::msg::TransformStamped t;
    t.header.frame_id = "map";
    t.child_frame_id = "base_link";
    t.transform.translation.x = x;
    t.transform.translation.y = y;
    t.transform.rotation.z = std::sin(yaw / 2);
    t.transform.rotation.w = std::cos(yaw / 2);
    tf_->setTransform(t, "test", true);
    geometry_msgs::msg::PoseStamped here;
    here.header.frame_id = "map";
    here.pose.position.x = x;
    here.pose.position.y = y;
    here.pose.orientation = t.transform.rotation;
    return here;
  }

  /// pose_age_s: how old the pose is that the controller server hands over; none: without a time.
  geometry_msgs::msg::Twist ask(
    nav2_core::Controller & c, double speed, std::optional<double> pose_age_s = std::nullopt)
  {
    geometry_msgs::msg::PoseStamped here;
    here.header.frame_id = "map";
    if (pose_age_s) {
      here.header.stamp = node_->now() - rclcpp::Duration::from_seconds(*pose_age_s);
    }
    here.pose.orientation.w = 1.0;
    geometry_msgs::msg::Twist v;
    v.linear.x = speed;
    return c.computeVelocityCommands(here, v, &checker_).twist;
  }

  // First, so destroyed last: the node still holds publishers made by the plugins' libraries.
  pluginlib::ClassLoader<nav2_core::Controller> loader_{"nav2_core", "nav2_core::Controller"};
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_;
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  nav2_core::Controller::Ptr rpp_, park_;
  NeverReached checker_;
};

TEST_F(AgainstRegulatedPurePursuit, ForwardTheYawRateBelongsToTheMeasuredSpeed)
{
  setArc(1);
  const auto own = ask(*rpp_, 0.15);
  EXPECT_NEAR(own.linear.x, 0.30, 1e-9);
  EXPECT_NEAR(own.angular.z, -0.30 / kRadius, 0.02);   // 0.30 * k whatever the speed is
  const auto slow = ask(*park_, 0.15);
  EXPECT_DOUBLE_EQ(slow.linear.x, own.linear.x);
  EXPECT_NEAR(slow.angular.z, 0.5 * own.angular.z, 1e-9);   // half the speed: the same circle
  const auto full = ask(*park_, 0.30);
  EXPECT_NEAR(full.angular.z, own.angular.z, 1e-9);
}

TEST_F(AgainstRegulatedPurePursuit, SlowedByTheMonitorTheYawRateMakesUpForItsRatio)
{
  // The command behind the collision monitor, on /cmd_vel, at half this controller's speed.
  setArc(1);
  const auto own = ask(*rpp_, 0.12);
  auto drive = std::make_shared<rclcpp::Node>("drive_command");
  auto pub = drive->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 1);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_->get_node_base_interface());
  geometry_msgs::msg::TwistStamped m;
  m.twist.linear.x = 0.15;
  geometry_msgs::msg::Twist slowed = ask(*park_, 0.12);
  EXPECT_NEAR(slowed.angular.z, 0.4 * own.angular.z, 1e-9);   // none heard yet: 0.12 / 0.30
  const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (std::fabs(slowed.angular.z) < 0.6 * std::fabs(own.angular.z) &&
    std::chrono::steady_clock::now() < end)
  {
    pub->publish(m);
    executor.spin_some(std::chrono::milliseconds(20));
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    slowed = ask(*park_, 0.12);
  }
  EXPECT_DOUBLE_EQ(slowed.linear.x, own.linear.x);
  EXPECT_NEAR(slowed.angular.z, 0.8 * own.angular.z, 1e-9);   // 0.12 / 0.15; half of it arrives
  // The command stops coming: as before it came.
  std::this_thread::sleep_for(std::chrono::duration<double>(
      ackermann_nav2_bringup::ParkPathController::kDriveCommandTimeoutS + 0.1));
  EXPECT_NEAR(ask(*park_, 0.12).angular.z, 0.4 * own.angular.z, 1e-9);
}

TEST_F(AgainstRegulatedPurePursuit, ASpeedThatStaysZeroIsNotBelieved)
{
  // The start: the rover stands, the yaw rate is 0. Longer than a start takes: the odometry does
  // not say what the rover does, and the command is the arc the collision check looks along.
  const auto limit = std::chrono::duration<double>(
    ackermann_nav2_bringup::ParkPathController::kStandstillLimitS);
  setArc(1);
  const auto own = ask(*rpp_, 0.0);
  ASSERT_LT(own.angular.z, -0.5);
  const auto start = std::chrono::steady_clock::now();
  EXPECT_EQ(ask(*park_, 0.0).angular.z, 0.0);
  std::this_thread::sleep_for(0.5 * limit);   // a busy machine can sleep past the limit
  EXPECT_TRUE(ask(*park_, 0.0).angular.z == 0.0 || std::chrono::steady_clock::now() - start > limit);
  std::this_thread::sleep_for(0.6 * limit);
  const auto late = ask(*park_, 0.0);
  EXPECT_DOUBLE_EQ(late.linear.x, own.linear.x);
  EXPECT_DOUBLE_EQ(late.angular.z, own.angular.z);
  // A speed again: the rule again, and the next standstill is a new one.
  EXPECT_NEAR(ask(*park_, 0.15).angular.z, 0.5 * own.angular.z, 1e-9);
  EXPECT_EQ(ask(*park_, 0.0).angular.z, 0.0);
  // The time between two drives does not count (the controller server resets after each).
  park_->reset();
  std::this_thread::sleep_for(1.1 * limit);
  EXPECT_EQ(ask(*park_, 0.0).angular.z, 0.0);
}

TEST_F(AgainstRegulatedPurePursuit, AnOldPoseEndsTheDrive)
{
  // The pose's time is the newest odometry's. Regulated Pure Pursuit drives on with any.
  node_->set_parameter({"park.transform_tolerance", 1.0});   // nav2_params_bay_parking.yaml
  for (const int dir : {1, -1}) {
    setArc(dir);
    EXPECT_NO_THROW(ask(*rpp_, 0.0, 1.5));
    EXPECT_NO_THROW(ask(*park_, 0.0, 0.5)) << dir;
    EXPECT_THROW(ask(*park_, 0.0, 1.5), nav2_core::ControllerTFError) << dir;
    EXPECT_THROW(ask(*park_, dir * 0.15, 1.5), nav2_core::ControllerTFError) << dir;
  }
}

TEST_F(AgainstRegulatedPurePursuit, InReverseTheCommandIsTheSame)
{
  setArc(-1);
  const auto own = ask(*rpp_, -0.15);
  EXPECT_NEAR(own.linear.x, -0.30, 1e-9);
  EXPECT_GT(std::fabs(own.angular.z), 0.5);
  const auto park = ask(*park_, -0.15);
  EXPECT_DOUBLE_EQ(park.linear.x, own.linear.x);
  EXPECT_DOUBLE_EQ(park.angular.z, own.angular.z);
}

TEST_F(AgainstRegulatedPurePursuit, StopsBeforeTheSameObstacles)
{
  // The collision check is Regulated Pure Pursuit's: at each of a row of single obstacle cells
  // ahead both stop or both drive, at the speeds of the arc too.
  setArc(1);
  auto stops = [&](nav2_core::Controller & c, double speed) {
      try {
        ask(c, speed);
      } catch (const nav2_core::NoValidControl &) {
        return true;
      }
      return false;
    };
  nav2_costmap_2d::Costmap2D & map = *costmap_->getCostmap();
  int stopped = 0, drove = 0;
  for (double x = 0.25; x < 0.70; x += 0.05) {
    for (double y = -0.40; y < 0.40; y += 0.05) {
      unsigned int i = 0, j = 0;
      ASSERT_TRUE(map.worldToMap(x, y, i, j));
      map.setCost(i, j, nav2_costmap_2d::LETHAL_OBSTACLE);
      const bool expected = stops(*rpp_, 0.15);
      EXPECT_EQ(stops(*park_, 0.15), expected) << x << ", " << y;
      EXPECT_EQ(stops(*park_, 0.0), expected) << x << ", " << y;
      map.setCost(i, j, nav2_costmap_2d::FREE_SPACE);
      ++(expected ? stopped : drove);
    }
  }
  EXPECT_GT(stopped, 10);
  EXPECT_GT(drove, 10);
}

TEST_F(AgainstRegulatedPurePursuit, TheCheckBeforeTheDriveIsTheControllersOwn)
{
  // ParkPathCheck::stops says before the drive what Regulated Pure Pursuit's collision check does
  // during it. It is a copy (Nav2 1.3.11): an update of Nav2 that changes the look-ahead point, the
  // projection or the footprint check has to fail here. Random paths in one direction (a straight,
  // then an arc of the parking radius or wider), rovers beside them and turned against them by up to
  // the way out's allowance, one to three lethal cells near the rover, and cells of cost 253, which
  // stop neither. No 255: the two differ there on purpose (test_park_path_check.cpp).
  using ackermann_nav2_bringup::ParkCheckParams;
  using ackermann_nav2_bringup::ParkPathCheck;
  using ackermann_nav2_bringup::PathPose2;
  using ackermann_nav2_bringup::Pose2;
  std::mt19937 random(20261229);
  auto between = [&random](double lo, double hi) {
      return std::uniform_real_distribution<double>(lo, hi)(random);
    };
  nav2_costmap_2d::Costmap2D & map = *costmap_->getCostmap();
  const std::size_t nx = map.getSizeInCellsX(), ny = map.getSizeInCellsY();
  int stopped[2] = {0, 0}, drove[2] = {0, 0};   // forward, reverse
  for (int k = 0; k < 1500; ++k) {
    const int reverse = k % 2;
    const double step = reverse ? -0.02 : 0.02;   // the planner's spacing
    const double lead = between(0.0, 0.4), curvature = between(-1.0 / kRadius, 1.0 / kRadius);
    std::vector<PathPose2> path;
    nav_msgs::msg::Path plan;
    plan.header.frame_id = "map";
    double x = between(-1.0, 1.0), y = between(-1.0, 1.0), yaw = between(-M_PI, M_PI);
    for (int i = 0; i <= 40; ++i) {
      PathPose2 p;
      p.x = x;
      p.y = y;
      p.yaw = yaw;
      p.direction = reverse ? -1 : 1;
      path.push_back(p);
      geometry_msgs::msg::PoseStamped s;
      s.header = plan.header;
      s.pose.position.x = x;
      s.pose.position.y = y;
      s.pose.orientation.z = std::sin(yaw / 2);
      s.pose.orientation.w = std::cos(yaw / 2);
      plan.poses.push_back(s);
      const double turn = i * 0.02 < lead ? 0.0 : step * curvature;
      x += step * std::cos(yaw + turn / 2);
      y += step * std::sin(yaw + turn / 2);
      yaw += turn;
    }
    const PathPose2 & at = path[std::uniform_int_distribution<std::size_t>(0, path.size() - 1)(random)];
    const double beside = between(-0.030, 0.030);
    const Pose2 rover{at.x - beside * std::sin(at.yaw), at.y + beside * std::cos(at.yaw),
      at.yaw + between(-6.0, 6.0) * M_PI / 180.0};

    map.resetMap(0, 0, static_cast<unsigned int>(nx), static_cast<unsigned int>(ny));
    auto put = [&](unsigned char cost) {
        unsigned int i = 0, j = 0;
        ASSERT_TRUE(map.worldToMap(rover.x + between(-0.6, 0.6), rover.y + between(-0.6, 0.6), i, j));
        map.setCost(i, j, cost);
      };
    for (int n = 0; n < 40; ++n) {
      put(nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);
    }
    for (int n = 0; n <= k % 3; ++n) {
      put(nav2_costmap_2d::LETHAL_OBSTACLE);
    }

    const geometry_msgs::msg::PoseStamped here = putRover(rover.x, rover.y, rover.yaw);
    rpp_->setPlan(plan);
    bool theirs = false;
    try {
      rpp_->computeVelocityCommands(here, geometry_msgs::msg::Twist(), &checker_);
    } catch (const nav2_core::NoValidControl &) {
      theirs = true;
    }
    const std::vector<unsigned char> cells(map.getCharMap(), map.getCharMap() + nx * ny);
    const ParkPathCheck check(cells, nx, ny, map.getResolution(), map.getOriginX(), map.getOriginY(),
      Pose2{}, ParkCheckParams{});
    ASSERT_TRUE(check.ok());
    EXPECT_EQ(check.stops(rover, path, 0, path.size() - 1), theirs) << "case " << k << ": rover at " <<
      rover.x << ", " << rover.y << ", " << rover.yaw << (reverse ? ", reverse" : ", forward");
    ++(theirs ? stopped : drove)[reverse];
  }
  for (int reverse : {0, 1}) {   // about 2 in 9 stop
    EXPECT_GT(stopped[reverse], 100) << reverse;
    EXPECT_GT(drove[reverse], 100) << reverse;
  }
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
