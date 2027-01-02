// What the controller server does with ParkPath when the odometry stops while the rover stands at
// the start of an arc into a bay. Nav2's own controller server with the stack's parameter files;
// the test sends the odometry topic and the transform odom -> base_link (one callback sends both in
// the stack: odom_tf_relay), stops one or both, and reads the commands and the goal's result.
// ROS_DOMAIN_ID 76, this machine only (CMakeLists.txt).

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_controller/controller_server.hpp"
#include "nav2_msgs/action/follow_path.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "tf2_ros/transform_broadcaster.h"

#include "ackermann_nav2_bringup/park_path_controller.hpp"

using FollowPath = nav2_msgs::action::FollowPath;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

namespace
{

constexpr double kRadius = 0.45;       // the parking path's arcs
constexpr double kPoseLimitS = 1.0;    // ParkPath.transform_tolerance, nav2_params_bay_parking.yaml

struct Command
{
  double t;   // since the goal was sent
  double v, w;
};

class OdometryStops : public ::testing::Test
{
protected:
  void SetUp() override
  {
    server_ = std::make_shared<nav2_controller::ControllerServer>();
    node_ = std::make_shared<rclcpp::Node>("odometry_stops_test");
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(node_);
    odom_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    cmd_sub_ = node_->create_subscription<geometry_msgs::msg::TwistStamped>(
      "cmd_vel", 10, [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lock(mutex_);
        commands_.push_back({since(), m->twist.linear.x, m->twist.angular.z});
      });
    timer_ = node_->create_wall_timer(33ms, [this]() {sendOdometry();});   // about 30 Hz
    client_ = rclcpp_action::create_client<FollowPath>(node_, "follow_path");
    executor_.add_node(server_->get_node_base_interface());
    executor_.add_node(node_);
    spinner_ = std::thread([this]() {executor_.spin();});
    ASSERT_EQ(server_->configure().label(), "inactive");
    ASSERT_EQ(server_->activate().label(), "active");
    ASSERT_TRUE(client_->wait_for_action_server(10s));
  }

  void TearDown() override
  {
    server_->deactivate();
    server_->cleanup();
    executor_.cancel();
    spinner_.join();
  }

  double since() const
  {
    return std::chrono::duration<double>(Clock::now() - sent_).count();
  }

  /// The rover stands at the origin of odom.
  void sendOdometry()
  {
    const auto now = node_->now();
    if (send_tf_) {
      geometry_msgs::msg::TransformStamped t;
      t.header.stamp = now;
      t.header.frame_id = "odom";
      t.child_frame_id = "ackermann/base_link";
      t.transform.rotation.w = 1.0;
      tf_->sendTransform(t);
    }
    if (send_topic_) {
      nav_msgs::msg::Odometry o;
      o.header.stamp = now;
      o.header.frame_id = "odom";
      o.child_frame_id = "ackermann/base_link";
      o.pose.pose.orientation.w = 1.0;
      odom_pub_->publish(o);
    }
  }

  /// Sends the arc to the right from where the rover stands.
  void sendArc()
  {
    FollowPath::Goal goal;
    goal.controller_id = "ParkPath";
    goal.goal_checker_id = "park_goal_checker";
    goal.progress_checker_id = "progress_checker";
    goal.path.header.frame_id = "odom";
    for (int i = 0; i <= 30; ++i) {
      const double a = -i * 0.02 / kRadius;   // heading
      geometry_msgs::msg::PoseStamped s;
      s.header = goal.path.header;
      s.pose.position.x = -kRadius * std::sin(a);
      s.pose.position.y = -kRadius * (1.0 - std::cos(a));
      s.pose.orientation.z = std::sin(a / 2);
      s.pose.orientation.w = std::cos(a / 2);
      goal.path.poses.push_back(s);
    }
    rclcpp_action::Client<FollowPath>::SendGoalOptions options;
    options.result_callback =
      [this](const rclcpp_action::ClientGoalHandle<FollowPath>::WrappedResult & r) {
        std::lock_guard<std::mutex> lock(mutex_);
        code_ = r.result->error_code;
        ended_at_ = since();
        ended_ = true;
      };
    {
      std::lock_guard<std::mutex> lock(mutex_);
      commands_.clear();
      sent_ = Clock::now();
    }
    client_->async_send_goal(goal, options);
  }

  std::vector<Command> commands()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return commands_;
  }

  template<typename Done>
  void waitFor(Done done, std::chrono::duration<double> longest)
  {
    const auto end = Clock::now() + longest;
    while (!done() && Clock::now() < end) {
      std::this_thread::sleep_for(10ms);
    }
  }

  std::shared_ptr<nav2_controller::ControllerServer> server_;
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp_action::Client<FollowPath>::SharedPtr client_;
  rclcpp::executors::MultiThreadedExecutor executor_{rclcpp::ExecutorOptions(), 3};
  std::thread spinner_;
  std::atomic<bool> send_topic_{true}, send_tf_{true}, ended_{false};
  std::atomic<int> code_{-1};
  std::atomic<double> ended_at_{0.0};
  std::mutex mutex_;   // commands_, sent_
  std::vector<Command> commands_;
  Clock::time_point sent_{Clock::now()};
};

TEST_F(OdometryStops, TopicAndTransformTheDriveEnds)
{
  std::this_thread::sleep_for(500ms);
  sendArc();
  waitFor([this]() {return !commands().empty();}, 5s);
  ASSERT_FALSE(commands().empty());
  send_topic_ = send_tf_ = false;
  const double stopped = since();
  waitFor([this]() {return ended_.load();}, 20s);   // longer than the progress checker's 10 s
  ASSERT_TRUE(ended_);
  double forward_until = stopped;
  for (const auto & c : commands()) {
    forward_until = c.v > 0.0 ? c.t : forward_until;
  }
  RecordProperty("ended_s", std::to_string(ended_at_ - stopped));
  std::printf("the odometry stopped: forward commands for %.2f s more, the goal ended after %.2f s with "
    "code %d\n", forward_until - stopped, ended_at_ - stopped, code_.load());
  EXPECT_EQ(code_, FollowPath::Result::TF_ERROR);
  // One control period (0.1 s) after the limit, and 0.5 s for a busy machine.
  EXPECT_LT(forward_until - stopped, kPoseLimitS + 0.1 + 0.5);
  waitFor([this]() {return commands().back().v == 0.0;}, 2s);
  EXPECT_EQ(commands().back().v, 0.0);   // the last command: stop
}

TEST_F(OdometryStops, TheTopicAloneTheCommandIsTheArcTheCheckLooksAlong)
{
  // The controller server hears no odometry, the pose goes on.
  send_topic_ = false;
  std::this_thread::sleep_for(500ms);
  sendArc();
  const double limit = ackermann_nav2_bringup::ParkPathController::kStandstillLimitS;
  waitFor([&]() {return !commands().empty() && commands().back().t > limit + 1.5;}, 10s);
  const auto all = commands();
  ASSERT_GT(all.size(), 5u);
  const double first = all.front().t;
  int straight = 0, arc = 0;
  for (const auto & c : all) {
    EXPECT_NEAR(c.v, 0.30, 1e-9);
    if (c.t - first > limit + 0.5) {   // 0.5 s for a busy machine
      EXPECT_NEAR(c.w, -0.30 / kRadius, 0.02) << c.t - first;
    }
    ++(c.w == 0.0 ? straight : arc);
  }
  std::printf("no odometry heard: %d commands straight ahead, then %d along the arc\n", straight, arc);
  EXPECT_GT(arc, 0);
  EXPECT_FALSE(ended_);
}

}  // namespace

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  // The stack's parameters; of the controllers and goal checkers only the parking ones.
  const std::vector<std::string> args{"test", "--ros-args",
    "--params-file", CONFIG_DIR "/nav2_params.yaml",
    "--params-file", CONFIG_DIR "/nav2_params_bay_parking.yaml",
    "-p", "controller_server:controller_plugins:=['ParkPath']",
    "-p", "controller_server:goal_checker_plugins:=['park_goal_checker']",
    "-p", "controller_server:enable_stamped_cmd_vel:=true",
    "-r", std::string(ackermann_nav2_bringup::ParkPathController::kDriveCommandTopic) +
    ":=drive_command"};
  std::vector<const char *> c_args;
  for (const auto & a : args) {
    c_args.push_back(a.c_str());
  }
  rclcpp::init(static_cast<int>(c_args.size()), c_args.data());
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
