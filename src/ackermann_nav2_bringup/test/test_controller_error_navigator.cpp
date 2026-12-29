// The navigator with controller_error_from_rosout, end to end without a simulator: the
// NavigateToPose action of NavigateToPoseWithErrorMsg, a tree with Nav2's own FollowPath node, and
// a stand-in for the controller server that logs a recorded text and aborts FollowPath with its
// code, as Nav2 1.3.11's does (ERROR line, then the abort). The text reaches the navigator only
// over /rosout. ROS domain of the test's own (71, this machine only).
#include <gtest/gtest.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav2_msgs/action/follow_path.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav2_util/odometry_utils.hpp"
#include "nav2_util/simple_action_server.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/buffer.h"

#include "ackermann_nav2_bringup/navigate_to_pose_with_error_msg.hpp"

using namespace std::chrono_literals;
using FollowPath = nav2_msgs::action::FollowPath;
using NavigateToPose = nav2_msgs::action::NavigateToPose;

namespace
{

const char kFollowOnly[] =
  "<FollowPath path=\"{path}\" controller_id=\"FollowLane\" "
  "error_code_id=\"{follow_path_error_code}\"/>";
/// The goal goes on for 1.3 s after FollowPath's abort and then fails without a code of its own.
const char kFailsLater[] =
  "<Sequence><ForceSuccess><FollowPath path=\"{path}\" controller_id=\"FollowLane\" "
  "error_code_id=\"{follow_path_error_code}\"/></ForceSuccess><Sleep msec=\"1300\"/>"
  "<AlwaysFailure/></Sequence>";
/// The goal goes on for 10 s after FollowPath's abort: time to cancel it.
const char kGoesOn[] =
  "<Sequence><ForceSuccess><FollowPath path=\"{path}\" controller_id=\"FollowLane\" "
  "error_code_id=\"{follow_path_error_code}\"/></ForceSuccess><Sleep msec=\"10000\"/></Sequence>";
/// After FollowPath's abort the lane trees' own node ends the goal with 93: nobody publishes the
/// status.
const char kNoCoursePosition[] =
  "<Sequence><ForceSuccess><FollowPath path=\"{path}\" controller_id=\"FollowLane\" "
  "error_code_id=\"{follow_path_error_code}\"/></ForceSuccess>"
  "<CoursePositionConfirmed status_topic=\"/nobody\" "
  "error_code_id=\"{course_position_error_code}\" error_msg=\"{course_position_error_msg}\"/>"
  "</Sequence>";

/// How much longer than its configured wait the navigator may hold a goal's result back. Measured
/// (laptop, 16 cores, this test at nice 19): at most 0.1 ms, beside 32 busy loops 0.5 ms; the rest
/// is room for a moment without the processor.
constexpr auto kRoom = 200ms;

const char kBlocked[] =
  "FollowLane: the lane has been blocked for 123 s: the rover has waited 120 s "
  "(borrow_wait_limit_s 120 s) before the obstacle, 0.85 m between its footprint and it, with no "
  "pass through the oncoming lane possible and its own lane not free; the goal ends here, the "
  "rover stands at 8.88 m along the path";

class Navigator : public ackermann_nav2_bringup::NavigateToPoseWithErrorMsg
{
public:
  bool listens() const {return static_cast<bool>(log_sub_);}
  std::chrono::nanoseconds wait() const {return controller_error_wait_;}

  /// How long goalCompleted() held the last goal's result back: the navigator's own wait, without
  /// the actions and the tree around it.
  std::chrono::nanoseconds heldBack() const {return std::chrono::nanoseconds(held_back_ns_);}

  /// FollowPath's code as the running tree has it; 0: none yet.
  int followPathCode() const
  {
    int code = 0;
    return bt_action_server_->getBlackboard()->get<int>("follow_path_error_code", code) ? code : 0;
  }

protected:
  void goalCompleted(
    typename ActionT::Result::SharedPtr result,
    const nav2_behavior_tree::BtStatus final_bt_status) override
  {
    const auto start = std::chrono::steady_clock::now();
    NavigateToPoseWithErrorMsg::goalCompleted(result, final_bt_status);
    held_back_ns_ = std::chrono::nanoseconds(std::chrono::steady_clock::now() - start).count();
  }

private:
  std::atomic<int64_t> held_back_ns_{-1};
};

class Stack
{
public:
  Stack(
    bool switched_on, const std::string & tree, double wait_s = 0.2, bool sim_time = false,
    const std::string & ns = "")
  {
    tree_file_ = "/tmp/test_controller_error_" + std::to_string(getpid()) + ".xml";
    std::ofstream(tree_file_) << "<root BTCPP_format=\"4\" main_tree_to_execute=\"MainTree\">"
      "<BehaviorTree ID=\"MainTree\">" << tree << "</BehaviorTree></root>";

    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
      "bt_navigator", ns, rclcpp::NodeOptions().parameter_overrides({
        {"use_sim_time", sim_time},
        {"global_frame", "map"}, {"robot_base_frame", "base_link"},
        {"default_nav_to_pose_bt_xml", tree_file_}, {"bt_loop_duration", 10},
        {"default_server_timeout", 1000}, {"wait_for_service_timeout", 5000},
        {"error_code_names", std::vector<std::string>{
            "compute_path_error_code", "follow_path_error_code", "course_position_error_code"}},
        {"controller_error_from_rosout", switched_on}, {"controller_error_wait_s", wait_s}}));
    tf_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    tf_->setUsingDedicatedThread(true);   // the one transform is set by hand, nothing to wait for
    geometry_msgs::msg::TransformStamped t;
    t.header.frame_id = "map";
    t.child_frame_id = "base_link";
    t.transform.rotation.w = 1.0;
    tf_->setTransform(t, "test", true);

    // The controller server, before the navigator's tree looks for its action.
    server_ = std::make_shared<rclcpp::Node>("controller_server", ns);
    other_ = std::make_shared<rclcpp::Node>("planner_server", ns);
    follow_path_ = std::make_shared<nav2_util::SimpleActionServer<FollowPath>>(
      // Absolute: the tree's client node gets a namespace from the process only, not from node_.
      server_, "/follow_path", [this]() {
        auto result = std::make_shared<FollowPath::Result>();
        result->error_code = behaviour_();
        if (result->error_code == 0) {
          follow_path_->succeeded_current(result);
        } else {
          follow_path_->terminate_current(result);
        }
      });
    follow_path_->activate();
    client_node_ = std::make_shared<rclcpp::Node>("goal_sender", ns);
    client_ = rclcpp_action::create_client<NavigateToPose>(client_node_, "navigate_to_pose");
    for (const auto & n : {server_, other_, client_node_}) {
      others_.add_node(n);
    }
    others_thread_ = std::thread([this]() {others_.spin();});

    odom_ = std::make_shared<nav2_util::OdomSmoother>(node_, 0.3, "odom");
    main_.add_node(node_->get_node_base_interface());
    navigatorUp();
  }

  ~Stack()
  {
    navigatorDown();
    follow_path_->deactivate();
    others_.cancel();
    others_thread_.join();
    std::remove(tree_file_.c_str());
  }

  void navigatorUp()
  {
    ok_ = navigator_.on_configure(
      node_, {"nav2_follow_path_action_bt_node", "ackermann_lane_goal_bt_nodes"},
      {"base_link", "map", 0.1, tf_}, &muxer_, odom_) && navigator_.on_activate();
    // As nav2_bt_navigator's main(): one thread spins the node.
    main_thread_ = std::thread([this]() {main_.spin();});
  }

  void navigatorDown()
  {
    navigator_.on_deactivate();
    main_.cancel();
    main_thread_.join();
    navigator_.on_cleanup();
  }

  /// Everything found each other: the action servers, and the loggers' /rosout and the navigator.
  bool ready()
  {
    if (!ok_ || !client_->wait_for_action_server(10s)) {
      return false;
    }
    const auto end = std::chrono::steady_clock::now() + 10s;
    while (navigator_.listens() && std::chrono::steady_clock::now() < end) {
      // Its own logger's publisher among them: server_, other_, client_node_, node_, the
      // navigator's client node.
      if (node_->count_publishers("/rosout") >= 5) {
        std::this_thread::sleep_for(300ms);   // the publishers' side of the match
        return true;
      }
      std::this_thread::sleep_for(20ms);
    }
    return !navigator_.listens();
  }

  using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  GoalHandle::SharedPtr send()
  {
    NavigateToPose::Goal goal;
    goal.pose.header.frame_id = "map";
    goal.pose.pose.position.x = 1.0;
    goal.pose.pose.orientation.w = 1.0;
    auto handle = client_->async_send_goal(goal);
    if (handle.wait_for(10s) != std::future_status::ready || !handle.get()) {
      ADD_FAILURE() << "goal not accepted";
      return nullptr;
    }
    return handle.get();
  }

  NavigateToPose::Result resultOf(const GoalHandle::SharedPtr & handle)
  {
    if (!handle) {
      return NavigateToPose::Result();
    }
    auto result = client_->async_get_result(handle);
    if (result.wait_for(20s) != std::future_status::ready) {
      ADD_FAILURE() << "no result";
      return NavigateToPose::Result();
    }
    const auto wrapped = result.get();
    status_ = wrapped.code;
    return *wrapped.result;
  }

  /// Cancels the goal once the tree has FollowPath's code, and returns the goal's result.
  NavigateToPose::Result cancelAfterCode(const GoalHandle::SharedPtr & handle, int code)
  {
    const auto end = std::chrono::steady_clock::now() + 8s;
    while (navigator_.followPathCode() != code && std::chrono::steady_clock::now() < end) {
      std::this_thread::sleep_for(5ms);
    }
    EXPECT_EQ(navigator_.followPathCode(), code);
    if (handle) {
      client_->async_cancel_goal(handle);
    }
    return resultOf(handle);
  }

  /// What the controller server does with the next FollowPath; it returns the error code.
  void controllerDoes(std::function<uint16_t()> behaviour)
  {
    // Nav2's action servers lose a goal that arrives while the thread of the goal before is just
    // ending (SimpleActionServer: taken as a preemption nobody handles any more).
    std::this_thread::sleep_for(300ms);
    behaviour_ = std::move(behaviour);
  }

  NavigateToPose::Result drive(std::function<uint16_t()> behaviour)
  {
    controllerDoes(std::move(behaviour));
    return resultOf(send());
  }

  rclcpp::Logger controllerLog() {return server_->get_logger();}
  rclcpp::Logger otherLog() {return other_->get_logger();}
  rclcpp_action::ResultCode status() const {return status_;}
  Navigator & navigator() {return navigator_;}
  rclcpp::Node::SharedPtr observer() {return client_node_;}

private:
  std::string tree_file_;
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  rclcpp::Node::SharedPtr server_, other_, client_node_;
  std::shared_ptr<nav2_util::SimpleActionServer<FollowPath>> follow_path_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr client_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_util::OdomSmoother> odom_;
  nav2_core::NavigatorMuxer muxer_;
  Navigator navigator_;
  std::function<uint16_t()> behaviour_;
  rclcpp_action::ResultCode status_{rclcpp_action::ResultCode::UNKNOWN};
  rclcpp::executors::SingleThreadedExecutor main_, others_;
  std::thread main_thread_, others_thread_;
  bool ok_{false};
};

}  // namespace

TEST(ControllerErrorNavigator, TheReasonReachesTheResult)
{
  Stack stack(true, kFollowOnly);
  ASSERT_TRUE(stack.ready());
  EXPECT_TRUE(stack.navigator().listens());

  auto result = stack.drive([&]() {
        RCLCPP_ERROR(stack.controllerLog(), "%s", kBlocked);
        return FollowPath::Result::CONTROLLER_TIMED_OUT;
      });
  EXPECT_EQ(stack.status(), rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(result.error_code, 107);
  EXPECT_EQ(result.error_msg, kBlocked);

  // 104 with the WARN of the same cycle.
  result = stack.drive([&]() {
        RCLCPP_WARN(
          stack.controllerLog(), "RegulatedPurePursuitController detected collision ahead!");
        RCLCPP_ERROR(stack.controllerLog(), "Controller patience exceeded");
        return FollowPath::Result::PATIENCE_EXCEEDED;
      });
  EXPECT_EQ(result.error_code, 104);
  EXPECT_EQ(
    result.error_msg, "Controller patience exceeded; last warning: "
    "RegulatedPurePursuitController detected collision ahead!");

  // The next goal fails without a line of its own: the earlier goals' lines are not used, nor
  // another node's; the navigator waits as long as configured and not much longer.
  result = stack.drive([&]() {
        RCLCPP_ERROR(stack.otherLog(), "%s", kBlocked);
        return FollowPath::Result::CONTROLLER_TIMED_OUT;
      });
  EXPECT_EQ(result.error_code, 107);
  EXPECT_EQ(result.error_msg, "");
  EXPECT_GE(stack.navigator().heldBack(), 200ms);
  EXPECT_LT(stack.navigator().heldBack(), 200ms + kRoom);

  // A goal that succeeds has neither.
  result = stack.drive([&]() {
        RCLCPP_ERROR(stack.controllerLog(), "%s", kBlocked);
        return FollowPath::Result::NONE;
      });
  EXPECT_EQ(stack.status(), rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(result.error_code, 0);
  EXPECT_EQ(result.error_msg, "");
}

TEST(ControllerErrorNavigator, TheWaitIsCapped)
{
  Stack stack(true, kFollowOnly, 5.0);
  ASSERT_TRUE(stack.ready());
  const auto result = stack.drive([]() {return FollowPath::Result::CONTROLLER_TIMED_OUT;});
  EXPECT_EQ(result.error_code, 107);
  EXPECT_EQ(result.error_msg, "");
  EXPECT_GE(stack.navigator().heldBack(), 1s);   // kMaxWaitS
  EXPECT_LT(stack.navigator().heldBack(), 1s + kRoom);
}

TEST(ControllerErrorNavigator, ACancelledGoalNeitherWaitsNorTakesAText)
{
  Stack stack(true, kGoesOn, 1.0);
  ASSERT_TRUE(stack.ready());
  // Without a line there would be the whole wait, with one there would be its text.
  for (const bool with_line : {false, true}) {
    stack.controllerDoes([&, with_line]() {
        if (with_line) {
          RCLCPP_ERROR(stack.controllerLog(), "Failed to make progress");
        }
        return FollowPath::Result::FAILED_TO_MAKE_PROGRESS;
      });
    const auto result = stack.cancelAfterCode(stack.send(), 105);
    EXPECT_EQ(stack.status(), rclcpp_action::ResultCode::CANCELED);
    EXPECT_EQ(result.error_code, 105);   // Nav2 reports the tree's code for a cancelled goal too
    EXPECT_EQ(result.error_msg, "");
    EXPECT_LT(stack.navigator().heldBack(), kRoom);
  }
}

TEST(ControllerErrorNavigator, TheTreesOwnCodeKeepsItsTextWithoutAWait)
{
  Stack stack(true, kNoCoursePosition, 1.0);
  ASSERT_TRUE(stack.ready());
  const auto result = stack.drive([&]() {
        RCLCPP_ERROR(stack.controllerLog(), "Failed to make progress");
        return FollowPath::Result::FAILED_TO_MAKE_PROGRESS;
      });
  EXPECT_EQ(stack.status(), rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(result.error_code, 93);
  EXPECT_EQ(result.error_msg.rfind("no course position status on /nobody", 0), 0u)
    << result.error_msg;
  EXPECT_LT(stack.navigator().heldBack(), kRoom);
}

TEST(ControllerErrorNavigator, InANamespaceTheControllerServerBesideItIsHeard)
{
  Stack stack(true, kFollowOnly, 0.2, false, "arcanine");
  ASSERT_TRUE(stack.ready());
  ASSERT_STREQ(stack.controllerLog().get_name(), "arcanine.controller_server");
  const auto result = stack.drive([&]() {
        RCLCPP_ERROR(stack.controllerLog(), "%s", kBlocked);
        return FollowPath::Result::CONTROLLER_TIMED_OUT;
      });
  EXPECT_EQ(result.error_code, 107);
  EXPECT_EQ(result.error_msg, kBlocked);
}

TEST(ControllerErrorNavigator, AfterCleanupAndConfigureItStartsClean)
{
  Stack stack(true, kFollowOnly);
  ASSERT_TRUE(stack.ready());
  const auto with_line = [&]() {
      RCLCPP_ERROR(stack.controllerLog(), "Failed to make progress");
      return FollowPath::Result::FAILED_TO_MAKE_PROGRESS;
    };
  EXPECT_EQ(stack.drive(with_line).error_msg, "Failed to make progress");

  stack.navigatorDown();
  EXPECT_FALSE(stack.navigator().listens());
  RCLCPP_ERROR(stack.controllerLog(), "Failed to make progress");   // nobody listens
  stack.navigatorUp();
  ASSERT_TRUE(stack.ready());
  EXPECT_TRUE(stack.navigator().listens());

  // No line of its own: neither the line of the goal before nor the one in between.
  auto result = stack.drive([]() {return FollowPath::Result::FAILED_TO_MAKE_PROGRESS;});
  EXPECT_EQ(result.error_code, 105);
  EXPECT_EQ(result.error_msg, "");
  result = stack.drive(with_line);
  EXPECT_EQ(result.error_code, 105);
  EXPECT_EQ(result.error_msg, "Failed to make progress");
}

TEST(ControllerErrorNavigator, TheLineMayArriveAfterTheAbort)
{
  Stack stack(true, kFollowOnly, 1.0);
  ASSERT_TRUE(stack.ready());
  // A line stamped before the code but received later: here a message made by hand on /rosout,
  // sent 300 ms after the abort.
  auto late = stack.observer()->create_publisher<rcl_interfaces::msg::Log>(
    "/rosout", rclcpp::QoS(10).reliable());
  while (late->get_subscription_count() == 0) {
    std::this_thread::sleep_for(20ms);
  }
  std::thread sender;
  const auto result = stack.drive([&]() {
        rcl_interfaces::msg::Log log;
        log.stamp = rclcpp::Clock(RCL_SYSTEM_TIME).now();
        log.level = rcl_interfaces::msg::Log::ERROR;
        log.name = "controller_server";
        log.msg = "Failed to make progress";
        sender = std::thread([log, late]() {
          std::this_thread::sleep_for(300ms);
          late->publish(log);
        });
        return FollowPath::Result::FAILED_TO_MAKE_PROGRESS;
      });
  sender.join();
  EXPECT_EQ(result.error_code, 105);
  EXPECT_EQ(result.error_msg, "Failed to make progress");
}

TEST(ControllerErrorNavigator, TheCodeOfAnEarlierTryKeepsItsOwnText)
{
  // The goal ends 1.3 s after FollowPath's 105 for another reason; the controller server has
  // logged something else by then. Nav2 reports the 105, and the text is the 105's. On simulated
  // time (no /clock here), as in a simulator session: the loggers stamp with the system time.
  Stack stack(true, kFailsLater, 0.2, true);
  ASSERT_TRUE(stack.ready());
  std::thread later;
  const auto result = stack.drive([&]() {
        RCLCPP_ERROR(stack.controllerLog(), "Failed to make progress");
        later = std::thread([log = stack.controllerLog()]() {
          std::this_thread::sleep_for(600ms);
          RCLCPP_ERROR(log, "Path is empty.");
        });
        return FollowPath::Result::FAILED_TO_MAKE_PROGRESS;
      });
  later.join();
  EXPECT_EQ(result.error_code, 105);
  EXPECT_EQ(result.error_msg, "Failed to make progress");
}

TEST(ControllerErrorNavigator, ManyWarningsDoNotPushOutTheReasonOfAnEarlierTry)
{
  // As above, with more warnings after the 104 than lines are kept: the text and the warning of
  // its own control cycle are still there.
  Stack stack(true, kFailsLater);
  ASSERT_TRUE(stack.ready());
  std::thread later;
  const auto result = stack.drive([&]() {
        RCLCPP_WARN(stack.controllerLog(), "the cause");
        RCLCPP_ERROR(stack.controllerLog(), "Controller patience exceeded");
        later = std::thread([log = stack.controllerLog()]() {
          for (std::size_t i = 0; i < 2 * ackermann_nav2_bringup::kMaxLogLines; ++i) {
            std::this_thread::sleep_for(5ms);
            RCLCPP_WARN(log, "a later cycle");
          }
        });
        return FollowPath::Result::PATIENCE_EXCEEDED;
      });
  later.join();
  EXPECT_EQ(result.error_code, 104);
  EXPECT_EQ(result.error_msg, "Controller patience exceeded; last warning: the cause");
}

TEST(ControllerErrorNavigator, AGoalThatReplacesAnotherStartsAnew)
{
  Stack stack(true, kFollowOnly);
  ASSERT_TRUE(stack.ready());
  std::atomic<bool> logged{false}, replaced{false};
  stack.controllerDoes([&]() {
      RCLCPP_ERROR(stack.controllerLog(), "Failed to make progress");
      logged = true;
      while (!replaced) {
        std::this_thread::sleep_for(5ms);
      }
      std::this_thread::sleep_for(50ms);
      return FollowPath::Result::FAILED_TO_MAKE_PROGRESS;   // without a line of its own
    });
  const auto first = stack.send();
  while (!logged) {
    std::this_thread::sleep_for(5ms);
  }
  std::this_thread::sleep_for(100ms);
  const auto second = stack.send();
  stack.resultOf(first);   // ended by the second goal
  replaced = true;
  const auto result = stack.resultOf(second);
  EXPECT_EQ(result.error_code, 105);
  EXPECT_EQ(result.error_msg, "");   // the line is the first goal's
}

TEST(ControllerErrorNavigator, SwitchedOffNothingListensAndTheResultIsNav2s)
{
  Stack stack(false, kFollowOnly);
  ASSERT_TRUE(stack.ready());
  EXPECT_FALSE(stack.navigator().listens());
  EXPECT_EQ(stack.observer()->count_subscribers("/rosout"), 0u);
  const auto result = stack.drive([&]() {
        RCLCPP_ERROR(stack.controllerLog(), "%s", kBlocked);
        return FollowPath::Result::CONTROLLER_TIMED_OUT;
      });
  EXPECT_EQ(stack.status(), rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(result.error_code, 107);
  EXPECT_EQ(result.error_msg, "");
}

TEST(ControllerErrorNavigator, TheSwitchIsOffByDefault)
{
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("bt_navigator");
  // What the base class needs from its caller (nav2_bt_navigator) before configure().
  auto tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  auto odom = std::make_shared<nav2_util::OdomSmoother>(node, 0.3, "odom");
  nav2_core::NavigatorMuxer muxer;
  Navigator navigator;
  ASSERT_TRUE(navigator.on_configure(node, {}, {"base_link", "map", 0.1, tf}, &muxer, odom));
  EXPECT_FALSE(node->get_parameter("controller_error_from_rosout").as_bool());
  EXPECT_DOUBLE_EQ(node->get_parameter("controller_error_wait_s").as_double(), 0.2);
  EXPECT_FALSE(navigator.listens());
}

TEST(ControllerErrorNavigator, AWholeNumberOfSecondsIsAWaitToo)
{
  // "controller_error_wait_s: 1" is an integer; bt_navigator declares the parameters of its yaml
  // file by itself (automatic), a node without that option leaves it to the navigator.
  for (const bool automatic : {true, false}) {
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
      "bt_navigator", rclcpp::NodeOptions()
      .automatically_declare_parameters_from_overrides(automatic)
      .parameter_overrides({
        {"controller_error_from_rosout", true}, {"controller_error_wait_s", 1}}));
    auto tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    auto odom = std::make_shared<nav2_util::OdomSmoother>(node, 0.3, "odom");
    nav2_core::NavigatorMuxer muxer;
    Navigator navigator;
    ASSERT_NO_THROW(
      ASSERT_TRUE(navigator.on_configure(node, {}, {"base_link", "map", 0.1, tf}, &muxer, odom)));
    EXPECT_EQ(navigator.wait(), 1s);
  }
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int ret = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return ret;
}
