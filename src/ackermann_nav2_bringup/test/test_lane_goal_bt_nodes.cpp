// The lane goal behaviour tree nodes, loaded from their plugin library:
//  - CoursePositionConfirmed alone in a tree with fake course_localizer statuses on a topic of
//    the test's own: confirmed -> SUCCESS; unconfirmed, unknown, stale, a status that waited in
//    the queue, never received -> FAILURE with code and reason on the blackboard; a marker-only
//    status (no position) follows its state;
//  - EndPathAtGoal alone: goal in another frame through the TF buffer, the path published on its
//    topic; no transform -> the route's path unchanged;
//  - HoldGoalInFrame alone: the goal converted at its own stamp while the transform moves, the
//    same pose for the same goal after the buffer has lost that time, a new goal converted again,
//    no transform -> the goal passed on and converted at a later tick; always the frame given and
//    a zero stamp once converted;
//  - the package's two lane trees (behavior_trees/navigate_to_pose_on_lanes_*.xml) with Nav2's
//    control nodes and conditions and stand-ins for its action nodes (ComputeRoute, FollowPath,
//    the recoveries): a goal without a confirmed position fails at the first tick with nothing
//    else started; a drive (FollowPath running) and a running recovery are halted when the
//    position stops being confirmed; FollowPath gets the path ending at the goal; the route gets
//    the goal in the course frame with a zero stamp, and on a retry the identical pose although
//    the course placement moved; no recovery clears a costmap; the result's code and message as
//    bt_navigator and the navigator take them from the blackboard;
//  - the bay parking tree (navigate_to_pose_on_lanes_parking_reversible.xml) with the hall's
//    lane map: a lane goal runs exactly as in the lane trees (the tests above); a goal in bay A2
//    routes to its hand-over pose, then FollowPath gets the path into the bay with ParkPath and
//    park_goal_checker, and the goal succeeds only when the rover's pose (TF) is in the bay
//    (error 95 with the numbers otherwise); for bay P1 two parts, reverse and forward; for A2
//    from its hand-over pose too (a reverse arc, then forward nose in). The whole path into the
//    bay is checked with IsPathValid (a stand-in) in the map frame before the rover leaves the
//    lane: blocked -> error 94 naming the bay. Leaving a bay (design D8): parked in A2 with a
//    lane goal or a goal in P1, the way out (ParkPath, checked the same way) runs first, then the
//    lanes; a goal in the bay the rover stands in is judged at once (no motion; 95 outside the
//    limits); a blocked way out -> 94. Where the rover parked askew the way out needs the
//    oncoming lane: OncomingLaneFree asks the global costmap (a server of the test's own) first:
//    free -> driven; an obstacle there, cells never seen, no answer -> 94 with the reason. A path
//    into or out of A2 without room beside a rover in the next bay on the controller's (local)
//    costmap, or no answer from it, or one that does not reach over the path -> 94 before anything
//    drives; what only the global costmap holds beside the path does not count there; a parallel bay
//    asks neither. Each costmap is read twice: an obstacle that one of the two answers lacks still
//    counts. With Nav2 in a namespace the same tree asks the costmaps of that namespace.
#include <gtest/gtest.h>
#include <unistd.h>

#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <fstream>
#include <functional>
#include <iterator>
#include <map>
#include <memory>
#include <regex>
#include <string>
#include <thread>
#include <vector>

#include "behaviortree_cpp/bt_factory.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
// Nav2's string -> std::chrono::milliseconds for IsPathValid's server_timeout (as bt_navigator).
#include "nav2_behavior_tree/bt_utils.hpp"
#include "nav2_msgs/srv/get_costmap.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"

#include "ackermann_nav2_bringup/course_position_status.hpp"
#include "ackermann_nav2_bringup/navigate_to_pose_with_error_msg.hpp"
#include "ackermann_nav2_bringup/plugins/bay_parking_nodes.hpp"

using BT::NodeStatus;
using namespace std::chrono_literals;

namespace
{

const char * kConfirmed =
  "state=initialised;markers_used=0;ids=;seen=;unknown=;rejected=;rms_m=0.000;max_error_m=0.000;"
  "baseline_m=0.00;x=-3.5;y=0.9;yaw_deg=-20.0;lane=on;position=confirmed;source=place;"
  "sigma_along_m=0.101;sigma_across_m=0.002;sigma_yaw_deg=0.09;support_share=1.00/20;"
  "lane_same_view=12;detail=lines confirm the place";
const char * kUnconfirmed =
  "state=not_initialised;markers_used=0;ids=;seen=;unknown=;rejected=;rms_m=0.000;"
  "max_error_m=0.000;baseline_m=0.00;x=-3.5;y=0.9;yaw_deg=-20.0;lane=on;position=unconfirmed;"
  "source=initial_pose;sigma_along_m=0.100;sigma_across_m=0.100;sigma_yaw_deg=10.00;"
  "support_share=;lane_same_view=0;detail=prior from an initial pose";
const char * kUnknown =
  "state=not_initialised;markers_used=0;ids=;seen=;unknown=;rejected=;rms_m=0.000;"
  "max_error_m=0.000;baseline_m=0.00;lane=on;position=unknown;source=none;sigma_along_m=;"
  "sigma_across_m=;sigma_yaw_deg=;support_share=;lane_same_view=0;detail=no lane pose for 20 s";
const char * kMarkersInitialised =
  "state=initialised;markers_used=2;ids=1,2;seen=1,2;unknown=;rejected=;rms_m=0.004;"
  "max_error_m=0.005;baseline_m=0.90;x=0.5;y=-0.2;yaw_deg=10.00;detail=fit valid";
const char * kMarkersNotInitialised =
  "state=not_initialised;markers_used=0;ids=;seen=1;unknown=;rejected=;rms_m=0.000;"
  "max_error_m=0.000;baseline_m=0.00;detail=fewer than 2 markers";

const std::vector<std::string> kErrorCodeNames{
  "compute_path_error_code", "follow_path_error_code", "course_position_error_code",
  "bay_parking_error_code"};

/// The crossing lane of the hall (x 1.2 in the course frame, north), as the route server sends
/// it: 5 cm poses up to the node at y = +0.1222 (route graph node 64).
nav_msgs::msg::Path crossRoute(const std::string & frame)
{
  nav_msgs::msg::Path p;
  p.header.frame_id = frame;
  for (double y = -1.1; y < 0.1222 - 1e-9; y += 0.05) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header.frame_id = frame;
    ps.pose.position.x = 1.2;
    ps.pose.position.y = y;
    ps.pose.orientation.z = std::sin(M_PI / 4);
    ps.pose.orientation.w = std::cos(M_PI / 4);
    p.poses.push_back(ps);
  }
  auto last = p.poses.back();
  last.pose.position.y = 0.1222;
  p.poses.push_back(last);
  return p;
}

/// course -> map: map's origin at course (1.0, -0.5), turned 30 degrees.
constexpr double kMapX = 1.0;
constexpr double kMapY = -0.5;
constexpr double kMapYaw = 30.0 * M_PI / 180.0;

geometry_msgs::msg::PoseStamped goalInMap(double cx, double cy)
{
  // course point -> map: R(-yaw) * (p - t)
  const double dx = cx - kMapX;
  const double dy = cy - kMapY;
  geometry_msgs::msg::PoseStamped g;
  g.header.frame_id = "map";
  g.pose.position.x = std::cos(kMapYaw) * dx + std::sin(kMapYaw) * dy;
  g.pose.position.y = -std::sin(kMapYaw) * dx + std::cos(kMapYaw) * dy;
  g.pose.orientation.w = 1.0;
  return g;
}

struct Calls
{
  int starts{0};
  int running_ticks{0};
  int halts{0};
};

/// A stand-in for one of Nav2's action nodes: counts its starts, ticks and halts; on_start
/// decides what it returns (and may set outputs), RUNNING while started.
class StandIn : public BT::StatefulActionNode
{
public:
  StandIn(
    const std::string & name, const BT::NodeConfig & config, Calls * calls,
    std::function<NodeStatus(StandIn &)> on_start, std::function<NodeStatus(StandIn &)> on_running)
  : BT::StatefulActionNode(name, config), calls_(calls), on_start_(std::move(on_start)),
    on_running_(std::move(on_running)) {}

  NodeStatus onStart() override
  {
    ++calls_->starts;
    return on_start_ ? on_start_(*this) : NodeStatus::RUNNING;
  }
  NodeStatus onRunning() override
  {
    ++calls_->running_ticks;
    return on_running_ ? on_running_(*this) : NodeStatus::RUNNING;
  }
  void onHalted() override {++calls_->halts;}

private:
  Calls * calls_;
  std::function<NodeStatus(StandIn &)> on_start_;
  std::function<NodeStatus(StandIn &)> on_running_;
};

/// A stand-in for Nav2's IsPathValid condition (planner_server's is_path_valid): records the
/// path it was asked about and answers what the test says.
class PathValidStandIn : public BT::ConditionNode
{
public:
  PathValidStandIn(
    const std::string & name, const BT::NodeConfig & config,
    std::vector<nav_msgs::msg::Path> * asked, const bool * valid)
  : BT::ConditionNode(name, config), asked_(asked), valid_(valid) {}

  NodeStatus tick() override
  {
    asked_->push_back(getInput<nav_msgs::msg::Path>("path").value());
    return *valid_ ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
  }

private:
  std::vector<nav_msgs::msg::Path> * asked_;
  const bool * valid_;
};

/// rclcpp once for all test suites of this file.
class RclcppEnvironment : public ::testing::Environment
{
public:
  void SetUp() override {rclcpp::init(0, nullptr);}
  void TearDown() override {rclcpp::shutdown();}
};
[[maybe_unused]] ::testing::Environment * const kRclcpp =
  ::testing::AddGlobalTestEnvironment(new RclcppEnvironment);

class LaneGoalBt : public ::testing::Test
{
protected:
  void SetUp() override
  {
    id_ = std::to_string(getpid()) + "_" +
      ::testing::UnitTest::GetInstance()->current_test_info()->name();
    for (auto & c : id_) {
      if (!std::isalnum(static_cast<unsigned char>(c))) {
        c = '_';
      }
    }
    node_ = std::make_shared<rclcpp::Node>("lane_goal_bt_test_" + id_, nodeNamespace());
    tf_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    tf_->setUsingDedicatedThread(true);
    geometry_msgs::msg::TransformStamped t;
    t.header.frame_id = "course";
    t.child_frame_id = "map";
    t.transform.translation.x = kMapX;
    t.transform.translation.y = kMapY;
    t.transform.rotation.z = std::sin(kMapYaw / 2);
    t.transform.rotation.w = std::cos(kMapYaw / 2);
    tf_->setTransform(t, "test", true);
    bb_ = BT::Blackboard::create();
    bb_->set<rclcpp::Node::SharedPtr>("node", node_);
    bb_->set<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer", tf_);
    factory_.registerFromPlugin(LANE_GOAL_BT_NODES_LIB);
    status_topic_ = "/test_course_status_" + id_;
    status_pub_ = node_->create_publisher<std_msgs::msg::String>(
      status_topic_, rclcpp::QoS(1).reliable().transient_local());
  }

  void TearDown() override
  {
    tree_.reset();
    status_pub_.reset();
    node_.reset();
  }

  /// The namespace of the tree's node: bt_navigator's.
  virtual std::string nodeNamespace() const {return "";}

  void publish(const char * text)
  {
    std_msgs::msg::String m;
    m.data = text;
    status_pub_->publish(m);
  }

  /// Ticks until the tree returns want (or timeout); returns the last status.
  NodeStatus tickUntil(NodeStatus want, double timeout_s = 3.0)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s);
    NodeStatus s = NodeStatus::IDLE;
    while (std::chrono::steady_clock::now() < end) {
      s = tree_->tickExactlyOnce();
      if (s == want) {
        return s;
      }
      std::this_thread::sleep_for(20ms);
    }
    return s;
  }

  void createConditionTree(double max_age_s)
  {
    const std::string xml =
      "<root BTCPP_format=\"4\"><BehaviorTree ID=\"T\"><CoursePositionConfirmed status_topic=\"" +
      status_topic_ + "\" max_age_s=\"" + std::to_string(max_age_s) +
      "\" error_code_id=\"{course_position_error_code}\" error_msg=\"{course_position_error_msg}\"/>"
      "</BehaviorTree></root>";
    tree_ = std::make_unique<BT::Tree>(factory_.createTreeFromText(xml, bb_));
  }

  uint16_t code() const {return bb_->get<uint16_t>("course_position_error_code");}
  std::string msg() const {return bb_->get<std::string>("course_position_error_msg");}

  /// Nav2's control nodes and conditions of the lane trees, and stand-ins for its action nodes.
  void registerLaneTreeNodes()
  {
    for (const char * lib : {"libnav2_recovery_node_bt_node.so", "libnav2_pipeline_sequence_bt_node.so",
        "libnav2_goal_updated_controller_bt_node.so", "libnav2_goal_updated_condition_bt_node.so",
        "libnav2_round_robin_node_bt_node.so", "libnav2_are_error_codes_active_condition_bt_node.so",
        "libnav2_would_a_controller_recovery_help_condition_bt_node.so"})
    {
      factory_.registerFromPlugin(lib);
    }
    auto add = [this](const std::string & id, const BT::PortsList & ports, Calls * calls,
        std::function<NodeStatus(StandIn &)> on_start, std::function<NodeStatus(StandIn &)> on_running) {
        BT::TreeNodeManifest m;
        m.type = BT::NodeType::ACTION;
        m.registration_ID = id;
        m.ports = ports;
        factory_.registerBuilder(m,
          [calls, on_start, on_running](const std::string & name, const BT::NodeConfig & config) {
            return std::make_unique<StandIn>(name, config, calls, on_start, on_running);
          });
      };
    add("ControllerSelector", {BT::OutputPort<std::string>("selected_controller"),
        BT::InputPort<std::string>("default_controller"), BT::InputPort<std::string>("topic_name")},
      &selector_, [](StandIn & n) {
        n.setOutput("selected_controller", n.getInput<std::string>("default_controller").value());
        return NodeStatus::SUCCESS;
      }, nullptr);
    add("ComputeRoute", {BT::InputPort<bool>("use_poses"),
        BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
        BT::OutputPort<nav_msgs::msg::Path>("path"), BT::OutputPort("route"),
        BT::OutputPort<uint16_t>("error_code_id")},
      &route_, [this](StandIn & n) {
        routed_goals_.push_back(n.getInput<geometry_msgs::msg::PoseStamped>("goal").value());
        n.setOutput("path", crossRoute("course"));
        n.setOutput("error_code_id", static_cast<uint16_t>(0));
        return NodeStatus::SUCCESS;
      }, nullptr);
    add("FollowPath", {BT::InputPort<nav_msgs::msg::Path>("path"),
        BT::InputPort<std::string>("controller_id"), BT::InputPort<std::string>("goal_checker_id"),
        BT::InputPort<std::string>("progress_checker_id"),
        BT::OutputPort<uint16_t>("error_code_id")},
      &follow_, [this](StandIn & n) {
        followed_ = n.getInput<nav_msgs::msg::Path>("path").value();
        follow_log_.push_back({n.getInput<std::string>("controller_id").value_or(""),
            n.getInput<std::string>("goal_checker_id").value_or(""), followed_});
        if (on_follow_start_) {
          on_follow_start_(follow_log_.back());
        }
        return followStep(n);
      }, [this](StandIn & n) {return followStep(n);});
    add("ClearEntireCostmap", {BT::InputPort<std::string>("service_name")}, &clear_,
      [](StandIn &) {return NodeStatus::SUCCESS;}, nullptr);
    add("Wait", {BT::InputPort<double>("wait_duration")}, &wait_,
      [this](StandIn &) {return wait_result_;}, nullptr);
    add("BackUp", {BT::InputPort<double>("backup_dist"), BT::InputPort<double>("backup_speed"),
        BT::OutputPort<uint16_t>("error_code_id")}, &backup_, nullptr, nullptr);
    BT::TreeNodeManifest valid;
    valid.type = BT::NodeType::CONDITION;
    valid.registration_ID = "IsPathValid";
    valid.ports = {BT::InputPort<nav_msgs::msg::Path>("path"),
      BT::InputPort<std::chrono::milliseconds>("server_timeout")};
    factory_.registerBuilder(valid, [this](const std::string & name, const BT::NodeConfig & config) {
        return std::make_unique<PathValidStandIn>(name, config, &validated_, &path_valid_);
      });
  }

  NodeStatus followStep(StandIn & n)
  {
    if (follow_fail_left_ > 0) {
      --follow_fail_left_;
      n.setOutput("error_code_id", follow_fail_code_);   // 105: failed to make progress
      return NodeStatus::FAILURE;
    }
    if (follow_succeeds_) {
      n.setOutput("error_code_id", static_cast<uint16_t>(0));
      return NodeStatus::SUCCESS;
    }
    return NodeStatus::RUNNING;
  }

  /// The package's lane tree with the guard listening on the test's status topic.
  void createLaneTree(const std::string & file)
  {
    std::ifstream in(std::string(TREE_DIR) + "/" + file);
    ASSERT_TRUE(in.good()) << file;
    std::string xml((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    const std::string from = "status_topic=\"/course_localizer/status\"";
    const auto at = xml.find(from);
    ASSERT_NE(at, std::string::npos);
    xml.replace(at, from.size(), "status_topic=\"" + status_topic_ + "\"");
    // The bay parking tree's lane map (the launch file sets it): the hall's.
    const std::string no_map = "lane_map=\"\"";
    for (auto m = xml.find(no_map); m != std::string::npos; m = xml.find(no_map)) {
      xml.replace(m, no_map.size(), "lane_map=\"" HALL_LANE_MAP "\"");
    }
    // The parking tree's costmaps: names of the test's own (ParkingTree serves them).
    if (!keepsCostmapNames()) {
      for (const std::string which : {"global", "local"}) {
        xml = std::regex_replace(xml,
          std::regex("costmap_service=\"/?" + which + "_costmap/get_costmap\""),
          "costmap_service=\"" + costmapService(which) + "\"");
      }
    }
    bb_->set<geometry_msgs::msg::PoseStamped>("goal", goalInMap(1.2, 0.0));
    // As NavigateToPoseWithErrorMsg puts its route_frame parameter on the blackboard.
    bb_->set<std::string>("route_frame", "course");
    tree_ = std::make_unique<BT::Tree>(factory_.createTreeFromText(xml, bb_));
  }

  virtual std::string costmapService(const std::string & which) const
  {
    return "/test_" + which + "_costmap_" + id_;
  }

  /// true: the tree asks for the costmaps by the names in its file.
  virtual bool keepsCostmapNames() const {return false;}

  int recoveries() const {return clear_.starts + wait_.starts + backup_.starts;}

  std::string id_;
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  BT::Blackboard::Ptr bb_;
  BT::BehaviorTreeFactory factory_;
  std::unique_ptr<BT::Tree> tree_;
  std::string status_topic_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;

  Calls selector_, route_, follow_, clear_, wait_, backup_;
  int follow_fail_left_{0};
  uint16_t follow_fail_code_{105};
  NodeStatus wait_result_{NodeStatus::RUNNING};
  nav_msgs::msg::Path followed_;
  struct Followed
  {
    std::string controller, goal_checker;
    nav_msgs::msg::Path path;
  };
  std::vector<Followed> follow_log_;
  std::function<void(const Followed &)> on_follow_start_;
  bool follow_succeeds_{false};
  std::vector<geometry_msgs::msg::PoseStamped> routed_goals_;
  bool path_valid_{true};
  std::vector<nav_msgs::msg::Path> validated_;
};

/// A transform course -> drift (drift's origin at course (x, y), not turned) at time t_s.
geometry_msgs::msg::TransformStamped driftAt(double t_s, double x, double y)
{
  geometry_msgs::msg::TransformStamped t;
  t.header.frame_id = "course";
  t.header.stamp = rclcpp::Time(static_cast<int64_t>(t_s * 1e9), RCL_ROS_TIME);
  t.child_frame_id = "drift";
  t.transform.translation.x = x;
  t.transform.translation.y = y;
  t.transform.rotation.w = 1.0;
  return t;
}

geometry_msgs::msg::PoseStamped goalIn(const std::string & frame, double t_s, double x, double y)
{
  geometry_msgs::msg::PoseStamped g;
  g.header.frame_id = frame;
  g.header.stamp = rclcpp::Time(static_cast<int64_t>(t_s * 1e9), RCL_ROS_TIME);
  g.pose.position.x = x;
  g.pose.position.y = y;
  g.pose.orientation.w = 1.0;
  return g;
}

bool zeroStamp(const geometry_msgs::msg::PoseStamped & p)
{
  return p.header.stamp.sec == 0 && p.header.stamp.nanosec == 0;
}

class HoldGoal : public LaneGoalBt
{
protected:
  void SetUp() override
  {
    LaneGoalBt::SetUp();
    const std::string xml =
      "<root BTCPP_format=\"4\"><BehaviorTree ID=\"T\"><HoldGoalInFrame input_goal=\"{goal}\" "
      "frame=\"course\" output_goal=\"{route_goal}\"/></BehaviorTree></root>";
    tree_ = std::make_unique<BT::Tree>(factory_.createTreeFromText(xml, bb_));
  }

  /// Ticks once with this goal; the node's output.
  geometry_msgs::msg::PoseStamped held(const geometry_msgs::msg::PoseStamped & goal)
  {
    bb_->set<geometry_msgs::msg::PoseStamped>("goal", goal);
    EXPECT_EQ(tree_->tickExactlyOnce(), NodeStatus::SUCCESS);
    return bb_->get<geometry_msgs::msg::PoseStamped>("route_goal");
  }
};

}  // namespace

TEST_F(LaneGoalBt, NeverReceivedIsRefused)
{
  createConditionTree(3.0);
  EXPECT_EQ(tree_->tickExactlyOnce(), NodeStatus::FAILURE);
  EXPECT_EQ(code(), ackermann_nav2_bringup::kCoursePositionNoStatus);
  EXPECT_NE(msg().find("no course position status on " + status_topic_ + " (none received in"),
    std::string::npos) << msg();
}

TEST_F(LaneGoalBt, ConfirmedUnconfirmedUnknown)
{
  createConditionTree(3.0);
  publish(kConfirmed);
  EXPECT_EQ(tickUntil(NodeStatus::SUCCESS), NodeStatus::SUCCESS);
  publish(kUnconfirmed);
  ASSERT_EQ(tickUntil(NodeStatus::FAILURE), NodeStatus::FAILURE);
  EXPECT_EQ(code(), ackermann_nav2_bringup::kCoursePositionUnconfirmed);
  EXPECT_EQ(msg(), "course position unconfirmed: prior from an initial pose");
  publish(kUnknown);
  const auto end = std::chrono::steady_clock::now() + 3s;
  while (code() != ackermann_nav2_bringup::kCoursePositionUnknown && std::chrono::steady_clock::now() < end) {
    tree_->tickExactlyOnce();
    std::this_thread::sleep_for(20ms);
  }
  EXPECT_EQ(code(), ackermann_nav2_bringup::kCoursePositionUnknown);
  EXPECT_EQ(msg(), "course position unknown: no lane pose for 20 s");
  publish(kConfirmed);
  EXPECT_EQ(tickUntil(NodeStatus::SUCCESS), NodeStatus::SUCCESS);
}

TEST_F(LaneGoalBt, StaleStatusIsRefused)
{
  createConditionTree(0.5);
  publish(kConfirmed);
  ASSERT_EQ(tickUntil(NodeStatus::SUCCESS), NodeStatus::SUCCESS);
  std::this_thread::sleep_for(800ms);
  EXPECT_EQ(tree_->tickExactlyOnce(), NodeStatus::FAILURE);
  EXPECT_EQ(code(), ackermann_nav2_bringup::kCoursePositionNoStatus);
  EXPECT_EQ(msg().rfind("no course position status for ", 0), 0u) << msg();
}

TEST_F(LaneGoalBt, AStatusThatWaitedInTheQueueIsNotNew)
{
  // Published 0.8 s before the first tick: its age is from its source time, not from the tick
  // that takes it from the queue.
  createConditionTree(0.5);
  publish(kConfirmed);
  std::this_thread::sleep_for(800ms);
  EXPECT_EQ(tree_->tickExactlyOnce(), NodeStatus::FAILURE);
  EXPECT_EQ(code(), ackermann_nav2_bringup::kCoursePositionNoStatus);
  EXPECT_EQ(msg().rfind("no course position status for ", 0), 0u) << msg();
}

TEST_F(LaneGoalBt, MarkerOnlyStatusFollowsTheState)
{
  createConditionTree(3.0);
  publish(kMarkersInitialised);
  EXPECT_EQ(tickUntil(NodeStatus::SUCCESS), NodeStatus::SUCCESS);
  publish(kMarkersNotInitialised);
  ASSERT_EQ(tickUntil(NodeStatus::FAILURE), NodeStatus::FAILURE);
  EXPECT_EQ(code(), ackermann_nav2_bringup::kCoursePositionUnknown);
  EXPECT_EQ(msg(), "course position unknown: fewer than 2 markers");
}

TEST_F(LaneGoalBt, EndPathAtGoalTransformsTheGoalAndPublishesThePath)
{
  nav_msgs::msg::Path published;
  int n_published = 0;
  const std::string topic = "/test_lane_plan_" + id_;
  auto sub = node_->create_subscription<nav_msgs::msg::Path>(topic, rclcpp::QoS(1).reliable(),
      [&](nav_msgs::msg::Path::ConstSharedPtr m) {published = *m; ++n_published;});
  const std::string xml =
    "<root BTCPP_format=\"4\"><BehaviorTree ID=\"T\"><EndPathAtGoal input_path=\"{route_path}\" "
    "goal=\"{goal}\" output_path=\"{path}\" topic_name=\"" + topic + "\"/></BehaviorTree></root>";
  tree_ = std::make_unique<BT::Tree>(factory_.createTreeFromText(xml, bb_));
  std::this_thread::sleep_for(300ms);   // discovery
  bb_->set<nav_msgs::msg::Path>("route_path", crossRoute("course"));
  bb_->set<geometry_msgs::msg::PoseStamped>("goal", goalInMap(1.2, 0.02));
  ASSERT_EQ(tree_->tickExactlyOnce(), NodeStatus::SUCCESS);
  const auto out = bb_->get<nav_msgs::msg::Path>("path");
  ASSERT_GE(out.poses.size(), 2u);
  EXPECT_EQ(out.header.frame_id, "course");
  EXPECT_NEAR(out.poses.back().pose.position.x, 1.2, 1e-6);
  EXPECT_NEAR(out.poses.back().pose.position.y, 0.02, 1e-6);
  EXPECT_NEAR(2.0 * std::atan2(out.poses.back().pose.orientation.z, out.poses.back().pose.orientation.w),
    M_PI / 2, 1e-6);
  auto exec = rclcpp::executors::SingleThreadedExecutor();
  exec.add_node(node_);
  const auto end = std::chrono::steady_clock::now() + 3s;
  while (n_published == 0 && std::chrono::steady_clock::now() < end) {
    exec.spin_some(20ms);
  }
  exec.remove_node(node_);
  ASSERT_EQ(n_published, 1);
  EXPECT_EQ(published.poses.size(), out.poses.size());
  EXPECT_NEAR(published.poses.back().pose.position.y, 0.02, 1e-6);

  // A goal in a frame TF does not know: the route's path as it is, still SUCCESS.
  auto unknown = goalInMap(1.2, 0.02);
  unknown.header.frame_id = "nowhere";
  bb_->set<geometry_msgs::msg::PoseStamped>("goal", unknown);
  ASSERT_EQ(tree_->tickExactlyOnce(), NodeStatus::SUCCESS);
  const auto same = bb_->get<nav_msgs::msg::Path>("path");
  ASSERT_EQ(same.poses.size(), crossRoute("course").poses.size());
  EXPECT_NEAR(same.poses.back().pose.position.y, 0.1222, 1e-9);
}

TEST_F(LaneGoalBt, ErrorMessageFromTheBlackboard)
{
  BT::Blackboard::Ptr bb = BT::Blackboard::create();
  bb->set<uint16_t>("compute_path_error_code", 0);
  bb->set<uint16_t>("follow_path_error_code", 105);
  bb->set<uint16_t>("course_position_error_code", 91);
  bb->set<std::string>("course_position_error_msg", "course position unconfirmed: x");
  using ackermann_nav2_bringup::errorMsgFromBlackboard;
  EXPECT_EQ(errorMsgFromBlackboard(*bb, kErrorCodeNames, 91), "course position unconfirmed: x");
  EXPECT_EQ(errorMsgFromBlackboard(*bb, kErrorCodeNames, 105), "");   // no message for it
  EXPECT_EQ(errorMsgFromBlackboard(*bb, kErrorCodeNames, 0), "");
  EXPECT_EQ(errorMsgFromBlackboard(*bb, {"follow_path_error_code"}, 91), "");
  ackermann_nav2_bringup::clearErrorMsgs(*bb, kErrorCodeNames);
  EXPECT_EQ(bb->get<std::string>("course_position_error_msg"), "");
  EXPECT_FALSE(bb->getEntry("follow_path_error_msg"));   // not created by clearing
}

TEST_F(HoldGoal, ConvertsAtTheGoalsStampWhileTheTransformMoves)
{
  // The course placement moved by 0.4 m between 10 s and 11 s; the goal was given at 10 s.
  tf_->setTransform(driftAt(10.0, 1.0, 2.0), "test", false);
  tf_->setTransform(driftAt(11.0, 1.4, 2.0), "test", false);
  const auto out = held(goalIn("drift", 10.0, 0.5, 0.0));
  EXPECT_EQ(out.header.frame_id, "course");
  EXPECT_TRUE(zeroStamp(out));
  EXPECT_NEAR(out.pose.position.x, 1.5, 1e-9);   // not 1.9 (the latest transform)
  EXPECT_NEAR(out.pose.position.y, 2.0, 1e-9);
}

TEST_F(HoldGoal, SameGoalSameOutputAfterTheBufferLostItsTime)
{
  tf_->setTransform(driftAt(10.0, 1.0, 2.0), "test", false);
  const auto goal = goalIn("drift", 10.0, 0.5, 0.0);
  const auto first = held(goal);
  // Minutes later: the buffer no longer holds 10 s, and the placement has moved.
  tf_->clear();
  tf_->setTransform(driftAt(200.0, 1.7, 2.3), "test", false);
  for (int i = 0; i < 3; ++i) {
    const auto again = held(goal);
    EXPECT_EQ(again, first);
  }
  EXPECT_NEAR(first.pose.position.x, 1.5, 1e-9);
  EXPECT_NEAR(first.pose.position.y, 2.0, 1e-9);
}

TEST_F(HoldGoal, NewGoalIsConvertedAgain)
{
  tf_->setTransform(driftAt(10.0, 1.0, 2.0), "test", false);
  const auto first = held(goalIn("drift", 10.0, 0.5, 0.0));
  tf_->setTransform(driftAt(20.0, 1.7, 2.3), "test", false);
  // The same point given again later is a new goal.
  const auto second = held(goalIn("drift", 20.0, 0.5, 0.0));
  EXPECT_EQ(second.header.frame_id, "course");
  EXPECT_TRUE(zeroStamp(second));
  EXPECT_NEAR(second.pose.position.x, 2.2, 1e-9);
  EXPECT_NEAR(second.pose.position.y, 2.3, 1e-9);
  EXPECT_NE(second, first);
  // A goal whose time is no longer in the buffer: the latest transform.
  tf_->clear();
  tf_->setTransform(driftAt(300.0, 0.0, 1.0), "test", false);
  const auto third = held(goalIn("drift", 20.0, 0.5, 0.1));
  EXPECT_NEAR(third.pose.position.x, 0.5, 1e-9);
  EXPECT_NEAR(third.pose.position.y, 1.1, 1e-9);
  // A goal already in the frame: as it is, with a zero stamp.
  const auto in_course = held(goalIn("course", 300.0, -1.0, -2.2));
  EXPECT_EQ(in_course.header.frame_id, "course");
  EXPECT_TRUE(zeroStamp(in_course));
  EXPECT_DOUBLE_EQ(in_course.pose.position.x, -1.0);
  EXPECT_DOUBLE_EQ(in_course.pose.position.y, -2.2);
}

TEST_F(HoldGoal, WithoutTransformTheGoalPassesAndIsConvertedLater)
{
  const auto goal = goalIn("drift", 10.0, 0.5, 0.0);
  const auto passed = held(goal);   // no transform course -> drift at all
  EXPECT_EQ(passed, goal);
  tf_->setTransform(driftAt(10.0, 1.0, 2.0), "test", false);
  const auto converted = held(goal);
  EXPECT_EQ(converted.header.frame_id, "course");
  EXPECT_TRUE(zeroStamp(converted));
  EXPECT_NEAR(converted.pose.position.x, 1.5, 1e-9);
  EXPECT_NEAR(converted.pose.position.y, 2.0, 1e-9);
}

class LaneTree : public LaneGoalBt, public ::testing::WithParamInterface<std::string>
{
protected:
  void SetUp() override
  {
    LaneGoalBt::SetUp();
    registerLaneTreeNodes();
    // The rover on the crossing lane, where the route starts (no bay): the parking tree reads
    // base_link at the start of every goal (leaving a bay, design D8); the lane trees do not.
    if (robotAtStart()) {
      setRobot(1.2, -1.1, M_PI / 2);
    }
  }

  /// false: no course -> base_link at all (a fixture that tests the missing pose)
  virtual bool robotAtStart() const {return true;}

  /// base_link in the course frame (the rover's pose as the parking nodes read it).
  void setRobot(double x, double y, double yaw)
  {
    geometry_msgs::msg::TransformStamped t;
    t.header.frame_id = "course";
    t.child_frame_id = "base_link";
    t.transform.translation.x = x;
    t.transform.translation.y = y;
    t.transform.rotation.z = std::sin(yaw / 2);
    t.transform.rotation.w = std::cos(yaw / 2);
    tf_->setTransform(t, "test", true);
  }

  /// bt_navigator's result code: the lowest non-zero code of error_code_names.
  int resultCode() const
  {
    int best = 0;
    for (const auto & n : kErrorCodeNames) {
      int v = 0;
      if (bb_->get<int>(n, v) && v != 0 && (best == 0 || v < best)) {
        best = v;
      }
    }
    return best;
  }
};

TEST_P(LaneTree, GoalWithoutConfirmedPositionIsRefusedAtOnce)
{
  createLaneTree(GetParam());
  publish(kUnconfirmed);
  std::this_thread::sleep_for(300ms);
  EXPECT_EQ(tree_->tickExactlyOnce(), NodeStatus::FAILURE);
  EXPECT_EQ(route_.starts, 0);
  EXPECT_EQ(follow_.starts, 0);
  EXPECT_EQ(recoveries(), 0);
  EXPECT_EQ(resultCode(), ackermann_nav2_bringup::kCoursePositionUnconfirmed);
  EXPECT_EQ(ackermann_nav2_bringup::errorMsgFromBlackboard(*bb_, kErrorCodeNames, resultCode()),
    "course position unconfirmed: prior from an initial pose");
}

TEST_P(LaneTree, DriveIsHaltedWhenThePositionIsNoLongerConfirmed)
{
  createLaneTree(GetParam());
  publish(kConfirmed);
  std::this_thread::sleep_for(300ms);
  ASSERT_EQ(tickUntil(NodeStatus::RUNNING), NodeStatus::RUNNING);
  for (int i = 0; i < 5; ++i) {
    EXPECT_EQ(tree_->tickExactlyOnce(), NodeStatus::RUNNING);
  }
  EXPECT_EQ(route_.starts, 1);   // once per goal
  // The route gets the goal in its own frame, with a zero stamp.
  ASSERT_EQ(routed_goals_.size(), 1u);
  EXPECT_EQ(routed_goals_[0].header.frame_id, "course");
  EXPECT_TRUE(zeroStamp(routed_goals_[0]));
  EXPECT_NEAR(routed_goals_[0].pose.position.x, 1.2, 1e-9);
  EXPECT_NEAR(routed_goals_[0].pose.position.y, 0.0, 1e-9);
  EXPECT_EQ(follow_.starts, 1);
  EXPECT_GE(follow_.running_ticks, 5);
  // FollowPath drives the path ending at the goal (1.2, 0.0), not at the node (y 0.1222).
  ASSERT_GE(followed_.poses.size(), 2u);
  EXPECT_NEAR(followed_.poses.back().pose.position.x, 1.2, 1e-6);
  EXPECT_NEAR(followed_.poses.back().pose.position.y, 0.0, 1e-6);

  publish(kUnconfirmed);
  ASSERT_EQ(tickUntil(NodeStatus::FAILURE), NodeStatus::FAILURE);
  EXPECT_EQ(follow_.halts, 1);
  EXPECT_EQ(recoveries(), 0);
  EXPECT_EQ(resultCode(), ackermann_nav2_bringup::kCoursePositionUnconfirmed);
}

TEST_P(LaneTree, RunningRecoveryIsHaltedToo)
{
  const bool reversible = GetParam().find("reversible") != std::string::npos;
  // FollowPath fails (105) and the recoveries take turns: wait, (back up). The last one of the
  // turn stays running.
  follow_fail_left_ = reversible ? 2 : 1;
  wait_result_ = reversible ? NodeStatus::SUCCESS : NodeStatus::RUNNING;
  createLaneTree(GetParam());
  publish(kConfirmed);
  std::this_thread::sleep_for(300ms);
  Calls & last = reversible ? backup_ : wait_;
  const auto end = std::chrono::steady_clock::now() + 3s;
  while (last.starts == 0 && std::chrono::steady_clock::now() < end) {
    tree_->tickExactlyOnce();
    std::this_thread::sleep_for(10ms);
  }
  ASSERT_EQ(last.starts, 1);
  EXPECT_EQ(tree_->tickExactlyOnce(), NodeStatus::RUNNING);
  // No recovery clears a costmap: the box the rover stands before is inside the depth
  // camera's minimum range and lives in the local costmap from memory alone.
  EXPECT_EQ(clear_.starts, 0);
  EXPECT_EQ(resultCode(), 105);   // what FollowPath left

  publish(kUnknown);
  ASSERT_EQ(tickUntil(NodeStatus::FAILURE), NodeStatus::FAILURE);
  EXPECT_EQ(last.halts, 1);
  // The guard's code wins over FollowPath's 105 (lowest non-zero), with its message.
  EXPECT_EQ(resultCode(), ackermann_nav2_bringup::kCoursePositionUnknown);
  EXPECT_EQ(ackermann_nav2_bringup::errorMsgFromBlackboard(*bb_, kErrorCodeNames, resultCode()),
    "course position unknown: no lane pose for 20 s");
}

TEST_P(LaneTree, RetryRoutesTheSameCoursePose)
{
  // FollowPath fails once (105); the recovery (a wait) succeeds and the retry routes again.
  follow_fail_left_ = 1;
  wait_result_ = NodeStatus::SUCCESS;
  createLaneTree(GetParam());
  publish(kConfirmed);
  std::this_thread::sleep_for(300ms);
  const auto end = std::chrono::steady_clock::now() + 3s;
  while (route_.starts < 2 && std::chrono::steady_clock::now() < end) {
    if (route_.starts == 1 && follow_.starts == 1) {
      // After the first route the course placement moves by 0.3 m (a correction).
      geometry_msgs::msg::TransformStamped t;
      t.header.frame_id = "course";
      t.child_frame_id = "map";
      t.transform.translation.x = kMapX + 0.3;
      t.transform.translation.y = kMapY;
      t.transform.rotation.z = std::sin(kMapYaw / 2);
      t.transform.rotation.w = std::cos(kMapYaw / 2);
      tf_->setTransform(t, "test", true);
    }
    tree_->tickExactlyOnce();
    std::this_thread::sleep_for(10ms);
  }
  ASSERT_EQ(route_.starts, 2);
  ASSERT_EQ(routed_goals_.size(), 2u);
  EXPECT_EQ(routed_goals_[1], routed_goals_[0]);   // the identical pose
  EXPECT_EQ(routed_goals_[1].header.frame_id, "course");
  EXPECT_TRUE(zeroStamp(routed_goals_[1]));
  EXPECT_NEAR(routed_goals_[1].pose.position.x, 1.2, 1e-9);
  EXPECT_EQ(wait_.starts, 1);
  EXPECT_EQ(clear_.starts, 0);
  EXPECT_EQ(tree_->tickExactlyOnce(), NodeStatus::RUNNING);   // driving again
}

TEST_P(LaneTree, WaitLimitEndsTheGoalWithoutRecovery)
{
  // FollowLane's wait limit (design D19 of add-lane-borrow-pass): FollowPath fails with 107
  // (controller timed out, "the lane has been blocked for ... s"). WouldAControllerRecoveryHelp
  // does not take 107, so the lane tree runs no recovery and does not retry: the goal fails at
  // once with 107, the rover standing where FollowLane left it.
  follow_fail_left_ = 1;
  follow_fail_code_ = 107;
  wait_result_ = NodeStatus::SUCCESS;
  createLaneTree(GetParam());
  publish(kConfirmed);
  std::this_thread::sleep_for(300ms);
  ASSERT_EQ(tickUntil(NodeStatus::FAILURE), NodeStatus::FAILURE);
  EXPECT_EQ(follow_.starts, 1);
  EXPECT_EQ(route_.starts, 1);
  EXPECT_EQ(recoveries(), 0);
  EXPECT_EQ(resultCode(), 107);
}

INSTANTIATE_TEST_SUITE_P(
  BothDriveModes, LaneTree,
  ::testing::Values(
    "navigate_to_pose_on_lanes_forward_only.xml", "navigate_to_pose_on_lanes_reversible.xml",
    "navigate_to_pose_on_lanes_parking_reversible.xml"));

class ParkingTree : public LaneTree
{
protected:
  void SetUp() override
  {
    LaneTree::SetUp();
    costmap_.header.frame_id = "map";
    costmap_.metadata.resolution = 0.05;
    costmap_.metadata.size_x = 240;
    costmap_.metadata.size_y = 240;
    costmap_.metadata.origin.position.x = -6.0;
    costmap_.metadata.origin.position.y = -2.0;
    costmap_.data.assign(240 * 240, 0);
    local_ = costmap_;
    local_.header.frame_id = "odom";
    // map -> odom: moved and turned, so that the local costmap's own frame matters.
    geometry_msgs::msg::TransformStamped t;
    t.header.frame_id = "map";
    t.child_frame_id = "odom";
    t.transform.translation.x = kOdomX;
    t.transform.translation.y = kOdomY;
    t.transform.rotation.z = std::sin(kOdomYaw / 2);
    t.transform.rotation.w = std::cos(kOdomYaw / 2);
    tf_->setTransform(t, "test", true);
  }

  static constexpr double kOdomX = 0.31, kOdomY = -0.17, kOdomYaw = 0.12;

  void TearDown() override
  {
    if (server_thread_.joinable()) {
      server_executor_.cancel();
      server_thread_.join();
    }
    server_.reset();
    local_server_.reset();
    server_node_.reset();
    LaneTree::TearDown();
  }

  enum Where {kGlobal = 1, kLocal = 2, kBoth = 3};

  /// The cost at a point of the course frame, on the global and / or the local costmap.
  void setCost(double x, double y, unsigned char cost, Where where = kBoth)
  {
    const auto p = goalInMap(x, y).pose.position;
    const double c = std::cos(kOdomYaw), s = std::sin(kOdomYaw);
    const double dx = p.x - kOdomX, dy = p.y - kOdomY;
    auto set = [cost](nav2_msgs::msg::Costmap & m, double mx, double my) {
        const auto i = static_cast<std::size_t>((mx + 6.0) / 0.05);
        const auto j = static_cast<std::size_t>((my + 2.0) / 0.05);
        m.data.at(j * 240 + i) = cost;
      };
    if (where & kGlobal) {
      set(costmap_, p.x, p.y);
    }
    if (where & kLocal) {
      set(local_, c * dx + s * dy, -s * dx + c * dy);
    }
  }

  void serve()
  {
    if (server_) {
      return;
    }
    server_node_ = std::make_shared<rclcpp::Node>("costmap_server_" + id_);
    auto answer = [this](nav2_msgs::msg::Costmap & map, std::atomic<int> & asked) {
        return [this, &map, &asked](const std::shared_ptr<nav2_msgs::srv::GetCostmap::Request>,
                 std::shared_ptr<nav2_msgs::srv::GetCostmap::Response> response) {
                 apart_ms_ = std::chrono::duration<double, std::milli>(
                   std::chrono::steady_clock::now() - answered_).count();
                 ++asked;
                 if (asked_ + asked_local_ >= late_from_) {
                   std::this_thread::sleep_for(1300ms);   // longer than the tree waits
                 }
                 response->map = map;
                 if (on_answer_) {
                   on_answer_(response->map, asked);
                 }
                 answered_ = std::chrono::steady_clock::now();
               };
      };
    server_ = server_node_->create_service<nav2_msgs::srv::GetCostmap>(
      costmapService("global"), answer(costmap_, asked_));
    local_server_ = server_node_->create_service<nav2_msgs::srv::GetCostmap>(
      costmapService("local"), answer(local_, asked_local_));
    server_executor_.add_node(server_node_);
    server_thread_ = std::thread([this]() {server_executor_.spin();});
  }

  /// The parking tree for a goal at (gx, gy); the costmaps answer (without obstacles unless
  /// setCost was called) when costmap_answers_.
  void createParkingTree(double gx, double gy)
  {
    if (costmap_answers_) {
      serve();
    }
    createLaneTree("navigate_to_pose_on_lanes_parking_reversible.xml");
    geometry_msgs::msg::PoseStamped g;
    g.header.frame_id = "course";
    g.pose.position.x = gx;
    g.pose.position.y = gy;
    g.pose.orientation.w = 1.0;   // a click: the heading is not used
    bb_->set<geometry_msgs::msg::PoseStamped>("goal", g);
    publish(kConfirmed);
    std::this_thread::sleep_for(300ms);
  }

  /// Obstacles on the cells of a box in the course frame.
  void setBox(double x0, double x1, double y0, double y1, Where where = kBoth)
  {
    for (double x = x0; x <= x1 + 1e-9; x += 0.01) {
      for (double y = y0; y <= y1 + 1e-9; y += 0.01) {
        setCost(x, y, 254, where);
      }
    }
  }

  bool costmap_answers_{true};
  int late_from_{1000};   // the server answers its n-th request (and later ones) too late
  /// Changes an answer; n: its number, counted for each costmap from 1.
  std::function<void(nav2_msgs::msg::Costmap &, int n)> on_answer_;
  nav2_msgs::msg::Costmap costmap_;   // the global one
  nav2_msgs::msg::Costmap local_;     // the controller's
  std::atomic<int> asked_{0};
  std::atomic<int> asked_local_{0};
  std::chrono::steady_clock::time_point answered_;   // the newest answer (the server's thread)
  std::atomic<double> apart_ms_{0.0};   // from the answer before it to the newest request
  rclcpp::Node::SharedPtr server_node_;
  rclcpp::Service<nav2_msgs::srv::GetCostmap>::SharedPtr server_, local_server_;
  rclcpp::executors::SingleThreadedExecutor server_executor_;
  std::thread server_thread_;
};

TEST_F(ParkingTree, BayGoalRoutesToTheHandoverThenParksAndIsJudged)
{
  follow_succeeds_ = true;
  wait_result_ = NodeStatus::SUCCESS;
  setRobot(-0.82, 2.20, M_PI);   // where the lane part stops: A2's hand-over pose
  // The park drive ends in the bay: the rover's pose becomes the path's end.
  on_follow_start_ = [this](const Followed & f) {
      if (f.controller == "ParkPath") {
        const auto & e = f.path.poses.back().pose;
        setRobot(e.position.x + 0.02, e.position.y + 0.03, 2.0 * std::atan2(e.orientation.z,
          e.orientation.w) + 0.05);
      }
    };
  createParkingTree(-1.75, 2.50);   // inside A2, 0.10 m from its parked pose
  ASSERT_EQ(tickUntil(NodeStatus::SUCCESS), NodeStatus::SUCCESS)
    << ackermann_nav2_bringup::errorMsgFromBlackboard(*bb_, kErrorCodeNames, resultCode());
  ASSERT_EQ(routed_goals_.size(), 1u);
  EXPECT_NEAR(routed_goals_[0].pose.position.x, -0.82, 1e-9);   // the hand-over pose
  EXPECT_NEAR(routed_goals_[0].pose.position.y, 2.20, 1e-9);
  // Lanes, then two park parts: A2 from its hand-over pose has no forward-only path that keeps
  // the margin (outline half width 0.108 m), so a reverse arc comes first, then forward nose in.
  ASSERT_EQ(follow_log_.size(), 3u);
  EXPECT_EQ(follow_log_[0].controller, "FollowPath");           // the selector's (stand-in)
  for (std::size_t i : {1u, 2u}) {
    EXPECT_EQ(follow_log_[i].controller, "ParkPath");
    EXPECT_EQ(follow_log_[i].goal_checker, "park_goal_checker");
    EXPECT_EQ(follow_log_[i].path.header.frame_id, "course");
  }
  const auto & reverse = follow_log_[1].path;
  const auto & park = follow_log_[2].path;
  ASSERT_GE(reverse.poses.size(), 2u);
  EXPECT_NEAR(reverse.poses.front().pose.position.x, -0.82, 1e-9);   // from the hand-over pose
  EXPECT_GT(reverse.poses.back().pose.position.x, -0.82);           // backward (the lane: -x)
  ASSERT_GE(park.poses.size(), 10u);
  EXPECT_EQ(park.poses.front().pose, reverse.poses.back().pose);    // the cusp in both parts
  EXPECT_NEAR(park.poses.back().pose.position.x, -1.82, 1e-9);  // A2's parked pose
  EXPECT_NEAR(park.poses.back().pose.position.y, 2.5895, 1e-9);
  EXPECT_EQ(resultCode(), 0);
}

TEST_F(ParkingTree, StoppedBesideTheBayFailsWithTheNumbers)
{
  follow_succeeds_ = true;
  wait_result_ = NodeStatus::SUCCESS;
  setRobot(-1.0895, 2.20, M_PI);   // P1's hand-over pose; the rover does not move
  createParkingTree(-0.1895, 2.56);
  ASSERT_EQ(tickUntil(NodeStatus::FAILURE), NodeStatus::FAILURE);
  ASSERT_EQ(follow_log_.size(), 3u);   // lanes, reverse part, forward pull
  EXPECT_EQ(follow_log_[1].controller, "ParkPath");
  EXPECT_EQ(follow_log_[2].controller, "ParkPath");
  // The reverse part ends deeper in the bay than the parked pose; the pull ends at it.
  EXPECT_GT(follow_log_[1].path.poses.back().pose.position.x, -0.1895 + 0.05);
  EXPECT_NEAR(follow_log_[2].path.poses.back().pose.position.x, -0.1895, 1e-9);
  EXPECT_EQ(resultCode(), 95);
  const std::string msg =
    ackermann_nav2_bringup::errorMsgFromBlackboard(*bb_, kErrorCodeNames, resultCode());
  EXPECT_EQ(msg.rfind("not parked in bay P1: along ", 0), 0u) << msg;
  EXPECT_NE(msg.find("across 0.360 m (limit 0.052)"), std::string::npos) << msg;
}

TEST_F(ParkingTree, NewGoalWhileParkingEndsTheGoal)
{
  // The lane part ends at A2's hand-over pose; the park drive has two parts there (A2's reverse
  // arc, then forward nose in). The first part ends; the last one, which ends in the bay, runs
  // until the goal changes.
  follow_succeeds_ = true;
  wait_result_ = NodeStatus::SUCCESS;
  setRobot(-0.82, 2.20, M_PI);
  // Each park part puts the rover at its path's end; the last part (the one into the bay) ends
  // only after the goal changed, with the rover in the bay, so ParkedInBay would pass.
  int park_parts = 0;
  on_follow_start_ = [this, &park_parts](const Followed & f) {
      const bool park = f.controller == "ParkPath";
      park_parts += park ? 1 : 0;
      follow_succeeds_ = !park || park_parts < 2;
      if (park) {
        const auto & e = f.path.poses.back().pose;
        setRobot(e.position.x, e.position.y, 2.0 * std::atan2(e.orientation.z, e.orientation.w));
      }
    };
  createParkingTree(-1.75, 2.50);
  const auto end = std::chrono::steady_clock::now() + 3s;
  while (follow_log_.size() < 3u && std::chrono::steady_clock::now() < end) {
    ASSERT_EQ(tree_->tickExactlyOnce(), NodeStatus::RUNNING);
    std::this_thread::sleep_for(10ms);
  }
  ASSERT_EQ(follow_log_.size(), 3u);   // lanes, reverse arc, forward into the bay
  ASSERT_EQ(follow_log_[2].controller, "ParkPath");
  EXPECT_NEAR(follow_log_[2].path.poses.back().pose.position.x, -1.82, 1e-9);   // in the bay
  EXPECT_EQ(tree_->tickExactlyOnce(), NodeStatus::RUNNING);
  // A new goal (a lane goal) arrives; the park drive would now succeed. The old bay's success
  // must not be reported: the goal ends with FAILURE and the park drive is halted.
  bb_->set<geometry_msgs::msg::PoseStamped>("goal", goalInMap(1.2, 0.0));
  follow_succeeds_ = true;
  EXPECT_EQ(tree_->tickExactlyOnce(), NodeStatus::FAILURE);
  EXPECT_EQ(follow_.halts, 1);
  EXPECT_EQ(follow_log_.size(), 3u);
  EXPECT_NE(resultCode(), 95);   // not ParkedInBay's verdict: the judge never ran
}

namespace
{

/// A course point in the map frame of the test's TF (course -> map above).
std::pair<double, double> courseToMap(double cx, double cy)
{
  const auto g = goalInMap(cx, cy);
  return {g.pose.position.x, g.pose.position.y};
}

/// The pose of a path's element in the course frame's numbers.
std::pair<double, double> xy(const geometry_msgs::msg::PoseStamped & p)
{
  return {p.pose.position.x, p.pose.position.y};
}

}  // namespace

TEST_F(ParkingTree, OccupiedBayIsRefusedBeforeTheRoverLeavesTheLane)
{
  // Design D11 item 3: a box in the goal bay. The lane part ends at A2's hand-over pose; the path
  // into the bay is checked against the global costmap (Nav2's IsPathValid: planner_server's
  // is_path_valid, the rover's footprint on a lethal cell) before the rover moves off the lane.
  // Here the check says the path is blocked: error 94 with the cause, no park part started.
  follow_succeeds_ = true;
  wait_result_ = NodeStatus::SUCCESS;
  path_valid_ = false;
  setRobot(-0.82, 2.20, M_PI);
  createParkingTree(-1.75, 2.50);
  ASSERT_EQ(tickUntil(NodeStatus::FAILURE), NodeStatus::FAILURE);
  ASSERT_EQ(follow_log_.size(), 1u);   // the lane part only
  EXPECT_EQ(follow_log_[0].controller, "FollowPath");
  // The whole path into the bay (both parts), in the global costmap's frame (map), from the
  // rover's pose to A2's parked pose: planner_server does not transform the path.
  ASSERT_EQ(validated_.size(), 1u);
  const auto & p = validated_[0];
  EXPECT_EQ(p.header.frame_id, "map");
  ASSERT_GE(p.poses.size(), 10u);
  const auto start = courseToMap(-0.82, 2.20), end = courseToMap(-1.82, 2.5895);
  EXPECT_NEAR(xy(p.poses.front()).first, start.first, 1e-6);
  EXPECT_NEAR(xy(p.poses.front()).second, start.second, 1e-6);
  EXPECT_NEAR(xy(p.poses.back()).first, end.first, 1e-6);
  EXPECT_NEAR(xy(p.poses.back()).second, end.second, 1e-6);
  EXPECT_EQ(resultCode(), 94);
  const std::string msg =
    ackermann_nav2_bringup::errorMsgFromBlackboard(*bb_, kErrorCodeNames, resultCode());
  EXPECT_EQ(msg.rfind("no manoeuvre into bay A2: ", 0), 0u) << msg;
  EXPECT_NE(msg.find("obstacle on the global costmap"), std::string::npos) << msg;
}

TEST_F(ParkingTree, NoRoomBesideAnOccupiedBayIsRefusedOnTheLane)
{
  // A rover parked in A3: the path into A2 would be stopped by the controller's collision check in
  // the bay's mouth (park_beside_parked, 2026-12-28). Refused with 94 before it is driven, or shown
  // to IsPathValid.
  follow_succeeds_ = true;
  wait_result_ = NodeStatus::SUCCESS;
  setRobot(-0.82, 2.20, M_PI);
  setBox(-2.31, -2.08, 2.50, 2.83, kLocal);   // not on the global costmap: that one is not asked
  createParkingTree(-1.75, 2.50);
  ASSERT_EQ(tickUntil(NodeStatus::FAILURE), NodeStatus::FAILURE);
  ASSERT_EQ(follow_log_.size(), 1u);   // the lane part only
  EXPECT_EQ(follow_log_[0].controller, "FollowPath");
  EXPECT_TRUE(validated_.empty());
  EXPECT_EQ(asked_local_, 2);   // one look at the costmap: two reads
  EXPECT_EQ(asked_, 0);
  EXPECT_EQ(resultCode(), 94);
  const std::string msg =
    ackermann_nav2_bringup::errorMsgFromBlackboard(*bb_, kErrorCodeNames, resultCode());
  EXPECT_EQ(msg.rfind("no manoeuvre into bay A2: no path into bay A2 ", 0), 0u) << msg;
  EXPECT_NE(msg.find("leaves room beside the obstacles on the costmap"), std::string::npos) << msg;
  EXPECT_NE(msg.find(" paths inside the own lane and the bay (the one with the largest lane "
    "clearance, chosen without looking at obstacles, has "), std::string::npos) << msg;
}

TEST_F(ParkingTree, TheGlobalCostmapIsNotTheOneTheControllerChecks)
{
  // The same obstacle on the global costmap only: ParkPath's collision check does not see it there, so
  // the room rule does not either. (What the global costmap holds on the path is IsPathValid's.)
  follow_succeeds_ = true;
  wait_result_ = NodeStatus::SUCCESS;
  setRobot(-0.82, 2.20, M_PI);
  setBox(-2.31, -2.08, 2.50, 2.83, kGlobal);
  createParkingTree(-1.75, 2.50);
  ASSERT_EQ(tickUntil(NodeStatus::FAILURE), NodeStatus::FAILURE);
  EXPECT_EQ(follow_log_.size(), 3u);   // lanes, reverse arc, into the bay; the rover did not move:
  EXPECT_EQ(resultCode(), 95);         // not parked
  EXPECT_EQ(asked_local_, 2);   // one look at the costmap: two reads
  EXPECT_EQ(asked_, 0);
  EXPECT_EQ(validated_.size(), 1u);
}

TEST_F(ParkingTree, CostmapThatEndsBeforeTheBayIsRefusedOnTheLane)
{
  // The local costmap is a window around the rover: beyond its edge nothing is known.
  follow_succeeds_ = true;
  wait_result_ = NodeStatus::SUCCESS;
  setRobot(-0.82, 2.20, M_PI);
  const auto p = goalInMap(-0.82, 2.20).pose.position;   // 1.6 m around the hand-over pose, in map
  local_ = costmap_;
  local_.metadata.size_x = local_.metadata.size_y = 32;
  local_.metadata.origin.position.x = p.x - 0.8;
  local_.metadata.origin.position.y = p.y - 0.8;
  local_.data.assign(32 * 32, 0);
  createParkingTree(-1.75, 2.50);
  ASSERT_EQ(tickUntil(NodeStatus::FAILURE), NodeStatus::FAILURE);
  EXPECT_EQ(follow_log_.size(), 1u);   // the lane part only
  EXPECT_EQ(resultCode(), 94);
  const std::string msg =
    ackermann_nav2_bringup::errorMsgFromBlackboard(*bb_, kErrorCodeNames, resultCode());
  EXPECT_EQ(msg.rfind("no manoeuvre into bay A2: the controller's costmap does not reach over the "
    "whole path", 0), 0u) << msg;
}

TEST_F(ParkingTree, NoCostmapIsRefusedOnTheLane)
{
  follow_succeeds_ = true;
  wait_result_ = NodeStatus::SUCCESS;
  costmap_answers_ = false;
  setRobot(-0.82, 2.20, M_PI);
  createParkingTree(-1.75, 2.50);
  ASSERT_EQ(tickUntil(NodeStatus::FAILURE), NodeStatus::FAILURE);
  EXPECT_EQ(follow_log_.size(), 1u);   // the lane part only
  EXPECT_EQ(resultCode(), 94);
  const std::string msg =
    ackermann_nav2_bringup::errorMsgFromBlackboard(*bb_, kErrorCodeNames, resultCode());
  EXPECT_EQ(msg.rfind("no manoeuvre into bay A2: the controller's costmap (/test_local_costmap_", 0),
    0u) << msg;
  EXPECT_NE(msg.find("gave no answer within 1000 ms"), std::string::npos) << msg;
}

/// The controller's costmap cannot be used, for the way into A2 ("in") and out of it ("out"): error
/// 94 with a reason that says why, before the rover leaves the lane or the bay.
class NoUsableCostmap : public ParkingTree
{
protected:
  /// The goal's error message without "no manoeuvre into bay A2: " or "no path out of bay A2: ".
  /// reads: how often the costmap was asked; once where the first answer already cannot be used.
  void refusal(std::string & why, int reads = 1)
  {
    const bool out = GetParam() == "out";
    follow_succeeds_ = true;
    wait_result_ = NodeStatus::SUCCESS;
    if (out) {
      setRobot(-1.82, 2.5895, M_PI / 2);   // parked in A2
      createParkingTree(1.2, 0.0);
    } else {
      setRobot(-0.82, 2.20, M_PI);         // at A2's hand-over pose
      createParkingTree(-1.75, 2.50);
    }
    ASSERT_EQ(tickUntil(NodeStatus::FAILURE), NodeStatus::FAILURE);
    EXPECT_EQ(route_.starts, out ? 0 : 1);
    EXPECT_EQ(follow_log_.size(), out ? 0u : 1u);   // nothing driven, or the lane part only
    EXPECT_TRUE(validated_.empty());
    EXPECT_EQ(asked_local_, reads);                 // the service was there and was asked
    EXPECT_EQ(asked_, 0);
    EXPECT_EQ(resultCode(), 94);
    const std::string msg =
      ackermann_nav2_bringup::errorMsgFromBlackboard(*bb_, kErrorCodeNames, resultCode());
    const std::string start = out ? "no path out of bay A2: " : "no manoeuvre into bay A2: ";
    ASSERT_EQ(msg.rfind(start, 0), 0u) << msg;
    why = msg.substr(start.size());
  }
};

TEST_P(NoUsableCostmap, EmptyGridIsRefused)
{
  local_.metadata.size_x = local_.metadata.size_y = 0;
  local_.data.clear();
  std::string why;
  refusal(why);
  EXPECT_EQ(why, "the controller's costmap has no usable cells (0 x 0, 0 values)");
}

TEST_P(NoUsableCostmap, GridWhoseSizeDoesNotMatchItsDataIsRefused)
{
  local_.data.resize(240 * 239);   // one row short
  std::string why;
  refusal(why);
  EXPECT_EQ(why, "the controller's costmap has no usable cells (240 x 240, 57360 values)");
}

TEST_P(NoUsableCostmap, WithoutATransformToItsFrameIsRefused)
{
  local_.header.frame_id = "nowhere";
  std::string why;
  refusal(why, 2);
  EXPECT_EQ(why.rfind("the obstacles on the controller's costmap cannot be placed (no transform "
    "course -> nowhere: ", 0), 0u) << why;
}

TEST_P(NoUsableCostmap, AnswerAfterTheTimeoutIsRefused)
{
  late_from_ = 1;   // the answer comes after 1.3 s, the tree waits 1.0 s
  std::string why;
  refusal(why);
  EXPECT_EQ(why.rfind("the controller's costmap (/test_local_costmap_", 0), 0u) << why;
  EXPECT_NE(why.find("gave no answer within 1000 ms"), std::string::npos) << why;
}

TEST_P(NoUsableCostmap, SecondAnswerAfterTheTimeoutIsRefused)
{
  // One answer alone may lack obstacles (HalfWrittenCostmap): it is not enough.
  late_from_ = 2;
  std::string why;
  refusal(why, 2);
  EXPECT_NE(why.find("gave no answer within 1000 ms"), std::string::npos) << why;
}

INSTANTIATE_TEST_SUITE_P(BothWays, NoUsableCostmap, ::testing::Values("in", "out"));

TEST_F(ParkingTree, ParallelBayDoesNotAskTheCostmap)
{
  // Its path does not depend on the check (planBayPath): as before, whatever the costmap says.
  follow_succeeds_ = true;
  wait_result_ = NodeStatus::SUCCESS;
  costmap_answers_ = false;
  setRobot(-1.0895, 2.20, M_PI);
  createParkingTree(-0.1895, 2.56);
  ASSERT_EQ(tickUntil(NodeStatus::FAILURE), NodeStatus::FAILURE);
  EXPECT_EQ(follow_log_.size(), 3u);   // lanes, reverse part, forward pull; the rover did not move:
  EXPECT_EQ(resultCode(), 95);         // not parked
}

TEST_F(ParkingTree, NoRoomForTheWayOutIsRefused)
{
  // Parked in A2 beside a rover in A3: no way out with room for the tracking of backing out.
  follow_succeeds_ = true;
  wait_result_ = NodeStatus::SUCCESS;
  setRobot(-1.82, 2.5895, M_PI / 2);
  setBox(-2.31, -2.06, 2.50, 2.83, kLocal);
  createParkingTree(1.2, 0.0);
  ASSERT_EQ(tickUntil(NodeStatus::FAILURE), NodeStatus::FAILURE);
  EXPECT_EQ(follow_.starts, 0);
  EXPECT_EQ(route_.starts, 0);
  EXPECT_TRUE(validated_.empty());
  EXPECT_EQ(resultCode(), 94);
  const std::string msg =
    ackermann_nav2_bringup::errorMsgFromBlackboard(*bb_, kErrorCodeNames, resultCode());
  EXPECT_EQ(msg.rfind("no path out of bay A2 to the exit pose (-0.820, 2.200, ", 0), 0u) << msg;
  EXPECT_NE(msg.find("0.030 m beside the path and 6.0 deg off it"), std::string::npos) << msg;
}

TEST_F(ParkingTree, ClearBayIsCheckedAndParked)
{
  // The same check passes: the park drive goes ahead with the path that was checked.
  follow_succeeds_ = true;
  wait_result_ = NodeStatus::SUCCESS;
  setRobot(-0.82, 2.20, M_PI);
  on_follow_start_ = [this](const Followed & f) {
      if (f.controller == "ParkPath") {
        const auto & e = f.path.poses.back().pose;
        setRobot(e.position.x, e.position.y, 2.0 * std::atan2(e.orientation.z, e.orientation.w));
      }
    };
  createParkingTree(-1.75, 2.50);
  ASSERT_EQ(tickUntil(NodeStatus::SUCCESS), NodeStatus::SUCCESS)
    << ackermann_nav2_bringup::errorMsgFromBlackboard(*bb_, kErrorCodeNames, resultCode());
  ASSERT_EQ(validated_.size(), 1u);
  ASSERT_EQ(follow_log_.size(), 3u);
  // The parts driven are the checked path, split at its cusp.
  EXPECT_EQ(validated_[0].poses.size(),
    follow_log_[1].path.poses.size() + follow_log_[2].path.poses.size() - 1);
}

TEST_F(ParkingTree, LeavesTheBayBeforeALaneGoal)
{
  // Design D8: parked nose in in A2, a lane goal. First the way out (ParkPath, backing out onto
  // the lane to A2's hand-over pose 1.00 m before the bay, checked like a path into a bay), then
  // the lane part to the goal.
  follow_succeeds_ = true;
  wait_result_ = NodeStatus::SUCCESS;
  setRobot(-1.82, 2.5895, M_PI / 2);
  on_follow_start_ = [this](const Followed & f) {
      if (f.controller == "ParkPath") {
        const auto & e = f.path.poses.back().pose;
        setRobot(e.position.x, e.position.y, 2.0 * std::atan2(e.orientation.z, e.orientation.w));
      }
    };
  createParkingTree(1.2, 0.0);
  ASSERT_EQ(tickUntil(NodeStatus::SUCCESS), NodeStatus::SUCCESS)
    << ackermann_nav2_bringup::errorMsgFromBlackboard(*bb_, kErrorCodeNames, resultCode());
  ASSERT_GE(follow_log_.size(), 2u);
  const std::size_t lane = follow_log_.size() - 1;
  for (std::size_t i = 0; i < lane; ++i) {
    EXPECT_EQ(follow_log_[i].controller, "ParkPath");
    EXPECT_EQ(follow_log_[i].goal_checker, "park_goal_checker");
    EXPECT_EQ(follow_log_[i].path.header.frame_id, "course");
  }
  EXPECT_LE(lane, 2u);   // at most one cusp
  EXPECT_NEAR(xy(follow_log_[0].path.poses.front()).first, -1.82, 1e-9);   // from the bay
  EXPECT_NEAR(xy(follow_log_[0].path.poses.front()).second, 2.5895, 1e-9);
  EXPECT_NEAR(xy(follow_log_[lane - 1].path.poses.back()).first, -0.82, 1e-9);   // the exit pose
  EXPECT_NEAR(xy(follow_log_[lane - 1].path.poses.back()).second, 2.20, 1e-9);
  EXPECT_EQ(follow_log_[lane].controller, "FollowPath");   // then the lanes
  ASSERT_EQ(routed_goals_.size(), 1u);
  EXPECT_NEAR(routed_goals_[0].pose.position.x, 1.2, 1e-9);
  ASSERT_EQ(validated_.size(), 1u);   // the way out was checked
  EXPECT_EQ(validated_[0].header.frame_id, "map");
  EXPECT_EQ(resultCode(), 0);
}

TEST_F(ParkingTree, FromOneBayIntoAnother)
{
  // Parked in A2, a goal in P1: out of A2, the lanes to P1's hand-over pose, into P1, judged.
  follow_succeeds_ = true;
  wait_result_ = NodeStatus::SUCCESS;
  setRobot(-1.82, 2.5895, M_PI / 2);
  on_follow_start_ = [this](const Followed & f) {
      if (f.controller == "ParkPath") {
        const auto & e = f.path.poses.back().pose;
        setRobot(e.position.x, e.position.y, 2.0 * std::atan2(e.orientation.z, e.orientation.w));
      } else {
        // FollowLane stops at the lane goal (P1's hand-over pose).
        const auto & g = routed_goals_.back().pose;
        setRobot(g.position.x, g.position.y, 2.0 * std::atan2(g.orientation.z, g.orientation.w));
      }
    };
  createParkingTree(-0.1895, 2.56);
  ASSERT_EQ(tickUntil(NodeStatus::SUCCESS), NodeStatus::SUCCESS)
    << ackermann_nav2_bringup::errorMsgFromBlackboard(*bb_, kErrorCodeNames, resultCode());
  ASSERT_EQ(routed_goals_.size(), 1u);
  EXPECT_NEAR(routed_goals_[0].pose.position.x, -1.0895, 1e-9);   // P1's hand-over pose
  std::size_t lane = follow_log_.size();
  for (std::size_t i = 0; i < follow_log_.size(); ++i) {
    if (follow_log_[i].controller == "FollowPath") {
      lane = i;
    }
  }
  ASSERT_LT(lane, follow_log_.size());
  EXPECT_GE(lane, 1u);                          // out of A2 first
  EXPECT_EQ(follow_log_.size() - lane - 1, 2u);   // then into P1: reverse, forward pull
  EXPECT_NEAR(xy(follow_log_.back().path.poses.back()).first, -0.1895, 1e-9);
  EXPECT_EQ(validated_.size(), 2u);             // the way out and the way in
  EXPECT_EQ(resultCode(), 0);
}

TEST_F(ParkingTree, SameBayIsJudgedAtOnce)
{
  // Design D8: a goal in the bay the rover stands in goes straight to the judge: no motion.
  follow_succeeds_ = true;
  wait_result_ = NodeStatus::SUCCESS;
  setRobot(-1.82 + 0.01, 2.5895 + 0.02, M_PI / 2 + 0.2);
  createParkingTree(-1.75, 2.50);
  ASSERT_EQ(tickUntil(NodeStatus::SUCCESS), NodeStatus::SUCCESS)
    << ackermann_nav2_bringup::errorMsgFromBlackboard(*bb_, kErrorCodeNames, resultCode());
  EXPECT_EQ(follow_.starts, 0);
  EXPECT_EQ(route_.starts, 0);
  EXPECT_TRUE(validated_.empty());
  EXPECT_EQ(resultCode(), 0);
}

TEST_F(ParkingTree, SameBayOutsideTheLimitsFailsWith95)
{
  // In A2's polygon but 0.12 m across its parked pose (limit 0.082 m): judged, not driven.
  follow_succeeds_ = true;
  wait_result_ = NodeStatus::SUCCESS;
  setRobot(-1.70, 2.5895, M_PI / 2);
  createParkingTree(-1.75, 2.50);
  ASSERT_EQ(tickUntil(NodeStatus::FAILURE), NodeStatus::FAILURE);
  EXPECT_EQ(follow_.starts, 0);
  EXPECT_EQ(route_.starts, 0);
  EXPECT_EQ(resultCode(), 95);
  const std::string msg =
    ackermann_nav2_bringup::errorMsgFromBlackboard(*bb_, kErrorCodeNames, resultCode());
  EXPECT_NE(msg.find("across -0.120 m (limit 0.082)"), std::string::npos) << msg;
}

TEST_F(ParkingTree, BlockedWayOutIsRefused)
{
  // The way out crosses an obstacle the global costmap holds: error 94, the rover stays.
  follow_succeeds_ = true;
  wait_result_ = NodeStatus::SUCCESS;
  path_valid_ = false;
  setRobot(-1.82, 2.5895, M_PI / 2);
  createParkingTree(1.2, 0.0);
  ASSERT_EQ(tickUntil(NodeStatus::FAILURE), NodeStatus::FAILURE);
  EXPECT_EQ(follow_.starts, 0);
  EXPECT_EQ(route_.starts, 0);
  EXPECT_EQ(resultCode(), 94);
  const std::string msg =
    ackermann_nav2_bringup::errorMsgFromBlackboard(*bb_, kErrorCodeNames, resultCode());
  EXPECT_EQ(msg.rfind("no path out of bay A2: ", 0), 0u) << msg;
  EXPECT_NE(msg.find("obstacle on the global costmap"), std::string::npos) << msg;
}

TEST_F(ParkingTree, NoWayOutIsRefused)
{
  // Parked 0.04 m to the left and 22 deg askew to the right in A2 (inside the parked limits): no
  // way out keeps the outline 0.01 m inside the lane and the bay, nor inside the whole road and the
  // bay (artifacts/ai/open-tasks-sim/wp2/exit_grid_output.txt). Error 94 with the reason, nothing
  // driven, nothing checked.
  follow_succeeds_ = true;
  wait_result_ = NodeStatus::SUCCESS;
  setRobot(-1.82 - 0.041, 2.5895, M_PI / 2 - 22.0 * M_PI / 180.0);
  createParkingTree(1.2, 0.0);
  ASSERT_EQ(tickUntil(NodeStatus::FAILURE), NodeStatus::FAILURE);
  EXPECT_EQ(follow_.starts, 0);
  EXPECT_EQ(route_.starts, 0);
  EXPECT_TRUE(validated_.empty());
  EXPECT_EQ(resultCode(), 94);
  const std::string msg =
    ackermann_nav2_bringup::errorMsgFromBlackboard(*bb_, kErrorCodeNames, resultCode());
  EXPECT_EQ(msg.rfind("no path out of bay A2 to the exit pose (-0.820, 2.200, ", 0), 0u) << msg;
  EXPECT_NE(msg.find("keeps the rover's outline inside the lane and the bay"), std::string::npos)
    << msg;
  EXPECT_NE(msg.find("over the whole road (with the oncoming lane) the best clearance is "),
    std::string::npos) << msg;
}

/// The parking tree with the rover where it parked on 2026-12-26 (park_nose_in: 17.0 deg askew in
/// A2; the way out needs the oncoming lane) and a global costmap that answers.
class OverTheOncomingLane : public ParkingTree
{
protected:
  void SetUp() override
  {
    ParkingTree::SetUp();
    follow_succeeds_ = true;
    wait_result_ = NodeStatus::SUCCESS;
    setRobot(-1.82 + 0.0065, 2.5895 - 0.0094, M_PI / 2 + 17.0076 * M_PI / 180.0);
  }

  void expectRefused(const std::string & why)
  {
    createParkingTree(1.2, 0.0);
    ASSERT_EQ(tickUntil(NodeStatus::FAILURE), NodeStatus::FAILURE);
    EXPECT_EQ(follow_.starts, 0);   // nothing moved
    EXPECT_EQ(route_.starts, 0);
    EXPECT_EQ(resultCode(), 94);
    const std::string msg =
      ackermann_nav2_bringup::errorMsgFromBlackboard(*bb_, kErrorCodeNames, resultCode());
    EXPECT_EQ(msg.rfind("no path out of bay A2: it needs the oncoming lane, and " + why, 0), 0u) << msg;
  }
};

TEST_F(OverTheOncomingLane, FreeIsDriven)
{
  // Obstacles and unseen cells that are not on the oncoming lane beside the manoeuvre do not
  // matter here: beyond the road's edge, and on the oncoming lane 1 m past it.
  setCost(-1.40, 1.50, 254);
  setCost(-3.20, 1.80, 254);
  setCost(0.60, 1.80, 255);
  serve();
  on_follow_start_ = [this](const Followed & f) {
      if (f.controller == "ParkPath") {
        const auto & e = f.path.poses.back().pose;
        setRobot(e.position.x, e.position.y, 2.0 * std::atan2(e.orientation.z, e.orientation.w));
      }
    };
  createParkingTree(1.2, 0.0);
  ASSERT_EQ(tickUntil(NodeStatus::SUCCESS), NodeStatus::SUCCESS)
    << ackermann_nav2_bringup::errorMsgFromBlackboard(*bb_, kErrorCodeNames, resultCode());
  EXPECT_EQ(asked_local_, 2);          // BayExit's look at the obstacles (two reads), on the
  EXPECT_EQ(asked_, 2);                // controller's costmap; OncomingLaneFree's, on the global one
  ASSERT_EQ(follow_log_.size(), 3u);   // backing out, the arc onto the lane, the lanes
  EXPECT_EQ(follow_log_[0].controller, "ParkPath");
  EXPECT_EQ(follow_log_[1].controller, "ParkPath");
  EXPECT_EQ(follow_log_[2].controller, "FollowPath");
  EXPECT_NEAR(xy(follow_log_[1].path.poses.back()).first, -0.82, 1e-9);
  EXPECT_NEAR(xy(follow_log_[1].path.poses.back()).second, 2.20, 1e-9);
  EXPECT_EQ(validated_.size(), 1u);   // and the path itself was checked, as every way out
  EXPECT_EQ(resultCode(), 0);
}

TEST_F(OverTheOncomingLane, OccupiedIsRefused)
{
  // At the far edge of the oncoming lane: the way out itself has its room beside it.
  setCost(-1.40, 1.64, 254);
  serve();
  expectRefused("it is occupied: 1 of its ");
}

TEST_F(OverTheOncomingLane, OccupiedInTheWayIsRefused)
{
  // In the middle of the oncoming lane, where the way out would pass: no way out has the room, so
  // BayExit refuses before OncomingLaneFree is asked.
  setCost(-1.40, 1.80, 254);
  createParkingTree(1.2, 0.0);
  ASSERT_EQ(tickUntil(NodeStatus::FAILURE), NodeStatus::FAILURE);
  EXPECT_EQ(follow_.starts, 0);
  EXPECT_EQ(route_.starts, 0);
  EXPECT_EQ(resultCode(), 94);
  const std::string msg =
    ackermann_nav2_bringup::errorMsgFromBlackboard(*bb_, kErrorCodeNames, resultCode());
  EXPECT_NE(msg.find("; over the whole road: "), std::string::npos) << msg;
  EXPECT_NE(msg.find("leaves room beside the obstacles on the costmap"), std::string::npos) << msg;
  EXPECT_NE(msg.find(" paths inside the whole road and the bay "), std::string::npos) << msg;
}

TEST_F(OverTheOncomingLane, NeverSeenIsRefused)
{
  setCost(-1.40, 1.80, 255);
  serve();
  expectRefused("it is not known to be free: 1 of its ");
}

TEST_F(OverTheOncomingLane, NoCostmapIsRefused)
{
  late_from_ = 3;   // BayExit gets its costmap (two reads), OncomingLaneFree no more
  expectRefused("the global costmap (/test_global_costmap_");
}

/// Nav2's get_costmap service copies the cells while the costmap may be writing them again
/// (CostmapReader): the "first" or the "second" answer comes without the obstacles. That one of two
/// is whole needs the time between them: two reads at once can fall into the same update.
class HalfWrittenCostmap : public OverTheOncomingLane
{
protected:
  void SetUp() override
  {
    OverTheOncomingLane::SetUp();
    on_answer_ = [](nav2_msgs::msg::Costmap & map, int n) {
        if (n == (GetParam() == "first" ? 1 : 2)) {
          map.data.assign(map.data.size(), 0);
        }
      };
  }
  static constexpr double kApartMs =
    std::chrono::duration<double, std::milli>(ackermann_nav2_bringup::CostmapReader::kReadsApart).count();
};

TEST_P(HalfWrittenCostmap, NoRoomBesideAnOccupiedBayIsStillRefused)
{
  // NoRoomBesideAnOccupiedBayIsRefusedOnTheLane with one such answer.
  setRobot(-0.82, 2.20, M_PI);
  setBox(-2.31, -2.08, 2.50, 2.83, kLocal);
  createParkingTree(-1.75, 2.50);
  ASSERT_EQ(tickUntil(NodeStatus::FAILURE), NodeStatus::FAILURE);
  EXPECT_EQ(follow_log_.size(), 1u);   // the lane part only
  EXPECT_EQ(asked_local_, 2);
  EXPECT_GE(apart_ms_, kApartMs);
  EXPECT_EQ(resultCode(), 94);
  const std::string msg =
    ackermann_nav2_bringup::errorMsgFromBlackboard(*bb_, kErrorCodeNames, resultCode());
  EXPECT_NE(msg.find("leaves room beside the obstacles on the costmap"), std::string::npos) << msg;
}

TEST_P(HalfWrittenCostmap, OccupiedOncomingLaneIsStillRefused)
{
  setCost(-1.40, 1.64, 254);
  expectRefused("it is occupied: 1 of its ");
  EXPECT_EQ(asked_, 2);
  EXPECT_GE(apart_ms_, kApartMs);
}

INSTANTIATE_TEST_SUITE_P(FirstOrSecondAnswer, HalfWrittenCostmap, ::testing::Values("first", "second"));

TEST_F(OverTheOncomingLane, AnObstacleOfTheFirstReadKeepsItsPlaceWhenTheWindowMoves)
{
  // The local costmap's window moves with the rover, in whole cells. Here the global one's does,
  // whose refusal says where the obstacle is: 3 cells along x and 2 along y between the two reads.
  setCost(-1.40, 1.64, 254);
  expectRefused("it is occupied: 1 of its ");
  const std::string still =
    ackermann_nav2_bringup::errorMsgFromBlackboard(*bb_, kErrorCodeNames, resultCode());
  on_answer_ = [this](nav2_msgs::msg::Costmap & map, int n) {
      if (n == 4) {   // the second read of the second goal: moved, and without the obstacle
        map.metadata.origin.position.x += 0.15;
        map.metadata.origin.position.y += 0.10;
        map.data.assign(map.data.size(), 0);
      }
    };
  tree_->haltTree();
  expectRefused("it is occupied: 1 of its ");
  EXPECT_EQ(asked_, 4);
  EXPECT_EQ(
    ackermann_nav2_bringup::errorMsgFromBlackboard(*bb_, kErrorCodeNames, resultCode()), still);
}

/// Nav2 in a namespace (nav2_bringup.launch.py namespace): bt_navigator's node is in it and so are
/// the costmaps' services. The tree asks by the names in its file.
class InANamespace : public OverTheOncomingLane
{
protected:
  std::string nodeNamespace() const override {return "/rover_" + id_;}
  bool keepsCostmapNames() const override {return true;}
  std::string costmapService(const std::string & which) const override
  {
    return nodeNamespace() + "/" + which + "_costmap/get_costmap";
  }
  void SetUp() override
  {
    OverTheOncomingLane::SetUp();
    on_follow_start_ = [this](const Followed & f) {
        if (f.controller == "ParkPath") {
          const auto & e = f.path.poses.back().pose;
          setRobot(e.position.x, e.position.y, 2.0 * std::atan2(e.orientation.z, e.orientation.w));
        }
      };
  }
};

TEST_F(InANamespace, TheWayIntoABayAsksItsLocalCostmap)
{
  setRobot(-0.82, 2.20, M_PI);
  createParkingTree(-1.75, 2.50);
  ASSERT_EQ(tickUntil(NodeStatus::SUCCESS), NodeStatus::SUCCESS)
    << ackermann_nav2_bringup::errorMsgFromBlackboard(*bb_, kErrorCodeNames, resultCode());
  EXPECT_GT(asked_local_, 0);
}

TEST_F(InANamespace, TheWayOutAsksItsLocalAndItsGlobalCostmap)
{
  createParkingTree(1.2, 0.0);
  ASSERT_EQ(tickUntil(NodeStatus::SUCCESS), NodeStatus::SUCCESS)
    << ackermann_nav2_bringup::errorMsgFromBlackboard(*bb_, kErrorCodeNames, resultCode());
  EXPECT_GT(asked_local_, 0);
  EXPECT_GT(asked_, 0);
}

TEST_F(InANamespace, TheNodesDefaultNamesFollowItAndAreTheSameWithoutOne)
{
  // The names of the tree file and of the nodes' ports, as a client of the node gets them.
  std::ifstream in(std::string(TREE_DIR) + "/navigate_to_pose_on_lanes_parking_reversible.xml");
  const std::string xml((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  rclcpp::Node without("lane_goal_bt_names_" + id_);
  for (const auto & [id, which] : std::map<std::string, std::string>{
      {"BayParkingPath", "local"}, {"BayExit", "local"}, {"OncomingLaneFree", "global"}})
  {
    std::smatch in_tree;
    ASSERT_TRUE(std::regex_search(xml, in_tree,
      std::regex("<" + id + " [^>]*costmap_service=\"([^\"]*)\""))) << id;
    const std::string port =
      factory_.manifests().at(id).ports.at("costmap_service").defaultValueString();
    for (const std::string & name : {in_tree[1].str(), port}) {
      auto resolved = [&name](rclcpp::Node & node) {
          return node.get_node_base_interface()->resolve_topic_or_service_name(name, true);
        };
      EXPECT_EQ(resolved(without), "/" + which + "_costmap/get_costmap") << id;
      EXPECT_EQ(resolved(*node_), nodeNamespace() + "/" + which + "_costmap/get_costmap") << id;
    }
  }
}

class ParkingTreeWithoutPose : public ParkingTree
{
protected:
  bool robotAtStart() const override {return false;}
};

TEST_F(ParkingTreeWithoutPose, NoRobotPoseIsRefusedWithoutMotion)
{
  // No course -> base_link when the goal starts (the stack's pose not yet published, or lost):
  // the tree cannot tell whether the rover stands in a bay, so it drives nothing and fails with
  // 94, the message naming the pose it could not get (review finding 5, 2026-12-26).
  follow_succeeds_ = true;
  wait_result_ = NodeStatus::SUCCESS;
  createParkingTree(1.2, 0.0);
  ASSERT_EQ(tickUntil(NodeStatus::FAILURE), NodeStatus::FAILURE);
  EXPECT_EQ(follow_.starts, 0);
  EXPECT_EQ(route_.starts, 0);
  EXPECT_TRUE(validated_.empty());
  EXPECT_EQ(resultCode(), 94);
  const std::string msg =
    ackermann_nav2_bringup::errorMsgFromBlackboard(*bb_, kErrorCodeNames, resultCode());
  EXPECT_EQ(msg.rfind("cannot tell whether the rover stands in a bay: no pose of base_link in course: ", 0),
    0u) << msg;
}
