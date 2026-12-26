#include "ackermann_nav2_bringup/plugins/bay_parking_nodes.hpp"

#include <chrono>
#include <cmath>
#include <string>

#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace ackermann_nav2_bringup
{

namespace
{

geometry_msgs::msg::Quaternion yawToQuaternion(double yaw)
{
  geometry_msgs::msg::Quaternion q;
  q.z = std::sin(0.5 * yaw);
  q.w = std::cos(0.5 * yaw);
  return q;
}

std::string robotFrame(const rclcpp::Node::SharedPtr & node, const std::string & port_value)
{
  if (!port_value.empty()) {
    return port_value;
  }
  // bt_navigator copies its parameters (robot_base_frame among them) to the tree's node.
  if (node->has_parameter("robot_base_frame")) {
    return node->get_parameter("robot_base_frame").as_string();
  }
  return "base_link";
}

std::string globalFrame(const rclcpp::Node::SharedPtr & node, const std::string & port_value)
{
  if (!port_value.empty()) {
    return port_value;
  }
  // bt_navigator copies its global_frame (the global costmap's, nav2_params.yaml) the same way.
  if (node->has_parameter("global_frame")) {
    return node->get_parameter("global_frame").as_string();
  }
  return "map";
}

}  // namespace

BayParkingBase::BayParkingBase(const std::string & name, const BT::NodeConfiguration & conf)
: BT::SyncActionNode(name, conf)
{
  node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
  tf_ = config().blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
}

const LaneMapBays * BayParkingBase::laneMap(std::string & error)
{
  std::string path;
  getInput("lane_map", path);
  if (path.empty()) {
    error = "no lane map given (port lane_map; nav2_bringup.launch.py sets it with bay_parking)";
    return nullptr;
  }
  if (!map_ || path != map_path_) {
    map_ = std::make_unique<LaneMapBays>(loadLaneMapBays(path));
    map_path_ = path;
    if (map_->ok()) {
      RCLCPP_INFO(node_->get_logger(), "%s: %zu bays from %s (frame %s)", name().c_str(),
        map_->bays.size(), path.c_str(), map_->frame_id.c_str());
    }
  }
  if (!map_->ok()) {
    error = map_->error;
    return nullptr;
  }
  return map_.get();
}

bool BayParkingBase::robotPose(const std::string & frame, Pose2 & pose, std::string & error)
{
  std::string port;
  getInput("robot_frame", port);
  const std::string base = robotFrame(node_, port);
  try {
    const auto t = tf_->lookupTransform(frame, base, tf2::TimePointZero, tf2::durationFromSec(0.5));
    pose = {t.transform.translation.x, t.transform.translation.y, tf2::getYaw(t.transform.rotation)};
    return true;
  } catch (const tf2::TransformException & e) {
    error = "no pose of " + base + " in " + frame + ": " + e.what();
    return false;
  }
}

nav_msgs::msg::Path BayParkingBase::toPath(
  const std::vector<PathPose2> & poses, std::size_t from, std::size_t to,
  const std::string & frame) const
{
  nav_msgs::msg::Path p;
  p.header.frame_id = frame;
  p.header.stamp = node_->now();
  for (std::size_t i = from; i <= to && i < poses.size(); ++i) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header = p.header;
    ps.pose.position.x = poses[i].x;
    ps.pose.position.y = poses[i].y;
    ps.pose.orientation = yawToQuaternion(poses[i].yaw);
    p.poses.push_back(ps);
  }
  return p;
}

bool BayParkingBase::toGlobalPath(
  const std::vector<PathPose2> & poses, const std::string & frame, nav_msgs::msg::Path & out,
  std::string & error)
{
  std::string port;
  getInput("global_frame", port);
  const std::string global = globalFrame(node_, port);
  const nav_msgs::msg::Path local = toPath(poses, 0, poses.size() - 1, frame);
  out = nav_msgs::msg::Path();
  out.header.frame_id = global;
  out.header.stamp = local.header.stamp;
  try {
    const auto t = tf_->lookupTransform(global, frame, tf2::TimePointZero, tf2::durationFromSec(0.5));
    for (const auto & ps : local.poses) {
      geometry_msgs::msg::PoseStamped g;
      tf2::doTransform(ps, g, t);
      g.header = out.header;
      out.poses.push_back(g);
    }
    return true;
  } catch (const tf2::TransformException & e) {
    error = "the path cannot be checked against the global costmap (no transform " + frame +
      " -> " + global + ": " + e.what() + ")";
    return false;
  }
}

bool BayParkingBase::setPathOutputs(
  const BayPathResult & r, const std::string & frame, std::string & error)
{
  nav_msgs::msg::Path global;
  if (!toGlobalPath(r.poses, frame, global, error)) {
    return false;
  }
  setOutput("path", toPath(r.poses, 0, r.cusp_index, frame));
  setOutput("path_after_cusp", r.has_cusp ? toPath(r.poses, r.cusp_index, r.poses.size() - 1, frame) :
    toPath(r.poses, 1, 0, frame));
  setOutput("has_cusp", r.has_cusp);
  setOutput("global_path", global);
  if (pub_) {
    pub_->publish(toPath(r.poses, 0, r.poses.size() - 1, frame));
  }
  return true;
}

BayPathParams BayParkingBase::pathParams()
{
  BayPathParams params;
  getInput("radius_m", params.radius_m);
  getInput("min_clearance_m", params.min_clearance_m);
  getInput("front_m", params.outline.front_m);
  getInput("rear_m", params.outline.rear_m);
  getInput("half_width_m", params.outline.half_width_m);
  return params;
}

BT::NodeStatus BayParkingBase::fail(uint16_t code, const std::string & msg)
{
  RCLCPP_ERROR(node_->get_logger(), "%s: %s", name().c_str(), msg.c_str());
  setOutput("error_code_id", code);
  setOutput("error_msg", msg);
  return BT::NodeStatus::FAILURE;
}

BT::NodeStatus BayParkingBase::succeed()
{
  setOutput("error_code_id", static_cast<uint16_t>(0));
  setOutput("error_msg", std::string());
  return BT::NodeStatus::SUCCESS;
}

// ── BayGoal ───────────────────────────────────────────────────────────────────────────────

BT::NodeStatus BayGoal::tick()
{
  geometry_msgs::msg::PoseStamped goal;
  if (!getInput("goal", goal)) {
    return fail(kBayNoPath, "BayGoal: no goal");
  }
  std::string error;
  const LaneMapBays * map = laneMap(error);
  if (map == nullptr) {
    return fail(kBayNoPath, "bay parking: " + error);
  }
  const bool new_goal = !logged_ || goal != last_goal_;
  last_goal_ = goal;
  logged_ = true;
  const Bay * bay = nullptr;
  if (!map->frame_id.empty() && goal.header.frame_id != map->frame_id) {
    if (new_goal) {
      RCLCPP_WARN(node_->get_logger(), "BayGoal: the goal is in frame '%s', the lane map in '%s': "
        "driven as a lane goal", goal.header.frame_id.c_str(), map->frame_id.c_str());
    }
  } else {
    bay = bayAt(*map, goal.pose.position.x, goal.pose.position.y);
  }
  if (bay == nullptr) {
    setOutput("lane_goal", goal);
    setOutput("bay_id", std::string());
    return succeed();
  }
  double perpendicular_m = 1.0, parallel_m = 0.9;
  getInput("handover_perpendicular_m", perpendicular_m);
  getInput("handover_parallel_m", parallel_m);
  Pose2 hand;
  if (!handoverPose(*bay, perpendicular_m, parallel_m, hand, error)) {
    return fail(kBayNoPath, "no manoeuvre into bay " + bay->id + ": " + error);
  }
  geometry_msgs::msg::PoseStamped lane_goal;
  lane_goal.header = goal.header;
  lane_goal.pose.position.x = hand.x;
  lane_goal.pose.position.y = hand.y;
  lane_goal.pose.orientation = yawToQuaternion(hand.yaw);
  if (new_goal) {
    RCLCPP_INFO(node_->get_logger(), "BayGoal: goal (%.3f, %.3f) in %s is in bay %s (%s): the lanes "
      "to the hand-over pose (%.3f, %.3f, %.1f deg), then into the bay to (%.3f, %.3f, %.1f deg)",
      goal.pose.position.x, goal.pose.position.y, goal.header.frame_id.c_str(), bay->id.c_str(),
      bay->parallel ? "parallel" : "perpendicular", hand.x, hand.y, hand.yaw * 180.0 / M_PI,
      bay->parked.x, bay->parked.y, bay->parked.yaw * 180.0 / M_PI);
  }
  setOutput("lane_goal", lane_goal);
  setOutput("bay_id", bay->id);
  return succeed();
}

// ── BayParkingPath ────────────────────────────────────────────────────────────────────────

BayParkingPath::BayParkingPath(const std::string & name, const BT::NodeConfiguration & conf)
: BayParkingBase(name, conf)
{
  std::string topic;
  getInput("topic_name", topic);
  if (!topic.empty()) {
    pub_ = node_->create_publisher<nav_msgs::msg::Path>(
      topic, rclcpp::QoS(1).reliable().transient_local());
  }
}

BT::NodeStatus BayParkingPath::tick()
{
  std::string error, bay_id;
  const LaneMapBays * map = laneMap(error);
  if (map == nullptr) {
    return fail(kBayNoPath, "bay parking: " + error);
  }
  getInput("bay_id", bay_id);
  const Bay * bay = bayById(*map, bay_id);
  if (bay == nullptr) {
    return fail(kBayNoPath, "no manoeuvre into bay '" + bay_id + "': no such bay in the lane map");
  }
  Pose2 start;
  if (!robotPose(map->frame_id, start, error)) {
    return fail(kBayNoPath, "no manoeuvre into bay " + bay->id + ": " + error);
  }
  const BayPathParams params = pathParams();
  const auto t0 = std::chrono::steady_clock::now();
  const BayPathResult r = planBayPath(start, *bay, params);
  const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  if (!r.ok) {
    return fail(kBayNoPath, "no manoeuvre into bay " + bay->id + ": " + r.error);
  }
  RCLCPP_INFO(node_->get_logger(), "BayParkingPath: bay %s from (%.3f, %.3f, %.1f deg): %s; "
    "computed in %.3f s", bay->id.c_str(), start.x, start.y, start.yaw * 180.0 / M_PI,
    r.description.c_str(), took);
  if (!setPathOutputs(r, map->frame_id, error)) {
    return fail(kBayNoPath, "no manoeuvre into bay " + bay->id + ": " + error);
  }
  return succeed();
}

// ── BayExit ───────────────────────────────────────────────────────────────────────────────

BayExit::BayExit(const std::string & name, const BT::NodeConfiguration & conf)
: BayParkingBase(name, conf)
{
  std::string topic;
  getInput("topic_name", topic);
  if (!topic.empty()) {
    pub_ = node_->create_publisher<nav_msgs::msg::Path>(
      topic, rclcpp::QoS(1).reliable().transient_local());
  }
}

BT::NodeStatus BayExit::tick()
{
  setOutput("leave", false);
  setOutput("stay", false);
  setOutput("start_bay_id", std::string());
  geometry_msgs::msg::PoseStamped goal;
  if (!getInput("goal", goal)) {
    return fail(kBayNoPath, "BayExit: no goal");
  }
  std::string error;
  const LaneMapBays * map = laneMap(error);
  if (map == nullptr) {
    return fail(kBayNoPath, "bay parking: " + error);
  }
  Pose2 here;
  if (!robotPose(map->frame_id, here, error)) {
    return fail(kBayNoPath, "cannot tell whether the rover stands in a bay: " + error);
  }
  const Bay * bay = bayAt(*map, here.x, here.y);
  if (bay == nullptr) {
    return succeed();   // on a lane: the goal as before
  }
  setOutput("start_bay_id", bay->id);
  const bool goal_in_map_frame = map->frame_id.empty() || goal.header.frame_id == map->frame_id;
  const Bay * goal_bay =
    goal_in_map_frame ? bayAt(*map, goal.pose.position.x, goal.pose.position.y) : nullptr;
  if (goal_bay == bay) {
    RCLCPP_INFO(node_->get_logger(), "BayExit: the rover stands in bay %s, the goal is in it too: "
      "judged where it stands", bay->id.c_str());
    setOutput("stay", true);
    setOutput("bay_id", bay->id);
    return succeed();
  }
  double perpendicular_m = 1.00, parallel_m = 0.90;
  getInput("exit_perpendicular_m", perpendicular_m);
  getInput("exit_parallel_m", parallel_m);
  Pose2 exit;
  if (!handoverPose(*bay, perpendicular_m, parallel_m, exit, error)) {
    return fail(kBayNoPath, "no path out of bay " + bay->id + ": " + error);
  }
  const BayPathResult r = planBayExit(here, exit, *bay, pathParams());
  if (!r.ok) {
    return fail(kBayNoPath, r.error);   // "no path out of bay X to the exit pose (...): why"
  }
  RCLCPP_INFO(node_->get_logger(), "BayExit: from (%.3f, %.3f, %.1f deg) %s", here.x, here.y,
    here.yaw * 180.0 / M_PI, r.description.c_str());
  if (!setPathOutputs(r, map->frame_id, error)) {
    return fail(kBayNoPath, "no path out of bay " + bay->id + ": " + error);
  }
  setOutput("leave", true);
  return succeed();
}

// ── BayPathBlocked ────────────────────────────────────────────────────────────────────────

BT::NodeStatus BayPathBlocked::tick()
{
  std::string bay_id;
  bool leaving = false;
  getInput("bay_id", bay_id);
  getInput("leaving", leaving);
  const std::string msg = (leaving ? "no path out of bay " : "no manoeuvre into bay ") + bay_id +
    ": the path crosses an obstacle on the global costmap (planner_server is_path_valid: the "
    "rover's footprint on a lethal cell), or the check got no answer in time";
  auto node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
  RCLCPP_ERROR(node->get_logger(), "%s: %s", name().c_str(), msg.c_str());
  setOutput("error_code_id", kBayNoPath);
  setOutput("error_msg", msg);
  return BT::NodeStatus::FAILURE;
}

// ── ParkedInBay ───────────────────────────────────────────────────────────────────────────

BT::NodeStatus ParkedInBay::tick()
{
  std::string error, bay_id;
  const LaneMapBays * map = laneMap(error);
  if (map == nullptr) {
    return fail(kBayNotParked, "bay parking: " + error);
  }
  getInput("bay_id", bay_id);
  const Bay * bay = bayById(*map, bay_id);
  if (bay == nullptr) {
    return fail(kBayNotParked, "not parked in bay '" + bay_id + "': no such bay in the lane map");
  }
  const std::string kind = bay->parallel ? "parallel" : "perpendicular";
  ParkLimits limits;
  double yaw_deg = 0.0;
  if (!getInput(kind + "_along_m", limits.along_m) ||
    !getInput(kind + "_across_m", limits.across_m) || !getInput(kind + "_yaw_deg", yaw_deg))
  {
    return fail(kBayNotParked, "ParkedInBay: the limits of a " + kind + " bay are not given");
  }
  limits.yaw_rad = yaw_deg * M_PI / 180.0;
  Pose2 pose;
  if (!robotPose(map->frame_id, pose, error)) {
    return fail(kBayNotParked, "not parked in bay " + bay->id + ": " + error);
  }
  std::string text;
  if (!parkedWithin(parkError(pose, *bay), limits, text)) {
    return fail(kBayNotParked, "not parked in bay " + bay->id + ": " + text);
  }
  RCLCPP_INFO(node_->get_logger(), "ParkedInBay: parked in bay %s: %s", bay->id.c_str(),
    text.c_str());
  return succeed();
}

}  // namespace ackermann_nav2_bringup
