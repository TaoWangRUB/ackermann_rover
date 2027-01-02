#include "ackermann_nav2_bringup/plugins/bay_parking_nodes.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <thread>
#include <vector>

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

bool sizeMatches(const nav2_msgs::msg::Costmap & m)
{
  return m.metadata.resolution > 0.0F && !m.data.empty() &&
         m.data.size() == static_cast<std::size_t>(m.metadata.size_x) * m.metadata.size_y;
}

/// Marks the obstacles of `from` in `to`, each at its own place: a costmap's window can have moved
/// with the rover between the two.
void addObstacles(const nav2_msgs::msg::Costmap & from, nav2_msgs::msg::Costmap & to)
{
  constexpr unsigned char kObstacle = 254;   // nav2_costmap_2d LETHAL_OBSTACLE
  const auto & f = from.metadata;
  const auto & t = to.metadata;
  for (std::size_t k = 0; k < from.data.size(); ++k) {
    if (from.data[k] != kObstacle) {
      continue;
    }
    const double x = f.origin.position.x + (k % f.size_x + 0.5) * f.resolution;
    const double y = f.origin.position.y + (k / f.size_x + 0.5) * f.resolution;
    const double i = std::floor((x - t.origin.position.x) / t.resolution);
    const double j = std::floor((y - t.origin.position.y) / t.resolution);
    if (i >= 0.0 && j >= 0.0 && i < t.size_x && j < t.size_y) {
      to.data[static_cast<std::size_t>(j) * t.size_x + static_cast<std::size_t>(i)] = kObstacle;
    }
  }
}

}  // namespace

CostmapReader::CostmapReader(
  const rclcpp::Node::SharedPtr & node, const std::string & service, const std::string & name)
: name_(name)
{
  callback_group_ = node->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive, false);
  executor_.add_callback_group(callback_group_, node->get_node_base_interface());
  client_ = node->create_client<nav2_msgs::srv::GetCostmap>(
    service, rclcpp::ServicesQoS(), callback_group_);
}

bool CostmapReader::ask(
  std::chrono::steady_clock::time_point until, nav2_msgs::msg::Costmap & map)
{
  auto left = [until]() {
      return std::max(
        std::chrono::steady_clock::duration::zero(), until - std::chrono::steady_clock::now());
    };
  if (!client_->wait_for_service(left())) {
    return false;
  }
  auto request = client_->async_send_request(
    std::make_shared<nav2_msgs::srv::GetCostmap::Request>());
  if (executor_.spin_until_future_complete(request.future, left()) !=
    rclcpp::FutureReturnCode::SUCCESS)
  {
    client_->remove_pending_request(request.request_id);
    return false;
  }
  map = request.future.get()->map;
  return true;
}

bool CostmapReader::read(int timeout_ms, nav2_msgs::msg::Costmap & map, std::string & error)
{
  const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  error = "the " + name_ + " (" + client_->get_service_name() +
    ") gave no answer within " + std::to_string(timeout_ms) + " ms";
  nav2_msgs::msg::Costmap first;
  if (!ask(until, first)) {
    return false;
  }
  if (!sizeMatches(first)) {
    map = first;   // the caller refuses it with its numbers
    error.clear();
    return true;
  }
  std::this_thread::sleep_until(
    std::min(until, std::chrono::steady_clock::now() + kReadsApart));
  if (!ask(until, map)) {
    return false;
  }
  if (sizeMatches(map)) {
    addObstacles(first, map);
  }
  error.clear();
  return true;
}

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

std::unique_ptr<ParkPathCheck> BayParkingBase::pathCheck(
  const std::string & frame, std::string & error)
{
  std::string service = "local_costmap/get_costmap";
  int timeout_ms = 1000;
  double heading_deg = 3.0;
  ParkCheckParams params;
  getInput("costmap_service", service);
  getInput("timeout_ms", timeout_ms);
  getInput("footprint_padding_m", params.padding_m);
  getInput("lookahead_m", params.lookahead_m);
  getInput("allowance_offset_m", params.offset_m);
  getInput("allowance_heading_deg", heading_deg);
  params.heading_rad = heading_deg * M_PI / 180.0;
  params.outline = pathParams().outline;
  if (!costmap_) {
    costmap_ = std::make_unique<CostmapReader>(node_, service, "controller's costmap");
  }
  nav2_msgs::msg::Costmap map;
  if (!costmap_->read(timeout_ms, map, error)) {
    return nullptr;
  }
  // Taken as it came: neither its age nor whether the costmap is current is known here, and a grid
  // just cleared reads as free. IsPathValid and the controller's own check remain.
  Pose2 to_costmap;
  try {
    const auto t = tf_->lookupTransform(
      map.header.frame_id, frame, tf2::TimePointZero, tf2::durationFromSec(0.5));
    to_costmap = {t.transform.translation.x, t.transform.translation.y,
      tf2::getYaw(t.transform.rotation)};
  } catch (const tf2::TransformException & e) {
    error = "the obstacles on the controller's costmap cannot be placed (no transform " + frame + " -> " +
      map.header.frame_id + ": " + e.what() + ")";
    return nullptr;
  }
  auto check = std::make_unique<ParkPathCheck>(
    map.data, map.metadata.size_x, map.metadata.size_y, map.metadata.resolution,
    map.metadata.origin.position.x, map.metadata.origin.position.y, to_costmap, params);
  if (!check->ok()) {
    error = "the controller's costmap has no usable cells (" + std::to_string(map.metadata.size_x) + " x " +
      std::to_string(map.metadata.size_y) + ", " + std::to_string(map.data.size()) + " values)";
    return nullptr;
  }
  return check;
}

bool BayParkingBase::checkCovers(
  const ParkPathCheck * check, const BayPathResult & r, std::string & error)
{
  // Asked after the search, whose room rule reads what lies beyond the edge as free: that cannot bite
  // with the 8 m window around the rover, 4 m to each side of a manoeuvre about 1.7 m long.
  if (check == nullptr || check->covers(r)) {
    return true;
  }
  error = "the controller's costmap does not reach over the whole path: what stands beside the rest "
    "of it is not known";
  return false;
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
  std::unique_ptr<ParkPathCheck> check;
  if (!bay->parallel) {   // a parallel bay's path does not depend on it (planBayPath)
    check = pathCheck(map->frame_id, error);
    if (!check) {
      return fail(kBayNoPath, "no manoeuvre into bay " + bay->id + ": " + error);
    }
  }
  const BayPathParams params = pathParams();
  const auto t0 = std::chrono::steady_clock::now();
  const BayPathResult r = planBayPath(start, *bay, params, check.get());
  const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  if (!r.ok) {
    return fail(kBayNoPath, "no manoeuvre into bay " + bay->id + ": " + r.error);
  }
  RCLCPP_INFO(node_->get_logger(), "BayParkingPath: bay %s from (%.3f, %.3f, %.1f deg): %s%s; "
    "computed in %.3f s", bay->id.c_str(), start.x, start.y, start.yaw * 180.0 / M_PI,
    r.description.c_str(), roomText(r).c_str(), took);
  if (!checkCovers(check.get(), r, error) || !setPathOutputs(r, map->frame_id, error)) {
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
  setOutput("uses_oncoming_lane", false);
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
  std::unique_ptr<ParkPathCheck> check;
  if (!bay->parallel) {
    check = pathCheck(map->frame_id, error);
    if (!check) {
      return fail(kBayNoPath, "no path out of bay " + bay->id + ": " + error);
    }
  }
  const BayPathResult r = planBayExit(here, exit, *bay, pathParams(), true, check.get());
  if (!r.ok) {
    return fail(kBayNoPath, r.error);   // "no path out of bay X to the exit pose (...): why"
  }
  RCLCPP_INFO(node_->get_logger(), "BayExit: from (%.3f, %.3f, %.1f deg) %s%s", here.x, here.y,
    here.yaw * 180.0 / M_PI, r.description.c_str(), roomText(r).c_str());
  if (!checkCovers(check.get(), r, error) || !setPathOutputs(r, map->frame_id, error)) {
    return fail(kBayNoPath, "no path out of bay " + bay->id + ": " + error);
  }
  if (r.uses_oncoming_lane) {
    // In the global costmap's frame, like global_path: toGlobalPath with the corners as poses.
    std::vector<PathPose2> corners;
    for (const auto & p : r.oncoming_area) {
      corners.push_back({p.x, p.y, 0.0, 1});
    }
    nav_msgs::msg::Path in_global;
    if (!toGlobalPath(corners, map->frame_id, in_global, error)) {
      return fail(kBayNoPath, "no path out of bay " + bay->id + ": " + error);
    }
    geometry_msgs::msg::PolygonStamped area;
    area.header = in_global.header;
    for (const auto & ps : in_global.poses) {
      geometry_msgs::msg::Point32 p;
      p.x = static_cast<float>(ps.pose.position.x);
      p.y = static_cast<float>(ps.pose.position.y);
      area.polygon.points.push_back(p);
    }
    setOutput("oncoming_area", area);
    setOutput("uses_oncoming_lane", true);
  }
  setOutput("leave", true);
  return succeed();
}

// ── OncomingLaneFree ──────────────────────────────────────────────────────────────────────

OncomingLaneFree::OncomingLaneFree(const std::string & name, const BT::NodeConfiguration & conf)
: BT::ConditionNode(name, conf)
{
  node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
  std::string service = "global_costmap/get_costmap";
  getInput("costmap_service", service);
  costmap_ = std::make_unique<CostmapReader>(node_, service, "global costmap");
}

BT::NodeStatus OncomingLaneFree::tick()
{
  std::string bay_id;
  int timeout_ms = 1000;
  geometry_msgs::msg::PolygonStamped area;
  getInput("bay_id", bay_id);
  getInput("timeout_ms", timeout_ms);
  auto refuse = [&](const std::string & why) {
      const std::string msg = "no path out of bay " + bay_id + ": it needs the oncoming lane, and " +
        why;
      RCLCPP_ERROR(node_->get_logger(), "%s: %s", name().c_str(), msg.c_str());
      setOutput("error_code_id", kBayNoPath);
      setOutput("error_msg", msg);
      return BT::NodeStatus::FAILURE;
    };
  if (!getInput("area", area) || area.polygon.points.size() < 3) {
    return refuse("the part of it to look at is not given");
  }
  nav2_msgs::msg::Costmap map;
  std::string error;
  if (!costmap_->read(timeout_ms, map, error)) {
    return refuse(error);
  }
  if (map.header.frame_id != area.header.frame_id) {
    return refuse("the global costmap is in frame '" + map.header.frame_id + "', the area in '" +
             area.header.frame_id + "'");
  }
  std::vector<Point2> polygon;
  for (const auto & p : area.polygon.points) {
    polygon.push_back({p.x, p.y});
  }
  const AreaCells c = cellsInArea(map.data, map.metadata.size_x, map.metadata.size_y,
    map.metadata.resolution, map.metadata.origin.position.x, map.metadata.origin.position.y, polygon);
  char text[200];
  if (c.lethal > 0) {
    std::snprintf(text, sizeof(text), "it is occupied: %zu of its %zu cells beside the manoeuvre "
      "are obstacles on the global costmap, one at (%.2f, %.2f) in %s", c.lethal, c.cells,
      c.first_lethal.x, c.first_lethal.y, map.header.frame_id.c_str());
    return refuse(text);
  }
  if (!c.free()) {
    std::snprintf(text, sizeof(text), "it is not known to be free: %zu of its %zu cells beside the "
      "manoeuvre were never seen, %zu lie outside the global costmap", c.unknown,
      c.cells + c.off_map, c.off_map);
    return refuse(text);
  }
  RCLCPP_INFO(node_->get_logger(), "OncomingLaneFree: the %zu cells of the oncoming lane beside the "
    "way out of bay %s are free on the global costmap", c.cells, bay_id.c_str());
  setOutput("error_code_id", static_cast<uint16_t>(0));
  setOutput("error_msg", std::string());
  return BT::NodeStatus::SUCCESS;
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
