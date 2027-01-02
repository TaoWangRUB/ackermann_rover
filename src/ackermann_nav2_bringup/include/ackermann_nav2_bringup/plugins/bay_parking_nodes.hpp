// Behaviour tree nodes of bay parking (tree navigate_to_pose_on_lanes_parking_reversible.xml,
// used only with nav2_bringup.launch.py bay_parking:=true). The rules are in
// ackermann_nav2_bringup/bay_parking.hpp; these nodes read the lane map, the rover's pose from TF
// (the tree's buffer, blackboard "tf_buffer") and write the blackboard.
//
// BayGoal        a goal (in the lane map's frame) inside a bay's polygon is a parking goal: the
//                lane part drives to the bay's hand-over pose (lane_goal), bay_id names the bay.
//                Any other goal: lane_goal = the goal, bay_id empty. FAILURE (error 94) only
//                when the lane map cannot be read or the bay has no hand-over pose.
// BayParkingPath the path from where the rover stands into the bay (planBayPath): path is the
//                first part (forward for a perpendicular bay, reverse for a parallel one),
//                path_after_cusp the forward pull after the cusp (has_cusp). FAILURE (error 94)
//                with the reason when no path keeps the outline inside the lane and the bay.
//                Perpendicular bay: it looks at the local costmap once, the one ParkPath's collision
//                check looks at while the rover drives (the global one has the same obstacles on
//                other cells, park_path_check.hpp), and takes only a path along which that check
//                stays free with room for the rover's tracking error; none, no costmap, or one that
//                does not reach over the path: error 94. The log line says the room it found.
//                The rule does not know how old the local costmap is or whether it is current: a
//                grid that was just cleared reads as free. IsPathValid (on the global costmap) and
//                the controller's own check while driving remain. The node is synchronous: one tick
//                can hold the tree for the costmap's answers (up to timeout_ms, 1.0 s), three
//                transform waits (up to 0.5 s each) and the search.
//                global_path: the whole path in the global costmap's frame, for Nav2's
//                IsPathValid (planner_server does not transform the path it checks).
// ParkedInBay    SUCCESS when the rover's pose is within the bay kind's limits of the parked
//                pose (along, across, heading); FAILURE (error 95) with the numbers otherwise.
// BayExit        at the start of a goal (design D8): where the rover stands. In no bay: leave and
//                stay false. In a bay and the goal (in the lane map's frame) in the same bay: stay
//                true, bay_id that bay (the goal goes straight to ParkedInBay). In a bay and the
//                goal elsewhere: leave true, start_bay_id that bay, and the way out (planBayExit
//                to the bay's hand-over pose, where the way in starts) as path / path_after_cusp / has_cusp / global_path, as
//                BayParkingPath gives the way in. Where no way out fits inside the own lane and the
//                bay, one over the whole road (planBayExit whole_road): uses_oncoming_lane, and
//                oncoming_area, the part of the oncoming lane that has to be free, in the global
//                costmap's frame. A way out of a perpendicular bay has to keep room beside the
//                obstacles on the local costmap like BayParkingPath's way in, with the larger
//                tracking error of backing out; one over the whole road is tried where none inside
//                the own lane does. FAILURE (error 94) when the rover's pose is not known, the
//                costmap cannot be read or there is no way out. What BayParkingPath does not know of
//                the costmap and how long its tick can take hold here too (two searches, and for a
//                way out over the oncoming lane one more transform wait).
// OncomingLaneFree looks at the global costmap once (its get_costmap service) and at the cells
//                in area: SUCCESS when every one was seen and none is an obstacle; FAILURE (error
//                94) with the reason otherwise: an obstacle (how many cells, where), cells never
//                seen, or no answer in time. The costmap is what the camera has seen so far: it
//                does not show a vehicle that comes along the oncoming lane later, and nothing
//                looks backwards while the rover backs out.
// BayPathBlocked always FAILURE with error 94: placed after Nav2's IsPathValid in a Fallback, it
//                names the bay and the cause when the path the rover is about to drive into (or
//                out of) a bay crosses an obstacle on the global costmap.
#ifndef ACKERMANN_NAV2_BRINGUP__PLUGINS__BAY_PARKING_NODES_HPP_
#define ACKERMANN_NAV2_BRINGUP__PLUGINS__BAY_PARKING_NODES_HPP_

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "behaviortree_cpp/action_node.h"
#include "behaviortree_cpp/condition_node.h"
#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/srv/get_costmap.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"

#include "ackermann_nav2_bringup/bay_parking.hpp"
#include "ackermann_nav2_bringup/park_path_check.hpp"

namespace ackermann_nav2_bringup
{

/// Error codes of bay parking (below 100: no Nav2 action uses them; 91-93 are the course
/// position guard's).
constexpr uint16_t kBayNoPath = 94;      ///< no path into the bay (or no lane map, no hand-over)
constexpr uint16_t kBayNotParked = 95;   ///< the rover stopped outside the bay's limits

/// Reads a costmap from its nav2_msgs/srv/GetCostmap, on an executor of its own.
///
/// It asks twice. Nav2 (1.3.11, Costmap2DPublisher::costmap_service_callback) copies the cells
/// without the costmap's mutex, and an update clears the changed window before the layers write it
/// again (LayeredCostmap::updateMap): an answer can lack obstacles the costmap holds. Measured with
/// the local costmap's parameters on a laptop: 1 of 29032 answers lacked a whole wall. So a cell is an
/// obstacle when either answer has it there.
class CostmapReader
{
public:
  /// From the first answer to the second request: half the local costmap's update period (0.2 s,
  /// nav2_params.yaml), as far as can be from that update and from the next one. One update shorter
  /// than this spoils at most one answer, on the global costmap (1.0 s) too. Not covered: an update
  /// that takes longer, and answers so slow that two updates fall on the two of them. It is what
  /// each look at a costmap costs in time.
  static constexpr std::chrono::milliseconds kReadsApart{100};

  /// service: a relative name follows the node's namespace. name: what the messages call it
  /// ("global costmap").
  CostmapReader(
    const rclcpp::Node::SharedPtr & node, const std::string & service, const std::string & name);
  /// The second answer with the first one's obstacles. False (error says so) without both within
  /// timeout_ms, which the two answers and kReadsApart share. A first answer whose size does not
  /// match its data is given back as it is.
  bool read(int timeout_ms, nav2_msgs::msg::Costmap & map, std::string & error);

private:
  /// One answer before `until`.
  bool ask(std::chrono::steady_clock::time_point until, nav2_msgs::msg::Costmap & map);

  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Client<nav2_msgs::srv::GetCostmap>::SharedPtr client_;
  std::string name_;
};

/// Common part: the lane map (read once per file) and the rover's pose in its frame.
class BayParkingBase : public BT::SyncActionNode
{
public:
  BayParkingBase(const std::string & name, const BT::NodeConfiguration & conf);

  static BT::PortsList commonPorts()
  {
    return {
      BT::InputPort<std::string>("lane_map", "course_map's lane_map.json (the launch file sets it)"),
      BT::OutputPort<uint16_t>("error_code_id", "94 no path into the bay, 95 not parked, 0 else"),
      BT::OutputPort<std::string>("error_msg", "Why, with the numbers"),
    };
  }

protected:
  /// The lane map of the port, read on first use; nullptr (error set) when it cannot be read.
  const LaneMapBays * laneMap(std::string & error);
  /// The rover's base frame in the lane map's frame (latest transform).
  bool robotPose(const std::string & frame, Pose2 & pose, std::string & error);
  /// Poses [from, to] of a path in the lane map's frame as a nav_msgs Path in that frame.
  nav_msgs::msg::Path toPath(
    const std::vector<PathPose2> & poses, std::size_t from, std::size_t to,
    const std::string & frame) const;
  /// All poses in the global costmap's frame (port global_frame, empty: bt_navigator's
  /// global_frame), transformed with the latest transform from the lane map's frame.
  bool toGlobalPath(
    const std::vector<PathPose2> & poses, const std::string & frame, nav_msgs::msg::Path & out,
    std::string & error);
  /// Sets path, path_after_cusp, has_cusp and global_path from a path result.
  bool setPathOutputs(const BayPathResult & r, const std::string & frame, std::string & error);
  static BT::PortsList pathPorts()
  {
    return {
      BT::InputPort<std::string>(
        "robot_frame", std::string(""), "base_link's frame (empty: bt_navigator's robot_base_frame)"),
      BT::InputPort<std::string>(
        "global_frame", std::string(""), "The global costmap's frame (empty: bt_navigator's global_frame)"),
      BT::InputPort<double>("radius_m", 0.45, "Radius of every arc"),
      BT::InputPort<double>(
        "min_clearance_m", 0.01, "Closest the outline may come to the edge of lane + bay"),
      BT::InputPort<double>("front_m", 0.237, "Outline: base_link to the front"),
      BT::InputPort<double>("rear_m", 0.066, "Outline: base_link to the rear"),
      BT::InputPort<double>("half_width_m", 0.108, "Outline: half its width"),
      BT::InputPort<std::string>(
        "topic_name", std::string(""), "Also publish the whole path here (empty: no)"),
      BT::OutputPort<nav_msgs::msg::Path>("path", "First part (one direction)"),
      BT::OutputPort<nav_msgs::msg::Path>(
        "path_after_cusp", "Second part after the cusp (empty without one)"),
      BT::OutputPort<bool>("has_cusp", "The path has a second part"),
      BT::OutputPort<nav_msgs::msg::Path>(
        "global_path", "The whole path in the global costmap's frame (for IsPathValid)"),
    };
  }
  /// The path parameters of the ports.
  BayPathParams pathParams();
  /// The ports of the controller's check on the path (park_path_check.hpp) and of the costmap it
  /// looks at; the allowance's defaults differ between the way in and the way out.
  static BT::PortsList checkPorts(double offset_m, double heading_deg)
  {
    return {
      BT::InputPort<std::string>(
        "costmap_service", std::string("local_costmap/get_costmap"),
        "nav2_msgs/srv/GetCostmap of the costmap the controller checks against (the local one)"),
      BT::InputPort<int>("timeout_ms", 1000, "Longest wait for the costmap (as IsPathValid's)"),
      BT::InputPort<double>("footprint_padding_m", 0.05, "The costmaps' footprint_padding"),
      BT::InputPort<double>("lookahead_m", 0.20, "ParkPath's lookahead_dist"),
      BT::InputPort<double>(
        "allowance_offset_m", offset_m, "Tracking error the path keeps room for: beside it"),
      BT::InputPort<double>(
        "allowance_heading_deg", heading_deg, "Tracking error the path keeps room for: heading"),
    };
  }
  /// The controller's check on the costmap of the ports, for paths in `frame`; nullptr (error set)
  /// when the costmap cannot be read or placed. How old the costmap is, is not looked at.
  std::unique_ptr<ParkPathCheck> pathCheck(const std::string & frame, std::string & error);
  /// False (error set) when the check's costmap does not reach over the whole path.
  static bool checkCovers(const ParkPathCheck * check, const BayPathResult & r, std::string & error);

  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_;
  BT::NodeStatus fail(uint16_t code, const std::string & msg);
  BT::NodeStatus succeed();

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;

private:
  std::string map_path_;
  std::unique_ptr<LaneMapBays> map_;
  std::unique_ptr<CostmapReader> costmap_;   // made on first use
};

class BayGoal : public BayParkingBase
{
public:
  BayGoal(const std::string & name, const BT::NodeConfiguration & conf)
  : BayParkingBase(name, conf) {}
  BT::NodeStatus tick() override;

  static BT::PortsList providedPorts()
  {
    auto ports = commonPorts();
    ports.insert(BT::InputPort<geometry_msgs::msg::PoseStamped>(
        "goal", "The goal, in the lane map's frame (HoldGoalInFrame)"));
    ports.insert(BT::InputPort<double>(
        "handover_perpendicular_m", 1.00, "Hand-over pose: this far before a perpendicular bay"));
    ports.insert(BT::InputPort<double>(
        "handover_parallel_m", 0.90, "Hand-over pose: this far past a parallel bay's parked pose"));
    ports.insert(BT::OutputPort<geometry_msgs::msg::PoseStamped>(
        "lane_goal", "Where the lane part drives: the hand-over pose, or the goal itself"));
    ports.insert(BT::OutputPort<std::string>("bay_id", "The goal's bay; empty for a lane goal"));
    return ports;
  }

private:
  geometry_msgs::msg::PoseStamped last_goal_;
  bool logged_{false};
};

class BayParkingPath : public BayParkingBase
{
public:
  BayParkingPath(const std::string & name, const BT::NodeConfiguration & conf);
  BT::NodeStatus tick() override;

  static BT::PortsList providedPorts()
  {
    auto ports = commonPorts();
    auto path = pathPorts();
    ports.insert(path.begin(), path.end());
    // The allowance: ParkCheckParams says where it comes from.
    auto check = checkPorts(0.010, 3.0);
    ports.insert(check.begin(), check.end());
    ports.insert(BT::InputPort<std::string>("bay_id", "The bay (BayGoal)"));
    return ports;
  }
};

class BayExit : public BayParkingBase
{
public:
  BayExit(const std::string & name, const BT::NodeConfiguration & conf);
  BT::NodeStatus tick() override;

  static BT::PortsList providedPorts()
  {
    auto ports = commonPorts();
    auto path = pathPorts();
    ports.insert(path.begin(), path.end());
    // Backing out the rover runs wide to one side in every run, so the allowance is the largest
    // error seen, not a share of the cycles: in the six recorded ways out of A2 (2026-12-28, PX4 speed
    // and rate mode, simulator profile) the offset peaked at 23.7 to 26.4 mm and the heading error
    // reached 5.9 deg (artifacts/ai/open-tasks-sim/wp2e/exit_errors.txt); rounded up.
    // Not measured on the rover.
    auto check = checkPorts(0.030, 6.0);
    ports.insert(check.begin(), check.end());
    ports.insert(BT::InputPort<geometry_msgs::msg::PoseStamped>(
        "goal", "The goal, in the lane map's frame (HoldGoalInFrame)"));
    ports.insert(BT::InputPort<double>(
        "exit_perpendicular_m", 1.00,
        "Exit pose: this far before a perpendicular bay (BayGoal's hand-over distance)"));
    ports.insert(BT::InputPort<double>(
        "exit_parallel_m", 0.90,
        "Exit pose: this far past a parallel bay's parked pose (BayGoal's hand-over distance)"));
    ports.insert(BT::OutputPort<bool>("leave", "The rover stands in a bay the goal is not in"));
    ports.insert(BT::OutputPort<bool>("stay", "The rover stands in the bay the goal is in"));
    ports.insert(BT::OutputPort<std::string>("start_bay_id", "The bay the rover stands in, or empty"));
    ports.insert(BT::OutputPort<std::string>("bay_id", "With stay: that bay (else not written)"));
    ports.insert(BT::OutputPort<bool>(
        "uses_oncoming_lane", "The way out crosses the line to the oncoming lane"));
    ports.insert(BT::OutputPort<geometry_msgs::msg::PolygonStamped>(
        "oncoming_area", "Then: what has to be free of it (global costmap's frame)"));
    return ports;
  }
};

class OncomingLaneFree : public BT::ConditionNode
{
public:
  OncomingLaneFree(const std::string & name, const BT::NodeConfiguration & conf);
  BT::NodeStatus tick() override;

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<geometry_msgs::msg::PolygonStamped>("area", "BayExit's oncoming_area"),
      BT::InputPort<std::string>("bay_id", "The bay the rover leaves, for the message"),
      BT::InputPort<std::string>(
        "costmap_service", std::string("global_costmap/get_costmap"),
        "The global costmap's nav2_msgs/srv/GetCostmap"),
      BT::InputPort<int>("timeout_ms", 1000, "Longest wait for the costmap (as IsPathValid's)"),
      BT::OutputPort<uint16_t>("error_code_id", "94 not free or not known, 0 else"),
      BT::OutputPort<std::string>("error_msg", "Why, with the numbers"),
    };
  }

private:
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<CostmapReader> costmap_;
};

class BayPathBlocked : public BT::SyncActionNode
{
public:
  BayPathBlocked(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::SyncActionNode(name, conf) {}
  BT::NodeStatus tick() override;

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<std::string>("bay_id", "The bay"),
      BT::InputPort<bool>("leaving", false, "true: the way out of the bay, false: the way in"),
      BT::OutputPort<uint16_t>("error_code_id", "94"),
      BT::OutputPort<std::string>("error_msg", "Why"),
    };
  }
};

class ParkedInBay : public BayParkingBase
{
public:
  ParkedInBay(const std::string & name, const BT::NodeConfiguration & conf)
  : BayParkingBase(name, conf) {}
  BT::NodeStatus tick() override;

  static BT::PortsList providedPorts()
  {
    auto ports = commonPorts();
    ports.insert(BT::InputPort<std::string>("bay_id", "The bay (BayGoal)"));
    ports.insert(BT::InputPort<std::string>(
        "robot_frame", std::string(""), "base_link's frame (empty: bt_navigator's robot_base_frame)"));
    ports.insert(BT::InputPort<double>("perpendicular_along_m", "Limit along, perpendicular bay"));
    ports.insert(BT::InputPort<double>("perpendicular_across_m", "Limit across, perpendicular bay"));
    ports.insert(BT::InputPort<double>("perpendicular_yaw_deg", "Heading limit, perpendicular bay"));
    ports.insert(BT::InputPort<double>("parallel_along_m", "Limit along, parallel bay"));
    ports.insert(BT::InputPort<double>("parallel_across_m", "Limit across, parallel bay"));
    ports.insert(BT::InputPort<double>("parallel_yaw_deg", "Heading limit, parallel bay"));
    return ports;
  }
};

}  // namespace ackermann_nav2_bringup

#endif  // ACKERMANN_NAV2_BRINGUP__PLUGINS__BAY_PARKING_NODES_HPP_
