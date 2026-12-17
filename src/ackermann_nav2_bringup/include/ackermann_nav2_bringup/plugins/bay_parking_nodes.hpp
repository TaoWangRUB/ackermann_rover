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
// ParkedInBay    SUCCESS when the rover's pose is within the bay kind's limits of the parked
//                pose (along, across, heading); FAILURE (error 95) with the numbers otherwise.
#ifndef ACKERMANN_NAV2_BRINGUP__PLUGINS__BAY_PARKING_NODES_HPP_
#define ACKERMANN_NAV2_BRINGUP__PLUGINS__BAY_PARKING_NODES_HPP_

#include <memory>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"

#include "ackermann_nav2_bringup/bay_parking.hpp"

namespace ackermann_nav2_bringup
{

/// Error codes of bay parking (below 100: no Nav2 action uses them; 91-93 are the course
/// position guard's).
constexpr uint16_t kBayNoPath = 94;      ///< no path into the bay (or no lane map, no hand-over)
constexpr uint16_t kBayNotParked = 95;   ///< the rover stopped outside the bay's limits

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
  BT::NodeStatus fail(uint16_t code, const std::string & msg);
  BT::NodeStatus succeed();

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;

private:
  std::string map_path_;
  std::unique_ptr<LaneMapBays> map_;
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
    ports.insert(BT::InputPort<std::string>("bay_id", "The bay (BayGoal)"));
    ports.insert(BT::InputPort<std::string>(
        "robot_frame", std::string(""), "base_link's frame (empty: bt_navigator's robot_base_frame)"));
    ports.insert(BT::InputPort<double>("radius_m", 0.45, "Radius of every arc"));
    ports.insert(BT::InputPort<double>(
        "min_clearance_m", 0.01, "Closest the outline may come to the edge of lane + bay"));
    ports.insert(BT::InputPort<double>("front_m", 0.237, "Outline: base_link to the front"));
    ports.insert(BT::InputPort<double>("rear_m", 0.066, "Outline: base_link to the rear"));
    ports.insert(BT::InputPort<double>("half_width_m", 0.108, "Outline: half its width"));
    ports.insert(BT::InputPort<std::string>(
        "topic_name", std::string(""), "Also publish the whole path here (empty: no)"));
    ports.insert(BT::OutputPort<nav_msgs::msg::Path>("path", "First part (one direction)"));
    ports.insert(BT::OutputPort<nav_msgs::msg::Path>(
        "path_after_cusp", "Second part after the cusp (empty without one)"));
    ports.insert(BT::OutputPort<bool>("has_cusp", "The path has a second part"));
    return ports;
  }

private:
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_;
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
