// NavigateToPose with the error message in the result.
//
// Nav2 1.3.11 (Jazzy) puts the lowest non-zero error code of bt_navigator's error_code_names into
// the NavigateToPose result but never fills its error_msg. This navigator is Nav2's own
// (nav2_bt_navigator::NavigateToPoseNavigator, behaviour unchanged) plus, when a goal ends: for
// each name in error_code_names that ends in "_code" whose blackboard value is the result's error
// code, the blackboard entry of the same name ending in "_msg" (course_position_error_code ->
// course_position_error_msg) becomes the result's error_msg. The "_msg" entries are cleared
// afterwards, as bt_navigator clears the codes. Later Nav2 versions do the same in bt_navigator
// itself (error_code_name_prefixes with "_error_code" / "_error_msg").
//
// It also puts its route_frame parameter (the route server's frame, which nav2_bringup.launch.py
// copies from the route server's parameters) on the blackboard as "route_frame", where the lane
// trees' HoldGoalInFrame reads it. No such parameter: no entry.
//
// Controller codes (100 to 107), a bridge for Nav2 1.3.x: the controller server there writes the
// reason (the exception's e.what()) into its log only, so no blackboard entry has it. With the
// parameter controller_error_from_rosout (default false) the navigator listens to /rosout, and
// when a goal fails with such a code and no text, the controller server's ERROR line that belongs
// to the code becomes the error_msg (controller_error_text.hpp says which line that is; lines are
// cleared at each goal). It waits for the line at most controller_error_wait_s. No line in that
// time: the result is the same as without the switch. Nav2 1.4 and later put the same text into
// the result themselves: delete this part and controller_error_text.* at that move.
// Off, there is no subscription and nothing waits. nav2_bringup.launch.py switches it on in
// simulator sessions only: not tested on the rover.
//
// Selected by nav2_bringup.launch.py for lane sessions only (route_graph set):
// bt_navigator navigate_to_pose.plugin = ackermann_nav2_bringup::NavigateToPoseWithErrorMsg.
#ifndef ACKERMANN_NAV2_BRINGUP__NAVIGATE_TO_POSE_WITH_ERROR_MSG_HPP_
#define ACKERMANN_NAV2_BRINGUP__NAVIGATE_TO_POSE_WITH_ERROR_MSG_HPP_

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "ackermann_nav2_bringup/controller_error_text.hpp"
#include "behaviortree_cpp/blackboard.h"
#include "nav2_bt_navigator/navigators/navigate_to_pose.hpp"
#include "rcl_interfaces/msg/log.hpp"

namespace ackermann_nav2_bringup
{

/// The blackboard's message for code (see the header comment); empty when there is none.
std::string errorMsgFromBlackboard(
  const BT::Blackboard & blackboard, const std::vector<std::string> & error_code_names,
  uint16_t code);

/// Empties the "_msg" entries that belong to error_code_names (only entries that exist).
void clearErrorMsgs(BT::Blackboard & blackboard, const std::vector<std::string> & error_code_names);

/// When code was written to the blackboard under one of error_code_names; empty when it is not there.
std::optional<std::chrono::steady_clock::time_point> errorCodeTime(
  const BT::Blackboard & blackboard, const std::vector<std::string> & error_code_names,
  uint16_t code);

class NavigateToPoseWithErrorMsg : public nav2_bt_navigator::NavigateToPoseNavigator
{
public:
  bool configure(
    rclcpp_lifecycle::LifecycleNode::WeakPtr node,
    std::shared_ptr<nav2_util::OdomSmoother> odom_smoother) override;

  bool cleanup() override;

protected:
  bool goalReceived(ActionT::Goal::ConstSharedPtr goal) override;

  void onPreempt(ActionT::Goal::ConstSharedPtr goal) override;

  void goalCompleted(
    typename ActionT::Result::SharedPtr result,
    const nav2_behavior_tree::BtStatus final_bt_status) override;

  /// Forgets the lines of earlier goals; a line counts from now on.
  void startListening();

  void onLog(const rcl_interfaces::msg::Log & log);

  /// The controller server's text for code, waiting at most controller_error_wait_; empty: none.
  std::string waitForControllerError(const BT::Blackboard & blackboard, uint16_t code);

  std::vector<std::string> error_code_names_;

  // controller_error_from_rosout; log_sub_ stays empty while it is off. The node's thread fills
  // log_lines_ while the goal's own thread runs the tree and waits.
  rclcpp::Subscription<rcl_interfaces::msg::Log>::SharedPtr log_sub_;
  std::string controller_logger_;
  std::chrono::nanoseconds controller_error_wait_{0};
  std::mutex log_mutex_;
  std::condition_variable log_arrived_;
  std::deque<LogLine> log_lines_;
  int64_t goal_start_ns_{0};
};

}  // namespace ackermann_nav2_bringup

#endif  // ACKERMANN_NAV2_BRINGUP__NAVIGATE_TO_POSE_WITH_ERROR_MSG_HPP_
