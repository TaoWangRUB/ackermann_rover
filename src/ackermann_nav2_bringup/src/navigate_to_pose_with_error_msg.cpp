#include "ackermann_nav2_bringup/navigate_to_pose_with_error_msg.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "pluginlib/class_list_macros.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"

namespace ackermann_nav2_bringup
{

namespace
{

/// "x_error_code" -> "x_error_msg"; empty for a name that does not end in "_code".
std::string msgKey(const std::string & code_key)
{
  const std::string suffix = "_code";
  if (code_key.size() <= suffix.size() ||
    code_key.compare(code_key.size() - suffix.size(), suffix.size(), suffix) != 0)
  {
    return std::string();
  }
  return code_key.substr(0, code_key.size() - suffix.size()) + "_msg";
}

/// The controller server's node name; its logger has the same name (behind the namespace).
const char kControllerServer[] = "controller_server";

/// /rosout as it came in two recorded sessions: at most 119 lines in one second from all nodes.
constexpr std::size_t kLogQueue = 200;

/// The longest wait controller_error_wait_s can ask for: the goal's result is held back meanwhile.
constexpr double kMaxWaitS = 1.0;

/// System time in ns, the clock the loggers stamp with (the node's clock may be simulated time).
int64_t systemTimeNs()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
}

}  // namespace

std::string errorMsgFromBlackboard(
  const BT::Blackboard & blackboard, const std::vector<std::string> & error_code_names,
  uint16_t code)
{
  if (code == 0) {
    return std::string();
  }
  for (const auto & name : error_code_names) {
    const std::string key = msgKey(name);
    if (key.empty()) {
      continue;
    }
    try {
      int value = 0;
      if (!blackboard.get<int>(name, value) || value != static_cast<int>(code)) {
        continue;
      }
      std::string msg;
      if (blackboard.get<std::string>(key, msg) && !msg.empty()) {
        return msg;
      }
    } catch (const std::exception &) {
      // An entry of another type: not ours.
    }
  }
  return std::string();
}

void clearErrorMsgs(BT::Blackboard & blackboard, const std::vector<std::string> & error_code_names)
{
  for (const auto & name : error_code_names) {
    const std::string key = msgKey(name);
    if (!key.empty() && blackboard.getEntry(key)) {
      try {
        blackboard.set<std::string>(key, std::string());
      } catch (const std::exception &) {
      }
    }
  }
}

std::optional<std::chrono::steady_clock::time_point> errorCodeTime(
  const BT::Blackboard & blackboard, const std::vector<std::string> & error_code_names,
  uint16_t code)
{
  for (const auto & name : error_code_names) {
    try {
      int value = 0;
      const auto stamp = blackboard.getStamped<int>(name, value);
      if (stamp && value == static_cast<int>(code)) {
        return std::chrono::steady_clock::time_point(
          std::chrono::duration_cast<std::chrono::steady_clock::duration>(stamp->time));
      }
    } catch (const std::exception &) {
      // Not written yet, or an entry of another type: not ours.
    }
  }
  return std::nullopt;
}

bool NavigateToPoseWithErrorMsg::configure(
  rclcpp_lifecycle::LifecycleNode::WeakPtr node,
  std::shared_ptr<nav2_util::OdomSmoother> odom_smoother)
{
  std::string route_frame;
  if (auto n = node.lock()) {
    // Declared by bt_navigator's action server before this runs.
    if (n->has_parameter("error_code_names")) {
      error_code_names_ = n->get_parameter("error_code_names").as_string_array();
    }
    if (!n->has_parameter("route_frame")) {
      n->declare_parameter("route_frame", std::string());
    }
    route_frame = n->get_parameter("route_frame").as_string();
    if (!n->has_parameter("controller_error_from_rosout")) {
      n->declare_parameter("controller_error_from_rosout", false);
    }
    // 0.2 s: the recorded goals had 21 to 30 ms between the line and the end of the goal, so the
    // line has normally arrived already; the rest is room for a loaded computer.
    // Any type may be set: "1" in a yaml file is an integer, and one second all the same.
    if (!n->has_parameter("controller_error_wait_s")) {
      rcl_interfaces::msg::ParameterDescriptor any_type;
      any_type.dynamic_typing = true;
      n->declare_parameter("controller_error_wait_s", rclcpp::ParameterValue(0.2), any_type);
    }
    if (n->get_parameter("controller_error_from_rosout").as_bool()) {
      const auto wait = n->get_parameter("controller_error_wait_s");
      const double wait_s = wait.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER ?
        static_cast<double>(wait.as_int()) : wait.as_double();
      controller_error_wait_ = std::chrono::nanoseconds(static_cast<int64_t>(
          (std::isfinite(wait_s) ? std::clamp(wait_s, 0.0, kMaxWaitS) : 0.0) * 1e9));
      // Our logger is "bt_navigator" or, in a namespace, "<namespace>.bt_navigator": the
      // controller server beside us has the same namespace.
      controller_logger_ = n->get_logger().get_name();
      const std::string own = n->get_name();
      controller_logger_.replace(controller_logger_.size() - own.size(), own.size(),
        kControllerServer);
      // Volatile (the publishers keep old lines for late listeners): nothing from before.
      log_sub_ = n->create_subscription<rcl_interfaces::msg::Log>(
        "/rosout", rclcpp::QoS(kLogQueue).reliable().durability_volatile(),
        [this](const rcl_interfaces::msg::Log & log) {onLog(log);});
      RCLCPP_INFO(
        logger_, "controller_error_from_rosout: a goal that fails with a controller code gets the "
        "reason %s logged (waiting at most %.2f s for it)", controller_logger_.c_str(),
        std::chrono::duration<double>(controller_error_wait_).count());
    }
  }
  const bool ok = nav2_bt_navigator::NavigateToPoseNavigator::configure(node, odom_smoother);
  // The blackboard exists by now and is the one every tree of this navigator is created with.
  if (!route_frame.empty() && bt_action_server_) {
    bt_action_server_->getBlackboard()->set<std::string>("route_frame", route_frame);
  }
  return ok;
}

bool NavigateToPoseWithErrorMsg::cleanup()
{
  log_sub_.reset();
  return nav2_bt_navigator::NavigateToPoseNavigator::cleanup();
}

bool NavigateToPoseWithErrorMsg::goalReceived(ActionT::Goal::ConstSharedPtr goal)
{
  startListening();
  return nav2_bt_navigator::NavigateToPoseNavigator::goalReceived(goal);
}

void NavigateToPoseWithErrorMsg::onPreempt(ActionT::Goal::ConstSharedPtr goal)
{
  nav2_bt_navigator::NavigateToPoseNavigator::onPreempt(goal);
  // Refused (another tree): the goal before it goes on, and so do its lines.
  if (log_sub_ && bt_action_server_->getCurrentGoal() == goal) {
    startListening();
  }
}

void NavigateToPoseWithErrorMsg::startListening()
{
  if (!log_sub_) {
    return;
  }
  std::lock_guard<std::mutex> lock(log_mutex_);
  log_lines_.clear();
  goal_start_ns_ = systemTimeNs();
}

void NavigateToPoseWithErrorMsg::onLog(const rcl_interfaces::msg::Log & log)
{
  const bool error = log.level == rcl_interfaces::msg::Log::ERROR;
  if (log.name != controller_logger_ || (!error && log.level != rcl_interfaces::msg::Log::WARN)) {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(log_mutex_);
    keepLogLine(
      log_lines_, LogLine{static_cast<int64_t>(log.stamp.sec) * 1000000000 + log.stamp.nanosec,
        error ? LogSeverity::kError : LogSeverity::kWarn, log.name, log.msg});
  }
  log_arrived_.notify_all();
}

std::string NavigateToPoseWithErrorMsg::waitForControllerError(
  const BT::Blackboard & blackboard, uint16_t code)
{
  const auto code_time = errorCodeTime(blackboard, error_code_names_, code);
  if (!code_time) {
    return std::string();
  }
  // The blackboard stamps with the steady clock, the loggers with the system clock.
  const auto start = std::chrono::steady_clock::now();
  const int64_t code_set_ns = systemTimeNs() -
    std::chrono::duration_cast<std::chrono::nanoseconds>(start - *code_time).count();
  std::string text;
  std::unique_lock<std::mutex> lock(log_mutex_);
  log_arrived_.wait_until(
    lock, start + controller_error_wait_, [&]() {
      text = controllerErrorText(
        log_lines_, controller_logger_, code, goal_start_ns_, code_set_ns);
      return !text.empty();
    });
  lock.unlock();
  const double waited_ms =
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
  if (text.empty()) {
    RCLCPP_WARN(
      logger_, "No line of %s on /rosout for error code %d (waited %.1f ms): the result has no "
      "error_msg", controller_logger_.c_str(), static_cast<int>(code), waited_ms);
  } else {
    RCLCPP_INFO(
      logger_, "Error code %d with the reason from /rosout after a wait of %.1f ms",
      static_cast<int>(code), waited_ms);
  }
  return text;
}

void NavigateToPoseWithErrorMsg::goalCompleted(
  typename ActionT::Result::SharedPtr result,
  const nav2_behavior_tree::BtStatus final_bt_status)
{
  nav2_bt_navigator::NavigateToPoseNavigator::goalCompleted(result, final_bt_status);
  auto blackboard = bt_action_server_->getBlackboard();
  if (!blackboard) {
    return;
  }
  if (result && result->error_msg.empty()) {
    result->error_msg = errorMsgFromBlackboard(*blackboard, error_code_names_, result->error_code);
    if (log_sub_ && result->error_msg.empty() && isControllerCode(result->error_code) &&
      final_bt_status == nav2_behavior_tree::BtStatus::FAILED)
    {
      result->error_msg = waitForControllerError(*blackboard, result->error_code);
    }
  }
  clearErrorMsgs(*blackboard, error_code_names_);
}

}  // namespace ackermann_nav2_bringup

PLUGINLIB_EXPORT_CLASS(ackermann_nav2_bringup::NavigateToPoseWithErrorMsg, nav2_core::NavigatorBase)
