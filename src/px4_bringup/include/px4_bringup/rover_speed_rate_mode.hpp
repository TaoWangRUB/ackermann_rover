// Copyright 2026, Tao Wang. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <chrono>
#include <cmath>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <atomic>
#include <mutex>
#include <string>
#include <px4_bringup/speed_fall_limit.hpp>
#include <px4_ros2/components/mode.hpp>
#include <px4_ros2/control/setpoint_types/experimental/rover/speed_rate.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>

/**
 * @brief Rover Speed+Rate mode — maps cmd_vel to body speed and yaw rate.
 *
 * Subscribes to a configurable cmd_vel topic (default: "/cmd_vel").
 * Accepts both geometry_msgs/Twist and geometry_msgs/TwistStamped.
 *
 * Extracts:
 *   - linear.x  → speed_body_x [m/s]
 *   - angular.z → yaw_rate [rad/s] (sign-flipped: ROS CCW+ ENU → PX4 CW+ NED)
 *
 * Unlike Speed+Steering (which converts angular.z to a normalized geometric
 * steering command) and Speed+Attitude (which integrates angular.z into a
 * heading-hold setpoint), Speed+Rate forwards the rate directly to PX4's
 * inner-loop yaw-rate controller. Suitable for teleop where the operator
 * commands a turn-rate rather than a steering angle or a heading.
 *
 * Safety features:
 *   - Before any cmd_vel is received: sends zero setpoint (vehicle stays still).
 *   - After first cmd_vel received: if no message arrives within cmd_vel_timeout
 *     seconds, the setpoint is zeroed (vehicle stops).
 *   - On deactivation (mode switch / node shutdown), a zero setpoint is sent.
 *   - Optional max_yaw_rate clamp to bound the rate command.
 *   - Optional limit on how fast the speed setpoint falls (max_decel): a step to
 *     zero from race speed spins the simulated rover, so a faster fall reaches PX4
 *     as a ramp with the commanded curvature kept (px4_bringup/speed_fall_limit.hpp).
 *
 * Parameters:
 *   - cmd_vel_topic      (string, default: "/cmd_vel")  — topic name
 *   - use_stamped        (bool,   default: false)       — true = TwistStamped, false = Twist
 *   - max_yaw_rate       (double, default: 1.5)         — clamp |yaw_rate| [rad/s]
 *   - cmd_vel_timeout    (double, default: 2.0)         — watchdog timeout [s]
 *   - max_decel          (double, default: 0.0)         — limit on the fall of the speed
 *                          setpoint [m/s^2]; 0 (or negative) = off (the node sends what the
 *                          command says). The total the tyres are asked for, braking and
 *                          cornering together (a friction circle): sqrt(max_decel^2 - a_lat^2)
 *                          with a_lat = held curvature x setpoint^2, never below max_decel / 2.
 *                          6.0 on a straight, 5.2 in a bend driven at 3.0 m/s^2 sideways.
 *   - decel_clock_topic  (string, default: "")          — rosgraph_msgs/Clock topic whose
 *                          time steps the limit's time base; "" = the time step of
 *                          updateSetpoint (the node's clock). The simulator runs slower than
 *                          wall time and this node runs on wall time, so the simulator's
 *                          /clock is the vehicle's time there. Without a clock advance for
 *                          0.5 s the node's own step is used (the rover must still stop).
 */
class RoverSpeedRateMode : public px4_ros2::ModeBase
{
public:
  explicit RoverSpeedRateMode(rclcpp::Node & node)
  : ModeBase(node, Settings{"Rover Speed Rate"}.preventArming(false)),
    node_(node)
  {
    // See rover_manual_mode.hpp for rationale — disables the 4 s watchdog
    // so a queue-overflow burst (PX4#27271) does not crash the mode.
    disableWatchdogTimer();

    speed_rate_setpoint_ =
      std::make_shared<px4_ros2::RoverSpeedRateSetpointType>(*this);

    // ── Parameters ────────────────────────────────────────────────
    if (!node_.has_parameter("skip_message_compatibility_check")) {
      node_.declare_parameter("skip_message_compatibility_check", false);
    }
    if (node_.get_parameter("skip_message_compatibility_check").as_bool()) {
      setSkipMessageCompatibilityCheck();
    }

    if (!node_.has_parameter("cmd_vel_topic")) {
      node_.declare_parameter("cmd_vel_topic", std::string("/cmd_vel"));
    }
    const auto topic =
      node_.get_parameter("cmd_vel_topic").as_string();

    if (!node_.has_parameter("max_yaw_rate")) {
      node_.declare_parameter("max_yaw_rate", 1.5);
    }
    max_yaw_rate_ =
      static_cast<float>(node_.get_parameter("max_yaw_rate").as_double());

    if (!node_.has_parameter("cmd_vel_timeout")) {
      node_.declare_parameter("cmd_vel_timeout", 2.0);
    }
    cmd_vel_timeout_s_ =
      node_.get_parameter("cmd_vel_timeout").as_double();

    if (!node_.has_parameter("use_stamped")) {
      node_.declare_parameter("use_stamped", false);
    }
    const bool use_stamped =
      node_.get_parameter("use_stamped").as_bool();

    if (!node_.has_parameter("max_decel")) {
      node_.declare_parameter("max_decel", 0.0);
    }
    const double max_decel = node_.get_parameter("max_decel").as_double();
    if (max_decel < 0.0) {
      RCLCPP_WARN(node_.get_logger(), "max_decel must be positive; the limit is off");
    }
    fall_limit_ = px4_bringup::SpeedFallLimit(max_decel);

    if (!node_.has_parameter("decel_clock_topic")) {
      node_.declare_parameter("decel_clock_topic", std::string(""));
    }
    decel_clock_topic_ = node_.get_parameter("decel_clock_topic").as_string();
    if (!decel_clock_topic_.empty()) {
      clock_sub_ = node_.create_subscription<rosgraph_msgs::msg::Clock>(
        decel_clock_topic_, rclcpp::ClockQoS(),
        [this](const rosgraph_msgs::msg::Clock::SharedPtr msg) {
          clock_ns_.store(
            static_cast<int64_t>(msg->clock.sec) * 1000000000LL + msg->clock.nanosec);
        });
    }

    // ── Subscriber (one type per topic — DDS constraint) ─────────
    if (use_stamped) {
      cmd_vel_stamped_sub_ = node_.create_subscription<geometry_msgs::msg::TwistStamped>(
        topic, 10,
        [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
          handleTwist(msg->twist);
        });
    } else {
      cmd_vel_sub_ = node_.create_subscription<geometry_msgs::msg::Twist>(
        topic, 10,
        [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
          handleTwist(*msg);
        });
    }

    RCLCPP_INFO(
      node_.get_logger(),
      "RoverSpeedRateMode: subscribing to '%s' (%s), "
      "timeout=%.2f s, max_yaw_rate=%.2f rad/s, max_decel=%.2f m/s^2 (0 = off), "
      "decel_clock_topic='%s'",
      topic.c_str(), use_stamped ? "TwistStamped" : "Twist",
      cmd_vel_timeout_s_, static_cast<double>(max_yaw_rate_), max_decel,
      decel_clock_topic_.c_str());
  }

  void onActivate() override
  {
    RCLCPP_INFO(node_.get_logger(), "RoverSpeedRateMode activated");
    {
      std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
      last_cmd_vel_ = geometry_msgs::msg::Twist{};
      cmd_vel_received_ = false;
      cmd_vel_timed_out_ = false;
    }
    fall_limit_.reset();
    limit_active_ = false;
    time_base_ = px4_bringup::LimitTimeBase();
  }

  void onDeactivate() override
  {
    RCLCPP_INFO(node_.get_logger(), "RoverSpeedRateMode deactivated — sending zero setpoint");
    speed_rate_setpoint_->update(0.0f, 0.0f);
  }

  void updateSetpoint(float dt_s) override
  {
    // Time step of the limit: the clock topic's, where one is named (0 until two values are
    // known and while the clock stands; after 0.5 s without an advance the node's own step,
    // so that the setpoint always reaches zero), else the one the mode gets.
    double dt = static_cast<double>(dt_s);
    if (!decel_clock_topic_.empty()) {
      const bool was_fallback = time_base_.fallback();
      dt = time_base_.step(dt, clock_ns_.load());
      if (time_base_.fallback() && !was_fallback) {
        RCLCPP_WARN(
          node_.get_logger(),
          "no clock on %s for 0.5 s: the speed fall limit runs on the node's time",
          decel_clock_topic_.c_str());
      } else if (!time_base_.fallback() && was_fallback) {
        RCLCPP_INFO(
          node_.get_logger(), "clock on %s is back: the speed fall limit runs on it",
          decel_clock_topic_.c_str());
      }
    }

    geometry_msgs::msg::Twist cmd;
    bool received = false;
    bool timed_out = false;
    {
      std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
      received = cmd_vel_received_;
      if (received) {
        const double age = (node_.now() - last_cmd_vel_time_).seconds();
        timed_out = (age > cmd_vel_timeout_s_);
      }
      cmd = last_cmd_vel_;
    }

    // Before first cmd_vel: send zeros, wait quietly
    if (!received) {
      sendLimited(0.0, 0.0, dt);
      return;
    }

    // After first cmd_vel: apply timeout watchdog
    if (timed_out) {
      if (!cmd_vel_timed_out_) {
        RCLCPP_WARN(
          node_.get_logger(),
          "cmd_vel timeout (>%.2f s) — zeroing setpoint (vehicle will stop)",
          cmd_vel_timeout_s_);
        cmd_vel_timed_out_ = true;
      }
      sendLimited(0.0, 0.0, dt);
      return;
    }

    if (cmd_vel_timed_out_) {
      RCLCPP_INFO(node_.get_logger(), "cmd_vel resumed — restoring setpoint");
      cmd_vel_timed_out_ = false;
    }

    sendLimited(cmd.linear.x, cmd.angular.z, dt);
  }

private:
  /// Every setpoint goes through the fall limit; the yaw-rate clamp comes after it.
  void sendLimited(double v_cmd, double w_cmd, double dt)
  {
    const auto r = fall_limit_.update(v_cmd, w_cmd, dt);
    if (r.limited && !limit_active_) {
      limit_active_ = true;
      limit_stretch_s_ = 0.0;
      ++limit_stretches_;
      RCLCPP_INFO(
        node_.get_logger(),
        "speed fall limited: command %.2f m/s, setpoint %.2f m/s, max_decel %.2f m/s^2",
        v_cmd, r.speed, fall_limit_.maxDecel());
    } else if (!r.limited && limit_active_) {
      limit_active_ = false;
      RCLCPP_INFO(
        node_.get_logger(),
        "speed fall limit ended after %.2f s (limit time base), stretch %d so far",
        limit_stretch_s_, limit_stretches_);
    }
    if (limit_active_) {
      limit_stretch_s_ += std::clamp(dt, 0.0, 0.5);
    }

    // Forward speed in body x [m/s]
    const float speed_body_x = static_cast<float>(r.speed);

    // Yaw rate: ROS angular.z (CCW+ about Z-up, ENU) → PX4 (CW+ about Z-down, NED).
    // Negate before sending; clamp by max_yaw_rate as a safety bound.
    float yaw_rate_ned = -static_cast<float>(r.yaw_rate);
    if (max_yaw_rate_ > 0.0f) {
      yaw_rate_ned = std::clamp(yaw_rate_ned, -max_yaw_rate_, max_yaw_rate_);
    }

    speed_rate_setpoint_->update(speed_body_x, yaw_rate_ned);
  }

  /// Common handler for both Twist and TwistStamped messages
  void handleTwist(const geometry_msgs::msg::Twist & twist)
  {
    std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
    last_cmd_vel_ = twist;
    last_cmd_vel_time_ = node_.now();
    cmd_vel_received_ = true;
  }

  rclcpp::Node & node_;
  std::shared_ptr<px4_ros2::RoverSpeedRateSetpointType> speed_rate_setpoint_;

  // Subscriptions — only one is active depending on use_stamped param
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_stamped_sub_;

  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr clock_sub_;
  std::string decel_clock_topic_;
  std::atomic<int64_t> clock_ns_{-1};
  px4_bringup::LimitTimeBase time_base_;  // only updateSetpoint's thread

  px4_bringup::SpeedFallLimit fall_limit_;
  bool limit_active_{false};
  double limit_stretch_s_{0.0};
  int limit_stretches_{0};

  geometry_msgs::msg::Twist last_cmd_vel_;
  rclcpp::Time last_cmd_vel_time_{0, 0, RCL_ROS_TIME};
  std::mutex cmd_vel_mutex_;

  float max_yaw_rate_{1.5f};
  double cmd_vel_timeout_s_{2.0};
  bool cmd_vel_received_{false};
  bool cmd_vel_timed_out_{false};
};
