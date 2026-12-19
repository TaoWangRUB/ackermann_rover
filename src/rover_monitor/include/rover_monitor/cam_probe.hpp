#pragma once

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialized_message.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <rover_monitor/msg/cam_status.hpp>

#include <chrono>
#include <deque>
#include <string>

namespace rover_monitor
{

class CamProbe : public rclcpp::Node
{
public:
  explicit CamProbe(const rclcpp::NodeOptions & options);

private:
  void on_status_timer();
  void on_stream_sample(const rclcpp::Time & now);
  void on_color_image(sensor_msgs::msg::Image::ConstSharedPtr msg);
  void on_depth_image(sensor_msgs::msg::Image::ConstSharedPtr msg);
  void on_imu_check();
  void on_odom(nav_msgs::msg::Odometry::ConstSharedPtr msg);
  void publish_status();

  // Publishers
  rclcpp::Publisher<rover_monitor::msg::CamStatus>::SharedPtr pub_;

  // Timers
  rclcpp::TimerBase::SharedPtr status_timer_;
  // 1 Hz IMU liveness check: takes at most one message from imu_sub_ (see
  // on_imu_check), instead of a callback per message at 200 Hz.
  rclcpp::TimerBase::SharedPtr imu_check_timer_;

  // Subscribers
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr color_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  // Keep-last-1 IMU subscription in imu_take_group_, a callback group no
  // executor runs: its callback never fires, on_imu_check() takes from it.
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;

  // Callback group
  rclcpp::CallbackGroup::SharedPtr cb_group_;
  // Not added to any executor (see imu_sub_).
  rclcpp::CallbackGroup::SharedPtr imu_take_group_;

  // Frame delta tracking
  rclcpp::Time last_stream_stamp_;
  rclcpp::Time last_color_stamp_;
  rclcpp::Time last_depth_stamp_;
  rclcpp::Time last_odom_stamp_;
  float frame_delta_ms_{0.0f};
  bool first_stream_sample_{true};
  std::deque<rclcpp::Time> stream_timestamps_;

  // Depth FPS rolling average (1-second window)
  std::deque<rclcpp::Time> depth_timestamps_;

  // Depth quality sampling
  int depth_frame_count_{0};
  int depth_quality_sample_interval_{10};
  float depth_quality_sampled_{1.0f};

  // IMU liveness by message arrival (on_imu_check). Steady clock, like the
  // brightness sample and the 1 Hz wall timer that checks: ROS time stands
  // still or runs slow under use_sim_time.
  std::string imu_topic_;
  rclcpp::SerializedMessage imu_take_buffer_;
  std::chrono::steady_clock::time_point last_imu_stamp_{};   // earliest arrival of the newest message
  std::chrono::steady_clock::time_point last_imu_check_{};   // the previous on_imu_check()
  bool imu_delivered_once_{false};  // a message arrived since the probe started
  bool imu_active_{false};
  int imu_timeout_ms_{2000};

  // Colour image brightness (see image_brightness.hpp): the light meter of
  // the readiness verdict. Sampled from a frame at most once per period and
  // reported while that sample is recent; -1 otherwise. A steady clock,
  // because ROS time stands still or jumps under use_sim_time.
  float brightness_{-1.0f};
  bool brightness_sampled_{false};
  std::chrono::steady_clock::time_point brightness_time_{};
  int brightness_period_ms_{500};
  int brightness_max_age_ms_{3000};
  int brightness_pixel_stride_{16};

  // Device state
  bool connected_{false};
  bool stream_required_{true};
  bool odom_active_{false};
  std::string camera_id_{"realsense"};

  // Thresholds
  float frame_stutter_threshold_ms_{99.0f};
  int stream_fallback_timeout_ms_{500};
  int odom_timeout_ms_{500};
};

}  // namespace rover_monitor
