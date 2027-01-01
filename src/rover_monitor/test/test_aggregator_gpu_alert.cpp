// The GPU temperature alert through the whole Aggregator node: a computer
// status on /monitor/jetson in, the alerts of /monitor/health out.
//
// The process keeps off the real rover's ROS domain 0 (the dev container's)
// before rclcpp::init, as test_cam_probe_imu.cpp does: the harness's domain
// when it set one other than 0, else 64, with localhost discovery.

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <unistd.h>

#include <rclcpp/rclcpp.hpp>

#include "rover_monitor/aggregator.hpp"
#include "rover_monitor/msg/jetson_status.hpp"
#include "rover_monitor/msg/px4_status.hpp"
#include "rover_monitor/msg/rover_health.hpp"
#include "rover_monitor/readiness.hpp"

using namespace std::chrono_literals;
using rover_monitor::msg::JetsonStatus;
using rover_monitor::msg::Px4Status;
using rover_monitor::msg::RoverHealth;

namespace
{

constexpr char kFallbackDomain[] = "64";

// The health line the aggregator makes of this GPU temperature, with everything
// else that raises an alert in order (no camera and no transform raise none).
std::optional<RoverHealth> health_at(float temp_gpu_c)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      {"aggregator.publish_rate_hz", 10.0},
      {"alerts.jetson_gpu_temp_error_c", 83.0},
      {"readiness.supervisor_state_file",
        "/tmp/rover_monitor_test_gpu_alert_" + std::to_string(::getpid()) + "/none.state"},
    });
  auto aggregator = std::make_shared<rover_monitor::Aggregator>(options);
  auto probe = std::make_shared<rclcpp::Node>("fake_probes");
  auto jetson_pub = probe->create_publisher<JetsonStatus>("/monitor/jetson", 1);
  auto px4_pub = probe->create_publisher<Px4Status>("/monitor/px4", 1);
  std::optional<RoverHealth> merged;
  auto health_sub = probe->create_subscription<RoverHealth>(
    "/monitor/health", 10,
    [&merged](RoverHealth::ConstSharedPtr msg) {
      // Only a line made from both fake statuses, not from a stale placeholder.
      if (msg->jetson.temp_gpu_c > 0.0f && msg->px4.battery_remaining_pct > 0.0f) {
        merged = *msg;
      }
    });

  JetsonStatus jetson;
  jetson.temp_cpu_c = 50.0f;
  jetson.temp_gpu_c = temp_gpu_c;
  jetson.disk_free_gb = 50.0f;
  Px4Status px4;
  px4.battery_remaining_pct = 90.0f;

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(aggregator);
  executor.add_node(probe);
  const auto end = std::chrono::steady_clock::now() + 10s;
  while (!merged && std::chrono::steady_clock::now() < end) {
    jetson_pub->publish(jetson);
    px4_pub->publish(px4);
    // All that is ready, not one callback: the statuses would starve the rest.
    executor.spin_some();
    std::this_thread::sleep_for(20ms);
  }
  return merged;
}

bool computer_hot_item(const RoverHealth & health)
{
  const auto & items = health.readiness.items;
  return std::any_of(
    items.begin(), items.end(), [](const auto & item) {
      return item.code == rover_monitor::readiness::kCodeComputerHot;
    });
}

}  // namespace

TEST(AggregatorGpuAlert, AboveTheLimitIsAnErrorAlert)
{
  const auto health = health_at(84.0f);
  ASSERT_TRUE(health.has_value()) << "no health line with the fake statuses";
  EXPECT_EQ(health->active_alerts, std::vector<std::string>{"JETSON_GPU_HOT"});
  EXPECT_EQ(health->overall_health, "ERROR");
  EXPECT_TRUE(computer_hot_item(*health));
}

TEST(AggregatorGpuAlert, BelowTheLimitIsNone)
{
  const auto health = health_at(82.0f);
  ASSERT_TRUE(health.has_value()) << "no health line with the fake statuses";
  EXPECT_EQ(health->active_alerts, std::vector<std::string>{});
  EXPECT_EQ(health->overall_health, "OK");
  EXPECT_FALSE(computer_hot_item(*health));
}

int main(int argc, char ** argv)
{
  const char * domain = std::getenv("ROS_DOMAIN_ID");
  if (domain == nullptr || std::atoi(domain) <= 0) {
    ::setenv("ROS_DOMAIN_ID", kFallbackDomain, 1);
  }
  ::setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST", 1);
  ::setenv("ROS_STATIC_PEERS", "", 1);
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
