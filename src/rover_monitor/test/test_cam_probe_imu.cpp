// Tests of the camera probe's IMU liveness on a real ROS graph (CamProbe and
// Aggregator nodes, publishers standing in for the camera drivers).
//
// The defect they pin: the probe counted a publisher on the IMU topic as
// "IMU active". On 2026-12-18 the Nano's T265 driver stopped sending (node
// alive, publishers present) for 16 h, and the monitor kept reporting the
// T265's IMU as active, so the readiness strip said "lost track" instead of
// "does not answer" and the supervisor's "no IMU data" row never fired.
//
// The process keeps off the real rover's ROS domain 0 (the dev container's)
// before rclcpp::init (main below): the harness's domain when it set one
// other than 0 (AGENTS.md: 75), else 64, which no script uses by default (the
// simulator tools use 71-79, 88 and 91: a session there would cross-talk).
// Localhost discovery and no static peers either way.

#include <gtest/gtest.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <optional>
#include <string>
#include <thread>

#include <unistd.h>

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "rover_monitor/aggregator.hpp"
#include "rover_monitor/cam_probe.hpp"
#include "rover_monitor/msg/cam_status.hpp"
#include "rover_monitor/msg/rover_health.hpp"
#include "rover_monitor/readiness.hpp"

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using rover_monitor::msg::CamStatus;
using rover_monitor::msg::RoverHealth;

namespace
{

constexpr char kFallbackDomain[] = "64";

double ms_since(Clock::time_point t)
{
  return std::chrono::duration<double, std::milli>(Clock::now() - t).count();
}

// Stands in for a camera driver: publishers that stay alive whether or not
// they send, which is what the T265 driver did on 2026-12-18.
class FakeDriver : public rclcpp::Node
{
public:
  FakeDriver(const std::string & ns, const std::string & imu_topic,
    const std::string & odom_topic, const std::string & color_topic)
  : Node("fake_driver", ns)
  {
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>(imu_topic, rclcpp::SensorDataQoS());
    if (!odom_topic.empty()) {
      odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(odom_topic, rclcpp::SensorDataQoS());
    }
    if (!color_topic.empty()) {
      color_pub_ = create_publisher<sensor_msgs::msg::Image>(color_topic, rclcpp::SensorDataQoS());
    }
    // 100 Hz IMU and odometry, a colour frame every 5th tick (20 Hz).
    timer_ = create_wall_timer(10ms, [this]() {
          if (send_imu) {
            imu_pub_->publish(sensor_msgs::msg::Imu());
            last_imu_sent = Clock::now();
          }
          if (send_odom && odom_pub_) {
            odom_pub_->publish(nav_msgs::msg::Odometry());
          }
          if (send_color && color_pub_ && (tick_++ % 5) == 0) {
            sensor_msgs::msg::Image img;
            img.width = 4;
            img.height = 4;
            img.encoding = "rgb8";
            img.step = 12;
            img.data.assign(48, 128);
            color_pub_->publish(img);
          }
        });
  }

  bool send_imu{false};
  bool send_odom{false};
  bool send_color{false};
  Clock::time_point last_imu_sent{};

  size_t imu_publishers() const {return count_publishers(imu_pub_->get_topic_name());}

private:
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr color_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  unsigned tick_{0};
};

// Records what the monitor publishes.
class Listener : public rclcpp::Node
{
public:
  explicit Listener(const std::string & camera_id)
  : Node("monitor_listener"), camera_id_(camera_id)
  {
    cam_sub_ = create_subscription<CamStatus>(
      "/monitor/cam", rclcpp::QoS(50),
      [this](CamStatus::ConstSharedPtr msg) {
        if (msg->camera_id != camera_id_) {
          return;
        }
        last_cam = *msg;
        ++cam_count;
        if (msg->error_code == 4) {
          ++error4_count;
        }
        if (msg->imu_active) {
          ++imu_true_count;
        } else {
          ++imu_false_count;
        }
      });
    health_sub_ = create_subscription<RoverHealth>(
      "/monitor/health", rclcpp::QoS(10),
      [this](RoverHealth::ConstSharedPtr msg) {last_health = *msg;});
  }

  void reset_counts() {cam_count = error4_count = imu_true_count = imu_false_count = 0;}

  // The tracking camera's readiness item, if the last health line has one.
  std::optional<rover_monitor::msg::ReadinessItem> tracking_item() const
  {
    if (!last_health) {return std::nullopt;}
    for (const auto & item : last_health->readiness.items) {
      if (item.code == rover_monitor::readiness::kCodeTrackingCamera) {
        return item;
      }
    }
    return std::nullopt;
  }

  std::optional<CamStatus> last_cam;
  std::optional<RoverHealth> last_health;
  int cam_count{0};
  int error4_count{0};
  int imu_true_count{0};
  int imu_false_count{0};

private:
  std::string camera_id_;
  rclcpp::Subscription<CamStatus>::SharedPtr cam_sub_;
  rclcpp::Subscription<RoverHealth>::SharedPtr health_sub_;
};

class CamProbeImu : public ::testing::Test
{
protected:
  void add(const rclcpp::Node::SharedPtr & node) {executor_.add_node(node);}

  // Spins until pred() holds or the timeout passes; true if it held.
  template<typename Pred>
  bool spin_until(Pred pred, std::chrono::milliseconds timeout)
  {
    const auto end = Clock::now() + timeout;
    while (Clock::now() < end) {
      executor_.spin_once(5ms);
      if (pred()) {
        return true;
      }
    }
    return pred();
  }

  void spin_for(std::chrono::milliseconds d) {spin_until([] {return false;}, d);}

  rclcpp::executors::SingleThreadedExecutor executor_;
};

rclcpp::NodeOptions probe_options(
  const std::string & camera_id, const std::string & ns, bool with_odom, bool stream_required)
{
  rclcpp::NodeOptions opts;
  opts.parameter_overrides({
      {"probes.cam.camera_id", camera_id},
      {"probes.cam.color_topic", ns + "/color"},
      {"probes.cam.depth_topic", std::string("")},
      {"probes.cam.imu_topic", ns + "/imu"},
      {"probes.cam.odom_topic", with_odom ? ns + "/odom" : std::string("")},
      {"probes.cam.stream_required", stream_required},
      {"probes.cam.publish_rate_hz", 2.0},
      // imu_timeout_ms: the declared default, which the tests read back.
    });
  return opts;
}

}  // namespace

// The 2026-12-18 defect: the IMU publisher stays, the messages stop.
TEST_F(CamProbeImu, SilentPublisherTurnsImuInactiveAndBack)
{
  const std::string ns = "/test_silent/t265";
  auto driver = std::make_shared<FakeDriver>("test_silent", ns + "/imu", "", "");
  auto probe = std::make_shared<rover_monitor::CamProbe>(
    probe_options("t265", ns, /*with_odom=*/ false, /*stream_required=*/ false));
  auto listener = std::make_shared<Listener>("t265");
  add(driver);
  add(probe);
  add(listener);

  const int64_t timeout_ms = probe->get_parameter("probes.cam.imu_timeout_ms").as_int();
  EXPECT_EQ(timeout_ms, 2500);

  driver->send_imu = true;
  ASSERT_TRUE(spin_until(
      [&] {return listener->last_cam && listener->last_cam->imu_active;}, 4000ms))
    << "imu_active never turned true while the IMU sent at 100 Hz";

  // Steady sending: the flag holds for several checks without flickering.
  listener->reset_counts();
  spin_for(3500ms);
  EXPECT_GT(listener->imu_true_count, 0);
  EXPECT_EQ(listener->imu_false_count, 0) << "imu_active flickered while the IMU sent";

  // Silence, publisher alive.
  driver->send_imu = false;
  spin_for(20ms);  // let the timer tick that may still be running finish
  const auto stopped = driver->last_imu_sent;
  ASSERT_TRUE(spin_until(
      [&] {return listener->last_cam && !listener->last_cam->imu_active;},
      std::chrono::milliseconds(timeout_ms + 3000)))
    << "imu_active stayed true with a publisher that sends nothing";
  const double off_ms = ms_since(stopped);
  std::printf("[measured] silent -> imu_active false after %.0f ms (bound %ld ms)\n",
    off_ms, static_cast<long>(timeout_ms + 1000));
  EXPECT_LE(off_ms, static_cast<double>(timeout_ms + 1000));
  EXPECT_GT(driver->imu_publishers(), 0u) << "the publisher must still exist";
  // A delivered-then-silent IMU is "IMU stream lost"; nothing else is wrong
  // with this probe (stream not required, no odometry topic), but with the
  // IMU silent it has no sign of life either: disconnected outranks code 4.
  EXPECT_FALSE(listener->last_cam->connected);

  // Messages resume.
  driver->send_imu = true;
  const auto resumed = Clock::now();
  ASSERT_TRUE(spin_until(
      [&] {return listener->last_cam && listener->last_cam->imu_active;}, 4000ms))
    << "imu_active did not come back when the IMU sent again";
  const double on_ms = ms_since(resumed);
  std::printf("[measured] resumed -> imu_active true after %.0f ms (bound 2000 ms)\n", on_ms);
  EXPECT_LE(on_ms, 2000.0);
}

// Error 4 needs an IMU that delivered: with the colour stream keeping the
// camera connected, a silent IMU after delivery is code 4.
TEST_F(CamProbeImu, LostImuOnConnectedCameraIsErrorFour)
{
  const std::string ns = "/test_lost/d435i";
  auto driver = std::make_shared<FakeDriver>("test_lost", ns + "/imu", "", ns + "/color");
  auto probe = std::make_shared<rover_monitor::CamProbe>(
    probe_options("d435i", ns, /*with_odom=*/ false, /*stream_required=*/ true));
  auto listener = std::make_shared<Listener>("d435i");
  add(driver);
  add(probe);
  add(listener);

  driver->send_color = true;
  driver->send_imu = true;
  ASSERT_TRUE(spin_until(
      [&] {return listener->last_cam && listener->last_cam->imu_active;}, 4000ms));
  driver->send_imu = false;
  ASSERT_TRUE(spin_until(
      [&] {return listener->last_cam && !listener->last_cam->imu_active;}, 5000ms));
  // The next periodic status carries the code (frame stutter, code 2, would
  // outrank it under load; wait for a status without it).
  ASSERT_TRUE(spin_until(
      [&] {
        return listener->last_cam && listener->last_cam->error_code != 2 &&
        !listener->last_cam->imu_active;
      }, 3000ms));
  EXPECT_TRUE(listener->last_cam->connected);
  EXPECT_EQ(listener->last_cam->error_code, 4);
  EXPECT_EQ(listener->last_cam->error_msg, "IMU stream lost");
}

// A camera without IMU (the Nano's D435): the topic has a publisher that
// never sends. Not active, and not an error.
TEST_F(CamProbeImu, PublisherThatNeverSendsIsInactiveWithoutError)
{
  const std::string ns = "/test_noimu/d435";
  auto driver = std::make_shared<FakeDriver>("test_noimu", ns + "/imu", "", ns + "/color");
  auto probe = std::make_shared<rover_monitor::CamProbe>(
    probe_options("d435", ns, /*with_odom=*/ false, /*stream_required=*/ true));
  auto listener = std::make_shared<Listener>("d435");
  add(driver);
  add(probe);
  add(listener);

  driver->send_color = true;  // the camera itself works
  const int64_t timeout_ms = probe->get_parameter("probes.cam.imu_timeout_ms").as_int();
  spin_for(std::chrono::milliseconds(timeout_ms + 3000));

  ASSERT_TRUE(listener->last_cam.has_value());
  EXPECT_GT(driver->imu_publishers(), 0u) << "the IMU topic must have a publisher";
  EXPECT_GT(listener->cam_count, 4);
  EXPECT_EQ(listener->imu_true_count, 0);
  EXPECT_FALSE(listener->last_cam->imu_active);
  EXPECT_EQ(listener->error4_count, 0) << "a camera without IMU raised IMU stream lost";
  EXPECT_TRUE(listener->last_cam->connected);
}

// Readiness from the whole chain (CamProbe -> Aggregator): a tracking camera
// whose publishers stay but send nothing "does not answer", both when it
// never delivered since the start and when it stops after delivering.
TEST_F(CamProbeImu, SilentTrackingCameraDoesNotAnswer)
{
  const std::string ns = "/test_ready/t265";
  auto driver = std::make_shared<FakeDriver>("test_ready", ns + "/imu", ns + "/odom", "");
  auto probe = std::make_shared<rover_monitor::CamProbe>(
    probe_options("t265", ns, /*with_odom=*/ true, /*stream_required=*/ false));

  rclcpp::NodeOptions agg_opts;
  const std::string no_state_file =
    "/tmp/rover_monitor_test_cam_probe_imu_" + std::to_string(::getpid()) + "/none.state";
  agg_opts.parameter_overrides({
      {"readiness.tracking_camera_id", std::string("t265")},
      {"readiness.depth_camera_id", std::string("d435i")},
      // No startup grace: the item shows its own text from the first line on.
      {"readiness.startup_grace_s", 0.0},
      {"readiness.supervisor_state_file", no_state_file},
      {"aggregator.publish_rate_hz", 2.0},
    });
  auto aggregator = std::make_shared<rover_monitor::Aggregator>(agg_opts);
  auto listener = std::make_shared<Listener>("t265");
  add(driver);
  add(probe);
  add(aggregator);
  add(listener);

  const char kNoAnswer[] = "The tracking camera does not answer.";

  // Publishers present, nothing sent since the start.
  spin_for(3000ms);
  auto item = listener->tracking_item();
  ASSERT_TRUE(item.has_value()) << "no tracking camera item while the T265 is silent";
  EXPECT_EQ(item->message, kNoAnswer) << "never delivered since the start";

  // Sending: the item goes.
  driver->send_imu = true;
  driver->send_odom = true;
  ASSERT_TRUE(spin_until(
      [&] {
        return listener->last_health && !listener->tracking_item().has_value() &&
        listener->last_cam && listener->last_cam->imu_active;
      }, 5000ms)) << "the tracking camera item stayed while the T265 sent";

  // Silent again, publishers alive: "does not answer", not "lost track".
  driver->send_imu = false;
  driver->send_odom = false;
  const int64_t timeout_ms = probe->get_parameter("probes.cam.imu_timeout_ms").as_int();
  ASSERT_TRUE(spin_until(
      [&] {
        auto it = listener->tracking_item();
        return it.has_value() && it->message == kNoAnswer;
      }, std::chrono::milliseconds(timeout_ms + 3000)))
    << "last item: " << (listener->tracking_item() ? listener->tracking_item()->message : "none");
  EXPECT_GT(driver->imu_publishers(), 0u);
}

int main(int argc, char ** argv)
{
  // Off the rover's ROS domain 0 and off the network, whatever the shell has.
  const char * domain = std::getenv("ROS_DOMAIN_ID");
  if (domain == nullptr || std::atoi(domain) <= 0) {
    ::setenv("ROS_DOMAIN_ID", kFallbackDomain, 1);
  }
  std::printf("[env] ROS_DOMAIN_ID=%s\n", std::getenv("ROS_DOMAIN_ID"));
  ::setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST", 1);
  ::setenv("ROS_STATIC_PEERS", "", 1);
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
