// Colour exposure from the page: the checks before the camera driver's
// parameters are set, reading the driver's answer, the answer to the page,
// and the settings file the driver reads when it starts. No ROS graph, no
// broker: telemetry_publisher::handle_set_camera_exposure only calls these
// and writes the file with network::write_file_atomically.

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "rover_monitor/camera_exposure.hpp"
#include "rover_monitor/network_files.hpp"

namespace ce = rover_monitor::camera_exposure;
namespace net = rover_monitor::network;

#ifndef TEST_TMP_DIR
#define TEST_TMP_DIR "test_tmp_camera_exposure"
#endif

namespace
{

// The driver of a D435i at 30 fps: exposure 1..333 (one frame period), gain
// 0..128, launch values 80 and 32.
std::vector<rclcpp::Parameter> driver_parameters()
{
  return {
    rclcpp::Parameter("rgb_camera.exposure", int64_t{80}),
    rclcpp::Parameter("rgb_camera.gain", int64_t{32}),
    rclcpp::Parameter("rgb_camera.enable_auto_exposure", false),
    rclcpp::Parameter("rgb_camera.exposure_limits", std::vector<int64_t>{1, 333}),
    rclcpp::Parameter("rgb_camera.gain_limits", std::vector<int64_t>{0, 128}),
  };
}

ce::Facts quiet()
{
  ce::Facts facts;
  facts.px4_heard = true;
  facts.camera = ce::state_from_parameters(driver_parameters());
  return facts;
}

std::string read_file(const std::string & path)
{
  std::ifstream file(path, std::ios::binary);
  std::stringstream text;
  text << file.rdbuf();
  return text.str();
}

}  // namespace

TEST(CameraExposureParameters, TheFiveTheDriverHas)
{
  EXPECT_EQ(ce::parameter_names(), (std::vector<std::string>{
    "rgb_camera.exposure", "rgb_camera.gain", "rgb_camera.enable_auto_exposure",
    "rgb_camera.exposure_limits", "rgb_camera.gain_limits"}));
  const auto state = ce::state_from_parameters(driver_parameters());
  ASSERT_TRUE(state.has_value());
  EXPECT_EQ(state->exposure, 80);
  EXPECT_EQ(state->gain, 32);
  EXPECT_FALSE(state->auto_exposure);
  EXPECT_EQ(state->limits.exposure_min, 1);
  EXPECT_EQ(state->limits.exposure_max, 333);
  EXPECT_EQ(state->limits.gain_min, 0);
  EXPECT_EQ(state->limits.gain_max, 128);
}

TEST(CameraExposureParameters, AnyMissingOrWrongReportsNothing)
{
  // The parameter service answers nothing when one name is not declared
  // (an older driver, or a colour sensor that has not started yet).
  EXPECT_FALSE(ce::state_from_parameters({}).has_value());
  const auto all = driver_parameters();
  for (std::size_t skip = 0; skip < all.size(); ++skip) {
    std::vector<rclcpp::Parameter> some;
    for (std::size_t i = 0; i < all.size(); ++i) {
      if (i != skip) {some.push_back(all[i]);}
    }
    EXPECT_FALSE(ce::state_from_parameters(some).has_value()) << all[skip].get_name();
  }
  const std::vector<std::vector<rclcpp::Parameter>> wrong{
    {rclcpp::Parameter("rgb_camera.exposure", 80.0)},
    {rclcpp::Parameter("rgb_camera.gain", std::string("32"))},
    {rclcpp::Parameter("rgb_camera.enable_auto_exposure", int64_t{0})},
    {rclcpp::Parameter("rgb_camera.exposure_limits", std::vector<int64_t>{1})},
    {rclcpp::Parameter("rgb_camera.exposure_limits", std::vector<int64_t>{1, 2, 3})},
    {rclcpp::Parameter("rgb_camera.exposure_limits", std::vector<int64_t>{333, 1})},
    {rclcpp::Parameter("rgb_camera.gain_limits", std::vector<double>{0.0, 128.0})},
    {rclcpp::Parameter("rgb_camera.gain_limits")},  // not set
  };
  for (const auto & replacement : wrong) {
    auto parameters = driver_parameters();
    for (auto & parameter : parameters) {
      if (parameter.get_name() == replacement[0].get_name()) {parameter = replacement[0];}
    }
    EXPECT_FALSE(ce::state_from_parameters(parameters).has_value())
      << replacement[0].get_name() << " " << replacement[0].value_to_string();
  }
  // Other parameters in the answer do not matter; the order does not either.
  auto parameters = driver_parameters();
  parameters.insert(parameters.begin(), rclcpp::Parameter("color_fps", int64_t{30}));
  std::swap(parameters[1], parameters[5]);
  EXPECT_TRUE(ce::state_from_parameters(parameters).has_value());
}

TEST(CameraExposureRefusal, WithinTheLimitsIsAccepted)
{
  for (const auto & [exposure, gain] : std::vector<std::pair<int64_t, int64_t>>{
      {1, 0}, {80, 32}, {333, 128}, {200, 64}})
  {
    EXPECT_EQ(ce::refusal(exposure, gain, quiet()), "") << exposure << " " << gain;
  }
}

TEST(CameraExposureRefusal, Armed)
{
  ce::Facts facts = quiet();
  facts.armed = true;
  EXPECT_EQ(ce::refusal(80, 32, facts), ce::kRefusedArmed);
  // Armed when last heard, silent now: still armed.
  facts.px4_heard = false;
  EXPECT_EQ(ce::refusal(80, 32, facts), ce::kRefusedArmedNoStatus);
  // Never armed and silent: a missing flight controller does not stop it.
  facts.armed = false;
  EXPECT_EQ(ce::refusal(80, 32, facts), "");
  // Armed comes first, before anything about the camera or the values.
  facts = ce::Facts{};
  facts.armed = true;
  facts.px4_heard = true;
  facts.busy = true;
  EXPECT_EQ(ce::refusal(-5, 9999, facts), ce::kRefusedArmed);
}

TEST(CameraExposureRefusal, BusyThenNoCameraThenAutoExposure)
{
  ce::Facts facts = quiet();
  facts.busy = true;
  facts.camera.reset();
  EXPECT_EQ(ce::refusal(80, 32, facts), ce::kRefusedBusy);
  facts.busy = false;
  EXPECT_EQ(ce::refusal(80, 32, facts), ce::kRefusedNoCamera);
  facts = quiet();
  facts.camera->auto_exposure = true;
  EXPECT_EQ(ce::refusal(80, 32, facts), ce::kRefusedAutoExposure);
}

TEST(CameraExposureRefusal, OutsideTheLimits)
{
  EXPECT_EQ(ce::refusal(334, 32, quiet()),
    "Exposure must be between 1 and 333 (0.1 ms to 33.3 ms), got 334.");
  EXPECT_EQ(ce::refusal(0, 32, quiet()),
    "Exposure must be between 1 and 333 (0.1 ms to 33.3 ms), got 0.");
  EXPECT_EQ(ce::refusal(-1, 32, quiet()),
    "Exposure must be between 1 and 333 (0.1 ms to 33.3 ms), got -1.");
  EXPECT_EQ(ce::refusal(80, 129, quiet()), "Gain must be between 0 and 128, got 129.");
  EXPECT_EQ(ce::refusal(80, -1, quiet()), "Gain must be between 0 and 128, got -1.");
  // The exposure is checked first.
  EXPECT_EQ(ce::refusal(10000, 1000, quiet()).rfind("Exposure must be", 0), 0u);
}

TEST(CameraExposureAnswer, NamesTheValuesInMilliseconds)
{
  EXPECT_EQ(ce::exposure_text(80), "8.0 ms");
  EXPECT_EQ(ce::exposure_text(333), "33.3 ms");
  EXPECT_EQ(ce::exposure_text(1), "0.1 ms");
  ce::State state = *quiet().camera;
  state.exposure = 120;
  state.gain = 64;
  EXPECT_EQ(ce::accepted_message(state, ""),
    "Colour camera set: exposure 12.0 ms (120), gain 64. Kept until the rover is switched off.");
  EXPECT_EQ(ce::accepted_message(state, "cannot create /dev/shm/x: Permission denied"),
    "Colour camera set: exposure 12.0 ms (120), gain 64. A restart of the camera goes back "
    "to the start values: cannot create /dev/shm/x: Permission denied.");
}

TEST(CameraExposureFile, TheTextTheDriverReads)
{
  // The same text is pinned in realsense_camera_bringup's
  // test/test_color_exposure.cpp (color_exposure::parse_settings reads it).
  // Change both together.
  EXPECT_EQ(ce::format_settings(120, 64), "exposure=120\ngain=64\n");
  EXPECT_EQ(ce::format_settings(1, 0), "exposure=1\ngain=0\n");
}

TEST(CameraExposureFile, WrittenWhole)
{
  const std::string dir = std::string(TEST_TMP_DIR) + "/written_whole";
  std::filesystem::remove_all(dir);
  const std::string path = dir + "/d435i_color_exposure";
  EXPECT_EQ(net::write_file_atomically(path, ce::format_settings(200, 96)), "");
  EXPECT_EQ(read_file(path), "exposure=200\ngain=96\n");
  // Replaced, not appended to.
  EXPECT_EQ(net::write_file_atomically(path, ce::format_settings(80, 32)), "");
  EXPECT_EQ(read_file(path), "exposure=80\ngain=32\n");
  // Readable by all: the driver may run as another user.
  const auto permissions = std::filesystem::status(path).permissions();
  EXPECT_NE(permissions & std::filesystem::perms::others_read, std::filesystem::perms::none);
  // No temporary file left behind.
  int files = 0;
  for (const auto & entry : std::filesystem::directory_iterator(dir)) {
    (void)entry;
    ++files;
  }
  EXPECT_EQ(files, 1);
  std::filesystem::remove_all(dir);
}
