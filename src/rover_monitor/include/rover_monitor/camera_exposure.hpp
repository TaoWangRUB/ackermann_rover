#pragma once

// The colour camera's exposure and gain, set on the Control Center page
// (rover/cmd/camera_exposure, CMD_SET_CAMERA_EXPOSURE). telemetry_publisher
// sets the camera driver's parameters (realsense_camera_node: rgb_camera.
// exposure and .gain) with a parameter client: no new rights, no systemctl.
// It never sets auto exposure and never touches the depth sensor.
//
// Units (realsense_camera_bringup's color_exposure.hpp, from librealsense
// v2.51.1 src/ds5/ds5-color.cpp): exposure counts 100 microseconds, gain has
// no unit. Limits: what the driver reports in rgb_camera.exposure_limits and
// .gain_limits, i.e. the camera's own range with the exposure capped at one
// frame period of the colour stream.
//
// What the camera took is kept until the next reboot in a settings file the
// driver reads when it starts (format_settings), in /dev/shm/rover_units.
//
// The checks are here, covered by test/test_camera_exposure.cpp;
// telemetry_publisher only calls them.

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/parameter.hpp>

namespace rover_monitor
{
namespace camera_exposure
{

// Parameters of realsense_camera_node.
inline constexpr char kExposureParam[] = "rgb_camera.exposure";
inline constexpr char kGainParam[] = "rgb_camera.gain";
inline constexpr char kAutoExposureParam[] = "rgb_camera.enable_auto_exposure";
inline constexpr char kExposureLimitsParam[] = "rgb_camera.exposure_limits";
inline constexpr char kGainLimitsParam[] = "rgb_camera.gain_limits";

// The parameters read from the driver, in this order.
std::vector<std::string> parameter_names();

// Answers to the operator, for the Control Center's command acknowledgement.
// The Control Center's gate gives the same words (cc/camera_exposure.py).
inline constexpr char kRefusedArmed[] =
  "Disarm before changing the camera exposure: the rover changes no camera setting "
  "while it is armed.";
inline constexpr char kRefusedArmedNoStatus[] =
  "The rover was armed when the flight controller last answered, and it does not answer "
  "now: no camera setting changes until the flight controller reports disarmed.";
inline constexpr char kRefusedBusy[] =
  "The previous exposure change is still in progress: try again in a moment.";
inline constexpr char kRefusedNoCamera[] =
  "The depth camera's driver does not answer (not running, or still starting): its "
  "exposure cannot be set now.";
inline constexpr char kRefusedAutoExposure[] =
  "The colour camera runs with auto exposure, which this page does not change.";

struct Limits
{
  int64_t exposure_min{0};
  int64_t exposure_max{0};
  int64_t gain_min{0};
  int64_t gain_max{0};
};

// What the driver reports.
struct State
{
  int64_t exposure{0};
  int64_t gain{0};
  bool auto_exposure{false};
  Limits limits;
};

// What the rover knows when the command arrives.
struct Facts
{
  bool armed{false};        // the last state PX4 reported
  bool px4_heard{false};    // PX4's vehicle status arrives
  bool busy{false};         // an earlier change waits for the driver
  std::optional<State> camera;  // the driver's answer, unset when it is not recent
};

// The driver's parameters (any order). Unset unless all five are there with
// their types (integers, a bool, two integer pairs with min <= max).
std::optional<State> state_from_parameters(const std::vector<rclcpp::Parameter> & parameters);

// The refusal in plain words, or an empty string when the values may be set.
// Checked in this order: armed, busy, driver answers, auto exposure, the
// exposure's limits, the gain's.
std::string refusal(int64_t exposure, int64_t gain, const Facts & facts);

// "8.0 ms" for 80.
std::string exposure_text(int64_t exposure);

// What the page tells the operator once the driver took the values and
// reported them back. `keep_error` is the reason the settings file could not
// be written (empty when it was).
std::string accepted_message(const State & state, const std::string & keep_error);

// The settings file: "exposure=<n>\ngain=<n>\n". realsense_camera_bringup's
// color_exposure::parse_settings reads exactly this.
std::string format_settings(int64_t exposure, int64_t gain);

}  // namespace camera_exposure
}  // namespace rover_monitor
