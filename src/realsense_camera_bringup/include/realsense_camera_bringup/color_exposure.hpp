#pragma once

// Colour exposure and gain of the D400 colour sensor, as the operator sets
// them on the Control Center page (Cameras card), without librealsense or ROS
// so that test/test_color_exposure.cpp covers it.
//
// Units (librealsense v2.51.1, the version this package builds against):
//   RS2_OPTION_EXPOSURE of the D400 colour sensor counts 100 microseconds.
//   src/ds5/ds5-color.cpp registers it as a plain UVC option
//   (uvc_pu_option, "Exposure Time, Absolute", whose UVC unit is 100 us) and
//   says so where it converts the frame metadata: "the units of the exposure
//   of the RGB sensor are 100 microseconds". The depth sensor's exposure is
//   in microseconds; the two differ.
//   RS2_OPTION_GAIN has no unit (include/librealsense2/h/rs_option.h: "Color
//   image gain").
// Range and step: librealsense hard-codes neither for this sensor; it asks
// the camera (UVC GET_MIN / GET_MAX / GET_RES) and returns that from
// rs2::sensor::get_option_range. The node reads them from the camera and
// passes them to operator_limits() below.
//
// The page may set at most one frame period of exposure: a longer one makes
// the colour stream drop below its frame rate. One second is 10000 units, so
// the cap is floor(10000 / fps) units: 333 (33.3 ms) at 30 fps.
//
// Kept until the next reboot: rover_monitor writes what the camera took to a
// settings file in /dev/shm/rover_units (format_settings in rover_monitor's
// camera_exposure.cpp), and the node, when it starts, uses it instead of its
// launch values when parse_settings() accepts it and the values are within
// operator_limits(). /dev/shm is empty after a reboot.
//
//   exposure=<whole number>\n
//   gain=<whole number>\n

#include <cmath>
#include <cstddef>
#include <optional>
#include <string>
#include <string_view>

namespace realsense_camera_bringup
{
namespace color_exposure
{

// RS2_OPTION_EXPOSURE units in one second (1 unit = 100 us).
inline constexpr int kUnitsPerSecond = 10000;

// The settings file is two short lines; anything longer is not one.
inline constexpr std::size_t kMaxSettingsBytes = 64;

// The longest exposure that keeps `fps`: one frame period in the option's
// units, rounded down. 0 for a frame rate that is not positive.
inline int frame_period_cap(int fps)
{
  return fps > 0 ? kUnitsPerSecond / fps : 0;
}

struct Range
{
  int min{0};
  int max{0};
  bool valid() const {return min <= max;}
  bool contains(long long value) const {return value >= min && value <= max;}
};

// What the operator may set, from the range the camera reports.
// Exposure: the camera's range, at least 1 (0 means "leave the camera's
// value" to this node) and at most one frame period at `fps`. Gain: the
// camera's range. Invalid (min > max) when nothing is left.
struct Limits
{
  Range exposure;
  Range gain;
  bool valid() const {return exposure.valid() && gain.valid();}
};

inline Limits operator_limits(
  float exposure_min, float exposure_max, float gain_min, float gain_max, int fps)
{
  Limits limits;
  limits.exposure.min = static_cast<int>(std::ceil(exposure_min));
  if (limits.exposure.min < 1) {
    limits.exposure.min = 1;
  }
  limits.exposure.max = static_cast<int>(std::floor(exposure_max));
  const int cap = frame_period_cap(fps);
  if (limits.exposure.max > cap) {
    limits.exposure.max = cap;
  }
  limits.gain.min = static_cast<int>(std::ceil(gain_min));
  limits.gain.max = static_cast<int>(std::floor(gain_max));
  return limits;
}

struct Settings
{
  int exposure{0};
  int gain{0};
};

namespace detail
{

// A whole number of 1 to 6 decimal digits, nothing else (no sign, no space).
inline bool parse_digits(std::string_view text, int & value)
{
  if (text.empty() || text.size() > 6) {
    return false;
  }
  int result = 0;
  for (const char c : text) {
    if (c < '0' || c > '9') {
      return false;
    }
    result = result * 10 + (c - '0');
  }
  value = result;
  return true;
}

}  // namespace detail

// The settings file, strictly: exactly "exposure=<n>\ngain=<n>\n", in this
// order, nothing before, between or after. Anything else is not understood.
inline std::optional<Settings> parse_settings(std::string_view text)
{
  if (text.size() > kMaxSettingsBytes) {
    return std::nullopt;
  }
  constexpr std::string_view kExposure = "exposure=";
  constexpr std::string_view kGain = "gain=";
  if (text.substr(0, kExposure.size()) != kExposure) {
    return std::nullopt;
  }
  text.remove_prefix(kExposure.size());
  const auto first_end = text.find('\n');
  if (first_end == std::string_view::npos) {
    return std::nullopt;
  }
  Settings settings;
  if (!detail::parse_digits(text.substr(0, first_end), settings.exposure)) {
    return std::nullopt;
  }
  text.remove_prefix(first_end + 1);
  if (text.substr(0, kGain.size()) != kGain) {
    return std::nullopt;
  }
  text.remove_prefix(kGain.size());
  const auto second_end = text.find('\n');
  if (second_end == std::string_view::npos || second_end + 1 != text.size()) {
    return std::nullopt;
  }
  if (!detail::parse_digits(text.substr(0, second_end), settings.gain)) {
    return std::nullopt;
  }
  return settings;
}

}  // namespace color_exposure
}  // namespace realsense_camera_bringup
