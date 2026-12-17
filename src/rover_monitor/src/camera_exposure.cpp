#include "rover_monitor/camera_exposure.hpp"

#include <cstdio>

namespace rover_monitor
{
namespace camera_exposure
{

namespace
{

bool integer_pair(const rclcpp::Parameter & parameter, int64_t & min, int64_t & max)
{
  if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY) {
    return false;
  }
  const std::vector<int64_t> values = parameter.as_integer_array();
  if (values.size() != 2 || values[0] > values[1]) {
    return false;
  }
  min = values[0];
  max = values[1];
  return true;
}

std::string range_refusal(
  const char * what, int64_t value, int64_t min, int64_t max, bool in_ms)
{
  std::string text = std::string(what) + " must be between " + std::to_string(min) + " and " +
    std::to_string(max);
  if (in_ms) {
    text += " (" + exposure_text(min) + " to " + exposure_text(max) + ")";
  }
  return text + ", got " + std::to_string(value) + ".";
}

}  // namespace

std::vector<std::string> parameter_names()
{
  return {kExposureParam, kGainParam, kAutoExposureParam, kExposureLimitsParam,
    kGainLimitsParam};
}

std::optional<State> state_from_parameters(const std::vector<rclcpp::Parameter> & parameters)
{
  State state;
  int found = 0;
  for (const rclcpp::Parameter & parameter : parameters) {
    const std::string & name = parameter.get_name();
    if (name == kExposureParam || name == kGainParam) {
      if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER) {
        return std::nullopt;
      }
      (name == kExposureParam ? state.exposure : state.gain) = parameter.as_int();
      found |= name == kExposureParam ? 1 : 2;
    } else if (name == kAutoExposureParam) {
      if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_BOOL) {
        return std::nullopt;
      }
      state.auto_exposure = parameter.as_bool();
      found |= 4;
    } else if (name == kExposureLimitsParam) {
      if (!integer_pair(parameter, state.limits.exposure_min, state.limits.exposure_max)) {
        return std::nullopt;
      }
      found |= 8;
    } else if (name == kGainLimitsParam) {
      if (!integer_pair(parameter, state.limits.gain_min, state.limits.gain_max)) {
        return std::nullopt;
      }
      found |= 16;
    }
  }
  if (found != 31) {
    return std::nullopt;
  }
  return state;
}

std::string refusal(int64_t exposure, int64_t gain, const Facts & facts)
{
  // What PX4 last reported counts: armed and then silent is still armed.
  if (facts.armed) {
    return facts.px4_heard ? kRefusedArmed : kRefusedArmedNoStatus;
  }
  if (facts.busy) {
    return kRefusedBusy;
  }
  if (!facts.camera) {
    return kRefusedNoCamera;
  }
  const State & camera = *facts.camera;
  if (camera.auto_exposure) {
    return kRefusedAutoExposure;
  }
  const Limits & limits = camera.limits;
  if (exposure < limits.exposure_min || exposure > limits.exposure_max) {
    return range_refusal("Exposure", exposure, limits.exposure_min, limits.exposure_max, true);
  }
  if (gain < limits.gain_min || gain > limits.gain_max) {
    return range_refusal("Gain", gain, limits.gain_min, limits.gain_max, false);
  }
  return {};
}

std::string exposure_text(int64_t exposure)
{
  char text[32];
  std::snprintf(text, sizeof(text), "%.1f ms", static_cast<double>(exposure) / 10.0);
  return text;
}

std::string accepted_message(const State & state, const std::string & keep_error)
{
  std::string text = "Colour camera set: exposure " + exposure_text(state.exposure) + " (" +
    std::to_string(state.exposure) + "), gain " + std::to_string(state.gain) + ".";
  if (keep_error.empty()) {
    return text + " Kept until the rover is switched off.";
  }
  return text + " A restart of the camera goes back to the start values: " + keep_error + ".";
}

std::string format_settings(int64_t exposure, int64_t gain)
{
  return "exposure=" + std::to_string(exposure) + "\ngain=" + std::to_string(gain) + "\n";
}

}  // namespace camera_exposure
}  // namespace rover_monitor
