"""The colour camera's exposure and gain, set from the page (Cameras card).

rover_monitor reports what the camera driver has (CamStatus.color_exposure:
exposure, gain, auto exposure, and the limits the page may set) and sets the
driver's parameters on CMD_SET_CAMERA_EXPOSURE. Exposure counts 100
microseconds (librealsense, D400 colour sensor: 80 = 8 ms), gain has no unit.
The limits are the camera's own range with the exposure capped at one frame
period of the colour stream (realsense_camera_bringup color_exposure.hpp).

This module holds the backend's checks; the rover checks the same again
(rover_monitor camera_exposure.cpp, same words), and the page applies the same
rules in ui/src/camera_exposure.js. Auto exposure is never offered: it would
change the picture RTAB-Map sees while it maps.
"""
from typing import Any

ARMED = ("Disarm before changing the camera exposure: the rover changes no camera setting "
         "while it is armed.")
STALE = "Telemetry stale — cannot change the camera exposure"
NO_CAMERA = ("The rover reports no colour camera settings: the depth camera's driver is not "
             "running, or the rover's software is older.")
AUTO_EXPOSURE = "The colour camera runs with auto exposure, which this page does not change."
ACCEPTED = "Camera exposure preconditions met"


def is_whole_number(value: Any) -> bool:
    """An int, not a bool (JSON true would otherwise count as 1)."""
    return isinstance(value, int) and not isinstance(value, bool)


def exposure_text(exposure: int) -> str:
    """'8.0 ms' for 80, as the rover writes it."""
    return f"{exposure / 10:.1f} ms"


def get_color_exposure(health: Any) -> Any | None:
    """The first camera that reports its colour settings, or None."""
    if health is None:
        return None
    for camera in health.cameras:
        if camera.HasField("color_exposure"):
            return camera.color_exposure
    return None


def parse_params(params: Any) -> tuple[int, int] | None:
    """(exposure, gain) from the command's params, or None unless both are whole numbers."""
    if not isinstance(params, dict):
        return None
    exposure, gain = params.get("exposure"), params.get("gain")
    if not (is_whole_number(exposure) and is_whole_number(gain)):
        return None
    return exposure, gain


def range_refusal(exposure: int, gain: int, color: Any) -> str:
    """Why the values are outside the reported limits, or '' when they are within."""
    if not color.exposure_min <= exposure <= color.exposure_max:
        return (f"Exposure must be between {color.exposure_min} and {color.exposure_max} "
                f"({exposure_text(color.exposure_min)} to {exposure_text(color.exposure_max)}), "
                f"got {exposure}.")
    if not color.gain_min <= gain <= color.gain_max:
        return f"Gain must be between {color.gain_min} and {color.gain_max}, got {gain}."
    return ""
