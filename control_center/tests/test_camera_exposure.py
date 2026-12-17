"""Colour exposure from the page: the gate and the command on the wire.

The same gate rule as a restart (refused with stale telemetry or while armed),
and only whole numbers within the limits the rover reports go through. Auto
exposure is never sent. The rover checks again (camera driver running, not
armed, PX4 silent after armed, the driver's own range).
"""
import asyncio
from pathlib import Path

import pytest
import yaml

from cc import camera_exposure
from cc.cmd_gateway import CMD_TYPE_MAP, TOPIC_MAP, CommandGateway
from cc.event_bus import EventBus
from cc.safety_gate import SafetyGate
from proto import rover_health_pb2 as pb
from tests import health_samples as samples
from tests.test_network_mode import STALE_THRESHOLD_S, FakeMqtt, _cache_with, _command

ACCEPTED = (True, "Camera exposure preconditions met")
ARMED = (False, "Disarm before changing the camera exposure: the rover changes no camera "
                "setting while it is armed.")
STALE = (False, "Telemetry stale — cannot change the camera exposure")
NO_CAMERA = (False, "The rover reports no colour camera settings: the depth camera's driver "
                    "is not running, or the rover's software is older.")
AUTO = (False, "The colour camera runs with auto exposure, which this page does not change.")
CONFIG = Path(__file__).resolve().parents[1] / "config" / "control_center.yaml"
# The rover's words (rover_monitor include/rover_monitor/camera_exposure.hpp).
ROVER_HEADER = (Path(__file__).resolve().parents[2] / "src" / "rover_monitor" / "include"
                / "rover_monitor" / "camera_exposure.hpp")


def gate(params: object, health: pb.RoverHealth | None, age_s: float = 0.0) -> tuple[bool, str]:
    async def run() -> tuple[bool, str]:
        cache = await _cache_with(EventBus(), health, age_s)
        return await SafetyGate(cache, {}).check("set_camera_exposure", params)
    return asyncio.run(run())


def send(params: dict, health: pb.RoverHealth, cfg: dict | None = None) -> tuple[str | None, FakeMqtt]:
    async def run() -> tuple[str | None, FakeMqtt]:
        bus = EventBus()
        cache = await _cache_with(bus, health, 0.0)
        mqtt = FakeMqtt()
        gateway = CommandGateway(bus, mqtt, SafetyGate(cache, {}), cfg or {})
        try:
            await gateway.send_command("set_camera_exposure", params)
        except ValueError as exc:
            return str(exc), mqtt
        return None, mqtt
    return asyncio.run(run())


# ── Gate ─────────────────────────────────────────────────────────────


@pytest.mark.parametrize("exposure, gain", [(1, 0), (80, 32), (120, 64), (333, 128)])
def test_within_the_limits_is_accepted_while_disarmed(exposure, gain):
    assert gate({"exposure": exposure, "gain": gain}, samples.ready()) == ACCEPTED


@pytest.mark.parametrize("health", [samples.network_armed(), samples.armed_with_warning(),
                                    samples.armed_in_manual(), samples.legacy_armed()])
def test_armed_refuses(health):
    assert gate({"exposure": 120, "gain": 64}, health) == ARMED


def test_stale_or_no_telemetry_refuses():
    assert gate({"exposure": 120, "gain": 64}, samples.ready(),
                age_s=STALE_THRESHOLD_S + 1) == STALE
    assert gate({"exposure": 120, "gain": 64}, samples.network_armed(),
                age_s=STALE_THRESHOLD_S + 1) == STALE
    assert gate({"exposure": 120, "gain": 64}, None) == STALE


@pytest.mark.parametrize("health", [samples.legacy_ready(), samples.check_battery_dark()])
def test_without_reported_settings_refuses(health):
    # legacy_ready: older rover software. check_battery_dark keeps its settings,
    # so a depth camera without a driver answer is made here.
    if health.readiness.state:
        health.cameras[0].ClearField("color_exposure")
    assert gate({"exposure": 120, "gain": 64}, health) == NO_CAMERA


def test_a_depth_camera_without_its_driver_refuses():
    # starting: the depth camera is still starting, its driver reports nothing.
    assert gate({"exposure": 120, "gain": 64}, samples.starting()) == NO_CAMERA


def test_auto_exposure_refuses():
    assert gate({"exposure": 120, "gain": 64}, samples.exposure_auto()) == AUTO


@pytest.mark.parametrize("exposure, gain, reason", [
    (334, 64, "Exposure must be between 1 and 333 (0.1 ms to 33.3 ms), got 334."),
    (0, 64, "Exposure must be between 1 and 333 (0.1 ms to 33.3 ms), got 0."),
    (-5, 64, "Exposure must be between 1 and 333 (0.1 ms to 33.3 ms), got -5."),
    (10000, 64, "Exposure must be between 1 and 333 (0.1 ms to 33.3 ms), got 10000."),
    (120, 129, "Gain must be between 0 and 128, got 129."),
    (120, -1, "Gain must be between 0 and 128, got -1."),
])
def test_outside_the_reported_limits_refuses(exposure, gain, reason):
    assert gate({"exposure": exposure, "gain": gain}, samples.ready()) == (False, reason)


@pytest.mark.parametrize("params", [
    {"exposure": 120.0, "gain": 64}, {"exposure": 120, "gain": 64.5}, {"exposure": "120", "gain": 64},
    {"exposure": True, "gain": 64}, {"exposure": 120, "gain": False}, {"exposure": None, "gain": 64},
    {"exposure": 120}, {"gain": 64}, {}, None, [120, 64], "120,64",
])
def test_anything_but_two_whole_numbers_refuses(params):
    allowed, reason = gate(params, samples.ready())
    assert not allowed
    assert reason.startswith("Exposure and gain must be whole numbers, got ")


def test_values_are_checked_before_anything_else():
    allowed, reason = gate({"exposure": "x", "gain": 1}, samples.network_armed())
    assert not allowed and reason.startswith("Exposure and gain must be whole numbers")


@pytest.mark.parametrize("health", [
    samples.check_battery_dark(),   # blockers for Arm do not stop it
    samples.check_px4_link(),       # a missing flight controller does not stop it either
    samples.exposure_dark_room(),
    samples.exposure_gain_zero(),
])
def test_only_armed_stale_and_the_camera_refuse(health):
    assert gate({"exposure": 120, "gain": 64}, health) == ACCEPTED


def test_the_rover_uses_the_same_words():
    header = ROVER_HEADER.read_text()
    # The C++ literal is split over two lines; compare without the joins.
    flat = header.replace('"\n  "', "")
    for text in (camera_exposure.ARMED, camera_exposure.AUTO_EXPOSURE):
        assert f'"{text}"' in flat, text


# ── Gateway ──────────────────────────────────────────────────────────


def test_type_and_default_topic():
    assert CMD_TYPE_MAP["set_camera_exposure"] == pb.CMD_SET_CAMERA_EXPOSURE == 15
    assert TOPIC_MAP["set_camera_exposure"] == "rover/cmd/camera_exposure"


def test_published_once_on_its_topic_with_qos_2():
    refusal, mqtt = send({"exposure": 300, "gain": 96}, samples.exposure_dark_room())
    assert refusal is None
    assert len(mqtt.published) == 1
    topic, payload, qos = mqtt.published[0]
    assert (topic, qos) == ("rover/cmd/camera_exposure", 2)
    command = _command(payload)
    assert command.cmd_type == pb.CMD_SET_CAMERA_EXPOSURE
    assert command.HasField("set_camera_exposure")
    assert (command.set_camera_exposure.exposure, command.set_camera_exposure.gain) == (300, 96)
    # Nothing else in it: no arm, no mode, no drive, no restart.
    for field in ("nav_goal", "set_mode", "drive", "set_network_mode", "record", "restart",
                  "set_param"):
        assert not command.HasField(field)


def test_gain_zero_is_on_the_wire():
    refusal, mqtt = send({"exposure": 1, "gain": 0}, samples.ready())
    assert refusal is None
    command = _command(mqtt.published[0][1])
    assert command.HasField("set_camera_exposure")
    assert (command.set_camera_exposure.exposure, command.set_camera_exposure.gain) == (1, 0)


def test_the_shipped_config_names_the_topic_and_a_config_without_it_works():
    cfg = yaml.safe_load(CONFIG.read_text())["cmd_gateway"]
    assert cfg["topics"]["camera_exposure"] == "rover/cmd/camera_exposure"
    _, mqtt = send({"exposure": 120, "gain": 64}, samples.ready(), cfg)
    assert mqtt.published[0][0] == "rover/cmd/camera_exposure"
    del cfg["topics"]["camera_exposure"]
    _, mqtt = send({"exposure": 120, "gain": 64}, samples.ready(), cfg)
    assert mqtt.published[0][0] == "rover/cmd/camera_exposure"


@pytest.mark.parametrize("params, health", [
    ({"exposure": 120, "gain": 64}, samples.network_armed()),
    ({"exposure": 400, "gain": 64}, samples.ready()),
    ({"exposure": 120, "gain": 64}, samples.exposure_auto()),
    ({"exposure": 120.5, "gain": 64}, samples.ready()),
])
def test_a_refused_change_publishes_nothing(params, health):
    refusal, mqtt = send(params, health)
    assert refusal.startswith("Safety gate rejected: ")
    assert mqtt.published == []


def test_the_page_fixture_carries_the_gate_answer():
    fixture = samples.as_page_fixture()
    assert fixture["ready"]["set_camera_exposure"] == {"allowed": True, "reason": ACCEPTED[1]}
    assert fixture["network_armed"]["set_camera_exposure"] == {"allowed": False, "reason": ARMED[1]}
    assert fixture["legacy_ready"]["set_camera_exposure"] == {"allowed": False,
                                                              "reason": NO_CAMERA[1]}
    color = fixture["ready"]["health"]["cameras"][0]["colorExposure"]
    assert color == {"exposure": 80, "gain": 32, "exposureMin": 1, "exposureMax": 333,
                     "gainMax": 128}
