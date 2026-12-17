"""Restart from the page (design D8): the gate and the command on the wire.

The same gate rule as the Wi-Fi: refused with stale telemetry or while armed,
and nothing but the scopes of the rover's supervisor goes through. The rover
checks again (supervisor running, not paused, nothing restarting already).
"""
import asyncio
from pathlib import Path

import pytest
import yaml

from cc.cmd_gateway import CMD_TYPE_MAP, TOPIC_MAP, CommandGateway
from cc.event_bus import EventBus
from cc.safety_gate import RESTART_SCOPES, SafetyGate
from proto import rover_health_pb2 as pb
from tests import health_samples as samples
from tests.test_network_mode import STALE_THRESHOLD_S, FakeMqtt, _cache_with, _command

SCOPES = ["tracking_camera", "slam", "navigation"]
# Scopes of the first version of the card: a page that still sends one is refused.
REMOVED_SCOPES = ["all", "depth_camera", "px4_link"]
ACCEPTED = (True, "Restart preconditions met")
ARMED = (False, "Disarm before restarting: the rover restarts nothing while it is armed.")
STALE = (False, "Telemetry stale — cannot restart")
CONFIG = Path(__file__).resolve().parents[1] / "config" / "control_center.yaml"


def gate(params: object, health: pb.RoverHealth | None, age_s: float = 0.0) -> tuple[bool, str]:
    async def run() -> tuple[bool, str]:
        cache = await _cache_with(EventBus(), health, age_s)
        return await SafetyGate(cache, {}).check("restart", params)
    return asyncio.run(run())


def send(params: dict, health: pb.RoverHealth, cfg: dict | None = None) -> tuple[str | None, FakeMqtt]:
    async def run() -> tuple[str | None, FakeMqtt]:
        bus = EventBus()
        cache = await _cache_with(bus, health, 0.0)
        mqtt = FakeMqtt()
        gateway = CommandGateway(bus, mqtt, SafetyGate(cache, {}), cfg or {})
        try:
            await gateway.send_command("restart", params)
        except ValueError as exc:
            return str(exc), mqtt
        return None, mqtt
    return asyncio.run(run())


# ── Gate ─────────────────────────────────────────────────────────────


def test_the_scopes_are_the_supervisors_table():
    assert list(RESTART_SCOPES) == SCOPES


@pytest.mark.parametrize("scope", SCOPES)
def test_each_scope_is_accepted_while_disarmed(scope):
    assert gate({"scope": scope}, samples.network_home()) == ACCEPTED


@pytest.mark.parametrize("health", [samples.network_armed(), samples.legacy_armed(),
                                    samples.armed_in_manual()])
def test_armed_refuses(health):
    assert gate({"scope": "navigation"}, health) == ARMED


def test_stale_or_no_telemetry_refuses():
    assert gate({"scope": "slam"}, samples.network_home(), age_s=STALE_THRESHOLD_S + 1) == STALE
    assert gate({"scope": "slam"}, samples.network_armed(), age_s=STALE_THRESHOLD_S + 1) == STALE
    assert gate({"scope": "slam"}, None) == STALE


@pytest.mark.parametrize("params", [
    {"scope": "monitor"}, {"scope": "container"}, {"scope": "stack"}, {"scope": "SLAM"},
    {"scope": " slam"}, {"scope": ""}, {"scope": None}, {"scope": ["slam"]}, {}, None, ["slam"],
])
def test_a_scope_outside_the_table_refuses(params):
    allowed, reason = gate(params, samples.network_home())
    assert not allowed
    assert reason.startswith("Restart scope must be one of tracking_camera, slam, navigation,")


@pytest.mark.parametrize("scope", REMOVED_SCOPES)
def test_a_removed_scope_refuses(scope):
    assert gate({"scope": scope}, samples.network_home()) == (
        False, f"Restart scope must be one of tracking_camera, slam, navigation, got {scope!r}")


@pytest.mark.parametrize("health", [
    samples.check_battery_dark(),   # blockers for Arm do not stop a restart
    samples.check_px4_link(),       # a missing flight controller does not stop it either
    samples.starting(),
])
def test_only_armed_and_stale_refuse(health):
    assert gate({"scope": "navigation"}, health) == ACCEPTED


# ── Gateway ──────────────────────────────────────────────────────────


def test_type_and_default_topic():
    assert CMD_TYPE_MAP["restart"] == pb.CMD_RESTART == 14
    assert TOPIC_MAP["restart"] == "rover/cmd/restart"


@pytest.mark.parametrize("scope", SCOPES)
def test_published_once_on_the_restart_topic_with_qos_2(scope):
    refusal, mqtt = send({"scope": scope}, samples.network_home())
    assert refusal is None
    assert len(mqtt.published) == 1
    topic, payload, qos = mqtt.published[0]
    assert (topic, qos) == ("rover/cmd/restart", 2)
    command = _command(payload)
    assert command.cmd_type == pb.CMD_RESTART
    assert command.HasField("restart")
    assert command.restart.scope == scope
    # Nothing else in it: no arm, no mode, no drive.
    for field in ("nav_goal", "set_mode", "drive", "set_network_mode", "record"):
        assert not command.HasField(field)


def test_the_shipped_config_names_the_topic_and_a_config_without_it_works():
    cfg = yaml.safe_load(CONFIG.read_text())["cmd_gateway"]
    assert cfg["topics"]["restart"] == "rover/cmd/restart"
    _, mqtt = send({"scope": "slam"}, samples.network_home(), cfg)
    assert mqtt.published[0][0] == "rover/cmd/restart"
    del cfg["topics"]["restart"]
    _, mqtt = send({"scope": "slam"}, samples.network_home(), cfg)
    assert mqtt.published[0][0] == "rover/cmd/restart"


def test_a_refused_restart_publishes_nothing():
    refusal, mqtt = send({"scope": "slam"}, samples.network_armed())
    assert refusal == f"Safety gate rejected: {ARMED[1]}"
    assert mqtt.published == []
    for scope in ["monitor"] + REMOVED_SCOPES:
        refusal, mqtt = send({"scope": scope}, samples.network_home())
        assert refusal.startswith("Safety gate rejected: Restart scope must be one of")
        assert mqtt.published == []
