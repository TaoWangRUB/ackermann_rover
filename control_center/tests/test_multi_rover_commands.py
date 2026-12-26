"""A command reaches only the rover it names (spec command-system, design D6).

The broker client is a recording double: every publish the gateway makes is
in `published`. Nothing here connects anywhere.
"""
import asyncio
import logging
from typing import Any

import pytest

from cc.ack_tracker import HISTORY_LENGTH, AckTracker
from cc.cmd_gateway import CMD_TYPE_MAP, TOPIC_MAP, CommandGateway
from cc.event_bus import EventBus
from cc.rovers import MISSING, RoverRegistry, TargetError
from cc.safety_gate import SafetyGate
from cc.telemetry_cache import TelemetryCache
from proto import rover_health_pb2 as pb
from tests import health_samples as samples

STALE_THRESHOLD_S = 15.0
IDS = ("a", "b")

# Every command type the safety gate accepts, with parameters it accepts and a
# rover state in which it does. set_param is not here: the gate has no rule
# for it and refuses it (see test_set_param_stays_refused_with_a_named_target).
ACCEPTED: dict[str, tuple[dict, Any]] = {
    "nav_goal": ({"latitude": 1.0, "longitude": 2.0}, samples.armed_with_warning),
    "arm": ({}, samples.ready),
    "disarm": ({}, samples.ready),
    "set_mode": ({"mode_name": "offboard"}, samples.ready),
    "estop": ({}, samples.ready),
    "cancel_goal": ({}, samples.ready),
    "drive": ({"speed_ms": 0.5, "steering": 0.1}, samples.armed_with_warning),
    "record": ({"action": "start"}, samples.ready),
    "register_mode": ({"mode_name": "x"}, samples.ready),
    "unregister_mode": ({"mode_name": "x"}, samples.ready),
    "set_ekf_origin": ({"latitude_deg": 51.0, "longitude_deg": 7.0, "altitude_m": 100.0}, samples.ready),
    "set_network_mode": ({"mode": "rover"}, samples.network_home),
    "restart": ({"scope": "slam"}, samples.ready),
    "set_camera_exposure": (dict(samples.EXPOSURE_PARAMS), samples.exposure_dark_room),
}


class RecordingMqtt:
    def __init__(self) -> None:
        self.published: list[tuple[str, bytes, int]] = []

    def publish(self, topic: str, payload: bytes, qos: int = 0) -> None:
        self.published.append((topic, payload, qos))


class RecordingGate(SafetyGate):
    """The real safety gate, with a record of every question it was asked."""

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        super().__init__(*args, **kwargs)
        self.asked: list[tuple[str, str | None]] = []

    async def check(self, cmd_type: str, params: dict | None = None,
                    rover: str | None = None) -> tuple[bool, str]:
        self.asked.append((cmd_type, rover))
        return await super().check(cmd_type, params, rover=rover)


def registry(*ids: str) -> RoverRegistry:
    return RoverRegistry.from_config({"rovers": [{"id": rover_id} for rover_id in ids]})


async def cache_with(bus: EventBus, states: dict[str | None, tuple[pb.RoverHealth | None, float]]) -> TelemetryCache:
    """A cache where each rover sent its health (rover -> (health, seconds ago))."""
    cache = TelemetryCache(bus, {"stale_threshold_s": STALE_THRESHOLD_S})
    for rover, (health, age_s) in states.items():
        if health is None:
            continue
        tag = {} if rover is None else {"rover": rover}
        # Same events, in the same order, as mqtt_receiver emits per message.
        await bus.emit("evt.health", data=health, **tag)
        await bus.emit("evt.health.px4", data=health.px4, **tag)
        for key in list(cache._updated_at):
            if key[0] == rover:
                cache._updated_at[key] -= age_s
    return cache


def send(cmd_type: str, params: dict, states: dict, reg: RoverRegistry | None,
         rover: Any = MISSING) -> tuple[str | None, RecordingMqtt, RecordingGate]:
    """Send one command through the gateway. Return the refusal (or None), the broker double and the gate."""
    async def run() -> tuple[str | None, RecordingMqtt, RecordingGate]:
        bus = EventBus()
        cache = await cache_with(bus, states)
        mqtt = RecordingMqtt()
        gate = RecordingGate(cache, {}, reg)
        gateway = CommandGateway(bus, mqtt, gate, {}, reg)
        try:
            await gateway.send_command(cmd_type, params, rover=rover)
        except ValueError as exc:
            return str(exc), mqtt, gate
        return None, mqtt, gate
    return asyncio.run(run())


def _command(payload: bytes) -> pb.RoverCommand:
    command = pb.RoverCommand()
    command.ParseFromString(payload)
    return command


# ── A command is published on its rover's topic only ────────────────


def test_the_matrix_covers_every_command_type_the_gate_accepts():
    assert set(ACCEPTED) == set(CMD_TYPE_MAP) - {"set_param"}
    assert len(ACCEPTED) == 14


@pytest.mark.parametrize("target", IDS)
@pytest.mark.parametrize("cmd_type", sorted(ACCEPTED))
def test_one_publish_on_the_named_rovers_topic(cmd_type, target):
    params, health = ACCEPTED[cmd_type]
    # Both rovers fresh and in a state that accepts the command: only the
    # target decides where it goes.
    states = {rover: (health(), 0.0) for rover in IDS}
    refusal, mqtt, gate = send(cmd_type, params, states, registry(*IDS), rover=target)
    assert refusal is None
    assert len(mqtt.published) == 1
    topic, payload, qos = mqtt.published[0]
    legacy = TOPIC_MAP[cmd_type]
    assert topic == f"rover/{target}/" + legacy[len("rover/"):]
    assert qos == (0 if cmd_type == "drive" else 2)
    assert _command(payload).cmd_type == CMD_TYPE_MAP[cmd_type]
    assert gate.asked == [(cmd_type, target)]


def test_arm_rover_a():
    states = {"a": (samples.ready(), 0.0), "b": (samples.ready(), 0.0)}
    refusal, mqtt, _ = send("arm", {}, states, registry("a", "b"), rover="a")
    assert refusal is None
    assert [(topic, qos) for topic, _, qos in mqtt.published] == [("rover/a/cmd/arm", 2)]


def test_drive():
    states = {"a": (samples.armed_with_warning(), 0.0), "b": (samples.armed_with_warning(), 0.0)}
    refusal, mqtt, _ = send("drive", {"speed_ms": 0.3, "steering": 0.0}, states,
                            registry("a", "b"), rover="b")
    assert refusal is None
    assert [(topic, qos) for topic, _, qos in mqtt.published] == [("rover/b/cmd/drive", 0)]
    assert not any(topic.startswith("rover/a/") for topic, _, _ in mqtt.published)


def test_set_param_stays_refused_with_a_named_target():
    states = {"a": (samples.ready(), 0.0)}
    refusal, mqtt, gate = send("set_param", {"param_name": "X", "param_value": "1"}, states,
                               registry("a", "b"), rover="a")
    assert refusal == "Safety gate rejected: Unknown command type: set_param"
    assert mqtt.published == []
    assert gate.asked == [("set_param", "a")]


def test_a_configured_topic_keeps_its_single_rover_form():
    # cmd_gateway.topics in the config stays rover/cmd/...; the id goes in when published.
    async def run() -> RecordingMqtt:
        bus = EventBus()
        cache = await cache_with(bus, {"a": (samples.network_home(), 0.0)})
        mqtt = RecordingMqtt()
        reg = registry("a")
        gateway = CommandGateway(bus, mqtt, SafetyGate(cache, {}, reg),
                                 {"topics": {"network": "rover/cmd/net2"}}, reg)
        await gateway.send_command("set_network_mode", {"mode": "rover"}, rover="a")
        return mqtt
    assert [topic for topic, _, _ in asyncio.run(run()).published] == ["rover/a/cmd/net2"]


def test_a_configured_topic_that_cannot_carry_an_id_stops_the_start():
    reg = registry("a")
    with pytest.raises(ValueError, match="test/net"):
        CommandGateway(EventBus(), RecordingMqtt(), SafetyGate(None, {}, reg),
                       {"topics": {"network": "test/net"}}, reg)


# ── Every command names one rover ────────────────────────────────────


BAD_TARGETS = [
    pytest.param(MISSING, id="no-rover"),
    pytest.param(None, id="null"),
    pytest.param("c", id="unlisted"),
    pytest.param("", id="empty"),
    pytest.param("A", id="upper-case"),
    pytest.param("rover/a", id="topic"),
    pytest.param(["a", "b"], id="several"),
    pytest.param(["a"], id="list-of-one"),
    pytest.param({"id": "a"}, id="mapping"),
    pytest.param(1, id="number"),
]


@pytest.mark.parametrize("target", BAD_TARGETS)
@pytest.mark.parametrize("cmd_type", sorted(CMD_TYPE_MAP))
def test_a_bad_target_publishes_nothing_and_never_reaches_the_gate(cmd_type, target):
    params, health = ACCEPTED.get(cmd_type, ({}, samples.ready))
    states = {rover: (health(), 0.0) for rover in IDS}
    refusal, mqtt, gate = send(cmd_type, params, states, registry(*IDS), rover=target)
    assert refusal is not None
    assert mqtt.published == []
    assert gate.asked == []


def test_no_rover_named():
    refusal, mqtt, _ = send("arm", {}, {"a": (samples.ready(), 0.0)}, registry("a", "b"))
    assert refusal == "Name a rover: a command needs 'rover' set to one of a, b"
    assert mqtt.published == []


def test_unlisted_rover():
    refusal, mqtt, _ = send("arm", {}, {"a": (samples.ready(), 0.0)}, registry("a", "b"), rover="c")
    assert refusal == "Rover 'c' is not listed; listed: a, b"
    assert mqtt.published == []


def test_several_rovers_named():
    refusal, mqtt, _ = send("estop", {}, {}, registry("a", "b"), rover=["a", "b"])
    assert "exactly one rover" in refusal
    assert mqtt.published == []


def test_the_refusal_is_a_target_error():
    async def run() -> None:
        reg = registry("a")
        gateway = CommandGateway(EventBus(), RecordingMqtt(),
                                 SafetyGate(TelemetryCache(EventBus(), {}), {}, reg), {}, reg)
        await gateway.send_command("estop", {})
    with pytest.raises(TargetError):
        asyncio.run(run())


def test_single_rover_mode_refuses_a_named_rover_and_publishes_as_today():
    states = {None: (samples.ready(), 0.0)}
    refusal, mqtt, gate = send("arm", {}, states, None, rover="a")
    assert "no rovers list" in refusal
    assert mqtt.published == [] and gate.asked == []

    refusal, mqtt, gate = send("arm", {}, states, None)
    assert refusal is None
    assert [(topic, qos) for topic, _, qos in mqtt.published] == [("rover/cmd/arm", 2)]
    assert gate.asked == [("arm", None)]


# ── Safety gate per rover ────────────────────────────────────────────


def test_a_is_silent_b_is_healthy():
    states = {"a": (samples.ready(), 20.0), "b": (samples.ready(), 0.0)}
    refusal, mqtt, _ = send("arm", {}, states, registry("a", "b"), rover="a")
    assert refusal == "Safety gate rejected: Telemetry stale — cannot arm"
    assert mqtt.published == []
    # The same state, the command for b: b's own telemetry decides.
    refusal, mqtt, _ = send("arm", {}, states, registry("a", "b"), rover="b")
    assert refusal is None and mqtt.published[0][0] == "rover/b/cmd/arm"


def test_a_never_heard_from_b_is_healthy():
    states = {"b": (samples.ready(), 0.0)}
    refusal, mqtt, _ = send("arm", {}, states, registry("a", "b"), rover="a")
    assert refusal == "Safety gate rejected: Telemetry stale — cannot arm"
    assert mqtt.published == []


@pytest.mark.parametrize("cmd_type, params, reason", [
    ("drive", {"speed_ms": 0.3}, "Not armed — cannot drive"),
    ("nav_goal", {"latitude": 1.0, "longitude": 2.0}, "Not armed — cannot navigate"),
])
def test_b_armed_a_not(cmd_type, params, reason):
    states = {"a": (samples.ready(), 0.0), "b": (samples.armed_with_warning(), 0.0)}
    refusal, mqtt, _ = send(cmd_type, params, states, registry("a", "b"), rover="a")
    assert refusal == f"Safety gate rejected: {reason}"
    assert mqtt.published == []


def test_a_armed_b_not_refuses_what_b_armed_would_allow():
    # The other way round: a's armed state does not let a Wi-Fi change for a through.
    states = {"a": (samples.network_armed(), 0.0), "b": (samples.network_home(), 0.0)}
    refusal, mqtt, _ = send("set_network_mode", {"mode": "rover"}, states, registry("a", "b"), rover="a")
    assert refusal is not None and "Disarm" in refusal
    assert mqtt.published == []


@pytest.mark.parametrize("cmd_type, verb", [
    ("estop", "estop"), ("disarm", "disarm"), ("cancel_goal", "cancel_goal"), ("record", "record")])
@pytest.mark.parametrize("a_state", ["stale", "never heard"])
def test_e_stop_with_stale_telemetry(cmd_type, verb, a_state):
    states = {"b": (samples.ready(), 0.0)}
    if a_state == "stale":
        states["a"] = (samples.ready(), 20.0)
    refusal, mqtt, _ = send(cmd_type, {}, states, registry("a", "b"), rover="a")
    assert refusal is None
    assert [topic for topic, _, _ in mqtt.published] == [f"rover/a/cmd/{verb}"]


@pytest.mark.parametrize("cmd_type", ["estop", "disarm", "cancel_goal", "record"])
def test_the_bypass_holds_for_a_listed_rover_only(cmd_type):
    # The gateway never asks for an unlisted rover; the gate refuses it anyway.
    async def run() -> tuple[bool, str]:
        reg = registry("a", "b")
        return await SafetyGate(TelemetryCache(EventBus(), {}), {}, reg).check(cmd_type, {}, rover="c")
    assert asyncio.run(run()) == (False, "Rover 'c' is not listed")


def test_the_gate_reads_only_the_target_rovers_slots():
    # b is armed and fresh; a never sent anything. Every rule that needs
    # telemetry refuses a's command.
    states = {"b": (samples.armed_with_warning(), 0.0)}
    for cmd_type, (params, _) in ACCEPTED.items():
        if cmd_type in ("estop", "disarm", "cancel_goal", "record"):
            continue
        refusal, mqtt, _ = send(cmd_type, params, states, registry("a", "b"), rover="a")
        assert refusal is not None, cmd_type
        assert mqtt.published == [], cmd_type


# ── An ACK counts only from the rover that was commanded ─────────────


async def _tracked(reg: RoverRegistry, timeout_s: float = 5.0) -> tuple[EventBus, CommandGateway, AckTracker, list]:
    bus = EventBus()
    cache = await cache_with(bus, {rover: (samples.ready(), 0.0) for rover in reg.ids})
    tracker = AckTracker(bus, {"ack_timeout_s": timeout_s})
    resolved: list[dict] = []

    async def on_resolved(**record):
        resolved.append(record)
    bus.subscribe("evt.cmd_ack_resolved", on_resolved)
    gateway = CommandGateway(bus, RecordingMqtt(), SafetyGate(cache, {}, reg), {}, reg)
    return bus, gateway, tracker, resolved


def _ack(cmd_id: str) -> pb.CommandAck:
    return pb.CommandAck(cmd_id=cmd_id, cmd_type=pb.CMD_ARM, status=pb.ACK_ACCEPTED, message="armed")


def test_ack_from_the_right_rover():
    async def run() -> tuple:
        bus, gateway, tracker, resolved = await _tracked(registry("a", "b"))
        c1 = await gateway.send_command("arm", {}, rover="a")
        await bus.emit("evt.cmd_ack", data=_ack(c1), rover="a")
        return c1, tracker._pending, tracker.get_history("a"), resolved
    c1, pending, history, resolved = asyncio.run(run())
    assert c1 not in pending
    assert (history[0]["cmd_id"], history[0]["ack_status"], history[0]["rover"]) == (c1, "ACK_ACCEPTED", "a")
    assert [(r["ack_status"], r["rover"]) for r in resolved] == [("SENT", "a"), ("ACK_ACCEPTED", "a")]


def test_ack_from_the_wrong_rover(caplog):
    async def run() -> tuple:
        bus, gateway, tracker, resolved = await _tracked(registry("a", "b"), timeout_s=0.3)
        c1 = await gateway.send_command("arm", {}, rover="a")
        with caplog.at_level(logging.WARNING, logger="cc.ack_tracker"):
            await bus.emit("evt.cmd_ack", data=_ack(c1), rover="b")
        still_pending = c1 in tracker._pending
        after_wrong = [dict(r) for r in resolved]
        for _ in range(40):
            if c1 not in tracker._pending:
                break
            await asyncio.sleep(0.05)
        return c1, still_pending, after_wrong, tracker.get_history("a"), tracker.get_history("b")

    c1, still_pending, after_wrong, history_a, history_b = asyncio.run(run())
    assert still_pending
    assert [r["ack_status"] for r in after_wrong] == ["SENT"]
    line = next(r.getMessage() for r in caplog.records if r.name == "cc.ack_tracker")
    assert c1 in line and "'a'" in line and "'b'" in line
    # a never answered: the command timed out as usual.
    assert (history_a[0]["cmd_id"], history_a[0]["ack_status"], history_a[0]["message"]) == (
        c1, "ACK_FAILED", "ACK timeout")
    assert history_b == []


def test_history_names_the_rover():
    async def run() -> AckTracker:
        bus, gateway, tracker, _ = await _tracked(registry("a", "b"))
        await gateway.send_command("arm", {}, rover="a")
        await gateway.send_command("estop", {}, rover="b")
        await gateway.send_command("disarm", {}, rover="a")
        await tracker.record_local_rejection("arm", "Safety gate rejected: x", rover="b")
        return tracker
    tracker = asyncio.run(run())
    assert [(r["cmd_type"], r["rover"]) for r in tracker.get_history("a")] == [("disarm", "a"), ("arm", "a")]
    assert [(r["cmd_type"], r["rover"]) for r in tracker.get_history("b")] == [("arm", "b"), ("estop", "b")]
    assert tracker.get_history() == []   # no anonymous rover in multi-rover mode


def test_single_rover_history_records_carry_no_rover_key():
    async def run() -> AckTracker:
        bus = EventBus()
        cache = await cache_with(bus, {None: (samples.ready(), 0.0)})
        tracker = AckTracker(bus, {})
        gateway = CommandGateway(bus, RecordingMqtt(), SafetyGate(cache, {}), {})
        c1 = await gateway.send_command("arm", {})
        await bus.emit("evt.cmd_ack", data=_ack(c1))
        await tracker.record_local_rejection("drive", "x")
        return tracker
    history = asyncio.run(run()).get_history()
    assert len(history) == 2
    assert all("rover" not in record for record in history)
    assert set(history[1]) == {"cmd_id", "cmd_type", "ack_status", "message", "round_trip_ms"}


def test_history_length_is_per_rover():
    async def run() -> AckTracker:
        tracker = AckTracker(EventBus(), {})
        await tracker.record_local_rejection("arm", "b's", rover="b")
        for _ in range(HISTORY_LENGTH + 10):
            await tracker.record_local_rejection("arm", "a's", rover="a")
        return tracker
    tracker = asyncio.run(run())
    assert len(tracker.get_history("a")) == HISTORY_LENGTH
    assert [r["message"] for r in tracker.get_history("b")] == ["b's"]


def test_single_rover_history_keeps_the_last_fifty():
    async def run() -> AckTracker:
        tracker = AckTracker(EventBus(), {})
        for index in range(60):
            await tracker.record_local_rejection("arm", str(index))
        return tracker
    history = asyncio.run(run()).get_history()
    assert [r["message"] for r in history] == [str(i) for i in range(59, 9, -1)]
