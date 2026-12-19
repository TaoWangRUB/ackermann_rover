"""Multi-rover state: subscriptions, routing, cache, InfluxDB tag, alerts (spec control-center, rover-identity)."""
import asyncio
import json
import logging

import pytest

from cc.alert_notifier import AlertNotifier
from cc.event_bus import EventBus
from cc.influxdb_writer import InfluxDBWriter
from cc.mqtt_receiver import MQTTReceiver
from cc.rovers import RoverRegistry
from cc.telemetry_cache import TelemetryCache
from proto import rover_health_pb2 as pb
from tests import ego_samples
from tests import health_samples as samples

LEGACY_SUBSCRIPTIONS = [
    {"topic": "rover/health/#", "qos": 0},
    {"topic": "rover/alerts", "qos": 1},
    {"topic": "rover/cmd/ack", "qos": 1},
]


def registry(*ids: str) -> RoverRegistry:
    return RoverRegistry.from_config({"rovers": [{"id": rover_id} for rover_id in ids]})


class _Message:
    def __init__(self, topic: str, payload: bytes) -> None:
        self.topic = topic
        self.payload = payload


class RecordingClient:
    """Stands in for the paho client in _on_connect: records each subscribe."""

    def __init__(self) -> None:
        self.subscribed: list[tuple[str, int]] = []

    def subscribe(self, topic: str, qos: int = 0) -> None:
        self.subscribed.append((topic, qos))


def subscribed(reg: RoverRegistry | None) -> list[tuple[str, int]]:
    receiver = MQTTReceiver(EventBus(), {"subscriptions": LEGACY_SUBSCRIPTIONS}, reg)
    client = RecordingClient()
    receiver._on_connect(client, None, None, 0)
    return client.subscribed


def health_with_battery(volts: float, armed: bool = False) -> pb.RoverHealth:
    health = samples.ready()
    health.px4.battery_voltage_v = volts
    health.px4.armed = armed
    return health


# ── Subscriptions ────────────────────────────────────────────────────


def test_listed_rovers_are_subscribed_by_name_and_nothing_else_under_rover():
    assert subscribed(registry("a", "b")) == [
        ("rover/a/health/#", 0), ("rover/a/alerts", 1), ("rover/a/cmd/ack", 1),
        ("rover/b/health/#", 0), ("rover/b/alerts", 1), ("rover/b/cmd/ack", 1),
    ]


def test_no_wildcard_for_the_rover_id():
    for topic, _ in subscribed(registry("a", "b", "c")):
        assert "+" not in topic
        assert topic.split("/")[1] in ("a", "b", "c")


def test_single_rover_control_center_subscribes_as_today():
    expected = [("rover/health/#", 0), ("rover/alerts", 1), ("rover/cmd/ack", 1)]
    assert subscribed(None) == expected
    assert subscribed(RoverRegistry.single()) == expected


def test_a_subscription_that_cannot_carry_an_id_stops_the_start():
    with pytest.raises(ValueError, match="other/topic"):
        MQTTReceiver(EventBus(), {"subscriptions": [{"topic": "other/topic"}]}, registry("a"))


# ── Routing ──────────────────────────────────────────────────────────


def deliver(reg: RoverRegistry | None, messages: list[tuple[str, bytes]]) -> list[tuple[str, dict]]:
    """Feed messages to the receiver as paho would; return (event, kwargs) emitted."""
    events: list[tuple[str, dict]] = []

    async def run() -> None:
        bus = EventBus()
        for name in ("evt.health", "evt.health.cam", "evt.health.px4", "evt.health.jetson",
                     "evt.ego", "evt.ego_costmap", "evt.ego_semantic_map", "evt.alert",
                     "evt.px4_hw", "evt.cmd_ack"):
            async def record(_name=name, **kwargs):
                events.append((_name, kwargs))
            bus.subscribe(name, record)
        receiver = MQTTReceiver(bus, {}, reg)
        receiver._loop = asyncio.get_running_loop()
        for topic, payload in messages:
            await asyncio.get_running_loop().run_in_executor(
                None, receiver._on_message, None, None, _Message(topic, payload))
        for _ in range(20):
            await asyncio.sleep(0.01)

    asyncio.run(run())
    return events


def all_topics_of(prefix: str) -> list[tuple[str, bytes]]:
    health = samples.ready().SerializeToString()
    return [
        (f"{prefix}health/overall", health),
        (f"{prefix}health/ego", ego_samples.navigating().SerializeToString()),
        (f"{prefix}health/ego_costmap", ego_samples.warehouse().SerializeToString()),
        (f"{prefix}alerts", health),
        (f"{prefix}health/px4_hw", json.dumps({"cpu_load_pct": 10.0}).encode()),
        (f"{prefix}cmd/ack", pb.CommandAck(cmd_id="c1").SerializeToString()),
    ]


def test_events_carry_the_rover_they_came_from():
    events = deliver(registry("a", "b"), all_topics_of("rover/b/"))
    names = {name for name, _ in events}
    assert names == {"evt.health", "evt.health.cam", "evt.health.px4", "evt.health.jetson",
                     "evt.ego", "evt.ego_costmap", "evt.alert", "evt.px4_hw", "evt.cmd_ack"}
    assert all(kwargs["rover"] == "b" for _, kwargs in events)


# A listed rover's alert, sent last: it arrives, so the messages before it had
# their chance and were dropped, not merely late.
MARKER = ("rover/a/alerts", pb.RoverHealth(active_alerts=["MARK"]).SerializeToString())


def test_a_message_of_an_unlisted_id_is_dropped_and_nothing_is_emitted():
    events = deliver(registry("a", "b"), all_topics_of("rover/c/") + [MARKER])
    assert [(name, kwargs["rover"]) for name, kwargs in events] == [("evt.alert", "a")]


def test_a_message_without_an_id_is_dropped_in_multi_rover_mode():
    events = deliver(registry("a", "b"), all_topics_of("rover/") + [MARKER])
    assert [(name, kwargs["rover"]) for name, kwargs in events] == [("evt.alert", "a")]


def test_single_rover_events_carry_no_rover_key():
    events = deliver(None, all_topics_of("rover/"))
    assert len(events) >= 9
    assert all("rover" not in kwargs for _, kwargs in events)
    # A prefixed topic means nothing to a single-rover Control Center.
    marker = ("rover/alerts", MARKER[1])
    assert [name for name, _ in deliver(None, all_topics_of("rover/a/") + [marker])] == ["evt.alert"]


# ── Per-rover latest-value store ─────────────────────────────────────


def test_one_rover_goes_silent():
    async def run() -> tuple:
        bus = EventBus()
        cache = TelemetryCache(bus, {"stale_threshold_s": 15.0})
        for rover in ("a", "b"):
            await bus.emit("evt.health", data=samples.ready(), rover=rover)
        # a stopped 20 s ago; b just delivered again.
        cache._updated_at[("a", "health")] -= 20.0
        a = await cache.get("health", rover="a")
        b = await cache.get("health", rover="b")
        a_effective = await cache.get_effective_health("a")
        b_effective = await cache.get_effective_health("b")
        return a[1], b[1], a_effective[1], b_effective[1], cache.is_stale("health", "a"), \
            cache.is_stale("health", "b")

    a_stale, b_stale, a_eff, b_eff, a_sync, b_sync = asyncio.run(run())
    assert (a_stale, a_eff, a_sync) == (True, True, True)
    assert (b_stale, b_eff, b_sync) == (False, False, False)


def test_same_message_kind_from_two_rovers():
    async def run() -> tuple:
        bus = EventBus()
        cache = TelemetryCache(bus, {})
        await bus.emit("evt.health", data=health_with_battery(15.1), rover="a")
        await bus.emit("evt.health", data=health_with_battery(16.4), rover="b")
        await bus.emit("evt.health.px4", data=health_with_battery(16.3).px4, rover="b")
        a, _ = await cache.get_effective_health("a")
        b, _ = await cache.get_effective_health("b")
        a_px4, _ = await cache.get_effective_px4("a")
        anonymous, _ = await cache.get("health")
        return a, b, a_px4, anonymous, await cache.get_all("a")

    a, b, a_px4, anonymous, a_all = asyncio.run(run())
    assert a.px4.battery_voltage_v == pytest.approx(15.1)
    assert b.px4.battery_voltage_v == pytest.approx(16.3)  # b's own newer PX4 status
    assert a_px4.battery_voltage_v == pytest.approx(15.1)  # never b's
    assert anonymous is None
    assert set(a_all) == {"health"}


# ── InfluxDB: the rover tag ──────────────────────────────────────────


class FakeWriteApi:
    def __init__(self) -> None:
        self.records: list = []

    def write(self, bucket: str, record) -> None:
        self.records.append(record)


def lines_written(rover: str | None) -> list[str]:
    """Line protocol of one of each point the writer makes, for a rover (None: single mode)."""
    tag = {} if rover is None else {"rover": rover}

    async def run() -> list[str]:
        bus = EventBus()
        writer = InfluxDBWriter(bus, {})
        writer._write_api = FakeWriteApi()
        health = samples.check_battery_dark()
        alerts = pb.RoverHealth(active_alerts=["CAM_DISCONNECTED"], timestamp=5)
        await bus.emit("evt.health", data=health, **tag)
        await bus.emit("evt.alert", data=alerts, **tag)
        await bus.emit("evt.cmd_ack", data=pb.CommandAck(cmd_id="c1", message="ok"), **tag)
        await bus.emit("evt.px4_hw", data={"cpu_load_pct": 12.0}, **tag)
        return [record.to_line_protocol() for record in writer._write_api.records]
    return asyncio.run(run())


def test_points_tagged():
    lines = lines_written("a")
    measurements = sorted({line.split(",", 1)[0] for line in lines})
    assert measurements == ["rover_alerts", "rover_cam_telemetry", "rover_commands", "rover_telemetry"]
    # Telemetry, camera telemetry, alerts, command ACKs and PX4 hardware figures.
    assert len(lines) == 6
    for line in lines:
        assert "rover=a" in line.split(" ", 1)[0].split(",")[1:], line
    telemetry = [line for line in lines if line.startswith("rover_telemetry,")]
    assert telemetry[0].split(" ", 1)[0] == "rover_telemetry,rover=a,source=aggregator"


def test_no_rover_tag_without_a_rovers_list():
    lines = lines_written(None)
    assert len(lines) == 6
    assert all("rover=" not in line.split(" ", 1)[0] for line in lines)
    assert lines[-1].split(" ", 1)[0] == "rover_telemetry,source=px4_hw_monitor"


# ── Alerts per rover ─────────────────────────────────────────────────


def notified(reg: RoverRegistry | None, alerts: list[tuple[str | None, str]],
             monkeypatch, caplog) -> list[str]:
    """Raise each (rover, alert id) in turn, one second apart; return what the terminal channel said."""
    clock = iter(range(1000, 2000))
    monkeypatch.setattr("cc.alert_notifier.time.monotonic", lambda: float(next(clock)))

    async def run() -> None:
        bus = EventBus()
        AlertNotifier(bus, {"default_cooldown_s": 60,
                            "channels": {"terminal": {"enabled": True, "min_severity": "WARN"}}}, reg)
        for rover, alert_id in alerts:
            tag = {} if rover is None else {"rover": rover}
            await bus.emit("evt.alert", data=pb.RoverHealth(active_alerts=[alert_id]), **tag)

    with caplog.at_level(logging.WARNING, logger="cc.alert_notifier"):
        asyncio.run(run())
    return [record.getMessage().split("] ", 1)[1] for record in caplog.records
            if record.name == "cc.alert_notifier"]


def test_the_same_alert_on_two_rovers(monkeypatch, caplog):
    reg = RoverRegistry.from_config({"rovers": [{"id": "a", "name": "Arcanine"},
                                                {"id": "b", "name": "Bulbasaur"}]})
    assert notified(reg, [("a", "CAM_DISCONNECTED"), ("b", "CAM_DISCONNECTED")],
                    monkeypatch, caplog) == ["Arcanine: CAM_DISCONNECTED", "Bulbasaur: CAM_DISCONNECTED"]


def test_same_alert_twice_on_one_rover(monkeypatch, caplog):
    reg = RoverRegistry.from_config({"rovers": [{"id": "a", "name": "Arcanine"}, {"id": "b"}]})
    assert notified(reg, [("a", "CAM_DISCONNECTED"), ("a", "CAM_DISCONNECTED")],
                    monkeypatch, caplog) == ["Arcanine: CAM_DISCONNECTED"]


def test_single_rover_notification_is_unchanged(monkeypatch, caplog):
    assert notified(None, [(None, "CAM_DISCONNECTED"), (None, "CAM_DISCONNECTED")],
                    monkeypatch, caplog) == ["CAM_DISCONNECTED"]
