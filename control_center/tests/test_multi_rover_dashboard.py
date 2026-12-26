"""REST and WebSocket in multi-rover mode: the `rover` parameter, /api/rovers, /ws/fleet, hw_mode.

Each test runs the real dashboard on a free loopback port, with a recording
double for the broker client; nothing connects to a broker.
"""
import asyncio
import json
import socket
import urllib.error
import urllib.request
from typing import Any, Awaitable, Callable

import pytest

from cc import dashboard_server
from cc.ack_tracker import AckTracker
from cc.cmd_gateway import CommandGateway
from cc.dashboard_server import DashboardServer
from cc.ego import ego_to_dict
from cc.event_bus import EventBus
from cc.rovers import RoverRegistry
from cc.safety_gate import SafetyGate
from cc.telemetry_cache import TelemetryCache
from proto import rover_health_pb2 as pb
from tests import ego_samples
from tests import health_samples as samples

websockets = pytest.importorskip("websockets")

ROVER_GETS = ["/api/status", "/api/health/history", "/api/command/history", "/api/hw_mode",
              "/api/ego", "/api/ego_costmap", "/api/ego_semantic_map"]
ROVER_SOCKETS = ["/ws/health", "/ws/alerts", "/ws/cmd_ack", "/ws/ego", "/ws/ego_costmap",
                 "/ws/ego_semantic_map"]


def registry(*ids: str, names: dict | None = None) -> RoverRegistry | None:
    if not ids:
        return None
    names = names or {}
    return RoverRegistry.from_config({"rovers": [
        {"id": rover_id, **({"name": names[rover_id]} if rover_id in names else {})}
        for rover_id in ids]})


class RecordingMqtt:
    def __init__(self) -> None:
        self.published: list[tuple[str, bytes, int]] = []

    def publish(self, topic: str, payload: bytes, qos: int = 0) -> None:
        self.published.append((topic, payload, qos))


def _free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def _request(url: str, body: dict | None = None) -> tuple[int, Any]:
    data = None if body is None else json.dumps(body).encode()
    request = urllib.request.Request(url, data=data, headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(request, timeout=5) as response:
            return response.status, json.loads(response.read())
    except urllib.error.HTTPError as error:
        return error.code, json.loads(error.read())


class Running:
    """A dashboard with a gateway, gate, ACK tracker and cache, served on loopback."""

    def __init__(self, reg: RoverRegistry | None) -> None:
        self.port = _free_port()
        self.base = f"http://127.0.0.1:{self.port}"
        self.ws_base = f"ws://127.0.0.1:{self.port}"
        self.bus = EventBus()
        self.cache = TelemetryCache(self.bus, {"stale_threshold_s": 15.0})
        self.mqtt = RecordingMqtt()
        self.tracker = AckTracker(self.bus, {})
        self.gateway = CommandGateway(self.bus, self.mqtt, SafetyGate(self.cache, {}, reg), {}, reg)
        self.dashboard = DashboardServer(self.bus, self.cache, self.gateway, self.tracker,
                                         {"host": "127.0.0.1", "port": self.port}, reg)

    async def get(self, path: str) -> tuple[int, Any]:
        return await asyncio.get_running_loop().run_in_executor(None, _request, self.base + path)

    async def post(self, path: str, body: dict) -> tuple[int, Any]:
        return await asyncio.get_running_loop().run_in_executor(None, _request, self.base + path, body)

    async def health(self, rover: str | None, health: pb.RoverHealth) -> None:
        tag = {} if rover is None else {"rover": rover}
        await self.bus.emit("evt.health", data=health, **tag)
        await self.bus.emit("evt.health.px4", data=health.px4, **tag)


def serve(reg: RoverRegistry | None, scenario: Callable[[Running], Awaitable[Any]]) -> Any:
    async def run() -> Any:
        running = Running(reg)
        await running.dashboard.start()
        try:
            for _ in range(100):
                if running.dashboard._server.started:
                    break
                await asyncio.sleep(0.05)
            assert running.dashboard._server.started
            return await scenario(running)
        finally:
            await running.dashboard.stop()
            await running.dashboard._serve_task
    return asyncio.run(run())


async def refused(url: str) -> int | None:
    """The HTTP status that refused the handshake, or None when the socket opened."""
    try:
        async with websockets.connect(url, open_timeout=5):
            return None
    except websockets.exceptions.InvalidStatus as error:
        return error.response.status_code


def battery(volts: float, armed: bool = False) -> pb.RoverHealth:
    health = samples.armed_with_warning() if armed else samples.ready()
    health.px4.battery_voltage_v = volts
    return health


# ── /api/rovers ──────────────────────────────────────────────────────


def test_api_rovers_lists_id_and_name():
    reg = registry("arcanine", "bulbasaur", names={"arcanine": "Arcanine"})
    assert serve(reg, lambda r: r.get("/api/rovers")) == (200, {
        "multi": True,
        "rovers": [{"id": "arcanine", "name": "Arcanine"}, {"id": "bulbasaur", "name": "bulbasaur"}]})


def test_api_rovers_in_single_rover_mode():
    assert serve(None, lambda r: r.get("/api/rovers")) == (200, {"multi": False, "rovers": []})


# ── Rover-scoped requests name their rover ───────────────────────────


def test_request_without_a_rover():
    async def scenario(r: Running) -> dict:
        answers = {}
        for path in ROVER_GETS:
            for query in ("", "?rover=c", "?rover=a&rover=b", "?rover="):
                answers[path + query] = await r.get(path + query)
        answers["POST /api/hw_mode"] = await r.post("/api/hw_mode", {"px4": "mock"})
        return answers

    for request, (status, body) in serve(registry("a", "b"), scenario).items():
        assert status == 400, request
        assert body["rovers"] == ["a", "b"], request
        assert body["error"], request


def test_get_api_ego_without_rover_is_400_with_the_valid_ids():
    status, body = serve(registry("a", "b"), lambda r: r.get("/api/ego"))
    assert status == 400
    assert body == {"error": "Name one rover: rover=<id>", "rovers": ["a", "b"]}


def test_socket_without_a_rover():
    async def scenario(r: Running) -> dict:
        result = {}
        for path in ROVER_SOCKETS:
            for query in ("", "?rover=c", "?rover=a&rover=b"):
                result[path + query] = await refused(r.ws_base + path + query)
            result[path + "?rover=a"] = await refused(r.ws_base + path + "?rover=a")
        return result

    for url, status in serve(registry("a", "b"), scenario).items():
        if url.endswith("?rover=a"):
            assert status is None, url      # a listed rover: the socket opens
        else:
            assert status == 403, url       # refused before it opened


def test_two_operators_at_once():
    async def scenario(r: Running) -> tuple:
        async with websockets.connect(f"{r.ws_base}/ws/health?rover=a") as tab_a, \
                websockets.connect(f"{r.ws_base}/ws/health?rover=b") as tab_b, \
                websockets.connect(f"{r.ws_base}/ws/cmd_ack?rover=a") as acks_a, \
                websockets.connect(f"{r.ws_base}/ws/cmd_ack?rover=b") as acks_b:
            await r.health("a", battery(15.1, armed=True))
            await r.health("b", battery(16.4, armed=True))
            seen_a = json.loads(await asyncio.wait_for(tab_a.recv(), 5))
            seen_b = json.loads(await asyncio.wait_for(tab_b.recv(), 5))
            # Each tab commands its own rover; tab b sent last.
            sent_a = await r.post("/api/command", {"cmd_type": "drive", "rover": "a",
                                                   "params": {"speed_ms": 0.2}})
            sent_b = await r.post("/api/command", {"cmd_type": "estop", "rover": "b"})
            sent_a2 = await r.post("/api/command", {"cmd_type": "disarm", "rover": "a"})
            ack_a = json.loads(await asyncio.wait_for(acks_a.recv(), 5))
            ack_b = json.loads(await asyncio.wait_for(acks_b.recv(), 5))
            nothing_more = []
            for ws in (tab_a, tab_b, acks_a, acks_b):
                try:
                    nothing_more.append(await asyncio.wait_for(ws.recv(), 0.3))
                except asyncio.TimeoutError:
                    pass
        return seen_a, seen_b, (sent_a, sent_b, sent_a2), ack_a, ack_b, nothing_more, r.mqtt.published

    seen_a, seen_b, sent, ack_a, ack_b, nothing_more, published = serve(registry("a", "b"), scenario)
    assert seen_a["px4"]["batteryVoltageV"] == pytest.approx(15.1)
    assert seen_b["px4"]["batteryVoltageV"] == pytest.approx(16.4)
    assert all(status == 200 and body["status"] == "sent" for status, body in sent)
    assert [(topic, qos) for topic, _, qos in published] == [
        ("rover/a/cmd/drive", 0), ("rover/b/cmd/estop", 2), ("rover/a/cmd/disarm", 2)]
    assert (ack_a["cmd_type"], ack_a["rover"]) == ("disarm", "a")
    assert (ack_b["cmd_type"], ack_b["rover"]) == ("estop", "b")
    assert nothing_more == []


def test_same_message_kind_from_two_rovers_over_rest():
    async def scenario(r: Running) -> tuple:
        await r.health("a", battery(15.1))
        await r.health("b", battery(16.4))
        await r.bus.emit("evt.px4_hw", data={"cpu_load_pct": 33.0}, rover="b")
        await r.bus.emit("evt.ego", data=ego_samples.navigating(), rover="b")
        return (await r.get("/api/status?rover=a"), await r.get("/api/status?rover=b"),
                await r.get("/api/health/history?rover=a"), await r.get("/api/ego?rover=a"),
                await r.get("/api/ego?rover=b"))

    status_a, status_b, history_a, ego_a, ego_b = serve(registry("a", "b"), scenario)
    assert status_a[1]["health"]["data"]["px4"]["batteryVoltageV"] == pytest.approx(15.1)
    assert status_b[1]["health"]["data"]["px4"]["batteryVoltageV"] == pytest.approx(16.4)
    assert "cpuLoadPct" not in status_a[1]["health"]["data"]["px4"]   # b's PX4 figures stay b's
    assert status_b[1]["health"]["data"]["px4"]["cpuLoadPct"] == 33.0
    assert history_a[1]["health"]["px4"]["batteryVoltageV"] == pytest.approx(15.1)
    assert ego_a == (200, {})                                         # a has sent no ego yet
    assert ego_b == (200, ego_to_dict(ego_samples.navigating()))


def test_a_rover_with_no_data_yet_gets_todays_empty_answers():
    async def scenario(r: Running) -> list:
        await r.health("b", battery(16.4))
        return [await r.get(f"{path}?rover=a") for path in ROVER_GETS]

    answers = dict(zip(ROVER_GETS, serve(registry("a", "b"), scenario)))
    assert answers["/api/status"] == (200, {"health": {"data": None, "stale": True}})
    assert answers["/api/health/history"] == (200, {})
    assert answers["/api/command/history"] == (200, [])
    for path in ("/api/hw_mode", "/api/ego", "/api/ego_costmap", "/api/ego_semantic_map"):
        assert answers[path] == (200, {}), path


def test_single_rover_mode_refuses_a_rover():
    async def scenario(r: Running) -> tuple:
        with_rover = {path: await r.get(path + "?rover=a") for path in ROVER_GETS}
        with_rover["POST /api/hw_mode"] = await r.post("/api/hw_mode?rover=a", {"px4": "mock"})
        without = {path: await r.get(path) for path in ROVER_GETS}
        sockets = {path: (await refused(r.ws_base + path + "?rover=a"), await refused(r.ws_base + path))
                   for path in ROVER_SOCKETS}
        fleet = await refused(r.ws_base + "/ws/fleet")
        return with_rover, without, sockets, fleet

    with_rover, without, sockets, fleet = serve(None, scenario)
    for path, (status, body) in with_rover.items():
        assert (status, body["rovers"]) == (400, []), path
    for path, (status, _) in without.items():
        assert status == 200, path
    assert without["/api/hw_mode"][1] == {}
    for path, (with_param, without_param) in sockets.items():
        assert (with_param, without_param) == (403, None), path
    assert fleet == 403          # no such socket in single-rover mode, as before


# ── Commands over REST ───────────────────────────────────────────────


def test_post_command_without_rover_is_rejected_and_nothing_is_published():
    async def scenario(r: Running) -> tuple:
        await r.health("a", battery(15.0))
        answers = [
            await r.post("/api/command", {"cmd_type": "arm"}),
            await r.post("/api/command", {"cmd_type": "arm", "rover": None}),
            await r.post("/api/command", {"cmd_type": "arm", "rover": "c"}),
            await r.post("/api/command", {"cmd_type": "estop", "rover": ["a", "b"]}),
        ]
        histories = (await r.get("/api/command/history?rover=a"), await r.get("/api/command/history?rover=b"))
        return answers, histories, r.mqtt.published

    answers, histories, published = serve(registry("a", "b"), scenario)
    for status, body in answers:
        assert status == 200 and body["status"] == "rejected"
    assert answers[0][1]["error"] == "Name a rover: a command needs 'rover' set to one of a, b"
    assert "not listed" in answers[2][1]["error"]
    assert "exactly one rover" in answers[3][1]["error"]
    assert published == []
    assert histories == ((200, []), (200, []))


def test_post_command_with_rover_in_the_address_is_refused():
    async def scenario(r: Running) -> tuple:
        await r.health("a", battery(15.0))
        answer = await r.post("/api/command?rover=a", {"cmd_type": "estop", "rover": "a"})
        return answer, r.mqtt.published
    (status, body), published = serve(registry("a", "b"), scenario)
    assert status == 400 and body["rovers"] == ["a", "b"]
    assert published == []


def test_a_gate_rejection_is_recorded_under_its_rover():
    async def scenario(r: Running) -> tuple:
        answer = await r.post("/api/command", {"cmd_type": "arm", "rover": "a"})
        return answer, await r.get("/api/command/history?rover=a"), await r.get("/api/command/history?rover=b")
    (status, body), (_, history_a), (_, history_b) = serve(registry("a", "b"), scenario)
    assert body == {"error": "Safety gate rejected: Telemetry stale — cannot arm", "status": "rejected"}
    assert [(r["ack_status"], r["rover"]) for r in history_a] == [("ACK_REJECTED", "a")]
    assert history_b == []


def test_single_rover_mode_rejects_a_rover_in_the_command_body_like_any_local_rejection():
    async def scenario(r: Running) -> tuple:
        await r.health(None, battery(15.0))
        rejected = await r.post("/api/command", {"cmd_type": "arm", "rover": "a"})
        sent = await r.post("/api/command", {"cmd_type": "arm"})
        return rejected, sent, await r.get("/api/command/history"), r.mqtt.published

    (_, rejected), (_, sent), (_, history), published = serve(None, scenario)
    assert rejected["status"] == "rejected" and "no rovers list" in rejected["error"]
    assert sent["status"] == "sent"
    assert [topic for topic, _, _ in published] == ["rover/cmd/arm"]
    assert [r["ack_status"] for r in history] == ["SENT", "ACK_REJECTED"]
    assert all("rover" not in record for record in history)


# ── Hardware mode per rover ──────────────────────────────────────────


def test_report_for_one_rover():
    async def scenario(r: Running) -> tuple:
        posted = await r.post("/api/hw_mode?rover=a", {"px4": "mock", "camera": "hw", "x": "bad"})
        return posted, await r.get("/api/hw_mode?rover=a"), await r.get("/api/hw_mode?rover=b")
    posted, a, b = serve(registry("a", "b"), scenario)
    assert posted == (200, {"px4": "mock", "camera": "hw"})
    assert a == (200, {"px4": "mock", "camera": "hw"})
    assert b == (200, {})           # unreported, not a's mode


def test_single_rover_hw_mode_as_today():
    async def scenario(r: Running) -> tuple:
        return await r.post("/api/hw_mode", {"px4": "mock"}), await r.get("/api/hw_mode")
    assert serve(None, scenario) == ((200, {"px4": "mock"}), (200, {"px4": "mock"}))


# ── Fleet summary ────────────────────────────────────────────────────


def test_connect():
    async def scenario(r: Running) -> dict:
        await r.health("a", battery(15.0))
        async with websockets.connect(f"{r.ws_base}/ws/fleet") as fleet:
            return json.loads(await asyncio.wait_for(fleet.recv(), 5))

    reg = registry("a", "b", names={"a": "Arcanine"})
    assert serve(reg, scenario) == {"rovers": [
        {"id": "a", "name": "Arcanine", "fresh": True, "armed": False, "readiness": "READY"},
        {"id": "b", "name": "b", "fresh": False, "armed": False, "readiness": ""},
    ]}


def test_rover_arms():
    async def scenario(r: Running) -> tuple:
        await r.health("a", battery(15.0))
        await r.health("b", battery(16.0))
        async with websockets.connect(f"{r.ws_base}/ws/fleet") as fleet:
            first = json.loads(await asyncio.wait_for(fleet.recv(), 5))
            await r.health("b", battery(16.0, armed=True))
            second = json.loads(await asyncio.wait_for(fleet.recv(), 5))
        return first, second

    first, second = serve(registry("a", "b"), scenario)
    assert [rover["armed"] for rover in first["rovers"]] == [False, False]
    assert second["rovers"][1] == {"id": "b", "name": "b", "fresh": True, "armed": True, "readiness": "ARMED"}
    assert second["rovers"][0] == first["rovers"][0]       # a as before
    for rover in second["rovers"]:
        assert set(rover) == {"id", "name", "fresh", "armed", "readiness"}   # no map, plan or camera


def test_an_unchanged_summary_is_not_sent_again():
    async def scenario(r: Running) -> list:
        await r.health("a", battery(15.0))
        async with websockets.connect(f"{r.ws_base}/ws/fleet") as fleet:
            await asyncio.wait_for(fleet.recv(), 5)
            await r.health("a", battery(15.2))       # a new battery value: no field of the summary
            await r.health("a", battery(15.3))
            extra = []
            try:
                extra.append(await asyncio.wait_for(fleet.recv(), 0.3))
            except asyncio.TimeoutError:
                pass
        return extra
    assert serve(registry("a", "b"), scenario) == []


def test_a_rover_turning_stale_is_sent_without_an_event(monkeypatch):
    # Silence makes no event: the timer notices it. A short period keeps the test quick.
    monkeypatch.setattr(dashboard_server, "FLEET_CHECK_PERIOD_S", 0.05)

    async def scenario(r: Running) -> tuple:
        await r.health("a", battery(15.0))
        await r.health("b", battery(16.0))
        async with websockets.connect(f"{r.ws_base}/ws/fleet") as fleet:
            first = json.loads(await asyncio.wait_for(fleet.recv(), 5))
            for key in list(r.cache._updated_at):
                if key[0] == "a":
                    r.cache._updated_at[key] -= 20.0
            second = json.loads(await asyncio.wait_for(fleet.recv(), 5))
        return first, second

    first, second = serve(registry("a", "b"), scenario)
    assert [rover["fresh"] for rover in first["rovers"]] == [True, True]
    assert [rover["fresh"] for rover in second["rovers"]] == [False, True]


def test_the_fleet_check_period_is_well_under_the_shipped_stale_threshold():
    import yaml
    from pathlib import Path
    cfg = yaml.safe_load((Path(__file__).resolve().parents[1] / "config" / "control_center.yaml").read_text())
    assert dashboard_server.FLEET_CHECK_PERIOD_S <= cfg["telemetry_cache"]["stale_threshold_s"] / 10


# ── Single-rover JSON stays as it is ─────────────────────────────────


def test_single_rover_messages_carry_no_rover_key():
    async def scenario(r: Running) -> tuple:
        async with websockets.connect(f"{r.ws_base}/ws/cmd_ack") as acks, \
                websockets.connect(f"{r.ws_base}/ws/health") as health_ws:
            await r.health(None, battery(15.0))
            health = json.loads(await asyncio.wait_for(health_ws.recv(), 5))
            await r.post("/api/command", {"cmd_type": "estop"})
            ack = json.loads(await asyncio.wait_for(acks.recv(), 5))
        return health, ack, await r.get("/api/status"), await r.get("/api/command/history")

    health, ack, (_, status), (_, history) = serve(None, scenario)
    assert "rover" not in health
    assert set(ack) == {"cmd_id", "cmd_type", "ack_status", "message", "round_trip_ms"}
    assert "rover" not in json.dumps(status)
    assert all("rover" not in record for record in history)
