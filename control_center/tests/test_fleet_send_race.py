"""A client joining or leaving /ws/fleet during a send must not abort the send to the others.

`_send_text_to_each` awaits each client's send_text. ws_fleet adds its client
outside the fleet lock, after `_update_fleet` has already set `_fleet_last`, so
a client can join while a summary goes out. Iterating the live set then raised
"Set changed size during iteration": the clients not yet reached missed the
summary, and the dedupe on `_fleet_last` never sent it again.

The clients here are doubles whose send_text yields, as a client with a full
buffer does; nothing opens a socket.
"""
import asyncio

from cc.dashboard_server import DashboardServer
from cc.event_bus import EventBus
from cc.rovers import RoverRegistry
from cc.telemetry_cache import TelemetryCache
from proto import rover_health_pb2 as pb


class SlowClient:
    def __init__(self) -> None:
        self.got: list[str] = []

    async def send_text(self, text: str) -> None:
        await asyncio.sleep(0.05)
        self.got.append(text)


class FailingClient:
    async def send_text(self, text: str) -> None:
        raise ConnectionError("gone")


def _server() -> tuple[DashboardServer, EventBus]:
    registry = RoverRegistry.from_config({"rovers": [{"id": "a"}, {"id": "b"}]})
    bus = EventBus()
    cache = TelemetryCache(bus, {"stale_threshold_s": 15.0})
    server = DashboardServer(bus, cache, None, None, {"host": "127.0.0.1", "port": 1}, registry)
    return server, bus


def _armed() -> pb.RoverHealth:
    health = pb.RoverHealth()
    health.px4.connected = True
    health.px4.armed = True
    return health


def test_a_client_joining_during_a_send_does_not_stop_it():
    async def run() -> tuple[list[int], int]:
        server, bus = _server()
        first, second = SlowClient(), SlowClient()
        server._fleet_clients.update([first, second])
        await server._update_fleet()          # the first summary, to both

        joining = SlowClient()

        async def join_meanwhile() -> None:
            await asyncio.sleep(0.02)          # while the first send_text is pending
            server._fleet_clients.add(joining)

        join = asyncio.create_task(join_meanwhile())
        await bus.emit("evt.health", data=_armed(), rover="a")
        await server._update_fleet()           # must not raise
        await join
        return [len(first.got), len(second.got)], len(server._fleet_clients)

    counts, clients = asyncio.run(run())
    assert counts == [2, 2], "every client present at the change gets the new summary"
    assert clients == 3, "the client that joined stays registered"


def test_a_client_leaving_during_a_send_does_not_stop_it():
    async def run() -> list[int]:
        server, bus = _server()
        first, second, third = SlowClient(), SlowClient(), SlowClient()
        server._fleet_clients.update([first, second, third])
        await server._update_fleet()

        async def leave_meanwhile() -> None:
            await asyncio.sleep(0.02)
            server._fleet_clients.discard(third)

        leave = asyncio.create_task(leave_meanwhile())
        await bus.emit("evt.health", data=_armed(), rover="a")
        await server._update_fleet()
        await leave
        return [len(first.got), len(second.got)]

    assert asyncio.run(run()) == [2, 2]


def test_a_failing_client_is_dropped_and_the_others_still_get_it():
    async def run() -> tuple[list[int], int]:
        server, bus = _server()
        first, second = SlowClient(), SlowClient()
        server._fleet_clients.update([first, FailingClient(), second])
        await server._update_fleet()
        return [len(first.got), len(second.got)], len(server._fleet_clients)

    counts, clients = asyncio.run(run())
    assert counts == [1, 1]
    assert clients == 2
