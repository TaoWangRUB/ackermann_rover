"""CC-5: Dashboard Server — FastAPI REST + WebSocket endpoints."""
import asyncio
import errno
import json
import logging
import socket
import sys
from typing import Any

from cc.ego import costmap_to_dict, ego_to_dict, semantic_map_to_dict
from cc.event_bus import EventBus
from cc.readiness import get_readiness
from cc.rovers import MISSING, RoverRegistry, TargetError
from cc.telemetry_cache import TelemetryCache

logger = logging.getLogger(__name__)

try:
    from fastapi import FastAPI, Request, WebSocket, WebSocketDisconnect
    from fastapi.staticfiles import StaticFiles
    from fastapi.responses import FileResponse, JSONResponse
    import uvicorn
    HAS_FASTAPI = True
except ImportError:
    HAS_FASTAPI = False
    logger.warning("fastapi/uvicorn not installed — dashboard disabled")

# Protobuf
try:
    from google.protobuf.json_format import MessageToDict
except ImportError:
    MessageToDict = None

# Linux socket option: bind to an address that is not on this machine (yet).
# Python's socket module has no name for it.
_IP_FREEBIND = 15


def listen_hosts(cfg: dict[str, Any]) -> list[str]:
    """Addresses the page listens on, from the dashboard config.

    `hosts` (a list, or one address as a string) replaces `host` when it is
    set. Each address is returned once, in the order given. A `hosts` that is
    empty or holds something other than addresses is an error: guessing here
    could open the page, which can arm and drive the rover, to a network it
    was not meant for.
    """
    hosts = cfg.get("hosts")
    if hosts is None:
        return [cfg.get("host", "0.0.0.0")]
    if isinstance(hosts, str):
        hosts = [hosts]
    if not isinstance(hosts, (list, tuple)) or not hosts:
        raise ValueError(f"dashboard.hosts must be a list of addresses, got {hosts!r}")

    result: list[str] = []
    for host in hosts:
        if not isinstance(host, str) or not host.strip():
            raise ValueError(f"dashboard.hosts: {host!r} is not an address")
        host = host.strip()
        if host not in result:
            result.append(host)
    return result


def _bind(family: int, sockaddr: tuple) -> tuple[socket.socket, bool]:
    """Bind one listening socket. Return it and whether its address is still missing."""
    sock = socket.socket(family, socket.SOCK_STREAM)
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        if family == socket.AF_INET6:
            # IPv6 only, so that "::" and "0.0.0.0" can both be listed.
            sock.setsockopt(socket.IPPROTO_IPV6, socket.IPV6_V6ONLY, 1)
        try:
            sock.bind(sockaddr)
            return sock, False
        except OSError as exc:
            if exc.errno != errno.EADDRNOTAVAIL or not sys.platform.startswith("linux"):
                raise
        # The address is not on this machine yet, e.g. a Wi-Fi interface that
        # comes up after the Control Center. Bind it in advance: connections
        # arrive as soon as the address exists, without a restart.
        sock.setsockopt(socket.IPPROTO_IP, _IP_FREEBIND, 1)
        sock.bind(sockaddr)
        return sock, True
    except BaseException:
        sock.close()
        raise


def _url(sockaddr: tuple) -> str:
    host, port = sockaddr[0], sockaddr[1]
    return f"http://[{host}]:{port}" if ":" in host else f"http://{host}:{port}"


def open_listen_sockets(hosts: list[str], port: int) -> list[socket.socket]:
    """Bind a TCP socket for every address; one server then serves them all.

    An address that cannot be opened is logged and left out, so the page stays
    reachable on the others. Only when none can be opened is that an error.
    """
    sockets: list[socket.socket] = []
    seen: set[tuple] = set()
    for host in hosts:
        try:
            infos = socket.getaddrinfo(host, port, type=socket.SOCK_STREAM)
        except socket.gaierror as exc:
            logger.error("Dashboard: %s is not a usable address: %s", host, exc)
            continue
        for family, _type, _proto, _name, sockaddr in infos:
            if (family, sockaddr) in seen:
                continue
            seen.add((family, sockaddr))
            try:
                sock, missing = _bind(family, sockaddr)
            except OSError as exc:
                logger.error("Dashboard: cannot listen on %s: %s", _url(sockaddr), exc)
                continue
            sockets.append(sock)
            if missing:
                logger.warning(
                    "Dashboard: %s is not an address of this machine yet; "
                    "the page answers at %s once it is", sockaddr[0], _url(sock.getsockname()))
            else:
                logger.info("Dashboard listening on %s", _url(sock.getsockname()))
    if not sockets:
        raise OSError(f"Dashboard: none of the addresses {hosts} could be opened on port {port}")
    return sockets


# How often /ws/fleet looks for a rover that turned stale. Silence produces no
# event, so without this check a chip would read fresh for as long as the rover
# stays silent. A chip may lag by up to this period: one second is a fifteenth
# of the shipped stale threshold (telemetry_cache.stale_threshold_s, 15 s), and
# each check only reads the cache of the listed rovers.
FLEET_CHECK_PERIOD_S = 1.0


class _RoverView:
    """What the page reads of one rover besides the telemetry cache, and its sockets."""

    def __init__(self) -> None:
        # Latest motion state, costmap and semantic map (ego view) as the page
        # reads them; None until the rover sends one (older rover software
        # never does).
        self.ego: dict | None = None
        self.ego_costmap: dict | None = None
        self.ego_semantic_map: dict | None = None
        self.hw_mode: dict[str, str] = {}
        self.px4_hw: dict = {}  # latest PX4 HW metrics from MAVLink
        self.health_clients: set[Any] = set()
        self.alert_clients: set[Any] = set()
        self.cmd_ack_clients: set[Any] = set()
        self.ego_clients: set[Any] = set()
        self.ego_costmap_clients: set[Any] = set()
        self.ego_semantic_map_clients: set[Any] = set()


def _anonymous_rover(attr: str) -> property:
    """An attribute of the single anonymous rover's view, under its pre-registry name."""
    def fget(self: "DashboardServer") -> Any:
        if None not in self._views:
            raise AttributeError(f"{attr}: there is no anonymous rover in multi-rover mode")
        return getattr(self._views[None], attr)

    def fset(self: "DashboardServer", value: Any) -> None:
        if None not in self._views:
            raise AttributeError(f"{attr}: there is no anonymous rover in multi-rover mode")
        setattr(self._views[None], attr, value)

    return property(fget, fset)


class DashboardServer:
    """FastAPI-based dashboard with REST and WebSocket endpoints.

    Every rover-scoped request names its rover in the `rover` query parameter
    (multi-rover mode) or carries none (single-rover mode). There is no
    "current" rover on the server: which rover a request concerns comes from
    that request alone.
    """

    # The single-rover names of the anonymous rover's state and sockets.
    _ego = _anonymous_rover("ego")
    _ego_costmap = _anonymous_rover("ego_costmap")
    _ego_semantic_map = _anonymous_rover("ego_semantic_map")
    _hw_mode = _anonymous_rover("hw_mode")
    _px4_hw = _anonymous_rover("px4_hw")
    _health_ws_clients = _anonymous_rover("health_clients")
    _alert_ws_clients = _anonymous_rover("alert_clients")
    _cmd_ack_ws_clients = _anonymous_rover("cmd_ack_clients")
    _ego_ws_clients = _anonymous_rover("ego_clients")
    _ego_costmap_ws_clients = _anonymous_rover("ego_costmap_clients")
    _ego_semantic_map_ws_clients = _anonymous_rover("ego_semantic_map_clients")

    def __init__(self, bus: EventBus, cache: TelemetryCache,
                 gateway: Any, ack_tracker: Any,
                 cfg: dict[str, Any], registry: RoverRegistry | None = None) -> None:
        self._bus = bus
        self._cache = cache
        self._gateway = gateway
        self._ack_tracker = ack_tracker
        self._registry = registry or RoverRegistry.single()
        # `hosts` (several addresses) replaces `host` when it is set.
        self._hosts = listen_hosts(cfg)
        self._bind_each_host = cfg.get("hosts") is not None
        self._host = self._hosts[0]
        self._port = cfg.get("port", 8080)
        self._ws_rate_hz = cfg.get("ws_health_rate_hz", 2.0)
        # Default EKF origin offered in the UI (config: ekf_origin).
        origin = cfg.get("ekf_origin", {}) or {}
        self._ekf_origin_default = {
            "latitude_deg": float(origin.get("latitude_deg", 51.4934)),
            "longitude_deg": float(origin.get("longitude_deg", 7.4120)),
            "altitude_m": float(origin.get("altitude_m", 100.0)),
        }

        self._app: Any = None
        self._server: Any = None
        self._serve_task: Any = None
        # One view per rover; the anonymous rover of single-rover mode is None.
        self._views: dict[str | None, _RoverView] = {
            rover.id: _RoverView() for rover in self._registry.rovers}
        # /ws/fleet (multi-rover mode only).
        self._fleet_clients: set[Any] = set()
        self._fleet_last: dict | None = None
        self._fleet_lock = asyncio.Lock()
        self._fleet_task: Any = None

        if HAS_FASTAPI:
            self._build_app()

        # Subscribe to events for WS broadcast
        bus.subscribe("evt.health", self._broadcast_health)
        bus.subscribe("evt.alert", self._broadcast_alert)
        bus.subscribe("evt.cmd_ack_resolved", self._broadcast_cmd_ack)
        bus.subscribe("evt.px4_hw", self._on_px4_hw)
        bus.subscribe("evt.ego", self._on_ego)
        bus.subscribe("evt.ego_costmap", self._on_ego_costmap)
        bus.subscribe("evt.ego_semantic_map", self._on_ego_semantic_map)
        if self._registry.multi:
            bus.subscribe("evt.health", self._on_fleet_input)
            bus.subscribe("evt.health.px4", self._on_fleet_input)

    # ── The rover of a request ───────────────────────────────────────

    def _request_rover(self, query_params: Any) -> str | None:
        """The rover a request names; raises TargetError when it names none or a wrong one."""
        return self._registry.request_target(query_params.getlist("rover"))

    def _refusal(self, error: Exception) -> Any:
        """HTTP 400 naming the valid ids (an empty list in single-rover mode)."""
        return JSONResponse(status_code=400,
                            content={"error": str(error), "rovers": self._registry.ids})

    async def _accept(self, ws: Any) -> tuple[bool, str | None]:
        """Accept a socket that names a valid rover; refuse the handshake otherwise.

        A socket closed before it is accepted never opens: the ASGI server
        answers the handshake with HTTP 403.
        """
        try:
            rover = self._request_rover(ws.query_params)
        except TargetError as exc:
            logger.info("Refused socket %s: %s", ws.url.path, exc)
            await ws.close(code=1008)
            return False, None
        await ws.accept()
        return True, rover

    def _status_dict(self, health: Any, view: _RoverView) -> dict | None:
        health_dict = MessageToDict(health) if health is not None else None
        # Merge PX4 HW metrics (CPU/RAM) into the health px4 sub-dict
        if health_dict and view.px4_hw and "px4" in health_dict:
            if "cpu_load_pct" in view.px4_hw:
                health_dict["px4"]["cpuLoadPct"] = view.px4_hw["cpu_load_pct"]
            if "ram_usage_pct" in view.px4_hw:
                health_dict["px4"]["ramUsagePct"] = view.px4_hw["ram_usage_pct"]
        return health_dict

    def _build_app(self) -> None:
        self._app = FastAPI(title="Rover Control Center")

        @self._app.get("/api/rovers")
        async def get_rovers() -> dict:
            # The page decides from this whether it shows a rover bar.
            if not self._registry.multi:
                return {"multi": False, "rovers": []}
            return {"multi": True,
                    "rovers": [{"id": r.id, "name": r.name} for r in self._registry.rovers]}

        @self._app.get("/api/status")
        async def get_status(request: Request) -> dict:
            try:
                rover = self._request_rover(request.query_params)
            except TargetError as exc:
                return self._refusal(exc)
            all_data = await self._cache.get_all(rover)
            result = {}
            for key, (data, stale) in all_data.items():
                if data is not None and MessageToDict:
                    result[key] = {"data": MessageToDict(data), "stale": stale}
                else:
                    result[key] = {"data": None, "stale": stale}
            if MessageToDict:
                effective_health, effective_stale = await self._cache.get_effective_health(rover)
                result["health"] = {
                    "data": self._status_dict(effective_health, self._views[rover]),
                    "stale": effective_stale,
                }
            return result

        @self._app.post("/api/command")
        async def post_command(body: dict, request: Request) -> dict:
            if "rover" in request.query_params:
                # One place names the target: the body. An address that
                # names another rover than the body must not be guessed at.
                return self._refusal(TargetError(
                    "Name the rover in the command body, not in the address"))
            cmd_type = body.get("cmd_type", "")
            params = body.get("params", {})
            issued_by = body.get("issued_by", "dashboard")
            target_value = body["rover"] if "rover" in body else MISSING
            try:
                cmd_id = await self._gateway.send_command(
                    cmd_type, params, issued_by, rover=target_value)
                return {"cmd_id": cmd_id, "status": "sent"}
            except TargetError as e:
                if self._registry.multi:
                    # No listed rover to file it under: the answer is the
                    # rejection, and no rover's history or ACK stream shows it.
                    logger.warning("Command %s refused: %s", cmd_type, e)
                else:
                    await self._ack_tracker.record_local_rejection(cmd_type, str(e))
                return {"error": str(e), "status": "rejected"}
            except ValueError as e:
                # The target was valid (the gateway checks it first).
                rover = self._registry.command_target(target_value)
                await self._ack_tracker.record_local_rejection(cmd_type, str(e), rover=rover)
                return {"error": str(e), "status": "rejected"}

        @self._app.get("/api/command/history")
        async def get_command_history(request: Request) -> list:
            try:
                rover = self._request_rover(request.query_params)
            except TargetError as exc:
                return self._refusal(exc)
            return self._ack_tracker.get_history(rover)

        @self._app.get("/api/ekf_origin/default")
        async def get_ekf_origin_default() -> dict:
            return self._ekf_origin_default

        @self._app.get("/api/hw_mode")
        async def get_hw_mode(request: Request) -> dict:
            try:
                rover = self._request_rover(request.query_params)
            except TargetError as exc:
                return self._refusal(exc)
            # {} for a rover that reported nothing: unreported, never another rover's.
            return self._views[rover].hw_mode

        @self._app.post("/api/hw_mode")
        async def set_hw_mode(body: dict, request: Request) -> dict:
            try:
                rover = self._request_rover(request.query_params)
            except TargetError as exc:
                return self._refusal(exc)
            view = self._views[rover]
            view.hw_mode = {
                k: v for k, v in body.items()
                if isinstance(k, str) and v in ("hw", "mock")
            }
            if rover is None:
                logger.info("HW mode updated: %s", view.hw_mode)
            else:
                logger.info("HW mode of rover %s updated: %s", rover, view.hw_mode)
            return view.hw_mode

        @self._app.get("/api/ego")
        async def get_ego(request: Request) -> dict:
            try:
                rover = self._request_rover(request.query_params)
            except TargetError as exc:
                return self._refusal(exc)
            # The latest motion state, or {} before the first one.
            return self._views[rover].ego or {}

        @self._app.get("/api/ego_costmap")
        async def get_ego_costmap(request: Request) -> dict:
            try:
                rover = self._request_rover(request.query_params)
            except TargetError as exc:
                return self._refusal(exc)
            # The latest costmap around the rover, or {} before the first one.
            return self._views[rover].ego_costmap or {}

        @self._app.get("/api/ego_semantic_map")
        async def get_ego_semantic_map(request: Request) -> dict:
            try:
                rover = self._request_rover(request.query_params)
            except TargetError as exc:
                return self._refusal(exc)
            # The latest semantic map (a course's lanes, bays, markers), or {}
            # before the first one.
            return self._views[rover].ego_semantic_map or {}

        @self._app.get("/api/health/history")
        async def get_health_history(request: Request) -> dict:
            try:
                rover = self._request_rover(request.query_params)
            except TargetError as exc:
                return self._refusal(exc)
            # Return current cache snapshot (InfluxDB has historical data)
            all_data = await self._cache.get_all(rover)
            result = {}
            for key, (data, stale) in all_data.items():
                if data is not None and MessageToDict:
                    result[key] = MessageToDict(data)
            effective_health, _ = await self._cache.get_effective_health(rover)
            if effective_health is not None and MessageToDict:
                result["health"] = MessageToDict(effective_health)
            return result

        # Serve React SPA static files
        import os
        static_dir = os.path.join(os.path.dirname(os.path.dirname(__file__)), "static")
        if os.path.isdir(static_dir):
            # Serve index.html for SPA root. no-cache makes browsers revalidate it on
            # every load (ETag), so a rebuilt UI shows up at once; the hashed files
            # under /assets can stay cached.
            @self._app.get("/")
            async def serve_root():
                return FileResponse(os.path.join(static_dir, "index.html"),
                                    headers={"Cache-Control": "no-cache"})

            # Serve static assets (JS, CSS, etc.)
            self._app.mount("/assets", StaticFiles(directory=os.path.join(static_dir, "assets")), name="assets")

        @self._app.websocket("/ws/health")
        async def ws_health(ws: WebSocket) -> None:
            accepted, rover = await self._accept(ws)
            if not accepted:
                return
            view = self._views[rover]
            view.health_clients.add(ws)
            try:
                if MessageToDict:
                    effective_health, _ = await self._cache.get_effective_health(rover)
                    if effective_health is not None:
                        await ws.send_text(json.dumps(MessageToDict(effective_health)))
                while True:
                    await ws.receive_text()
            except WebSocketDisconnect:
                view.health_clients.discard(ws)

        @self._app.websocket("/ws/alerts")
        async def ws_alerts(ws: WebSocket) -> None:
            accepted, rover = await self._accept(ws)
            if not accepted:
                return
            view = self._views[rover]
            view.alert_clients.add(ws)
            try:
                while True:
                    await ws.receive_text()
            except WebSocketDisconnect:
                view.alert_clients.discard(ws)

        @self._app.websocket("/ws/ego")
        async def ws_ego(ws: WebSocket) -> None:
            accepted, rover = await self._accept(ws)
            if not accepted:
                return
            view = self._views[rover]
            view.ego_clients.add(ws)
            try:
                # The last one first, as for health: the page tells a replay
                # from a live message by its seq.
                if view.ego is not None:
                    await ws.send_text(json.dumps(view.ego, separators=(",", ":")))
                while True:
                    await ws.receive_text()
            except WebSocketDisconnect:
                view.ego_clients.discard(ws)

        @self._app.websocket("/ws/ego_costmap")
        async def ws_ego_costmap(ws: WebSocket) -> None:
            accepted, rover = await self._accept(ws)
            if not accepted:
                return
            view = self._views[rover]
            view.ego_costmap_clients.add(ws)
            try:
                # The last costmap first: the rover sends none while Nav2
                # leaves it unchanged, so a page opened then would wait.
                if view.ego_costmap is not None:
                    await ws.send_text(json.dumps(view.ego_costmap, separators=(",", ":")))
                while True:
                    await ws.receive_text()
            except WebSocketDisconnect:
                view.ego_costmap_clients.discard(ws)

        @self._app.websocket("/ws/ego_semantic_map")
        async def ws_ego_semantic_map(ws: WebSocket) -> None:
            accepted, rover = await self._accept(ws)
            if not accepted:
                return
            view = self._views[rover]
            view.ego_semantic_map_clients.add(ws)
            try:
                # The last map first: the rover repeats it only every few
                # seconds, and a page should not wait for that.
                if view.ego_semantic_map is not None:
                    await ws.send_text(json.dumps(view.ego_semantic_map, separators=(",", ":")))
                while True:
                    await ws.receive_text()
            except WebSocketDisconnect:
                view.ego_semantic_map_clients.discard(ws)

        @self._app.websocket("/ws/cmd_ack")
        async def ws_cmd_ack(ws: WebSocket) -> None:
            accepted, rover = await self._accept(ws)
            if not accepted:
                return
            view = self._views[rover]
            view.cmd_ack_clients.add(ws)
            try:
                while True:
                    await ws.receive_text()
            except WebSocketDisconnect:
                view.cmd_ack_clients.discard(ws)

        if self._registry.multi:
            # Single-rover mode has no such socket, as before: its handshake
            # is refused like that of any unknown path.
            @self._app.websocket("/ws/fleet")
            async def ws_fleet(ws: WebSocket) -> None:
                # A summary of every listed rover: it takes no rover parameter.
                await ws.accept()
                try:
                    await self._update_fleet()
                    self._fleet_clients.add(ws)
                    await ws.send_text(json.dumps(self._fleet_last, separators=(",", ":")))
                    while True:
                        await ws.receive_text()
                except WebSocketDisconnect:
                    self._fleet_clients.discard(ws)

    async def start(self) -> None:
        if not HAS_FASTAPI or not self._app:
            logger.warning("Dashboard server disabled (missing FastAPI)")
            return
        config = uvicorn.Config(
            self._app, host=self._host, port=self._port, log_level="info")
        self._server = uvicorn.Server(config)
        if self._bind_each_host:
            # dashboard.hosts: one socket per address, all served by this one
            # server. Name lookups can block, so they stay off the event loop.
            sockets = await asyncio.get_running_loop().run_in_executor(
                None, open_listen_sockets, self._hosts, self._port)
            self._serve_task = asyncio.create_task(self._server.serve(sockets=sockets))
            logger.info("Dashboard server started on %d address(es), port %d",
                        len(sockets), self._port)
        else:
            self._serve_task = asyncio.create_task(self._server.serve())
            logger.info("Dashboard server started on %s:%d", self._host, self._port)
        if self._registry.multi:
            self._fleet_task = asyncio.create_task(self._watch_fleet())

    async def stop(self) -> None:
        if self._fleet_task:
            self._fleet_task.cancel()
            self._fleet_task = None
        if self._server:
            self._server.should_exit = True
            logger.info("Dashboard server stopped")

    # ── Fleet summary (/ws/fleet) ────────────────────────────────────

    async def fleet_snapshot(self) -> dict:
        """id, name, fresh, armed and readiness state of every listed rover."""
        rovers = []
        for rover in self._registry.rovers:
            health, stale = await self._cache.get_effective_health(rover.id)
            readiness = get_readiness(health) if health is not None else None
            rovers.append({
                "id": rover.id,
                "name": rover.name,
                "fresh": health is not None and not stale,
                "armed": bool(health is not None and health.px4.armed),
                "readiness": readiness.state if readiness is not None else "",
            })
        return {"rovers": rovers}

    async def _update_fleet(self) -> None:
        """Send the summary to every fleet client when it changed since the last one."""
        async with self._fleet_lock:
            snapshot = await self.fleet_snapshot()
            if snapshot == self._fleet_last:
                return
            self._fleet_last = snapshot
            await self._send_to_each(self._fleet_clients, snapshot)

    async def _on_fleet_input(self, **kwargs: Any) -> None:
        await self._update_fleet()

    async def _watch_fleet(self) -> None:
        while True:
            await asyncio.sleep(FLEET_CHECK_PERIOD_S)
            try:
                await self._update_fleet()
            except Exception:
                logger.exception("Fleet summary check failed")

    # ── Events, routed to the view of the rover they came from ───────

    def _view(self, rover: str | None) -> _RoverView | None:
        view = self._views.get(rover)
        if view is None:
            # The receiver routes listed rovers only; this would be a bug.
            logger.warning("Event for rover %r, which is not listed: dropped", rover)
        return view

    async def _on_px4_hw(self, data: Any = None, rover: str | None = None,
                         **kwargs: Any) -> None:
        view = self._view(rover)
        if view is not None and isinstance(data, dict):
            view.px4_hw = data

    async def _on_ego(self, data: Any = None, rover: str | None = None, **kwargs: Any) -> None:
        view = self._view(rover)
        if data is None or view is None:
            return
        view.ego = ego_to_dict(data)
        await self._send_to_each(view.ego_clients, view.ego)

    async def _on_ego_costmap(self, data: Any = None, rover: str | None = None,
                              **kwargs: Any) -> None:
        view = self._view(rover)
        if data is None or view is None:
            return
        view.ego_costmap = costmap_to_dict(data)
        await self._send_to_each(view.ego_costmap_clients, view.ego_costmap)

    async def _on_ego_semantic_map(self, data: Any = None, rover: str | None = None,
                                   **kwargs: Any) -> None:
        view = self._view(rover)
        if data is None or view is None:
            return
        view.ego_semantic_map = semantic_map_to_dict(data)
        await self._send_to_each(view.ego_semantic_map_clients, view.ego_semantic_map)

    @staticmethod
    async def _send_to_each(clients: set[Any], message: dict) -> None:
        """Sends one JSON message to every client; a client that fails is dropped."""
        if not clients:
            return
        payload = json.dumps(message, separators=(",", ":"))
        await DashboardServer._send_text_to_each(clients, payload)

    @staticmethod
    async def _send_text_to_each(clients: set[Any], payload: str) -> None:
        dead: set[Any] = set()
        # A copy: a client may join or leave while send_text awaits, and the
        # live set changing under the loop would abort the send to the rest.
        for ws in list(clients):
            try:
                await ws.send_text(payload)
            except Exception:
                dead.add(ws)
        clients.difference_update(dead)

    async def _broadcast_health(self, data: Any = None, rover: str | None = None,
                                **kwargs: Any) -> None:
        view = self._view(rover)
        if view is None or not view.health_clients or not MessageToDict:
            return
        effective_health, _ = await self._cache.get_effective_health(rover)
        health_dict = self._status_dict(
            effective_health if effective_health is not None else data, view)
        await self._send_text_to_each(view.health_clients, json.dumps(health_dict))

    async def _broadcast_alert(self, data: Any = None, rover: str | None = None,
                               **kwargs: Any) -> None:
        view = self._view(rover)
        if view is None or not view.alert_clients or not MessageToDict:
            return
        await self._send_text_to_each(view.alert_clients, json.dumps(MessageToDict(data)))

    async def _broadcast_cmd_ack(self, data: Any = None, **kwargs: Any) -> None:
        record = data if isinstance(data, dict) else kwargs
        # The record names its rover in multi-rover mode (and keeps the key in
        # what the page receives); the anonymous rover's records name none.
        view = self._views.get(record.get("rover"))
        if view is None or not view.cmd_ack_clients:
            return
        await self._send_text_to_each(view.cmd_ack_clients, json.dumps(record))
