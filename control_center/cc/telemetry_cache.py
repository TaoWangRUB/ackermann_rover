"""CC-2: Telemetry Cache — thread-safe latest-value store with staleness detection.

One slot per (rover, kind): in multi-rover mode each rover has its own health,
camera, PX4 and Jetson slots and its own staleness; the rover is None for the
single anonymous rover (cc/rovers.py), so today's Control Center keeps one set.
"""
import asyncio
import copy
import logging
import time
from typing import Any

from cc.event_bus import EventBus

logger = logging.getLogger(__name__)


class TelemetryCache:
    """Asyncio-lock-protected dict keyed by (rover, subsystem) with monotonic timestamps."""

    def __init__(self, bus: EventBus, cfg: dict[str, Any]) -> None:
        self._bus = bus
        self._stale_threshold = cfg.get("stale_threshold_s", 5.0)
        self._lock = asyncio.Lock()
        self._data: dict[tuple[str | None, str], Any] = {}
        self._updated_at: dict[tuple[str | None, str], float] = {}

        # Subscribe to health events
        bus.subscribe("evt.health", self._on_health)
        bus.subscribe("evt.health.cam", self._on_cam)
        bus.subscribe("evt.health.px4", self._on_px4)
        bus.subscribe("evt.health.jetson", self._on_jetson)

    @property
    def stale_threshold_s(self) -> float:
        return self._stale_threshold

    async def _store(self, rover: str | None, kind: str, data: Any) -> None:
        async with self._lock:
            self._data[(rover, kind)] = data
            self._updated_at[(rover, kind)] = time.monotonic()

    async def _on_health(self, data: Any = None, rover: str | None = None, **kwargs: Any) -> None:
        await self._store(rover, "health", data)

    async def _on_cam(self, data: Any = None, rover: str | None = None, **kwargs: Any) -> None:
        await self._store(rover, "cam", data)

    async def _on_px4(self, data: Any = None, rover: str | None = None, **kwargs: Any) -> None:
        await self._store(rover, "px4", data)

    async def _on_jetson(self, data: Any = None, rover: str | None = None, **kwargs: Any) -> None:
        await self._store(rover, "jetson", data)

    async def get(self, key: str, rover: str | None = None) -> tuple[Any | None, bool]:
        """Return (data, is_stale) of one rover's slot. Data is None if never received."""
        async with self._lock:
            data = self._data.get((rover, key))
            updated = self._updated_at.get((rover, key))
            if data is None or updated is None:
                return None, True
            age = time.monotonic() - updated
            return data, age > self._stale_threshold

    async def get_all(self, rover: str | None = None) -> dict[str, tuple[Any, bool]]:
        """Return dict of {key: (data, is_stale)} for one rover's cached items."""
        async with self._lock:
            now = time.monotonic()
            result = {}
            for (owner, key), data in self._data.items():
                if owner != rover:
                    continue
                updated = self._updated_at.get((owner, key), 0)
                stale = (now - updated) > self._stale_threshold
                result[key] = (data, stale)
            return result

    async def get_effective_health(self, rover: str | None = None) -> tuple[Any | None, bool]:
        """Return one rover's overall health with its freshest PX4 data overlaid when available."""
        async with self._lock:
            health = self._data.get((rover, "health"))
            health_updated = self._updated_at.get((rover, "health"))
            px4 = self._data.get((rover, "px4"))
            px4_updated = self._updated_at.get((rover, "px4"))

            if health is None or health_updated is None:
                return None, True

            effective_health = copy.deepcopy(health)
            # Overlay the PX4 status only when it arrived after the health
            # message. The message's own PX4 status is otherwise the fresher
            # one, and what the page reads together (readiness and PX4 state)
            # then comes from one message.
            px4_is_newer = px4_updated is not None and px4_updated > health_updated
            if px4 is not None and px4_is_newer and hasattr(effective_health, "px4"):
                effective_health.px4.CopyFrom(px4)

            latest_updated = health_updated
            if px4_updated is not None:
                latest_updated = max(latest_updated, px4_updated)

            stale = (time.monotonic() - latest_updated) > self._stale_threshold
            return effective_health, stale

    async def get_effective_px4(self, rover: str | None = None) -> tuple[Any | None, bool]:
        """Return one rover's latest PX4 status, falling back to its overall health payload."""
        async with self._lock:
            px4 = self._data.get((rover, "px4"))
            px4_updated = self._updated_at.get((rover, "px4"))
            if px4 is not None and px4_updated is not None:
                stale = (time.monotonic() - px4_updated) > self._stale_threshold
                return px4, stale

            health = self._data.get((rover, "health"))
            health_updated = self._updated_at.get((rover, "health"))
            if health is None or health_updated is None:
                return None, True

            stale = (time.monotonic() - health_updated) > self._stale_threshold
            return getattr(health, "px4", None), stale

    def is_stale(self, key: str, rover: str | None = None) -> bool:
        """Synchronous staleness check of one rover's slot (for safety gate)."""
        updated = self._updated_at.get((rover, key))
        if updated is None:
            return True
        return (time.monotonic() - updated) > self._stale_threshold
