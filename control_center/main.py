#!/usr/bin/env python3
"""Control Center — main entry point.

Starts MQTT receiver, telemetry cache, InfluxDB writer, alert notifier,
dashboard server, command gateway, and ACK tracker.
"""
import asyncio
import logging
import signal
import sys
from pathlib import Path

import yaml

from cc.event_bus import EventBus
from cc.mqtt_receiver import MQTTReceiver
from cc.telemetry_cache import TelemetryCache
from cc.influxdb_writer import InfluxDBWriter
from cc.alert_notifier import AlertNotifier
from cc.dashboard_server import DashboardServer
from cc.cmd_gateway import CommandGateway
from cc.safety_gate import SafetyGate
from cc.ack_tracker import AckTracker
from cc.rovers import RoverRegistry

logger = logging.getLogger("control_center")


def load_config(path: str = "config/control_center.yaml") -> dict:
    with open(path) as f:
        return yaml.safe_load(f)


def build_components(cfg: dict) -> dict:
    """Every component, wired to one bus and one rover registry.

    Raises ValueError (RegistryError included) when the configuration cannot
    be used, for example a bad `rovers` list or a command topic that cannot
    carry a rover id; the message names what is wrong.
    """
    registry = RoverRegistry.from_config(cfg)
    bus = EventBus()
    cache = TelemetryCache(bus, cfg.get("telemetry_cache", {}))
    mqtt_rx = MQTTReceiver(bus, cfg.get("mqtt", {}), registry)
    influx = InfluxDBWriter(bus, cfg.get("influxdb", {}))
    notifier = AlertNotifier(bus, cfg.get("notifier", {}), registry)
    safety = SafetyGate(cache, cfg.get("cmd_gateway", {}), registry)
    gateway = CommandGateway(bus, mqtt_rx, safety, cfg.get("cmd_gateway", {}), registry)
    ack_tracker = AckTracker(bus, cfg.get("cmd_gateway", {}))
    dashboard_cfg = {**cfg.get("dashboard", {}), "ekf_origin": cfg.get("ekf_origin", {})}
    dashboard = DashboardServer(bus, cache, gateway, ack_tracker, dashboard_cfg, registry)
    return {
        "registry": registry, "bus": bus, "cache": cache, "mqtt_rx": mqtt_rx,
        "influx": influx, "notifier": notifier, "safety": safety, "gateway": gateway,
        "ack_tracker": ack_tracker, "dashboard": dashboard,
    }


async def main() -> None:
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s [%(name)s] %(levelname)s: %(message)s",
    )

    config_path = sys.argv[1] if len(sys.argv) > 1 else "config/control_center.yaml"
    cfg = load_config(config_path)
    logger.info("Loaded config from %s", config_path)

    # Build components
    try:
        parts = build_components(cfg)
    except ValueError as exc:
        logger.error("Cannot start with %s: %s", config_path, exc)
        sys.exit(2)
    registry = parts["registry"]
    mqtt_rx, influx, dashboard = parts["mqtt_rx"], parts["influx"], parts["dashboard"]
    if registry.multi:
        logger.info("Multi-rover mode: %s",
                    ", ".join(f"{r.id} ({r.name})" for r in registry.rovers))

    # Graceful shutdown
    loop = asyncio.get_running_loop()
    stop_event = asyncio.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        loop.add_signal_handler(sig, stop_event.set)

    # Start
    await mqtt_rx.start()
    await influx.start()
    await dashboard.start()

    logger.info("Control Center running — press Ctrl+C to stop")
    await stop_event.wait()

    # Shutdown
    logger.info("Shutting down...")
    await dashboard.stop()
    await influx.stop()
    await mqtt_rx.stop()
    logger.info("Control Center stopped")


if __name__ == "__main__":
    asyncio.run(main())
