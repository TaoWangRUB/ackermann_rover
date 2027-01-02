## REMOVED Requirements

### Requirement: Notifier configuration (notifier.yaml)
**Reason**: Nothing opens `notifier.yaml`. The Control Center loads `control_center.yaml` only, and
the alert notifier reads the `notifier` section of it. The file is deleted.

**Migration**: Set the channels under `notifier.channels` in `control_center.yaml` (requirement
"Notification channel dispatch" of `control-center`). The key of the sound file is `wav_file`.

## MODIFIED Requirements

### Requirement: Control center package structure
The control_center SHALL be structured as a Python package with: `main.py` (entrypoint), `cc/` module directory (mqtt_receiver, telemetry_cache, influxdb_writer, alert_notifier, dashboard_server, cmd_gateway, safety_gate, ack_tracker, event_bus), `config/` (control_center.yaml, mosquitto.conf), `proto/` (rover_health_pb2.py generated), `ui/dist/` (built React SPA static files), and `requirements.txt`.

#### Scenario: Control center starts
- **WHEN** `python main.py` is invoked
- **THEN** it SHALL load `control_center.yaml`, start all components, connect to MQTT and InfluxDB, and begin serving the dashboard on the configured port

### Requirement: Master configuration (control_center.yaml)
The control_center SHALL be configured via `control_center.yaml` with sections for: `mqtt` (host, port, client_id, reconnect delays), `telemetry_cache` (stale_threshold_s), `dashboard` (host, port, cors_origins), `influxdb` (url, org, bucket, batch settings), `cmd_gateway` (ack_timeout_s, estop_topic, default_goal_tolerance_m), and `notifier` (default_cooldown_s, channels).

#### Scenario: Config loaded at startup
- **WHEN** the control_center starts
- **THEN** it SHALL read all settings from `control_center.yaml` and apply them to each component
