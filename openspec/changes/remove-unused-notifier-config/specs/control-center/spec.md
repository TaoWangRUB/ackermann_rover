## MODIFIED Requirements

### Requirement: Alert deduplication
The alert_notifier SHALL suppress re-notification for the same `alert_id` within a configurable `default_cooldown_s` (default 60 s) per alert ID, set in the `notifier` section of `control_center.yaml`.

#### Scenario: Repeated alert suppressed
- **GIVEN** `CAM_DISCONNECTED` was notified 30 seconds ago and cooldown is 60 s
- **WHEN** another `evt.alert` contains `CAM_DISCONNECTED`
- **THEN** it SHALL NOT dispatch a notification for that alert

#### Scenario: Cooldown expired
- **GIVEN** `CAM_DISCONNECTED` was notified 65 seconds ago and cooldown is 60 s
- **WHEN** another `evt.alert` contains `CAM_DISCONNECTED`
- **THEN** it SHALL dispatch a notification

### Requirement: Notification channel dispatch
The alert_notifier SHALL support the notification channels `terminal` (log line), `sound` (WAV file), `desktop` (plyer), `slack` (webhook) and `email` (SMTP), configured under `notifier.channels` in `control_center.yaml`. Each channel has `enabled` and `min_severity`, and its own keys beside them or in a `settings` block of the channel (a `settings` block that is present and not empty is the one read): `wav_file` for `sound`; `webhook_url` and `mention` for `slack`; `smtp_host`, `smtp_port`, `from_addr` and `to_addrs` for `email`.

#### Scenario: Terminal notification
- **WHEN** a WARN-severity alert triggers and the terminal channel is enabled with `min_severity: WARN`
- **THEN** it SHALL write the severity and the alert ID to the Control Center's log as a warning

#### Scenario: Sound notification for ERROR
- **WHEN** an ERROR-severity alert triggers and the sound channel is enabled with `min_severity: ERROR`
- **THEN** it SHALL play the file named by `wav_file` with `aplay`

#### Scenario: Slack channel configured
- **WHEN** an alert meets the `min_severity` of the Slack channel, which is `enabled: true` and has a `webhook_url`
- **THEN** it SHALL POST the alert to that webhook

#### Scenario: Channel disabled
- **WHEN** the Slack channel is configured with `enabled: false`
- **THEN** it SHALL NOT send any Slack notifications regardless of severity
