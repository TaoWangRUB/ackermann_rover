"""E-mail, Slack and sound channels of the alert notifier: what each one hands over. Nothing is sent."""
import asyncio
import smtplib
from pathlib import Path

import aiohttp
import pytest
import yaml

from cc.alert_notifier import AlertNotifier
from cc.event_bus import EventBus
from proto import rover_health_pb2 as pb

CONFIG = Path(__file__).resolve().parents[1] / "config" / "control_center.yaml"
MAIL = {"smtp_host": "mail.example", "smtp_port": 2525, "from_addr": "rover@example.com",
        "to_addrs": ["one@example.com", "two@example.com"]}
NESTED = {"enabled": True, "min_severity": "ERROR", "settings": MAIL}


def shipped(name: str, **values) -> dict:
    """The channel as control_center.yaml has it, switched on and with its own keys filled in."""
    channel = yaml.safe_load(CONFIG.read_text())["notifier"]["channels"][name]
    assert set(values) <= set(channel)
    return {**channel, "enabled": True, **values}


def alert(alert_id: str, name: str, channel: dict) -> None:
    """Raise one alert with only this channel configured."""
    async def run() -> None:
        bus = EventBus()
        AlertNotifier(bus, {"default_cooldown_s": 0, "channels": {name: channel}})
        await bus.emit("evt.alert", data=pb.RoverHealth(active_alerts=[alert_id]))

    asyncio.run(run())


class FakeSMTP:
    """Stands in for smtplib.SMTP and keeps the calls of every connection."""

    calls: list[tuple] = []

    def __init__(self, host, port):
        self.calls.append(("connect", host, port))

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.calls.append(("close",))

    def starttls(self):
        self.calls.append(("starttls",))

    def send_message(self, msg):
        self.calls.append(("send_message", msg))


def mailed(alert_id: str, monkeypatch, channel: dict = NESTED) -> list[tuple]:
    """Raise one alert with only the e-mail channel on; return the calls the mail server got."""
    monkeypatch.setattr(FakeSMTP, "calls", [])
    monkeypatch.setattr(smtplib, "SMTP", FakeSMTP)
    alert(alert_id, "email", channel)
    return FakeSMTP.calls


@pytest.mark.parametrize("channel", [NESTED, shipped("email", **MAIL)],
                         ids=["settings_block", "as_control_center_yaml"])
def test_an_error_alert_is_mailed_once(monkeypatch, channel):
    calls = mailed("PX4_HEARTBEAT_LOST", monkeypatch, channel)
    assert [call[0] for call in calls] == ["connect", "starttls", "send_message", "close"]
    assert calls[0] == ("connect", "mail.example", 2525)
    msg = calls[2][1]
    assert msg["Subject"] == "Rover Alert [ERROR]: PX4_HEARTBEAT_LOST"
    assert msg["From"] == "rover@example.com"
    assert msg["To"] == "one@example.com, two@example.com"


def test_a_warning_below_the_channels_severity_is_not_mailed(monkeypatch):
    assert mailed("PX4_BATTERY_LOW", monkeypatch) == []


def test_a_hot_gpu_is_mailed_as_an_error(monkeypatch):
    calls = mailed("JETSON_GPU_HOT", monkeypatch)
    assert calls[2][1]["Subject"] == "Rover Alert [ERROR]: JETSON_GPU_HOT"


def test_slack_keys_as_in_control_center_yaml(monkeypatch):
    posts = []

    class FakeSession:
        async def __aenter__(self):
            return self

        async def __aexit__(self, *exc):
            pass

        async def post(self, url, json):
            posts.append((url, json))

    monkeypatch.setattr(aiohttp, "ClientSession", FakeSession)
    alert("PX4_HEARTBEAT_LOST", "slack",
          shipped("slack", webhook_url="https://slack.example/hook", mention="@rover"))
    assert posts == [("https://slack.example/hook", {"text": "@rover [ERROR] PX4_HEARTBEAT_LOST"})]


def test_sound_file_as_in_control_center_yaml(monkeypatch):
    played = []

    async def fake_exec(*args, **kwargs):
        played.append(args)
        raise FileNotFoundError  # as on a machine without aplay

    monkeypatch.setattr(asyncio, "create_subprocess_exec", fake_exec)
    alert("PX4_HEARTBEAT_LOST", "sound", shipped("sound", wav_file="horn.wav"))
    assert played == [("aplay", "-q", "horn.wav")]
