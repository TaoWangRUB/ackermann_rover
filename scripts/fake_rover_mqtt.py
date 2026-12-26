#!/usr/bin/env python3
"""A fake rover, and a witness, for proving the multi-rover Control Center.

Two modes, both talk MQTT only and never touch a real rover:

  rover    Behaves as rover_monitor's telemetry_publisher does towards one MQTT
           broker, on the topics of a rover WITHOUT an id (rover/health/overall,
           rover/cmd/<verb>, rover/cmd/ack). The rover's own broker bridges it
           to the Control Center's broker with `--rover-id` (see
           scripts/install_rover_control_center.sh), so the id lives in the
           bridge and nowhere in this script. It
             - publishes RoverHealth twice a second (PX4 connected, armable,
               a readiness verdict, one camera with colour exposure limits),
               with its own `--battery` voltage and `fake:<name>` in
               jetson.power_mode, so a test can tell whose data a page shows;
             - arms on CMD_ARM, disarms on CMD_DISARM and CMD_ESTOP;
             - answers each command with a CommandAck on rover/cmd/ack (none
               for CMD_DRIVE, which is fire and forget); a goal or a cancel
               gets ACCEPTED and then COMPLETED, as the Control Center's ACK
               tracker waits for;
             - answers CMD_DISARM and CMD_ESTOP as rover_monitor does
               (start_disarm / on_disarm_timer): never ACCEPTED, but COMPLETED
               once "PX4" is disarmed, after --disarm-answer-s; with
               --disarm-answer failed it stays armed and answers FAILED, with
               none it neither disarms nor answers (a rover out of reach);
             - records every command it receives, one JSON line each.

  witness  Subscribes on the Control Center's (shared) broker to every command
           topic of every rover, with and without an id (rover/+/cmd/+ and
           rover/cmd/+), and records what it sees: independent evidence of what
           the Control Center published, whichever rover received it.

The record file holds one JSON object per line: t (epoch s), who, topic, qos,
retain, kind ("command" | "ack" | "unparsed"), cmd_type, cmd_id, issued_by,
params. It is flushed after every line; a test reads it while the script runs.

Needs paho-mqtt and the generated protobuf stubs (control_center/proto): run
it in the Control Center's image (the proof stack does) or with
PYTHONPATH=control_center in the Control Center's test venv.

Usage:
  fake_rover_mqtt.py rover   --broker HOST:PORT --name NAME --record FILE [--battery V]
                             [--disarm-answer completed|failed|none] [--disarm-answer-s S]
  fake_rover_mqtt.py witness --broker HOST:PORT --record FILE
"""
import argparse
import json
import signal
import sys
import threading
import time

import paho.mqtt.client as mqtt

try:
    from paho.mqtt.enums import CallbackAPIVersion
except ImportError:  # paho 1.x
    CallbackAPIVersion = None

from proto import rover_health_pb2 as pb

# The verbs of rover/cmd/<verb>: what the Control Center sends, one per command
# type its safety gate accepts (cc/cmd_gateway.py TOPIC_MAP), and what the
# installer's bridge mirrors in (IN_TOPICS of install_rover_control_center.sh).
COMMAND_VERBS = (
    "goal", "arm", "disarm", "mode", "estop", "cancel_goal", "drive", "record",
    "register_mode", "unregister_mode", "ekf_origin", "network", "restart",
    "camera_exposure",
)

# The RoverCommand field that carries each command type's parameters (types
# without parameters: arm, disarm, estop, cancel_goal).
PAYLOAD_FIELD = {
    pb.CMD_NAV_GOAL: "nav_goal", pb.CMD_SET_MODE: "set_mode", pb.CMD_SET_PARAM: "set_param",
    pb.CMD_DRIVE: "drive", pb.CMD_RECORD: "record", pb.CMD_REGISTER_MODE: "register_mode",
    pb.CMD_UNREGISTER_MODE: "unregister_mode", pb.CMD_SET_EKF_ORIGIN: "set_ekf_origin",
    pb.CMD_SET_NETWORK_MODE: "set_network_mode", pb.CMD_RESTART: "restart",
    pb.CMD_SET_CAMERA_EXPOSURE: "set_camera_exposure",
}

# Commands that get ACCEPTED first and COMPLETED when the goal is over; the
# Control Center's ACK tracker keeps them pending until then.
TWO_STEP_ACKS = ("CMD_NAV_GOAL", "CMD_CANCEL_GOAL")

# Colour camera limits as a D435i reports them (exposure in 100 us, capped at
# one 30 fps frame period; gain 16..248). They only have to satisfy the safety
# gate's range check, not model a camera.
EXPOSURE, GAIN = 80, 16
EXPOSURE_MIN, EXPOSURE_MAX, GAIN_MIN, GAIN_MAX = 1, 333, 16, 248

HEALTH_PERIOD_S = 0.5   # 2 Hz, as the real rover's /ws/health rate is 2 Hz


def make_client(client_id: str) -> mqtt.Client:
    if CallbackAPIVersion is not None:
        return mqtt.Client(callback_api_version=CallbackAPIVersion.VERSION1,
                           client_id=client_id, protocol=mqtt.MQTTv311)
    return mqtt.Client(client_id=client_id, protocol=mqtt.MQTTv311)


def split_broker(spec: str) -> tuple[str, int]:
    host, _, port = spec.partition(":")
    return host, int(port or 1883)


class Recorder:
    """Appends one JSON line per message and flushes it."""

    def __init__(self, path: str, who: str) -> None:
        self._file = open(path, "a", buffering=1)
        self._who = who
        self._lock = threading.Lock()

    def write(self, **fields) -> None:
        line = {"t": round(time.time(), 3), "who": self._who, **fields}
        with self._lock:
            self._file.write(json.dumps(line, sort_keys=True) + "\n")


def describe(msg: mqtt.MQTTMessage) -> dict:
    """The record fields of one command or ACK message."""
    base = {"topic": msg.topic, "qos": msg.qos, "retain": bool(msg.retain)}
    try:
        if msg.topic.endswith("/ack"):
            ack = pb.CommandAck()
            ack.ParseFromString(msg.payload)
            return {**base, "kind": "ack", "cmd_id": ack.cmd_id,
                    "cmd_type": pb.CommandType.Name(ack.cmd_type),
                    "status": pb.AckStatus.Name(ack.status), "message": ack.message}
        cmd = pb.RoverCommand()
        cmd.ParseFromString(msg.payload)
        field = PAYLOAD_FIELD.get(cmd.cmd_type)
        params = {}
        if field:
            # Every field, zero ones included: a drive of 0 m/s is a finding too.
            msg_field = getattr(cmd, field)
            params = {f.name: getattr(msg_field, f.name) for f in msg_field.DESCRIPTOR.fields}
        return {**base, "kind": "command", "cmd_id": cmd.cmd_id,
                "cmd_type": pb.CommandType.Name(cmd.cmd_type),
                "issued_by": cmd.issued_by, "params": params}
    except Exception as exc:  # a malformed payload is itself a finding
        return {**base, "kind": "unparsed", "bytes": len(msg.payload), "error": str(exc)}


# ── rover ────────────────────────────────────────────────────────────

class FakeRover:
    def __init__(self, args: argparse.Namespace) -> None:
        self.name = args.name
        self.battery = args.battery
        self.disarm_answer = args.disarm_answer
        self.disarm_answer_s = args.disarm_answer_s
        self.armed = False
        self.seq = 0
        self.record = Recorder(args.record, args.name)
        self.client = make_client(f"fake-rover-{args.name}")
        self.client.on_connect = self._on_connect
        self.client.on_message = self._on_message
        self.stop = threading.Event()
        self.host, self.port = split_broker(args.broker)

    def _on_connect(self, client, userdata, flags, rc) -> None:
        if rc != 0:
            print(f"[{self.name}] connect refused rc={rc}", file=sys.stderr)
            return
        for verb in COMMAND_VERBS:
            client.subscribe(f"rover/cmd/{verb}", qos=2)
        print(f"[{self.name}] connected to {self.host}:{self.port}", flush=True)

    def _on_message(self, client, userdata, msg) -> None:
        fields = describe(msg)
        self.record.write(**fields)
        if fields["kind"] != "command":
            return
        cmd_type = fields["cmd_type"]
        if cmd_type == "CMD_ARM":
            self.armed = True
        if cmd_type == "CMD_DRIVE":
            return
        if cmd_type in ("CMD_DISARM", "CMD_ESTOP"):
            self._disarm(fields["cmd_id"], cmd_type)
            return
        self._ack(fields["cmd_id"], cmd_type, pb.ACK_ACCEPTED, "fake rover accepted")
        if cmd_type in TWO_STEP_ACKS:
            threading.Timer(0.2, self._ack, args=(
                fields["cmd_id"], cmd_type, pb.ACK_COMPLETED, "fake rover completed")).start()

    def _disarm(self, cmd_id: str, cmd_type: str) -> None:
        # rover_monitor answers a disarm or an E-STOP only once PX4 has
        # confirmed it (COMPLETED) or its window is over (FAILED); there is no
        # ACCEPTED for these two.
        if self.disarm_answer == "none":
            return
        if self.disarm_answer == "completed":
            self.armed = False
            status, text = pb.ACK_COMPLETED, "fake rover: PX4 confirmed disarmed"
        else:
            status, text = pb.ACK_FAILED, "fake rover: PX4 still armed"
        threading.Timer(self.disarm_answer_s, self._ack, args=(cmd_id, cmd_type, status, text)).start()

    def _ack(self, cmd_id: str, cmd_type: str, status: int, text: str) -> None:
        ack = pb.CommandAck()
        ack.cmd_id = cmd_id
        ack.cmd_type = pb.CommandType.Value(cmd_type)
        ack.status = status
        ack.message = f"{text} ({self.name})"
        ack.timestamp = int(time.time() * 1000)
        self.client.publish("rover/cmd/ack", ack.SerializeToString(), qos=1)

    def health(self) -> bytes:
        self.seq += 1
        now_ms = int(time.time() * 1000)
        h = pb.RoverHealth()
        h.seq = self.seq
        h.timestamp = now_ms
        h.overall_health = "OK"
        h.px4.connected = True
        h.px4.armed = self.armed
        h.px4.armable = True
        h.px4.nav_state_label = "Armed" if self.armed else "Disarmed"
        h.px4.battery_voltage_v = self.battery
        h.px4.battery_remaining_pct = 80.0
        h.px4.heartbeat_age_ms = 20
        h.px4.ekf_origin_set = True
        h.px4.timestamp = now_ms
        h.jetson.cpu_usage_pct.extend([10.0, 12.0, 9.0, 11.0])
        h.jetson.temp_cpu_c = 45.0
        h.jetson.power_mode = f"fake:{self.name}"
        h.jetson.timestamp = now_ms
        cam = h.cameras.add()
        cam.camera_id = "d435i"
        cam.connected = True
        cam.stream_available = True
        cam.stream_fps = 30.0
        cam.timestamp = now_ms
        cam.color_exposure.exposure = EXPOSURE
        cam.color_exposure.gain = GAIN
        cam.color_exposure.auto_exposure = False
        cam.color_exposure.exposure_min = EXPOSURE_MIN
        cam.color_exposure.exposure_max = EXPOSURE_MAX
        cam.color_exposure.gain_min = GAIN_MIN
        cam.color_exposure.gain_max = GAIN_MAX
        h.nav2.available = True
        h.nav2.timestamp = now_ms
        h.readiness.state = "ARMED" if self.armed else "READY"
        h.readiness.ready_to_arm = not self.armed
        h.readiness.drive_mode = "RoverSpeedSteering"
        h.readiness.drive_mode_state = "armed" if self.armed else "active"
        h.readiness.supervisor_state = "off"
        return h.SerializeToString()

    def run(self) -> None:
        self.client.connect_async(self.host, self.port, keepalive=30)
        self.client.loop_start()
        while not self.stop.wait(HEALTH_PERIOD_S):
            if self.client.is_connected():
                self.client.publish("rover/health/overall", self.health(), qos=0)
        self.client.loop_stop()
        self.client.disconnect()


# ── witness ──────────────────────────────────────────────────────────

class Witness:
    def __init__(self, args: argparse.Namespace) -> None:
        self.record = Recorder(args.record, "witness")
        self.client = make_client("fake-witness")
        self.client.on_connect = self._on_connect
        self.client.on_message = lambda c, u, msg: self.record.write(**describe(msg))
        self.stop = threading.Event()
        self.host, self.port = split_broker(args.broker)

    def _on_connect(self, client, userdata, flags, rc) -> None:
        if rc != 0:
            print(f"[witness] connect refused rc={rc}", file=sys.stderr)
            return
        # Every command topic of a rover with an id, and of one without.
        client.subscribe("rover/+/cmd/+", qos=2)
        client.subscribe("rover/cmd/+", qos=2)
        print(f"[witness] connected to {self.host}:{self.port}", flush=True)

    def run(self) -> None:
        self.client.connect_async(self.host, self.port, keepalive=30)
        self.client.loop_start()
        self.stop.wait()
        self.client.loop_stop()
        self.client.disconnect()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = parser.add_subparsers(dest="mode", required=True)
    rover = sub.add_parser("rover", help="a fake rover on its own broker")
    rover.add_argument("--broker", required=True, help="HOST:PORT of the rover's own broker")
    rover.add_argument("--name", required=True, help="label in the records and in jetson.power_mode")
    rover.add_argument("--record", required=True, help="file for the received commands (JSON lines)")
    rover.add_argument("--battery", type=float, default=15.0, help="battery voltage reported (default 15.0)")
    rover.add_argument("--disarm-answer", choices=("completed", "failed", "none"), default="completed",
                       help="answer to CMD_DISARM and CMD_ESTOP: COMPLETED after disarming (default), "
                            "FAILED while staying armed, or none at all")
    rover.add_argument("--disarm-answer-s", type=float, default=0.3,
                       help="seconds until that answer (default 0.3: PX4 confirms within a status "
                            "message or two; rover_monitor gives up after disarm_timeout_s)")
    witness = sub.add_parser("witness", help="records every command topic on the shared broker")
    witness.add_argument("--broker", required=True, help="HOST:PORT of the Control Center's broker")
    witness.add_argument("--record", required=True, help="file for the seen messages (JSON lines)")
    args = parser.parse_args()

    actor = FakeRover(args) if args.mode == "rover" else Witness(args)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: actor.stop.set())
    actor.run()
    return 0


if __name__ == "__main__":
    sys.exit(main())
