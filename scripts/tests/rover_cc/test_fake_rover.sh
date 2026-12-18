#!/usr/bin/env bash
# Test scripts/fake_rover_mqtt.py against a scratch broker (eclipse-mosquitto:2,
# host network, loopback only, port 1890): the fake rover's health, its ACKs, its
# armed state and its record file, and the witness's record of commands on
# topics with and without a rover id.
#
# Needs Docker and a Python with paho-mqtt and protobuf (the Control Center's
# test venv: pip install -r control_center/requirements-dev.txt). Set CC_PYTHON
# to that interpreter; the default is python3.
# Touches nothing else: not the Control Center's broker on 1883, no rover.
#
# Usage: scripts/tests/rover_cc/test_fake_rover.sh      (exit 0 = all passed)
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
FAKE="${REPO_DIR}/scripts/fake_rover_mqtt.py"
PY="${CC_PYTHON:-python3}"
PORT=1890
CT="rcc-faketest-broker"
IMAGE="eclipse-mosquitto:2"

export PYTHONPATH="${REPO_DIR}/control_center"
"${PY}" -c 'import paho.mqtt.client, google.protobuf' 2>/dev/null \
    || { echo "${PY} has no paho-mqtt/protobuf: set CC_PYTHON to the control_center test venv's python"; exit 1; }
if ss -Hltn "sport = :${PORT}" | grep -q .; then echo "port ${PORT} is in use; stop that first"; exit 1; fi
docker image inspect "${IMAGE}" >/dev/null 2>&1 || { echo "${IMAGE} is not present locally"; exit 1; }

WORK="$(mktemp -d)"
PIDS=()
cleanup() {
    for pid in "${PIDS[@]:-}"; do
        if [[ -n "${pid}" ]]; then kill "${pid}" 2>/dev/null || true; fi
    done
    docker rm -f "${CT}" >/dev/null 2>&1 || true
    rm -rf "${WORK}"
}
trap cleanup EXIT

printf 'listener %s 127.0.0.1\nallow_anonymous true\npersistence false\nlog_dest stdout\n' "${PORT}" > "${WORK}/m.conf"
chmod 644 "${WORK}/m.conf"
docker run -d --name "${CT}" --network host -v "${WORK}/m.conf:/mosquitto/config/mosquitto.conf:ro" "${IMAGE}" >/dev/null
for _ in {1..20}; do
    docker exec "${CT}" mosquitto_sub -p "${PORT}" -t '$SYS/broker/uptime' -C 1 -W 1 >/dev/null 2>&1 && break
    sleep 0.5
done

"${PY}" "${FAKE}" rover --broker "127.0.0.1:${PORT}" --name t1 --battery 14.2 --record "${WORK}/rover.jsonl" \
    > "${WORK}/rover.log" 2>&1 &
PIDS+=($!)
"${PY}" "${FAKE}" witness --broker "127.0.0.1:${PORT}" --record "${WORK}/witness.jsonl" \
    > "${WORK}/witness.log" 2>&1 &
PIDS+=($!)
sleep 2

# The checks: one Python driver that plays the Control Center's part.
"${PY}" - "${PORT}" "${WORK}" <<'PYEOF'
import json, sys, time, threading
import paho.mqtt.client as mqtt
from paho.mqtt.enums import CallbackAPIVersion
from proto import rover_health_pb2 as pb

port, work = int(sys.argv[1]), sys.argv[2]
fails = []
def check(ok, what):
    print(("ok   " if ok else "FAIL ") + what)
    if not ok:
        fails.append(what)

health, acks, ack_t = [], [], {}
c = mqtt.Client(callback_api_version=CallbackAPIVersion.VERSION1, client_id="test-cc")
def on_connect(cl, u, f, rc):
    cl.subscribe("rover/health/overall", 0); cl.subscribe("rover/cmd/ack", 1)
def on_message(cl, u, msg):
    if msg.topic == "rover/health/overall":
        h = pb.RoverHealth(); h.ParseFromString(msg.payload); health.append(h)
    else:
        a = pb.CommandAck(); a.ParseFromString(msg.payload); acks.append(a)
        ack_t[(a.cmd_id, a.status)] = time.time()
c.on_connect, c.on_message = on_connect, on_message
c.connect("127.0.0.1", port); c.loop_start()

def wait(pred, s=5.0):
    end = time.time() + s
    while time.time() < end:
        if pred(): return True
        time.sleep(0.05)
    return False
def send(topic, cmd_type, **kw):
    cmd = pb.RoverCommand(); cmd.cmd_id = f"id-{topic}-{time.time()}"; cmd.cmd_type = cmd_type
    cmd.issued_by = "test"
    for k, v in kw.items():
        for name, val in v.items(): setattr(getattr(cmd, k), name, val)
    c.publish(topic, cmd.SerializeToString(), qos=2).wait_for_publish()
    return cmd.cmd_id

# Health: what the Control Center's gate needs, and whose it is.
check(wait(lambda: health), "health arrives on rover/health/overall")
h = health[-1]
check(h.px4.connected and h.px4.armable and not h.px4.armed, "PX4 connected, armable, disarmed")
check(abs(h.px4.battery_voltage_v - 14.2) < 1e-3, "battery is the --battery value (14.2)")
check(h.jetson.power_mode == "fake:t1", "jetson.power_mode names the fake rover")
check(h.readiness.state == "READY" and h.readiness.ready_to_arm, "readiness READY, ready to arm")
check(len(h.cameras) == 1 and h.cameras[0].HasField("color_exposure"), "one camera with colour exposure limits")
n = len(health)
check(wait(lambda: len(health) >= n + 2, 3.0), "health keeps coming (2 Hz)")

# Arm: accepted, armed in the next health, ARMED verdict.
arm_id = send("rover/cmd/arm", pb.CMD_ARM)
check(wait(lambda: any(a.cmd_id == arm_id and a.status == pb.ACK_ACCEPTED for a in acks)), "arm: ACK_ACCEPTED")
check(wait(lambda: health[-1].px4.armed and health[-1].readiness.state == "ARMED"), "arm: armed, readiness ARMED")

# Goal: ACCEPTED then COMPLETED.
goal_id = send("rover/cmd/goal", pb.CMD_NAV_GOAL, nav_goal={"latitude": 1.5, "longitude": -2.0})
check(wait(lambda: {a.status for a in acks if a.cmd_id == goal_id} == {pb.ACK_ACCEPTED, pb.ACK_COMPLETED}),
      "goal: ACK_ACCEPTED then ACK_COMPLETED")

# Drive: recorded, never acknowledged.
drive_id = send("rover/cmd/drive", pb.CMD_DRIVE, drive={"speed_ms": 0.5, "steering": 0.0})
time.sleep(1.0)
check(not any(a.cmd_id == drive_id for a in acks), "drive: no ACK")

# E-STOP disarms and is answered as rover_monitor answers it: COMPLETED once
# disarmed, after --disarm-answer-s (default 0.3 s), never ACCEPTED.
t0 = time.time()
estop_id = send("rover/cmd/estop", pb.CMD_ESTOP)
check(wait(lambda: (estop_id, pb.ACK_COMPLETED) in ack_t), "estop: ACK_COMPLETED")
check((estop_id, pb.ACK_ACCEPTED) not in ack_t, "estop: no ACK_ACCEPTED")
check(ack_t.get((estop_id, pb.ACK_COMPLETED), t0) - t0 >= 0.25,
      "estop: answered after the default 0.3 s (%.2f s)" % (ack_t.get((estop_id, pb.ACK_COMPLETED), t0) - t0))
check(wait(lambda: not health[-1].px4.armed), "estop: disarmed")

# Witness: topics with an id and without; the fake rover hears only its own (rover/cmd/...).
send("rover/a/cmd/arm", pb.CMD_ARM)
send("rover/cmd/disarm", pb.CMD_DISARM)
time.sleep(1.0)
c.loop_stop(); c.disconnect()

def read(name):
    return [json.loads(l) for l in open(f"{work}/{name}.jsonl")]
rover, witness = read("rover"), read("witness")
rcmds = [r for r in rover if r["kind"] == "command"]
check([r["topic"] for r in rcmds] == ["rover/cmd/arm", "rover/cmd/goal", "rover/cmd/drive",
                                      "rover/cmd/estop", "rover/cmd/disarm"],
      "rover record: exactly its five commands in order, none from rover/a/cmd/arm: %s" % [r["topic"] for r in rcmds])
check(all(r["who"] == "t1" and r["qos"] in (0, 2) for r in rcmds), "rover record: who and qos")
goal = next(r for r in rcmds if r["cmd_type"] == "CMD_NAV_GOAL")
check(goal["params"]["latitude"] == 1.5 and goal["params"]["longitude"] == -2.0, "goal params recorded")
drv = next(r for r in rcmds if r["cmd_type"] == "CMD_DRIVE")
check(drv["params"] == {"speed_ms": 0.5, "steering": 0.0}, "drive params recorded, zero steering included")
wcmds = [r for r in witness if r["kind"] == "command"]
wtopics = [r["topic"] for r in wcmds]
check("rover/a/cmd/arm" in wtopics and "rover/cmd/arm" in wtopics and "rover/cmd/disarm" in wtopics,
      "witness saw the topic with an id and the ones without: %s" % wtopics)
check(len(wcmds) == 6, "witness saw all 6 commands sent, once each (got %d)" % len(wcmds))
check(sum(1 for r in witness if r["kind"] == "ack") >= 4, "witness also records ACKs")
sys.exit(1 if fails else 0)
PYEOF

# The other two disarm answers, each from a fresh fake (one rover on the broker
# at a time): failed = stays armed and answers FAILED after the delay; none =
# neither disarms nor answers.
kill "${PIDS[0]}" 2>/dev/null || true
wait "${PIDS[0]}" 2>/dev/null || true
for mode in failed none; do
    "${PY}" "${FAKE}" rover --broker "127.0.0.1:${PORT}" --name "t-${mode}" --record "${WORK}/rover-${mode}.jsonl" \
        --disarm-answer "${mode}" --disarm-answer-s 0.5 > "${WORK}/rover-${mode}.log" 2>&1 &
    pid=$!
    PIDS+=("${pid}")
    sleep 2
    "${PY}" - "${PORT}" "${mode}" <<'PYEOF'
import sys, time
import paho.mqtt.client as mqtt
from paho.mqtt.enums import CallbackAPIVersion
from proto import rover_health_pb2 as pb

port, mode = int(sys.argv[1]), sys.argv[2]
fails, health, ack_t = [], [], {}
def check(ok, what):
    print(("ok   " if ok else "FAIL ") + f"[{mode}] " + what)
    if not ok:
        fails.append(what)
c = mqtt.Client(callback_api_version=CallbackAPIVersion.VERSION1, client_id=f"test-cc-{mode}")
def on_connect(cl, u, f, rc):
    cl.subscribe("rover/health/overall", 0); cl.subscribe("rover/cmd/ack", 1)
def on_message(cl, u, msg):
    if msg.topic == "rover/health/overall":
        h = pb.RoverHealth(); h.ParseFromString(msg.payload); health.append(h)
    else:
        a = pb.CommandAck(); a.ParseFromString(msg.payload); ack_t[(a.cmd_id, a.status)] = time.time()
c.on_connect, c.on_message = on_connect, on_message
c.connect("127.0.0.1", port); c.loop_start()
def wait(pred, s=5.0):
    end = time.time() + s
    while time.time() < end:
        if pred(): return True
        time.sleep(0.05)
    return False
def send(topic, cmd_type):
    cmd = pb.RoverCommand(); cmd.cmd_id = f"id-{mode}-{topic}-{time.time()}"; cmd.cmd_type = cmd_type
    cmd.issued_by = "test"
    c.publish(topic, cmd.SerializeToString(), qos=2).wait_for_publish()
    return cmd.cmd_id

send("rover/cmd/arm", pb.CMD_ARM)
check(wait(lambda: health and health[-1].px4.armed), "armed")
t0 = time.time()
estop_id = send("rover/cmd/estop", pb.CMD_ESTOP)
if mode == "failed":
    check(wait(lambda: (estop_id, pb.ACK_FAILED) in ack_t), "estop: ACK_FAILED")
    check(ack_t.get((estop_id, pb.ACK_FAILED), t0) - t0 >= 0.45,
          "estop: answered after --disarm-answer-s 0.5 (%.2f s)" % (ack_t.get((estop_id, pb.ACK_FAILED), t0) - t0))
else:
    time.sleep(2.0)
    check(not any(k[0] == estop_id for k in ack_t), "estop: no answer at all in 2 s")
n = len(health)
check(wait(lambda: len(health) >= n + 2, 3.0) and health[-1].px4.armed, "still armed after the E-STOP")
c.loop_stop(); c.disconnect()
sys.exit(1 if fails else 0)
PYEOF
    kill "${pid}" 2>/dev/null || true
    wait "${pid}" 2>/dev/null || true
done
echo "PASSED"
