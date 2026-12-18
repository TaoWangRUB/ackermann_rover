#!/usr/bin/env bash
# Task 8.3: the simulator as one rover of a multi-rover Control Center.
#
# One simulator session runs as rover `sim`. Its rover_monitor publishes to a
# private broker (port SIM_BROKER_PORT, default 18830) that the installer's real
# bridge mirrors into a private Control Center stack as rover/sim/..., next to a
# fake rover `fake`. The script arms and drives `sim` through that Control
# Center's REST interface, sends commands for `fake`, and judges by what moved
# in the simulator and by what the broker and the fake rover received.
#
# The laptop's own Control Center and broker (1883, 8080, 8086), which serve the
# simulator and the real rover alike, are neither used nor changed. The script
# only READS the laptop broker's count of connected clients (before, during,
# after) to show that nothing joined it.
#
# Drive mode: PX4's speed and rate mode (start_sim_session.sh --drive-mode
# speed_rate, its default); speed profile: sim (its default, no --rover-speed).
# These two are written into the result file.
#
# Verdict rules (fixed before the run), each a line "PASS|FAIL <rule>: ...":
#   start     the session start ends without FAILED; sim_doctor.sh (for rover sim) has no FAIL
#   fresh     the Control Center shows rover sim fresh with PX4 connected
#   arm       arm for sim: accepted, sim's PX4 becomes armed, `fake` stays disarmed,
#             the broker saw exactly that one message, on rover/sim/cmd/arm
#   drive     5 Hz drive of 0.5 m/s for 6 s for sim: the odometry moves >= 1.0 m and
#             reaches >= 0.2 m/s; nothing of it reaches `fake`
#   refuse    drive for `fake` (disarmed) is refused and publishes nothing
#   isolate   arm for `fake`: reaches `fake` once (rover/cmd/arm on its broker),
#             sim stays armed and does not move (< 0.05 m in 2 s)
#   accounted every command message the witness saw is one the script sent, on
#             rover/sim/cmd/... or rover/fake/cmd/...; none without an id
#   disarm    disarm for sim: PX4 disarmed
#   laptop    the laptop broker's connected-client count is the same before, during and after
#
# Usage: scripts/tests/rover_cc/sim_rover_proof.sh [--ui-dir DIR] [--out DIR]
#   Run from the checkout whose Control Center code is to be proven (the stack
#   builds it). The simulator itself runs from the main checkout's build, as
#   every session does. Stops what it started, on any exit.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
MAIN_DIR="$(cd "$(git -C "${REPO_DIR}" rev-parse --git-common-dir)/.." && pwd)"
PROOF_DIR="${MAIN_DIR}/artifacts/ai/add-multi-rover-control-center/proof"
OUT="${PROOF_DIR}/sim_run_$(date +%Y%m%d_%H%M%S)"
UI_DIR="${REPO_DIR}/control_center/ui/dist"
CC_PORT="${CC_PORT:-18080}"
SIM_BROKER_PORT="${SIM_BROKER_PORT:-18830}"
DOMAIN=78
while [[ $# -gt 0 ]]; do
    case "$1" in
        --ui-dir) UI_DIR="$(cd "$2" && pwd)"; shift 2 ;;
        --out)    OUT="$2"; shift 2 ;;
        *) echo "unknown argument: $1" >&2; exit 2 ;;
    esac
done
mkdir -p "${OUT}"
RESULT="${OUT}/result.txt"
: > "${RESULT}"
say() { printf '[%s] %s\n' "$(date +%H:%M:%S)" "$*" | tee -a "${OUT}/run.log"; }

LAPTOP_BROKER="control_center-mosquitto-1"
# shellcheck disable=SC2016  # a topic: the $ is literal
clients_connected() { docker exec "${LAPTOP_BROKER}" mosquitto_sub -p 1883 -t '$SYS/broker/clients/connected' -C 1 -W 3 2>/dev/null || echo unknown; }

STARTED_SIM=false
STARTED_STACK=false
cleanup() {
    local rc=$?
    set +e
    if [[ "${STARTED_SIM}" == true ]]; then
        say "stopping the simulator session (domain ${DOMAIN})"
        "${REPO_DIR}/scripts/stop_sim_session.sh" --domain "${DOMAIN}" > "${OUT}/stop_sim_session.log" 2>&1
    fi
    if [[ "${STARTED_STACK}" == true ]]; then
        say "removing the private stack"
        "${REPO_DIR}/scripts/multi_rover_proof_stack.sh" down --dir "${OUT}/stack" > "${OUT}/stack_down.log" 2>&1
    fi
    exit "${rc}"
}
trap cleanup EXIT

# ── before anything starts ───────────────────────────────────────────
"${REPO_DIR}/scripts/sim_doctor.sh" --preflight --domain "${DOMAIN}" > "${OUT}/preflight.txt" 2>&1 \
    || { cat "${OUT}/preflight.txt"; echo "the simulator is not free: not starting"; exit 1; }
CLIENTS_BEFORE="$(clients_connected)"
say "laptop broker: ${CLIENTS_BEFORE} clients connected (read only)"

# rover_monitor's publisher file for the private broker, where the container
# reads it: /workspace is the main checkout.
PUB_REL="artifacts/ai/add-multi-rover-control-center/proof/sim_publisher.yaml"
mkdir -p "${MAIN_DIR}/$(dirname "${PUB_REL}")"
sed -e "s/broker_port: 1883/broker_port: ${SIM_BROKER_PORT}/" -e 's/client_id: "x86_monitor_test"/client_id: "sim_proof_monitor"/' \
    "${REPO_DIR}/src/rover_monitor/config/publisher.localhost.yaml" > "${MAIN_DIR}/${PUB_REL}"
grep -q "broker_port: ${SIM_BROKER_PORT}" "${MAIN_DIR}/${PUB_REL}" || { echo "publisher file was not written"; exit 1; }

say "starting the private stack: rovers fake + sim"
STARTED_STACK=true
"${REPO_DIR}/scripts/multi_rover_proof_stack.sh" up --rovers fake --sim sim --ui-dir "${UI_DIR}" --dir "${OUT}/stack" \
    > "${OUT}/stack_up.log" 2>&1 || { tail -20 "${OUT}/stack_up.log"; exit 1; }
CC_URL="http://127.0.0.1:${CC_PORT}"

say "starting the simulator session as rover sim (drive mode speed_rate, speed profile sim)"
STARTED_SIM=true
set +e
CC_URL="${CC_URL}" CC_ROVER=sim "${REPO_DIR}/scripts/start_sim_session.sh" --domain "${DOMAIN}" \
    --publisher-config "/workspace/${PUB_REL}" > "${OUT}/start_sim_session.log" 2>&1
START_RC=$?
set -e
if (( START_RC == 0 )) && ! grep -q "FAILED" "${OUT}/start_sim_session.log"; then
    echo "PASS start: start_sim_session.sh exit 0, no FAILED (${OUT}/start_sim_session.log)" >> "${RESULT}"
else
    echo "FAIL start: start_sim_session.sh exit ${START_RC} (${OUT}/start_sim_session.log)" >> "${RESULT}"
    cat "${RESULT}"; exit 1
fi
set +e
CC_URL="${CC_URL}" CC_ROVER=sim "${REPO_DIR}/scripts/sim_doctor.sh" --domain "${DOMAIN}" > "${OUT}/sim_doctor.txt" 2>&1
DOCTOR_RC=$?
set -e
if (( DOCTOR_RC == 0 )) && ! grep -q '^FAIL' "${OUT}/sim_doctor.txt"; then
    echo "PASS start: sim_doctor.sh exit 0, no FAIL (${OUT}/sim_doctor.txt)" >> "${RESULT}"
else
    echo "FAIL start: sim_doctor.sh exit ${DOCTOR_RC} (${OUT}/sim_doctor.txt)" >> "${RESULT}"
fi
CLIENTS_DURING="$(clients_connected)"

# ── the proof, through the private Control Center ────────────────────
python3 - "${CC_URL}" "${OUT}/stack/records" "${RESULT}" <<'PYEOF'
import json, math, sys, time, urllib.error, urllib.request
url, records, result = sys.argv[1], sys.argv[2], sys.argv[3]
out = open(result, "a")
def verdict(ok, rule, text):
    line = f"{'PASS' if ok else 'FAIL'} {rule}: {text}"
    print(line, flush=True); out.write(line + "\n"); out.flush()
def http(method, path, body=None):
    req = urllib.request.Request(url + path, json.dumps(body).encode() if body is not None else None,
                                 {"content-type": "application/json"}, method=method)
    try:
        with urllib.request.urlopen(req, timeout=5) as r:
            return r.status, json.loads(r.read() or b"null")
    except urllib.error.HTTPError as e:
        try:
            return e.code, json.loads(e.read())
        except ValueError:
            return e.code, None
def lines(name):
    try:
        return [json.loads(l) for l in open(f"{records}/{name}.jsonl")]
    except FileNotFoundError:
        return []
def cmds(name, start=0):
    return [r for r in lines(name)[start:] if r["kind"] == "command"]
def mark():
    return {n: len(lines(n)) for n in ("witness", "fake")}
def px4(rover):
    """PX4 status of a rover; protobuf's JSON leaves out false booleans, so they are put back."""
    code, d = http("GET", f"/api/status?rover={rover}")
    h = (d or {}).get("health") or {} if code == 200 else {}
    p = dict((h.get("data") or {}).get("px4") or {})
    for key in ("armed", "connected"):
        p[key] = bool(p.get(key))
    return p, h.get("stale")
def pose():
    code, d = http("GET", "/api/ego?rover=sim")
    d = d or {}
    p = d.get("odomPose") or {}
    return (p.get("x"), p.get("y")) if p.get("valid") else None, (d.get("odom") or {}).get("vx")
def wait(pred, s):
    end = time.time() + s
    while time.time() < end:
        try:
            if pred(): return True
        except Exception:
            pass
        time.sleep(0.3)
    return False
sent = {}      # cmd_id -> (rover, cmd_type) of every command the script got accepted
def command(cmd_type, params, rover):
    code, resp = http("POST", "/api/command", {"cmd_type": cmd_type, "params": params, "rover": rover})
    if code == 200 and isinstance(resp, dict) and resp.get("status") == "sent":
        sent[resp["cmd_id"]] = (rover, cmd_type)
    return code, resp

# fresh
ok = wait(lambda: px4("sim")[1] is False and px4("sim")[0].get("connected") is True, 45)
verdict(ok, "fresh", f"sim px4 {dict(list(px4('sim')[0].items())[:3])} stale={px4('sim')[1]}")
ok = wait(lambda: px4("fake")[1] is False, 20)
verdict(ok, "fresh", f"fake fresh={px4('fake')[1] is False}")

# arm sim
m = mark()
code, resp = command("arm", {}, "sim")
armed = wait(lambda: px4("sim")[0].get("armed") is True, 20)
w = cmds("witness", m["witness"])
verdict(code == 200 and resp.get("status") == "sent" and armed and px4("fake")[0].get("armed") is False
        and [r["topic"] for r in w] == ["rover/sim/cmd/arm"] and not cmds("fake", m["fake"]),
        "arm", f"HTTP {code} {resp}; sim armed={armed}; fake armed={px4('fake')[0].get('armed')}; witness {[r['topic'] for r in w]}; fake got {len(cmds('fake', m['fake']))}")

# drive sim: 5 Hz as the page does, 6 s
m = mark()
p0, _ = pose()
vmax, n_sent, refused = 0.0, 0, 0
for _ in range(30):
    code, resp = command("drive", {"speed_ms": 0.5, "steering": 0.0}, "sim")
    n_sent += 1 if code == 200 and resp.get("status") == "sent" else 0
    refused += 0 if code == 200 and resp.get("status") == "sent" else 1
    _, vx = pose()
    vmax = max(vmax, vx or 0.0)
    time.sleep(0.2)
for _ in range(3):
    command("drive", {"speed_ms": 0.0, "steering": 0.0}, "sim")
    time.sleep(0.2)
time.sleep(2.0)
p1, vx_end = pose()
dist = math.dist(p0, p1) if p0 and p1 else None
w = cmds("witness", m["witness"])
verdict(dist is not None and dist >= 1.0 and vmax >= 0.2 and refused == 0 and not cmds("fake", m["fake"])
        and all(r["topic"] == "rover/sim/cmd/drive" for r in w),
        "drive", f"moved {dist if dist is None else round(dist, 2)} m, max odom vx {round(vmax, 2)} m/s, {n_sent} drive messages sent "
                 f"({refused} refused), witness saw {len(w)} on {sorted({r['topic'] for r in w})}, fake got {len(cmds('fake', m['fake']))}")

# refuse: drive for fake (disarmed)
m = mark()
code, resp = command("drive", {"speed_ms": 0.5, "steering": 0.0}, "fake")
time.sleep(1.5)
verdict((code >= 400 or (isinstance(resp, dict) and resp.get("status") == "rejected"))
        and not cmds("witness", m["witness"]) and not cmds("fake", m["fake"]),
        "refuse", f"HTTP {code} {json.dumps(resp)[:100]}; witness {len(cmds('witness', m['witness']))}, fake {len(cmds('fake', m['fake']))}")

# isolate: arm for fake; sim stays armed and still
m = mark()
pa, _ = pose()
code, resp = command("arm", {}, "fake")
time.sleep(2.0)
pb, _ = pose()
fk = cmds("fake", m["fake"])
verdict(code == 200 and resp.get("status") == "sent" and len(fk) == 1 and fk[0]["topic"] == "rover/cmd/arm"
        and px4("sim")[0].get("armed") is True and pa and pb and math.dist(pa, pb) < 0.05
        and [r["topic"] for r in cmds("witness", m["witness"])] == ["rover/fake/cmd/arm"],
        "isolate", f"HTTP {code}; fake got {[r['topic'] for r in fk]}; sim armed={px4('sim')[0].get('armed')}; "
                   f"sim moved {None if not (pa and pb) else round(math.dist(pa, pb), 3)} m")
command("disarm", {}, "fake")

# disarm sim
code, resp = command("disarm", {}, "sim")
ok = wait(lambda: px4("sim")[0].get("armed") is False, 20)
verdict(code == 200 and ok, "disarm", f"HTTP {code}; sim armed={px4('sim')[0].get('armed')}")

# accounted: everything the witness saw is something the script sent, with an id in its topic
time.sleep(1.5)
seen = cmds("witness")
by_id = {r["cmd_id"]: r for r in seen}
unknown = [r for r in seen if r["cmd_id"] not in sent]
wrong = [r["topic"] for r in seen if r["cmd_id"] in sent and not r["topic"].startswith(f"rover/{sent[r['cmd_id']][0]}/cmd/")]
missing = [i for i in sent if i not in by_id]
verdict(not unknown and not wrong and not missing and len(seen) == len(sent),
        "accounted", f"{len(sent)} accepted by the script, {len(seen)} seen by the witness; not sent by the script: {len(unknown)}; "
                     f"on another rover's topic: {wrong}; never seen: {len(missing)}")
PYEOF

CLIENTS_AFTER="$(clients_connected)"
if [[ "${CLIENTS_BEFORE}" == "${CLIENTS_DURING}" && "${CLIENTS_BEFORE}" == "${CLIENTS_AFTER}" && "${CLIENTS_BEFORE}" != unknown ]]; then
    echo "PASS laptop: clients connected to the laptop broker ${CLIENTS_BEFORE} / ${CLIENTS_DURING} / ${CLIENTS_AFTER} (before / during / after)" >> "${RESULT}"
else
    echo "FAIL laptop: clients connected to the laptop broker ${CLIENTS_BEFORE} / ${CLIENTS_DURING} / ${CLIENTS_AFTER} (before / during / after)" >> "${RESULT}"
fi
{
    echo "drive mode: PX4 speed and rate mode (speed_rate); speed profile: sim (default)"
    echo "session: $(grep -m1 'Simulator session' "${OUT}/start_sim_session.log" || true)"
} >> "${RESULT}"
echo; cat "${RESULT}"
if grep -q '^FAIL' "${RESULT}"; then exit 1; fi
