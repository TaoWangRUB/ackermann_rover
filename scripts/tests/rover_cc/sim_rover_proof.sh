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
# --via-page (tasks 8.3 "through the multi-rover page" and 8.6 with sim): the
# same set-up and clean-up, but the actions are done on the page, in headless
# Chrome driven over CDP (sim_page_proof.mjs; verdicts sim_page_verdicts.py),
# with rover `fake` selected for the switch. The stack runs with
# --disarm-answer none (the script passes it): fake never answers a disarm or
# an E-STOP; sim is the real rover_monitor and is not affected. Evidence in proof/sim_page_<ts>/:
# result.txt, page/ (screenshots, network.jsonl, states.json, marks.json,
# samples.json = sim's /api/status and /api/ego every 250 ms, read from outside
# the page), stack/records/ (witness.jsonl, fake.jsonl), and the session,
# doctor and stack logs. Rules then (start and laptop as above):
#   bar-estop-no-selection  first, before ?rover=sim is loaded: the page with no
#               rover in the address, fake's chip fresh (waited <= 120 s), fake's
#               chip E-STOP pressed, 8 s watched without navigating. From the
#               press to +8 s: the witness has exactly one command,
#               rover/fake/cmd/estop, and no other; the page's network log has
#               exactly one POST /api/command, cmd_type estop with rover fake;
#               its only other requests are unscoped ones and
#               /api/command/history?rover=fake polls; the page still shows
#               "Choose a rover" and the address has no rover=
#   bar-estop-not-confirmed  within 8 s of the press a sticky "Fake: E-STOP NOT
#               confirmed: no answer from the rover ... cut its power." toast is
#               on screen (the CC times out at 5 s) and no "Fake: E-STOP
#               confirmed" appears in that window. Sticky is shown by the toast
#               still being on screen more than 7 s after it appeared (a plain
#               toast goes after 7 s): the page is watched, still without
#               navigating, until 7.5 s after it appeared, at most 16 s after
#               the press. Screenshot: no_selection_sticky
#   page-fresh  within 120 s of loading ?rover=sim, the Sim chip shows a fresh
#               state (not "No telemetry", "Armed? No telemetry", "No data" or
#               "No fleet link") and the vitals show LINK LIVE; fake's chip is
#               fresh too
#   page-arm    sim armed with the page's own controls: the Drive readiness
#               card's Arm and its "Click again to arm"; the page's network log
#               has exactly one POST /api/command with cmd_type arm and rover
#               sim; the witness exactly one rover/sim/cmd/arm; /api/status?rover=sim
#               shows armed within 5 s of the confirm click; fake.jsonl has
#               nothing except the bar E-STOP (excluded by its cmd_id). The run
#               stays in PX4's speed and rate mode: no Activate button is ever
#               clicked. If the card asks for a mode or offers no
#               Arm within 60 s, its text and a screenshot are recorded, page-arm
#               FAILs, and sim is armed by ONE REST POST so that the later rules
#               still run; those rules then say "(armed by REST)"
#   page-drive  on the page: Manual drive on, speed 0.5 m/s, steering 0, held
#               6 s: the odometry (/api/ego?rover=sim odomPose, odom.vx) moves
#               >= 1.0 m from the speed set to the switch click, max vx >= 0.2 m/s;
#               every drive the witness saw is on rover/sim/cmd/drive; fake.jsonl
#               has no drive
#   switch      (8.6) drive still on and sim moving (setup line: vx >= 0.2 m/s at
#               the click), a click on fake's chip: the last rover/sim/cmd/drive
#               is 0/0 and comes within 1.0 s after the click; no sim drive later
#               than 1.0 s after it; no drive ever on rover/fake/cmd/drive or in
#               fake.jsonl; the page (on ?rover=fake) shows drive off or disabled;
#               |odom vx| <= 0.05 m/s within 3.0 s after the click (10 % of the
#               command, about the standstill noise); the distance from the
#               click to +5 s is <= 1.0 m (2 s at 0.5 m/s)
#   chip-estop  fake still selected and sim still armed, Sim's chip E-STOP: the
#               witness has exactly one rover/sim/cmd/estop and nothing for fake;
#               sim's answer to it is ACK_COMPLETED (rover_monitor's
#               ACK_RECEIVED before it allowed, no ACK_FAILED or ACK_REJECTED);
#               within 7 s exactly one "Sim: E-STOP confirmed: ..." toast and no
#               "NOT confirmed"; /api/status?rover=sim shows not armed; the
#               address still says ?rover=fake
#   accounted   every command the witness saw matches, by rover and type, its own
#               POST /api/command in the page's network log (the POST at most
#               5 s before the broker message, or 0.5 s after it: CDP events
#               arrive late); none on a topic of no listed rover; REST set-up
#               commands, if any, are listed separately
# Exit 0 only if every rule PASSes.
#
# Usage: scripts/tests/rover_cc/sim_rover_proof.sh [--via-page] [--ui-dir DIR] [--out DIR]
#   Run from the checkout whose Control Center code is to be proven (the stack
#   builds it). The simulator itself runs from the main checkout's build, as
#   every session does. Stops what it started, on any exit.
#   Environment: CC_PORT (18080), SIM_BROKER_PORT (18830); with --via-page also
#   CDP_PORT (9334) and CHROME (google-chrome).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
MAIN_DIR="$(cd "$(git -C "${REPO_DIR}" rev-parse --git-common-dir)/.." && pwd)"
PROOF_DIR="${MAIN_DIR}/artifacts/ai/add-multi-rover-control-center/proof"
OUT=""
UI_DIR="${REPO_DIR}/control_center/ui/dist"
CC_PORT="${CC_PORT:-18080}"
SIM_BROKER_PORT="${SIM_BROKER_PORT:-18830}"
DOMAIN=78
VIA_PAGE=false
CDP_PORT="${CDP_PORT:-9334}"
CHROME="${CHROME:-google-chrome}"
while [[ $# -gt 0 ]]; do
    case "$1" in
        --via-page) VIA_PAGE=true; shift ;;
        --ui-dir) UI_DIR="$(cd "$2" && pwd)"; shift 2 ;;
        --out)    OUT="$2"; shift 2 ;;
        *) echo "unknown argument: $1" >&2; exit 2 ;;
    esac
done
if [[ -z "${OUT}" ]]; then
    if [[ "${VIA_PAGE}" == true ]]; then
        OUT="${PROOF_DIR}/sim_page_$(date +%Y%m%d_%H%M%S)"
    else
        OUT="${PROOF_DIR}/sim_run_$(date +%Y%m%d_%H%M%S)"
    fi
fi
mkdir -p "${OUT}"
OUT="$(cd "${OUT}" && pwd)"
RESULT="${OUT}/result.txt"
: > "${RESULT}"
say() { printf '[%s] %s\n' "$(date +%H:%M:%S)" "$*" | tee -a "${OUT}/run.log"; }

LAPTOP_BROKER="control_center-mosquitto-1"
# shellcheck disable=SC2016  # a topic: the $ is literal
clients_connected() { docker exec "${LAPTOP_BROKER}" mosquitto_sub -p 1883 -t '$SYS/broker/clients/connected' -C 1 -W 3 2>/dev/null || echo unknown; }

STARTED_SIM=false
STARTED_STACK=false
CHROME_PID=""
CHROME_PROFILE=""
cleanup() {
    local rc=$?
    set +e
    if [[ -n "${CHROME_PID}" ]]; then
        say "stopping Chrome (pid ${CHROME_PID})"
        kill "${CHROME_PID}" 2>/dev/null
        wait "${CHROME_PID}" 2>/dev/null
    fi
    [[ -z "${CHROME_PROFILE}" ]] || rm -rf "${CHROME_PROFILE}"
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
if [[ "${VIA_PAGE}" == true ]]; then
    command -v node > /dev/null || { echo "node is missing: not starting"; exit 1; }
    command -v "${CHROME}" > /dev/null || { echo "${CHROME} is missing: not starting"; exit 1; }
    ! ss -Hltn "sport = :${CDP_PORT}" | grep -q . || { echo "port ${CDP_PORT} (CDP) is in use: not starting"; exit 1; }
fi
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
STACK_OPTS=()
[[ "${VIA_PAGE}" != true ]] || STACK_OPTS=(--disarm-answer none)
"${REPO_DIR}/scripts/multi_rover_proof_stack.sh" up --rovers fake --sim sim "${STACK_OPTS[@]}" --ui-dir "${UI_DIR}" --dir "${OUT}/stack" \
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
if [[ "${VIA_PAGE}" == true ]]; then
    say "the proof through the page: headless Chrome on CDP port ${CDP_PORT}"
    mkdir -p "${OUT}/page"
    CHROME_PROFILE="$(mktemp -d)"
    "${CHROME}" --headless=new --remote-debugging-port="${CDP_PORT}" --remote-allow-origins='*' \
        --user-data-dir="${CHROME_PROFILE}" --no-first-run --disable-gpu about:blank > "${OUT}/page/chrome.log" 2>&1 &
    CHROME_PID=$!
    for _ in $(seq 1 20); do
        curl -sf "http://127.0.0.1:${CDP_PORT}/json/version" > /dev/null && break
        sleep 0.5
    done
    set +e
    node "${SCRIPT_DIR}/sim_page_proof.mjs" "${CDP_PORT}" "${CC_URL}" "${OUT}/page" 2>&1 | tee "${OUT}/page/driver.log"
    PAGE_RC=${PIPESTATUS[0]}
    set -e
    (( PAGE_RC == 0 )) || echo "FAIL page: sim_page_proof.mjs exit ${PAGE_RC} (${OUT}/page/driver.log)" >> "${RESULT}"
    python3 "${SCRIPT_DIR}/sim_page_verdicts.py" "${OUT}"
else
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
fi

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
