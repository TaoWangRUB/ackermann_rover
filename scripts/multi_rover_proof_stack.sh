#!/usr/bin/env bash
# A private Control Center stack for proving the multi-rover Control Center
# (openspec/changes/archive/2026-12-19-add-multi-rover-control-center, tasks 7.2 and 8). It runs in
# its own Docker Compose project and its own network, apart from the laptop's
# Control Center (control_center-*, ports 1883/8080/8086), which serves the
# simulator and the real rover and which this script never uses or changes.
#
#   ./scripts/multi_rover_proof_stack.sh up [options]    # start and wait until it works
#   ./scripts/multi_rover_proof_stack.sh status          # what runs, and the ports
#   ./scripts/multi_rover_proof_stack.sh down            # remove everything it started
#
# What `up` starts (project mrproof, network mrproof_default):
#   shared      the Control Center's broker (what the TX1 runs)
#   influx      its InfluxDB (own volume, removed by `down`)
#   cc          the Control Center from this checkout, with a `rovers:` list
#   witness     records every command topic on the shared broker
#   broker-ID   per rover, the rover's own broker with the configuration that
#               scripts/install_rover_control_center.sh generates for
#               --mirror-host=shared:1883 --rover-id=ID (the real bridge)
#   fake-ID     per fake rover, a fake rover (scripts/fake_rover_mqtt.py) on
#               its broker, speaking the topics of a rover without an id
#   broker-sim  with --sim ID: the broker of a simulated rover, bridged the
#               same way as ID; the simulator publishes to it (start_sim_session.sh
#               --publisher-config, port SIM_BROKER_PORT)
#
# Environment: PROOF_PROJECT (default mrproof), CC_PORT (default 18080),
# SIM_BROKER_PORT (default 18830).
#
# Ports: nothing is published except two loopback ports, the Control Center's
# page and API (CC_PORT, default 18080) and, with --sim, the simulated rover's
# broker (SIM_BROKER_PORT, default 18830). Both are bound to 127.0.0.1; neither
# is a port of the laptop's Control Center, and no rover is configured to
# reach them.
#
# Options of `up`:
#   --rovers X,Y      ids of the fake rovers (default alfa,bravo); each gets a rover
#                     broker, a bridge named after it and a fake
#   --single          one fake rover without an id, and a Control Center
#                     without a `rovers:` list: today's single-rover set-up
#   --sim ID          also the simulated rover ID (listed in `rovers:`)
#   --ui-dir DIR      the built page to serve (default control_center/ui/dist
#                     of this checkout; printed with its index.html hash)
#   --disarm-answer M how every fake answers a disarm or an E-STOP: completed
#                     (default, as rover_monitor once PX4 has disarmed), failed
#                     (stays armed, answers FAILED) or none (no answer)
#   --disarm-answer-s S  seconds until that answer (default 0.3)
#   --dir DIR         where the generated files and the records go (default:
#                     artifacts/ai/add-multi-rover-control-center/proof_stack/
#                     of the main checkout)
#
# The records of the fake rovers and of the witness are JSON lines in
# DIR/records/, readable on the host while the stack runs. DIR/stack.env tells
# a test the page's URL, the mode and the ids.
#
# The Control Center's image is the laptop's image (python and the same
# requirements) with this checkout's application code and the page on top; it
# is built here without a pull. The Dockerfile of control_center/ builds the
# same application layers.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
MAIN_DIR="$(cd "$(git -C "${REPO_DIR}" rev-parse --git-common-dir)/.." && pwd)"
INSTALLER="${REPO_DIR}/scripts/install_rover_control_center.sh"
# Two stacks can run side by side with different PROOF_PROJECT and CC_PORT.
PROJECT="${PROOF_PROJECT:-mrproof}"
CC_PORT="${CC_PORT:-18080}"
SIM_BROKER_PORT="${SIM_BROKER_PORT:-18830}"
BASE_IMAGE="${PROOF_BASE_IMAGE:-control_center-control_center:latest}"
BROKER_IMAGE="eclipse-mosquitto:2"
INFLUX_IMAGE="influxdb:2"
WAIT_S=90
# shellcheck disable=SC2016  # a topic: the $ is literal
BRIDGE_STATE_TOPIC='$SYS/broker/connection/+/state'

die() { echo "ERROR: $*" >&2; exit 1; }
log() { printf '[%s] %s\n' "$(date +%H:%M:%S)" "$*"; }
ID_RE='^[a-z0-9][a-z0-9_-]{0,31}$'

CMD="${1:-}"
if [[ -n "${CMD}" ]]; then shift; fi
ROVERS="alfa,bravo"; SINGLE=false; SIM_ID=""; UI_DIR="${REPO_DIR}/control_center/ui/dist"
DISARM_ANSWER="completed"; DISARM_ANSWER_S="0.3"
RUN_DIR="${MAIN_DIR}/artifacts/ai/add-multi-rover-control-center/proof_stack"
while [[ $# -gt 0 ]]; do
    case "$1" in
        --rovers)  [[ $# -ge 2 ]] || die "--rovers needs a value"; ROVERS="$2"; shift 2 ;;
        --single)  SINGLE=true; shift ;;
        --sim)     [[ $# -ge 2 ]] || die "--sim needs an id"; SIM_ID="$2"; shift 2 ;;
        --ui-dir)  [[ $# -ge 2 ]] || die "--ui-dir needs a directory"; UI_DIR="$(cd "$2" && pwd)"; shift 2 ;;
        --dir)     [[ $# -ge 2 ]] || die "--dir needs a directory"; RUN_DIR="$2"; shift 2 ;;
        --disarm-answer)
            [[ $# -ge 2 && "$2" =~ ^(completed|failed|none)$ ]] || die "--disarm-answer needs completed, failed or none"
            DISARM_ANSWER="$2"; shift 2 ;;
        --disarm-answer-s)
            [[ $# -ge 2 && "$2" =~ ^[0-9]+(\.[0-9]+)?$ ]] || die "--disarm-answer-s needs a number of seconds"
            DISARM_ANSWER_S="$2"; shift 2 ;;
        -h|--help) sed -n '2,/^set /{ /^#/s/^# \?//p }' "$0"; exit 0 ;;
        *) die "unknown argument: $1 (see --help)" ;;
    esac
done
COMPOSE=(docker compose -p "${PROJECT}" -f "${RUN_DIR}/compose.yaml")

cc_get() { curl -sf -m 3 "http://127.0.0.1:${CC_PORT}$1"; }

# ── status / down ────────────────────────────────────────────────────
if [[ "${CMD}" == status ]]; then
    docker ps --filter "label=com.docker.compose.project=${PROJECT}" --format 'table {{.Names}}\t{{.Status}}\t{{.Ports}}'
    [[ -f "${RUN_DIR}/stack.env" ]] && { echo; cat "${RUN_DIR}/stack.env"; }
    exit 0
fi
if [[ "${CMD}" == down ]]; then
    if [[ -f "${RUN_DIR}/compose.yaml" ]]; then
        "${COMPOSE[@]}" down -v --remove-orphans
    else
        log "no ${RUN_DIR}/compose.yaml: nothing of this stack to remove"
    fi
    left="$(docker ps -a --filter "label=com.docker.compose.project=${PROJECT}" --format '{{.Names}}')"
    [[ -z "${left}" ]] || die "still present: ${left}"
    log "stack ${PROJECT} removed (records stay in ${RUN_DIR}/records)"
    exit 0
fi
[[ "${CMD}" == up ]] || die "usage: $0 up|status|down [options] (see --help)"

# ── checks before anything starts ────────────────────────────────────
if [[ "${SINGLE}" == true ]]; then
    IDS=(single)
    [[ -z "${SIM_ID}" ]] || die "--single and --sim do not go together"
else
    IFS=, read -r -a IDS <<< "${ROVERS}"
    (( ${#IDS[@]} > 0 )) || die "--rovers is empty"
fi
ALL_IDS=("${IDS[@]}")
if [[ "${SINGLE}" != true ]]; then
    [[ -z "${SIM_ID}" ]] || ALL_IDS+=("${SIM_ID}")
    for id in "${ALL_IDS[@]}"; do
        [[ "${id}" =~ ${ID_RE} ]] || die "'${id}' is not a rover id (${ID_RE})"
        case "${id}" in health|alerts|cmd) die "'${id}' is a reserved word" ;; esac
    done
    [[ "$(printf '%s\n' "${ALL_IDS[@]}" | sort | uniq -d)" == "" ]] || die "an id is given twice: ${ALL_IDS[*]}"
fi
PORTS=("${CC_PORT}")
if [[ -n "${SIM_ID}" ]]; then PORTS+=("${SIM_BROKER_PORT}"); fi
for port in "${PORTS[@]}"; do
    [[ "${port}" != 1883 && "${port}" != 8080 && "${port}" != 8086 ]] || die "port ${port} is the laptop Control Center's"
    ! ss -Hltn "sport = :${port}" | grep -q . || die "port ${port} is in use"
done
[[ -z "$(docker ps -a --filter "label=com.docker.compose.project=${PROJECT}" --format '{{.Names}}')" ]] \
    || die "project ${PROJECT} already has containers: ./scripts/multi_rover_proof_stack.sh down"
docker image inspect "${BASE_IMAGE}" "${BROKER_IMAGE}" "${INFLUX_IMAGE}" >/dev/null \
    || die "an image is missing locally (${BASE_IMAGE}, ${BROKER_IMAGE}, ${INFLUX_IMAGE}); this script never pulls"
[[ -f "${UI_DIR}/index.html" ]] || die "${UI_DIR}/index.html is missing: build the page or give --ui-dir"
python3 -c 'import yaml' 2>/dev/null || die "python3 needs PyYAML to write the Control Center's configuration"
mkdir -p "${RUN_DIR}/records" "${RUN_DIR}/ctx"
# A previous run's records would be read as this run's evidence.
rm -f "${RUN_DIR}"/records/*.jsonl

# ── configuration of every part ──────────────────────────────────────
# The rover brokers: the installer's own output, one per rover, run in a
# scratch root so that it writes nothing on this machine. Only the listener
# changes: the brokers are reached from other containers of the private network.
gen_rover_conf() {  # gen_rover_conf ID|single
    local id="$1" root conf extra=()
    root="$(mktemp -d)"
    mkdir -p "${root}/etc/default"
    printf 'ROVER_BROKER_HOST=127.0.0.1\nROVER_STACK_ARGS="--with-telemetry --broker-host=127.0.0.1"\n' > "${root}/etc/default/rover-stack"
    [[ "${id}" == single ]] || extra=("--rover-id=${id}")
    ROVER_CC_ROOT="${root}" "${INSTALLER}" --no-switch --page-hosts=127.0.0.1 \
        --mirror-host=shared:1883 "${extra[@]}" > "${RUN_DIR}/installer-${id}.log" 2>&1 \
        || { cat "${RUN_DIR}/installer-${id}.log"; die "the installer failed for ${id}"; }
    conf="${root}/etc/rover-control-center/mosquitto.conf"
    grep -q '^listener 1883 127.0.0.1$' "${conf}" || die "the installer's broker configuration has no 'listener 1883 127.0.0.1' line"
    sed 's/^listener 1883 127.0.0.1$/listener 1883/' "${conf}" > "${RUN_DIR}/rover-${id}.conf"
    chmod 644 "${RUN_DIR}/rover-${id}.conf"
    rm -rf "${root}"
}
for id in "${ALL_IDS[@]}"; do gen_rover_conf "${id}"; done
printf 'listener 1883\nallow_anonymous true\npersistence false\nlog_dest stdout\n' > "${RUN_DIR}/shared.conf"
chmod 644 "${RUN_DIR}/shared.conf"

# The Control Center's configuration: the tracked file with the broker, the
# database and the listening address of this stack, and the rovers list.
CC_MODE=multi; [[ "${SINGLE}" == true ]] && CC_MODE=single
python3 - "${REPO_DIR}/control_center/config/control_center.yaml" "${RUN_DIR}/control_center.yaml" \
    "${CC_MODE}" "${ALL_IDS[*]}" <<'PYEOF'
import sys, yaml
src, dst, mode, ids = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4].split()
cfg = yaml.safe_load(open(src))
cfg["mqtt"]["broker_host"] = "shared"
cfg["influxdb"]["url"] = "http://influx:8086"
cfg["dashboard"]["host"] = "0.0.0.0"   # inside the container; published on 127.0.0.1 only
cfg["dashboard"].pop("hosts", None)
if mode == "multi":
    cfg["rovers"] = [{"id": i, "name": i.capitalize()} for i in ids]
with open(dst, "w") as f:
    f.write("# Written by scripts/multi_rover_proof_stack.sh from control_center/config/control_center.yaml\n")
    yaml.safe_dump(cfg, f, sort_keys=False)
PYEOF

# The Control Center image: the laptop's image with this checkout's code and page.
for item in main.py cc proto config; do
    rm -rf "${RUN_DIR:?}/ctx/${item}"; cp -r "${REPO_DIR}/control_center/${item}" "${RUN_DIR}/ctx/${item}"
done
rm -rf "${RUN_DIR}/ctx/static"; cp -r "${UI_DIR}" "${RUN_DIR}/ctx/static"
find "${RUN_DIR}/ctx" -name __pycache__ -prune -exec rm -rf {} +
cat > "${RUN_DIR}/ctx/Dockerfile" <<EOF
FROM ${BASE_IMAGE}
WORKDIR /app
RUN rm -rf /app/main.py /app/cc /app/proto /app/config /app/static
COPY main.py .
COPY cc/ cc/
COPY proto/ proto/
COPY config/ config/
RUN protoc --python_out=proto/ --proto_path=proto/ proto/rover_health.proto
COPY static/ /app/static
EOF
CODE_HASH="$(cd "${RUN_DIR}/ctx" && find main.py cc proto config static -type f -print0 | sort -z | xargs -0 sha256sum | sha256sum | cut -c1-12)"
IMAGE="mrproof-cc:${CODE_HASH}"
log "building ${IMAGE} (code of ${REPO_DIR}, page ${UI_DIR}/index.html $(sha256sum "${UI_DIR}/index.html" | cut -c1-12))"
docker build -q -t "${IMAGE}" "${RUN_DIR}/ctx" >/dev/null || die "image build failed"

# ── compose file ─────────────────────────────────────────────────────
HOST_USER="$(id -u):$(id -g)"
{
    echo "name: ${PROJECT}"
    echo "services:"
    cat <<EOF
  shared:
    image: ${BROKER_IMAGE}
    volumes: ["${RUN_DIR}/shared.conf:/mosquitto/config/mosquitto.conf:ro"]
  influx:
    image: ${INFLUX_IMAGE}
    environment:
      DOCKER_INFLUXDB_INIT_MODE: setup
      DOCKER_INFLUXDB_INIT_USERNAME: rover
      DOCKER_INFLUXDB_INIT_PASSWORD: rover-password
      DOCKER_INFLUXDB_INIT_ORG: rover
      DOCKER_INFLUXDB_INIT_BUCKET: rover_telemetry
      DOCKER_INFLUXDB_INIT_ADMIN_TOKEN: rover-dev-token
    volumes: ["influx_data:/var/lib/influxdb2"]
  cc:
    image: ${IMAGE}
    depends_on: [shared, influx]
    environment: {CC_CONFIG: /app/config/control_center.yaml}
    volumes: ["${RUN_DIR}/control_center.yaml:/app/config/control_center.yaml:ro"]
    ports: ["127.0.0.1:${CC_PORT}:8080"]
  witness:
    image: ${IMAGE}
    depends_on: [shared]
    user: "${HOST_USER}"
    environment: {PYTHONPATH: /app}
    volumes: ["${REPO_DIR}/scripts/fake_rover_mqtt.py:/fake/fake_rover_mqtt.py:ro", "${RUN_DIR}/records:/records"]
    command: ["python", "/fake/fake_rover_mqtt.py", "witness", "--broker", "shared:1883", "--record", "/records/witness.jsonl"]
EOF
    n=0
    for id in "${IDS[@]}"; do
        battery="$(python3 -c "print(round(15.0 - 0.8 * ${n}, 1))")"
        cat <<EOF
  broker-${id}:
    image: ${BROKER_IMAGE}
    depends_on: [shared]
    volumes: ["${RUN_DIR}/rover-${id}.conf:/mosquitto/config/mosquitto.conf:ro"]
  fake-${id}:
    image: ${IMAGE}
    depends_on: [broker-${id}]
    user: "${HOST_USER}"
    environment: {PYTHONPATH: /app}
    volumes: ["${REPO_DIR}/scripts/fake_rover_mqtt.py:/fake/fake_rover_mqtt.py:ro", "${RUN_DIR}/records:/records"]
    command: ["python", "/fake/fake_rover_mqtt.py", "rover", "--broker", "broker-${id}:1883", "--name", "${id}", "--battery", "${battery}", "--record", "/records/${id}.jsonl", "--disarm-answer", "${DISARM_ANSWER}", "--disarm-answer-s", "${DISARM_ANSWER_S}"]
EOF
        n=$((n + 1))
    done
    if [[ -n "${SIM_ID}" ]]; then
        cat <<EOF
  broker-${SIM_ID}:
    image: ${BROKER_IMAGE}
    depends_on: [shared]
    volumes: ["${RUN_DIR}/rover-${SIM_ID}.conf:/mosquitto/config/mosquitto.conf:ro"]
    ports: ["127.0.0.1:${SIM_BROKER_PORT}:1883"]
EOF
    fi
    printf 'volumes:\n  influx_data:\n'
} > "${RUN_DIR}/compose.yaml"
"${COMPOSE[@]}" config -q || die "the generated compose file is invalid (${RUN_DIR}/compose.yaml)"

# ── start and wait ───────────────────────────────────────────────────
log "starting project ${PROJECT} (${CC_MODE}; rovers ${ALL_IDS[*]})"
"${COMPOSE[@]}" up -d >/dev/null 2>"${RUN_DIR}/up.err" || { cat "${RUN_DIR}/up.err"; die "compose up failed"; }

deadline=$((SECONDS + WAIT_S))
for id in "${ALL_IDS[@]}"; do
    until [[ "$("${COMPOSE[@]}" exec -T "broker-${id}" mosquitto_sub -p 1883 -t "${BRIDGE_STATE_TOPIC}" -C 1 -W 2 2>/dev/null || true)" == 1 ]]; do
        (( SECONDS < deadline )) || { "${COMPOSE[@]}" logs "broker-${id}" | tail -5; die "the bridge of broker-${id} is not connected"; }
        sleep 1
    done
    log "bridge of broker-${id} is connected"
done
until cc_get /api/rovers >/dev/null 2>&1 || { [[ "${SINGLE}" == true ]] && cc_get /api/status >/dev/null 2>&1; }; do
    (( SECONDS < deadline )) || { "${COMPOSE[@]}" logs cc | tail -15; die "the Control Center does not answer on 127.0.0.1:${CC_PORT}"; }
    sleep 1
done
log "the Control Center answers on http://127.0.0.1:${CC_PORT}"
for id in "${IDS[@]}"; do
    qs=""; [[ "${SINGLE}" == true ]] || qs="?rover=${id}"
    until cc_get "/api/status${qs}" | python3 -c '
import json, sys
d = (json.load(sys.stdin).get("health") or {})
sys.exit(0 if d.get("data") and not d.get("stale", True) else 1)' 2>/dev/null; do
        (( SECONDS < deadline )) || { "${COMPOSE[@]}" logs cc | tail -15; die "the Control Center shows no fresh health of ${id}"; }
        sleep 1
    done
    log "the Control Center shows fresh health of ${id}"
done

cat > "${RUN_DIR}/stack.env" <<EOF
STACK_PROJECT=${PROJECT}
STACK_DIR=${RUN_DIR}
CC_URL=http://127.0.0.1:${CC_PORT}
CC_MODE=${CC_MODE}
FAKE_ROVERS=${IDS[*]}
SIM_ID=${SIM_ID}
SIM_BROKER=$([[ -n "${SIM_ID}" ]] && echo "127.0.0.1:${SIM_BROKER_PORT}")
RECORDS_DIR=${RUN_DIR}/records
IMAGE=${IMAGE}
DISARM_ANSWER=${DISARM_ANSWER}
DISARM_ANSWER_S=${DISARM_ANSWER_S}
EOF
log "stack is up: ${RUN_DIR}/stack.env"
