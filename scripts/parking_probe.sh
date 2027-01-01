#!/usr/bin/env bash
# What a bay parking run in the simulator does between Nav2 and the wheels (openspec change
# add-bay-parking, tasks 1.3 (a), 6.4, 7.1). parking_probe.py says what is recorded and judged.
#
# Usage (from the host, dev container running):
#   ./scripts/parking_probe.sh start OUT      # before or beside run_scenario.sh: records in the
#                                             # background, returns at once
#   ./scripts/run_scenario.sh park_nose_in --fresh
#   ./scripts/parking_probe.sh stop OUT       # stops the recorder, prints the report
#   ./scripts/parking_probe.sh reverse OUT    # DRIVES the simulated rover (a fresh hall session,
#                                             # rover at the start place): reverse, turn, stop
#   ./scripts/parking_probe.sh report OUT     # the report of a recording again
#
# OUT is a file under this repository (e.g. artifacts/ai/<task>/R1.jsonl); start appends its own
# messages to OUT.log. `start` waits until a simulator session is ready (session.env), and again
# after that session has stopped, until `stop`: it can be given before run_scenario.sh --fresh.
#
# Option: --domain N   the session's ROS domain (default 78; never 0, the real rover's)
#
# `start` only subscribes. `reverse` sends /cmd_vel and arms PX4, in the session's domain on this
# machine only (ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST), and refuses to run without Gazebo's pose
# feed: it cannot reach a real rover. It disarms at the end and on Ctrl-C.
#
# Exit code of stop, report and reverse: 0 every verdict PASS, 1 a FAIL, 2 the probe was aborted,
# 3 not run or not everything measured.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
NOT_RUN=3
DOMAIN=78
ARGS=()
usage() { echo "ERROR: $*" >&2; exit "${NOT_RUN}"; }
while [[ $# -gt 0 ]]; do
    case "$1" in
        --domain) [[ $# -ge 2 ]] || usage "--domain needs a value"; DOMAIN="$2"; shift 2 ;;
        -h|--help) sed -n '2,/^set /{ /^#/s/^# \?//p }' "$0"; exit 0 ;;
        -*) usage "unknown option $1 (see --help)" ;;
        *) ARGS+=("$1"); shift ;;
    esac
done
[[ "${DOMAIN}" =~ ^[0-9]+$ && "${DOMAIN}" -ge 1 && "${DOMAIN}" -le 232 ]] \
    || usage "--domain must be 1..232 (0 is the real rover's)"
[[ ${#ARGS[@]} -eq 2 ]] || usage "give start, stop, reverse or report, and a file (see --help)"
COMMAND="${ARGS[0]}"
OUT="$(realpath -m "${ARGS[1]}")"
[[ -d "${ROOT}/.git" ]] || usage "run it from the main checkout: the container has that one at /workspace"
[[ "${OUT}" == "${ROOT}"/* ]] || usage "${ARGS[1]} is not under ${ROOT}"
CT_OUT="/workspace/${OUT#"${ROOT}"/}"
NAME="sim_session_${DOMAIN}"
SESSION_ENV_FILE="${XDG_RUNTIME_DIR:-/tmp}/${NAME}/session.env"

# The session's launch process runs with the session's marker (as run_scenario.sh checks it).
session_ready() {
    local pid
    [[ -f "${SESSION_ENV_FILE}" ]] || return 1
    pid="$(sed -n 's/^LAUNCH_PID=\([0-9]*\)$/\1/p' "${SESSION_ENV_FILE}")"
    [[ -n "${pid}" ]] && grep -qsz -x "SIM_SESSION=${NAME}" "/proc/${pid}/environ"
}
# parking_probe.py in the container with the session's environment.
in_session() {
    # shellcheck source=/dev/null
    source "${SCRIPT_DIR}/lib/dc.sh"
    # .env.local may say tailscale: then no dcomp call works while Tailscale is down (sim_doctor.sh).
    export ROS_DDS_MODE=local
    export DC_EXEC_ENV="SIM_SESSION=${NAME} ROS_DOMAIN_ID=${DOMAIN} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS= GZ_PARTITION=${NAME} GZ_IP=127.0.0.1"
    dcomp exec -T ackermann_slam bash -c "source /opt/ros/\${ROS_DISTRO}/setup.bash; source /workspace/install/setup.bash; exec python3 -u /workspace/scripts/parking_probe.py $1 $(printf '%q' "${CT_OUT}") --session-env /tmp/${NAME}/session.env"
}
# The recorder of this file in the container (by the file's full name; not the docker client, whose
# end would hide the last lines and the exit code).
recorder_pids() { pgrep -f "^python3 -u [^ ]*/parking_probe.py record ${CT_OUT} " || true; }

case "${COMMAND}" in
    start)
        [[ ! -e "${OUT}" ]] || usage "${OUT} exists: give a new file"
        mkdir -p "$(dirname "${OUT}")"
        rm -f "${OUT}.stop"
        setsid nohup "${BASH_SOURCE[0]}" --domain "${DOMAIN}" _follow "${OUT}" > "${OUT}.log" 2>&1 < /dev/null &
        echo "recording to ${OUT} as soon as session ${NAME} is ready; end it with: $0 stop ${ARGS[1]}"
        ;;
    _follow)   # started by `start`: one recorder per session until OUT.stop appears
        while [[ ! -e "${OUT}.stop" ]]; do
            if session_ready; then
                in_session record || true
            fi
            sleep 1
        done
        rm -f "${OUT}.stop"
        ;;
    stop)
        : > "${OUT}.stop"
        for pid in $(recorder_pids); do
            # Started by the container's user: the same uid as here.
            kill -TERM "${pid}" 2>/dev/null || true
        done
        for _ in $(seq 20); do
            [[ -n "$(recorder_pids)" || -e "${OUT}.stop" ]] || break
            sleep 1
        done
        [[ -z "$(recorder_pids)" ]] || echo "WARN: a recorder of ${OUT} still runs: $(recorder_pids)" >&2
        [[ -s "${OUT}" ]] || usage "nothing was recorded; see ${OUT}.log"
        exec python3 "${SCRIPT_DIR}/parking_probe.py" report "${OUT}"
        ;;
    report)
        [[ -s "${OUT}" ]] || usage "no recording ${OUT}"
        exec python3 "${SCRIPT_DIR}/parking_probe.py" report "${OUT}"
        ;;
    reverse)
        [[ ! -e "${OUT}" ]] || usage "${OUT} exists: give a new file"
        session_ready || usage "no ready simulator session on domain ${DOMAIN} (start_sim_session.sh)"
        mkdir -p "$(dirname "${OUT}")"
        # Ctrl-C and SIGTERM go on to the probe, which stops the rover and disarms.
        trap 'pkill -TERM -f "^python3 -u [^ ]*/parking_probe.py reverse ${CT_OUT} " 2>/dev/null || true' INT TERM
        in_session reverse &
        code=0
        while :; do
            wait $! && code=0 || code=$?
            kill -0 $! 2>/dev/null || break
        done
        [[ -s "${OUT}" ]] || exit "${code}"
        report=0
        python3 "${SCRIPT_DIR}/parking_probe.py" report "${OUT}" || report=$?
        [[ "${code}" -eq 0 ]] || exit "${code}"
        exit "${report}"
        ;;
    *) usage "unknown command ${COMMAND} (see --help)" ;;
esac
