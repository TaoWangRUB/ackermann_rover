#!/usr/bin/env bash
# Stop a simulator session started by scripts/start_sim_session.sh.
#
# Usage (from host):
#   ./scripts/stop_sim_session.sh               # the session on domain 78
#   ./scripts/stop_sim_session.sh --domain 79
#   ./scripts/stop_sim_session.sh --dry-run     # only list what it would stop
#
# Stops exactly the processes of that session: every process that carries
# SIM_SESSION=sim_session_<domain> in its environment (start_sim_session.sh
# gives it to everything it starts in the container), then its tmux session.
# Nothing else in the container is touched (no stop_all.sh, no pkill by name).
# Order: rover_monitor and px4_bringup first with SIGINT (the drive mode
# unregisters from PX4), then PX4 SITL, the simulation (robot_bringup:
# Gazebo, RTAB-Map, Nav2) and the MicroXRCE agent; whatever is left after
# that gets SIGTERM, then SIGKILL.
# First of all it removes the session's options file
# (${XDG_RUNTIME_DIR:-/tmp}/sim_session_<domain>/session.env), so
# run_scenario.sh does not take a stopping session for a running one. The
# container's copy stays until the next start; the scenario runner checks
# that the session it names still runs.
# Last, it runs `fastdds shm clean` in the container (which shares /dev/shm with
# the host). The tool removes the shared-memory segments and ports of Fast DDS
# whose lock file no process holds; files of running nodes, of this or any
# other session, stay. Earlier sessions had left such files (2026-12-15: 66
# segments with no session running; why was not looked for), and with the
# session's profile a segment has 17.5 MB, about 0.5 GB for a whole session.
# It does not remove port files that have no lock file (99 of 52 kB each were
# left that way). The tool checks and deletes in two steps: a process starting
# in that instant could lose its lock file. If the tool cannot run or does not
# answer within 30 s, that is a warning and the stop goes on.
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

DOMAIN="78"
DRY_RUN=false
while [[ $# -gt 0 ]]; do
    case "$1" in
        --domain)   [[ $# -ge 2 ]] || { echo "ERROR: --domain needs a value" >&2; exit 2; }
                    DOMAIN="$2"; shift 2 ;;
        --domain=*) DOMAIN="${1#--domain=}"; shift ;;
        --dry-run)  DRY_RUN=true; shift ;;
        -h|--help)  sed -n '2,/^set /{ /^#/s/^# \?//p }' "$0"; exit 0 ;;
        *) echo "Unknown argument: $1 (see --help)" >&2; exit 2 ;;
    esac
done
[[ "${DOMAIN}" =~ ^[0-9]+$ ]] || { echo "ERROR: --domain must be a number" >&2; exit 2; }
NAME="sim_session_${DOMAIN}"
SESSION_ENV_FILE="${XDG_RUNTIME_DIR:-/tmp}/${NAME}/session.env"

log() { printf '[%s] %s\n' "$(date +%H:%M:%S)" "$*"; }
remove_session_env() {
    if [[ -f "${SESSION_ENV_FILE}" ]]; then
        rm -f "${SESSION_ENV_FILE}"
        log "removed ${SESSION_ENV_FILE}"
    fi
}

# Remove the Fast DDS shared-memory files whose lock no running process holds.
clean_shm() {
    local out
    # Exec only, so dc.sh's Tailscale resolution is not needed (as in start_sim_session.sh).
    # The mode is set after dc.sh is read: reading it loads the machine's own setting.
    # In a bash of its own, so that `timeout` can end a docker that does not answer.
    # shellcheck disable=SC2016
    if out=$(timeout 30 bash -c '
                source "$1/lib/dc.sh"
                export ROS_DDS_MODE=local
                dcomp exec -T ackermann_slam bash -c \
                    "source /opt/ros/\${ROS_DISTRO}/setup.bash && fastdds shm clean"
            ' _ "${SCRIPT_DIR}" 2>/dev/null); then
        log "shared memory: $(printf '%s\n' "${out}" | grep -E 'in use|cleaned' | paste -sd, | sed 's/,/, /g')"
    else
        log "WARNING: unused shared-memory files not removed (fastdds shm clean did not run in the container)"
    fi
}

# PIDs of the session's processes (environment marker; same user, pid: host).
session_pids() {
    # grep exits 2 for the environ files of other users' processes: not an error here.
    { grep -lsz -x "SIM_SESSION=${NAME}" /proc/[0-9]*/environ 2>/dev/null || true; } \
        | sed -n 's|^/proc/\([0-9]*\)/environ$|\1|p' | sort -n
}
# Session PIDs whose command line matches an extended regex (anchored at the
# program itself, so the bash -c wrappers around it do not match).
session_pids_matching() {
    local pid
    for pid in $(session_pids); do
        tr '\0' ' ' < "/proc/${pid}/cmdline" 2>/dev/null | grep -Eq "$1" && echo "${pid}"
    done
    return 0
}
alive() {
    local pid
    for pid in "$@"; do kill -0 "${pid}" 2>/dev/null && return 0; done
    return 1
}
# SIGINT to the processes of one part, wait for them to end.
stop_part() {
    local label="$1" regex="$2" wait_s="$3"
    local pids
    pids=$(session_pids_matching "${regex}")
    if [[ -z "${pids}" ]]; then
        log "${label}: not running"
        return 0
    fi
    log "${label}: SIGINT to ${pids//$'\n'/ }"
    # shellcheck disable=SC2086
    kill -INT ${pids} 2>/dev/null || true
    local deadline=$((SECONDS + wait_s))
    # shellcheck disable=SC2086
    while alive ${pids} && (( SECONDS < deadline )); do sleep 0.5; done
    # shellcheck disable=SC2086
    if alive ${pids}; then
        log "${label}: still running after ${wait_s} s (cleaned up below)"
    else
        log "${label}: stopped"
    fi
}

if [[ -z "$(session_pids)" ]] && ! tmux has-session -t "${NAME}" 2>/dev/null; then
    ${DRY_RUN} || { remove_session_env; clean_shm; }
    log "No session ${NAME} is running."
    exit 0
fi

if ${DRY_RUN}; then
    for part in "rover_monitor|^[^ ]*python3 [^ ]*/ros2 launch rover_monitor " \
                "px4_bringup|^[^ ]*python3 [^ ]*/ros2 launch px4_bringup " \
                "PX4 SITL|^[^ ]*/bin/px4( |$)" \
                "simulation|^[^ ]*python3 [^ ]*/ros2 launch robot_bringup " \
                "XRCE agent|^[^ ]*/MicroXRCEAgent "; do
        echo "${part%%|*} (SIGINT): $(session_pids_matching "${part#*|}" | tr '\n' ' ')"
    done
    echo "all processes of ${NAME} (SIGTERM/SIGKILL if left over): $(session_pids | wc -l)"
    for pid in $(session_pids); do
        printf '  %s %s\n' "${pid}" "$(tr '\0\n' '  ' < "/proc/${pid}/cmdline" 2>/dev/null | tr -s ' ' | cut -c1-100)"
    done
    tmux has-session -t "${NAME}" 2>/dev/null && echo "tmux session ${NAME}: would be closed"
    [[ -f "${SESSION_ENV_FILE}" ]] && echo "${SESSION_ENV_FILE}: would be removed"
    echo "Fast DDS shared-memory files whose lock no running process holds: would be removed (fastdds shm clean)"
    exit 0
fi

remove_session_env
stop_part "rover_monitor" '^[^ ]*python3 [^ ]*/ros2 launch rover_monitor ' 20
stop_part "px4_bringup"   '^[^ ]*python3 [^ ]*/ros2 launch px4_bringup ' 20
stop_part "PX4 SITL"      '^[^ ]*/bin/px4( |$)' 20
stop_part "simulation"    '^[^ ]*python3 [^ ]*/ros2 launch robot_bringup ' 40
stop_part "XRCE agent"    '^[^ ]*/MicroXRCEAgent ' 10

for sig in TERM KILL; do
    left=$(session_pids)
    [[ -n "${left}" ]] || break
    log "left over, SIG${sig}: $(for p in ${left}; do printf '%s(%s) ' "${p}" "$(cat /proc/${p}/comm 2>/dev/null)"; done)"
    # shellcheck disable=SC2086
    kill -${sig} ${left} 2>/dev/null || true
    deadline=$((SECONDS + 5))
    while [[ -n "$(session_pids)" ]] && (( SECONDS < deadline )); do sleep 0.5; done
done

if tmux has-session -t "${NAME}" 2>/dev/null; then
    tmux kill-session -t "${NAME}"
    log "tmux session ${NAME} closed"
fi

clean_shm
left=$(session_pids)
if [[ -n "${left}" ]]; then
    log "WARNING: still running: ${left//$'\n'/ }"
    exit 1
fi
log "Session ${NAME} stopped (no process with SIM_SESSION=${NAME} left)."
