#!/usr/bin/env bash
# Which map rover-slam starts with: a new one after power-on, the same one again after every
# later restart (cameras, mapping or the whole stack, from the page or by the supervisor), so
# one fault in the middle of a session does not lose what was mapped.
#
#   slam_map.sh prepare    ExecStartPre, right before the launch: moves the map file
#                          (.rtabmap/rover.db) to .rtabmap/previous/ when a new map is due.
#                          RTAB-Map then finds no file and starts an empty one; it is never
#                          told to delete a map.
#   slam_map.sh stopping   ExecStop, before unit_stop.sh: notes when RTAB-Map is already dead.
#                          `ros2 launch` runs on without it, so systemd sees no fault.
#   slam_map.sh ended      ExecStopPost: notes how the run ended ($SERVICE_RESULT of systemd).
#   slam_map.sh new        by hand: the next start of mapping begins a new map.
#                          slam_map.sh new && sudo systemctl restart rover-slam
#
# ROVER_RTABMAP_DELETE_DB (/etc/default/rover-stack):
#   boot    (default) new map at the first start after power-on, kept after that. One way out of
#           a map that mapping cannot run with: when a run that started on a kept map fails
#           (crash, no /map), the next start gets a new one.
#   true    new map at every start
#   false   the map is always kept, also over a power-off, whatever happens
#
# On a kept map RTAB-Map begins a new section and joins it to the old part when it recognises the
# place (new_section below says why not at once).
#
# The newest 10 maps stay in .rtabmap/previous/, fewer when they take more than 2 GB (the Jetson
# Nano has about 6 GB free; the largest map seen so far is 94 MB, but one that is kept for days
# grows). Their names say when each was last written.
#
# The state is in /dev/shm/rover_units/slam_map.state, which is gone after a power-off: no
# state = first start. Nothing here may keep mapping from starting: every command ends with 0
# except for a wrong argument.
set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
run_dir="${ROVER_UNITS_RUN_DIR:-/dev/shm/rover_units}"                 # overrides for tests only
map_dir="${ROVER_SLAM_MAP_DIR:-$(cd "${SCRIPT_DIR}/../.." && pwd)/.rtabmap}"
db="${map_dir}/rover.db"          # RTABMAP_DB_PATH in rtabmap_slam.launch.py
backup_dir="${map_dir}/previous"
state_file="${run_dir}/slam_map.state"
request_file="${run_dir}/slam_map.new"
KEEP_BACKUPS=10
KEEP_BYTES="${ROVER_SLAM_MAP_KEEP_BYTES:-$((2 * 1024 * 1024 * 1024))}"   # override for tests only

log() { echo "[slam map] $*"; }

# started=new|kept (map of the last run), run=running|ok|failed (how it ended).
started='' run=''
read_state() {
    [[ -r "${state_file}" ]] || return 0
    started="$(sed -n 's/^started=//p' "${state_file}" | tail -n 1)"
    run="$(sed -n 's/^run=//p' "${state_file}" | tail -n 1)"
}
write_state() {   # started run
    if ! { mkdir -p "${run_dir}" \
            && printf 'started=%s\nrun=%s\n' "$1" "$2" > "${state_file}.tmp" \
            && mv -f "${state_file}.tmp" "${state_file}"; }; then
        log "cannot write ${state_file}: the next start may choose the wrong map"
    fi
}

set_aside() {
    local base dest n=2 suffix
    base="${backup_dir}/rover_$(date -r "${db}" +%Y%m%d_%H%M%S)"
    dest="${base}.db"
    while [[ -e "${dest}" ]]; do dest="${base}_${n}.db"; n=$((n + 1)); done
    if ! { mkdir -p "${backup_dir}" && mv -n "${db}" "${dest}" && [[ ! -e "${db}" ]]; }; then
        log "cannot move ${db} to ${backup_dir}: mapping goes on with the old map"
        return 1
    fi
    # SQLite's side files belong to the file they were written for.
    for suffix in -journal -wal -shm; do
        [[ -e "${db}${suffix}" ]] && mv -f "${db}${suffix}" "${dest}${suffix}"
    done
    log "the old map is now ${dest}"
    prune "${dest}"
}
prune() {   # keeps the newest maps within both limits, the one just moved always among them
    local kept=1 bytes file
    bytes="$(stat -c %s "$1")"
    while IFS= read -r file; do
        [[ "${file}" == "$1" ]] && continue
        kept=$((kept + 1))
        bytes=$((bytes + $(stat -c %s "${file}")))
        if (( kept > KEEP_BACKUPS || bytes > KEEP_BYTES )); then
            rm -f "${file}" "${file}-journal" "${file}-wal" "${file}-shm" \
                && log "removed the old backup ${file}"
        fi
    done < <(ls -1t "${backup_dir}"/rover_*.db 2>/dev/null)
}

prepare() {
    local mode="${ROVER_RTABMAP_DELETE_DB:-boot}" why=''
    read_state
    case "${mode}" in
        boot|true|false) ;;
        *) log "ROVER_RTABMAP_DELETE_DB='${mode}' is not boot, true or false: using boot"; mode=boot ;;
    esac
    if [[ -e "${request_file}" ]]; then
        why="asked for with slam_map.sh new"
    elif [[ "${mode}" == true ]]; then
        why="ROVER_RTABMAP_DELETE_DB=true"
    elif [[ "${mode}" == boot && -z "${started}" ]]; then
        why="first start since power-on"
    elif [[ "${mode}" == boot && "${started}" == kept && "${run}" == failed ]]; then
        why="mapping failed on the kept map"
    fi
    if [[ -e "${db}" && -z "${why}" ]] && ! new_section && [[ "${mode}" == boot ]]; then
        why="the map file cannot be used"
    fi
    if [[ ! -e "${db}" ]]; then
        log "new map (there is no map file)"
        write_state new running
    elif [[ -n "${why}" ]]; then
        log "new map (${why})"
        if set_aside; then
            write_state new running
        else
            new_section
            write_state kept running
        fi
    else
        log "the map is kept (${db})"
        write_state kept running
    fi
    rm -f "${request_file}"
}

# Makes the next run a separate section of the kept map. RTAB-Map saves where it had placed the
# old places, and a start in mapping mode (0.22.1, Rtabmap::init) takes those poses as they are and
# assumes that odometry still counts from the same origin. After a restart of the T265 it does not,
# and the old walls would stand in the wrong place, for Nav2 too, until the place is recognised.
# Without that saved placement (as after a run that was killed) /map shows only what was seen since
# the start, and the old part comes back, in the right place, when RTAB-Map recognises it. Only
# this cache is emptied: the places, their pictures and links stay.
new_section() {
    python3 - "${db}" <<'PY'
import sqlite3
import sys
try:
    con = sqlite3.connect(sys.argv[1], timeout=5)
    with con:
        con.execute('UPDATE Admin SET opt_ids=NULL, opt_poses=NULL, '
                    'opt_last_localization=NULL, opt_map=NULL')
    con.close()
except sqlite3.Error as err:
    print('[slam map] cannot prepare the kept map: %s' % err)
    sys.exit(1)
PY
}

rtabmap_alive() {   # anywhere below the launch that unit_exec.sh started
    local pid todo next
    pid="$(cat "${run_dir}/slam.pid" 2>/dev/null)"
    todo="${pid}"
    while [[ -n "${todo}" ]]; do
        next=''
        for pid in ${todo}; do
            [[ "$(cat "/proc/${pid}/comm" 2>/dev/null)" == rtabmap ]] && return 0
            next+=" $(pgrep -P "${pid}" 2>/dev/null | tr '\n' ' ')"
        done
        todo="${next//[[:space:]]/}"
        [[ -n "${todo}" ]] && todo="${next}"
    done
    return 1
}

# A stop while ExecStartPost still waits for /map ends that wait with SIGTERM. systemd 245 and 255
# call the result "signal" then, 237 "success" (measured). It is no fault unless the launch itself
# ($EXIT_CODE, $EXIT_STATUS) was killed by something else than a stop.
stopped_while_starting() {
    [[ "${SERVICE_RESULT}" == signal ]] || return 1
    case "${EXIT_CODE:-}" in
        dumped) return 1 ;;
        killed) [[ "${EXIT_STATUS:-}" =~ ^(TERM|INT|HUP)$ ]] ;;
        *) return 0 ;;
    esac
}

case "${1:-}" in
    prepare) prepare ;;
    stopping)
        read_state
        if [[ "${run}" == running ]] && ! rtabmap_alive; then
            log "RTAB-Map was not running any more: this run failed"
            write_state "${started}" failed
        fi
        ;;
    ended)
        read_state
        # Only a run that `prepare` began: the wait for odometry before it can end too.
        if [[ "${run}" == running ]]; then
            if [[ "${SERVICE_RESULT:-success}" == success ]] || stopped_while_starting; then
                write_state "${started}" ok
            else
                log "this run failed (${SERVICE_RESULT})"
                write_state "${started}" failed
            fi
        fi
        ;;
    new)
        if mkdir -p "${run_dir}" && touch "${request_file}"; then
            log "the next start of mapping begins a new map (sudo systemctl restart rover-slam)"
        fi
        ;;
    *) echo "usage: slam_map.sh prepare|stopping|ended|new" >&2; exit 2 ;;
esac
exit 0
