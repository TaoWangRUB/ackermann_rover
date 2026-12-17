#!/usr/bin/env bash
# Replay a recording of the real rover through its own perception and Nav2 costmap chain on
# this laptop, in an isolated ROS domain, and record what the chain produces.
#
# The rover's recorder (scripts/record_bag.sh) stores camera images, depth, odometry and TF, but
# not /scan, the costmaps or the blind-zone hold's output. This plays such a bag with --clock
# into the same launch files and parameter files the rover runs (use_sim_time:=true) and records
# an MCAP bag of the results, for questions like "when did the costmap mark that object" or
# "where do these cells in front of the rover come from".
#
# Usage (from host, dev container running):
#   ./scripts/replay_rover_bag.sh --bag run_20261217_1627_seg1             # name under /mnt/DataStore/rover_bags
#   ./scripts/replay_rover_bag.sh --bag /mnt/DataStore/rover_bags/run_20261217_1627_seg2 --hold off
#   ./scripts/replay_rover_bag.sh --bag run_20261217_1627_seg2 --rate 0.5  # slower than real time
#   ./scripts/replay_rover_bag.sh --bag run_20261217_1627_seg3 --slam      # with RTAB-Map: /map, global costmap
#   ./scripts/replay_rover_bag.sh --bag run_20261217_1627_seg1 \
#       --param local_costmap/local_costmap:update_frequency=10.0 \
#       --param rgbd_to_scan:scan_height=5                               # experiments
#   ./scripts/replay_rover_bag.sh --bag run_20261217_1627_seg1 --keep      # keep the work files and the bag copy
#
# Options:
#   --bag NAME|DIR    the recording: a rosbag2 MCAP directory, or its name under
#                     /mnt/DataStore/rover_bags or <repo>/bags. The .mcap must end with the MCAP
#                     footer (a file still being copied is refused).
#   --out DIR         output directory (default <repo>/log/replay/<bag>_<YYYYmmdd_HHMMSS>); it
#                     must lie in the tree the container mounts at /workspace.
#   --rate X          playback rate (default 1.0). See "Timing" below before using another.
#   --hold on|off     the blind-zone hold's `enabled` (default: the parameter file's, on).
#   --slam            also run RTAB-Map (the rover's SLAM launch, a new throwaway database in the
#                     work directory): /map and the global costmap exist and are recorded. The
#                     bag's own map -> odom is then dropped (RTAB-Map publishes it).
#   --param NODE:NAME=VALUE  (repeatable) a parameter for the replay only. NODE is a section of
#                     Nav2's parameter file (local_costmap/local_costmap, global_costmap/global_costmap,
#                     blind_zone_hold, collision_monitor, controller_server, ...; NAME may be
#                     dotted, e.g. obstacle_layer.scan.raytrace_max_range): set in a copy of
#                     the file given to the launch as nav2_params_file. Any other NODE is a node
#                     name of the launch (rgbd_to_scan, rtabmap, ...): added after the parameters
#                     its launch file writes (scripts/replay_rover_chain.launch.py). A NODE that
#                     no node of the replay has makes the replay fail.
#   --domain N        ROS domain of the replay (default 88; 0 is refused: it is the rover's).
#   --timeout S       longest wait for the stack to come up, seconds (default 300).
#   --keep            keep the work directory (launch configs, parameter copy, RTAB-Map database,
#                     the copy of the bag); default: removed at the end, logs and output bag stay.
#
# What runs (every process in the container with REPLAY_SESSION=replay_<domain>,
# ROS_DOMAIN_ID=<domain>, ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST, ROS_STATIC_PEERS empty: the
# laptop otherwise peers with the real rover on domain 0; the Fast DDS profile of simulator
# sessions, config/fastdds_sim_session.xml, whose 16 MB shared-memory segment carries a 614 kB
# depth image):
#   perception  robot_bringup.launch.py with the arguments of ExecStart in
#               scripts/systemd/units/rover-slam.service.in (the unit's Environment= defaults
#               for its variables), use_sim_time:=true. Without --slam only depthimage_to_laserscan
#               (rgbd_to_scan, /scan) of that launch runs: RTAB-Map, rgbd_sync, point_cloud_xyz and
#               obstacles_detection are left out (nothing of Nav2 reads them).
#   nav2        robot_bringup.launch.py with the arguments of rover-nav2.service.in (Nav2 as on
#               the rover: controller and planner servers with the costmaps, collision monitor,
#               blind-zone hold, behaviours, smoother, BT navigator), use_sim_time:=true. Its
#               /cmd_vel stays in the replay's domain; no goal is sent; no PX4, no vehicle
#               interface, no Control Center, no MQTT.
#   prime       until the playback starts: /clock held at the bag's start time, the bag's
#               /tf_static, first odom -> base_link and map -> odom, first /t265/odom_base, so
#               that Nav2 can activate (scripts/replay_rover_bag_helper.py prime). Also with
#               --slam: RTAB-Map publishes no map -> odom before it has data, and the planner
#               does not activate without it.
#   relay       --slam only: the bag's /tf (played on /replay/bag_tf) to /tf without its
#               map -> odom, which RTAB-Map then publishes.
#   record      ros2 bag record (MCAP, --use-sim-time: the output bag's times are bag times).
#   play        ros2 bag play --clock 100 --rate X, every topic but /cmd_vel.
#
# Output in --out:
#   bag/          /scan, /scan_blind_zone_hold, /local_costmap/{costmap, costmap_updates,
#                 costmap_raw, costmap_raw_updates, published_footprint}, /collision_monitor_state,
#                 /cmd_vel, /tf, /tf_static, /clock; with --slam also /map and the same five of
#                 /global_costmap.
#   logs/         one log per process (perception, nav2, prime, record, play, relay), ros/ (the
#                 nodes' own log files), stack.txt (what ran, with which arguments).
#   summary.txt   messages per topic of the output bag, the playback's real-time ratio, the
#                 costmap update loop's passes per bag second, the hold's lines, ERROR lines.
#
# Timing (read before drawing conclusions on how fast something reacts):
#   - The bag plays by its log times, the times the rover's recorder received the messages, and
#     the nodes stamp their output with the camera's stamps. On the rover the recorder took the
#     camera's images 0.3-0.8 s after their stamps, up to 23 s in a recording's first seconds
#     (measured in run_20261217_1627_seg1); the live chain on the rover may have had them
#     sooner. Some images are in the bag twice (same stamp).
#   - Nav2's costmap update loop runs at update_frequency on the wall clock, its publishing on
#     the bag's clock (measured with the local costmap, 5 Hz: 5.0 passes per bag second at
#     --rate 1, 10.0 at --rate 0.5). At a --rate other than 1 the costmap therefore updates
#     5/rate times per bag second, not 5 as on the rover: use --rate 1 for questions of timing.
#     summary.txt gives the passes per bag second (published_footprint, one per pass); fewer
#     than update_frequency x 1/rate means this laptop did not keep up.
#
# Refuses to start when a simulator session or another replay runs (scripts/sim_doctor.sh
# --preflight, a lock file and the REPLAY_SESSION marker), when the domain is 0, or when the bag
# lacks the depth image, its camera_info, /t265/odom_base, /tf or /tf_static.
#
# At the end (also on Ctrl-C or a failure) it stops every process it started (by the
# REPLAY_SESSION marker, never by name alone), closes its tmux session replay_<domain>, runs
# `fastdds shm clean`, and says whether anything is left. Exit code 0 when the output bag has
# /scan and local costmap messages, 1 otherwise or on a failure, 2 for wrong arguments.
set -euo pipefail

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
    sed -n '2,/^set /{ /^#/s/^# \?//p }' "$0"
    exit 0
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=lib/dc.sh
source "${SCRIPT_DIR}/lib/dc.sh"
# Exec only (no compose up): the host-side Tailscale resolution of dc.sh is not needed.
export ROS_DDS_MODE=local

BAG_ARG=""
OUT=""
RATE="1.0"
HOLD=""
SLAM=false
PARAMS=()
DOMAIN="88"
TIMEOUT=300
KEEP=false
need() { [[ $# -ge 2 ]] || { echo "ERROR: $1 needs a value" >&2; exit 2; }; }
while [[ $# -gt 0 ]]; do
    case "$1" in
        --bag)     need "$@"; BAG_ARG="$2"; shift 2 ;;
        --out)     need "$@"; OUT="$2"; shift 2 ;;
        --rate)    need "$@"; RATE="$2"; shift 2 ;;
        --hold)    need "$@"; HOLD="$2"; shift 2 ;;
        --slam)    SLAM=true; shift ;;
        --param)   need "$@"; PARAMS+=("$2"); shift 2 ;;
        --domain)  need "$@"; DOMAIN="$2"; shift 2 ;;
        --timeout) need "$@"; TIMEOUT="$2"; shift 2 ;;
        --keep)    KEEP=true; shift ;;
        *) echo "Unknown argument: $1 (see --help)" >&2; exit 2 ;;
    esac
done
[[ -n "${BAG_ARG}" ]] || { echo "ERROR: --bag is required (see --help)" >&2; exit 2; }
if ! [[ "${RATE}" =~ ^[0-9]*\.?[0-9]+$ ]] || ! awk -v r="${RATE}" 'BEGIN{exit !(r > 0)}'; then
    echo "ERROR: --rate must be a number > 0" >&2; exit 2
fi
case "${HOLD}" in ""|on|off) ;; *) echo "ERROR: --hold must be on or off" >&2; exit 2 ;; esac
[[ -n "${HOLD}" ]] && PARAMS=("blind_zone_hold:enabled=$([[ "${HOLD}" == on ]] && echo true || echo false)" "${PARAMS[@]}")
[[ "${DOMAIN}" =~ ^[0-9]+$ && "${DOMAIN}" -le 232 ]] || { echo "ERROR: --domain must be 1..232" >&2; exit 2; }
if [[ "${DOMAIN}" -eq 0 ]]; then
    echo "ERROR: --domain 0 is the real rover's ROS domain: a replay there reaches the rover. Refused." >&2
    exit 2
fi
[[ "${TIMEOUT}" =~ ^[0-9]+$ ]] || { echo "ERROR: --timeout must be whole seconds" >&2; exit 2; }
for p in "${PARAMS[@]}"; do
    [[ "${p}" =~ ^[A-Za-z0-9_/]+:[A-Za-z0-9_.]+=[^[:space:]]+$ ]] \
        || { echo "ERROR: --param ${p}: expected NODE:NAME=VALUE without spaces" >&2; exit 2; }
done

NAME="replay_${DOMAIN}"
log()  { printf '[%s] %s\n' "$(date +%H:%M:%S)" "$*"; }
die()  { log "FAILED: $*"; exit 1; }

# ── refusals ─────────────────────────────────────────────────────────────
LOCK_FILE="${XDG_RUNTIME_DIR:-/tmp}/replay_rover_bag.lock"
exec 9>"${LOCK_FILE}"
flock -n 9 || { echo "ERROR: another replay holds ${LOCK_FILE}" >&2; exit 1; }
marker_pids() {   # processes of this replay (environment marker; the container shares /proc)
    { grep -lsz -x "REPLAY_SESSION=${NAME}" /proc/[0-9]*/environ 2>/dev/null || true; } \
        | sed -n 's|^/proc/\([0-9]*\)/environ$|\1|p' | sort -n
}
if [[ -n "$({ grep -lsz "^REPLAY_SESSION=" /proc/[0-9]*/environ 2>/dev/null || true; } | head -1)" ]] \
        || tmux has-session -t "${NAME}" 2>/dev/null; then
    echo "ERROR: processes of a replay (REPLAY_SESSION=...) or tmux session ${NAME} exist: another replay runs or was left over" >&2
    exit 1
fi
if ! doctor="$("${SCRIPT_DIR}/sim_doctor.sh" --preflight 2>&1)"; then
    printf '%s\n' "${doctor}" | grep -E '^(FAIL|sim_doctor)' >&2 || true
    echo "ERROR: sim_doctor.sh --preflight failed: a simulator session or a build in the container's tree runs. Refused." >&2
    exit 1
fi

# ── paths: the container's /workspace ──────────────────────────────────
CT_ID="$(dcomp ps -q ackermann_slam 2>/dev/null | head -1)"
[[ -n "${CT_ID}" ]] || die "the dev container (service ackermann_slam) does not run"
WS_HOST="$(docker inspect -f '{{range .Mounts}}{{if eq .Destination "/workspace"}}{{.Source}}{{end}}{{end}}' "${CT_ID}")"
[[ -n "${WS_HOST}" ]] || die "cannot find the container's /workspace mount"
WS_HOST="$(realpath "${WS_HOST}")"
to_ct() {   # host path -> container path, fails outside the mounted tree
    local p; p="$(realpath -m "$1")"
    case "${p}" in
        "${WS_HOST}")   echo "/workspace" ;;
        "${WS_HOST}"/*) echo "/workspace${p#"${WS_HOST}"}" ;;
        *) return 1 ;;
    esac
}
CT_SCRIPTS="$(to_ct "${SCRIPT_DIR}")" || die "${SCRIPT_DIR} is outside the container's /workspace (${WS_HOST})"
PROFILE="config/fastdds_sim_session.xml"
[[ -s "${WS_HOST}/${PROFILE}" ]] || die "${WS_HOST}/${PROFILE} is missing: without it depth images are lost"

# ── stop: everything with the marker, then the tmux session ─────────────
STOPPED=false
pids_matching() {
    local pid
    for pid in $(marker_pids); do
        tr '\0' ' ' < "/proc/${pid}/cmdline" 2>/dev/null | grep -Eq "$1" && echo "${pid}"
    done
    return 0
}
alive() { local p; for p in "$@"; do kill -0 "${p}" 2>/dev/null && return 0; done; return 1; }
stop_part() {   # label, regex, seconds
    local pids deadline
    pids="$(pids_matching "$2")"
    [[ -n "${pids}" ]] || return 0
    log "stopping $1 (SIGINT to ${pids//$'\n'/ })"
    # shellcheck disable=SC2086
    kill -INT ${pids} 2>/dev/null || true
    deadline=$((SECONDS + $3))
    # shellcheck disable=SC2086
    while alive ${pids} && (( SECONDS < deadline )); do sleep 0.5; done
    # shellcheck disable=SC2086
    if alive ${pids}; then log "  $1 still runs after $3 s (killed below)"; fi
}
stop_all() {
    ${STOPPED} && return 0
    STOPPED=true
    stop_part "player"     '^[^ ]*python3 [^ ]*/ros2 bag play '    10
    stop_part "recorder"   '^[^ ]*python3 [^ ]*/ros2 bag record '  30
    stop_part "helpers"    'replay_rover_bag_helper\.py (prime|tf-relay)' 10
    stop_part "nav2"       '^[^ ]*python3 [^ ]*/ros2 launch .*replay_config:=[^ ]*/nav2\.json' 40
    stop_part "perception" '^[^ ]*python3 [^ ]*/ros2 launch .*replay_config:=[^ ]*/perception\.json' 40
    local sig left deadline
    for sig in TERM KILL; do
        left="$(marker_pids)"
        [[ -n "${left}" ]] || break
        log "left over, SIG${sig}: $(for p in ${left}; do printf '%s(%s) ' "${p}" "$(tr '\0' ' ' < "/proc/${p}/cmdline" 2>/dev/null | cut -c1-60)"; done)"
        # shellcheck disable=SC2086
        kill -${sig} ${left} 2>/dev/null || true
        deadline=$((SECONDS + 5))
        while [[ -n "$(marker_pids)" ]] && (( SECONDS < deadline )); do sleep 0.5; done
    done
    tmux has-session -t "${NAME}" 2>/dev/null && tmux kill-session -t "${NAME}"
    local out
    # The shared-memory files of Fast DDS whose lock no process holds (as stop_sim_session.sh).
    # shellcheck disable=SC2016  # expanded in that bash and in the container
    if out="$(DC_EXEC_ENV='' timeout 30 bash -c 'source "$1/lib/dc.sh"; export ROS_DDS_MODE=local; dcomp exec -T ackermann_slam bash -c "source /opt/ros/\${ROS_DISTRO}/setup.bash && fastdds shm clean"' _ "${SCRIPT_DIR}" 2>/dev/null)"; then
        log "shared memory: $(printf '%s\n' "${out}" | grep -E 'in use|cleaned' | paste -sd, -)"
    else
        log "WARNING: fastdds shm clean did not run"
    fi
    left="$(marker_pids)"
    if [[ -n "${left}" ]] || tmux has-session -t "${NAME}" 2>/dev/null; then
        log "WARNING: still running: ${left//$'\n'/ } $(tmux has-session -t "${NAME}" 2>/dev/null && echo "tmux ${NAME}")"
        return 1
    fi
    log "stopped: no process with REPLAY_SESSION=${NAME} left, tmux session ${NAME} closed"
}
cleanup() {
    local rc=$?
    stop_all || rc=1
    if [[ -n "${WORK:-}" && -d "${WORK}" ]]; then
        if ${KEEP}; then log "kept: ${WORK}"; else rm -rf "${WORK}"; fi
    fi
    exit "${rc}"
}
trap cleanup EXIT
trap 'exit 130' INT TERM

# ── the bag ──────────────────────────────────────────────────────────────
BAG=""
for cand in "${BAG_ARG}" "/mnt/DataStore/rover_bags/${BAG_ARG}" "${PROJECT_DIR}/bags/${BAG_ARG}" "${WS_HOST}/bags/${BAG_ARG}"; do
    if [[ -d "${cand}" ]]; then BAG="$(realpath "${cand}")"; break; fi
done
[[ -n "${BAG}" ]] || die "no bag directory ${BAG_ARG} (as a path, under /mnt/DataStore/rover_bags or bags/)"
BAG_NAME="$(basename "${BAG}")"
[[ -f "${BAG}/metadata.yaml" ]] || die "${BAG} has no metadata.yaml"
mapfile -t MCAPS < <(find "${BAG}" -maxdepth 1 -name '*.mcap' | sort)
(( ${#MCAPS[@]} )) || die "${BAG} has no .mcap file (only MCAP bags are replayed)"
for f in "${MCAPS[@]}"; do
    # Every complete MCAP file ends with its magic; a file still being copied does not.
    [[ "$(tail -c 8 "${f}" | od -An -c | tr -d ' ')" == '211MCAP0\r\n' ]] \
        || die "${f} does not end with the MCAP footer: incomplete (still being copied?)"
done
declare -A COUNT=()
while read -r topic n; do COUNT["${topic}"]="${n}"; done < <(
    awk '/^ *name: /{n=$2} /^ *message_count: /{ if (n != "") { print n, $2; n = "" } }' "${BAG}/metadata.yaml")
# The scan's depth (robot_bringup scan_depth): the camera's own depth when the recording has it,
# else the depth aligned to colour, which the rover used for /scan until 2026-12-17.
if (( ${COUNT[/d435i/depth/image_rect_raw]:-0} > 0 && ${COUNT[/d435i/depth/camera_info]:-0} > 0 )); then
    SCAN_DEPTH=raw
else
    SCAN_DEPTH=aligned
fi
log "scan from: ${SCAN_DEPTH} depth (robot_bringup scan_depth:=${SCAN_DEPTH}; raw when the recording has /d435i/depth/image_rect_raw)"
for t in /d435i/aligned_depth_to_color/image_raw /d435i/aligned_depth_to_color/camera_info \
         /t265/odom_base /tf /tf_static; do
    if [[ "${SCAN_DEPTH}" == raw && "${t}" == /d435i/aligned_depth_to_color/* ]]; then continue; fi
    (( ${COUNT[${t}]:-0} > 0 )) || die "${BAG} has no messages on ${t}: the chain cannot run on it"
done
if ${SLAM}; then
    # RTAB-Map takes the colour image and the depth aligned to it, whatever /scan is made from.
    for t in /d435i/color/image_raw /d435i/color/camera_info \
             /d435i/aligned_depth_to_color/image_raw /d435i/aligned_depth_to_color/camera_info; do
        (( ${COUNT[${t}]:-0} > 0 )) || die "--slam: ${BAG} has no messages on ${t}"
    done
fi
BAG_NS="$(awk '/^  duration:/{d=1} d && /nanoseconds:/{print $2; exit}' "${BAG}/metadata.yaml")"

STAMP="$(date +%Y%m%d_%H%M%S)"
OUT="${OUT:-${PROJECT_DIR}/log/replay/${BAG_NAME}_${STAMP}}"
[[ "${OUT}" != *[[:space:]]* ]] || die "--out must not contain spaces"
[[ ! -e "${OUT}" || -z "$(ls -A "${OUT}" 2>/dev/null)" ]] || die "${OUT} exists and is not empty"
mkdir -p "${OUT}/logs/ros" "${OUT}/work"
OUT="$(realpath "${OUT}")"
CT_OUT="$(to_ct "${OUT}")" || { rm -rf "${OUT}"; die "--out ${OUT} is outside the container's /workspace (${WS_HOST})"; }
WORK="${OUT}/work"
CT_WORK="${CT_OUT}/work"

BAG_COPY=""
if CT_BAG="$(to_ct "${BAG}")"; then
    log "bag ${BAG} (in the container at ${CT_BAG}, no copy)"
else
    size_kb="$(du -sk "${BAG}" | cut -f1)"
    free_kb="$(df -Pk "${WORK}" | awk 'NR==2{print $4}')"
    (( free_kb > size_kb + 4 * 1024 * 1024 )) \
        || die "a copy of ${BAG} ($((size_kb / 1024)) MB) would leave less than 4 GB free under ${WORK} ($((free_kb / 1024)) MB free)"
    BAG_COPY="${WORK}/bag_copy/${BAG_NAME}"
    log "copying ${BAG} ($((size_kb / 1024)) MB) to ${BAG_COPY} (the container does not see /mnt/DataStore; $((free_kb / 1024 / 1024)) GB free)"
    mkdir -p "${BAG_COPY}"
    cp "${BAG}/metadata.yaml" "${MCAPS[@]}" "${BAG_COPY}/"
    CT_BAG="$(to_ct "${BAG_COPY}")"
fi

# ── environment of every process of the replay ──────────────────────────
SESSION_ENV="REPLAY_SESSION=${NAME} ROS_DOMAIN_ID=${DOMAIN} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS="
SESSION_ENV+=" FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/${PROFILE} FASTDDS_DEFAULT_PROFILES_FILE=/workspace/${PROFILE}"
SESSION_ENV+=" ROS_LOG_DIR=${CT_OUT}/logs/ros RCUTILS_COLORIZED_OUTPUT=0"
export DC_EXEC_ENV="${SESSION_ENV}"
# shellcheck disable=SC2016  # expanded in the container
ROS_PREFIX='source /opt/ros/${ROS_DISTRO}/setup.bash; source /workspace/install/setup.bash;'
in_ct() { dcomp exec -T ackermann_slam bash -c "${ROS_PREFIX} $1"; }

# The isolation must reach the processes: checked in the container before anything starts.
# shellcheck disable=SC2016  # expanded in the container
iso="$(in_ct 'echo "${ROS_DOMAIN_ID}|${ROS_AUTOMATIC_DISCOVERY_RANGE}|${ROS_STATIC_PEERS}|${REPLAY_SESSION}"' 2>/dev/null)" || true
[[ "${iso}" == "${DOMAIN}|LOCALHOST||${NAME}" ]] \
    || die "the container's processes would not be isolated (got '${iso}', want '${DOMAIN}|LOCALHOST||${NAME}')"

# ── what runs: the rover units' launch lines ────────────────────────────
# ExecStart of a unit file, after robot_bringup.launch.py, with the unit's Environment= defaults
# for its ${VARIABLES} and use_sim_time:=true. (/etc/default/rover-stack on the rover may set
# those variables otherwise; the laptop cannot know.)
unit_args() {
    local unit="${SCRIPT_DIR}/systemd/units/$1" line envs kv args
    [[ -f "${unit}" ]] || die "no unit file ${unit}"
    line="$(grep -m1 '^ExecStart=' "${unit}")"
    [[ "${line}" == *"robot_bringup robot_bringup.launch.py "* ]] || die "${unit}: ExecStart does not launch robot_bringup.launch.py"
    args="${line#*robot_bringup.launch.py }"
    envs="$(sed -n 's/^Environment=//p' "${unit}" | tr '\n' ' ')"
    for kv in ${envs}; do args="${args//\$\{${kv%%=*}\}/${kv#*=}}"; done
    # shellcheck disable=SC2016  # a literal ${
    [[ "${args}" != *'${'* ]] || die "${unit}: a variable without a default in ${args}"
    [[ " ${args} " == *" use_sim_time:=false "* ]] || die "${unit}: no use_sim_time:=false to replace"
    args="${args/use_sim_time:=false/use_sim_time:=true}"
    echo "${args}"
}
PERCEPTION_ARGS="$(unit_args rover-slam.service.in) scan_depth:=${SCAN_DEPTH}"
NAV2_ARGS="$(unit_args rover-nav2.service.in) scan_depth:=${SCAN_DEPTH}"

# Nav2's parameter file: the installed one, copied with the --param overrides of its sections.
# shellcheck disable=SC2016  # expanded in the container
NAV2_SRC_CT='$(ros2 pkg prefix ackermann_nav2_bringup)/share/ackermann_nav2_bringup/config/nav2_params.yaml'
[[ " ${NAV2_ARGS} " != *" nav2_params_file:="* ]] || die "rover-nav2.service.in sets nav2_params_file: the replay's copy would replace it"
PARAM_WORDS=""
(( ${#PARAMS[@]} == 0 )) || PARAM_WORDS="$(printf '%q ' "${PARAMS[@]}")"   # none: no '' argument
split_out="$(in_ct "python3 ${CT_SCRIPTS}/replay_rover_bag_helper.py nav2-params ${NAV2_SRC_CT} ${CT_WORK}/nav2_params.yaml ${PARAM_WORDS}" 2>&1)" \
    || die "could not write the copy of nav2_params.yaml: ${split_out:-}"
mapfile -t SPLIT <<< "${split_out}"
[[ -s "${WORK}/nav2_params.yaml" ]] || die "the copy of nav2_params.yaml is missing: ${SPLIT[*]}"
NODE_PARAMS_JSON="$(printf '%s\n' "${SPLIT[@]}" | sed -n 's/^OTHER //p' | python3 -c '
import json, sys
out = {}
for line in sys.stdin.read().split():
    node, _, rest = line.partition(":")
    name, _, value = rest.partition("=")
    try:
        v = json.loads(value)
    except ValueError:
        v = value
    out.setdefault(node, {})[name] = v
print(json.dumps(out))')"
OTHER_NODES="$(python3 -c 'import json,sys; print(" ".join(json.loads(sys.argv[1])))' "${NODE_PARAMS_JSON}")"

DROP='[]'
${SLAM} || DROP='["rtabmap", "rgbd_sync", "point_cloud_xyz", "obstacles_detection", "rtabmap_viz"]'
printf '{"drop_executables": %s, "node_params": %s}\n' "${DROP}" "${NODE_PARAMS_JSON}" > "${WORK}/perception.json"
printf '{"drop_executables": [], "node_params": %s}\n' "${NODE_PARAMS_JSON}" > "${WORK}/nav2.json"
PERCEPTION_ARGS+=" replay_config:=${CT_WORK}/perception.json"
if ${SLAM}; then
    # A new RTAB-Map database in the work directory (.rtabmap/rover.db is not touched).
    printf '%s\n' '/**:' '  ros__parameters:' "    database_path: \"${CT_WORK}/rtabmap.db\"" > "${WORK}/rtabmap_db.yaml"
    PERCEPTION_ARGS+=" extra_rtabmap_params_file:=${CT_WORK}/rtabmap_db.yaml"
fi
NAV2_ARGS+=" nav2_params_file:=${CT_WORK}/nav2_params.yaml replay_config:=${CT_WORK}/nav2.json"

RECORD_TOPICS=(/scan /scan_blind_zone_hold
    /local_costmap/costmap /local_costmap/costmap_updates /local_costmap/costmap_raw
    /local_costmap/costmap_raw_updates /local_costmap/published_footprint
    /collision_monitor_state /cmd_vel /tf /tf_static /clock)
${SLAM} && RECORD_TOPICS+=(/map /global_costmap/costmap /global_costmap/costmap_updates
    /global_costmap/costmap_raw /global_costmap/costmap_raw_updates /global_costmap/published_footprint)
PLAY_ARGS="--clock 100 --rate ${RATE} --disable-keyboard-controls --exclude-topics /cmd_vel"
${SLAM} && PLAY_ARGS+=" --remap /tf:=/replay/bag_tf"

{
    echo "replay of ${BAG} (${BAG_NAME}) started ${STAMP}, domain ${DOMAIN}, rate ${RATE}, slam ${SLAM}"
    echo "environment: ${SESSION_ENV}"
    echo "perception: ros2 launch ${CT_SCRIPTS}/replay_rover_chain.launch.py ${PERCEPTION_ARGS}"
    echo "  $(cat "${WORK}/perception.json")"
    echo "nav2: ros2 launch ${CT_SCRIPTS}/replay_rover_chain.launch.py ${NAV2_ARGS}"
    echo "  $(cat "${WORK}/nav2.json")"
    echo "nav2 parameter overrides: $(printf '%s\n' "${SPLIT[@]}" | sed -n 's/^NAV2 //p' | paste -sd' ' -)"
    echo "record: ${RECORD_TOPICS[*]}"
    echo "play: ${CT_BAG} ${PLAY_ARGS}"
} > "${OUT}/logs/stack.txt"
sed 's/^/  /' "${OUT}/logs/stack.txt"

# ── start ────────────────────────────────────────────────────────────────
new_window() {   # name, command in the container
    local win="$1" script="${WORK}/${1}.sh"
    {
        echo '#!/usr/bin/env bash'
        echo "cd $(printf '%q' "${PROJECT_DIR}")"
        echo "export DC_EXEC_ENV=$(printf '%q' "${SESSION_ENV}")"
        echo 'source scripts/lib/dc.sh'
        echo 'export ROS_DDS_MODE=local'
        echo "dcomp exec -T ackermann_slam bash -c $(printf '%q' "${ROS_PREFIX} $2")"
        echo "echo; echo '[${win} exited]'; sleep infinity"
    } > "${script}"
    chmod +x "${script}"
    if tmux has-session -t "${NAME}" 2>/dev/null; then
        tmux new-window -d -t "${NAME}:" -n "${win}" "${script}" 9>&-
    else
        tmux new-session -d -s "${NAME}" -n "${win}" "${script}" 9>&-
    fi
    tmux pipe-pane -t "${NAME}:${win}" -o "cat >> '${OUT}/logs/${win}.log'"
}
wait_steps() {   # timeout, steps...: session_wait.py in the container
    local timeout="$1"; shift
    in_ct "python3 -u ${CT_SCRIPTS}/lib/session_wait.py --timeout ${timeout} $(printf '%q ' "$@")" \
        2>&1 | tee -a "${OUT}/logs/waits.log" | sed 's/^/  /'
    return "${PIPESTATUS[0]}"
}

T_START=${SECONDS}
log "prime: /clock at the bag's start, its first transforms and odometry"
new_window prime "python3 -u ${CT_SCRIPTS}/replay_rover_bag_helper.py prime ${CT_BAG}"
wait_steps 60 'topic:^/clock$' 'tf:odom>ackermann/base_link' || die "the prime did not come up (${OUT}/logs/prime.log)"
if ${SLAM}; then
    new_window relay "python3 -u ${CT_SCRIPTS}/replay_rover_bag_helper.py tf-relay /replay/bag_tf"
fi
# The recorder before the stack: it subscribes to each topic when its publisher appears, so it
# has the costmaps' first full grids (published once at activation, then updates only while the
# grid does not move).
log "recorder"
new_window record "ros2 bag record -s mcap --use-sim-time -o ${CT_OUT}/bag --topics ${RECORD_TOPICS[*]}"
log "perception and Nav2 (the rover units' launch lines, use_sim_time:=true)"
new_window perception "ros2 launch ${CT_SCRIPTS}/replay_rover_chain.launch.py ${PERCEPTION_ARGS}"
new_window nav2 "ros2 launch ${CT_SCRIPTS}/replay_rover_chain.launch.py ${NAV2_ARGS}"
STEPS=('nodes:rgbd_to_scan,blind_zone_hold')
${SLAM} && STEPS+=('nodes:rtabmap')
STEPS+=('lifecycle:/controller_server=active' 'lifecycle:/planner_server=active'
        'lifecycle:/collision_monitor=active' 'lifecycle:/bt_navigator=active')
wait_steps "${TIMEOUT}" "${STEPS[@]}" || die "the stack did not come up within ${TIMEOUT} s (${OUT}/logs/perception.log, nav2.log)"
for node in ${OTHER_NODES}; do
    grep -q "replay: parameters for ${node}:" "${OUT}/logs/perception.log" "${OUT}/logs/nav2.log" 2>/dev/null \
        || die "--param ${node}:...: no node ${node} in the replay and no section ${node} in nav2_params.yaml"
done
log "stack up after $((SECONDS - T_START)) s"

deadline=$((SECONDS + 60))
for t in /scan /scan_blind_zone_hold /local_costmap/costmap /local_costmap/costmap_updates; do
    until grep -q "Subscribed to topic '${t}'" "${OUT}/logs/record.log" 2>/dev/null; do
        (( SECONDS < deadline )) || die "the recorder did not subscribe to ${t} (${OUT}/logs/record.log)"
        sleep 1
    done
done
sleep 2

stop_part "prime" 'replay_rover_bag_helper\.py prime' 10
[[ -z "$(pids_matching 'replay_rover_bag_helper\.py prime')" ]] || die "the prime did not stop: two /clock sources"
log "playing ${BAG_NAME} ($(awk -v n="${BAG_NS}" 'BEGIN{printf "%.1f", n/1e9}') s) at rate ${RATE}"
T_PLAY=$(date +%s.%N)
in_ct "ros2 bag play ${CT_BAG} ${PLAY_ARGS}" > "${OUT}/logs/play.log" 2>&1 \
    || die "ros2 bag play failed (${OUT}/logs/play.log)"
T_PLAYED=$(date +%s.%N)
sleep 3   # the last costmap update and publish of the chain
stop_part "recorder" '^[^ ]*python3 [^ ]*/ros2 bag record ' 30
stop_all || true

# ── summary ──────────────────────────────────────────────────────────────
[[ -f "${OUT}/bag/metadata.yaml" ]] || die "the output bag has no metadata.yaml (${OUT}/logs/record.log)"
SUMMARY="${OUT}/summary.txt"
{
    echo "replay of ${BAG} at rate ${RATE}, hold ${HOLD:-as in nav2_params.yaml}, slam ${SLAM}, params: ${PARAMS[*]:-none}"
    awk -v n="${BAG_NS}" -v a="${T_PLAY}" -v b="${T_PLAYED}" 'BEGIN{
        printf "playback: %.1f s of bag in %.1f s of wall time, real-time ratio %.2f (asked %s)\n", n/1e9, b-a, (n/1e9)/(b-a), "'"${RATE}"'"}'
    echo "output bag ${OUT}/bag, messages per topic (count, span in bag time s, rate Hz):"
    sum_out="$(in_ct "python3 ${CT_SCRIPTS}/replay_rover_bag_helper.py summary ${CT_OUT}/bag ${CT_WORK}/nav2_params.yaml" 2>/dev/null)" || true
    printf '%s\n' "${sum_out}" | sed -n 's/^TOPIC /  /p'
    echo "costmap update loop during the playback (published_footprint, one per pass): passes, span s, per bag second, median interval s, update_frequency:"
    printf '%s\n' "${sum_out}" | sed -n 's/^LOOP /  /p'
    nav="${OUT}/logs/nav2.log"
    echo "blind-zone hold: $(grep -c 'holding .* rays at' "${nav}" || true) holds started, $(grep -c 'hold_timeout_s; what may still be there' "${nav}" || true) released by the 30 s timeout, $(grep -c 'hold over: the camera sees' "${nav}" || true) ended by the camera"
    echo "ERROR lines: $(cat "${OUT}"/logs/*.log | grep -c '\[ERROR\]' || true); distinct (up to 5):"
    cat "${OUT}"/logs/*.log | grep '\[ERROR\]' | sed -E 's/\x1b\[[0-9;]*m//g; s/^.*\[ERROR\] \[[0-9.]+\] //' | sort | uniq -c | sort -rn | head -5 | sed 's/^/  /'
} > "${SUMMARY}"
cat "${SUMMARY}"
n_scan="$(awk '$1 == "/scan" {print $2}' "${SUMMARY}")"
n_cm="$(awk '$1 == "/local_costmap/costmap" || $1 == "/local_costmap/costmap_updates" {s += $2} END {print s + 0}' "${SUMMARY}")"
if (( ${n_scan:-0} == 0 || n_cm == 0 )); then
    log "FAILED: /scan ${n_scan:-0} messages, local costmap ${n_cm} messages (both must be > 0)"
    exit 1
fi
log "done: ${OUT} (bag/, logs/, summary.txt)"
