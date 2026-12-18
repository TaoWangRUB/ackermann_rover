#!/usr/bin/env bash
# Run one rover component inside the dev container (called by unit_exec.sh).
#
#   in_container.sh <name> <command> [args...]
#
# Every component gets the same environment: the Fast DDS profile hook the
# entrypoint writes (normally only sourced by login shells, so `bash -c`
# launches used to run with Fast DDS defaults while `bash -lc` ones used the
# profile), ROS 2 and the workspace overlay. The PID goes to /dev/shm (the
# container shares the host's IPC and PID namespaces), where unit_stop.sh on the
# host reads it.
set -eo pipefail

name="${1:?usage: in_container.sh <name> <command> [args...]}"
shift
[[ $# -gt 0 ]] || { echo "in_container.sh: no command for '${name}'" >&2; exit 2; }

run_dir="${ROVER_UNITS_RUN_DIR:-/dev/shm/rover_units}"   # override for tests only
mkdir -p "${run_dir}"

if [[ -f "${HOME}/.fastdds_eth_env.sh" ]]; then
    # shellcheck source=/dev/null
    source "${HOME}/.fastdds_eth_env.sh"
fi
# The depth camera's driver sends 0.6-0.9 MB images 30 times a second: in Fast DDS's default
# 512 KiB shared-memory segment they get lost on the way to best-effort subscribers. It alone
# gets a 16 MiB segment (config/fastdds_eth_shm_images.xml says why and what it costs): with
# the Ethernet + shared-memory profile, or without any profile (Fast DDS defaults, as on a rover
# computer with no 10.42.x.x address). The Ethernet-only profile has no shared memory to resize.
images_profile=
if [[ "${name}" == d435i ]]; then
    if [[ "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" == */fastdds_eth_shm.xml ]]; then
        images_profile="${FASTRTPS_DEFAULT_PROFILES_FILE%.xml}_images.xml"
    elif [[ -z "${FASTRTPS_DEFAULT_PROFILES_FILE:-}${FASTDDS_DEFAULT_PROFILES_FILE:-}" ]]; then
        images_profile="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../config" 2>/dev/null && pwd)/fastdds_local_images.xml" \
            || images_profile=   # no config/ beside this script: the driver keeps the defaults
    fi
fi
if [[ -n "${images_profile}" && -f "${images_profile}" ]]; then
    # Both names, as the hook sets them: Fast DDS 2.x reads the first, 3.x the second.
    export FASTRTPS_DEFAULT_PROFILES_FILE="${images_profile}"
    export FASTDDS_DEFAULT_PROFILES_FILE="${images_profile}"
fi
# shellcheck source=/dev/null
source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
if [[ -f /workspace/install/setup.bash ]]; then
    # shellcheck source=/dev/null
    source /workspace/install/setup.bash
fi

# The depth camera's unit runs at nice -10: the whole `ros2 launch` tree, launcher and driver. The
# driver's frame thread publishes every image itself; when the board's CPU saturates for a moment
# (another ROS node joining, the stack starting) that thread stays runnable but gets a third of its
# CPU, librealsense runs out of its frame buffers and resets the USB endpoint after 333 ms: seconds
# without images. Measured on the Jetson Nano 2026-12-18, 5 node joins each: at nice 0 all 5
# stalled (longest gap of colour or depth 3-5 s, at least one reset each; log/d435i_stall/nano_prio),
# with every driver thread at -10 none did (gaps up to 0.27 s); as shipped, with the driver's depth
# alignment worker back at nice 0, none did either (gaps up to 0.23 s, no reset; nano_fix). Without
# the container's nice limit (docker-compose.yml ulimits) the driver runs at normal priority, and
# this says so.
prio=()
if [[ "${name}" == d435i ]]; then
    lim=$(ulimit -e)
    if [[ "${lim}" == unlimited || ( "${lim}" =~ ^[0-9]+$ && "${lim}" -ge 30 ) ]]; then
        prio=(nice -n -10)
    else
        echo "[${name}] the container allows no nice below $((20 - ${lim:-0})) (ulimit -e ${lim}): the driver runs at normal priority" >&2
    fi
fi

echo "$$" > "${run_dir}/${name}.pid"
cmd="$*"
cmd="${cmd%%$'\n'*}"   # first line only: the recorder's command is a whole script
echo "[${name}] starting (pid $$, DDS profile ${FASTRTPS_DEFAULT_PROFILES_FILE:-none}${prio:+, nice -10}): ${cmd:0:160}"
exec "${prio[@]}" "$@"
