#!/usr/bin/env bash
# Mapping on the rover needs an odometry source (sourced by start_ros2_nodes.sh
# and start_jetson_session.sh).
#
# require_odom_source VALUE...: 0 when one of the values (the script's
# *_ODOM variables) is "true"; otherwise one error and 1. RTAB-Map starts no
# odometry of its own, so without a source it would wait for ever.
require_odom_source() {
    local value
    for value in "$@"; do
        [[ "${value}" != "true" ]] || return 0
    done
    echo "ERROR: mapping on the rover needs an odometry source and none is chosen: add one of --t265-odom, --vins-odom, --cuvslam-odom, --rgbd-odom." >&2
    return 1
}
