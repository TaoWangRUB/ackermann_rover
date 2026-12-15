#!/usr/bin/env bash
# Publish static transforms to satisfy the px4_vision_odom bridge:
#   odom -> ackermann/base_link           (identity)
#   ackermann/base_link -> cubepilot_link (URDF offset: x=0.015 y=0 z=0.055)
set -euo pipefail

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
    sed -n '2,/^set /{ /^#/s/^# \?//p }' "$0"
    exit 0
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "${SCRIPT_DIR}/lib/dc.sh"

echo "Publishing static TFs inside Docker container..."
echo "  odom -> ackermann/base_link (identity)"
echo "  ackermann/base_link -> cubepilot_link (x=0.015 z=0.055)"

xdcomp exec ackermann_slam bash -c "
  source /opt/ros/jazzy/setup.bash
  source /workspace/install/setup.bash
  # Args: x y z yaw pitch roll frame_id child_frame_id
  ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 odom ackermann/base_link &
  ros2 run tf2_ros static_transform_publisher 0.015 0 0.055 0 0 0 ackermann/base_link cubepilot_link &
  wait
"
