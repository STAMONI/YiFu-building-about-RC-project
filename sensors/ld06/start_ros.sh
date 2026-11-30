#!/usr/bin/env bash
set -eo pipefail
work="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
export ROS_LOG_DIR="${ROS_LOG_DIR:-$work/logs}"
exec /usr/bin/python3 -B "$work/scripts/ros_scan_node.py" "$@"
