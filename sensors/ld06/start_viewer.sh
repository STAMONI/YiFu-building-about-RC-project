#!/usr/bin/env bash
set -eo pipefail
work="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
export ROS_LOG_DIR="${ROS_LOG_DIR:-$work/logs}"

# Both processes inherit the same ROS environment and run for this session.
driver_pid=
viewer_pid=
cleanup() {
    for pid in "$viewer_pid" "$driver_pid"; do
        if [ -n "$pid" ]; then
            kill -TERM "$pid" 2>/dev/null || true
        fi
    done
    wait 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

"$work/start_ros.sh" "$@" &
driver_pid=$!
# A short head start lets serial permission and contention errors surface.
sleep 0.8
if ! kill -0 "$driver_pid" 2>/dev/null; then
    wait "$driver_pid"
    exit 1
fi
rviz2 -d "$work/ld06.rviz" &
viewer_pid=$!

set +e
wait -n "$driver_pid" "$viewer_pid"
status=$?
exit "$status"
