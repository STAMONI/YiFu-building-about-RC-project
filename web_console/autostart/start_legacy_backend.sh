#!/bin/bash
set -euo pipefail
cd /home/nvidia/VoxGuard/web_console

check_free() {
    if [[ -n "$(ss -H -ltn 'sport = :18080')" ]]; then
        echo 'Legacy backend port 18080 already occupied' >&2
        exit 1
    fi
    if pgrep -f '(^|[ /])python3([[:space:]]|$).*(^|[ /])web_console/server\.py([[:space:]]|$)' >/dev/null; then
        echo 'Another VoxGuard legacy backend is already running' >&2
        exit 1
    fi
    if [[ -c /dev/ttyACM0 ]] && fuser -s /dev/ttyACM0; then
        echo 'ACM0 is already owned by another process' >&2
        exit 1
    fi
}

check_free
for ((i = 0; i < 10; i++)); do
    [[ -c /dev/ttyACM0 ]] && break
    sleep 1
done
if [[ ! -c /dev/ttyACM0 || ! -r /dev/ttyACM0 || ! -w /dev/ttyACM0 ]]; then
    echo 'ACM0 not ready after 10s; systemd will retry before UART auto selection' >&2
    exit 1
fi
check_free

set +u
source /opt/ros/humble/setup.bash
set -u
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 PYTHONUNBUFFERED=1 VOXGUARD_EXPO_BACKEND=1
exec /usr/bin/python3 /home/nvidia/VoxGuard/web_console/server.py --host 127.0.0.1 --port 18080
