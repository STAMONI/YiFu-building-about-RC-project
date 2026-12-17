#!/bin/bash
set -euo pipefail
cd /home/nvidia/VoxGuard/web_console

check_ports() {
    if [[ -n "$(ss -H -ltn '( sport = :8080 or sport = :8081 )')" ]]; then
        echo 'Expo port 8080 or 8081 already occupied' >&2
        exit 1
    fi
}

check_ports
if [[ ! -r .expo-data/operator-token || ! -s .expo-data/operator-token ]]; then
    echo 'Existing operator token file unavailable' >&2
    exit 1
fi
if ! timeout 20s bash -c '
    until curl --noproxy "*" --fail --silent --connect-timeout 1 --max-time 1 \
        --output /dev/null http://127.0.0.1:18080/api/maps; do
        sleep 0.4
    done
'; then
    echo 'Legacy map API was not ready within 20s' >&2
    exit 1
fi
check_ports

set +u
source /opt/ros/humble/setup.bash
set -u
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 PYTHONUNBUFFERED=1
exec /usr/bin/python3 /home/nvidia/VoxGuard/web_console/expo_server.py \
    --host 0.0.0.0 --exhibition-port 8080 --teaching-port 8081 \
    --legacy-url http://127.0.0.1:18080 \
    --operator-token-file /home/nvidia/VoxGuard/web_console/.expo-data/operator-token
