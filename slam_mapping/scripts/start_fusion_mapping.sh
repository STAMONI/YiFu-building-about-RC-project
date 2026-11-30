#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$ROOT/scripts/env.sh"

port="${LD06_PORT:-/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0}"
[[ -r "$port" ]] || { echo "LD06 serial is absent or unreadable: $port" >&2; exit 1; }
for pid in 0403 0501; do
  usb="$(lsusb -d "2bc5:$pid" | awk 'NR==1 {sub(/:$/,"",$4); print "/dev/bus/usb/"$2"/"$4}' || true)"
  [[ -n "$usb" ]] || { echo "Astra Pro USB 2bc5:$pid is missing" >&2; exit 1; }
done

mkdir -p "$ROOT/maps" "$ROOT/logs"
export ROS_LOG_DIR="${ROS_LOG_DIR:-$ROOT/logs}"

children=()
cleanup() {
  trap - EXIT INT TERM
  for p in "${children[@]}"; do kill -INT "$p" 2>/dev/null || true; done
  for p in "${children[@]}"; do wait "$p" 2>/dev/null || true; done
}
trap cleanup EXIT INT TERM

"$(dirname "$ROOT")/sensors/ld06/start_ros.sh" --port "$port" & children+=("$!")
sleep 1
ros2 launch "$ROOT/launch/fusion_rtabmap.launch.py" "$@" & children+=("$!")
wait -n "${children[@]}"
