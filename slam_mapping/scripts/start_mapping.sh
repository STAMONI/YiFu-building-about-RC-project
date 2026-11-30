#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/env.sh"
mode="${1:-mapping}"
case "$mode" in
  mapping|toolbox-localization|localization|odom|scan|camera|rgbd) ;;
  *) echo "Usage: $0 {mapping|toolbox-localization|localization|odom|scan|camera|rgbd} [launch arguments]" >&2; exit 2 ;;
esac
if (( $# )); then shift; fi
lock=launch
[[ "$mode" != camera ]] || lock=camera
exec 9>"$ROOT/.$lock.lock"
flock -n 9 || { echo 'An indoor_slam session is already active' >&2; exit 1; }
export PYTHONDONTWRITEBYTECODE=1
export ROS_LOG_DIR="${ROS_LOG_DIR:-$ROOT/logs}"
declare -a children=()
cleanup() {
  trap - EXIT INT TERM
  if [[ -n "${metadata_pid:-}" ]]; then
    kill -INT "$metadata_pid" 2>/dev/null || true
    wait "$metadata_pid" 2>/dev/null || true
  fi
  for pid in "${children[@]}"; do kill -INT "$pid" 2>/dev/null || true; done
  for pid in "${children[@]}"; do wait "$pid" 2>/dev/null || true; done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
start() { env --default-signal=INT "$@" 9>&- & children+=("$!"); }

source_scan="${SCAN_SOURCE:-driver}"
odom="${ODOMETRY:-rf2o}"
mount="${MOUNT:-handheld}"
for arg in "$@"; do
  case "$arg" in
    mode:=*|mount:=*|odometry:=*)
      echo 'Select mode as the first argument, and use MOUNT or ODOMETRY for overrides.' >&2
      exit 2 ;;
  esac
done

if [[ "$mode" == camera || "$mode" == rgbd ]]; then
  /usr/bin/python3 "$ROOT/scripts/observe.py" guard --seconds 3 --base external --laser "$mode"
  if [[ "$mode" == camera ]]; then
    for pid in 0403 0501; do
      usb="$(lsusb -d "2bc5:$pid" | awk 'NR==1 {sub(/:$/,"",$4); print "/dev/bus/usb/"$2"/"$4}' || true)"
      [[ -n "$usb" ]] || { echo "Astra USB 2bc5:$pid is missing" >&2; exit 1; }
      if [[ "$pid" == 0403 && ! -w "$usb" ]]; then
        echo "Astra depth USB requires permission for $usb" >&2; exit 1
      fi
    done
    fuser -s /dev/video* 2>/dev/null && { echo 'Video device in use' >&2; exit 1; }
    ros2 pkg prefix astra_camera >/dev/null
    start ros2 launch "$ROOT/launch/camera.launch.py" "$@"
  else
    rgb=/camera/color/image_raw
    info=/camera/color/camera_info
    depth=
    for arg in "$@"; do
      case "$arg" in
        rgb:=*) rgb="${arg#*:=}" ;;
        rgb_info:=*) info="${arg#*:=}" ;;
        registered_depth:=*) depth="${arg#*:=}" ;;
      esac
    done
    [[ -n "$depth" ]] || { echo 'Supply registered_depth:=/verified/topic' >&2; exit 2; }
    ros2 pkg prefix rtabmap_odom >/dev/null
    ros2 pkg prefix rtabmap_slam >/dev/null
    /usr/bin/python3 "$ROOT/scripts/check_camera.py" --registered --rgb "$rgb" --rgb-info "$info" --depth "$depth"
    start ros2 launch "$ROOT/launch/rgbd_mapping.launch.py" "$@"
  fi
else
  /usr/bin/python3 "$ROOT/scripts/observe.py" guard --seconds 3 --base "$odom" --laser "$source_scan"
  if [[ "$mode" != scan ]]; then
    case "$mount" in
      handheld) /usr/bin/python3 "$ROOT/scripts/observe.py" mount-free --seconds 3 ;;
      external) /usr/bin/python3 "$ROOT/scripts/observe.py" mount --seconds 3 || {
        echo 'Publish the measured base_link -> base_laser static TF first.' >&2; exit 1;
      } ;;
      *) echo 'MOUNT must be handheld or external' >&2; exit 2 ;;
    esac
    if [[ "$odom" == rf2o ]]; then ros2 pkg prefix rf2o_laser_odometry >/dev/null; fi
    if [[ "$mode" == mapping || "$mode" == toolbox-localization ]]; then ros2 pkg prefix slam_toolbox >/dev/null; fi
    if [[ "$mode" == localization ]]; then
      for package in nav2_map_server nav2_amcl nav2_lifecycle_manager; do ros2 pkg prefix "$package" >/dev/null; done
    fi
  fi
  if [[ "$source_scan" == driver ]]; then
    port="${LD06_PORT:-/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0}"
    [[ -r "$port" ]] || { echo "LD06 serial is absent or unreadable: $port" >&2; exit 1; }
    fuser -s "$port" && { echo "LD06 serial already in use: $port" >&2; exit 1; }
    start "$(dirname "$ROOT")/sensors/ld06/start_ros.sh" --port "$port"
  elif [[ "$source_scan" != existing ]]; then
    echo 'SCAN_SOURCE must be driver or existing' >&2; exit 2
  fi
  if [[ "$mode" != scan ]]; then
    start ros2 launch "$ROOT/launch/ld06_slam.launch.py" "mode:=$mode" "odometry:=$odom" "mount:=$mount" "$@"
    if [[ "$mode" == localization ]]; then
      /usr/bin/python3 "$ROOT/scripts/map_metadata.py" 9>&- & metadata_pid=$!
    fi
  fi
fi
wait -n "${children[@]}"
