#!/usr/bin/env bash
set -euo pipefail

MAP_YAML="${1:-}"
if [[ -z "$MAP_YAML" || ! -f "$MAP_YAML" ]]; then
  echo "[stable_loc] ERROR: Valid map .yaml path required as arg 1 (got: '$MAP_YAML')" >&2
  exit 1
fi

VOX_ROOT="/home/nvidia/VoxGuard"
WS_ROOT="/home/nvidia/jetson_robot_ws"
LD06_PORT="${LD06_PORT:-/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0}"
LOG_DIR="$VOX_ROOT/logs"
mkdir -p "$LOG_DIR"

export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=1
export MKL_NUM_THREADS=1
export NUMEXPR_NUM_THREADS=1

echo "[stable_loc] Step 1: Cleaning stale localization/mapping/scan processes (preserving server.py, expo_server.py, self)..."
python3 - "$$" << 'PYEOF'
import os, signal, sys, time

self_pid = int(sys.argv[1])
my_pid = os.getpid()
ancestors = {self_pid, my_pid}
cur = my_pid
for _ in range(16):
    try:
        with open(f"/proc/{cur}/stat", "r", encoding="utf-8", errors="ignore") as f:
            ppid = int(f.read().split()[3])
        if ppid <= 1 or ppid in ancestors:
            break
        ancestors.add(ppid)
        cur = ppid
    except Exception:
        break

PROTECT_SUBSTRS = (
    "web_console/server.py",
    "web_console/expo_server.py",
    "start_stable_localization.sh",
    "keepout_mask_server",
    "lane_markings_vis_server",
    "costmap_filter_info_server",
    "keepout_lifecycle_manager",
    "keepout_mask.launch.py",
)

KILL_SUBSTRS = (
    "stable_mapping.launch.py",
    "start_stable_mapping.sh",
    "fusion_slam.launch.py",
    "sensors_and_tf.launch.py",
    "ld06_slam.launch.py",
    "fusion_rtabmap.launch.py",
    "slam_mapping/scripts/start_mapping.sh",
    "slam_mapping/scripts/start_fusion_mapping.sh",
    "scripts/start_fusion_slam.sh",
    "sensors/ld06/scripts/ros_scan_node.py",
    "scan_bracket_filter_node.py",
    "slam_mapping/scripts/scan_adapter.py",
    "rf2o_laser_odometry_node",
    "ekf_node",
    "async_slam_toolbox_node",
    "rtabmap_slam",
    "rgbd_odometry",
    "c63a_imu_node.py",
    "imu_scan_localizer.py",
    "scan_to_map_snap.py",
    "global_scan_match_init.py",
    "__node:=map_server",
    "__node:=amcl",
    "lifecycle_manager_localization",
    "static_transform_publisher",
    "foxglove_bridge",
)

def find_targets():
    hits = []
    for ent in os.scandir("/proc"):
        if not ent.name.isdigit():
            continue
        pid = int(ent.name)
        if pid in ancestors:
            continue
        try:
            cmd = open(f"/proc/{pid}/cmdline", "rb").read().replace(b"\x00", b" ").decode("utf-8", errors="ignore")
        except Exception:
            continue
        if not cmd.strip():
            continue
        if any(p in cmd for p in PROTECT_SUBSTRS):
            continue
        if any(k in cmd for k in KILL_SUBSTRS):
            hits.append(pid)
    return hits

targets = find_targets()
if targets:
    print(f"[stable_loc] Stopping {len(targets)} stale processes...")
    for pid in targets:
        try:
            os.kill(pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
    deadline = time.monotonic() + 2.5
    while time.monotonic() < deadline:
        if not find_targets():
            break
        time.sleep(0.15)
    rem = find_targets()
    for pid in rem:
        try:
            os.kill(pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
    if rem:
        time.sleep(0.3)
PYEOF

echo "[stable_loc] Step 2: Waiting for LD06 serial port to be free..."
if [[ ! -r "$LD06_PORT" ]]; then
  echo "[stable_loc] ERROR: LD06 serial missing or unreadable: $LD06_PORT" >&2
  exit 1
fi
REAL_DEV="$(readlink -f "$LD06_PORT" || echo "$LD06_PORT")"
for i in $(seq 1 20); do
  if ! fuser -s "$REAL_DEV" 2>/dev/null; then
    break
  fi
  if [[ "$i" -eq 20 ]]; then
    echo "[stable_loc] ERROR: LD06 serial still busy: $REAL_DEV" >&2
    exit 1
  fi
  sleep 0.2
done

set +u
source /opt/ros/humble/setup.bash
set -u

echo "[stable_loc] Step 3: Launching static TFs (base_link->laser_frame x=-0.10), LD06, bracket filter, map_server ($MAP_YAML), and imu_scan_localizer v5..."
nohup ros2 run tf2_ros static_transform_publisher \
  --x -0.10 --y 0.0 --z 0.14 --roll 0.0 --pitch 0.0 --yaw 0.0 \
  --frame-id base_link --child-frame-id laser_frame \
  --ros-args -r __node:=static_tf_laser \
  </dev/null >"$LOG_DIR/loc_static_tf.log" 2>&1 &

nohup ros2 run tf2_ros static_transform_publisher \
  --x 0.0 --y 0.0 --z 0.05 --roll 0.0 --pitch 0.0 --yaw 0.0 \
  --frame-id base_link --child-frame-id imu_link \
  --ros-args -r __node:=static_tf_imu \
  </dev/null >>"$LOG_DIR/loc_static_tf.log" 2>&1 &

nohup python3 "$VOX_ROOT/perception/lidar_filter/nodes/scan_bracket_filter_node.py" \
  </dev/null >"$LOG_DIR/loc_bracket_filter.log" 2>&1 &

nohup python3 "$WS_ROOT/sensors/ld06/scripts/ros_scan_node.py" \
  --port "$LD06_PORT" \
  --ros-args -r scan:=/scan_raw -p frame_id:=laser_frame -p min_range:=0.26 -p max_range:=3.8 \
  </dev/null >"$LOG_DIR/loc_ld06.log" 2>&1 &

nohup /opt/ros/humble/lib/nav2_map_server/map_server \
  --ros-args -r __node:=map_server -p yaml_filename:="$MAP_YAML" \
  </dev/null >"$LOG_DIR/loc_map_server.log" 2>&1 &

sleep 1.2
timeout 6s ros2 lifecycle set /map_server configure >/dev/null 2>&1 || true
sleep 0.4
timeout 6s ros2 lifecycle set /map_server activate >/dev/null 2>&1 || true

nohup python3 "$VOX_ROOT/scripts/imu_scan_localizer.py" \
  --config "$VOX_ROOT/config/localizer_v5.yaml" \
  --map-yaml "$MAP_YAML" \
  --scan-topic /scan \
  --imu-topic /imu/data \
  --laser-offset-x -0.10 \
  --tf-mode internal_odom_plus_map \
  </dev/null >"$LOG_DIR/loc_v5.log" 2>&1 &

echo "[stable_loc] Started v5 localization cleanly for map: $MAP_YAML"
