#!/usr/bin/env bash
set -euo pipefail

VOX_ROOT="/home/nvidia/VoxGuard"
WS_ROOT="/home/nvidia/jetson_robot_ws"
LD06_PORT="${LD06_PORT:-/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0}"
LOG_DIR="$VOX_ROOT/logs"
mkdir -p "$LOG_DIR"

echo "[stable_mapping] Step 1: Precisely cleaning old SLAM/localization processes (preserving server.py, expo_server.py, scan_bracket_filter_node.py, self)..."
python3 - "$$" << "PYEOF"
import os, signal, sys, time

self_pid = int(sys.argv[1])
my_pid = os.getpid()

# Collect ancestor PIDs so we never kill our own shell chain
ancestors = {self_pid, my_pid}
cur = my_pid
for _ in range(16):
    try:
        with open(f"/proc/{cur}/stat", "r", encoding="utf-8", errors="ignore") as f:
            parts = f.read().split()
            ppid = int(parts[3])
        if ppid <= 1 or ppid in ancestors:
            break
        ancestors.add(ppid)
        cur = ppid
    except Exception:
        break

PROTECT_SUBSTRS = (
    "web_console/server.py",
    "web_console/expo_server.py",
    "scan_bracket_filter_node.py",
    "start_stable_mapping.sh",
)

KILL_SUBSTRS = (
    "stable_mapping.launch.py",
    "fusion_slam.launch.py",
    "sensors_and_tf.launch.py",
    "ld06_slam.launch.py",
    "fusion_rtabmap.launch.py",
    "slam_mapping/scripts/start_mapping.sh",
    "slam_mapping/scripts/start_fusion_mapping.sh",
    "scripts/start_fusion_slam.sh",
    "sensors/ld06/scripts/ros_scan_node.py",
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
    "static_tf_laser",
    "static_tf_imu",
    "static_tf_camera",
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
            hits.append((pid, cmd[:100]))
    return hits

targets = find_targets()
if targets:
    print(f"[stable_mapping] Stopping {len(targets)} stale SLAM/localization processes...")
    for pid, _ in targets:
        try:
            os.kill(pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
    deadline = time.monotonic() + 2.5
    while time.monotonic() < deadline:
        rem = find_targets()
        if not rem:
            break
        time.sleep(0.15)
    rem = find_targets()
    if rem:
        print(f"[stable_mapping] Force-stopping {len(rem)} lingering processes...")
        for pid, _ in rem:
            try:
                os.kill(pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        time.sleep(0.3)
PYEOF

echo "[stable_mapping] Step 2: Verifying LD06 serial port availability..."
if [[ ! -r "$LD06_PORT" ]]; then
  echo "[stable_mapping] ERROR: LD06 serial missing or unreadable: $LD06_PORT" >&2
  exit 1
fi
REAL_DEV="$(readlink -f "$LD06_PORT" || echo "$LD06_PORT")"
for i in $(seq 1 20); do
  if ! fuser -s "$REAL_DEV" 2>/dev/null; then
    break
  fi
  if [[ "$i" -eq 20 ]]; then
    echo "[stable_mapping] ERROR: LD06 serial device still busy: $REAL_DEV" >&2
    fuser -v "$REAL_DEV" 2>&1 || true
    exit 1
  fi
  sleep 0.2
done

echo "[stable_mapping] Step 3: Checking :18080 C63A IMU feed (no /dev/ttyACM0 takeover)..."
python3 - << "PYEOF" || true
import json, urllib.request
try:
    with urllib.request.urlopen("http://127.0.0.1:18080/api/status", timeout=2.0) as resp:
        d = json.loads(resp.read().decode("utf-8"))
    c6 = (d.get("uart_mon") or {}).get("c63a") or {}
    print("[stable_mapping] :18080 C63A voltage=%sV imu_valid=%s acc=%s" % (c6.get("voltage_v"), c6.get("imu_valid"), c6.get("acc")))
except Exception as e:
    print(f"[stable_mapping] WARN: could not query :18080 status ({e})")
PYEOF

LAUNCH_BRACKET="true"
if pgrep -f "scan_bracket_filter_node.py" >/dev/null 2>&1; then
  echo "[stable_mapping] Existing scan_bracket_filter_node.py detected; reusing it."
  LAUNCH_BRACKET="false"
fi

set +u
source /opt/ros/humble/setup.bash
source "$WS_ROOT/slam_mapping/ws/install/setup.bash"
source "$WS_ROOT/install/setup.bash"
set -u

echo "[stable_mapping] Step 4: Launching stable_mapping.launch.py (launch_bracket_filter=$LAUNCH_BRACKET, ld06_port=$LD06_PORT)..."
if [[ "${1:-}" == "--fg" ]]; then
  exec ros2 launch "$VOX_ROOT/scripts/stable_mapping.launch.py" \
    "ld06_port:=$LD06_PORT" \
    "launch_bracket_filter:=$LAUNCH_BRACKET"
else
  nohup ros2 launch "$VOX_ROOT/scripts/stable_mapping.launch.py" \
    "ld06_port:=$LD06_PORT" \
    "launch_bracket_filter:=$LAUNCH_BRACKET" \
    </dev/null >"$LOG_DIR/stable_mapping.log" 2>&1 &
  echo "[stable_mapping] Started in background (PID $!). Log: $LOG_DIR/stable_mapping.log"
fi
