#!/usr/bin/env bash
# VoxGuard One-Click Clean Stop Script
# Usage: stop_voxguard.sh [--keep-web]

set -u

KEEP_WEB=0
for arg in "$@"; do
  [[ "${arg}" == "--keep-web" ]] && KEEP_WEB=1
done

LOG_DIR="${HOME}/VoxGuard/logs"
mkdir -p "${LOG_DIR}"

echo "[stop_voxguard] Stopping VoxGuard processes (keep_web=${KEEP_WEB})..."

# 1) Graceful stop via PID files (SIGTERM -> wait 2s -> SIGKILL)
shopt -s nullglob
for pid_file in "${LOG_DIR}"/*.pid; do
  name="$(basename "${pid_file}" .pid)"
  if [[ "${KEEP_WEB}" -eq 1 && "${name}" == "web_console" ]]; then
    echo "  - Preserving web_console (--keep-web)"
    continue
  fi
  pid="$(cat "${pid_file}" 2>/dev/null || true)"
  if [[ -n "${pid}" ]] && kill -0 "${pid}" 2>/dev/null; then
    echo "  - Sending SIGTERM to ${name} (PID ${pid})"
    kill -TERM "${pid}" 2>/dev/null || true
    for _ in 1 2 3 4; do
      kill -0 "${pid}" 2>/dev/null || break
      sleep 0.5
    done
    if kill -0 "${pid}" 2>/dev/null; then
      echo "  - Force SIGKILL ${name} (PID ${pid})"
      kill -KILL "${pid}" 2>/dev/null || true
    fi
  fi
  rm -f "${pid_file}"
done
shopt -u nullglob

# 2) Fallback pkill sweep
PATTERNS=(
  "llama-server"
  "scripts/csi_camera_node.py"
  "perception/lidar_filter/nodes/scan_bracket_filter_node.py"
  "perception/lane_vision/nodes/csi_lane_node.py"
  "brains/slow_brain/nodes/semantic_grounding_node.py"
  "brains/fast_brain/nodes/dynamic_tracker_node.py"
  "brains/fast_brain/nodes/fast_detector_node.py"
  "scripts/scan_bracket_filter_node.py"
  "slow_brain/semantic_grounding_node.py"
  "fast_brain/scripts/dynamic_tracker_node.py"
  "fast_brain/scripts/fast_detector_node.py"
  "vision_lane/csi_lane_node.py"
)
if [[ "${KEEP_WEB}" -eq 0 ]]; then
  PATTERNS+=("web_console/server.py")
fi

for pat in "${PATTERNS[@]}"; do
  pkill -TERM -f -- "${pat}" 2>/dev/null || true
done
sleep 1
for pat in "${PATTERNS[@]}"; do
  pkill -KILL -f -- "${pat}" 2>/dev/null || true
done

echo "[stop_voxguard] Done. Current memory:"
free -h
