#!/usr/bin/env bash
# VoxGuard System Profile Switcher
# Usage: switch_profile.sh {EXHIBITION_APOLLO|TEACHING_SANDBOX|VOXGUARD_AGENT|--status}
# Safety: Never publishes /cmd_vel and never touches web_console/ or /home/nvidia/jetson_robot_ws.

set -euo pipefail

VOX_DIR="${HOME}/VoxGuard"
CONFIG_FILE="${VOX_DIR}/config/system_profile.yaml"
LOG_DIR="${VOX_DIR}/logs"
SAFETY_TOPIC="/voxguard/safety_zones_cloud"

usage() {
  echo "Usage: $0 {EXHIBITION_APOLLO|TEACHING_SANDBOX|VOXGUARD_AGENT|--status}" >&2
  exit 2
}

[[ $# -ge 1 ]] || usage
TARGET="$1"

if [[ "${TARGET}" == "--status" ]]; then
  echo "=== Active Profile ==="
  grep -E '^(active_profile|updated_at):' "${CONFIG_FILE}" 2>/dev/null || echo "Config missing: ${CONFIG_FILE}"
  echo "=== Memory (free -m) ==="
  free -m
  exit 0
fi

case "${TARGET}" in
  EXHIBITION_APOLLO|TEACHING_SANDBOX|VOXGUARD_AGENT) ;;
  *) usage ;;
esac

stop_pid_file() {
  local name="$1"
  local pid_file="${LOG_DIR}/${name}.pid"
  if [[ -f "${pid_file}" ]]; then
    local pid
    pid="$(cat "${pid_file}" 2>/dev/null || true)"
    if [[ -n "${pid}" ]] && kill -0 "${pid}" 2>/dev/null; then
      echo "  - Gracefully stopping ${name} (PID ${pid})..."
      kill -TERM "${pid}" 2>/dev/null || true
      for _ in 1 2 3 4; do
        kill -0 "${pid}" 2>/dev/null || break
        sleep 0.5
      done
      if kill -0 "${pid}" 2>/dev/null; then
        echo "  - Force stopping ${name} (PID ${pid})..."
        kill -KILL "${pid}" 2>/dev/null || true
      fi
    fi
    rm -f "${pid_file}"
  fi
}

stop_vlm_and_brains() {
  echo "[switch_profile] Releasing VLM (llama-server) & fast/slow brain nodes (preserving base drivers, LiDAR, localization & web_console)..."
  stop_pid_file "llama_server"
  stop_pid_file "slow_brain"
  stop_pid_file "dynamic_tracker"
  stop_pid_file "fast_detector"

  local patterns=(
    "llama-server"
    "brains/slow_brain/nodes/semantic_grounding_node.py"
    "brains/fast_brain/nodes/dynamic_tracker_node.py"
    "brains/fast_brain/nodes/fast_detector_node.py"
    "ros2_nodes/semantic_grounding_node.py"
    "slow_brain/semantic_grounding_node.py"
    "fast_brain/scripts/dynamic_tracker_node.py"
    "fast_brain/scripts/fast_detector_node.py"
  )
  for pat in "${patterns[@]}"; do
    pkill -TERM -f -- "${pat}" 2>/dev/null || true
  done
  sleep 1
  for pat in "${patterns[@]}"; do
    pkill -KILL -f -- "${pat}" 2>/dev/null || true
  done

  if sudo -n /usr/local/bin/voxguard-prep-mem.sh 2>/dev/null; then
    echo "[switch_profile] Kernel page cache reclaimed via /usr/local/bin/voxguard-prep-mem.sh"
  fi
}

clear_safety_zones_cloud() {
  echo "[switch_profile] Publishing empty PointCloud2 to ${SAFETY_TOPIC}..."
  (
    set +u
    source /opt/ros/humble/setup.bash
    set -u
    timeout 6 ros2 topic pub --once "${SAFETY_TOPIC}" sensor_msgs/msg/PointCloud2 \
      "{header: {frame_id: 'map'}, height: 1, width: 0, fields: [{name: 'x', offset: 0, datatype: 7, count: 1}, {name: 'y', offset: 4, datatype: 7, count: 1}, {name: 'z', offset: 8, datatype: 7, count: 1}], is_bigendian: false, point_step: 12, row_step: 0, data: [], is_dense: true}" \
      >/dev/null 2>&1 || true
  )
  echo "[switch_profile] Empty PointCloud2 published to ${SAFETY_TOPIC}."
}

update_profile_yaml() {
  local profile="$1"
  local ts
  ts="$(date -Iseconds)"
  if [[ -f "${CONFIG_FILE}" ]]; then
    sed -i "s/^active_profile:.*/active_profile: ${profile}/" "${CONFIG_FILE}"
    sed -i "s/^updated_at:.*/updated_at: \"${ts}\"/" "${CONFIG_FILE}"
  fi
}

echo "============================================================"
echo "  VoxGuard Switch Profile -> ${TARGET}"
echo "============================================================"

case "${TARGET}" in
  EXHIBITION_APOLLO|TEACHING_SANDBOX)
    stop_vlm_and_brains
    clear_safety_zones_cloud
    update_profile_yaml "${TARGET}"
    ;;
  VOXGUARD_AGENT)
    update_profile_yaml "${TARGET}"
    echo "[switch_profile] Launching VoxGuard Fast-Slow Brain stack (--keep-web)..."
    bash "${VOX_DIR}/scripts/start_voxguard.sh" --keep-web
    ;;
esac

echo "[switch_profile] Active profile is now: ${TARGET}"
echo "=== Memory After Switch (free -m) ==="
free -m
