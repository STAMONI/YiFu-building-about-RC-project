#!/usr/bin/env bash
# VoxGuard One-Click Full-Speed Startup Script (Ordered for 8GB Orin Contiguous CUDA RAM)
# Usage: start_voxguard.sh [--keep-web]

set -euo pipefail

KEEP_WEB=0
for arg in "$@"; do
  [[ "${arg}" == "--keep-web" ]] && KEEP_WEB=1
done

VOX_DIR="${HOME}/VoxGuard"
LLAMA_DIR="${HOME}/VoxGuard_LlamaCpp"
LOG_DIR="${VOX_DIR}/logs"
mkdir -p "${LOG_DIR}"

echo "============================================================"
echo "  VoxGuard Fast-Slow Brain Startup (keep_web=${KEEP_WEB})"
echo "============================================================"

# 1) Stop existing VoxGuard stack + CSI camera (preserving :8080 web_console if --keep-web)
if [[ "${KEEP_WEB}" -eq 1 ]]; then
  bash "${VOX_DIR}/scripts/stop_voxguard.sh" --keep-web
else
  bash "${VOX_DIR}/scripts/stop_voxguard.sh"
fi
pkill -9 -f -- "[c]si_camera_node.py" 2>/dev/null || true

# Wait 2s for kernel & NvMap to fully reclaim physical pages
sleep 2

AVAIL_BEFORE_MB="$(awk '/MemAvailable:/ {printf "%d", $2/1024}' /proc/meminfo)"
echo "[mem] MemAvailable before clean: ${AVAIL_BEFORE_MB} MiB"

# Run minimal-privilege root-only passwordless memory prep script
if sudo -n /usr/local/bin/voxguard-prep-mem.sh 2>/dev/null; then
  echo "[step 1] Memory prep OK (via /usr/local/bin/voxguard-prep-mem.sh)"
  sleep 1
else
  echo "[WARNING] Passwordless /usr/local/bin/voxguard-prep-mem.sh not configured."
fi

# Optional privileged power tuning (only if full passwordless sudo is active)
if sudo -n true 2>/dev/null; then
  echo "[step 1] Stopping local ollama, enabling MAXN_SUPER + jetson_clocks..."
  sudo systemctl stop ollama 2>/dev/null || true
  sudo nvpmodel -m 2 >/dev/null 2>&1 || true
  sudo jetson_clocks >/dev/null 2>&1 || true
fi

AVAIL_AFTER_MB="$(awk '/MemAvailable:/ {printf "%d", $2/1024}' /proc/meminfo)"
AVAIL_GIB="$(awk -v m="${AVAIL_AFTER_MB}" 'BEGIN {printf "%.2f", m/1024.0}')"
echo "[mem] MemAvailable after clean:  ${AVAIL_AFTER_MB} MiB (${AVAIL_GIB} GiB)"
if [[ "${AVAIL_AFTER_MB}" -lt 5000 ]]; then
  echo "[WARNING] MemAvailable (${AVAIL_AFTER_MB} MiB) < 5000 MiB! Top 3 RSS processes:"
  ps -eo pid,rss,comm --sort=-rss | head -n 4 | awk 'NR>1 {printf "  - PID=%s RSS=%.1fMiB CMD=%s\n", $1, $2/1024.0, $3}'
fi

# 2) Start llama-server (:11435) FIRST: try full-CUDA, auto-fallback to --no-mmproj-offload if OOM
echo "[step 2] Starting full-CUDA llama-server on 127.0.0.1:11435..."
if [[ ! -x "${LLAMA_DIR}/llama-server" ]] || [[ ! -f "${LLAMA_DIR}/qwen2.5vl-3b.gguf" ]]; then
  echo "[ERROR] Missing ${LLAMA_DIR}/llama-server or qwen2.5vl-3b.gguf"
  exit 1
fi

launch_llama() {
  local extra_args=("$@")
  (
    cd "${LLAMA_DIR}"
    nohup env LD_LIBRARY_PATH="${LLAMA_DIR}" "${LLAMA_DIR}/llama-server" \
      -m "${LLAMA_DIR}/qwen2.5vl-3b.gguf" \
      --mmproj "${LLAMA_DIR}/qwen2.5vl-3b.gguf" \
      -ngl 99 -c 1024 -np 1 -ctk q8_0 -ctv q8_0 \
      --flash-attn on --image-max-tokens 256 \
      "${extra_args[@]}" \
      --host 127.0.0.1 --port 11435 \
      </dev/null >"${LOG_DIR}/llama_server.log" 2>&1 &
    echo $! > "${LOG_DIR}/llama_server.pid"
  )

  for i in $(seq 1 30); do
    if curl -sf http://127.0.0.1:11435/health | grep -q '"ok"'; then
      echo "[step 2] llama-server HEALTH OK at ${i}s (PID $(cat "${LOG_DIR}/llama_server.pid"))"
      return 0
    fi
    if ! kill -0 "$(cat "${LOG_DIR}/llama_server.pid")" 2>/dev/null; then
      return 1
    fi
    sleep 1
  done
  return 1
}

LLAMA_MODE="full-CUDA"
if ! launch_llama; then
  LLAMA_MODE="fallback(--no-mmproj-offload)"
  echo "[WARNING] 当前连续内存不足，已自动降级为保底模式（关闭 ToDesk/浏览器后重新点击一键启动可恢复 1.13s 满血）"
  pkill -KILL -f -- "llama-server" 2>/dev/null || true
  sleep 1
  if ! launch_llama --no-mmproj-offload; then
    echo "[ERROR] llama-server failed even in fallback mode! Tail of ${LOG_DIR}/llama_server.log:"
    tail -n 15 "${LOG_DIR}/llama_server.log" || true
    exit 1
  fi
fi
echo "[step 2] llama-server running in mode: ${LLAMA_MODE}"

# 3) Start unified :8080 web_console (unless --keep-web) and 3 ROS 2 Fast-Slow Brain nodes
echo "[step 3] Starting Fast-Slow Brain ROS 2 nodes..."
set +u
source /opt/ros/humble/setup.bash
set -u

start_py() {
  local name="$1"
  local script="$2"
  nohup python3 "${script}" </dev/null >"${LOG_DIR}/${name}.log" 2>&1 &
  echo $! > "${LOG_DIR}/${name}.pid"
  echo "  - Started ${name} (PID $(cat "${LOG_DIR}/${name}.pid"))"
}

if [[ "${KEEP_WEB}" -eq 0 ]]; then
  start_py "web_console" "${VOX_DIR}/web_console/server.py"
else
  echo "  - Preserved existing unified web_console (:8080)"
fi

if [[ -f "${VOX_DIR}/scripts/csi_camera_node.py" ]]; then
  start_py "csi_camera"    "${VOX_DIR}/scripts/csi_camera_node.py"
fi
start_py "slow_brain"      "${VOX_DIR}/brains/slow_brain/nodes/semantic_grounding_node.py"
start_py "dynamic_tracker" "${VOX_DIR}/brains/fast_brain/nodes/dynamic_tracker_node.py"
start_py "fast_detector"   "${VOX_DIR}/brains/fast_brain/nodes/fast_detector_node.py"

# 4) Self-check summary
sleep 3
echo ""
echo "============================================================"
echo "  VoxGuard Startup Self-Check Summary"
echo "============================================================"
CHECK_LIST=(llama_server slow_brain dynamic_tracker fast_detector)
[[ "${KEEP_WEB}" -eq 0 ]] && CHECK_LIST=(llama_server web_console slow_brain dynamic_tracker fast_detector)

for name in "${CHECK_LIST[@]}"; do
  pid="$(cat "${LOG_DIR}/${name}.pid" 2>/dev/null || echo "")"
  if [[ -n "${pid}" ]] && kill -0 "${pid}" 2>/dev/null; then
    printf "  [OK]   %-16s PID=%s\n" "${name}" "${pid}"
  else
    printf "  [FAIL] %-16s NOT RUNNING\n" "${name}"
    exit 1
  fi
done
if [[ "${KEEP_WEB}" -eq 1 ]]; then
  if ss -tulpn | grep -q ":8080 "; then
    printf "  [OK]   %-16s (kept alive on :8080)\n" "web_console"
  else
    printf "  [FAIL] %-16s NOT LISTENING ON :8080\n" "web_console"
    exit 1
  fi
fi

echo ""
echo "  :11435/health       -> $(curl -s http://127.0.0.1:11435/health)"
echo "  :8080 ros_connected -> $(curl -s http://127.0.0.1:8080/api/live/state | python3 -c 'import sys,json; print(json.load(sys.stdin).get("ros_connected"))')"
echo "  ROS 2 VoxGuard nodes:"
ros2 node list | grep voxguard | sed 's/^/    /' || true
echo ""
echo "  Final Memory:"
free -h
echo "============================================================"
