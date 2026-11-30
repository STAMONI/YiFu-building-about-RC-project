#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
"$ROOT/scripts/stop_all.sh" >/dev/null 2>&1 || true
mkdir -p "$ROOT/logs"

nohup "$ROOT/slam_mapping/scripts/start_mapping.sh" mapping >"$ROOT/logs/slam.log" 2>&1 </dev/null &
# [Temporarily disabled] nohup "$ROOT/vision_lane/start_lane.sh" --role csi_lane --source csi --sensor-id 0 --width 1280 --height 720 --backend auto </dev/null > "$ROOT/logs/lane_csi.log" 2>&1 &
nohup "$ROOT/vision_lane/start_lane.sh" --role both --source usb --backend auto </dev/null > "$ROOT/logs/lane_orbbec.log" 2>&1 &
nohup "$ROOT/chassis_ctrl/start_autonomy.sh" >"$ROOT/logs/autonomy.log" 2>&1 </dev/null &
nohup "$ROOT/voice_ai/start_voice.sh" >"$ROOT/logs/voice.log" 2>&1 </dev/null &
nohup "$ROOT/web_viz/start_web_viz.sh" --port 8080 >"$ROOT/logs/web_viz.log" 2>&1 </dev/null &

echo "[start_all] Launched SLAM + Vision(Lane+YOLO) + Autonomy(FSM+UART) + Web Console."
echo "[start_all] Web UI: http://192.168.50.2:8080 (or http://10.162.229.156:8080)"
