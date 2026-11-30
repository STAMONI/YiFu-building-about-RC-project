#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
NAME="${1:-track_$(date +%Y%m%d_%H%M%S)}"
OUT="$ROOT/bags/$NAME"
mkdir -p "$ROOT/bags"
echo "[record_bag] Recording to $OUT (Ctrl+C to stop)..."
exec ros2 bag record -o "$OUT" /scan /scan_slam /map /lane/info /vision/detections /autonomy/state /cmd_vel /lane/image_overlay
