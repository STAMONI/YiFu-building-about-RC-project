#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
BAG="${1:-}"
if [[ -z "$BAG" ]]; then
  echo "Usage: $0 <bag_directory_under_bags_or_full_path>"
  ls -1 "$ROOT/bags" 2>/dev/null || true
  exit 1
fi
[[ -d "$BAG" ]] || BAG="$ROOT/bags/$BAG"
echo "[replay_bag] Looping bag: $BAG"
exec ros2 bag play --loop "$BAG"
