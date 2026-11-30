#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
if [[ -f "$ROOT/slam_mapping/ws/install/local_setup.bash" ]]; then
  source "$ROOT/slam_mapping/ws/install/local_setup.bash"
fi
exec /usr/bin/python3 "$ROOT/web_viz/server.py" "$@"
