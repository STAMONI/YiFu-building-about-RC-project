#!/usr/bin/env bash
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
if [[ -f "$ROOT/ws/install/local_setup.bash" ]]; then
  source "$ROOT/ws/install/local_setup.bash"
fi
