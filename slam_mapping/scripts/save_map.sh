#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/env.sh"
if [[ $# != 1 || ! "$1" =~ ^[a-zA-Z0-9_-]+$ ]]; then
  echo "Usage: $0 MAP_NAME (letters, digits, _ or -)" >&2
  exit 2
fi
target="$ROOT/maps/$1"
mkdir -- "$target"
prefix="$target/map"
timeout 25 ros2 run nav2_map_server map_saver_cli -f "$prefix" --fmt pgm --free 0.19
test -s "$prefix.yaml" && test -s "$prefix.pgm"
if ros2 service type /slam_toolbox/serialize_map | rg -qx 'slam_toolbox/srv/SerializePoseGraph'; then
  result="$(timeout 35 ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$prefix'}")"
  printf '%s\n' "$result"
  test -s "$prefix.posegraph" && test -s "$prefix.data"
fi
echo "Saved $prefix"
