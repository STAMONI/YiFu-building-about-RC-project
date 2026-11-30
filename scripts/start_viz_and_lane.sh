#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cleanup() {
  trap - EXIT INT TERM
  kill "${P1:-}" "${P2:-}" 2>/dev/null || true
  wait "${P1:-}" "${P2:-}" 2>/dev/null || true
}
trap cleanup EXIT INT TERM
"$ROOT/vision_lane/start_lane.sh" "$@" & P1=$!
"$ROOT/web_viz/start_web_viz.sh" --port 8080 & P2=$!
echo "[start_viz_and_lane] Lane node (PID=$P1) + Web Viz (PID=$P2) running on http://192.168.50.2:8080"
wait -n "$P1" "$P2"
