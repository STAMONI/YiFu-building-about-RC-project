#!/usr/bin/env python3
"""
Fast alignment calibration tool for CAD Keepout Mask vs Real SLAM /map.

Modifies `origin: [dx, dy, dyaw]` in `lane_keepout_mask.yaml` (and optionally
syncs `lane_markings_vis.yaml`), then triggers hot-reload via the ROS 2 service
`/keepout_mask_server/load_map` so Foxglove (:8765) updates immediately without
restarting any nodes.

Examples:
  # Show current origin
  python3 calibrate_mask_origin.py --show

  # Set absolute origin (x_m, y_m, yaw_rad)
  python3 calibrate_mask_origin.py --set -0.10 -0.10 0.0

  # Set absolute origin using degrees for yaw
  python3 calibrate_mask_origin.py --set 0.35 -0.20 90 --deg

  # Incremental nudge while watching Foxglove overlay
  python3 calibrate_mask_origin.py --dx 0.05 --dy -0.02 --dyaw-deg 1.5

  # Interactive live-tuning loop
  python3 calibrate_mask_origin.py -i

  # Reset to default CAD origin [-0.100, -0.100, 0.0]
  python3 calibrate_mask_origin.py --reset
"""

from __future__ import annotations

import argparse
import math
import re
import subprocess
import sys
from pathlib import Path
from typing import List, Tuple

DEFAULT_ORIGIN = (-0.100, -0.100, 0.0)
ORIGIN_RE = re.compile(
    r"^(\s*origin\s*:\s*\[)([^\]]+)(\]\s*)$", re.MULTILINE
)


def read_origin(yaml_path: Path) -> Tuple[float, float, float]:
    text = yaml_path.read_text(encoding="utf-8")
    m = ORIGIN_RE.search(text)
    if not m:
        raise ValueError(f"Could not find 'origin: [x, y, yaw]' in {yaml_path}")
    parts = [float(p.strip()) for p in m.group(2).split(",")]
    if len(parts) != 3:
        raise ValueError(f"Expected 3 values in origin, got {parts}")
    return parts[0], parts[1], parts[2]


def write_origin(yaml_path: Path, origin: Tuple[float, float, float]) -> None:
    x, y, yaw = origin
    text = yaml_path.read_text(encoding="utf-8")
    if not ORIGIN_RE.search(text):
        raise ValueError(f"Could not find 'origin: [x, y, yaw]' in {yaml_path}")
    new_line = f"origin: [{x:.4f}, {y:.4f}, {yaw:.4f}]"
    new_text = ORIGIN_RE.sub(new_line, text, count=1)
    yaml_path.write_text(new_text, encoding="utf-8")


def reload_map_server(service_name: str, yaml_path: Path) -> bool:
    cmd = [
        "ros2",
        "service",
        "call",
        service_name,
        "nav2_msgs/srv/LoadMap",
        f"{{map_url: '{yaml_path.resolve()}'}}",
    ]
    try:
        res = subprocess.run(
            cmd,
            capture_output=True,
            text=True,
            timeout=6.0,
        )
        if res.returncode == 0 and "result=0" in res.stdout:
            print(f"[reload] OK -> {service_name}")
            return True
        msg = (res.stdout + " " + res.stderr).strip()
        print(f"[reload] WARN ({service_name}): {msg[:180]}")
        return False
    except FileNotFoundError:
        print("[reload] SKIP: 'ros2' CLI not found in PATH (YAML already saved).")
        return False
    except subprocess.TimeoutExpired:
        print(f"[reload] TIMEOUT: {service_name} did not respond (is keepout_mask.launch.py running?).")
        return False


def apply_and_reload(
    mask_yaml: Path,
    vis_yaml: Path | None,
    new_origin: Tuple[float, float, float],
    do_reload: bool,
) -> None:
    x, y, yaw = new_origin
    # Normalize yaw to [-pi, pi]
    yaw = math.atan2(math.sin(yaw), math.cos(yaw))
    new_origin = (x, y, yaw)

    write_origin(mask_yaml, new_origin)
    print(
        f"[saved]  {mask_yaml.name}: origin=[{x:.4f}, {y:.4f}, {yaw:.4f}] "
        f"(yaw={math.degrees(yaw):.2f} deg)"
    )

    if vis_yaml and vis_yaml.is_file():
        write_origin(vis_yaml, new_origin)
        print(f"[saved]  {vis_yaml.name}: synced origin")

    if do_reload:
        reload_map_server("/keepout_mask_server/load_map", mask_yaml)
        if vis_yaml and vis_yaml.is_file():
            # Only attempt vis reload if node is active (quick check)
            chk = subprocess.run(
                ["ros2", "service", "list"],
                capture_output=True,
                text=True,
                timeout=3.0,
            )
            if "/lane_markings_vis_server/load_map" in chk.stdout:
                reload_map_server("/lane_markings_vis_server/load_map", vis_yaml)


def interactive_loop(mask_yaml: Path, vis_yaml: Path | None, do_reload: bool) -> None:
    print("=== Interactive Keepout Mask Origin Calibration ===")
    print("Commands:")
    print("  dx dy dyaw_deg   -> incremental nudge (e.g. '0.05 -0.02 1.0')")
    print("  set x y yaw_deg  -> set absolute origin in meters & degrees")
    print("  reset            -> restore default [-0.100, -0.100, 0.0]")
    print("  show             -> print current origin")
    print("  q / quit         -> exit")
    while True:
        cur = read_origin(mask_yaml)
        prompt = (
            f"\n[cur x={cur[0]:.3f} y={cur[1]:.3f} yaw={math.degrees(cur[2]):.2f}deg] > "
        )
        try:
            line = input(prompt).strip()
        except (EOFError, KeyboardInterrupt):
            print("\nBye.")
            break
        if not line:
            continue
        low = line.lower()
        if low in ("q", "quit", "exit"):
            break
        if low == "show":
            print(f"origin: [{cur[0]:.4f}, {cur[1]:.4f}, {cur[2]:.4f}] ({math.degrees(cur[2]):.2f} deg)")
            continue
        if low == "reset":
            apply_and_reload(mask_yaml, vis_yaml, DEFAULT_ORIGIN, do_reload)
            continue
        toks = line.split()
        try:
            if toks[0].lower() == "set" and len(toks) == 4:
                nx, ny, nyaw_deg = float(toks[1]), float(toks[2]), float(toks[3])
                apply_and_reload(mask_yaml, vis_yaml, (nx, ny, math.radians(nyaw_deg)), do_reload)
            elif len(toks) in (2, 3):
                dx = float(toks[0])
                dy = float(toks[1])
                dyaw_deg = float(toks[2]) if len(toks) == 3 else 0.0
                nx, ny, nyaw = cur[0] + dx, cur[1] + dy, cur[2] + math.radians(dyaw_deg)
                apply_and_reload(mask_yaml, vis_yaml, (nx, ny, nyaw), do_reload)
            else:
                print("Invalid input. Use: 'dx dy [dyaw_deg]', 'set x y yaw_deg', 'reset', 'show', or 'q'.")
        except ValueError:
            print("Invalid number format.")


def main() -> None:
    lane_map_dir = Path(__file__).resolve().parent.parent
    default_mask = lane_map_dir / "maps" / "lane_keepout_mask.yaml"
    default_vis = lane_map_dir / "maps" / "lane_markings_vis.yaml"

    ap = argparse.ArgumentParser(
        description="Modify lane_keepout_mask.yaml origin and hot-reload keepout_mask_server"
    )
    ap.add_argument("--mask-yaml", type=Path, default=default_mask, help="Keepout mask YAML path")
    ap.add_argument("--vis-yaml", type=Path, default=default_vis, help="Markings vis YAML path")
    ap.add_argument("--no-sync-vis", action="store_true", help="Do not sync origin to lane_markings_vis.yaml")
    ap.add_argument("--no-reload", action="store_true", help="Edit YAML only without calling ROS 2 LoadMap service")
    ap.add_argument("--show", action="store_true", help="Show current origin and exit")
    ap.add_argument("--reset", action="store_true", help="Reset origin to default [-0.100, -0.100, 0.0]")
    ap.add_argument("--set", nargs=3, type=float, metavar=("X", "Y", "YAW"), help="Set absolute origin [x, y, yaw]")
    ap.add_argument("--deg", action="store_true", help="Interpret --set YAW in degrees instead of radians")
    ap.add_argument("--dx", type=float, default=0.0, help="Incremental X offset (m)")
    ap.add_argument("--dy", type=float, default=0.0, help="Incremental Y offset (m)")
    ap.add_argument("--dyaw", type=float, default=0.0, help="Incremental yaw offset (rad)")
    ap.add_argument("--dyaw-deg", type=float, default=0.0, help="Incremental yaw offset (deg)")
    ap.add_argument("-i", "--interactive", action="store_true", help="Run interactive live-tuning mode")
    args = ap.parse_args()

    if not args.mask_yaml.is_file():
        sys.exit(f"Mask YAML not found: {args.mask_yaml}")

    vis_yaml = None if args.no_sync_vis else args.vis_yaml
    do_reload = not args.no_reload

    if args.interactive:
        interactive_loop(args.mask_yaml, vis_yaml, do_reload)
        return

    cur = read_origin(args.mask_yaml)

    if args.reset:
        apply_and_reload(args.mask_yaml, vis_yaml, DEFAULT_ORIGIN, do_reload)
        return

    if args.set is not None:
        x, y, yaw = args.set
        if args.deg:
            yaw = math.radians(yaw)
        apply_and_reload(args.mask_yaml, vis_yaml, (x, y, yaw), do_reload)
        return

    if any(v != 0.0 for v in (args.dx, args.dy, args.dyaw, args.dyaw_deg)):
        nx = cur[0] + args.dx
        ny = cur[1] + args.dy
        nyaw = cur[2] + args.dyaw + math.radians(args.dyaw_deg)
        apply_and_reload(args.mask_yaml, vis_yaml, (nx, ny, nyaw), do_reload)
        return

    # Default or --show
    print(
        f"Current {args.mask_yaml.name} origin: "
        f"[{cur[0]:.4f}, {cur[1]:.4f}, {cur[2]:.4f}] "
        f"(yaw={math.degrees(cur[2]):.2f} deg)"
    )


if __name__ == "__main__":
    main()
