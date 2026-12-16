#!/usr/bin/env python3
"""
VoxGuard Ultra-Lightweight LD06 Bracket Filter Node (/scan_raw -> /scan).
Masks front CSI camera bracket echoes to float('nan') (NEVER inf/range_max)
so SLAM, Nav2, and Web console never misinterpret shadows as free space.
Zero heavy dependencies (stdlib + rclpy + sensor_msgs only, RSS < 40 MB).
"""

from __future__ import annotations

import json
import math
import os
import signal
import sys
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

DEFAULT_CONFIG_PATH = Path(__file__).resolve().parent.parent / "config" / "lidar_filter.json"
NAN = float("nan")


def normalize_deg(deg: float) -> float:
    """Normalize angle in degrees to [-180.0, +180.0)."""
    return ((deg + 180.0) % 360.0) - 180.0


def angle_in_sector(ang_deg: float, a_min: float, a_max: float) -> bool:
    """Check if normalized angle [-180, 180) lies within [a_min, a_max], supporting wrap-around."""
    a_min = normalize_deg(a_min)
    a_max = normalize_deg(a_max)
    if a_min <= a_max:
        return a_min <= ang_deg <= a_max
    return ang_deg >= a_min or ang_deg <= a_max


class ScanBracketFilterNode(Node):
    def __init__(self) -> None:
        super().__init__("voxguard_scan_bracket_filter")
        cfg_path = Path(os.environ.get("VOXGUARD_LIDAR_FILTER_CONFIG", str(DEFAULT_CONFIG_PATH)))
        cfg = {
            "enabled": True,
            "input_topic": "/scan_raw",
            "output_topic": "/scan",
            "global_min_range_m": 0.10,
            "mask_sectors": [
                {"name": "front_csi_bracket", "angle_min_deg": -6.5, "angle_max_deg": 3.3, "max_range_m": 0.25}
            ],
        }
        if cfg_path.is_file():
            try:
                cfg.update(json.loads(cfg_path.read_text(encoding="utf-8")))
            except Exception as exc:
                self.get_logger().warn(f"Failed to load {cfg_path}: {exc}; using defaults.")

        self.enabled = bool(cfg.get("enabled", True))
        self.in_topic = str(cfg.get("input_topic", "/scan_raw"))
        self.out_topic = str(cfg.get("output_topic", "/scan"))
        self.global_min = float(cfg.get("global_min_range_m", 0.10))
        self.sectors = [
            (
                float(s["angle_min_deg"]),
                float(s["angle_max_deg"]),
                float(s["max_range_m"]),
            )
            for s in (cfg.get("mask_sectors") or [])
        ]

        self.pub = self.create_publisher(LaserScan, self.out_topic, qos_profile_sensor_data)
        self.sub = self.create_subscription(LaserScan, self.in_topic, self._on_scan, qos_profile_sensor_data)
        self.get_logger().info(
            f"ScanBracketFilter ready: {self.in_topic} -> {self.out_topic} | "
            f"enabled={self.enabled} | global_min={self.global_min}m | sectors={len(self.sectors)}"
        )

    def _on_scan(self, msg: LaserScan) -> None:
        if not self.enabled:
            self.pub.publish(msg)
            return

        ranges = list(msg.ranges)
        intensities = list(msg.intensities) if msg.intensities else []
        has_int = len(intensities) == len(ranges)

        ang_min = msg.angle_min
        ang_inc = msg.angle_increment
        g_min = self.global_min
        sectors = self.sectors

        for i, r in enumerate(ranges):
            if not math.isfinite(r):
                continue
            masked = False
            if r < g_min:
                masked = True
            elif sectors:
                ang_deg = normalize_deg(math.degrees(ang_min + i * ang_inc))
                for s_min, s_max, s_max_r in sectors:
                    if 0.0 < r <= s_max_r and angle_in_sector(ang_deg, s_min, s_max):
                        masked = True
                        break
            if masked:
                ranges[i] = NAN
                if has_int:
                    intensities[i] = 0.0

        out = LaserScan()
        out.header = msg.header
        out.angle_min = msg.angle_min
        out.angle_max = msg.angle_max
        out.angle_increment = msg.angle_increment
        out.time_increment = msg.time_increment
        out.scan_time = msg.scan_time
        out.range_min = msg.range_min
        out.range_max = msg.range_max
        out.ranges = ranges
        if has_int:
            out.intensities = intensities
        self.pub.publish(out)


def main() -> None:
    rclpy.init()
    node = ScanBracketFilterNode()

    def _sig_handler(signum, frame):
        os._exit(0)

    signal.signal(signal.SIGTERM, _sig_handler)
    signal.signal(signal.SIGINT, _sig_handler)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
