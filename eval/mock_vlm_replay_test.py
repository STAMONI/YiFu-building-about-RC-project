#!/usr/bin/env python3
"""
Offline Simulation & Replay Verification for VoxGuard Fast-Brain (dynamic_tracker_node.py).

Timeline:
  - 0.0s ~ 15.0s : 30Hz simulated pedestrian moving across 7.0m x 4.2m arena -> /voxguard/raw_detections_3d
  - t = 3.0s     : Inject delayed /voxguard/semantic_anchors with t_img = now - 1.18s & safety_margin = 1.5m
  - t = 6.0~7.5s : Pause detections for 1.5s (pillar occlusion -> COASTING yellow ring inflation)
  - t = 10.0~12.6s: Pause detections for 2.6s (> 2.0s -> LOST red ring + /voxguard/reground_trigger)
"""

from __future__ import annotations

import collections
import json
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class MockVlmReplayNode(Node):
    def __init__(self) -> None:
        super().__init__("voxguard_mock_vlm_replay")
        self.det_pub = self.create_publisher(String, "/voxguard/raw_detections_3d", 10)
        self.anchor_pub = self.create_publisher(String, "/voxguard/semantic_anchors", 10)
        self.create_subscription(String, "/voxguard/reground_trigger", self._on_reground, 10)

        self.start_wall = time.time()
        self.x = 1.50
        self.y = 1.10
        self.vx = 0.32
        self.vy = 0.08
        self.pos_log: collections.deque[tuple[float, float, float]] = collections.deque(maxlen=400)

        self.sent_vlm = False
        self.logged_occ1 = False
        self.logged_occ2 = False
        self.reground_events: list[str] = []
        self.done = False

        self.create_timer(1.0 / 30.0, self._tick)
        self.get_logger().info("MockVlmReplayNode started (15s timeline).")

    def _on_reground(self, msg: String) -> None:
        elapsed = time.time() - self.start_wall
        self.reground_events.append(f"t={elapsed:.2f}s: {msg.data}")
        self.get_logger().info(f"[OBSERVED reground_trigger] t={elapsed:.2f}s -> {msg.data}")

    def _tick(self) -> None:
        now = time.time()
        elapsed = now - self.start_wall
        if elapsed >= 15.0:
            self.done = True
            self.get_logger().info(
                f"Replay complete (15.0s). Observed reground_trigger count={len(self.reground_events)}: {self.reground_events}"
            )
            raise SystemExit(0)

        dt = 1.0 / 30.0
        self.x += self.vx * dt
        self.y += self.vy * dt
        if self.x > 6.2 or self.x < 1.0:
            self.vx *= -1.0
        if self.y > 3.6 or self.y < 0.5:
            self.vy *= -1.0
        self.pos_log.append((now, self.x, self.y))

        # Check occlusion windows
        in_occ1 = 6.0 <= elapsed < 7.5
        in_occ2 = 10.0 <= elapsed < 12.6

        if in_occ1 and not self.logged_occ1:
            self.logged_occ1 = True
            self.get_logger().info("[t=6.0s] Simulating 1.5s pillar occlusion (expect COASTING yellow inflation)...")
        if in_occ2 and not self.logged_occ2:
            self.logged_occ2 = True
            self.get_logger().info("[t=10.0s] Simulating 2.6s long loss (expect LOST red + reground_trigger)...")

        if not in_occ1 and not in_occ2:
            m = String()
            m.data = json.dumps({"ts": now, "detections": [[round(self.x, 3), round(self.y, 3), 0.9]]})
            self.det_pub.publish(m)

        # At t=3.0s, inject delayed VLM anchor referencing position 1.18s ago
        if elapsed >= 3.0 and not self.sent_vlm:
            self.sent_vlm = True
            target_t = now - 1.18
            best = min(self.pos_log, key=lambda p: abs(p[0] - target_t))
            anchor_msg = {
                "t_img": round(best[0], 3),
                "anchor_map": [round(best[1], 3), round(best[2], 3), 0.9],
                "bbox_320x240": [19, 92, 88, 212],
                "safety_margin_m": 1.5,
                "prompt_ms": 350.0,
                "decode_ms": 828.0,
                "total_ms": 1178.0,
                "command": "绕开穿黑衣服的行人，保持 1.5 米距离",
                "matched_id": "ID-1",
            }
            am = String()
            am.data = json.dumps(anchor_msg, ensure_ascii=False)
            self.anchor_pub.publish(am)
            self.get_logger().info(
                f"[t=3.0s] Injected delayed VLM anchor (t-1.18s pos=({best[1]:.2f},{best[2]:.2f}), "
                f"current pos=({self.x:.2f},{self.y:.2f}), margin=1.5m)"
            )


def main() -> None:
    rclpy.init()
    node = MockVlmReplayNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
