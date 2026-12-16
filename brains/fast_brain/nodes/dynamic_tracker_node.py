#!/usr/bin/env python3
"""
VoxGuard Fast-Brain 30Hz Dynamic Tracker Node (ROS 2 Humble).

Features:
  - 30Hz 4D Constant-Velocity Kalman Filter (x, y, vx, vy) + 4x4 covariance P
  - 3-second per-track position history (90 samples at 30Hz)
  - Temporal Backtracking for delayed /voxguard/semantic_anchors (<= 0.15s, <= 1.2m)
  - Uncertainty-inflated safety ring + 3-state machine (ACTIVE / COASTING / LOST)
  - Dual output:
      1) /voxguard/tracker_markers (std_msgs/String JSON for :8082 Live UI)
      2) /voxguard/safety_zones_cloud (sensor_msgs/PointCloud2 for Nav2 costmap)
      3) /voxguard/reground_trigger (std_msgs/String on LOST > 2.0s)

Strictly non-intrusive: lives in ~/VoxGuard/fast_brain/scripts/.
"""

from __future__ import annotations

import collections
from collections.abc import Iterable
import json
import math
import struct
import threading
import time
from typing import Any, Optional

try:
    from rclpy.node import Node
except ModuleNotFoundError as exc:
    if exc.name != "rclpy":
        raise
    # The offline ablation imports the matcher without starting a ROS node.
    Node = object
else:
    import numpy as np
    import rclpy
    from rclpy.duration import Duration
    from rclpy.time import Time
    from sensor_msgs.msg import PointCloud2, PointField
    from std_msgs.msg import Header, String
    from tf2_ros import Buffer, TransformListener


class TrackObject:
    R_BODY = 0.25

    def __init__(self, track_id: str, x: float, y: float, now_ts: float, semantic_margin: float = 0.0) -> None:
        self.id = track_id
        # State: [x, y, vx, vy]
        self.x = np.array([x, y, 0.0, 0.0], dtype=np.float64)
        self.P = np.diag([0.05, 0.05, 0.5, 0.5]).astype(np.float64)
        self.last_seen_ts = now_ts
        self.semantic_margin = semantic_margin
        self.has_semantic = semantic_margin > 0.0
        self.label = ""
        self.state = "ACTIVE"
        self.occluded_for = 0.0
        self.lost_triggered = False
        self.history: collections.deque[tuple[float, float, float]] = collections.deque(maxlen=90)
        self.marker_history: collections.deque[dict[str, float]] = collections.deque(maxlen=300)
        self.marker_history.append({"t": round(now_ts, 3), "x": round(x, 3), "y": round(y, 3)})

    def predict(self, dt: float) -> None:
        F = np.array(
            [
                [1.0, 0.0, dt, 0.0],
                [0.0, 1.0, 0.0, dt],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )
        # Process noise grows covariance during coasting/occlusion
        q_pos = 0.12 * dt
        q_vel = 0.35 * dt
        Q = np.diag([q_pos, q_pos, q_vel, q_vel]).astype(np.float64)
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q

    def update(self, zx: float, zy: float, now_ts: float) -> None:
        H = np.array([[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]], dtype=np.float64)
        R = np.diag([0.04, 0.04]).astype(np.float64)
        z = np.array([zx, zy], dtype=np.float64)
        y = z - H @ self.x
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.P = (np.eye(4) - K @ H) @ self.P
        self.last_seen_ts = now_ts
        self.occluded_for = 0.0
        self.state = "ACTIVE"
        self.lost_triggered = False

    def uncertainty_inflate(self) -> float:
        p_xy = self.P[:2, :2]
        eigvals = np.linalg.eigvalsh(p_xy)
        lam_max = max(0.0, float(eigvals[-1]))
        return min(1.2, 2.0 * math.sqrt(lam_max))

    def total_safety_radius(self) -> float:
        return self.R_BODY + self.semantic_margin + self.uncertainty_inflate()


def match_semantic_track(
    tracks: Iterable[TrackObject],
    anchor_x: float,
    anchor_y: float,
    t0_stamp: Optional[float],
    gate_m: float = 1.2,
    time_tolerance_sec: float = 0.15,
) -> Optional[TrackObject]:
    """Select the nearest non-LOST track within the time and distance gates."""
    best_track = None
    best_distance = math.inf
    for track in tracks:
        if track.state == "LOST":
            continue

        x, y = track.x[:2]
        if t0_stamp is not None and track.history:
            stamp, x, y = min(track.history, key=lambda sample: abs(sample[0] - t0_stamp))
            if abs(stamp - t0_stamp) > time_tolerance_sec:
                continue

        distance = math.hypot(x - anchor_x, y - anchor_y)
        if distance <= gate_m and distance < best_distance:
            best_track = track
            best_distance = distance
    return best_track


class DynamicTrackerNode(Node):
    def __init__(self) -> None:
        super().__init__("voxguard_dynamic_tracker_node")
        self._lock = threading.RLock()
        self.tracks: dict[str, TrackObject] = {}
        self._next_id = 1

        self._last_tick = time.time()
        self._hz_ema = 30.0

        self.tf_buffer = Buffer(cache_time=Duration(seconds=5.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(String, "/voxguard/raw_detections_3d", self._on_raw_detections, 10)
        self.create_subscription(String, "/voxguard/semantic_anchors", self._on_semantic_anchor, 10)

        self.markers_pub = self.create_publisher(String, "/voxguard/tracker_markers", 10)
        self.cloud_pub = self.create_publisher(PointCloud2, "/voxguard/safety_zones_cloud", 10)
        self.reground_pub = self.create_publisher(String, "/voxguard/reground_trigger", 10)

        self.create_timer(1.0 / 30.0, self._on_timer_30hz)
        self.get_logger().info("DynamicTrackerNode (30Hz CV-KF + 3s track history) ready.")

    def _new_track_id(self) -> str:
        tid = f"ID-{self._next_id}"
        self._next_id += 1
        return tid

    def _on_raw_detections(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            frame_id = data.get("frame_id")
            if frame_id is not None and str(frame_id) != "map":
                now_m = time.monotonic()
                if now_m - getattr(self, "_last_frame_warn", 0.0) > 5.0:
                    self._last_frame_warn = now_m
                    self.get_logger().warn(f"[track] Skipping non-map detections frame_id={frame_id!r} to prevent map corruption")
                return
            dets = data.get("detections", [])
            now_ts = float(data.get("ts", time.time()))
        except Exception:
            return

        with self._lock:
            det_pts = [(float(p[0]), float(p[1])) for p in dets if len(p) >= 2]
            used_tracks: set[str] = set()
            used_dets: set[int] = set()

            # Greedy nearest-neighbor matching with 0.8m gating
            pairs = []
            for tid, tr in self.tracks.items():
                for idx, (dx, dy) in enumerate(det_pts):
                    dist = math.hypot(tr.x[0] - dx, tr.x[1] - dy)
                    if dist < 0.8:
                        pairs.append((dist, tid, idx))
            pairs.sort(key=lambda item: item[0])

            for _, tid, idx in pairs:
                if tid in used_tracks or idx in used_dets:
                    continue
                dx, dy = det_pts[idx]
                self.tracks[tid].update(dx, dy, now_ts)
                used_tracks.add(tid)
                used_dets.add(idx)

            for idx, (dx, dy) in enumerate(det_pts):
                if idx not in used_dets:
                    tid = self._new_track_id()
                    self.tracks[tid] = TrackObject(tid, dx, dy, now_ts)
                    self.get_logger().info(f"[track] Created {tid} at ({dx:.2f}, {dy:.2f})")

    def _on_semantic_anchor(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict):
                return
            if data.get("action") == "clear_all":
                with self._lock:
                    for tr in self.tracks.values():
                        tr.has_semantic = False
                        tr.label = ""
                    cloud_msg = self._build_safety_cloud()
                self.cloud_pub.publish(cloud_msg)
                self.get_logger().info("[semantic] Received clear_all: cleared all semantic anchors & safety cloud")
                return
            anchor_map = data.get("anchor_map")
            if not isinstance(anchor_map, list) or len(anchor_map) < 2:
                return
            ax, ay = float(anchor_map[0]), float(anchor_map[1])
            tf_status = str(data.get("tf_status", "historical_t0"))
            stamp = data.get("t0_stamp", data.get("t_img"))
            t0_stamp = None if tf_status == "fallback_latest" else (float(stamp) if stamp is not None else None)
            margin = float(data.get("safety_margin_m", 0.8))
        except (TypeError, ValueError, OverflowError):
            return
        if not all(map(math.isfinite, (ax, ay, margin))) or margin < 0.0:
            return
        if t0_stamp is not None and not math.isfinite(t0_stamp):
            return
        label = data.get("label")

        with self._lock:
            tr = match_semantic_track(self.tracks.values(), ax, ay, t0_stamp)
            if tr is None:
                self.get_logger().info(f"[backtrack] No track in gate for ({ax:.2f}, {ay:.2f}) at t0={t0_stamp}")
                return

            tr.semantic_margin = margin
            tr.has_semantic = True
            if isinstance(label, str):
                tr.label = label
            self.get_logger().info(
                f"[backtrack] Bound {tr.id} label={tr.label!r} margin={margin:.2f}m "
                f"at current position ({tr.x[0]:.2f}, {tr.x[1]:.2f})"
            )

    def _get_ego_pose(self) -> dict[str, float]:
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_link", Time(), timeout=Duration(seconds=0.01))
            t = tf.transform.translation
            q = tf.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            return {"x": round(t.x, 3), "y": round(t.y, 3), "yaw": round(yaw, 3)}
        except Exception:
            return {"x": 1.2, "y": 0.55, "yaw": 0.0}

    def _build_safety_cloud(self) -> PointCloud2:
        pts: list[tuple[float, float, float]] = []
        for tr in self.tracks.values():
            if (not tr.has_semantic) or (tr.state == "LOST"):
                continue
            r = tr.total_safety_radius()
            cx, cy = float(tr.x[0]), float(tr.x[1])
            for k in range(24):
                ang = (2.0 * math.pi * k) / 24.0
                pts.append((cx + r * math.cos(ang), cy + r * math.sin(ang), 0.1))

        msg = PointCloud2()
        msg.header = Header()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.height = 1
        msg.width = len(pts)
        msg.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = 12 * len(pts)
        msg.is_dense = True
        msg.data = b"".join(struct.pack("<fff", x, y, z) for x, y, z in pts)
        return msg

    def _on_timer_30hz(self) -> None:
        now_ts = time.time()
        now_sec = self.get_clock().now().nanoseconds / 1e9
        dt = max(1e-3, min(0.2, now_ts - self._last_tick))
        self._last_tick = now_ts
        self._hz_ema = 0.9 * self._hz_ema + 0.1 * (1.0 / dt)

        with self._lock:
            targets_json: list[dict[str, Any]] = []

            for tid, tr in list(self.tracks.items()):
                age = now_ts - tr.last_seen_ts
                tr.occluded_for = max(0.0, age)

                # Garbage-collect expired tracks: unanchored > 2.5s, anchored > 8.0s
                if (not tr.has_semantic and age > 2.5) or (tr.has_semantic and age > 8.0):
                    del self.tracks[tid]
                    continue

                if age < 0.3:
                    tr.state = "ACTIVE"
                    tr.predict(dt)
                elif age <= 2.0:
                    tr.state = "COASTING"
                    tr.predict(dt)
                else:
                    tr.state = "LOST"
                    # Stop CV-KF extrapolation once LOST to prevent runaway drift
                    if tr.has_semantic and not tr.lost_triggered:
                        tr.lost_triggered = True
                        trig = String()
                        trig.data = f"{tid} lost > 2.0s"
                        self.reground_pub.publish(trig)
                        self.get_logger().warn(f"[reground] Published: {trig.data}")

                px, py = float(tr.x[0]), float(tr.x[1])
                if tr.state != "LOST":
                    tr.history.append((now_sec, px, py))
                tr.marker_history.append({"t": round(now_ts, 3), "x": round(px, 3), "y": round(py, 3)})

                eff_margin = round(tr.semantic_margin + tr.uncertainty_inflate(), 3)
                targets_json.append(
                    {
                        "id": tid,
                        "x": round(px, 3),
                        "y": round(py, 3),
                        "vx": round(float(tr.x[2]), 3),
                        "vy": round(float(tr.x[3]), 3),
                        "rBody": tr.R_BODY,
                        "safetyMargin": eff_margin,
                        "has_semantic": bool(tr.has_semantic),
                        "label": tr.label,
                        "state": tr.state,
                        "occludedFor": round(tr.occluded_for, 2),
                        "history": list(tr.marker_history)[::3],  # ~10Hz trail points for smooth UI
                    }
                )

            payload = {
                "fast_hz": round(self._hz_ema, 1),
                "ego": self._get_ego_pose(),
                "targets": targets_json,
            }
            m = String()
            m.data = json.dumps(payload, ensure_ascii=False)
            self.markers_pub.publish(m)
            self.cloud_pub.publish(self._build_safety_cloud())


def main() -> None:
    import rclpy

    rclpy.init()
    node = DynamicTrackerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
