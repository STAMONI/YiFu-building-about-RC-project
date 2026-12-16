#!/usr/bin/env python3
"""
VoxGuard Fast-Brain Zero-GPU 2D LiDAR Dynamic Detector Node (ROS 2 Humble).

Pure CPU (numpy + optional cv2 for morphological dilation, zero PyTorch/CUDA).
Pipeline (< 5ms/frame):
  1. Subscribe /scan (BestEffort) -> range filter [0.25, 6.5]m -> 2D (x, y)
  2. Subscribe /map (TransientLocal) -> occupied >= 50 -> dilate 0.25m static mask
  3. Transform scan points to target_frame ("map") via tf2_ros (fallback to laser frame if no TF)
  4. Subtract static map background
  5. 2D Euclidean clustering (dist <= 0.28m, pts in [4, 120], max_dim in [0.08, 1.0]m)
  6. Publish /voxguard/raw_detections_3d (std_msgs/String JSON) -> dynamic_tracker_node.py

Strictly non-intrusive: lives in ~/VoxGuard/fast_brain/scripts/.
"""

from __future__ import annotations

import collections
import json
import math
import threading
import time
from typing import Optional

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener


def dilate_binary_mask(mask: np.ndarray, radius_cells: int) -> np.ndarray:
    """Morphologically dilate a 2D boolean mask by circular radius_cells."""
    if radius_cells <= 0:
        return mask
    try:
        import cv2

        ksize = 2 * radius_cells + 1
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (ksize, ksize))
        return cv2.dilate(mask.astype(np.uint8), kernel) > 0
    except ImportError:
        # Pure numpy circular dilation fallback
        h, w = mask.shape
        out = mask.copy()
        r2 = radius_cells * radius_cells
        for dy in range(-radius_cells, radius_cells + 1):
            for dx in range(-radius_cells, radius_cells + 1):
                if dx * dx + dy * dy > r2 or (dx == 0 and dy == 0):
                    continue
                y0_src = max(0, -dy)
                y1_src = min(h, h - dy)
                x0_src = max(0, -dx)
                x1_src = min(w, w - dx)
                out[y0_src + dy : y1_src + dy, x0_src + dx : x1_src + dx] |= mask[y0_src:y1_src, x0_src:x1_src]
        return out


def euclidean_cluster_2d(
    pts: np.ndarray,
    dist_thresh: float = 0.28,
    min_pts: int = 4,
    max_pts: int = 120,
    min_size: float = 0.08,
    max_size: float = 1.0,
) -> list[tuple[float, float]]:
    """Fast pure-numpy BFS 2D Euclidean clustering. Returns list of (cx, cy) centroids."""
    n = pts.shape[0]
    if n < min_pts:
        return []

    # Pairwise squared distance matrix (fast for LD06 N <= ~450)
    diff = pts[:, None, :] - pts[None, :, :]
    d2 = diff[:, :, 0] ** 2 + diff[:, :, 1] ** 2
    adj = d2 <= (dist_thresh * dist_thresh)

    visited = np.zeros(n, dtype=bool)
    centroids: list[tuple[float, float]] = []

    for i in range(n):
        if visited[i]:
            continue
        queue = collections.deque([i])
        visited[i] = True
        members = [i]
        while queue:
            u = queue.popleft()
            nbrs = np.flatnonzero(adj[u] & (~visited))
            if nbrs.size:
                visited[nbrs] = True
                for v in nbrs.tolist():
                    queue.append(v)
                    members.append(v)

        cnt = len(members)
        if cnt < min_pts or cnt > max_pts:
            continue
        c_pts = pts[members]
        dx = float(c_pts[:, 0].max() - c_pts[:, 0].min())
        dy = float(c_pts[:, 1].max() - c_pts[:, 1].min())
        max_dim = max(dx, dy)
        if max_dim < min_size or max_dim > max_size:
            continue
        cx = float(c_pts[:, 0].mean())
        cy = float(c_pts[:, 1].mean())
        centroids.append((cx, cy))

    return centroids


class FastDetectorNode(Node):
    def __init__(self) -> None:
        super().__init__("voxguard_fast_detector_node")

        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("map_topic", "/map")
        self.declare_parameter("target_frame", "map")
        self.declare_parameter("min_range", 0.25)
        self.declare_parameter("max_range", 6.5)
        self.declare_parameter("static_inflate_m", 0.25)
        self.declare_parameter("cluster_dist_thresh", 0.28)
        self.declare_parameter("min_cluster_pts", 4)
        self.declare_parameter("max_cluster_pts", 120)
        self.declare_parameter("min_cluster_size", 0.08)
        self.declare_parameter("max_cluster_size", 1.0)
        self.declare_parameter("default_z", 0.85)
        self.declare_parameter("max_pub_hz", 30.0)

        self.target_frame = str(self.get_parameter("target_frame").value)
        self.min_range = float(self.get_parameter("min_range").value)
        self.max_range = float(self.get_parameter("max_range").value)
        self.static_inflate_m = float(self.get_parameter("static_inflate_m").value)
        self.cluster_dist = float(self.get_parameter("cluster_dist_thresh").value)
        self.min_pts = int(self.get_parameter("min_cluster_pts").value)
        self.max_pts = int(self.get_parameter("max_cluster_pts").value)
        self.min_size = float(self.get_parameter("min_cluster_size").value)
        self.max_size = float(self.get_parameter("max_cluster_size").value)
        self.default_z = float(self.get_parameter("default_z").value)
        self.min_pub_dt = 1.0 / max(1.0, float(self.get_parameter("max_pub_hz").value))

        self._lock = threading.RLock()
        self._static_mask: Optional[np.ndarray] = None
        self._map_res: float = 0.05
        self._map_ox: float = 0.0
        self._map_oy: float = 0.0
        self._map_cos: float = 1.0
        self._map_sin: float = 0.0
        self._tf_warned: bool = False
        self._last_pub_mono: float = 0.0

        self.tf_buffer = Buffer(cache_time=Duration(seconds=5.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(OccupancyGrid, str(self.get_parameter("map_topic").value), self._on_map, map_qos)
        self.create_subscription(
            LaserScan, str(self.get_parameter("scan_topic").value), self._on_scan, qos_profile_sensor_data
        )

        self.det_pub = self.create_publisher(String, "/voxguard/raw_detections_3d", 10)
        self.get_logger().info(
            f"FastDetectorNode (CPU-only) ready | target_frame={self.target_frame} | pub=/voxguard/raw_detections_3d"
        )

    def _on_map(self, msg: OccupancyGrid) -> None:
        w, h = msg.info.width, msg.info.height
        res = float(msg.info.resolution)
        if w <= 0 or h <= 0 or res <= 0:
            return
        grid = np.asarray(msg.data, dtype=np.int16).reshape((h, w))
        occ = grid >= 50
        inflate_cells = int(math.ceil(self.static_inflate_m / res))
        dilated = dilate_binary_mask(occ, inflate_cells)

        q = msg.info.origin.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        with self._lock:
            self._static_mask = dilated
            self._map_res = res
            self._map_ox = float(msg.info.origin.position.x)
            self._map_oy = float(msg.info.origin.position.y)
            self._map_cos = math.cos(-yaw)
            self._map_sin = math.sin(-yaw)
        self.get_logger().info(
            f"[map] Cached static obstacle mask {w}x{h} @ {res:.3f}m (inflated {self.static_inflate_m}m = {inflate_cells} px)"
        )

    def _on_scan(self, msg: LaserScan) -> None:
        now_mono = time.monotonic()
        if (now_mono - self._last_pub_mono) < self.min_pub_dt:
            return
        self._last_pub_mono = now_mono

        t_start = time.perf_counter()
        ranges = np.asarray(msg.ranges, dtype=np.float32)
        if ranges.size == 0:
            return

        valid = np.isfinite(ranges) & (ranges >= self.min_range) & (ranges <= self.max_range)
        if not np.any(valid):
            self._publish_detections(time.time(), [])
            return

        idx = np.flatnonzero(valid)
        angles = msg.angle_min + idx * msg.angle_increment
        r_valid = ranges[idx]
        lx = r_valid * np.cos(angles)
        ly = r_valid * np.sin(angles)

        # Transform laser points to target_frame ("map")
        src_frame = msg.header.frame_id or "laser_frame"
        in_map_frame = src_frame == self.target_frame
        ref_x, ref_y = 0.0, 0.0

        if in_map_frame:
            wx, wy = lx, ly
        else:
            try:
                tf = self.tf_buffer.lookup_transform(
                    self.target_frame, src_frame, Time(), timeout=Duration(seconds=0.01)
                )
                tx = float(tf.transform.translation.x)
                ty = float(tf.transform.translation.y)
                q = tf.transform.rotation
                yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                c, s = math.cos(yaw), math.sin(yaw)
                wx = c * lx - s * ly + tx
                wy = s * lx + c * ly + ty
                ref_x, ref_y = tx, ty
                in_map_frame = True
                self._tf_warned = False
            except Exception:
                wx, wy = lx, ly
                if not self._tf_warned:
                    self._tf_warned = True
                    self.get_logger().warn(
                        f"[tf] Cannot lookup {self.target_frame} <- {src_frame}; falling back to laser frame."
                    )

        pts = np.column_stack((wx, wy))

        # Static background subtraction (when /map is cached and points are in map frame)
        with self._lock:
            mask = self._static_mask
            res = self._map_res
            ox, oy = self._map_ox, self._map_oy
            mc, ms = self._map_cos, self._map_sin

        if mask is not None and in_map_frame and pts.shape[0] > 0:
            dx = pts[:, 0] - ox
            dy = pts[:, 1] - oy
            gx = np.floor((mc * dx - ms * dy) / res).astype(np.int32)
            gy = np.floor((ms * dx + mc * dy) / res).astype(np.int32)
            mh, mw = mask.shape
            inside = (gx >= 0) & (gx < mw) & (gy >= 0) & (gy < mh)
            keep = np.ones(pts.shape[0], dtype=bool)
            in_idx = np.flatnonzero(inside)
            if in_idx.size > 0:
                keep[in_idx] = ~mask[gy[in_idx], gx[in_idx]]
            pts = pts[keep]

        # 2D Euclidean clustering
        centroids = euclidean_cluster_2d(
            pts,
            dist_thresh=self.cluster_dist,
            min_pts=self.min_pts,
            max_pts=self.max_pts,
            min_size=self.min_size,
            max_size=self.max_size,
        )
        # Sort nearest-first relative to robot/laser origin
        centroids.sort(key=lambda c: (c[0] - ref_x) ** 2 + (c[1] - ref_y) ** 2)

        dets = [[round(cx, 3), round(cy, 3), self.default_z] for cx, cy in centroids]
        out_frame = self.target_frame if in_map_frame else src_frame
        scan_ts = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        if scan_ts <= 0.0:
            scan_ts = time.time()
        self._publish_detections(scan_ts, dets, frame_id=out_frame)

        proc_ms = (time.perf_counter() - t_start) * 1000.0
        if proc_ms > 5.0:
            self.get_logger().debug(f"[scan] proc={proc_ms:.2f}ms pts={pts.shape[0]} dets={len(dets)}")

    def _publish_detections(self, ts: float, dets: list[list[float]], frame_id: str = "map") -> None:
        m = String()
        m.data = json.dumps({"ts": round(ts, 3), "frame_id": frame_id, "detections": dets})
        self.det_pub.publish(m)


def main() -> None:
    rclpy.init()
    node = FastDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
