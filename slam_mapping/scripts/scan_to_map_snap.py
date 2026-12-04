#!/usr/bin/env python3
"""Continuous local Scan-to-Map Snapper for AMCL.

Corrects translational/rotational drift from pure rf2o odometry by performing
fast coarse-to-fine local correlative scan matching (+/-0.50m, +/-15deg) against
the /map distance-transform likelihood field and snapping AMCL via /initialpose.
"""
import argparse
import math
import time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseWithCovarianceStamped
import tf2_ros


def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class ScanToMapSnapNode(Node):
    def __init__(self, args):
        super().__init__('scan_to_map_snap')
        self.args = args
        self.map_ready = False
        self.dist_m = None
        self.score_coarse = None
        self.score_fine = None
        self.w = 0
        self.h = 0
        self.res = 0.05
        self.ox = 0.0
        self.oy = 0.0

        self.last_scan = None
        self.last_scan_ts = 0.0
        self.last_snap_ts = 0.0

        # Precompute local search offset grids
        c_lin = np.linspace(-args.search_xy, args.search_xy, int(round(2 * args.search_xy / 0.05)) + 1, dtype=np.float32)
        cx, cy = np.meshgrid(c_lin, c_lin)
        self.c_dx = cx.ravel()
        self.c_dy = cy.ravel()
        self.c_da = np.radians(np.linspace(-args.search_deg, args.search_deg, int(round(2 * args.search_deg / 3.0)) + 1))

        f_lin = np.linspace(-0.06, 0.06, 9, dtype=np.float32)
        fx, fy = np.meshgrid(f_lin, f_lin)
        self.f_dx = fx.ravel()
        self.f_dy = fy.ravel()
        self.f_da = np.radians(np.linspace(-3.0, 3.0, 13))

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        qos_map = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        qos_scan = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(OccupancyGrid, '/map', self._on_map, qos_map)
        self.create_subscription(LaserScan, args.scan_topic, self._on_scan, qos_scan)
        self.pub_init = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

        self.create_timer(1.0 / args.hz, self._tick)
        self.get_logger().info(
            f'ScanToMapSnap started: hz={args.hz}, window=+/-{args.search_xy}m +/-{args.search_deg}deg, max_range={args.max_range}m'
        )

    def _on_map(self, msg: OccupancyGrid):
        w, h = int(msg.info.width), int(msg.info.height)
        if w <= 0 or h <= 0:
            return
        res = float(msg.info.resolution)
        data = np.asarray(msg.data, dtype=np.int16).reshape((h, w))
        non_occ = np.where(data >= 65, 0, 255).astype(np.uint8)
        dist_m = cv2.distanceTransform(non_occ, cv2.DIST_L2, 5).astype(np.float32) * res
        self.dist_m = dist_m
        self.score_coarse = np.exp(-0.5 * (dist_m / 0.10) ** 2).astype(np.float32)
        self.score_fine = np.exp(-0.5 * (dist_m / 0.06) ** 2).astype(np.float32)
        self.w, self.h, self.res = w, h, res
        self.ox = float(msg.info.origin.position.x)
        self.oy = float(msg.info.origin.position.y)
        self.map_ready = True
        self.get_logger().info(f'Map likelihood field built: {w}x{h} @ {res:.3f}m')

    def _on_scan(self, msg: LaserScan):
        self.last_scan = msg
        self.last_scan_ts = time.monotonic()

    def _eval_batch(self, cand_x, cand_y, yaw, lx, ly, score_grid):
        c = math.cos(yaw)
        s = math.sin(yaw)
        rx = c * lx - s * ly
        ry = s * lx + c * ly
        gx = np.rint((cand_x[:, None] + rx[None, :] - self.ox) / self.res).astype(np.int32)
        gy = np.rint((cand_y[:, None] + ry[None, :] - self.oy) / self.res).astype(np.int32)
        inb = (gx >= 0) & (gx < self.w) & (gy >= 0) & (gy < self.h)
        vals = np.where(inb, score_grid[np.clip(gy, 0, self.h - 1), np.clip(gx, 0, self.w - 1)], 0.0)
        return vals.mean(axis=1)

    def _eval_single(self, x, y, yaw, lx, ly):
        c, s = math.cos(yaw), math.sin(yaw)
        gx = np.rint((x + c * lx - s * ly - self.ox) / self.res).astype(np.int32)
        gy = np.rint((y + s * lx + c * ly - self.oy) / self.res).astype(np.int32)
        inb = (gx >= 0) & (gx < self.w) & (gy >= 0) & (gy < self.h)
        gcx, gcy = np.clip(gx, 0, self.w - 1), np.clip(gy, 0, self.h - 1)
        sc = float(np.mean(np.where(inb, self.score_fine[gcy, gcx], 0.0)))
        d = np.where(inb, self.dist_m[gcy, gcx], 9.9)
        hit10 = float(np.mean(d <= 0.10)) * 100.0
        return sc, hit10

    def _tick(self):
        now = time.monotonic()
        if not self.map_ready or self.last_scan is None or (now - self.last_scan_ts) > 1.5:
            return
        if (now - self.last_snap_ts) < self.args.cooldown:
            return

        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
        except Exception:
            return

        px = float(tf.transform.translation.x)
        py = float(tf.transform.translation.y)
        q = tf.transform.rotation
        pyaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

        scan = self.last_scan
        ranges = np.asarray(scan.ranges, dtype=np.float32)
        angles = scan.angle_min + np.arange(len(ranges), dtype=np.float32) * scan.angle_increment
        valid = np.isfinite(ranges) & (ranges >= self.args.min_range) & (ranges <= self.args.max_range)
        if int(np.sum(valid)) < 30:
            return
        lx = ranges[valid] * np.cos(angles[valid])
        ly = ranges[valid] * np.sin(angles[valid])

        cur_sc, cur_hit = self._eval_single(px, py, pyaw, lx, ly)
        # Already tightly locked on the map
        if cur_sc >= 0.94 and cur_hit >= 96.0:
            return

        # Stage 1: Coarse local search
        step_b = max(1, len(lx) // 120)
        lx_c, ly_c = lx[::step_b], ly[::step_b]
        cand_x = px + self.c_dx
        cand_y = py + self.c_dy
        best_c = -1.0
        cx_b, cy_b, cyaw_b = px, py, pyaw
        for da in self.c_da:
            yaw = pyaw + float(da)
            sc = self._eval_batch(cand_x, cand_y, yaw, lx_c, ly_c, self.score_coarse)
            idx = int(np.argmax(sc))
            if float(sc[idx]) > best_c:
                best_c = float(sc[idx])
                cx_b, cy_b, cyaw_b = float(cand_x[idx]), float(cand_y[idx]), yaw

        # Stage 2: Fine local refinement
        fcand_x = cx_b + self.f_dx
        fcand_y = cy_b + self.f_dy
        best_f = -1.0
        bx, by, byaw = cx_b, cy_b, cyaw_b
        for da in self.f_da:
            yaw = cyaw_b + float(da)
            sc = self._eval_batch(fcand_x, fcand_y, yaw, lx, ly, self.score_fine)
            idx = int(np.argmax(sc))
            if float(sc[idx]) > best_f:
                best_f = float(sc[idx])
                bx, by, byaw = float(fcand_x[idx]), float(fcand_y[idx]), yaw

        best_sc, best_hit = self._eval_single(bx, by, byaw, lx, ly)
        shift = math.hypot(bx - px, by - py)
        dyaw_deg = abs(math.degrees(wrap_angle(byaw - pyaw)))

        if (
            best_sc >= self.args.min_score
            and best_hit >= self.args.min_hit_pct
            and (best_sc - cur_sc) >= self.args.min_gain
            and (shift >= self.args.min_shift or dyaw_deg >= self.args.min_dyaw_deg)
        ):
            msg = PoseWithCovarianceStamped()
            msg.header.frame_id = 'map'
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.pose.pose.position.x = bx
            msg.pose.pose.position.y = by
            msg.pose.pose.orientation.z = math.sin(byaw * 0.5)
            msg.pose.pose.orientation.w = math.cos(byaw * 0.5)
            cov = [0.0] * 36
            cov[0] = 0.06 ** 2
            cov[7] = 0.06 ** 2
            cov[35] = math.radians(2.5) ** 2
            msg.pose.covariance = cov
            self.pub_init.publish(msg)
            self.last_snap_ts = now
            self.get_logger().info(
                f'SNAP shift=({bx-px:+.3f},{by-py:+.3f}m,{math.degrees(wrap_angle(byaw-pyaw)):+.1f}deg) '
                f'score {cur_sc:.3f}({cur_hit:.0f}%) -> {best_sc:.3f}({best_hit:.0f}%)'
            )


def main():
    parser = argparse.ArgumentParser(description='Continuous local scan-to-map snapper for AMCL')
    parser.add_argument('--scan-topic', default='/scan_slam')
    parser.add_argument('--min-range', type=float, default=0.15)
    parser.add_argument('--max-range', type=float, default=3.8)
    parser.add_argument('--hz', type=float, default=2.5)
    parser.add_argument('--search-xy', type=float, default=0.50)
    parser.add_argument('--search-deg', type=float, default=15.0)
    parser.add_argument('--min-score', type=float, default=0.78)
    parser.add_argument('--min-hit-pct', type=float, default=82.0)
    parser.add_argument('--min-gain', type=float, default=0.03)
    parser.add_argument('--min-shift', type=float, default=0.035)
    parser.add_argument('--min-dyaw-deg', type=float, default=2.5)
    parser.add_argument('--cooldown', type=float, default=0.8)
    args = parser.parse_args()

    rclpy.init()
    node = ScanToMapSnapNode(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
