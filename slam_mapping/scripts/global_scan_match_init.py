#!/usr/bin/env python3
"""360-degree Correlative Scan Matching global initial-pose solver for AMCL."""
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


def build_likelihood_field(occ_grid: OccupancyGrid, sigma_m: float):
    w = occ_grid.info.width
    h = occ_grid.info.height
    res = occ_grid.info.resolution
    ox = occ_grid.info.origin.position.x
    oy = occ_grid.info.origin.position.y
    data = np.asarray(occ_grid.data, dtype=np.int16).reshape((h, w))

    # Occupied cells = 0 for distanceTransform (distance to nearest 0 pixel)
    non_occ = np.where(data >= 65, 0, 255).astype(np.uint8)
    dist_m = cv2.distanceTransform(non_occ, cv2.DIST_L2, 5).astype(np.float32) * float(res)
    score_grid = np.exp(-0.5 * (dist_m / float(sigma_m)) ** 2).astype(np.float32)
    return data, dist_m, score_grid, w, h, res, ox, oy


def extract_scan_xy(scan: LaserScan, min_range: float, max_range: float):
    ranges = np.asarray(scan.ranges, dtype=np.float32)
    angles = scan.angle_min + np.arange(len(ranges), dtype=np.float32) * scan.angle_increment
    valid = np.isfinite(ranges) & (ranges >= min_range) & (ranges <= max_range)
    r = ranges[valid]
    a = angles[valid]
    return r * np.cos(a), r * np.sin(a)


def evaluate_candidates(cand_x, cand_y, yaw, lx, ly, score_grid, w, h, res, ox, oy):
    c = math.cos(yaw)
    s = math.sin(yaw)
    rx = c * lx - s * ly
    ry = s * lx + c * ly
    # (N_cand, N_beams)
    gx = np.rint((cand_x[:, None] + rx[None, :] - ox) / res).astype(np.int32)
    gy = np.rint((cand_y[:, None] + ry[None, :] - oy) / res).astype(np.int32)
    inb = (gx >= 0) & (gx < w) & (gy >= 0) & (gy < h)
    gx_c = np.clip(gx, 0, w - 1)
    gy_c = np.clip(gy, 0, h - 1)
    vals = np.where(inb, score_grid[gy_c, gx_c], 0.0)
    return vals.mean(axis=1)


def main():
    parser = argparse.ArgumentParser(description='360-deg global scan matching -> /initialpose')
    parser.add_argument('--scan-topic', default='/scan_slam')
    parser.add_argument('--min-range', type=float, default=0.15)
    parser.add_argument('--max-range', type=float, default=3.8)
    parser.add_argument('--coarse-stride', type=int, default=2)
    parser.add_argument('--angle-step-deg', type=float, default=5.0)
    parser.add_argument('--dry-run', action='store_true')
    parser.add_argument('--timeout', type=float, default=6.0)
    args = parser.parse_args()

    t_start = time.time()
    rclpy.init()
    node = Node('global_scan_match_init')

    state = {'map': None, 'scan': None}
    qos_map = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
    qos_scan = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)

    node.create_subscription(OccupancyGrid, '/map', lambda m: state.__setitem__('map', m), qos_map)
    node.create_subscription(LaserScan, args.scan_topic, lambda s: state.__setitem__('scan', s), qos_scan)
    pub_init = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

    t0 = time.time()
    while time.time() - t0 < args.timeout and (state['map'] is None or state['scan'] is None):
        rclpy.spin_once(node, timeout_sec=0.05)

    if state['map'] is None or state['scan'] is None:
        print(f'[ERROR] Timeout waiting for topics: map={state["map"] is not None}, scan={state["scan"] is not None}')
        node.destroy_node()
        rclpy.shutdown()
        raise SystemExit(1)

    lx_all, ly_all = extract_scan_xy(state['scan'], args.min_range, args.max_range)
    if len(lx_all) < 20:
        print(f'[ERROR] Too few valid scan points ({len(lx_all)}) within [{args.min_range}, {args.max_range}]m')
        node.destroy_node()
        rclpy.shutdown()
        raise SystemExit(1)

    # Coarse stage
    data, dist_m, score_coarse, w, h, res, ox, oy = build_likelihood_field(state['map'], sigma_m=0.12)
    free_ys, free_xs = np.where(data == 0)
    mask_stride = ((free_xs % args.coarse_stride) == 0) & ((free_ys % args.coarse_stride) == 0)
    cx = ox + free_xs[mask_stride].astype(np.float32) * res
    cy = oy + free_ys[mask_stride].astype(np.float32) * res

    # Subsample beams for coarse speed
    step_b = max(1, len(lx_all) // 90)
    lx_c = lx_all[::step_b]
    ly_c = ly_all[::step_b]

    n_angles = int(round(360.0 / args.angle_step_deg))
    peaks = []
    for k in range(n_angles):
        yaw = math.radians(-180.0 + k * args.angle_step_deg)
        sc = evaluate_candidates(cx, cy, yaw, lx_c, ly_c, score_coarse, w, h, res, ox, oy)
        idx = int(np.argmax(sc))
        peaks.append((float(sc[idx]), float(cx[idx]), float(cy[idx]), yaw))

    peaks.sort(key=lambda t: t[0], reverse=True)
    # Pick top 6 distinct coarse peaks
    seeds = []
    for sc, x, y, yaw in peaks:
        if all((math.hypot(x - sx, y - sy) > 0.35 or abs(math.atan2(math.sin(yaw - syaw), math.cos(yaw - syaw))) > 0.35)
               for _, sx, sy, syaw in seeds):
            seeds.append((sc, x, y, yaw))
        if len(seeds) >= 6:
            break

    # Fine stage with tighter sigma and all beams
    _, _, score_fine, _, _, _, _, _ = build_likelihood_field(state['map'], sigma_m=0.06)
    refined = []
    dx_grid = np.linspace(-0.15, 0.15, 13, dtype=np.float32)
    dy_grid = np.linspace(-0.15, 0.15, 13, dtype=np.float32)
    gxx, gyy = np.meshgrid(dx_grid, dy_grid)
    dxf = gxx.ravel()
    dyf = gyy.ravel()

    for _, sx, sy, syaw in seeds:
        best_s = -1.0
        best_pose = (sx, sy, syaw)
        cand_x = sx + dxf
        cand_y = sy + dyf
        for da_deg in np.linspace(-6.0, 6.0, 25):
            yaw = syaw + math.radians(float(da_deg))
            sc = evaluate_candidates(cand_x, cand_y, yaw, lx_all, ly_all, score_fine, w, h, res, ox, oy)
            idx = int(np.argmax(sc))
            if float(sc[idx]) > best_s:
                best_s = float(sc[idx])
                best_pose = (float(cand_x[idx]), float(cand_y[idx]), yaw)
        # Compute hit rate within 0.10m
        bx, by, byaw = best_pose
        c, s = math.cos(byaw), math.sin(byaw)
        gx = np.rint((bx + c * lx_all - s * ly_all - ox) / res).astype(np.int32)
        gy = np.rint((by + s * lx_all + c * ly_all - oy) / res).astype(np.int32)
        inb = (gx >= 0) & (gx < w) & (gy >= 0) & (gy < h)
        d = np.where(inb, dist_m[np.clip(gy, 0, h - 1), np.clip(gx, 0, w - 1)], 9.9)
        hit10 = float(np.mean(d <= 0.10)) * 100.0
        med_cm = float(np.median(d)) * 100.0
        refined.append((best_s, hit10, med_cm, bx, by, byaw))

    refined.sort(key=lambda t: t[0], reverse=True)
    elapsed = time.time() - t_start
    print(f'[MATCH] beams={len(lx_all)} (<= {args.max_range}m), free_cells={len(cx)}, elapsed={elapsed:.2f}s')
    for i, (sc, hit10, med_cm, bx, by, byaw) in enumerate(refined[:3], 1):
        print(f'  Top{i}: score={sc:.3f} hit<=10cm={hit10:.1f}% med_err={med_cm:.1f}cm  x={bx:.3f} y={by:.3f} yaw={math.degrees(byaw):.1f}deg')

    best_s, hit10, med_cm, bx, by, byaw = refined[0]
    if not args.dry_run:
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.pose.pose.position.x = bx
        msg.pose.pose.position.y = by
        msg.pose.pose.orientation.z = math.sin(byaw * 0.5)
        msg.pose.pose.orientation.w = math.cos(byaw * 0.5)
        cov = [0.0] * 36
        cov[0] = 0.12 ** 2
        cov[7] = 0.12 ** 2
        cov[35] = math.radians(6.0) ** 2
        msg.pose.covariance = cov
        for _ in range(3):
            pub_init.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.05)
            time.sleep(0.08)
        print(f'[PUBLISHED] /initialpose -> x={bx:.3f}, y={by:.3f}, yaw={math.degrees(byaw):.1f}deg')

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
