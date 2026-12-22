#!/usr/bin/env python3
"""VoxGuard v5.0 ROS 2 Wrapper for IMU + Wheel-Odom + 2D LiDAR Localization.

All pure mathematical & optimization logic resides in `localization.scan_matcher_v5`
(zero rclpy imports) and all tunable parameters live in `config/localizer_v5.yaml`.

Supports:
- Normal localization daemon mode (25 Hz TF in `internal_odom_plus_map` / `map_to_odom` /
  `map_to_base_link`, 15 Hz `/voxguard/pose_2d` & `/voxguard/localizer_diag`, `/amcl_pose`,
  and `/tmp/imu_localizer_req.json` instant relocalization IPC).
- `--readonly-diag-seconds <N>`: Strict read-only static sensor benchmark mode (zero `/tf`
  publishing, zero topic/file contention, optional `--map-yaml` fallback if `/map` is offline).
"""

from __future__ import annotations

import os

# v5.0.1: Enforce single-threaded BLAS/OpenMP before importing NumPy/OpenCV to prevent thread contention
for _blas_var in (
    "OMP_NUM_THREADS",
    "OPENBLAS_NUM_THREADS",
    "MKL_NUM_THREADS",
    "NUMEXPR_NUM_THREADS",
    "VECLIB_MAXIMUM_THREADS",
):
    os.environ.setdefault(_blas_var, "1")

import argparse
import json
import math
from pathlib import Path
import sys
import time
from typing import Any

import cv2
try:
    cv2.setNumThreads(1)
except Exception:
    pass
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Pose2D, PoseWithCovarianceStamped, TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String
import tf2_ros
import yaml

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from localization.scan_matcher_v5 import LocalizerCoreV5, load_config_v5, wrap_angle  # noqa: E402

DEFAULT_YAML_PATH = REPO_ROOT / "config" / "localizer_v5.yaml"
REQ_PATH = "/tmp/imu_localizer_req.json"
RESP_PATH = "/tmp/imu_localizer_resp.json"
STATUS_PATH = "/tmp/imu_localizer_status.json"


def _atomic_write_json(path: str, payload: dict[str, Any]) -> None:
    tmp = f"{path}.tmp.{os.getpid()}"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(payload, f, ensure_ascii=False)
    os.replace(tmp, path)


def _load_map_yaml_offline(yaml_path: str | Path) -> tuple[np.ndarray, float, float, float]:
    yp = Path(yaml_path)
    meta = yaml.safe_load(yp.read_text(encoding="utf-8"))
    img_rel = Path(meta["image"])
    img_path = img_rel if img_rel.is_absolute() else (yp.parent / img_rel)
    img = cv2.imread(str(img_path), cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise FileNotFoundError(f"Cannot read map image: {img_path}")
    # ROS map_server convention: row 0 in image is top (+Y), flipud -> row 0 is origin_y
    img_flip = np.flipud(img)
    negate = int(meta.get("negate", 0))
    occ_th = float(meta.get("occupied_thresh", 0.65))
    free_th = float(meta.get("free_thresh", 0.196))
    if negate:
        p = img_flip.astype(np.float32) / 255.0
    else:
        p = (255.0 - img_flip.astype(np.float32)) / 255.0
    grid = np.full(img_flip.shape, -1, dtype=np.int16)
    grid[p > occ_th] = 100
    grid[p < free_th] = 0
    res = float(meta["resolution"])
    origin = meta.get("origin", [0.0, 0.0, 0.0])
    return grid, res, float(origin[0]), float(origin[1])


class ImuScanLocalizerNodeV5(Node):
    def __init__(self, args: argparse.Namespace, cfg: dict[str, Any]):
        node_name = "imu_scan_localizer_readonly_diag" if args.readonly_diag_seconds > 0 else "imu_scan_localizer"
        super().__init__(node_name)
        self.args = args
        self.cfg = cfg
        self.readonly = float(args.readonly_diag_seconds) > 0.0
        self.core = LocalizerCoreV5(cfg)

        self._last_scan_msg: LaserScan | None = None
        self._last_scan_stamp_mono = 0.0
        self._handled_req_id: str | None = None
        self._last_status_wall = 0.0
        self._log_cnt = 0

        # Readonly benchmark accumulators
        self.diag_imu_raw_z: list[float] = []
        self.diag_bias_z: list[float] = []
        self.diag_wheel_v: list[float] = []
        self.diag_wheel_lags_ms: list[float] = []
        self.diag_solve_ms: list[float] = []
        self.diag_hit_rates: list[float] = []
        self.diag_north_pen: list[float] = []
        self.diag_scores: list[float] = []

        if args.map_yaml:
            try:
                grid, res, ox, oy = _load_map_yaml_offline(args.map_yaml)
                self.core.set_map(grid, res, ox, oy)
                self.get_logger().info(
                    f"Loaded offline map YAML {args.map_yaml}: {grid.shape[1]}x{grid.shape[0]} @ {res:.3f}m"
                )
            except Exception as exc:
                self.get_logger().warning(f"Offline map load failed ({args.map_yaml}): {exc}")

        topics = cfg["topics"]
        tf_cfg = cfg["tf"]
        self.tf_mode = str(tf_cfg.get("tf_mode", "internal_odom_plus_map"))
        self.map_frame = str(tf_cfg.get("map_frame", "map"))
        self.odom_frame = str(tf_cfg.get("odom_frame", "odom"))
        self.base_frame = str(tf_cfg.get("base_frame", "base_link"))

        qos_map = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        qos_sensor = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)

        self.create_subscription(OccupancyGrid, topics["map_topic"], self._on_map, qos_map)
        self.create_subscription(LaserScan, topics["scan_topic"], self._on_scan, qos_sensor)
        self.create_subscription(Imu, topics["imu_topic"], self._on_imu, 50)
        self.create_subscription(Odometry, topics["wheel_odom_topic"], self._on_wheel_odom, qos_sensor)
        self.create_subscription(Twist, topics["cmd_vel_topic"], self._on_cmd_vel_readonly, 10)

        if not self.readonly:
            self.create_subscription(
                PoseWithCovarianceStamped, topics["initialpose_topic"], self._on_initialpose, 10
            )
            self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)
            self.pub_amcl = self.create_publisher(PoseWithCovarianceStamped, topics["amcl_pose_topic"], 10)
            self.pub_pose2d = self.create_publisher(Pose2D, topics["pose_2d_topic"], 10)
            self.pub_diag = self.create_publisher(String, topics["diag_topic"], 10)

            tf_hz = max(5.0, float(tf_cfg.get("tf_publish_hz", 25.0)))
            diag_hz = max(2.0, float(tf_cfg.get("diag_publish_hz", 15.0)))
            self.create_timer(1.0 / tf_hz, self._tick_tf_and_ipc)
            self.create_timer(1.0 / diag_hz, self._tick_diag)

        self.get_logger().info(
            f"ImuScanLocalizer v5.0 started (readonly={self.readonly}, tf_mode={self.tf_mode}, "
            f"scan={topics['scan_topic']}, imu={topics['imu_topic']}, wheel={topics['wheel_odom_topic']}, "
            f"gyro_scale_z={cfg['imu']['gyro_scale_z']}, off_x={cfg['extrinsics']['laser_offset_x']})"
        )

    def _stamp_to_mono(self, stamp) -> tuple[float, float]:
        """Convert ROS header.stamp to unified CLOCK_MONOTONIC seconds; returns (t_mono, lag_ms)."""
        now_mono = time.monotonic()
        t_ros = float(stamp.sec) + float(stamp.nanosec) * 1e-9
        if t_ros <= 0.0:
            return now_mono, 0.0
        now_ros = self.get_clock().now().nanoseconds * 1e-9
        age_s = now_ros - t_ros
        age_clamped = max(-0.05, min(0.60, age_s))
        return now_mono - age_clamped, age_s * 1000.0

    def _on_map(self, msg: OccupancyGrid) -> None:
        w, h = int(msg.info.width), int(msg.info.height)
        if w <= 0 or h <= 0:
            return
        res = float(msg.info.resolution)
        ox = float(msg.info.origin.position.x)
        oy = float(msg.info.origin.position.y)
        grid = np.asarray(msg.data, dtype=np.int16).reshape((h, w))
        self.core.set_map(grid, res, ox, oy)
        self.get_logger().info(f"v5.0 distance & gradient map ready: {w}x{h} @ {res:.3f}m")

    def _on_initialpose(self, msg: PoseWithCovarianceStamped) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.core.set_pose(float(p.x), float(p.y), float(yaw), reset_votes=True)
        self.get_logger().info(f"InitialPose override -> ({self.core.x:.3f}, {self.core.y:.3f}, {math.degrees(self.core.yaw):.1f}deg)")
        if not self.readonly:
            self._broadcast_tf_and_amcl()

    def _on_wheel_odom(self, msg: Odometry) -> None:
        t_mono, lag_ms = self._stamp_to_mono(msg.header.stamp)
        vx = float(msg.twist.twist.linear.x)
        self.core.update_wheel(t_mono, vx)
        if self.readonly:
            self.diag_wheel_v.append(vx)
            self.diag_wheel_lags_ms.append(lag_ms)

    def _on_cmd_vel_readonly(self, msg: Twist) -> None:
        self.core.update_cmd_vel(time.monotonic(), float(msg.angular.z))

    def _on_imu(self, msg: Imu) -> None:
        t_mono, _ = self._stamp_to_mono(msg.header.stamp)
        raw_gz = float(msg.angular_velocity.z)
        ax = float(msg.linear_acceleration.x)
        ay = float(msg.linear_acceleration.y)
        az = float(msg.linear_acceleration.z)
        acc_norm = math.sqrt(ax * ax + ay * ay + az * az)
        self.core.update_imu(t_mono, raw_gz, acc_norm_mps2=acc_norm)
        if self.readonly:
            self.diag_imu_raw_z.append(raw_gz)
            self.diag_bias_z.append(self.core.gyro.bias_z)

    def _on_scan(self, msg: LaserScan) -> None:
        t_mono, _ = self._stamp_to_mono(msg.header.stamp)
        self._last_scan_msg = msg
        self._last_scan_stamp_mono = t_mono
        res = self.core.process_scan(
            ranges=msg.ranges,
            angle_min=float(msg.angle_min),
            angle_increment=float(msg.angle_increment),
            t_stamp=t_mono,
            scan_time=float(msg.scan_time),
            time_increment=float(msg.time_increment),
        )
        if self.readonly:
            if res.state != "NO_MAP":
                self.diag_solve_ms.append(res.solve_ms)
                self.diag_hit_rates.append(res.hit_rate)
                self.diag_north_pen.append(res.north_penetration_ratio)
                self.diag_scores.append(res.score)
            return

        if res.pose_ready:
            self._broadcast_tf_and_amcl()
        self._log_cnt += 1
        if self._log_cnt % 30 == 1 or res.stage >= 2 or res.ambiguous_flag:
            self.get_logger().info(
                f"V5[{res.state}|S{res.stage}] x={res.x:.3f} y={res.y:.3f} yaw={math.degrees(res.yaw):.1f}deg "
                f"sc={res.score:.3f} hit={res.hit_rate*100:.0f}% lam={res.lambda_ratio:.2f} "
                f"margin={res.peak_margin:.3f} dt={res.solve_ms:.1f}ms bias={res.gyro_bias_z:.4f}"
            )

    def _check_relocalize_ipc(self) -> None:
        if self.readonly or not os.path.exists(REQ_PATH):
            return
        try:
            with open(REQ_PATH, "r", encoding="utf-8") as f:
                req = json.load(f)
        except Exception:
            return
        req_id = req.get("req_id")
        if not req_id or req_id == self._handled_req_id:
            return
        self._handled_req_id = req_id

        if self._last_scan_msg is None or (time.monotonic() - self._last_scan_stamp_mono) > 2.5:
            out = {"ok": False, "error": "雷达扫描尚未就绪", "req_id": req_id, "ts": time.time()}
        else:
            near_x = req.get("near_x")
            near_y = req.get("near_y")
            # Explicit web/service relocalization: allow 360 search when global_360=True or near_x/y omitted,
            # or when user clicks map pin (`📌 点图校准车位` passes near_x/y and expects 360 heading snap within +-1.2m)
            g360 = bool(req.get("global_360", True))
            out = self.core.relocalize(
                ranges=np.asarray(self._last_scan_msg.ranges, dtype=np.float32),
                angle_min=float(self._last_scan_msg.angle_min),
                angle_increment=float(self._last_scan_msg.angle_increment),
                t_stamp=self._last_scan_stamp_mono,
                near_x=near_x,
                near_y=near_y,
                radius_m=float(req.get("radius_m", 1.2)),
                global_360=g360,
                force_commit=bool(req.get("force_commit", near_x is not None and near_y is not None)),
            )
            out["req_id"] = req_id
            out["ts"] = time.time()
            if out.get("ok"):
                self._broadcast_tf_and_amcl()
        try:
            _atomic_write_json(RESP_PATH, out)
        except Exception as exc:
            self.get_logger().warning(f"write relocalize resp failed: {exc}")

    def _make_tf(self, stamp, parent: str, child: str, pose: tuple[float, float, float]) -> TransformStamped:
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = parent
        t.child_frame_id = child
        t.transform.translation.x = float(pose[0])
        t.transform.translation.y = float(pose[1])
        t.transform.translation.z = 0.0
        t.transform.rotation.z = math.sin(pose[2] * 0.5)
        t.transform.rotation.w = math.cos(pose[2] * 0.5)
        return t

    def _broadcast_tf_and_amcl(self) -> None:
        if self.readonly or not self.core.pose_ready:
            return
        stamp = self.get_clock().now().to_msg()
        tfs = self.core.get_tf_transforms()
        if self.tf_mode == "map_to_odom":
            self.tf_broadcaster.sendTransform(
                self._make_tf(stamp, self.map_frame, self.odom_frame, tfs["map_to_odom"])
            )
        elif self.tf_mode == "map_to_base_link":
            self.tf_broadcaster.sendTransform(
                self._make_tf(stamp, self.map_frame, self.base_frame, tfs["map_to_base_link"])
            )
        else:
            # Default "internal_odom_plus_map": complete map -> odom -> base_link chain
            self.tf_broadcaster.sendTransform(
                [
                    self._make_tf(stamp, self.map_frame, self.odom_frame, tfs["map_to_odom"]),
                    self._make_tf(stamp, self.odom_frame, self.base_frame, tfs["odom_to_base_link"]),
                ]
            )

        mb = tfs["map_to_base_link"]
        p = PoseWithCovarianceStamped()
        p.header.stamp = stamp
        p.header.frame_id = self.map_frame
        p.pose.pose.position.x = float(mb[0])
        p.pose.pose.position.y = float(mb[1])
        p.pose.pose.orientation.z = math.sin(mb[2] * 0.5)
        p.pose.pose.orientation.w = math.cos(mb[2] * 0.5)
        p.pose.covariance[0] = 0.001
        p.pose.covariance[7] = 0.001
        p.pose.covariance[35] = 0.001
        self.pub_amcl.publish(p)

    def _tick_tf_and_ipc(self) -> None:
        self._check_relocalize_ipc()
        if self.core.pose_ready:
            self._broadcast_tf_and_amcl()

        now_wall = time.time()
        if now_wall - self._last_status_wall >= 0.5:
            self._last_status_wall = now_wall
            r = self.core.last_result
            tfs = self.core.get_tf_transforms()
            mb = tfs["map_to_base_link"]
            try:
                _atomic_write_json(
                    STATUS_PATH,
                    {
                        "ts": now_wall,
                        "version": "5.0.1",
                        "state": r.state,
                        "pose_ready": self.core.pose_ready,
                        "map_ready": self.core.map_field is not None,
                        "x": round(mb[0], 4),
                        "y": round(mb[1], 4),
                        "yaw_deg": round(math.degrees(mb[2]), 1),
                        "hit10": round(r.hit_rate * 100.0, 1),
                        "med_cm": round(r.med_cm, 1),
                        "dt_ms": round(r.solve_ms, 1),
                        "imu_ok": (self.core.odom.last_imu_t is not None)
                        and ((time.monotonic() - self.core.odom.last_imu_t) < 0.5)
                        and (not r.imu_frozen),
                        "imu_frozen": bool(r.imu_frozen),
                        "cv_vx_mps": round(r.cv_vx_mps, 4),
                        "wheel_stale": r.wheel_stale,
                    },
                )
            except Exception:
                pass

    def _tick_diag(self) -> None:
        if self.readonly:
            return
        tfs = self.core.get_tf_transforms()
        mb = tfs["map_to_base_link"]
        if self.core.pose_ready:
            p2 = Pose2D()
            p2.x = float(mb[0])
            p2.y = float(mb[1])
            p2.theta = float(wrap_angle(mb[2]))
            self.pub_pose2d.publish(p2)

        r = self.core.last_result
        now_m = time.monotonic()
        payload = {
            "state": r.state,
            "pose_ready": self.core.pose_ready,
            "x": round(mb[0], 4),
            "y": round(mb[1], 4),
            "yaw_deg": round(math.degrees(mb[2]), 2),
            "hit_rate": round(r.hit_rate, 4),
            "north_penetration_ratio": round(r.north_penetration_ratio, 4),
            "lambda_ratio": round(r.lambda_ratio, 4),
            "peak_margin": round(r.peak_margin, 4),
            "slip_flag": bool(r.slip_flag),
            "degenerate_flag": bool(r.degenerate_flag),
            "wheel_stale": bool(r.wheel_stale),
            "imu_frozen": bool(r.imu_frozen),
            "cv_vx_mps": round(r.cv_vx_mps, 4),
            "solve_ms": round(r.solve_ms, 2),
            "wheel_age_ms": round(self.core.odom.wheel_age_ms(now_m), 1),
            "gyro_bias_z": round(self.core.gyro.bias_z, 6),
            "deskew_enabled": bool(self.core.odom.deskew_enabled),
            "tf_mode": self.tf_mode,
        }
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self.pub_diag.publish(msg)


def build_arg_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description="VoxGuard v5.0 2D LiDAR + Wheel + IMU Localizer")
    ap.add_argument("--config", default=str(DEFAULT_YAML_PATH), help="Path to localizer_v5.yaml")
    ap.add_argument("--scan-topic", default=None)
    ap.add_argument("--imu-topic", default=None)
    ap.add_argument("--wheel-odom-topic", default=None)
    ap.add_argument("--min-range", type=float, default=None)
    ap.add_argument("--max-range", type=float, default=None)
    ap.add_argument("--laser-offset-x", type=float, default=None)
    ap.add_argument("--gz-sign", type=float, default=None)
    ap.add_argument("--tf-mode", choices=["internal_odom_plus_map", "map_to_odom", "map_to_base_link"], default=None)
    ap.add_argument("--map-yaml", default=None, help="Optional offline map .yaml path if /map is not active")
    ap.add_argument(
        "--readonly-diag-seconds",
        type=float,
        default=0.0,
        help="Run strictly read-only static sensor benchmark for N seconds (publishes NO /tf or topics)",
    )
    return ap


def main() -> None:
    args = build_arg_parser().parse_args()
    cfg = load_config_v5(args.config)
    if args.scan_topic is not None:
        cfg["topics"]["scan_topic"] = args.scan_topic
    if args.imu_topic is not None:
        cfg["topics"]["imu_topic"] = args.imu_topic
    if args.wheel_odom_topic is not None:
        cfg["topics"]["wheel_odom_topic"] = args.wheel_odom_topic
    if args.min_range is not None:
        cfg["extrinsics"]["min_range_m"] = float(args.min_range)
    if args.max_range is not None:
        cfg["extrinsics"]["max_range_m"] = float(args.max_range)
    if args.laser_offset_x is not None:
        cfg["extrinsics"]["laser_offset_x"] = float(args.laser_offset_x)
    if args.gz_sign is not None:
        cfg["imu"]["gz_sign"] = float(args.gz_sign)
    if args.tf_mode is not None:
        cfg["tf"]["tf_mode"] = args.tf_mode

    rclpy.init()
    node = ImuScanLocalizerNodeV5(args, cfg)
    try:
        if args.readonly_diag_seconds > 0.0:
            t_end = time.monotonic() + float(args.readonly_diag_seconds)
            while rclpy.ok() and time.monotonic() < t_end:
                rclpy.spin_once(node, timeout_sec=0.02)
            steady_ms = node.diag_solve_ms[1:] if len(node.diag_solve_ms) > 1 else node.diag_solve_ms
            report = {
                "duration_s": float(args.readonly_diag_seconds),
                "map_loaded": node.core.map_field is not None,
                "imu_samples": len(node.diag_imu_raw_z),
                "scan_samples": len(node.diag_solve_ms),
                "wheel_samples": len(node.diag_wheel_v),
                "gyro_raw_z_mean": float(np.mean(node.diag_imu_raw_z)) if node.diag_imu_raw_z else None,
                "gyro_raw_z_std": float(np.std(node.diag_imu_raw_z)) if node.diag_imu_raw_z else None,
                "gyro_bias_z_mean": float(np.mean(node.diag_bias_z[-50:])) if node.diag_bias_z else None,
                "gyro_bias_z_std": float(np.std(node.diag_bias_z[-50:])) if node.diag_bias_z else None,
                "gyro_bias_z_final": round(node.core.gyro.bias_z, 6),
                "imu_frozen": bool(node.core.gyro.imu_frozen),
                "wheel_online": len(node.diag_wheel_v) > 0,
                "wheel_v_mean": float(np.mean(node.diag_wheel_v)) if node.diag_wheel_v else None,
                "wheel_lag_ms_mean": float(np.mean(node.diag_wheel_lags_ms)) if node.diag_wheel_lags_ms else None,
                "hit_rate_mean": float(np.mean(node.diag_hit_rates)) if node.diag_hit_rates else None,
                "north_penetration_ratio_mean": float(np.mean(node.diag_north_pen)) if node.diag_north_pen else None,
                "cold_init_ms": round(float(node.diag_solve_ms[0]), 2) if node.diag_solve_ms else None,
                "solve_ms_mean": round(float(np.mean(steady_ms)), 2) if steady_ms else None,
                "solve_ms_p95": round(float(np.percentile(steady_ms, 95)), 2) if steady_ms else None,
            }
            print("READONLY_DIAG_JSON=" + json.dumps(report, ensure_ascii=False))
        else:
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
