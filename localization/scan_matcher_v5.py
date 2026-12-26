#!/usr/bin/env python3
"""VoxGuard Localization v5.0 Pure-NumPy Mathematical & Optimization Core.

STRICT RULE: Do NOT import rclpy or any ROS 2 packages in this module.

Implements:
1. Gyroscope Z-axis scale calibration (gyro_scale_z = 0.9815) & strictly-stationary bias EMA.
2. Wheel encoder + 50 Hz IMU RK2 midpoint pre-integration, graceful degradation on wheel timeout,
   and 100 ms per-ray motion deskewing (compatible with positive/negative angle_increment and
   start-stamped or end-stamped LaserScan headers).
3. Exact LiDAR lever-arm & angular extrinsic compensation (laser_offset_x = -0.10 m) in deskew,
   projection, and analytical Gauss-Newton Jacobians.
4. Anisotropic body-frame prediction covariance P_pred rotated to map frame, slip detection &
   adaptive covariance/window inflation, IRLS Levenberg-Marquardt MAP solver on bilinearly
   interpolated float32 distance field, and explicit flat-wall degeneracy projection.
5. Isolated (<3-pt) clutter rejection, 16-sector quota balancing, asymmetric free-space vs
   wall-penetration scoring, manual ignore_penetration_rects, and online penetration mask.
6. Anti-180-deg symmetry jump protection: hard-locked heading windows in Stages 1-3, bimodal
   peak-margin gating (-> AMBIGUOUS), and multi-frame jump voting (3-5 consecutive frames).
"""

from __future__ import annotations

import logging

import os

# v5.0.1: Enforce single-threaded BLAS/OpenMP to eliminate multi-core contention spikes on Jetson Orin
for _blas_var in (
    "OMP_NUM_THREADS",
    "OPENBLAS_NUM_THREADS",
    "MKL_NUM_THREADS",
    "NUMEXPR_NUM_THREADS",
    "VECLIB_MAXIMUM_THREADS",
):
    os.environ.setdefault(_blas_var, "1")

from collections import deque
from copy import deepcopy
from dataclasses import dataclass, field
import math
from pathlib import Path
import time
from typing import Any, Sequence

import numpy as np

try:
    import cv2  # type: ignore
    try:
        cv2.setNumThreads(1)
    except Exception:
        pass
except ImportError:
    cv2 = None

try:
    import yaml  # type: ignore
except ImportError:
    yaml = None


DEFAULT_CONFIG: dict[str, Any] = {
    "topics": {
        "map_topic": "/map",
        "scan_topic": "/scan",
        "imu_topic": "/imu/data",
        "wheel_odom_topic": "/wheel/odom",
        "cmd_vel_topic": "/cmd_vel",
        "initialpose_topic": "/initialpose",
        "amcl_pose_topic": "/amcl_pose",
        "pose_2d_topic": "/voxguard/pose_2d",
        "diag_topic": "/voxguard/localizer_diag",
    },
    "tf": {
        "tf_mode": "internal_odom_plus_map",
        "tf_publish_hz": 25.0,
        "diag_publish_hz": 15.0,
        "map_frame": "map",
        "odom_frame": "odom",
        "base_frame": "base_link",
    },
    "imu": {
        "gz_sign": 1.0,
        "gyro_scale_z": 0.9815,
        "gyro_bias_init": 0.0,
        "gyro_bias_alpha": 0.015,
        "stationary_v_thresh_mps": 0.01,
        "stationary_w_thresh_radps": 0.03,
        "stationary_hold_s": 0.50,
        "deadband_radps": 0.005,
        "imu_timeout_s": 0.50,
        "imu_frozen_frames": 25,
        "imu_min_acc_norm_mps2": 1.5,
    },
    "wheel_and_deskew": {
        "wheel_scale": 1.0,
        "wheel_ref_to_base_x": 0.0,
        "wheel_timeout_s": 0.25,
        "cv_damped_enabled": True,
        "cv_damping": 0.85,
        "cv_alpha": 0.55,
        "cv_max_speed_mps": 1.50,
        "odom_buffer_duration_s": 0.65,
        "deskew_enabled": True,
        "scan_stamp_is_end": False,
        "fallback_scan_time_s": 0.10,
    },
    "extrinsics": {
        "laser_offset_x": -0.10,
        "laser_offset_y": 0.0,
        "laser_yaw_offset_rad": 0.0,
        "min_range_m": 0.26,
        "max_range_m": 7.50,
    },
    "map_solver": {
        "sigma_hit_coarse_m": 0.10,
        "sigma_hit_m": 0.055,
        "floor_val": 0.25,
        "free_space_min_wall_dist_m": 0.08,
        "prior_weight": 0.035,
        "alpha_v": 0.035,
        "alpha_w": 0.025,
        "sigma_long_floor_m": 0.020,
        "sigma_long_stale_m": 0.140,
        "sigma_lat_base_m": 0.012,
        "sigma_lat_turn_gain": 0.080,
        "sigma_lat_stale_m": 0.055,
        "sigma_yaw_imu_rad": 0.028,
        "sigma_yaw_no_imu_rad": 0.350,
        "slip_omega_thresh_radps": 1.15,
        "slip_accel_thresh_mps2": 1.80,
        "slip_cmd_omega_err_radps": 0.55,
        "slip_cov_scale": 2.5,
        "gn_max_iters": 7,
        "gn_damping_init": 1.0e-3,
        "gn_step_tol_m": 5.0e-4,
        "gn_step_tol_rad": 1.0e-3,
        "gn_timeout_ms": 12.0,
        "degeneracy_inlier_factor": 1.67,
        "degeneracy_lambda_ratio_thresh": 0.15,
    },
    "robust_filtering": {
        "num_sectors": 16,
        "max_pts_per_sector": 12,
        "cluster_jump_thresh_m": 0.18,
        "min_cluster_size": 3,
        "penetration_penalty_weight": 0.06,
        "short_ray_penalty_weight": 0.0,
        "ignore_penetration_rects": [],
        "online_penetration_conf_score": 0.72,
        "online_penetration_ratio_thresh": 0.70,
        "online_penetration_min_obs": 8,
        "online_penetration_downweight": 0.15,
    },
    "recovery": {
        "stage1_xy_m": 0.18,
        "stage1_xy_slip_m": 0.30,
        "stage1_xy_step_m": 0.03,
        "stage1_yaw_deg": 10.0,
        "stage1_yaw_frozen_deg": 20.0,
        "stage1_yaw_step_deg": 3.33,
        "max_step_margin_m": 0.12,
        "stage2_trigger_hit_rate": 0.52,
        "stage2_xy_m": 0.55,
        "stage2_xy_step_m": 0.055,
        "stage2_yaw_deg": 15.0,
        "stage2_yaw_frozen_deg": 28.0,
        "stage2_yaw_step_deg": 3.0,
        "stage3_poor_streak": 4,
        "stage3_xy_m": 1.20,
        "stage3_xy_step_m": 0.08,
        "stage3_yaw_deg": 25.0,
        "stage3_yaw_step_deg": 5.0,
        "reject_cv_decay": 0.40,
        "reject_cv_zero_streak": 3,
        "lost_streak_threshold": 10,
        "self_heal_interval_s": 0.90,
        "self_heal_min_hit_rate": 0.65,
        "self_heal_confirm_frames": 2,
        "distinct_peak_dist_m": 0.50,
        "distinct_peak_yaw_deg": 45.0,
        "min_abs_score": 0.68,
        "peak_margin": 0.08,
        "large_jump_dist_m": 0.40,
        "large_jump_yaw_deg": 30.0,
        "jump_vote_frames": 4,
        "jump_match_tol_m": 0.25,
        "jump_match_tol_deg": 18.0,
    },
}


def _deep_update(dst: dict[str, Any], src: dict[str, Any]) -> dict[str, Any]:
    for k, v in src.items():
        if isinstance(v, dict) and isinstance(dst.get(k), dict):
            _deep_update(dst[k], v)
        else:
            dst[k] = deepcopy(v)
    return dst


def load_config_v5(path: str | Path | None = None, overrides: dict[str, Any] | None = None) -> dict[str, Any]:
    cfg = deepcopy(DEFAULT_CONFIG)
    if path is not None:
        p = Path(path)
        if p.is_file() and yaml is not None:
            loaded = yaml.safe_load(p.read_text(encoding="utf-8"))
            if isinstance(loaded, dict):
                _deep_update(cfg, loaded)
    if overrides:
        _deep_update(cfg, overrides)
    return cfg


def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def se2_inv(pose: tuple[float, float, float]) -> tuple[float, float, float]:
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return (-c * x - s * y, s * x - c * y, wrap_angle(-yaw))


def se2_mul(a: tuple[float, float, float], b: tuple[float, float, float]) -> tuple[float, float, float]:
    ax, ay, ayaw = a
    bx, by, byaw = b
    c, s = math.cos(ayaw), math.sin(ayaw)
    return (ax + c * bx - s * by, ay + s * bx + c * by, wrap_angle(ayaw + byaw))


def se2_between(a: tuple[float, float, float], b: tuple[float, float, float]) -> tuple[float, float, float]:
    """Return T_a^{-1} * T_b (pose of b expressed in frame a)."""
    return se2_mul(se2_inv(a), b)


def _edt_1d_sq(f: np.ndarray) -> np.ndarray:
    """Felzenszwalb & Huttenlocher exact 1D squared Euclidean distance transform along axis 0."""
    n = f.shape[0]
    m = f.shape[1]
    d = np.empty_like(f)
    for col in range(m):
        fc = f[:, col]
        v = np.zeros(n, dtype=np.int32)
        z = np.zeros(n + 1, dtype=np.float64)
        k = 0
        v[0] = 0
        z[0] = -1e20
        z[1] = 1e20
        for q in range(1, n):
            s = ((fc[q] + q * q) - (fc[v[k]] + v[k] * v[k])) / (2.0 * (q - v[k]))
            while s <= z[k]:
                k -= 1
                s = ((fc[q] + q * q) - (fc[v[k]] + v[k] * v[k])) / (2.0 * (q - v[k]))
            k += 1
            v[k] = q
            z[k] = s
            z[k + 1] = 1e20
        k = 0
        for q in range(n):
            while z[k + 1] < q:
                k += 1
            dx = q - v[k]
            d[q, col] = dx * dx + fc[v[k]]
    return d


def _exact_edt_2d_fallback(is_occ: np.ndarray) -> np.ndarray:
    """Pure-NumPy/Python exact 2D EDT fallback when OpenCV is unavailable."""
    inf_val = 1e12
    f = np.where(is_occ, 0.0, inf_val).astype(np.float64)
    d1 = _edt_1d_sq(f)
    d2 = _edt_1d_sq(d1.T).T
    return np.sqrt(np.maximum(d2, 0.0)).astype(np.float32)


class GyroCalibrator:
    """Section 3.1: Gyro Z scale correction & strictly-stationary bias estimator."""

    def __init__(self, imu_cfg: dict[str, Any]):
        self.cfg = imu_cfg
        self.gz_sign = float(imu_cfg.get("gz_sign", 1.0))
        self.scale_z = float(imu_cfg.get("gyro_scale_z", 0.9815))
        self.bias_z = float(imu_cfg.get("gyro_bias_init", 0.0))
        self.alpha = float(imu_cfg.get("gyro_bias_alpha", 0.015))
        self.v_thresh = float(imu_cfg.get("stationary_v_thresh_mps", 0.01))
        self.w_thresh = float(imu_cfg.get("stationary_w_thresh_radps", 0.03))
        self.hold_s = float(imu_cfg.get("stationary_hold_s", 0.50))
        self.deadband = float(imu_cfg.get("deadband_radps", 0.005))
        self.frozen_thresh = max(5, int(imu_cfg.get("imu_frozen_frames", 25)))
        self.min_acc_norm = float(imu_cfg.get("imu_min_acc_norm_mps2", 1.5))
        self._stat_since: float | None = None
        self.is_stationary = False
        self._prev_raw: float | None = None
        self._zero_streak = 0
        self.imu_frozen = False

    def step(
        self,
        t_mono: float,
        omega_raw_z: float,
        v_mps: float = 0.0,
        wheel_fresh: bool = False,
        acc_norm_mps2: float | None = None,
    ) -> float:
        raw = float(omega_raw_z) * self.gz_sign
        if not math.isfinite(raw):
            return 0.0

        # v5.0.1: Detect frozen / uninitialized IMU (e.g. C63A I:0 all-zero stream or stuck register)
        acc_dead = (acc_norm_mps2 is not None) and math.isfinite(acc_norm_mps2) and (acc_norm_mps2 < self.min_acc_norm)
        exact_stuck = abs(raw) < 1e-9 and (self._prev_raw is not None and abs(raw - self._prev_raw) < 1e-9)
        self._prev_raw = raw
        if acc_dead:
            self._zero_streak = self.frozen_thresh
        elif exact_stuck:
            self._zero_streak += 1
        else:
            self._zero_streak = 0
        self.imu_frozen = self._zero_streak >= self.frozen_thresh

        if self.imu_frozen:
            # Pause bias updates so fake 0.000 does not corrupt learned bias_z
            self._stat_since = None
            self.is_stationary = False
            return 0.0

        v_ok = (abs(v_mps) < self.v_thresh) if wheel_fresh else (abs(v_mps) < self.v_thresh)
        w_ok = abs(raw - self.bias_z) < self.w_thresh
        if v_ok and w_ok:
            if self._stat_since is None:
                self._stat_since = t_mono
            if (t_mono - self._stat_since) >= self.hold_s:
                self.is_stationary = True
                self.bias_z = (1.0 - self.alpha) * self.bias_z + self.alpha * raw
            else:
                self.is_stationary = False
        else:
            self._stat_since = None
            self.is_stationary = False

        diff = raw - self.bias_z
        if self.is_stationary and abs(diff) < self.deadband:
            diff = 0.0
        return self.scale_z * diff


class OdomPreintegrator:
    """Section 3.2: RK2 midpoint wheel+IMU pre-integration + 0.5s ring buffer + 100ms ray deskew."""

    def __init__(self, wd_cfg: dict[str, Any], ext_cfg: dict[str, Any]):
        self.wheel_scale = float(wd_cfg.get("wheel_scale", 1.0))
        self.wheel_ref_to_base_x = float(wd_cfg.get("wheel_ref_to_base_x", 0.0))
        self.wheel_timeout_s = float(wd_cfg.get("wheel_timeout_s", 0.25))
        self.buf_dur_s = max(0.55, float(wd_cfg.get("odom_buffer_duration_s", 0.65)))
        self.deskew_enabled = bool(wd_cfg.get("deskew_enabled", True))
        self.scan_stamp_is_end = bool(wd_cfg.get("scan_stamp_is_end", False))
        self.fallback_scan_time_s = float(wd_cfg.get("fallback_scan_time_s", 0.10))

        self.ox_l = float(ext_cfg.get("laser_offset_x", -0.10))
        self.oy_l = float(ext_cfg.get("laser_offset_y", 0.0))
        self.yaw_l = float(ext_cfg.get("laser_yaw_offset_rad", 0.0))

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.last_t: float | None = None

        self.v_raw = 0.0
        self.v_cal = 0.0
        self.prev_v_cal = 0.0
        self.accel_est = 0.0
        self.last_wheel_t: float | None = None
        self.omega_cal = 0.0
        self.last_imu_t: float | None = None

        # Entries: (t, x, y, yaw_unwrapped, v_cal, omega_cal)
        self._yaw_unwrapped = 0.0
        self.buf: deque[tuple[float, float, float, float, float, float]] = deque()

    def is_wheel_fresh(self, t_now: float) -> bool:
        return (self.last_wheel_t is not None) and ((t_now - self.last_wheel_t) <= self.wheel_timeout_s)

    def wheel_age_ms(self, t_now: float) -> float:
        if self.last_wheel_t is None:
            return -1.0
        return max(0.0, (t_now - self.last_wheel_t) * 1000.0)

    def update_wheel(self, t_mono: float, v_raw_mps: float) -> None:
        if not math.isfinite(v_raw_mps):
            return
        new_v = self.wheel_scale * float(v_raw_mps)
        if self.last_wheel_t is not None:
            dt_w = t_mono - self.last_wheel_t
            if 0.002 <= dt_w <= 0.5:
                self.accel_est = 0.6 * self.accel_est + 0.4 * ((new_v - self.v_cal) / dt_w)
        self.prev_v_cal = self.v_cal
        self.v_raw = float(v_raw_mps)
        self.v_cal = new_v
        self.last_wheel_t = t_mono

    def integrate_imu(self, t_mono: float, omega_cal: float) -> None:
        self.omega_cal = float(omega_cal)
        self.last_imu_t = t_mono
        w_fresh = self.is_wheel_fresh(t_mono)
        v_eff = self.v_cal if w_fresh else 0.0
        if not w_fresh:
            self.accel_est = 0.0

        if self.last_t is not None:
            dt = t_mono - self.last_t
            if 1e-5 <= dt <= 0.30:
                d_yaw = self.omega_cal * dt
                yaw_mid = self.yaw + 0.5 * d_yaw
                # v5.0.1: Rigid-body lateral velocity at base_link induced by rear-axle offset wheel_ref_to_base_x
                v_lat = (self.omega_cal * self.wheel_ref_to_base_x) if w_fresh else 0.0
                cm, sm = math.cos(yaw_mid), math.sin(yaw_mid)
                self.x += (v_eff * cm - v_lat * sm) * dt
                self.y += (v_eff * sm + v_lat * cm) * dt
                self.yaw = wrap_angle(self.yaw + d_yaw)
                self._yaw_unwrapped += d_yaw
        self.last_t = t_mono
        self.buf.append((t_mono, self.x, self.y, self._yaw_unwrapped, v_eff, self.omega_cal))
        cutoff = t_mono - self.buf_dur_s
        while len(self.buf) > 2 and self.buf[0][0] < cutoff:
            self.buf.popleft()

    def pose_at(self, t_query: float) -> tuple[float, float, float]:
        """Interpolate (or slightly extrapolate <= 60ms) odom pose at timestamp t_query."""
        if not self.buf:
            return (self.x, self.y, self.yaw)
        if len(self.buf) == 1:
            _, x0, y0, yw0, v0, w0 = self.buf[0]
            dt = max(-0.06, min(0.06, t_query - self.buf[0][0]))
            ym = yw0 + 0.5 * w0 * dt
            return (x0 + v0 * dt * math.cos(ym), y0 + v0 * dt * math.sin(ym), wrap_angle(yw0 + w0 * dt))

        arr = np.asarray(self.buf, dtype=np.float64)
        ts = arr[:, 0]
        if t_query <= ts[0]:
            dt = max(-0.06, t_query - ts[0])
            ym = arr[0, 3] + 0.5 * arr[0, 5] * dt
            return (
                float(arr[0, 1] + arr[0, 4] * dt * math.cos(ym)),
                float(arr[0, 2] + arr[0, 4] * dt * math.sin(ym)),
                wrap_angle(float(arr[0, 3] + arr[0, 5] * dt)),
            )
        if t_query >= ts[-1]:
            dt = min(0.06, t_query - ts[-1])
            ym = arr[-1, 3] + 0.5 * arr[-1, 5] * dt
            return (
                float(arr[-1, 1] + arr[-1, 4] * dt * math.cos(ym)),
                float(arr[-1, 2] + arr[-1, 4] * dt * math.sin(ym)),
                wrap_angle(float(arr[-1, 3] + arr[-1, 5] * dt)),
            )
        xq = float(np.interp(t_query, ts, arr[:, 1]))
        yq = float(np.interp(t_query, ts, arr[:, 2]))
        yawq = wrap_angle(float(np.interp(t_query, ts, arr[:, 3])))
        return (xq, yq, yawq)

    def project_and_deskew_rays(
        self,
        ranges: np.ndarray,
        valid_indices: np.ndarray,
        angle_min: float,
        angle_increment: float,
        t_stamp: float,
        scan_time: float = 0.0,
        time_increment: float = 0.0,
        n_total_bins: int | None = None,
    ) -> tuple[np.ndarray, np.ndarray, float, tuple[float, float, float]]:
        """Project valid rays to frame-end base_link coordinates with full lever-arm deskewing.

        Returns (bx_end, by_end, t_end, T_odom_end).
        """
        n_bins = int(n_total_bins if n_total_bins is not None else len(ranges))
        st = float(scan_time) if float(scan_time) > 1e-4 else self.fallback_scan_time_s
        if self.scan_stamp_is_end:
            t_end = float(t_stamp)
            t_start = t_end - st
        else:
            t_start = float(t_stamp)
            t_end = t_start + st

        r_v = ranges[valid_indices].astype(np.float64)
        alphas = float(angle_min) + valid_indices.astype(np.float64) * float(angle_increment) + self.yaw_l

        # Instantaneous body-frame hit points (includes lever arm ox_l, oy_l!)
        bx_inst = self.ox_l + r_v * np.cos(alphas)
        by_inst = self.oy_l + r_v * np.sin(alphas)

        t_odom_end = self.pose_at(t_end)
        if (not self.deskew_enabled) or len(self.buf) < 2 or len(r_v) == 0:
            return bx_inst.astype(np.float32), by_inst.astype(np.float32), t_end, t_odom_end

        if abs(float(time_increment)) > 1e-7:
            dt_inc = float(time_increment)
        else:
            dt_inc = st / max(1, n_bins - 1)

        if dt_inc >= 0.0:
            t_rays = np.clip(t_start + valid_indices.astype(np.float64) * dt_inc, t_start, t_end)
        else:
            t_rays = np.clip(t_end + valid_indices.astype(np.float64) * dt_inc, t_start, t_end)

        arr = np.asarray(self.buf, dtype=np.float64)
        ts = arr[:, 0]
        xs_k = np.interp(t_rays, ts, arr[:, 1])
        ys_k = np.interp(t_rays, ts, arr[:, 2])
        yaws_k = np.interp(t_rays, ts, arr[:, 3])

        # Handle slight positive extrapolation past last IMU sample (<= 60 ms)
        over = np.clip(t_rays - ts[-1], 0.0, 0.06)
        if np.any(over > 0.0):
            v_last, w_last = arr[-1, 4], arr[-1, 5]
            ym_over = arr[-1, 3] + 0.5 * w_last * over
            mask_o = over > 0.0
            xs_k = np.where(mask_o, arr[-1, 1] + v_last * over * np.cos(ym_over), xs_k)
            ys_k = np.where(mask_o, arr[-1, 2] + v_last * over * np.sin(ym_over), ys_k)
            yaws_k = np.where(mask_o, arr[-1, 3] + w_last * over, yaws_k)

        ck = np.cos(yaws_k)
        sk = np.sin(yaws_k)
        # Hit point in odom frame at instant t_k
        ox_hit = xs_k + ck * bx_inst - sk * by_inst
        oy_hit = ys_k + sk * bx_inst + ck * by_inst

        # Transform back into frame-end base_link pose T_odom_end
        xe, ye, yawe = t_odom_end
        ce, se = math.cos(yawe), math.sin(yawe)
        dx_o = ox_hit - xe
        dy_o = oy_hit - ye
        bx_end = ce * dx_o + se * dy_o
        by_end = -se * dx_o + ce * dy_o
        return bx_end.astype(np.float32), by_end.astype(np.float32), t_end, t_odom_end


class MapFieldV5:
    """Precomputed float32 Euclidean distance field, spatial gradients, and online penetration mask."""

    def __init__(
        self,
        occ_grid: np.ndarray,
        resolution: float,
        origin_x: float,
        origin_y: float,
        cfg: dict[str, Any],
    ):
        h, w = occ_grid.shape
        self.h = int(h)
        self.w = int(w)
        self.res = float(resolution)
        self.inv_res = 1.0 / self.res
        self.ox = float(origin_x)
        self.oy = float(origin_y)

        ms_cfg = cfg["map_solver"]
        rf_cfg = cfg["robust_filtering"]
        self.floor_val = float(ms_cfg.get("floor_val", 0.25))
        self.sigma_coarse = float(ms_cfg.get("sigma_hit_coarse_m", 0.10))
        self.sigma_fine = float(ms_cfg.get("sigma_hit_m", 0.055))
        free_dist = float(ms_cfg.get("free_space_min_wall_dist_m", 0.08))

        data = np.asarray(occ_grid, dtype=np.int16)
        self.is_occ = data >= 65
        self.is_known = data >= 0
        if cv2 is not None:
            non_occ = np.where(self.is_occ, 0, 255).astype(np.uint8)
            dist_cells = cv2.distanceTransform(non_occ, cv2.DIST_L2, 5).astype(np.float32)
        else:
            dist_cells = _exact_edt_2d_fallback(self.is_occ)

        self.dist_m = (dist_cells * self.res).astype(np.float32)
        self.is_free = (data == 0) & (self.dist_m >= free_dist)

        # Central-difference spatial gradients d(dist_m)/d(wx), d(dist_m)/d(wy)
        gx = np.zeros_like(self.dist_m, dtype=np.float32)
        gy = np.zeros_like(self.dist_m, dtype=np.float32)
        if w >= 3:
            gx[:, 1:-1] = (self.dist_m[:, 2:] - self.dist_m[:, :-2]) * (0.5 * self.inv_res)
            gx[:, 0] = (self.dist_m[:, 1] - self.dist_m[:, 0]) * self.inv_res
            gx[:, -1] = (self.dist_m[:, -1] - self.dist_m[:, -2]) * self.inv_res
        if h >= 3:
            gy[1:-1, :] = (self.dist_m[2:, :] - self.dist_m[:-2, :]) * (0.5 * self.inv_res)
            gy[0, :] = (self.dist_m[1, :] - self.dist_m[0, :]) * self.inv_res
            gy[-1, :] = (self.dist_m[-1, :] - self.dist_m[-2, :]) * self.inv_res
        self.grad_x = gx
        self.grad_y = gy

        sc_c = np.maximum(np.exp(-0.5 * (self.dist_m / self.sigma_coarse) ** 2), self.floor_val).astype(np.float32)
        sc_c[~self.is_known] = self.floor_val
        self.score_coarse = sc_c
        self.score_coarse_pad = np.pad(sc_c, ((0, 1), (0, 1)), constant_values=self.floor_val)

        # Manual & online wall-penetration weight mask (1.0 = solid confirmed wall, 0.0/0.15 = breached/ignored)
        self.wall_pen_weight = np.where(self.dist_m <= 0.045, 1.0, 0.0).astype(np.float32)
        for rect in rf_cfg.get("ignore_penetration_rects") or []:
            if len(rect) == 4:
                x0, y0, x1, y1 = [float(v) for v in rect]
                c0 = max(0, int(math.floor((min(x0, x1) - self.ox) * self.inv_res)))
                c1 = min(w - 1, int(math.ceil((max(x0, x1) - self.ox) * self.inv_res)))
                r0 = max(0, int(math.floor((min(y0, y1) - self.oy) * self.inv_res)))
                r1 = min(h - 1, int(math.ceil((max(y0, y1) - self.oy) * self.inv_res)))
                self.wall_pen_weight[r0 : r1 + 1, c0 : c1 + 1] = 0.0

        self.wall_obs_cnt = np.zeros((h, w), dtype=np.int32)
        self.wall_pen_cnt = np.zeros((h, w), dtype=np.int32)
        self.pen_ratio_thresh = float(rf_cfg.get("online_penetration_ratio_thresh", 0.70))
        self.pen_min_obs = int(rf_cfg.get("online_penetration_min_obs", 8))
        self.pen_downweight = float(rf_cfg.get("online_penetration_downweight", 0.15))

        # Estimate room bounding box of occupied walls (for north-wall penetration diagnostics)
        occ_ys, occ_xs = np.where(self.is_occ)
        if len(occ_xs) > 10:
            self.room_xmin = self.ox + float(np.percentile(occ_xs, 2)) * self.res
            self.room_xmax = self.ox + float(np.percentile(occ_xs, 98)) * self.res
            self.room_ymin = self.oy + float(np.percentile(occ_ys, 2)) * self.res
            self.room_ymax = self.oy + float(np.percentile(occ_ys, 98)) * self.res
        else:
            self.room_xmin = self.ox
            self.room_xmax = self.ox + w * self.res
            self.room_ymin = self.oy
            self.room_ymax = self.oy + h * self.res

    def is_free_batch(self, wx: np.ndarray, wy: np.ndarray) -> np.ndarray:
        gx = np.rint((wx - self.ox) * self.inv_res).astype(np.int32)
        gy = np.rint((wy - self.oy) * self.inv_res).astype(np.int32)
        inb = (gx >= 0) & (gx < self.w) & (gy >= 0) & (gy < self.h)
        gxc = np.clip(gx, 0, self.w - 1)
        gyc = np.clip(gy, 0, self.h - 1)
        return np.where(inb, self.is_free[gyc, gxc], False)

    def sample_bilinear(self, wx: np.ndarray, wy: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """Bilinearly sample dist_m, grad_x, grad_y and validity mask at world points (wx, wy)."""
        uf = (wx - self.ox) * self.inv_res
        vf = (wy - self.oy) * self.inv_res
        inb = (uf >= 0.0) & (uf < (self.w - 1.001)) & (vf >= 0.0) & (vf < (self.h - 1.001))
        ufc = np.clip(uf, 0.0, max(0.0, self.w - 1.001))
        vfc = np.clip(vf, 0.0, max(0.0, self.h - 1.001))
        u0 = ufc.astype(np.int32)
        v0 = vfc.astype(np.int32)
        u1 = np.minimum(u0 + 1, self.w - 1)
        v1 = np.minimum(v0 + 1, self.h - 1)
        du = (ufc - u0).astype(np.float32)
        dv = (vfc - v0).astype(np.float32)

        known = inb & self.is_known[v0, u0] & self.is_known[v1, u1]
        w00 = (1.0 - du) * (1.0 - dv)
        w10 = du * (1.0 - dv)
        w01 = (1.0 - du) * dv
        w11 = du * dv

        d = (
            w00 * self.dist_m[v0, u0]
            + w10 * self.dist_m[v0, u1]
            + w01 * self.dist_m[v1, u0]
            + w11 * self.dist_m[v1, u1]
        )
        gx = (
            w00 * self.grad_x[v0, u0]
            + w10 * self.grad_x[v0, u1]
            + w01 * self.grad_x[v1, u0]
            + w11 * self.grad_x[v1, u1]
        )
        gy = (
            w00 * self.grad_y[v0, u0]
            + w10 * self.grad_y[v0, u1]
            + w01 * self.grad_y[v1, u0]
            + w11 * self.grad_y[v1, u1]
        )
        return d, gx, gy, known

    def update_online_penetration(
        self,
        pose: tuple[float, float, float],
        bx: np.ndarray,
        by: np.ndarray,
        ox_l: float,
        oy_l: float,
    ) -> None:
        """Update lightweight online wall-penetration statistics when confidently locked."""
        if len(bx) == 0:
            return
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        # Laser origin in map frame
        lx0 = x + c * ox_l - s * oy_l
        ly0 = y + s * ox_l + c * oy_l
        px = x + c * bx - s * by
        py = y + s * bx + c * by

        ep_gx = np.rint((px - self.ox) * self.inv_res).astype(np.int32)
        ep_gy = np.rint((py - self.oy) * self.inv_res).astype(np.int32)
        ep_inb = (ep_gx >= 0) & (ep_gx < self.w) & (ep_gy >= 0) & (ep_gy < self.h)
        ep_dist = np.where(
            ep_inb,
            self.dist_m[np.clip(ep_gy, 0, self.h - 1), np.clip(ep_gx, 0, self.w - 1)],
            9.9,
        )

        # Rays that actually hit an intact wall increment wall_obs_cnt (fast bincount instead of slow np.add.at)
        hit_mask = ep_inb & (ep_dist <= 0.08)
        if np.any(hit_mask):
            flat_hit = ep_gy[hit_mask] * self.w + ep_gx[hit_mask]
            self.wall_obs_cnt.ravel()[:] += np.bincount(flat_hit, minlength=self.h * self.w).astype(np.int32)

        # Rays whose endpoint goes far past walls (ep_dist > 0.25m or OOB): check intermediate crossings
        far_idx = np.where(ep_dist > 0.25)[0]
        if len(far_idx) == 0:
            return
        fracs = np.linspace(0.25, 0.90, 8, dtype=np.float32)[:, None]
        sx = lx0 + fracs * (px[far_idx][None, :] - lx0)
        sy = ly0 + fracs * (py[far_idx][None, :] - ly0)
        sgx = np.rint((sx - self.ox) * self.inv_res).astype(np.int32)
        sgy = np.rint((sy - self.oy) * self.inv_res).astype(np.int32)
        sinb = (sgx >= 0) & (sgx < self.w) & (sgy >= 0) & (sgy < self.h)
        sgxc = np.clip(sgx, 0, self.w - 1)
        sgyc = np.clip(sgy, 0, self.h - 1)
        crossed = sinb & (self.dist_m[sgyc, sgxc] <= 0.045)
        if np.any(crossed):
            cy, cx = sgyc[crossed], sgxc[crossed]
            flat_c = cy * self.w + cx
            bc = np.bincount(flat_c, minlength=self.h * self.w).astype(np.int32)
            self.wall_obs_cnt.ravel()[:] += bc
            self.wall_pen_cnt.ravel()[:] += bc
            u_idx = np.unique(flat_c)
            obs = self.wall_obs_cnt.ravel()[u_idx]
            ratio = self.wall_pen_cnt.ravel()[u_idx] / np.maximum(obs, 1)
            breach_u = u_idx[(obs >= self.pen_min_obs) & (ratio > self.pen_ratio_thresh)]
            if len(breach_u) > 0:
                wp_flat = self.wall_pen_weight.ravel()
                wp_flat[breach_u] = np.minimum(wp_flat[breach_u], self.pen_downweight)


def filter_and_balance_rays(
    bx: np.ndarray,
    by: np.ndarray,
    ox_l: float,
    oy_l: float,
    rf_cfg: dict[str, Any],
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Section 3.5: Remove isolated (<3-pt) clutter clusters and enforce per-sector quota."""
    n = len(bx)
    if n == 0:
        empty = np.zeros(0, dtype=np.float32)
        return empty, empty, empty

    rx = bx - ox_l
    ry = by - oy_l
    ranges = np.hypot(rx, ry)

    # 1. Isolated cluster filter (< min_cluster_size contiguous rays)
    min_sz = int(rf_cfg.get("min_cluster_size", 3))
    jump_base = float(rf_cfg.get("cluster_jump_thresh_m", 0.18))
    if n >= min_sz and min_sz > 1:
        dx = np.diff(bx, append=bx[0])
        dy = np.diff(by, append=by[0])
        step_d = np.hypot(dx, dy)
        adapt_thresh = np.maximum(jump_base, 0.055 * np.minimum(ranges, np.roll(ranges, -1)))
        connected = step_d <= adapt_thresh

        keep_cluster = np.ones(n, dtype=bool)
        # Identify runs of points broken by !connected
        breaks = np.where(~connected)[0]
        if len(breaks) >= 2:
            starts = (breaks + 1) % n
            ends = np.roll(breaks, -1)
            for s_idx, e_idx in zip(starts, ends):
                run_len = int((e_idx - s_idx) % n) + 1
                if run_len < min_sz:
                    if s_idx <= e_idx:
                        keep_cluster[s_idx : e_idx + 1] = False
                    else:
                        keep_cluster[s_idx:] = False
                        keep_cluster[: e_idx + 1] = False
        if int(np.sum(keep_cluster)) >= 16:
            bx = bx[keep_cluster]
            by = by[keep_cluster]
            rx = rx[keep_cluster]
            ry = ry[keep_cluster]

    # 2. Fast vectorized sector quota balancing (16 sectors x max_pts_per_sector)
    num_sec = max(4, int(rf_cfg.get("num_sectors", 16)))
    quota = max(4, int(rf_cfg.get("max_pts_per_sector", 12)))
    ang = np.arctan2(ry, rx)
    sec_ids = np.clip(((ang + math.pi) * (num_sec / (2.0 * math.pi))).astype(np.int32), 0, num_sec - 1)
    order = np.argsort(sec_ids, kind="mergesort")
    sorted_sec = sec_ids[order]
    counts = np.bincount(sorted_sec, minlength=num_sec)
    offsets = np.zeros(num_sec + 1, dtype=np.int32)
    np.cumsum(counts, out=offsets[1:])

    chosen_idx = []
    for s in range(num_sec):
        cnt = int(counts[s])
        if cnt == 0:
            continue
        base_i = int(offsets[s])
        if cnt <= quota:
            chosen_idx.append(order[base_i : base_i + cnt])
        else:
            step_q = cnt / float(quota)
            pick = base_i + (np.arange(quota, dtype=np.float32) * step_q).astype(np.int32)
            chosen_idx.append(order[pick])

    if not chosen_idx:
        w = np.ones(len(bx), dtype=np.float32)
        return bx, by, w

    sel = np.concatenate(chosen_idx)
    bx_out = bx[sel].astype(np.float32)
    by_out = by[sel].astype(np.float32)
    weights = np.ones(len(bx_out), dtype=np.float32)
    return bx_out, by_out, weights


@dataclass
class FrameResultV5:
    state: str = "UNINITIALIZED"
    pose_ready: bool = False
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    x_pred: float = 0.0
    y_pred: float = 0.0
    yaw_pred: float = 0.0
    odom_x: float = 0.0
    odom_y: float = 0.0
    odom_yaw: float = 0.0
    score: float = 0.0
    hit_rate: float = 0.0
    med_cm: float = 0.0
    north_penetration_ratio: float = 0.0
    lambda_ratio: float = 1.0
    peak_margin: float = 1.0
    degenerate_flag: bool = False
    slip_flag: bool = False
    wheel_stale: bool = True
    imu_frozen: bool = False
    cv_vx_mps: float = 0.0
    ambiguous_flag: bool = False
    stage: int = 1
    pending_jump_votes: int = 0
    solve_ms: float = 0.0
    wheel_age_ms: float = -1.0
    gyro_bias_z: float = 0.0
    deskew_enabled: bool = True
    extra: dict[str, Any] = field(default_factory=dict)


class LocalizerCoreV5:
    """Complete pure-NumPy v5.0 2D Localization Engine."""

    def __init__(self, cfg: dict[str, Any] | None = None):
        self.cfg = load_config_v5(overrides=cfg)
        self.gyro = GyroCalibrator(self.cfg["imu"])
        self.odom = OdomPreintegrator(self.cfg["wheel_and_deskew"], self.cfg["extrinsics"])
        self.map_field: MapFieldV5 | None = None

        self.pose_ready = False
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.t_map_odom: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._prev_scan_odom: tuple[float, float, float] | None = None
        self._prev_scan_t: float | None = None
        self._prev_committed_pose: tuple[float, float, float] | None = None
        self.cv_vx: float = 0.0
        self.cv_omega: float = 0.0

        self.omega_cmd: float | None = None
        self.last_cmd_t: float | None = None

        self._poor_streak = 0
        self._reject_streak = 0
        self._last_self_heal_t: float | None = None
        self._self_heal_cand_pose: tuple[float, float, float] | None = None
        self._self_heal_votes = 0
        self._last_cold_init_t: float | None = None
        self._pending_jump_pose: tuple[float, float, float] | None = None
        self._pending_jump_odom: tuple[float, float, float] | None = None
        self._pending_jump_votes = 0
        self.last_result = FrameResultV5(deskew_enabled=self.odom.deskew_enabled)

    def set_map(self, occ_grid: np.ndarray, resolution: float, origin_x: float, origin_y: float) -> None:
        self.map_field = MapFieldV5(occ_grid, resolution, origin_x, origin_y, self.cfg)

    def _sync_live_pose_from_map_odom(self) -> None:
        t_ob = (self.odom.x, self.odom.y, self.odom.yaw)
        self.x, self.y, self.yaw = se2_mul(self.t_map_odom, t_ob)

    def _commit_pose_at_odom(self, pose_map: tuple[float, float, float], odom_at_pose: tuple[float, float, float]) -> None:
        self.t_map_odom = se2_mul(pose_map, se2_inv(odom_at_pose))
        self._sync_live_pose_from_map_odom()

    def set_pose(self, x: float, y: float, yaw: float, reset_votes: bool = True) -> None:
        p = (float(x), float(y), wrap_angle(float(yaw)))
        t_ob = (self.odom.x, self.odom.y, self.odom.yaw)
        self.pose_ready = True
        self._commit_pose_at_odom(p, t_ob)
        self._prev_scan_odom = t_ob
        self._prev_committed_pose = p
        self.cv_vx = 0.0
        self.cv_omega = 0.0
        self._poor_streak = 0
        self._reject_streak = 0
        self._last_self_heal_t = None
        self._self_heal_cand_pose = None
        self._self_heal_votes = 0
        if reset_votes:
            self._pending_jump_pose = None
            self._pending_jump_odom = None
            self._pending_jump_votes = 0

    def _decay_cv_on_reject(self) -> None:
        rec = self.cfg["recovery"]
        self._reject_streak += 1
        decay = float(rec.get("reject_cv_decay", 0.40))
        zero_streak = max(1, int(rec.get("reject_cv_zero_streak", 3)))
        self.cv_vx *= decay
        self.cv_omega *= decay
        if self._reject_streak >= zero_streak or abs(self.cv_vx) < 0.02:
            self.cv_vx = 0.0
        if self._reject_streak >= zero_streak or abs(self.cv_omega) < 0.02:
            self.cv_omega = 0.0

    def update_wheel(self, t_mono: float, v_raw_mps: float) -> None:
        self.odom.update_wheel(t_mono, v_raw_mps)

    def update_cmd_vel(self, t_mono: float, omega_cmd_radps: float) -> None:
        if math.isfinite(omega_cmd_radps):
            self.omega_cmd = float(omega_cmd_radps)
            self.last_cmd_t = t_mono

    def update_imu(self, t_mono: float, omega_raw_z: float, acc_norm_mps2: float | None = None) -> float:
        w_fresh = self.odom.is_wheel_fresh(t_mono)
        v_now = self.odom.v_cal if w_fresh else 0.0
        omega_cal = self.gyro.step(
            t_mono, omega_raw_z, v_mps=v_now, wheel_fresh=w_fresh, acc_norm_mps2=acc_norm_mps2
        )
        self.odom.integrate_imu(t_mono, omega_cal)
        if self.pose_ready:
            self._sync_live_pose_from_map_odom()
        return omega_cal

    def get_tf_transforms(self) -> dict[str, tuple[float, float, float]]:
        """Compute REP-105 consistent map->base_link, odom->base_link, and map->odom SE(2) poses."""
        t_odom_base = (self.odom.x, self.odom.y, self.odom.yaw)
        t_map_base = se2_mul(self.t_map_odom, t_odom_base) if self.pose_ready else (self.x, self.y, self.yaw)
        return {
            "map_to_base_link": t_map_base,
            "odom_to_base_link": t_odom_base,
            "map_to_odom": self.t_map_odom,
        }

    def _build_prior_inv_cov(
        self,
        yaw_pred: float,
        dt_frame: float,
        t_now: float,
    ) -> tuple[np.ndarray, bool, bool]:
        """Section 3.4: Build anisotropic P_pred^{-1} in map frame + slip_flag + wheel_stale."""
        ms = self.cfg["map_solver"]
        imu_cfg = self.cfg["imu"]

        w_fresh = self.odom.is_wheel_fresh(t_now)
        wheel_stale = not w_fresh
        imu_fresh = (
            (self.odom.last_imu_t is not None)
            and ((t_now - self.odom.last_imu_t) <= float(imu_cfg["imu_timeout_s"]))
            and (not self.gyro.imu_frozen)
        )

        v = abs(self.odom.v_cal) if w_fresh else 0.0
        w = abs(self.odom.omega_cal) if imu_fresh else 0.0
        acc = abs(self.odom.accel_est) if w_fresh else 0.0

        cmd_mismatch = False
        if self.omega_cmd is not None and self.last_cmd_t is not None and (t_now - self.last_cmd_t) <= 0.35 and imu_fresh:
            cmd_mismatch = abs(self.odom.omega_cal - self.omega_cmd) > float(ms["slip_cmd_omega_err_radps"])

        slip_flag = bool(
            w > float(ms["slip_omega_thresh_radps"])
            or acc > float(ms["slip_accel_thresh_mps2"])
            or cmd_mismatch
        )

        if w_fresh:
            sig_long = float(ms["alpha_v"]) * v * dt_frame + float(ms["alpha_w"]) * w * dt_frame + float(ms["sigma_long_floor_m"])
            sig_lat = float(ms["sigma_lat_base_m"]) + float(ms["sigma_lat_turn_gain"]) * (v * w) * max(dt_frame, 0.10)
        else:
            sig_long = float(ms["sigma_long_stale_m"])
            sig_lat = float(ms["sigma_lat_stale_m"])

        if slip_flag:
            scale = float(ms["slip_cov_scale"])
            sig_long *= scale
            sig_lat *= scale

        sig_yaw = float(ms["sigma_yaw_imu_rad"]) if imu_fresh else float(ms["sigma_yaw_no_imu_rad"])

        # Rotate 2x2 body covariance diag(sig_long^2, sig_lat^2) to map frame
        c, s = math.cos(yaw_pred), math.sin(yaw_pred)
        r_mat = np.array([[c, -s], [s, c]], dtype=np.float64)
        inv_body_xy = np.diag([1.0 / max(sig_long ** 2, 1e-6), 1.0 / max(sig_lat ** 2, 1e-6)])
        inv_map_xy = r_mat @ inv_body_xy @ r_mat.T

        p_inv = np.zeros((3, 3), dtype=np.float64)
        p_inv[:2, :2] = inv_map_xy
        p_inv[2, 2] = 1.0 / max(sig_yaw ** 2, 1e-6)
        return p_inv, slip_flag, wheel_stale

    def _penetration_penalty_single(self, pose: tuple[float, float, float], bx: np.ndarray, by: np.ndarray) -> float:
        mf = self.map_field
        assert mf is not None
        pen_w = float(self.cfg["robust_filtering"].get("penetration_penalty_weight", 0.06))
        if pen_w <= 0.0 or len(bx) == 0:
            return 0.0
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        lx0 = x + c * self.odom.ox_l - s * self.odom.oy_l
        ly0 = y + s * self.odom.ox_l + c * self.odom.oy_l
        px = x + c * bx - s * by
        py = y + s * bx + c * by

        ep_gx = np.rint((px - mf.ox) * mf.inv_res).astype(np.int32)
        ep_gy = np.rint((py - mf.oy) * mf.inv_res).astype(np.int32)
        ep_inb = (ep_gx >= 0) & (ep_gx < mf.w) & (ep_gy >= 0) & (ep_gy < mf.h)
        ep_d = np.where(ep_inb, mf.dist_m[np.clip(ep_gy, 0, mf.h - 1), np.clip(ep_gx, 0, mf.w - 1)], 9.9)

        far = ep_d > 0.22
        if not np.any(far):
            return 0.0
        fracs = np.array([0.35, 0.55, 0.72, 0.86], dtype=np.float32)[:, None]
        sx = lx0 + fracs * (px[far][None, :] - lx0)
        sy = ly0 + fracs * (py[far][None, :] - ly0)
        sgx = np.rint((sx - mf.ox) * mf.inv_res).astype(np.int32)
        sgy = np.rint((sy - mf.oy) * mf.inv_res).astype(np.int32)
        sinb = (sgx >= 0) & (sgx < mf.w) & (sgy >= 0) & (sgy < mf.h)
        w_hit = np.where(sinb, mf.wall_pen_weight[np.clip(sgy, 0, mf.h - 1), np.clip(sgx, 0, mf.w - 1)], 0.0)
        ray_pen = np.max(w_hit, axis=0)
        return float(pen_w * np.sum(ray_pen) / max(1, len(bx)))

    def _eval_map_objective(
        self,
        pose: tuple[float, float, float],
        bx: np.ndarray,
        by: np.ndarray,
        weights: np.ndarray,
        x_pred: tuple[float, float, float] | None,
        p_inv: np.ndarray | None,
        prior_weight: float,
        include_penetration: bool = True,
    ) -> tuple[float, float]:
        """Return (J_total, J_scan_raw) for exact MAP objective evaluation."""
        mf = self.map_field
        assert mf is not None
        n_tot = max(1.0, float(np.sum(weights)))
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        px = x + c * bx - s * by
        py = y + s * bx + c * by
        d, _, _, known = mf.sample_bilinear(px, py)
        sigma = mf.sigma_fine
        raw_exp = np.exp(-0.5 * (d / sigma) ** 2)
        sc_i = np.where(known, np.maximum(raw_exp, mf.floor_val), mf.floor_val)
        pen = self._penetration_penalty_single(pose, bx, by) if include_penetration else 0.0
        j_scan = float(np.sum(weights * sc_i) / n_tot) - pen

        if x_pred is None or p_inv is None or prior_weight <= 0.0:
            return j_scan, j_scan

        dx_vec = np.array(
            [x - x_pred[0], y - x_pred[1], wrap_angle(yaw - x_pred[2])],
            dtype=np.float64,
        )
        j_prior = 0.5 * prior_weight * float(dx_vec.T @ p_inv @ dx_vec)
        return j_scan - j_prior, j_scan

    def _gn_lm_polish(
        self,
        init_pose: tuple[float, float, float],
        bx: np.ndarray,
        by: np.ndarray,
        weights: np.ndarray,
        x_pred: tuple[float, float, float] | None,
        p_inv: np.ndarray | None,
        prior_weight: float,
        deadline_perf: float,
    ) -> tuple[tuple[float, float, float], float, float]:
        """Section 3.4: 5-8 iteration IRLS Levenberg-Marquardt MAP solver on float32 distance field."""
        mf = self.map_field
        assert mf is not None
        ms = self.cfg["map_solver"]
        max_iters = int(ms.get("gn_max_iters", 7))
        mu = float(ms.get("gn_damping_init", 1e-3))
        tol_m = float(ms.get("gn_step_tol_m", 5e-4))
        tol_rad = float(ms.get("gn_step_tol_rad", 1e-3))

        sigma = mf.sigma_fine
        inv_sig2 = 1.0 / (sigma * sigma)
        # Active threshold: exp(-0.5*(d/sigma)^2) > floor_val
        d_trunc = sigma * math.sqrt(-2.0 * math.log(max(1e-4, mf.floor_val)))
        n_tot = max(1.0, float(np.sum(weights)))

        cur = init_pose
        best_j, best_scan_sc = self._eval_map_objective(
            cur, bx, by, weights, x_pred, p_inv, prior_weight, include_penetration=False
        )

        use_prior = (x_pred is not None) and (p_inv is not None) and (prior_weight > 0.0)

        for it_idx in range(max_iters):
            if it_idx >= 3 and time.perf_counter() >= deadline_perf:
                break
            x, y, yaw = cur
            c, s = math.cos(yaw), math.sin(yaw)
            px = x + c * bx - s * by
            py = y + s * bx + c * by
            d, gdx, gdy, known = mf.sample_bilinear(px, py)

            active = known & (d < d_trunc) & (d > 1e-5)
            if int(np.sum(active)) < 6 and not use_prior:
                break

            if int(np.sum(active)) >= 3:
                da = d[active].astype(np.float64)
                gxa = gdx[active].astype(np.float64)
                gya = gdy[active].astype(np.float64)
                bxa = bx[active].astype(np.float64)
                bya = by[active].astype(np.float64)
                wa = weights[active].astype(np.float64)

                # Exact lever-arm rotational derivative d(px, py)/d(yaw) since (bx, by) includes (ox_l, oy_l)
                dpx_dyaw = -s * bxa - c * bya
                dpy_dyaw = c * bxa - s * bya

                # Chain rule: J_d = d(dist)/d(x, y, yaw) -> shape (M, 3)
                j_yaw = gxa * dpx_dyaw + gya * dpy_dyaw
                j_mat = np.column_stack((gxa, gya, j_yaw))

                ea = np.exp(-0.5 * (da * da) * inv_sig2)
                w_irls = (wa * ea / n_tot) * inv_sig2  # (M,)

                wj = j_mat * w_irls[:, None]
                h_mat = j_mat.T @ wj
                g_vec = wj.T @ da
            else:
                h_mat = np.zeros((3, 3), dtype=np.float64)
                g_vec = np.zeros(3, dtype=np.float64)

            if use_prior:
                assert x_pred is not None and p_inv is not None
                dx_p = np.array([x - x_pred[0], y - x_pred[1], wrap_angle(yaw - x_pred[2])], dtype=np.float64)
                h_mat = h_mat + prior_weight * p_inv
                g_vec = g_vec + prior_weight * (p_inv @ dx_p)

            h_damped = h_mat + mu * np.diag([1.0, 1.0, 0.25])
            try:
                step = -np.linalg.solve(h_damped, g_vec)
            except np.linalg.LinAlgError:
                break

            step[0] = max(-0.08, min(0.08, float(step[0])))
            step[1] = max(-0.08, min(0.08, float(step[1])))
            step[2] = max(-0.12, min(0.12, float(step[2])))

            cand = (x + float(step[0]), y + float(step[1]), wrap_angle(yaw + float(step[2])))
            if not bool(mf.is_free_batch(np.array([cand[0]]), np.array([cand[1]]))[0]):
                mu *= 4.0
                continue

            cand_j, cand_sc = self._eval_map_objective(
                cand, bx, by, weights, x_pred, p_inv, prior_weight, include_penetration=False
            )
            if cand_j > best_j:
                cur = cand
                best_j = cand_j
                best_scan_sc = cand_sc
                mu = max(1e-5, mu * 0.5)
                if math.hypot(step[0], step[1]) < tol_m and abs(step[2]) < tol_rad:
                    break
            else:
                mu *= 4.0
                if mu > 1e2:
                    break

        pen_final = self._penetration_penalty_single(cur, bx, by)
        return cur, best_j - pen_final, best_scan_sc - pen_final

    def _check_and_project_degeneracy(
        self,
        pose_matched: tuple[float, float, float],
        pose_pred: tuple[float, float, float],
        bx: np.ndarray,
        by: np.ndarray,
        weights: np.ndarray,
    ) -> tuple[tuple[float, float, float], float, bool]:
        """Section 3.4: Explicit flat-wall translational degeneracy detection & v_max projection."""
        mf = self.map_field
        assert mf is not None
        ms = self.cfg["map_solver"]
        inlier_d = float(ms.get("degeneracy_inlier_factor", 1.67)) * mf.sigma_fine
        thresh = float(ms.get("degeneracy_lambda_ratio_thresh", 0.15))

        x, y, yaw = pose_matched
        c, s = math.cos(yaw), math.sin(yaw)
        px = x + c * bx - s * by
        py = y + s * bx + c * by
        d, gdx, gdy, known = mf.sample_bilinear(px, py)
        inliers = known & (d < inlier_d)
        if int(np.sum(inliers)) < 4:
            return (pose_pred[0], pose_pred[1], yaw), 0.0, True

        g_xy = np.column_stack((gdx[inliers].astype(np.float64), gdy[inliers].astype(np.float64)))
        w_in = weights[inliers].astype(np.float64)
        h_xy = g_xy.T @ (g_xy * w_in[:, None])
        evals, evecs = np.linalg.eigh(h_xy)
        lam_min = max(0.0, float(evals[0]))
        lam_max = max(0.0, float(evals[1]))
        ratio = lam_min / max(lam_max, 1e-6)

        if ratio < thresh:
            v_max = evecs[:, 1]  # Unit eigenvector of strongly-observed wall normal
            dp = np.array([x - pose_pred[0], y - pose_pred[1]], dtype=np.float64)
            dp_proj = float(np.dot(dp, v_max)) * v_max
            p_proj = (float(pose_pred[0] + dp_proj[0]), float(pose_pred[1] + dp_proj[1]), yaw)
            return p_proj, ratio, True
        return pose_matched, ratio, False

    def _compute_scan_diagnostics(
        self,
        pose: tuple[float, float, float],
        bx: np.ndarray,
        by: np.ndarray,
    ) -> tuple[float, float, float]:
        """Return (hit_rate [0..1], med_cm, north_penetration_ratio [0..1])."""
        mf = self.map_field
        assert mf is not None
        if len(bx) == 0:
            return 0.0, 99.0, 0.0
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        px = x + c * bx - s * by
        py = y + s * bx + c * by
        gx = np.rint((px - mf.ox) * mf.inv_res).astype(np.int32)
        gy = np.rint((py - mf.oy) * mf.inv_res).astype(np.int32)
        inb = (gx >= 0) & (gx < mf.w) & (gy >= 0) & (gy < mf.h)
        gxc = np.clip(gx, 0, mf.w - 1)
        gyc = np.clip(gy, 0, mf.h - 1)
        known = inb & mf.is_known[gyc, gxc]
        if int(np.sum(known)) < 8:
            hit_rate = 0.0
            med_cm = 99.0
        else:
            d = mf.dist_m[gyc[known], gxc[known]]
            hit_rate = float(np.mean(d <= 0.10))
            med_cm = float(np.median(d)) * 100.0

        # North-wall penetration ratio: rays aimed into north half-plane [35, 145] deg extending past room_ymax + 0.18m
        lx0 = x + c * self.odom.ox_l - s * self.odom.oy_l
        ly0 = y + s * self.odom.ox_l + c * self.odom.oy_l
        world_ang = np.degrees(np.arctan2(py - ly0, px - lx0))
        north_rays = (world_ang >= 35.0) & (world_ang <= 145.0)
        n_north = int(np.sum(north_rays))
        if n_north >= 3:
            north_pen = float(np.sum(north_rays & (py > (mf.room_ymax + 0.18)))) / float(n_north)
        else:
            north_pen = 0.0
        return hit_rate, med_cm, north_pen

    def _coarse_plus_gn_search(
        self,
        center_pose: tuple[float, float, float],
        cand_x: np.ndarray,
        cand_y: np.ndarray,
        yaw_offsets: np.ndarray,
        bx: np.ndarray,
        by: np.ndarray,
        weights: np.ndarray,
        x_pred: tuple[float, float, float] | None,
        p_inv: np.ndarray | None,
        prior_weight: float,
        deadline_perf: float,
        probe_180_twin: bool = False,
        max_seeds: int = 4,
    ) -> list[tuple[float, float, tuple[float, float, float]]]:
        """Grid search + GN/LM polish returning distinct converged modes [(j_map, scan_score, pose), ...]."""
        mf = self.map_field
        assert mf is not None
        rec = self.cfg["recovery"]
        dist_sep = float(rec.get("distinct_peak_dist_m", 0.50))
        yaw_sep = math.radians(float(rec.get("distinct_peak_yaw_deg", 45.0)))

        fmask = mf.is_free_batch(cand_x, cand_y)
        if not np.any(fmask):
            fmask = np.ones(len(cand_x), dtype=bool)
        cx_v = cand_x[fmask]
        cy_v = cand_y[fmask]

        step_c = max(1, len(bx) // 64)
        bx_c = bx[::step_c]
        by_c = by[::step_c]

        use_prior = (x_pred is not None) and (p_inv is not None) and (prior_weight > 0.0)
        if use_prior:
            assert x_pred is not None and p_inv is not None
            dx_xy = np.column_stack((cx_v - x_pred[0], cy_v - x_pred[1])).astype(np.float64)
            xy_quad = 0.5 * prior_weight * np.sum((dx_xy @ p_inv[:2, :2]) * dx_xy, axis=1)
        else:
            xy_quad = np.zeros(len(cx_v), dtype=np.float64)

        inv_res = mf.inv_res
        ox, oy, w, h = mf.ox, mf.oy, mf.w, mf.h
        sc_pad = mf.score_coarse_pad
        cx_g = ((cx_v - ox) * inv_res + 0.5).astype(np.float32)
        cy_g = ((cy_v - oy) * inv_res + 0.5).astype(np.float32)
        bx_g = (bx_c * inv_res).astype(np.float32)
        by_g = (by_c * inv_res).astype(np.float32)

        # Vectorized evaluation in batches of up to 12 angles (Stage 1/2 = 1 single batch, <5 MB RAM on global 360)
        yts_all = np.array([wrap_angle(center_pose[2] + float(da)) for da in yaw_offsets], dtype=np.float32)
        raw_peaks: list[tuple[float, float, float, float]] = []
        for b0 in range(0, len(yts_all), 12):
            yts = yts_all[b0 : b0 + 12]
            cs = np.cos(yts)[:, None]
            ss = np.sin(yts)[:, None]
            rx_all = cs * bx_g[None, :] - ss * by_g[None, :]
            ry_all = ss * bx_g[None, :] + cs * by_g[None, :]

            gx_i = (cx_g[None, :, None] + rx_all[:, None, :]).astype(np.int32)
            gy_i = (cy_g[None, :, None] + ry_all[:, None, :]).astype(np.int32)
            oob = (gx_i < 0) | (gx_i >= w) | (gy_i < 0) | (gy_i >= h)
            gx_i = np.where(oob, w, gx_i)
            gy_i = np.where(oob, h, gy_i)
            mean_sc_all = sc_pad[gy_i, gx_i].mean(axis=2)

            for a_idx in range(len(yts)):
                yt = float(yts[a_idx])
                mean_sc = mean_sc_all[a_idx]
                if use_prior:
                    assert x_pred is not None and p_inv is not None
                    dyaw = wrap_angle(yt - x_pred[2])
                    yaw_pen = 0.5 * prior_weight * float(p_inv[2, 2]) * (dyaw * dyaw)
                    obj = mean_sc - xy_quad - yaw_pen
                else:
                    obj = mean_sc

                if len(obj) >= 2:
                    top2_i = np.argpartition(obj, -2)[-2:]
                    for idx in top2_i:
                        raw_peaks.append((float(obj[idx]), float(cx_v[idx]), float(cy_v[idx]), yt))
                elif len(obj) == 1:
                    raw_peaks.append((float(obj[0]), float(cx_v[0]), float(cy_v[0]), yt))

        raw_peaks.sort(key=lambda t: t[0], reverse=True)

        # Pick up to max_seeds well-separated coarse seeds
        seeds: list[tuple[float, float, float]] = []
        for _, px, py, pyaw in raw_peaks:
            if all(
                math.hypot(px - sx, py - sy) >= 0.30 or abs(wrap_angle(pyaw - syaw)) >= 0.35
                for sx, sy, syaw in seeds
            ):
                seeds.append((px, py, pyaw))
                if len(seeds) >= max_seeds:
                    break

        if probe_180_twin and seeds:
            # Explicitly include room-center 180-deg symmetric twin so bimodal symmetry is never missed
            rcx = 0.5 * (mf.room_xmin + mf.room_xmax)
            rcy = 0.5 * (mf.room_ymin + mf.room_ymax)
            s0 = seeds[0]
            twin = (2.0 * rcx - s0[0], 2.0 * rcy - s0[1], wrap_angle(s0[2] + math.pi))
            if bool(mf.is_free_batch(np.array([twin[0]]), np.array([twin[1]]))[0]):
                seeds.append(twin)

        modes: list[tuple[float, float, tuple[float, float, float]]] = []
        for sd in seeds:
            pol_pose, pol_j, pol_sc = self._gn_lm_polish(
                sd, bx, by, weights, x_pred, p_inv, prior_weight, deadline_perf
            )
            merged = False
            for idx, (mj, msc, mp) in enumerate(modes):
                if (
                    math.hypot(pol_pose[0] - mp[0], pol_pose[1] - mp[1]) < dist_sep
                    and abs(wrap_angle(pol_pose[2] - mp[2])) < yaw_sep
                ):
                    if pol_j > mj:
                        modes[idx] = (pol_j, pol_sc, pol_pose)
                    merged = True
                    break
            if not merged:
                modes.append((pol_j, pol_sc, pol_pose))

        modes.sort(key=lambda t: t[0], reverse=True)
        return modes

    def relocalize(
        self,
        ranges: np.ndarray,
        angle_min: float,
        angle_increment: float,
        t_stamp: float = 0.0,
        near_x: float | None = None,
        near_y: float | None = None,
        radius_m: float = 1.2,
        global_360: bool = False,
        force_commit: bool = False,
    ) -> dict[str, Any]:
        """Section 3.6: Explicit local or global relocalization with bimodal ambiguity protection."""
        t0 = time.perf_counter()
        if self.map_field is None:
            return {"ok": False, "error": "地图尚未就绪"}
        mf = self.map_field
        ext = self.cfg["extrinsics"]
        rec = self.cfg["recovery"]

        r = np.asarray(ranges, dtype=np.float32)
        valid_idx = np.where(np.isfinite(r) & (r >= float(ext["min_range_m"])) & (r <= float(ext["max_range_m"])))[0]
        if len(valid_idx) < 20:
            return {"ok": False, "error": "有效激光点数不足"}

        bx_raw, by_raw, _, t_odom_rel = self.odom.project_and_deskew_rays(
            r, valid_idx, angle_min, angle_increment, t_stamp, n_total_bins=len(r)
        )
        bx, by, weights = filter_and_balance_rays(
            bx_raw, by_raw, self.odom.ox_l, self.odom.oy_l, self.cfg["robust_filtering"]
        )

        is_local = (near_x is not None and near_y is not None) and (not global_360 or near_x is not None)
        if near_x is not None and near_y is not None:
            nx, ny = float(near_x), float(near_y)
            rad = max(0.4, min(2.5, float(radius_m)))
            c0 = max(0, int((nx - rad - mf.ox) * mf.inv_res))
            c1 = min(mf.w - 1, int((nx + rad - mf.ox) * mf.inv_res))
            r0 = max(0, int((ny - rad - mf.oy) * mf.inv_res))
            r1 = min(mf.h - 1, int((ny + rad - mf.oy) * mf.inv_res))
            stride = max(1, int(round(0.08 * mf.inv_res)))
            ys, xs = np.mgrid[r0 : r1 + 1 : stride, c0 : c1 + 1 : stride]
            xs, ys = xs.ravel(), ys.ravel()
            cx = (mf.ox + xs * mf.res).astype(np.float32)
            cy = (mf.oy + ys * mf.res).astype(np.float32)
            keep = (np.hypot(cx - nx, cy - ny) <= rad) & mf.is_free[ys, xs]
            cand_x, cand_y = cx[keep], cy[keep]
            center_yaw = self.yaw if (self.pose_ready and not global_360) else 0.0
            yaw_offs = (
                np.radians(np.arange(0.0, 360.0, 5.0))
                if global_360
                else np.radians(np.linspace(-25.0, 25.0, 11))
            )
            center_pose = (nx, ny, center_yaw)
            probe_twin = False
        else:
            stride = max(1, int(round(0.16 * mf.inv_res)))
            ys, xs = np.mgrid[0 : mf.h : stride, 0 : mf.w : stride]
            xs, ys = xs.ravel(), ys.ravel()
            keep = mf.is_free[ys, xs]
            cand_x = (mf.ox + xs[keep] * mf.res).astype(np.float32)
            cand_y = (mf.oy + ys[keep] * mf.res).astype(np.float32)
            yaw_offs = np.radians(np.arange(0.0, 360.0, 5.0))
            center_pose = (0.0, 0.0, 0.0)
            probe_twin = True

        if len(cand_x) == 0:
            return {"ok": False, "error": "搜索范围内无有效空闲地图栅格"}

        deadline = time.perf_counter() + 0.45
        modes = self._coarse_plus_gn_search(
            center_pose, cand_x, cand_y, yaw_offs, bx, by, weights,
            x_pred=None, p_inv=None, prior_weight=0.0, deadline_perf=deadline, probe_180_twin=probe_twin,
        )
        if not modes:
            return {"ok": False, "error": "未找到有效匹配峰"}

        _, sc1, p1 = modes[0]
        sc2 = modes[1][1] if len(modes) >= 2 else 0.0
        margin = sc1 - sc2
        min_abs = float(rec.get("min_abs_score", 0.68))
        req_margin = float(rec.get("peak_margin", 0.08))

        ambiguous = (sc1 < min_abs) or (len(modes) >= 2 and margin < req_margin)
        ms = (time.perf_counter() - t0) * 1000.0
        hit_rate, med_cm, north_pen = self._compute_scan_diagnostics(p1, bx, by)

        if ambiguous and not force_commit:
            return {
                "ok": False,
                "state": "AMBIGUOUS",
                "ambiguous": True,
                "error": f"对称双峰或低置信度拒跳 (score1={sc1:.3f}, score2={sc2:.3f}, margin={margin:.3f})",
                "x": round(p1[0], 4),
                "y": round(p1[1], 4),
                "yaw_deg": round(math.degrees(p1[2]), 1),
                "score": round(sc1, 4),
                "peak_margin": round(margin, 4),
                "hit10": round(hit_rate * 100.0, 1),
                "med_cm": round(med_cm, 1),
                "ms": round(ms, 1),
            }

        self.pose_ready = True
        self._commit_pose_at_odom(p1, t_odom_rel)
        self._prev_scan_odom = t_odom_rel
        self._prev_committed_pose = p1
        self.cv_vx = 0.0
        self.cv_omega = 0.0
        self._poor_streak = 0
        self._reject_streak = 0
        self._self_heal_cand_pose = None
        self._self_heal_votes = 0
        self._pending_jump_pose = None
        self._pending_jump_odom = None
        self._pending_jump_votes = 0
        return {
            "ok": True,
            "state": "TRACKING",
            "ambiguous": False,
            "mode": "local" if is_local else "global",
            "x": round(p1[0], 4),
            "y": round(p1[1], 4),
            "yaw_deg": round(math.degrees(p1[2]), 1),
            "score": round(sc1, 4),
            "peak_margin": round(margin, 4),
            "hit10": round(hit_rate * 100.0, 1),
            "med_cm": round(med_cm, 1),
            "north_penetration_ratio": round(north_pen, 3),
            "ms": round(ms, 1),
        }

    def process_scan(
        self,
        ranges: Sequence[float] | np.ndarray,
        angle_min: float,
        angle_increment: float,
        t_stamp: float,
        scan_time: float = 0.0,
        time_increment: float = 0.0,
    ) -> FrameResultV5:
        """Main 10 Hz scan fusion step."""
        t_perf0 = time.perf_counter()
        if self.map_field is None:
            return FrameResultV5(state="NO_MAP", deskew_enabled=self.odom.deskew_enabled)

        mf = self.map_field
        ext = self.cfg["extrinsics"]
        ms_cfg = self.cfg["map_solver"]
        rec = self.cfg["recovery"]

        r = np.asarray(ranges, dtype=np.float32)
        valid_idx = np.where(np.isfinite(r) & (r >= float(ext["min_range_m"])) & (r <= float(ext["max_range_m"])))[0]
        if len(valid_idx) < 20:
            return FrameResultV5(
                state="LOW_RAYS",
                pose_ready=self.pose_ready,
                x=self.x,
                y=self.y,
                yaw=self.yaw,
                gyro_bias_z=self.gyro.bias_z,
                deskew_enabled=self.odom.deskew_enabled,
            )

        bx_raw, by_raw, t_end, t_odom_end = self.odom.project_and_deskew_rays(
            r, valid_idx, angle_min, angle_increment, t_stamp, scan_time, time_increment, n_total_bins=len(r)
        )
        bx, by, weights = filter_and_balance_rays(
            bx_raw, by_raw, self.odom.ox_l, self.odom.oy_l, self.cfg["robust_filtering"]
        )

        # Auto cold-start global initialization on first scan if pose not set
        if not self.pose_ready:
            if self._last_cold_init_t is not None and (t_end - self._last_cold_init_t) < 2.0:
                return FrameResultV5(
                    state="AMBIGUOUS",
                    pose_ready=False,
                    wheel_stale=not self.odom.is_wheel_fresh(t_end),
                    solve_ms=(time.perf_counter() - t_perf0) * 1000.0,
                    wheel_age_ms=self.odom.wheel_age_ms(t_end),
                    gyro_bias_z=self.gyro.bias_z,
                    deskew_enabled=self.odom.deskew_enabled,
                )
            self._last_cold_init_t = t_end
            rel = self.relocalize(r, angle_min, angle_increment, t_stamp=t_stamp, global_360=True)
            # On brand-new cold start (zero prior pose), if score >= min_abs_score (e.g. >90% wall fit in a
            # symmetric room), provisionally lock Top-1 so 10 Hz Stage-1 tracking runs at ~8ms without starving
            # ROS callbacks, while recording cold_start_180_ambiguous in diagnostics.
            cold_amb = False
            if (not rel.get("ok")) and float(rel.get("score", 0.0)) >= float(rec.get("min_abs_score", 0.68)):
                cold_amb = True
                self.pose_ready = True
                p_prov = (float(rel["x"]), float(rel["y"]), math.radians(float(rel["yaw_deg"])))
                self._commit_pose_at_odom(p_prov, t_odom_end)

            self._prev_scan_odom = t_odom_end
            self._prev_scan_t = t_end
            dt_ms = (time.perf_counter() - t_perf0) * 1000.0
            st_name = "TRACKING" if self.pose_ready else str(rel.get("state", "AMBIGUOUS"))
            res0 = FrameResultV5(
                state=st_name,
                pose_ready=self.pose_ready,
                x=self.x,
                y=self.y,
                yaw=self.yaw,
                x_pred=self.x,
                y_pred=self.y,
                yaw_pred=self.yaw,
                odom_x=t_odom_end[0],
                odom_y=t_odom_end[1],
                odom_yaw=t_odom_end[2],
                score=float(rel.get("score", 0.0)),
                hit_rate=float(rel.get("hit10", 0.0)) / 100.0,
                med_cm=float(rel.get("med_cm", 99.0)),
                peak_margin=float(rel.get("peak_margin", 0.0)),
                ambiguous_flag=bool(rel.get("ambiguous", False)),
                wheel_stale=not self.odom.is_wheel_fresh(t_end),
                solve_ms=dt_ms,
                wheel_age_ms=self.odom.wheel_age_ms(t_end),
                gyro_bias_z=self.gyro.bias_z,
                deskew_enabled=self.odom.deskew_enabled,
                extra={"cold_start_180_ambiguous": cold_amb},
            )
            self.last_result = res0
            return res0

        # Exact REP-105 prediction at t_end: T_map_base_pred(t_end) = T_map_odom * T_odom_base(t_end)
        if self._prev_scan_odom is not None:
            delta_odom = se2_between(self._prev_scan_odom, t_odom_end)
        else:
            delta_odom = (0.0, 0.0, 0.0)
        dt_frame = max(0.02, min(0.50, (t_end - self._prev_scan_t) if self._prev_scan_t is not None else 0.10))
        self._prev_scan_odom = t_odom_end
        self._prev_scan_t = t_end

        x_pred = se2_mul(self.t_map_odom, t_odom_end)
        imu_untrusted = self.gyro.imu_frozen or (
            self.odom.last_imu_t is None
            or (t_end - self.odom.last_imu_t) > float(self.cfg["imu"]["imu_timeout_s"])
        )
        p_inv, slip_flag, wheel_stale = self._build_prior_inv_cov(x_pred[2], dt_frame, t_end)
        wd_cfg = self.cfg["wheel_and_deskew"]
        if bool(wd_cfg.get("cv_damped_enabled", True)):
            d_yaw_cv = (self.cv_omega * dt_frame) if (imu_untrusted and abs(self.cv_omega) > 1e-4) else 0.0
            vmax_cv = float(self.cfg["wheel_and_deskew"].get("cv_max_speed_mps", 1.50))
            if wheel_stale:
                self.cv_vx = max(-vmax_cv, min(vmax_cv, self.cv_vx))
                if self.gyro.is_stationary and abs(self.cv_vx) > 0.0:
                    self.cv_vx *= 0.5
                    if abs(self.cv_vx) < 0.02:
                        self.cv_vx = 0.0
            dx_cv = (self.cv_vx * dt_frame) if (wheel_stale and abs(self.cv_vx) > 1e-4) else 0.0
            if abs(dx_cv) > 0.0 or abs(d_yaw_cv) > 0.0:
                ym_cv = x_pred[2] + 0.5 * d_yaw_cv
                x_pred = (
                    x_pred[0] + dx_cv * math.cos(ym_cv),
                    x_pred[1] + dx_cv * math.sin(ym_cv),
                    wrap_angle(x_pred[2] + d_yaw_cv),
                )
        if self._pending_jump_pose is not None:
            self._pending_jump_pose = se2_mul(self._pending_jump_pose, delta_odom)
        prior_w = float(ms_cfg.get("prior_weight", 0.035))
        deadline = t_perf0 + float(ms_cfg.get("gn_timeout_ms", 12.0)) * 1e-3

        # --- Stage 1: Normal tracking (hard-locked heading +-10 deg, widened to +-20 deg if imu_frozen) ---
        stage = 1
        xy_half = float(rec["stage1_xy_slip_m"]) if slip_flag else float(rec["stage1_xy_m"])
        xy_step = float(rec["stage1_xy_step_m"])
        n_xy = max(3, int(round(2.0 * xy_half / xy_step)) + 1)
        lin1 = np.linspace(-xy_half, xy_half, n_xy, dtype=np.float32)
        gx1, gy1 = np.meshgrid(lin1, lin1)
        cand_x1 = x_pred[0] + gx1.ravel()
        cand_y1 = x_pred[1] + gy1.ravel()
        s1_yaw_deg = float(rec.get("stage1_yaw_frozen_deg", 20.0)) if imu_untrusted else float(rec["stage1_yaw_deg"])
        n_yaw1 = max(3, int(round(2.0 * s1_yaw_deg / float(rec["stage1_yaw_step_deg"]))) + 1)
        yaw_offs1 = np.radians(np.linspace(-s1_yaw_deg, s1_yaw_deg, n_yaw1))

        modes = self._coarse_plus_gn_search(
            x_pred, cand_x1, cand_y1, yaw_offs1, bx, by, weights,
            x_pred=x_pred, p_inv=p_inv, prior_weight=prior_w, deadline_perf=deadline, max_seeds=1,
        )

        best_j, best_sc, best_pose = modes[0] if modes else (-1e9, 0.0, x_pred)
        hit_rate, med_cm, north_pen = self._compute_scan_diagnostics(best_pose, bx, by)
        s1_proj_pose, s1_lam_ratio, s1_degen = self._check_and_project_degeneracy(best_pose, x_pred, bx, by, weights)

        # PCA of scan endpoints (bx, by): collinear single-wall scan has pca_ratio ~ 0 (< 0.02),
        # whereas 2+ orthogonal room walls have pca_ratio >> 0.05.
        if len(bx) >= 6:
            bx_m = bx - float(np.mean(bx))
            by_m = by - float(np.mean(by))
            cxx = float(np.dot(bx_m, bx_m))
            cyy = float(np.dot(by_m, by_m))
            cxy = float(np.dot(bx_m, by_m))
            tr = cxx + cyy
            det = max(0.0, cxx * cyy - cxy * cxy)
            disc = math.sqrt(max(0.0, 0.25 * tr * tr - det))
            pca_min = max(0.0, 0.5 * tr - disc)
            pca_max = max(1e-6, 0.5 * tr + disc)
            has_orthogonal_rays = (pca_min / pca_max) >= 0.025
        else:
            has_orthogonal_rays = False

        # --- Stage 2: Wide single-frame catch-up (+-0.55 m, heading locked; always verify active jump vote!) ---
        need_stage2 = (
            (self._pending_jump_votes > 0)
            or (hit_rate < float(rec["stage2_trigger_hit_rate"]))
            or (s1_degen and has_orthogonal_rays)
        )
        if need_stage2 and self._poor_streak < int(rec["stage3_poor_streak"]) - 1:
            stage = 2
            deadline2 = t_perf0 + 0.035
            h2 = float(rec["stage2_xy_m"])
            n2 = max(5, int(round(2.0 * h2 / float(rec["stage2_xy_step_m"]))) + 1)
            lin2 = np.linspace(-h2, h2, n2, dtype=np.float32)
            gx2, gy2 = np.meshgrid(lin2, lin2)
            s2_yaw_deg = float(rec.get("stage2_yaw_frozen_deg", 28.0)) if imu_untrusted else float(rec["stage2_yaw_deg"])
            ny2 = max(5, int(round(2.0 * s2_yaw_deg / float(rec["stage2_yaw_step_deg"]))) + 1)
            yoffs2 = np.radians(np.linspace(-s2_yaw_deg, s2_yaw_deg, ny2))
            modes2 = self._coarse_plus_gn_search(
                x_pred, x_pred[0] + gx2.ravel(), x_pred[1] + gy2.ravel(), yoffs2, bx, by, weights,
                x_pred=None, p_inv=None, prior_weight=0.0, deadline_perf=deadline2, max_seeds=3,
            )
            if modes2 and modes2[0][1] > best_sc + 0.02:
                modes = modes2
                best_j, best_sc, best_pose = modes2[0]
                hit_rate, med_cm, north_pen = self._compute_scan_diagnostics(best_pose, bx, by)

        # Track poor-lock streak -> Stage 3 (+-1.2 m x +-25 deg, preserving IMU heading!)
        if hit_rate < 0.52 and best_sc < float(rec["min_abs_score"]):
            self._poor_streak += 1
        else:
            self._poor_streak = 0

        lost_thresh = max(int(rec["stage3_poor_streak"]) + 2, int(rec.get("lost_streak_threshold", 10)))
        min_abs = float(rec["min_abs_score"])
        req_margin = float(rec["peak_margin"])

        # --- Rate-Limited Global Self-Healing when deeply LOST (avoids 60ms/frame S3 spin) ---
        if self._reject_streak >= lost_thresh and best_sc < min_abs:
            stage = 4
            heal_interval = float(rec.get("self_heal_interval_s", 0.90))
            due = (self._last_self_heal_t is None) or ((t_end - self._last_self_heal_t) >= heal_interval)
            if not due:
                self._decay_cv_on_reject()
                self._sync_live_pose_from_map_odom()
                dt_ms = (time.perf_counter() - t_perf0) * 1000.0
                res_lost = FrameResultV5(
                    state="LOST",
                    pose_ready=True,
                    x=self.x, y=self.y, yaw=self.yaw,
                    x_pred=x_pred[0], y_pred=x_pred[1], yaw_pred=x_pred[2],
                    odom_x=t_odom_end[0], odom_y=t_odom_end[1], odom_yaw=t_odom_end[2],
                    score=best_sc, hit_rate=hit_rate, med_cm=med_cm,
                    north_penetration_ratio=north_pen, lambda_ratio=0.0,
                    peak_margin=0.0, degenerate_flag=False, slip_flag=slip_flag,
                    wheel_stale=wheel_stale, imu_frozen=self.gyro.imu_frozen,
                    cv_vx_mps=self.cv_vx, ambiguous_flag=False, stage=4,
                    pending_jump_votes=self._self_heal_votes, solve_ms=dt_ms,
                    wheel_age_ms=self.odom.wheel_age_ms(t_end),
                    gyro_bias_z=self.gyro.bias_z, deskew_enabled=self.odom.deskew_enabled,
                )
                self.last_result = res_lost
                return res_lost

            self._last_self_heal_t = t_end
            mf = self.map_field
            stride = max(1, int(round(0.24 * mf.inv_res)))
            ys_g, xs_g = np.mgrid[0 : mf.h : stride, 0 : mf.w : stride]
            xs_g, ys_g = xs_g.ravel(), ys_g.ravel()
            keep_g = mf.is_free[ys_g, xs_g]
            cx_g = (mf.ox + xs_g[keep_g] * mf.res).astype(np.float32)
            cy_g = (mf.oy + ys_g[keep_g] * mf.res).astype(np.float32)
            yaw_g = np.radians(np.arange(0.0, 360.0, 10.0))
            modes_g = self._coarse_plus_gn_search(
                (0.0, 0.0, 0.0), cx_g, cy_g, yaw_g, bx, by, weights,
                x_pred=None, p_inv=None, prior_weight=0.0,
                deadline_perf=t_perf0 + 0.45, probe_180_twin=True,
            )
            heal_min_hit = float(rec.get("self_heal_min_hit_rate", 0.65))
            heal_req_votes = max(1, int(rec.get("self_heal_confirm_frames", 2)))
            heal_state = "LOST"
            heal_sc, heal_margin, heal_hit, heal_med, heal_np = best_sc, 0.0, hit_rate, med_cm, north_pen
            if modes_g:
                _, h_sc1, h_p1 = modes_g[0]
                h_sc2 = modes_g[1][1] if len(modes_g) >= 2 else 0.0
                heal_sc = h_sc1
                heal_margin = h_sc1 - h_sc2
                heal_hit, heal_med, heal_np = self._compute_scan_diagnostics(h_p1, bx, by)
                h_bimodal = (len(modes_g) >= 2) and (heal_margin < req_margin)
                if h_bimodal and (not self.gyro.imu_frozen):
                    _, h_sc2_p, h_p2 = modes_g[1]
                    yaw_pair_diff = math.degrees(abs(wrap_angle(h_p1[2] - h_p2[2])))
                    if h_sc1 >= 0.85 and h_sc2_p >= 0.85 and 135.0 <= yaw_pair_diff <= 225.0:
                        hit2, med2, np2 = self._compute_scan_diagnostics(h_p2, bx, by)
                        if heal_hit >= 0.80 and hit2 >= 0.80:
                            imu_yaw = float(x_pred[2])
                            d1 = math.degrees(abs(wrap_angle(h_p1[2] - imu_yaw)))
                            d2 = math.degrees(abs(wrap_angle(h_p2[2] - imu_yaw)))
                            chosen_imu = None
                            if d1 < 45.0 and d2 >= 90.0:
                                chosen_imu = (h_sc1, h_p1, heal_hit, heal_med, heal_np, d1, d2)
                            elif d2 < 45.0 and d1 >= 90.0:
                                chosen_imu = (h_sc2_p, h_p2, hit2, med2, np2, d2, d1)
                            if chosen_imu is not None:
                                h_sc1, h_p1, heal_hit, heal_med, heal_np, d_win, d_lose = chosen_imu
                                heal_sc = h_sc1
                                h_bimodal = False
                                logging.getLogger("imu_scan_localizer").info(
                                    "V5[S4] IMU航向仲裁解除180°对称歧义: pose=(%.3f,%.3f,%.1fdeg) imu_diff=%.1fdeg vs twin=%.1fdeg sc=%.3f hit=%.0f%%",
                                    h_p1[0], h_p1[1], math.degrees(h_p1[2]), d_win, d_lose, h_sc1, heal_hit * 100.0,
                                )
                if h_bimodal:
                    heal_state = "AMBIGUOUS"
                    self._self_heal_votes = 0
                    self._self_heal_cand_pose = None
                elif h_sc1 >= min_abs and heal_hit >= heal_min_hit:
                    if self._self_heal_cand_pose is not None:
                        md = math.hypot(h_p1[0] - self._self_heal_cand_pose[0], h_p1[1] - self._self_heal_cand_pose[1])
                        ma = math.degrees(abs(wrap_angle(h_p1[2] - self._self_heal_cand_pose[2])))
                        if md <= float(rec["jump_match_tol_m"]) and ma <= float(rec["jump_match_tol_deg"]):
                            self._self_heal_votes += 1
                            self._self_heal_cand_pose = h_p1
                        else:
                            self._self_heal_cand_pose = h_p1
                            self._self_heal_votes = 1
                    else:
                        self._self_heal_cand_pose = h_p1
                        self._self_heal_votes = 1
                    if self._self_heal_votes >= heal_req_votes:
                        self._commit_pose_at_odom(h_p1, t_odom_end)
                        self._prev_committed_pose = h_p1
                        self.cv_vx = 0.0
                        self.cv_omega = 0.0
                        self._poor_streak = 0
                        self._reject_streak = 0
                        self._self_heal_votes = 0
                        self._self_heal_cand_pose = None
                        self._pending_jump_votes = 0
                        self._pending_jump_pose = None
                        dt_ms = (time.perf_counter() - t_perf0) * 1000.0
                        res_healed = FrameResultV5(
                            state="WHEEL_STALE" if wheel_stale else "TRACKING",
                            pose_ready=True,
                            x=self.x, y=self.y, yaw=self.yaw,
                            x_pred=x_pred[0], y_pred=x_pred[1], yaw_pred=x_pred[2],
                            odom_x=t_odom_end[0], odom_y=t_odom_end[1], odom_yaw=t_odom_end[2],
                            score=heal_sc, hit_rate=heal_hit, med_cm=heal_med,
                            north_penetration_ratio=heal_np, lambda_ratio=1.0,
                            peak_margin=heal_margin, degenerate_flag=False, slip_flag=False,
                            wheel_stale=wheel_stale, imu_frozen=self.gyro.imu_frozen,
                            cv_vx_mps=0.0, ambiguous_flag=False, stage=4,
                            pending_jump_votes=0, solve_ms=dt_ms,
                            wheel_age_ms=self.odom.wheel_age_ms(t_end),
                            gyro_bias_z=self.gyro.bias_z, deskew_enabled=self.odom.deskew_enabled,
                        )
                        self.last_result = res_healed
                        return res_healed
            self._decay_cv_on_reject()
            self._sync_live_pose_from_map_odom()
            dt_ms = (time.perf_counter() - t_perf0) * 1000.0
            res_lh = FrameResultV5(
                state=heal_state,
                pose_ready=True,
                x=self.x, y=self.y, yaw=self.yaw,
                x_pred=x_pred[0], y_pred=x_pred[1], yaw_pred=x_pred[2],
                odom_x=t_odom_end[0], odom_y=t_odom_end[1], odom_yaw=t_odom_end[2],
                score=heal_sc, hit_rate=heal_hit, med_cm=heal_med,
                north_penetration_ratio=heal_np, lambda_ratio=0.0,
                peak_margin=heal_margin, degenerate_flag=False, slip_flag=slip_flag,
                wheel_stale=wheel_stale, imu_frozen=self.gyro.imu_frozen,
                cv_vx_mps=self.cv_vx, ambiguous_flag=(heal_state == "AMBIGUOUS"), stage=4,
                pending_jump_votes=self._self_heal_votes, solve_ms=dt_ms,
                wheel_age_ms=self.odom.wheel_age_ms(t_end),
                gyro_bias_z=self.gyro.bias_z, deskew_enabled=self.odom.deskew_enabled,
            )
            self.last_result = res_lh
            return res_lh

        if self._poor_streak >= int(rec["stage3_poor_streak"]):
            stage = 3
            deadline3 = t_perf0 + 0.080
            h3 = float(rec["stage3_xy_m"])
            n3 = max(7, int(round(2.0 * h3 / float(rec["stage3_xy_step_m"]))) + 1)
            lin3 = np.linspace(-h3, h3, n3, dtype=np.float32)
            gx3, gy3 = np.meshgrid(lin3, lin3)
            ny3 = max(5, int(round(2.0 * float(rec["stage3_yaw_deg"]) / float(rec["stage3_yaw_step_deg"]))) + 1)
            yoffs3 = np.radians(np.linspace(-float(rec["stage3_yaw_deg"]), float(rec["stage3_yaw_deg"]), ny3))
            modes3 = self._coarse_plus_gn_search(
                x_pred, x_pred[0] + gx3.ravel(), x_pred[1] + gy3.ravel(), yoffs3, bx, by, weights,
                x_pred=None, p_inv=None, prior_weight=0.0, deadline_perf=deadline3,
            )
            if modes3:
                modes = modes3
                best_j, best_sc, best_pose = modes3[0]
                hit_rate, med_cm, north_pen = self._compute_scan_diagnostics(best_pose, bx, by)

        # --- Bimodal Peak-Margin vs True Out-of-Window LOST Split ---
        sc2 = modes[1][1] if len(modes) >= 2 else 0.0
        peak_margin = best_sc - sc2

        is_bimodal = (len(modes) >= 2) and (peak_margin < req_margin)
        is_low_conf_jump = (stage >= 2) and (best_sc < min_abs)

        if is_bimodal or is_low_conf_jump:
            # Decay & zero cv_vx on every rejected frame so stale velocity never pulls x_pred away!
            self._decay_cv_on_reject()
            self._sync_live_pose_from_map_odom()
            reject_state = "AMBIGUOUS" if (is_bimodal and not is_low_conf_jump) else "LOST"
            dt_ms = (time.perf_counter() - t_perf0) * 1000.0
            res_amb = FrameResultV5(
                state=reject_state,
                pose_ready=True,
                x=self.x,
                y=self.y,
                yaw=self.yaw,
                x_pred=x_pred[0],
                y_pred=x_pred[1],
                yaw_pred=x_pred[2],
                odom_x=t_odom_end[0],
                odom_y=t_odom_end[1],
                odom_yaw=t_odom_end[2],
                score=best_sc,
                hit_rate=hit_rate,
                med_cm=med_cm,
                north_penetration_ratio=north_pen,
                lambda_ratio=0.0,
                peak_margin=peak_margin,
                degenerate_flag=False,
                slip_flag=slip_flag,
                wheel_stale=wheel_stale,
                imu_frozen=self.gyro.imu_frozen,
                cv_vx_mps=self.cv_vx,
                ambiguous_flag=(reject_state == "AMBIGUOUS"),
                stage=stage,
                pending_jump_votes=self._pending_jump_votes,
                solve_ms=dt_ms,
                wheel_age_ms=self.odom.wheel_age_ms(t_end),
                gyro_bias_z=self.gyro.bias_z,
                deskew_enabled=self.odom.deskew_enabled,
            )
            self.last_result = res_amb
            return res_amb

        # --- Explicit Flat-Wall Degeneracy Check & Projection (reuse Stage 1 result if Stage 1 won) ---
        if stage == 1:
            proj_pose, lam_ratio, degenerate_flag = s1_proj_pose, s1_lam_ratio, s1_degen
        else:
            proj_pose, lam_ratio, degenerate_flag = self._check_and_project_degeneracy(
                best_pose, x_pred, bx, by, weights
            )

        # --- Large-Jump Multi-Frame Voting (> 0.40 m or > 30 deg) ---
        jump_d = math.hypot(proj_pose[0] - x_pred[0], proj_pose[1] - x_pred[1])
        jump_yaw_deg = math.degrees(abs(wrap_angle(proj_pose[2] - x_pred[2])))
        is_large_jump = (jump_d > float(rec["large_jump_dist_m"])) or (jump_yaw_deg > float(rec["large_jump_yaw_deg"]))

        if is_large_jump:
            _, pred_sc = self._eval_map_objective(x_pred, bx, by, weights, None, None, 0.0)
            wins_over_pred = best_sc > (pred_sc + 0.025)
            if wins_over_pred:
                if self._pending_jump_pose is not None:
                     match_d = math.hypot(proj_pose[0] - self._pending_jump_pose[0], proj_pose[1] - self._pending_jump_pose[1])
                     match_a = math.degrees(abs(wrap_angle(proj_pose[2] - self._pending_jump_pose[2])))
                     if match_d <= float(rec["jump_match_tol_m"]) and match_a <= float(rec["jump_match_tol_deg"]):
                         self._pending_jump_votes += 1
                         self._pending_jump_pose = proj_pose
                     else:
                         self._pending_jump_pose = proj_pose
                         self._pending_jump_votes = 1
                else:
                    self._pending_jump_pose = proj_pose
                    self._pending_jump_votes = 1

                if self._pending_jump_votes >= int(rec["jump_vote_frames"]):
                    # Vote threshold reached -> commit jump!
                    self._commit_pose_at_odom(proj_pose, t_odom_end)
                    final_t_end_pose = proj_pose
                    self._pending_jump_pose = None
                    self._pending_jump_votes = 0
                    self._poor_streak = 0
                    state_str = "TRACKING"
                else:
                    # Keep extrapolating on RK2 odom while accumulating votes
                    self._sync_live_pose_from_map_odom()
                    final_t_end_pose = x_pred
                    state_str = "RECOVERY"
            else:
                self._pending_jump_pose = None
                self._pending_jump_votes = 0
                self._sync_live_pose_from_map_odom()
                final_t_end_pose = x_pred
                state_str = "RECOVERY"
        else:
            self._pending_jump_pose = None
            self._pending_jump_votes = 0
            # Stage 1 single-frame displacement clamp: |v_eff * dt_frame| + 0.12 m
            v_ref_step = abs(self.odom.v_cal) if not wheel_stale else abs(self.cv_vx)
            max_step = v_ref_step * dt_frame + (
                float(rec["stage1_xy_slip_m"]) if slip_flag else float(rec["max_step_margin_m"])
            )
            dx = proj_pose[0] - x_pred[0]
            dy = proj_pose[1] - x_pred[1]
            step_norm = math.hypot(dx, dy)
            if stage == 1 and step_norm > max_step and step_norm > 1e-6:
                scale_s = max_step / step_norm
                dx *= scale_s
                dy *= scale_s
            final_t_end_pose = (x_pred[0] + dx, x_pred[1] + dy, proj_pose[2])
            self._commit_pose_at_odom(final_t_end_pose, t_odom_end)

            # v5.0.1: Update or decay cv_damped longitudinal & angular velocity estimates
            damp_cv = float(wd_cfg.get("cv_damping", 0.85))
            alpha_cv = float(wd_cfg.get("cv_alpha", 0.55))
            if not wheel_stale:
                self.cv_vx = self.odom.v_cal
            elif bool(wd_cfg.get("cv_damped_enabled", True)):
                if (not degenerate_flag) and self._prev_committed_pose is not None:
                    px0, py0, pyaw0 = self._prev_committed_pose
                    vx_obs = (
                        math.cos(pyaw0) * (final_t_end_pose[0] - px0)
                        + math.sin(pyaw0) * (final_t_end_pose[1] - py0)
                    ) / dt_frame
                    if abs(vx_obs) < 0.025:
                        vx_obs = 0.0
                    vmax = float(wd_cfg.get("cv_max_speed_mps", 1.50))
                    vx_obs = max(-vmax, min(vmax, vx_obs))
                    self.cv_vx = (1.0 - alpha_cv) * (damp_cv * self.cv_vx) + alpha_cv * vx_obs
                else:
                    self.cv_vx *= damp_cv
            else:
                self.cv_vx = 0.0

            if not imu_untrusted:
                self.cv_omega = self.odom.omega_cal
            elif bool(wd_cfg.get("cv_damped_enabled", True)) and self._prev_committed_pose is not None:
                w_obs = wrap_angle(final_t_end_pose[2] - self._prev_committed_pose[2]) / dt_frame
                if abs(w_obs) < 0.03:
                    w_obs = 0.0
                w_obs = max(-3.0, min(3.0, w_obs))
                self.cv_omega = (1.0 - alpha_cv) * (damp_cv * self.cv_omega) + alpha_cv * w_obs
            else:
                self.cv_omega = 0.0
            self._prev_committed_pose = final_t_end_pose
            self._reject_streak = 0
            self._self_heal_votes = 0
            self._self_heal_cand_pose = None

            if degenerate_flag:
                state_str = "DEGENERATE"
            elif stage >= 2:
                state_str = "RECOVERY"
            elif wheel_stale:
                state_str = "WHEEL_STALE"
            else:
                state_str = "TRACKING"

        # Update online wall-penetration statistics only when confidently tracking
        if state_str in ("TRACKING", "WHEEL_STALE") and best_sc >= float(
            self.cfg["robust_filtering"]["online_penetration_conf_score"]
        ):
            mf.update_online_penetration(final_t_end_pose, bx, by, self.odom.ox_l, self.odom.oy_l)

        hit_rate, med_cm, north_pen = self._compute_scan_diagnostics(final_t_end_pose, bx, by)
        dt_ms = (time.perf_counter() - t_perf0) * 1000.0
        res = FrameResultV5(
            state=state_str,
            pose_ready=True,
            x=final_t_end_pose[0],
            y=final_t_end_pose[1],
            yaw=final_t_end_pose[2],
            x_pred=x_pred[0],
            y_pred=x_pred[1],
            yaw_pred=x_pred[2],
            odom_x=t_odom_end[0],
            odom_y=t_odom_end[1],
            odom_yaw=t_odom_end[2],
            score=best_sc,
            hit_rate=hit_rate,
            med_cm=med_cm,
            north_penetration_ratio=north_pen,
            lambda_ratio=lam_ratio,
            peak_margin=peak_margin,
            degenerate_flag=degenerate_flag,
            slip_flag=slip_flag,
            wheel_stale=wheel_stale,
            imu_frozen=self.gyro.imu_frozen,
            cv_vx_mps=self.cv_vx,
            ambiguous_flag=False,
            stage=stage,
            pending_jump_votes=self._pending_jump_votes,
            solve_ms=dt_ms,
            wheel_age_ms=self.odom.wheel_age_ms(t_end),
            gyro_bias_z=self.gyro.bias_z,
            deskew_enabled=self.odom.deskew_enabled,
        )
        self.last_result = res
        return res

    def propose_jump_candidate(
        self,
        cand_pose: tuple[float, float, float],
        cand_score: float,
        second_score: float,
        bx: np.ndarray,
        by: np.ndarray,
        weights: np.ndarray,
    ) -> FrameResultV5:
        """Evaluate an external/global candidate hypothesis through bimodal & multi-frame voting gates."""
        rec = self.cfg["recovery"]
        margin = cand_score - second_score
        x_pred = (self.x, self.y, self.yaw)
        if cand_score < float(rec["min_abs_score"]) or margin < float(rec["peak_margin"]):
            res = FrameResultV5(
                state="AMBIGUOUS",
                pose_ready=self.pose_ready,
                x=self.x,
                y=self.y,
                yaw=self.yaw,
                x_pred=x_pred[0],
                y_pred=x_pred[1],
                yaw_pred=x_pred[2],
                score=cand_score,
                peak_margin=margin,
                ambiguous_flag=True,
                pending_jump_votes=self._pending_jump_votes,
                gyro_bias_z=self.gyro.bias_z,
                deskew_enabled=self.odom.deskew_enabled,
            )
            self.last_result = res
            return res

        jump_d = math.hypot(cand_pose[0] - x_pred[0], cand_pose[1] - x_pred[1])
        jump_a = math.degrees(abs(wrap_angle(cand_pose[2] - x_pred[2])))
        if jump_d > float(rec["large_jump_dist_m"]) or jump_a > float(rec["large_jump_yaw_deg"]):
            _, pred_sc = self._eval_map_objective(x_pred, bx, by, weights, None, None, 0.0)
            if cand_score > pred_sc + 0.025:
                if self._pending_jump_pose is not None:
                    md = math.hypot(cand_pose[0] - self._pending_jump_pose[0], cand_pose[1] - self._pending_jump_pose[1])
                    ma = math.degrees(abs(wrap_angle(cand_pose[2] - self._pending_jump_pose[2])))
                    if md <= float(rec["jump_match_tol_m"]) and ma <= float(rec["jump_match_tol_deg"]):
                        self._pending_jump_votes += 1
                        self._pending_jump_pose = cand_pose
                    else:
                        self._pending_jump_pose = cand_pose
                        self._pending_jump_votes = 1
                else:
                    self._pending_jump_pose = cand_pose
                    self._pending_jump_votes = 1

                if self._pending_jump_votes >= int(rec["jump_vote_frames"]):
                    self._commit_pose_at_odom(cand_pose, (self.odom.x, self.odom.y, self.odom.yaw))
                    self._pending_jump_pose = None
                    self._pending_jump_votes = 0
                    st = "TRACKING"
                else:
                    st = "RECOVERY"
            else:
                self._pending_jump_pose = None
                self._pending_jump_votes = 0
                st = "RECOVERY"
        else:
            self._commit_pose_at_odom(cand_pose, (self.odom.x, self.odom.y, self.odom.yaw))
            st = "TRACKING"

        res = FrameResultV5(
            state=st,
            pose_ready=self.pose_ready,
            x=self.x,
            y=self.y,
            yaw=self.yaw,
            x_pred=x_pred[0],
            y_pred=x_pred[1],
            yaw_pred=x_pred[2],
            score=cand_score,
            peak_margin=margin,
            ambiguous_flag=False,
            pending_jump_votes=self._pending_jump_votes,
            gyro_bias_z=self.gyro.bias_z,
            deskew_enabled=self.odom.deskew_enabled,
        )
        self.last_result = res
        return res
