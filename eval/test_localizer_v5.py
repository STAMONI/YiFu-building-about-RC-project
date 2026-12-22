#!/usr/bin/env python3
"""Offline Pure-NumPy Quantitative Verification Suite for VoxGuard Localizer v5.0.

STRICT RULE: Zero ROS / rclpy dependencies. Runs standalone on Mac, Windows, or Orin.
Simulates the 8.07 m x 6.33 m (0.03 m/cell, 269 x 211) rectangular room with:
- LD06 450-ray CW scan (angle_min=0, angle_increment=-2*pi/450, scan_time=0.10s, start-stamped),
- Rear-mounted LiDAR lever arm (laser_offset_x = -0.10 m),
- North-wall breach / corridor penetration & isolated table/chair leg clutter.
"""

from __future__ import annotations

import math
from pathlib import Path
import sys
import time

import numpy as np

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from localization.scan_matcher_v5 import LocalizerCoreV5, load_config_v5, wrap_angle  # noqa: E402

BINS = 450
ANGLE_MIN = 0.0
ANGLE_INC = -2.0 * math.pi / BINS
SCAN_TIME = 0.10
TIME_INC = SCAN_TIME / BINS


def build_room_map(
    width_m: float = 8.07,
    height_m: float = 6.33,
    res: float = 0.03,
    add_asymmetric_pillar: bool = False,
) -> tuple[np.ndarray, float, float, float]:
    """Create 269x211 OccupancyGrid centered at (0, 0) with 2-cell thick walls."""
    w = int(round(width_m / res))
    h = int(round(height_m / res))
    ox = -0.5 * w * res
    oy = -0.5 * h * res
    grid = np.zeros((h, w), dtype=np.int16)

    # Outer rectangular walls (inset by 6 cells so corridor penetration stays partially inside/outside)
    pad = 4
    grid[:pad, :] = -1
    grid[-pad:, :] = -1
    grid[:, :pad] = -1
    grid[:, -pad:] = -1

    grid[pad : pad + 2, pad : w - pad] = 100
    grid[h - pad - 2 : h - pad, pad : w - pad] = 100
    grid[pad : h - pad, pad : pad + 2] = 100
    grid[pad : h - pad, w - pad - 2 : w - pad] = 100

    if add_asymmetric_pillar:
        # Small asymmetric L-alcove near southwest corner to break 180-deg symmetry when desired
        c0 = pad + 18
        r0 = pad + 14
        grid[r0 : r0 + 22, c0 : c0 + 3] = 100
        grid[r0 + 19 : r0 + 22, c0 : c0 + 18] = 100

    return grid, res, ox, oy


def raycast_room_analytic(
    laser_wx: np.ndarray | float,
    laser_wy: np.ndarray | float,
    ray_world_angles: np.ndarray,
    xmin: float,
    xmax: float,
    ymin: float,
    ymax: float,
    north_gap_x: tuple[float, float] | None = None,
    corridor_ymax: float | None = None,
    has_pillar: bool = False,
    pillar_boxes: list[tuple[float, float, float, float]] | None = None,
) -> np.ndarray:
    """Exact vectorized ray-box intersection against room walls (+ optional north gap & pillars)."""
    ca = np.cos(ray_world_angles)
    sa = np.sin(ray_world_angles)
    eps = 1e-9
    ca_s = np.where(np.abs(ca) < eps, eps, ca)
    sa_s = np.where(np.abs(sa) < eps, eps, sa)

    # West & East walls
    tx1 = (xmin - laser_wx) / ca_s
    tx2 = (xmax - laser_wx) / ca_s
    tx = np.where(ca > 0.0, tx2, tx1)
    tx = np.where(tx > 0.01, tx, 1e6)

    # South & North walls
    ty_south = (ymin - laser_wy) / sa_s
    ty_north = (ymax - laser_wy) / sa_s
    if north_gap_x is not None:
        hx_n = laser_wx + ty_north * ca
        in_gap = (ty_north > 0.01) & (hx_n >= north_gap_x[0]) & (hx_n <= north_gap_x[1])
        if corridor_ymax is not None:
            ty_corr = (corridor_ymax - laser_wy) / sa_s
            ty_north = np.where(in_gap, np.where(ty_corr > 0.01, ty_corr, 1e6), ty_north)
        else:
            ty_north = np.where(in_gap, 1e6, ty_north)

    ty = np.where(sa > 0.0, ty_north, ty_south)
    ty = np.where(ty > 0.01, ty, 1e6)
    t_min = np.minimum(tx, ty)

    if has_pillar and pillar_boxes:
        for bx0, by0, bx1, by1 in pillar_boxes:
            t1 = (bx0 - laser_wx) / ca_s
            t2 = (bx1 - laser_wx) / ca_s
            t3 = (by0 - laser_wy) / sa_s
            t4 = (by1 - laser_wy) / sa_s
            tmin_b = np.maximum(np.minimum(t1, t2), np.minimum(t3, t4))
            tmax_b = np.minimum(np.maximum(t1, t2), np.maximum(t3, t4))
            hit_b = (tmax_b >= np.maximum(0.02, tmin_b)) & (tmin_b > 0.02)
            t_min = np.where(hit_b, np.minimum(t_min, tmin_b), t_min)

    return t_min.astype(np.float32)


def room_inner_bounds(grid: np.ndarray, res: float, ox: float, oy: float) -> tuple[float, float, float, float]:
    pad = 4
    h, w = grid.shape
    # Exact centers of inner occupied wall cells in MapFieldV5 (wx = ox + col * res, wy = oy + row * res)
    xmin = ox + (pad + 1.0) * res
    xmax = ox + (w - pad - 2.0) * res
    ymin = oy + (pad + 1.0) * res
    ymax = oy + (h - pad - 2.0) * res
    return xmin, xmax, ymin, ymax


def pillar_world_boxes(res: float, ox: float, oy: float) -> list[tuple[float, float, float, float]]:
    pad = 4
    c0, r0 = pad + 18, pad + 14
    b1 = (ox + c0 * res, oy + r0 * res, ox + (c0 + 2.0) * res, oy + (r0 + 21.0) * res)
    b2 = (ox + c0 * res, oy + (r0 + 19.0) * res, ox + (c0 + 17.0) * res, oy + (r0 + 21.0) * res)
    return [b1, b2]


def simulate_moving_scan(
    pose_fn,
    t_start: float,
    ox_l: float,
    oy_l: float,
    bounds: tuple[float, float, float, float],
    rng: np.random.Generator,
    noise_std_m: float = 0.01,
    north_gap_x: tuple[float, float] | None = None,
    corridor_ymax: float | None = None,
    pillar_boxes: list[tuple[float, float, float, float]] | None = None,
    clutter_clusters: int = 0,
) -> np.ndarray:
    """Simulate realistic 100ms rolling-shutter CW LD06 scan with lever arm."""
    ks = np.arange(BINS, dtype=np.float64)
    t_rays = t_start + ks * TIME_INC
    xs = np.empty(BINS, dtype=np.float64)
    ys = np.empty(BINS, dtype=np.float64)
    yaws = np.empty(BINS, dtype=np.float64)
    for i, tk in enumerate(t_rays):
        xs[i], ys[i], yaws[i] = pose_fn(float(tk))

    c = np.cos(yaws)
    s = np.sin(yaws)
    lwx = xs + c * ox_l - s * oy_l
    lwy = ys + s * ox_l + c * oy_l
    ray_ang = yaws + (ANGLE_MIN + ks * ANGLE_INC)

    ranges = raycast_room_analytic(
        lwx, lwy, ray_ang, *bounds,
        north_gap_x=north_gap_x,
        corridor_ymax=corridor_ymax,
        has_pillar=pillar_boxes is not None,
        pillar_boxes=pillar_boxes,
    )
    if noise_std_m > 0.0:
        ranges = ranges + rng.normal(0.0, noise_std_m, size=BINS).astype(np.float32)

    # Inject isolated 1-2 point table/chair leg clutter clusters
    if clutter_clusters > 0:
        for _ in range(clutter_clusters):
            idx0 = int(rng.integers(5, BINS - 5))
            width = int(rng.integers(1, 3))  # 1 or 2 rays (< 3!)
            leg_d = float(rng.uniform(0.7, 2.2))
            ranges[idx0 : idx0 + width] = np.minimum(ranges[idx0 : idx0 + width], leg_d)

    ranges = np.where((ranges >= 0.15) & (ranges <= 11.5), ranges, np.inf).astype(np.float32)
    return ranges


def test_1_gyro_scale_and_bias() -> dict:
    """1. Gyro scale (+1.89% -> 91.7/90.0) & stationary bias calibration at 90 deg and 360 deg."""
    raw_scale_err = 91.7 / 90.0  # +1.8889%
    true_bias = 0.014  # rad/s

    def run_case(gyro_scale_z: float, target_deg: float) -> tuple[float, float]:
        cfg = load_config_v5(overrides={"imu": {"gyro_scale_z": gyro_scale_z, "gyro_bias_alpha": 0.08}})
        core = LocalizerCoreV5(cfg)
        dt = 0.02  # 50 Hz
        t = 0.0
        # 2.0 s stationary warm-up so bias estimator converges
        for _ in range(100):
            t += dt
            core.update_wheel(t, 0.0)
            core.update_imu(t, true_bias)
        learned_bias = core.gyro.bias_z

        # Rotate by target_deg at 45 deg/s
        omega_true = math.radians(45.0)
        n_steps = int(round(math.radians(target_deg) / (omega_true * dt)))
        yaw_acc = 0.0
        for _ in range(n_steps):
            t += dt
            core.update_wheel(t, 0.0)
            w_cal = core.update_imu(t, omega_true * raw_scale_err + true_bias)
            yaw_acc += math.degrees(w_cal * dt)
        return abs(yaw_acc - target_deg), learned_bias

    err90_off, _ = run_case(1.0, 90.0)
    err90_on, bias_est = run_case(0.9815, 90.0)
    err360_off, _ = run_case(1.0, 360.0)
    err360_on, _ = run_case(0.9815, 360.0)

    assert err90_on < 0.15 and err360_on < 0.35, f"Calibrated gyro error too large: {err90_on}, {err360_on}"
    assert err90_on < err90_off * 0.1, "Scale calibration failed to reduce 90-deg error by >10x"
    return {
        "learned_bias_radps": round(bias_est, 5),
        "err_90deg_uncal_deg": round(err90_off, 3),
        "err_90deg_cal_deg": round(err90_on, 3),
        "err_360deg_uncal_deg": round(err360_off, 3),
        "err_360deg_cal_deg": round(err360_on, 3),
    }


def test_2_motion_deskew_100ms() -> dict:
    """2. 100 ms motion deskew comparison at v = 0.5 m/s + omega = 1.0 rad/s."""
    rng = np.random.default_rng(42)
    grid, res, ox, oy = build_room_map(add_asymmetric_pillar=True)
    bounds = room_inner_bounds(grid, res, ox, oy)
    pboxes = pillar_world_boxes(res, ox, oy)

    v_true = 0.50
    w_true = 1.00
    ox_l = -0.10

    def true_pose(t: float) -> tuple[float, float, float]:
        # Exact circular motion starting at (-0.5, -0.8, 0.0)
        x0, y0 = -0.5, -0.8
        yaw = w_true * t
        x = x0 + (v_true / w_true) * math.sin(yaw)
        y = y0 + (v_true / w_true) * (1.0 - math.cos(yaw))
        return (x, y, wrap_angle(yaw))

    def run_deskew(enabled: bool):
        cfg = load_config_v5(
            overrides={
                "imu": {"gyro_scale_z": 1.0},
                "wheel_and_deskew": {"deskew_enabled": enabled, "scan_stamp_is_end": False},
            }
        )
        core = LocalizerCoreV5(cfg)
        core.set_map(grid, res, ox, oy)
        p0 = true_pose(0.0)
        core.update_wheel(0.0, v_true)
        core.update_imu(0.0, w_true)
        core.set_pose(*p0)

        pos_errs = []
        yaw_errs = []
        wall_rmses = []

        t_imu = 0.0
        for step_i in range(20):
            t_s = step_i * 0.10
            t_e = t_s + 0.10
            while t_imu < t_e - 1e-9:
                t_imu = round(t_imu + 0.02, 4)
                core.update_wheel(t_imu, v_true)
                core.update_imu(t_imu, w_true)

            scan_r = simulate_moving_scan(
                true_pose, t_s, ox_l, 0.0, bounds, rng, noise_std_m=0.005, pillar_boxes=pboxes
            )
            valid = np.where(np.isfinite(scan_r))[0]
            bx_d, by_d, _, _ = core.odom.project_and_deskew_rays(
                scan_r, valid, ANGLE_MIN, ANGLE_INC, t_s, SCAN_TIME, TIME_INC, BINS
            )
            # Wall residual at true t_end pose
            xt, yt, yawt = true_pose(t_e)
            c, s = math.cos(yawt), math.sin(yawt)
            d_wall, _, _, kn = core.map_field.sample_bilinear(xt + c * bx_d - s * by_d, yt + s * bx_d + c * by_d)
            wall_rmses.append(float(np.sqrt(np.mean(d_wall[kn] ** 2))) * 100.0)

            res_f = core.process_scan(scan_r, ANGLE_MIN, ANGLE_INC, t_s, SCAN_TIME, TIME_INC)
            pos_errs.append(math.hypot(res_f.x - xt, res_f.y - yt) * 100.0)
            yaw_errs.append(abs(math.degrees(wrap_angle(res_f.yaw - yawt))))

        return float(np.mean(wall_rmses)), float(np.mean(pos_errs)), float(np.mean(yaw_errs))

    w_off, p_off, y_off = run_deskew(False)
    w_on, p_on, y_on = run_deskew(True)
    assert w_on < w_off * 0.45, f"Deskew did not reduce wall residual enough: {w_on} vs {w_off}"
    assert y_on < y_off and y_on < 1.0, f"Deskew yaw error too high: {y_on} vs {y_off}"
    return {
        "wall_residual_cm_deskew_off": round(w_off, 2),
        "wall_residual_cm_deskew_on": round(w_on, 2),
        "pos_err_cm_deskew_off": round(p_off, 2),
        "pos_err_cm_deskew_on": round(p_on, 2),
        "yaw_err_deg_deskew_off": round(y_off, 3),
        "yaw_err_deg_deskew_on": round(y_on, 3),
    }


def test_3_lever_arm_180_turn() -> dict:
    """3. Lever-arm (x = -0.10 m) verification during rapid 180-deg spin & high-speed turn."""
    rng = np.random.default_rng(7)
    grid, res, ox, oy = build_room_map(add_asymmetric_pillar=True)
    bounds = room_inner_bounds(grid, res, ox, oy)
    pboxes = pillar_world_boxes(res, ox, oy)
    true_ox_l = -0.10

    def run_lever(configured_ox_l: float, v_mps: float) -> float:
        w_true = math.pi / 1.5  # 120 deg/s -> 180 deg in 1.5 s (15 scans)

        def true_pose(t: float) -> tuple[float, float, float]:
            x0, y0 = 0.2, -0.4
            yaw = w_true * t
            if abs(v_mps) < 1e-6:
                return (x0, y0, wrap_angle(yaw))
            return (
                x0 + (v_mps / w_true) * math.sin(yaw),
                y0 + (v_mps / w_true) * (1.0 - math.cos(yaw)),
                wrap_angle(yaw),
            )

        cfg = load_config_v5(
            overrides={
                "imu": {"gyro_scale_z": 1.0},
                "extrinsics": {"laser_offset_x": configured_ox_l},
                # Weak xy prior so lever-arm geometric bias directly manifests when uncompensated
                "map_solver": {"prior_weight": 0.004},
            }
        )
        core = LocalizerCoreV5(cfg)
        core.set_map(grid, res, ox, oy)
        core.update_wheel(0.0, v_mps)
        core.update_imu(0.0, w_true)
        core.set_pose(*true_pose(0.0))

        errs = []
        t_imu = 0.0
        for step_i in range(15):
            t_s = step_i * 0.10
            t_e = t_s + 0.10
            while t_imu < t_e - 1e-9:
                t_imu = round(t_imu + 0.02, 4)
                core.update_wheel(t_imu, v_mps)
                core.update_imu(t_imu, w_true)
            scan_r = simulate_moving_scan(
                true_pose, t_s, true_ox_l, 0.0, bounds, rng, noise_std_m=0.005, pillar_boxes=pboxes
            )
            res_f = core.process_scan(scan_r, ANGLE_MIN, ANGLE_INC, t_s, SCAN_TIME, TIME_INC)
            xt, yt, _ = true_pose(t_e)
            errs.append(math.hypot(res_f.x - xt, res_f.y - yt) * 100.0)
        return float(np.max(errs))

    spin_no_arm = run_lever(0.0, 0.0)
    spin_with_arm = run_lever(-0.10, 0.0)
    turn_no_arm = run_lever(0.0, 0.45)
    turn_with_arm = run_lever(-0.10, 0.45)

    assert spin_with_arm < 2.0 and spin_with_arm < spin_no_arm * 0.25, (
        f"Spin lever-arm check failed: {spin_with_arm} vs {spin_no_arm}"
    )
    assert turn_with_arm < 2.5 and turn_with_arm < turn_no_arm * 0.30, (
        f"High-speed turn lever-arm check failed: {turn_with_arm} vs {turn_no_arm}"
    )
    return {
        "inplace_180_max_err_no_lever_cm": round(spin_no_arm, 2),
        "inplace_180_max_err_with_lever_cm": round(spin_with_arm, 2),
        "fast_turn_180_max_err_no_lever_cm": round(turn_no_arm, 2),
        "fast_turn_180_max_err_with_lever_cm": round(turn_with_arm, 2),
    }


def test_4_flat_wall_degeneracy_projection() -> dict:
    """4. Single flat south wall observation: verify degenerate_flag=True & along-wall wheel tracking."""
    rng = np.random.default_rng(11)
    grid, res, ox, oy = build_room_map(add_asymmetric_pillar=False)
    bounds = room_inner_bounds(grid, res, ox, oy)
    xmin, xmax, ymin, ymax = bounds

    cfg = load_config_v5(overrides={"imu": {"gyro_scale_z": 1.0}})
    core = LocalizerCoreV5(cfg)
    core.set_map(grid, res, ox, oy)

    v_true = 0.40
    y_true = ymin + 1.10  # 1.1 m north of flat south wall

    def true_pose(t: float) -> tuple[float, float, float]:
        return (-1.5 + v_true * t, y_true, 0.0)

    core.update_wheel(0.0, v_true)
    core.update_imu(0.0, 0.0)
    # Inject 4 cm initial Y offset (perpendicular to south wall) to verify normal snaps while X follows wheel!
    p0 = true_pose(0.0)
    core.set_pose(p0[0], p0[1] + 0.04, 0.0)

    deg_flags = []
    lam_ratios = []
    x_prior_diffs = []
    y_wall_errs = []

    t_imu = 0.0
    for step_i in range(15):
        t_s = step_i * 0.10
        t_e = t_s + 0.10
        while t_imu < t_e - 1e-9:
            t_imu = round(t_imu + 0.02, 4)
            core.update_wheel(t_imu, v_true)
            core.update_imu(t_imu, 0.0)

        scan_r = simulate_moving_scan(true_pose, t_s, -0.10, 0.0, bounds, rng, noise_std_m=0.005)
        # Mask ALL rays except those hitting the flat south wall (world angle in [-150, -30] deg)
        ks = np.arange(BINS, dtype=np.float64)
        ang = np.degrees(wrap_angle_vec(ANGLE_MIN + ks * ANGLE_INC))
        south_only = (ang >= -150.0) & (ang <= -30.0)
        scan_r = np.where(south_only, scan_r, np.inf).astype(np.float32)

        res_f = core.process_scan(scan_r, ANGLE_MIN, ANGLE_INC, t_s, SCAN_TIME, TIME_INC)
        xt, yt, _ = true_pose(t_e)
        deg_flags.append(res_f.degenerate_flag)
        lam_ratios.append(res_f.lambda_ratio)
        x_prior_diffs.append(abs(res_f.x - res_f.x_pred) * 100.0)
        y_wall_errs.append(abs(res_f.y - yt) * 100.0)

    assert all(deg_flags), f"Expected degenerate_flag=True on all frames, got {deg_flags}"
    assert max(lam_ratios) < 0.15, f"Expected lambda_ratio < 0.15, got {max(lam_ratios)}"
    assert max(x_prior_diffs) < 0.5, f"Along-wall X drifted away from wheel prior: {max(x_prior_diffs)} cm"
    assert y_wall_errs[-1] < 1.5, f"Wall-normal Y did not converge to wall: {y_wall_errs[-1]} cm"
    return {
        "degenerate_frames": f"{sum(deg_flags)}/{len(deg_flags)}",
        "lambda_ratio_mean": round(float(np.mean(lam_ratios)), 5),
        "along_wall_x_vs_wheel_prior_max_cm": round(float(max(x_prior_diffs)), 4),
        "wall_normal_y_final_err_cm": round(float(y_wall_errs[-1]), 2),
    }


def wrap_angle_vec(a: np.ndarray) -> np.ndarray:
    return np.arctan2(np.sin(a), np.cos(a))


def test_5_north_breach_30pct_and_clutter_and_speed() -> dict:
    """5. 30% north-wall breach + isolated chair-leg clutter: accuracy (<4cm, <1.5deg) & <15ms latency."""
    rng = np.random.default_rng(2026)
    grid, res, ox, oy = build_room_map(add_asymmetric_pillar=False)
    bounds = room_inner_bounds(grid, res, ox, oy)
    xmin, xmax, ymin, ymax = bounds

    # Wide north breach opening (~5.2 m wide out of 7.8 m north wall -> ~30% of 360 rays penetrate +1.2 m!)
    north_gap = (-2.6, 2.6)
    corridor_ymax = ymax + 1.25

    cfg = load_config_v5(overrides={"imu": {"gyro_scale_z": 0.9815}})
    core = LocalizerCoreV5(cfg)
    core.set_map(grid, res, ox, oy)

    v_true = 0.42
    w_true = 0.32
    raw_scale = 1.0 / 0.9815

    def true_pose(t: float) -> tuple[float, float, float]:
        x0, y0, yaw0 = -1.2, 0.6, 0.25
        yaw = yaw0 + w_true * t
        x = x0 + (v_true / w_true) * (math.sin(yaw) - math.sin(yaw0))
        y = y0 - (v_true / w_true) * (math.cos(yaw) - math.cos(yaw0))
        return (x, y, wrap_angle(yaw))

    core.update_wheel(0.0, v_true)
    core.update_imu(0.0, w_true * raw_scale)
    core.set_pose(*true_pose(0.0))

    pos_errs = []
    yaw_errs = []
    solve_times = []
    pen_ratios = []

    t_imu = 0.0
    for step_i in range(30):
        t_s = step_i * 0.10
        t_e = t_s + 0.10
        while t_imu < t_e - 1e-9:
            t_imu = round(t_imu + 0.02, 4)
            # Inject realistic 3% wheel slip + IMU noise
            core.update_wheel(t_imu, v_true * 0.97)
            core.update_imu(t_imu, w_true * raw_scale + float(rng.normal(0.0, 0.008)))

        scan_r = simulate_moving_scan(
            true_pose, t_s, -0.10, 0.0, bounds, rng,
            noise_std_m=0.012,
            north_gap_x=north_gap,
            corridor_ymax=corridor_ymax,
            clutter_clusters=14,
        )
        res_f = core.process_scan(scan_r, ANGLE_MIN, ANGLE_INC, t_s, SCAN_TIME, TIME_INC)
        xt, yt, yawt = true_pose(t_e)
        pos_errs.append(math.hypot(res_f.x - xt, res_f.y - yt))
        yaw_errs.append(abs(math.degrees(wrap_angle(res_f.yaw - yawt))))
        solve_times.append(res_f.solve_ms)
        pen_ratios.append(res_f.north_penetration_ratio)

    mean_pos_m = float(np.mean(pos_errs))
    max_pos_m = float(np.max(pos_errs))
    max_yaw_deg = float(np.max(yaw_errs))
    mean_ms = float(np.mean(solve_times))
    p95_ms = float(np.percentile(solve_times, 95))

    assert max_pos_m < 0.04, f"Position error exceeded 0.04m: max={max_pos_m:.4f}m"
    assert max_yaw_deg < 1.5, f"Yaw error exceeded 1.5 deg: max={max_yaw_deg:.3f}deg"
    assert mean_ms < 15.0, f"Mean solve_ms exceeded 15ms: {mean_ms:.2f}ms"
    return {
        "north_penetration_ratio_mean": round(float(np.mean(pen_ratios)), 3),
        "pos_rmse_m": round(float(np.sqrt(np.mean(np.square(pos_errs)))), 4),
        "pos_max_err_m": round(max_pos_m, 4),
        "yaw_max_err_deg": round(max_yaw_deg, 3),
        "solve_ms_mean": round(mean_ms, 2),
        "solve_ms_p95": round(p95_ms, 2),
    }


def test_6_anti_180_ambiguity_and_multiframe_voting() -> dict:
    """6. Symmetric bimodal (< 0.08 margin) -> AMBIGUOUS reject; real large jump commits after 4-frame vote."""
    rng = np.random.default_rng(99)

    # Part 6A: Purely symmetric 8.07x6.33 rectangle -> true pose and 180-deg twin have score margin ~ 0.00 < 0.08
    sym_grid, res, ox, oy = build_room_map(add_asymmetric_pillar=False)
    sym_bounds = room_inner_bounds(sym_grid, res, ox, oy)
    core_sym = LocalizerCoreV5(load_config_v5())
    core_sym.set_map(sym_grid, res, ox, oy)
    true_p = (1.10, -0.65, 0.35)
    core_sym.set_pose(*true_p)

    scan_sym = simulate_moving_scan(lambda _: true_p, 0.0, -0.10, 0.0, sym_bounds, rng, noise_std_m=0.005)
    rel_sym = core_sym.relocalize(scan_sym, ANGLE_MIN, ANGLE_INC, t_stamp=0.0, global_360=True)
    assert not rel_sym["ok"] and rel_sym["state"] == "AMBIGUOUS", f"Expected AMBIGUOUS on symmetric room, got {rel_sym}"
    # Verify pose was NOT corrupted to 180-deg twin
    assert abs(wrap_angle(core_sym.yaw - true_p[2])) < 0.01, "Pose jumped despite AMBIGUOUS!"

    # Part 6B: Asymmetric room where car was displaced by 0.48 m (> 0.40 m large-jump threshold)
    # Stage 2 (+/-0.55 m) finds the true peak unambiguously, and must vote 4 consecutive frames before committing!
    asym_grid, res, ox, oy = build_room_map(add_asymmetric_pillar=True)
    asym_bounds = room_inner_bounds(asym_grid, res, ox, oy)
    pboxes = pillar_world_boxes(res, ox, oy)
    core_vote = LocalizerCoreV5(load_config_v5(overrides={"imu": {"gyro_scale_z": 1.0}}))
    core_vote.set_map(asym_grid, res, ox, oy)

    displaced_true = (-1.60, -1.10, 0.20)
    # Start localizer 0.48 m off in X so jump_d = 0.48 m > 0.40 m triggers multi-frame voting!
    core_vote.update_wheel(0.0, 0.0)
    core_vote.update_imu(0.0, 0.0)
    core_vote.set_pose(displaced_true[0] + 0.48, displaced_true[1], displaced_true[2])

    vote_states = []
    vote_counts = []
    errs_after = []
    for k in range(5):
        tk = (k + 1) * 0.10
        core_vote.update_wheel(tk, 0.0)
        core_vote.update_imu(tk, 0.0)
        sc_k = simulate_moving_scan(
            lambda _: displaced_true, tk, -0.10, 0.0, asym_bounds, rng, noise_std_m=0.004, pillar_boxes=pboxes
        )
        rf = core_vote.process_scan(sc_k, ANGLE_MIN, ANGLE_INC, tk, SCAN_TIME, TIME_INC)
        vote_states.append(rf.state)
        vote_counts.append(rf.pending_jump_votes)
        errs_after.append(round(math.hypot(rf.x - displaced_true[0], rf.y - displaced_true[1]) * 100.0, 2))

    # Frames 0, 1, 2 (1st, 2nd, 3rd vote) must stay RECOVERY (~48 cm error, holding odom);
    # Frame 3 (4th vote) must commit -> TRACKING (< 2 cm error)!
    assert vote_states[:3] == ["RECOVERY", "RECOVERY", "RECOVERY"], f"Premature jump commit: {vote_states}"
    assert vote_states[3] == "TRACKING" and errs_after[3] < 2.5, (
        f"Failed to commit on 4th vote: states={vote_states}, errs={errs_after}"
    )
    return {
        "symmetric_global_state": rel_sym["state"],
        "symmetric_peak_margin": rel_sym["peak_margin"],
        "vote_frame_states": vote_states,
        "vote_frame_pending_counts": vote_counts,
        "vote_frame_pos_err_cm": errs_after,
    }


def test_7_v501_patches() -> dict:
    """7. v5.0.1 patches: single-thread BLAS, imu_frozen bias freeze & widened yaw, cv_damped, wheel_ref_to_base_x."""
    import os

    assert os.environ.get("OMP_NUM_THREADS") == "1" and os.environ.get("OPENBLAS_NUM_THREADS") == "1"
    rng = np.random.default_rng(501)
    grid, res, ox, oy = build_room_map(add_asymmetric_pillar=True)
    bounds = room_inner_bounds(grid, res, ox, oy)
    pboxes = pillar_world_boxes(res, ox, oy)

    # (A) imu_frozen: learn bias=0.02, then feed dead I:0 stream (gz=0.0, acc_norm=0.0) while car turns at 90 deg/s!
    cfg = load_config_v5(overrides={"imu": {"gyro_bias_init": 0.020}})
    core = LocalizerCoreV5(cfg)
    core.set_map(grid, res, ox, oy)
    w_turn = math.radians(90.0)  # 9 deg per 100ms scan -> needs widened +-20 deg window when imu_frozen!
    v_move = 0.40

    def true_pose(t: float) -> tuple[float, float, float]:
        x0, y0 = -0.6, -0.5
        yaw = w_turn * t
        return (
            x0 + (v_move / w_turn) * math.sin(yaw),
            y0 + (v_move / w_turn) * (1.0 - math.cos(yaw)),
            wrap_angle(yaw),
        )

    core.set_pose(*true_pose(0.0))
    t_imu = 0.0
    errs = []
    for step_i in range(10):
        t_s = step_i * 0.10
        t_e = t_s + 0.10
        while t_imu < t_e - 1e-9:
            t_imu = round(t_imu + 0.02, 4)
            # Dead IMU (acc_norm=0.0, gz=0.0) AND no wheel odom (wheel_stale=True -> cv_damped active!)
            core.update_imu(t_imu, 0.0, acc_norm_mps2=0.0)
        sc = simulate_moving_scan(true_pose, t_s, -0.10, 0.0, bounds, rng, noise_std_m=0.004, pillar_boxes=pboxes)
        rf = core.process_scan(sc, ANGLE_MIN, ANGLE_INC, t_s, SCAN_TIME, TIME_INC)
        # Without working IMU to deskew 100ms rolling shutter, scan measures mid-shutter (t_s + 0.05s) pose
        xt, yt, _ = true_pose(t_s + 0.05)
        errs.append(math.hypot(rf.x - xt, rf.y - yt) * 100.0)

    assert core.gyro.imu_frozen, "Expected imu_frozen=True on dead acc_norm=0.0 stream"
    assert abs(core.gyro.bias_z - 0.020) < 1e-6, f"Bias was corrupted during imu_frozen: {core.gyro.bias_z}"
    assert max(errs) < 6.5 and float(np.mean(errs)) < 4.8, (
        f"Turn tracking failed under imu_frozen + wheel_stale: max_err={max(errs)}cm"
    )
    assert core.cv_vx > 0.20, f"cv_damped failed to estimate forward velocity when wheel_stale: cv_vx={core.cv_vx}"

    # (B) wheel_ref_to_base_x lateral coupling check
    core_rb = LocalizerCoreV5(load_config_v5(overrides={"wheel_and_deskew": {"wheel_ref_to_base_x": 0.13}}))
    core_rb.update_wheel(0.0, 0.0)
    core_rb.update_imu(0.0, 0.0, acc_norm_mps2=9.81)
    core_rb.update_wheel(0.10, 0.0)
    core_rb.update_imu(0.10, 1.0 / 0.9815, acc_norm_mps2=9.81)  # omega_cal = 1.0 rad/s, dt = 0.10 s
    assert core_rb.odom.y > 0.010, f"wheel_ref_to_base_x lateral displacement missing: y={core_rb.odom.y}"

    return {
        "blas_single_thread": True,
        "imu_frozen_detected": core.gyro.imu_frozen,
        "frozen_bias_preserved": round(core.gyro.bias_z, 4),
        "dead_imu_no_wheel_turn_max_err_cm": round(float(max(errs)), 2),
        "cv_damped_est_vx_mps": round(core.cv_vx, 3),
        "wheel_ref_lateral_coupling_m": round(core_rb.odom.y, 4),
    }



def test_8_deadlock_cv_decay_lost_self_heal_and_initialpose() -> dict:
    """Test 8: Deadlock reproduction (stale cv_vx + out-of-window loss) -> cv_vx zeroing -> LOST split -> rate-limited self-heal -> /initialpose instant unlock."""
    cfg = load_config_v5()
    cfg["recovery"]["lost_streak_threshold"] = 6
    cfg["recovery"]["self_heal_interval_s"] = 0.50
    cfg["recovery"]["self_heal_confirm_frames"] = 2

    grid, res, ox, oy = build_room_map(width_m=5.2, height_m=3.8, add_asymmetric_pillar=False)
    # Add two asymmetric interior obstacle boxes so 360-deg global self-heal has a unique unambiguous peak
    # Make room strongly L-shaped (fill SE corner) so 360-deg global self-heal has a unique unambiguous peak
    ib1 = (0.3, 2.5, -1.8, -0.1)
    c0, c1 = int(round((ib1[0] - ox) / res)), int(round((ib1[1] - ox) / res))
    r0, r1 = int(round((ib1[2] - oy) / res)), int(round((ib1[3] - oy) / res))
    grid[r0 : r1 + 1, c0 : c1 + 1] = 100
    bounds = room_inner_bounds(grid, res, ox, oy)
    rng_gen = np.random.default_rng(2026)
    pboxes = [ib1]

    core = LocalizerCoreV5(cfg)
    core.set_map(grid, res, ox, oy)

    # 1. Start locked at p_init
    p_init = (-1.5, 0.8, 0.15)
    core.set_pose(*p_init)
    t = 10.0
    for _ in range(3):
        t += 0.10
        core.update_imu(t, 0.0, acc_norm_mps2=9.81)
        rng = simulate_moving_scan(lambda _t: p_init, t, -0.10, 0.0, bounds, rng_gen, pillar_boxes=pboxes)
        r = core.process_scan(rng, 0.0, -math.tau / 450.0, t_stamp=t, scan_time=0.10)
        assert r.hit_rate >= 0.85, f"Initial lock failed: {r}"

    # 2. Inject stale cv_vx = 0.52 m/s and teleport car far outside local S3 window (wheel_stale=True)
    core.cv_vx = 0.52
    p_true = (-0.4, 0.5, math.radians(120.0))
    saw_lost = False
    cv_zeroed_quickly = False
    fast_skip_seen = False
    healed = False
    cv_trace = []
    pos_err = 99.0
    yaw_err = 180.0

    for step in range(30):
        t += 0.10
        core.update_imu(t, 0.0, acc_norm_mps2=9.81)
        rng = simulate_moving_scan(lambda _t: p_true, t, -0.10, 0.0, bounds, rng_gen, pillar_boxes=pboxes)
        r = core.process_scan(rng, 0.0, -math.tau / 450.0, t_stamp=t, scan_time=0.10)
        cv_trace.append(round(r.cv_vx_mps, 4))
        if r.state == "LOST":
            saw_lost = True
        if step <= 6 and r.cv_vx_mps == 0.0:
            cv_zeroed_quickly = True
        if r.stage == 4 and r.state == "LOST" and r.solve_ms < 25.0:
            fast_skip_seen = True
        pos_err = math.hypot(r.x - p_true[0], r.y - p_true[1])
        yaw_err = math.degrees(abs(wrap_angle(r.yaw - p_true[2])))
        if r.state in ("TRACKING", "WHEEL_STALE") and pos_err < 0.12 and yaw_err < 5.0:
            healed = True
            break

    assert saw_lost, "Expected LOST state when out of local window"
    assert cv_zeroed_quickly, f"cv_vx did not decay to 0 quickly: {cv_trace[:8]}"
    assert fast_skip_seen, "Expected rate-limited fast-skip frames during LOST"
    assert healed, f"Self-healing failed to recover pose; last=({r.x:.2f},{r.y:.2f},{math.degrees(r.yaw):.1f}deg, state={r.state}, sc={r.score:.3f}, m={r.peak_margin:.3f})"
    assert abs(core.cv_vx) < 1e-6, f"cv_vx not zeroed after self-heal commit: {core.cv_vx}"

    # 3. Verify /initialpose (set_pose) instantly unlocks and resets all deadlock counters
    core.cv_vx = 0.45
    core._poor_streak = 12
    core._reject_streak = 15
    core._self_heal_votes = 1
    core.set_pose(*p_init, reset_votes=True)
    assert core.cv_vx == 0.0 and core._poor_streak == 0 and core._reject_streak == 0 and core._self_heal_votes == 0

    return {
        "cv_trace_first_6": cv_trace[:6],
        "healed_pos_err_cm": round(pos_err * 100.0, 2),
        "healed_yaw_err_deg": round(yaw_err, 2),
        "fast_skip_ok": fast_skip_seen,
        "initialpose_reset_ok": True,
    }


def main() -> None:
    print("=" * 74)
    print("VoxGuard Localizer v5.0.1 — Offline Quantitative Verification Suite (8 Tests)")
    print("=" * 74)
    t0 = time.perf_counter()

    tests = [
        ("Test 1: Gyro Scale (+1.89% -> 0.9815) & Stationary Bias", test_1_gyro_scale_and_bias),
        ("Test 2: 100 ms Rolling-Shutter Motion Deskew (0.5m/s + 1.0rad/s)", test_2_motion_deskew_100ms),
        ("Test 3: Rear LiDAR Lever Arm (x=-0.10m) Rapid 180-deg Turn", test_3_lever_arm_180_turn),
        ("Test 4: Flat-Wall Degeneracy Eigen-Projection", test_4_flat_wall_degeneracy_projection),
        ("Test 5: 30% North Breach + Chair Clutter + Latency (<15ms)", test_5_north_breach_30pct_and_clutter_and_speed),
        ("Test 6: Anti-180 Bimodal AMBIGUOUS Gate & 4-Frame Jump Voting", test_6_anti_180_ambiguity_and_multiframe_voting),
        ("Test 7: v5.0.1 Patches (BLAS=1, imu_frozen, cv_damped, wheel_ref_x)", test_7_v501_patches),
        ("Test 8: Deadlock cv_vx Decay, LOST Split, Self-Heal & InitialPose", test_8_deadlock_cv_decay_lost_self_heal_and_initialpose),
    ]

    all_ok = True
    for title, fn in tests:
        ts = time.perf_counter()
        try:
            metrics = fn()
            dt = (time.perf_counter() - ts) * 1000.0
            print(f"\n[PASS] {title}  ({dt:.0f} ms)")
            for k, v in metrics.items():
                print(f"   - {k}: {v}")
        except Exception as exc:
            all_ok = False
            print(f"\n[FAIL] {title}: {exc}")
            raise

    total_s = time.perf_counter() - t0
    print("\n" + "=" * 74)
    print(f"ALL 8 OFFLINE TESTS PASSED ({total_s:.2f} s total)")
    print("=" * 74)
    if not all_ok:
        sys.exit(1)


if __name__ == "__main__":
    main()
