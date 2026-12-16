#!/usr/bin/env python3
"""
VoxGuard Offline Curve Lane Detection Benchmark (No Track Required).

Generates 4 synthetic perspective track scenes (with known ground-truth centerlines,
perspective projection via inverse IPM, floor glare patches, and Gaussian noise):
  1. straight                  — straight track with slight lateral offset
  2. s_curve                   — high-curvature S-curve
  3. sharp_90_curve            — sharp 90-degree turn
  4. sharp_single_side_dropout — sharp turn with right lane boundary outside FOV

Runs CurveLaneDetector on all scenes, prints lateral error (px), lock state,
success rate, and per-frame latency (ms), and saves split-screen visualizations
to vision_lane/offline_preview/.
"""

from __future__ import annotations

import math
from pathlib import Path
import sys
import time
from typing import Callable, Dict, List, Tuple

import cv2
import numpy as np

THIS_DIR = Path(__file__).resolve().parent
REPO_ROOT = THIS_DIR.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from perception.lane_vision.algo.curve_fitter import CurveLaneDetector, load_lane_config


def synthesize_perspective_scene(
    cfg: Dict,
    center_fn: Callable[[np.ndarray], np.ndarray],
    lane_width_px: float = 268.0,
    drop_right: bool = False,
    seed: int = 42,
) -> Tuple[np.ndarray, float]:
    """Render a 640x480 perspective road scene from BEV ground-truth centerline."""
    rng = np.random.default_rng(seed)
    w, h = 640, 480
    ipm = cfg["ipm"]
    bev_w, bev_h = int(ipm["bev_width"]), int(ipm["bev_height"])

    src_norm = np.asarray(ipm["src_norm"], dtype=np.float32)
    dst_norm = np.asarray(ipm["dst_norm"], dtype=np.float32)
    src = np.stack([src_norm[:, 0] * w, src_norm[:, 1] * h], axis=1).astype(np.float32)
    dst = np.stack([dst_norm[:, 0] * bev_w, dst_norm[:, 1] * bev_h], axis=1).astype(np.float32)
    Minv = cv2.getPerspectiveTransform(dst, src)

    # Dark rubber/asphalt track base in BEV
    bev = np.full((bev_h, bev_w, 3), (42, 44, 48), dtype=np.uint8)
    ys = np.arange(0, bev_h, dtype=np.float32)
    cx = center_fn(ys)
    lx = cx - lane_width_px * 0.5
    rx = cx + lane_width_px * 0.5

    # Draw left yellow line (BGR: 0, 220, 245) & right white line (BGR: 245, 245, 245)
    l_pts = np.stack([lx, ys], axis=1).astype(np.int32)
    cv2.polylines(bev, [l_pts.reshape((-1, 1, 2))], False, (20, 225, 250), 10, cv2.LINE_AA)

    if not drop_right:
        r_pts = np.stack([rx, ys], axis=1).astype(np.int32)
        cv2.polylines(bev, [r_pts.reshape((-1, 1, 2))], False, (245, 245, 245), 10, cv2.LINE_AA)

    # Add synthetic overhead fluorescent glare patch on road surface
    glare = np.zeros((bev_h, bev_w), dtype=np.float32)
    cv2.ellipse(glare, (int(bev_w * 0.52), int(bev_h * 0.48)), (65, 28), 12, 0, 360, 1.0, -1)
    glare = cv2.GaussianBlur(glare, (51, 51), 0)
    bev = np.clip(bev.astype(np.float32) + glare[:, :, None] * 75.0, 0, 255).astype(np.uint8)

    # Warp BEV back to 640x480 perspective camera view
    frame = np.full((h, w, 3), (62, 66, 72), dtype=np.uint8)
    # Upper wall / background
    frame[: int(h * 0.56), :] = (95, 102, 110)
    warped = cv2.warpPerspective(bev, Minv, (w, h), flags=cv2.INTER_LINEAR)
    mask = cv2.warpPerspective(np.full((bev_h, bev_w), 255, dtype=np.uint8), Minv, (w, h)) > 0
    frame[mask] = warped[mask]

    # Add mild sensor Gaussian noise
    noise = rng.normal(0.0, 4.5, frame.shape).astype(np.float32)
    frame = np.clip(frame.astype(np.float32) + noise, 0, 255).astype(np.uint8)

    y_eval = float(bev_h * float(cfg["sliding_window"]["lookahead_y_ratio"]))
    gt_cx = float(center_fn(np.array([y_eval], dtype=np.float32))[0])
    gt_offset_px = gt_cx - (bev_w * 0.5)
    return frame, gt_offset_px


def run_benchmark() -> int:
    cfg = load_lane_config()
    bev_w = float(cfg["ipm"]["bev_width"])
    bev_h = float(cfg["ipm"]["bev_height"])
    half_w = bev_w * 0.5

    scenarios: List[Tuple[str, Callable[[np.ndarray], np.ndarray], bool]] = [
        (
            "01_straight",
            lambda y: np.full_like(y, half_w + 18.0),
            False,
        ),
        (
            "02_s_curve",
            lambda y: half_w + 48.0 * np.sin((y / bev_h) * math.pi * 1.45 - 0.4),
            False,
        ),
        (
            "03_sharp_90_curve",
            lambda y: half_w + 0.00115 * ((bev_h - y) ** 2) - 20.0,
            False,
        ),
        (
            "04_sharp_single_side_dropout",
            lambda y: half_w + 0.00095 * ((bev_h - y) ** 2) + 35.0,
            True,
        ),
    ]

    out_dir = THIS_DIR / "offline_preview"
    out_dir.mkdir(parents=True, exist_ok=True)

    detector = CurveLaneDetector(cfg)
    passed = 0
    latencies: List[float] = []
    errors: List[float] = []

    print(f"{'Scenario':<30} {'Lock':<10} {'GT_off':>8} {'Pred_off':>9} {'Err(px)':>8} {'Time(ms)':>9}")
    print("-" * 80)

    for idx, (name, fn, drop_right) in enumerate(scenarios, start=1):
        detector.reset_state()
        frame, gt_off = synthesize_perspective_scene(cfg, fn, drop_right=drop_right, seed=100 + idx)

        # Warmup 1 frame + measure 5 frames for stable timing
        vis, state = detector.process(frame, fps=30.0)
        t_runs = []
        for _ in range(5):
            t0 = time.perf_counter()
            vis, state = detector.process(frame, fps=30.0)
            t_runs.append((time.perf_counter() - t0) * 1000.0)

        avg_ms = float(np.mean(t_runs))
        latencies.append(avg_ms)
        err_px = abs(float(state["offset_px"]) - gt_off) if state["detected"] else 999.0
        errors.append(err_px)
        ok = bool(state["detected"]) and err_px <= 22.0
        if ok:
            passed += 1

        out_path = out_dir / f"{name}.png"
        cv2.imwrite(str(out_path), vis)
        print(
            f"{name:<30} {state['lock_state']:<10} {gt_off:>+8.1f} {state['offset_px']:>+9.1f} "
            f"{err_px:>8.1f} {avg_ms:>9.2f}"
        )

    print("-" * 80)
    print(
        f"SUMMARY: passed={passed}/{len(scenarios)} ({passed * 100.0 / len(scenarios):.0f}%) | "
        f"mean_err={float(np.mean(errors)):.2f}px | mean_infer={float(np.mean(latencies)):.2f}ms"
    )
    print(f"PREVIEWS SAVED TO: {out_dir}")
    return 0 if passed == len(scenarios) else 1


if __name__ == "__main__":
    raise SystemExit(run_benchmark())
