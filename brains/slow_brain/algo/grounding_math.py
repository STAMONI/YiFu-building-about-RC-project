"""Pure-math 3D semantic grounding helpers (no rclpy dependency).

Provides:
  - Center-40% valid depth median extraction from 16UC1 (mm) or 32FC1 (m) depth images
  - Pinhole camera back-projection (u, v, Z) -> optical frame (X, Y, Z) in meters
"""

from __future__ import annotations

from typing import Optional, Tuple

import numpy as np


def extract_bbox_center_depth_m(
    depth_img: np.ndarray,
    bbox_xyxy: Tuple[int, int, int, int],
    rgb_shape: Tuple[int, int],
    center_ratio: float = 0.40,
    min_depth_m: float = 0.15,
    max_depth_m: float = 8.0,
) -> Optional[float]:
    """Extract robust median depth (meters) from the inner center_ratio patch of a BBox."""
    if depth_img is None or depth_img.size == 0:
        return None
    dh, dw = depth_img.shape[:2]
    rh, rw = int(rgb_shape[0]), int(rgb_shape[1])
    if rh <= 0 or rw <= 0:
        return None

    x1, y1, x2, y2 = bbox_xyxy
    sx, sy = dw / float(rw), dh / float(rh)
    cx = 0.5 * (x1 + x2) * sx
    cy = 0.5 * (y1 + y2) * sy
    hw = max(2.0, 0.5 * (x2 - x1) * sx * center_ratio)
    hh = max(2.0, 0.5 * (y2 - y1) * sy * center_ratio)

    ix1 = max(0, int(round(cx - hw)))
    ix2 = min(dw, int(round(cx + hw)) + 1)
    iy1 = max(0, int(round(cy - hh)))
    iy2 = min(dh, int(round(cy + hh)) + 1)
    if ix2 <= ix1 or iy2 <= iy1:
        return None

    patch = depth_img[iy1:iy2, ix1:ix2].astype(np.float64)
    if depth_img.dtype == np.uint16:
        patch = patch * 0.001  # mm -> m

    valid = patch[np.isfinite(patch) & (patch >= min_depth_m) & (patch <= max_depth_m)]
    if valid.size < 3:
        return None
    return float(np.median(valid))


def backproject_pixel_to_optical(
    u: float,
    v: float,
    depth_m: float,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
) -> Tuple[float, float, float]:
    """Back-project pixel (u, v) and depth_m into camera optical frame (X, Y, Z) in meters."""
    if fx <= 1e-6 or fy <= 1e-6 or depth_m <= 0.0:
        raise ValueError("Invalid camera intrinsics or non-positive depth")
    x = (u - cx) * depth_m / fx
    y = (v - cy) * depth_m / fy
    z = float(depth_m)
    return float(x), float(y), z
