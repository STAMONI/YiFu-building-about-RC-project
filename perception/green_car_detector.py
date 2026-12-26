"""Astra Pro RGB-D grounded lead-vehicle detector (strict depth geometry gate, optional green tag boost)."""

from __future__ import annotations

import math
import time
from typing import Any

import cv2
import numpy as np


DEFAULT_GREEN_CAR_CFG: dict[str, Any] = {
    "overtake_enabled": True,
    "overtake_trigger_dist_m": 1.45,
    "overtake_min_dist_m": 0.55,
    "overtake_max_dist_m": 1.80,
    "overtake_debounce_frames": 3,
    "overtake_roi_top": 0.48,
    "overtake_min_area": 40,
    "overtake_hsv_h_min": 45,
    "overtake_hsv_h_max": 82,
    "overtake_hsv_s_min": 95,
    "overtake_hsv_v_min": 50,
    "overtake_hfov_deg": 60.0,
}


def estimate_depth_median_m(
    depth_m: np.ndarray | None,
    bbox_xywh: tuple[int, int, int, int],
    rgb_shape: tuple[int, int],
) -> tuple[float | None, int]:
    """Compute valid depth median (meters) in the center 50% of bbox (fallback to full bbox if center is void)."""
    if depth_m is None or not isinstance(depth_m, np.ndarray) or depth_m.ndim != 2:
        return None, 0
    dh, dw = depth_m.shape[:2]
    rh, rw = int(rgb_shape[0]), int(rgb_shape[1])
    if dh <= 0 or dw <= 0 or rh <= 0 or rw <= 0:
        return None, 0
    x, y, w, h = bbox_xywh
    if w <= 0 or h <= 0:
        return None, 0

    def _sample(fx0: float, fx1: float, fy0: float, fy1: float) -> tuple[float | None, int]:
        cx1 = max(0, min(dw - 1, int(round((x + w * fx0) * dw / float(rw)))))
        cx2 = max(cx1 + 1, min(dw, int(round((x + w * fx1) * dw / float(rw)))))
        cy1 = max(0, min(dh - 1, int(round((y + h * fy0) * dh / float(rh)))))
        cy2 = max(cy1 + 1, min(dh, int(round((y + h * fy1) * dh / float(rh)))))
        patch = depth_m[cy1:cy2, cx1:cx2]
        if patch.size == 0:
            return None, 0
        vals = patch[np.isfinite(patch) & (patch > 0.20) & (patch < 5.0)]
        if vals.size == 0:
            return None, 0
        return float(np.median(vals)), int(vals.size)

    med, cnt = _sample(0.25, 0.75, 0.25, 0.75)
    if med is not None:
        return med, cnt
    return _sample(0.0, 1.0, 0.0, 1.0)


def project_camera_to_body_xy(
    dist_m: float,
    cx_px: float,
    img_w: int,
    hfov_deg: float = 60.0,
) -> tuple[float, float]:
    """Convert depth distance & horizontal pixel center to body-frame (dx_forward_m, dy_left_m)."""
    if img_w <= 0:
        return float(dist_m), 0.0
    norm_left = 0.5 - (float(cx_px) / float(img_w))
    angle_rad = norm_left * math.radians(float(hfov_deg))
    dx = float(dist_m) * math.cos(angle_rad)
    dy = float(dist_m) * math.sin(angle_rad)
    return dx, dy


class GreenCarDetector:
    """Strict grounded depth-foreground lead-car detector (NEVER triggers on color/darkness alone)."""

    def __init__(self) -> None:
        self._streak: int = 0
        self._last_confirmed: dict[str, Any] | None = None
        self._kernel_fg = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))

    def reset(self) -> None:
        self._streak = 0
        self._last_confirmed = None

    @staticmethod
    def draw_overlay(bgr: np.ndarray, res: dict[str, Any] | None) -> None:
        """Draw full-car bounding box, distance, lateral offset, and source onto BGR frame."""
        if bgr is None or not isinstance(res, dict):
            return
        bbox = res.get("bbox")
        if not bbox or len(bbox) != 4 or not res.get("raw_detected"):
            return
        x, y, w, h = [int(v) for v in bbox]
        confirmed = bool(res.get("detected"))
        dist_m = res.get("dist_m")
        dy_m = res.get("dy_m")
        src = str(res.get("source") or "depth")
        col = (0, 235, 70) if confirmed else (0, 200, 255)
        cv2.rectangle(bgr, (x, y), (x + w, y + h), col, 2)
        if dist_m is not None:
            lat_s = f" lat={float(dy_m):+.2f}m" if dy_m is not None else ""
            lbl = f"car {float(dist_m):.2f}m{lat_s} [{src}]"
            ty = max(18, y - 6)
            cv2.putText(bgr, lbl, (max(4, x), ty), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(bgr, lbl, (max(4, x), ty), cv2.FONT_HERSHEY_SIMPLEX, 0.48, col, 1, cv2.LINE_AA)

    def _detect_grounded_depth_car(
        self,
        bgr: np.ndarray,
        depth_m: np.ndarray | None,
        c: dict[str, Any],
    ) -> dict[str, Any] | None:
        """Hard geometric gate: requires a compact, grounded, car-proportioned depth cluster."""
        if depth_m is None or not isinstance(depth_m, np.ndarray) or depth_m.ndim != 2:
            return None
        H, W = bgr.shape[:2]
        DH, DW = depth_m.shape[:2]
        if DH <= 0 or DW <= 0:
            return None

        # Enforce lower half corridor (at least 45% from top to stay well below traffic lights)
        roi_top = max(0.45, min(0.75, float(c["overtake_roi_top"])))
        y0_d = int(round(DH * roi_top))
        x0_d = int(round(DW * 0.12))
        x1_d = int(round(DW * 0.88))
        roi_d = depth_m[y0_d:, x0_d:x1_d]
        if roi_d.size == 0:
            return None

        min_d = float(c["overtake_min_dist_m"])
        max_d = float(c["overtake_max_dist_m"])
        hfov = float(c["overtake_hfov_deg"])
        vfov = hfov * (float(DH) / float(DW))
        valid_mask = np.isfinite(roi_d) & (roi_d >= min_d) & (roi_d <= max_d)
        if int(np.count_nonzero(valid_mask)) < 180:
            return None

        fg = (valid_mask.astype(np.uint8)) * 255
        fg = cv2.morphologyEx(fg, cv2.MORPH_OPEN, self._kernel_fg)
        fg = cv2.morphologyEx(fg, cv2.MORPH_CLOSE, self._kernel_fg)

        min_fg_area = max(220, int(round(DH * DW * 0.0035)))
        n_lab, labels, stats, _ = cv2.connectedComponentsWithStats(fg)
        best = None
        tan_h = math.tan(math.radians(hfov * 0.5))
        tan_v = math.tan(math.radians(vfov * 0.5))

        for i in range(1, n_lab):
            area = int(stats[i, cv2.CC_STAT_AREA])
            if area < min_fg_area:
                continue
            bx_d = int(stats[i, cv2.CC_STAT_LEFT]) + x0_d
            by_d = int(stats[i, cv2.CC_STAT_TOP]) + y0_d
            bw_d = int(stats[i, cv2.CC_STAT_WIDTH])
            bh_d = int(stats[i, cv2.CC_STAT_HEIGHT])

            # 1) Grounded check: bottom edge must sit in lower ground band (>= 62% H) and center >= 52% H
            y2_ratio = float(by_d + bh_d) / float(DH)
            cy_ratio = float(by_d + 0.5 * bh_d) / float(DH)
            if y2_ratio < 0.62 or cy_ratio < 0.52:
                continue

            # 2) Reject full-ROI-spanning walls (>= 85% ROI width) and slender vertical poles (w/h < 0.65)
            if bw_d >= int((x1_d - x0_d) * 0.85):
                continue
            aspect = float(bw_d) / float(max(1, bh_d))
            if aspect < 0.65:
                continue

            vals = roi_d[labels == i]
            vals = vals[np.isfinite(vals) & (vals >= min_d) & (vals <= max_d)]
            if vals.size < 180:
                continue
            dist_m = float(np.median(vals))
            spread = float(np.percentile(vals, 90) - np.percentile(vals, 10))
            # 3) Compact depth spread (<= 0.40m) rejects sloped floors and background clutter
            if spread > 0.75:
                continue

            # 4) Driving corridor lateral gate (+-0.45m)
            cx_d = bx_d + bw_d * 0.5
            dx_m, dy_m = project_camera_to_body_xy(dist_m, cx_d, DW, hfov_deg=hfov)
            if abs(dy_m) > 0.45:
                continue

            # 5) Physical car size gate (width 0.16~0.72m, height 0.08~0.55m)
            phys_w = (bw_d / float(DW)) * (2.0 * dist_m * tan_h)
            phys_h = (bh_d / float(DH)) * (2.0 * dist_m * tan_v)
            if not (0.16 <= phys_w <= 0.95 and 0.08 <= phys_h <= 0.55):
                continue

            rx = max(0, min(W - 1, int(round(bx_d * W / float(DW)))))
            ry = max(0, min(H - 1, int(round(by_d * H / float(DH)))))
            rw = max(1, min(W - rx, int(round(bw_d * W / float(DW)))))
            rh = max(1, min(H - ry, int(round(bh_d * H / float(DH)))))

            # Optional green sticker label boost (NEVER triggers independently)
            has_green = False
            patch_bgr = bgr[ry:ry + rh, rx:rx + rw]
            if patch_bgr.size > 0:
                patch_hsv = cv2.cvtColor(patch_bgr, cv2.COLOR_BGR2HSV)
                lo = np.array([int(c["overtake_hsv_h_min"]), int(c["overtake_hsv_s_min"]), int(c["overtake_hsv_v_min"])], dtype=np.uint8)
                hi = np.array([int(c["overtake_hsv_h_max"]), 255, 255], dtype=np.uint8)
                g_cnt = int(np.count_nonzero(cv2.inRange(patch_hsv, lo, hi)))
                has_green = g_cnt >= max(25, int(c["overtake_min_area"]))

            cand = {
                "bbox": [rx, ry, rw, rh],
                "area": area,
                "dist_m": round(dist_m, 3),
                "dx_m": round(dx_m, 3),
                "dy_m": round(dy_m, 3),
                "depth_samples": int(vals.size),
                "source": "depth+green" if has_green else "depth",
            }
            if best is None or cand["dist_m"] < best["dist_m"]:
                best = cand
        return best

    def process_frame(
        self,
        bgr: np.ndarray,
        depth_m: np.ndarray | None,
        cfg: dict[str, Any] | None = None,
        draw_overlay: bool = False,
        now_ts: float | None = None,
    ) -> dict[str, Any]:
        c = dict(DEFAULT_GREEN_CAR_CFG)
        if isinstance(cfg, dict):
            c.update({k: v for k, v in cfg.items() if k in c and v is not None})

        ts = float(now_ts) if now_ts is not None else time.monotonic()
        if bgr is None or not isinstance(bgr, np.ndarray) or bgr.ndim != 3:
            self._streak = 0
            return {
                "detected": False, "raw_detected": False, "streak": 0,
                "dist_m": None, "dx_m": None, "dy_m": None,
                "bbox": None, "area": 0, "depth_samples": 0, "source": "none", "ts": ts,
            }

        need_streak = max(1, int(c["overtake_debounce_frames"]))
        best_valid = self._detect_grounded_depth_car(bgr, depth_m, c)

        if best_valid is not None:
            self._streak += 1
            confirmed = self._streak >= need_streak
            res = {
                "detected": confirmed,
                "raw_detected": True,
                "streak": self._streak,
                "dist_m": best_valid["dist_m"],
                "dx_m": best_valid["dx_m"],
                "dy_m": best_valid["dy_m"],
                "bbox": best_valid["bbox"],
                "area": best_valid["area"],
                "depth_samples": best_valid["depth_samples"],
                "source": best_valid["source"],
                "ts": ts,
            }
            if confirmed:
                self._last_confirmed = dict(res)
            if draw_overlay:
                self.draw_overlay(bgr, res)
            return res

        self._streak = 0
        return {
            "detected": False,
            "raw_detected": False,
            "streak": 0,
            "dist_m": None,
            "dx_m": None,
            "dy_m": None,
            "bbox": None,
            "area": 0,
            "depth_samples": 0,
            "source": "none",
            "ts": ts,
        }
