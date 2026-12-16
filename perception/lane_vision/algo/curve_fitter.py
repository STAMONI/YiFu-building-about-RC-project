"""Pure-algorithm curve-resilient lane detector (no rclpy dependency).

Can be run directly on Windows laptops or Jetson Orin for offline tuning.
Pipeline:
  1. Adaptive HLS/LAB + Sobel-X binarization (glare-resistant)
  2. 4-point Inverse Perspective Mapping (IPM)
  3. 9-layer sliding window + quadratic polynomial fit (x = a*y^2 + b*y + c) + warm start
  4. Sharp-curve single-side fallback via calibrated lane_width_px (dashed line)
  5. Split-screen visualization (unwarped green lane + BEV sliding windows & HUD)
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import time
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np

try:
    import yaml  # type: ignore
except Exception:
    yaml = None


DEFAULT_CFG: Dict[str, Any] = {
    "camera": {
        "sensor_id": 0,
        "sensor_mode": 4,
        "width": 640,
        "height": 480,
        "fps": 30,
        "flip_method": 2,
    },
    "ipm": {
        "src_norm": [[0.22, 0.56], [0.78, 0.56], [0.98, 0.96], [0.02, 0.96]],
        "dst_norm": [[0.22, 0.00], [0.78, 0.00], [0.78, 1.00], [0.22, 1.00]],
        "bev_width": 480,
        "bev_height": 360,
    },
    "threshold": {
        "white_l_min": 185,
        "white_s_max": 70,
        "yellow_b_min": 145,
        "yellow_s_min": 75,
        "sobel_x_min": 32,
        "sobel_x_max": 255,
        "dark_tape_mode": False,
        "dark_l_max": 72,
    },
    "sliding_window": {
        "n_windows": 9,
        "margin_px": 52,
        "minpix_recenter": 35,
        "min_lane_pixels": 180,
        "lane_width_px": 268.0,
        "lookahead_y_ratio": 0.72,
        "ema_alpha": 0.45,
        "warm_start_margin": 45,
    },
    "safety": {
        "enable_control": False,
    },
}


def load_lane_config(path: Optional[Path] = None) -> Dict[str, Any]:
    cfg = json.loads(json.dumps(DEFAULT_CFG))
    if path is None:
        path = Path(__file__).resolve().parent.parent / "config" / "lane_params.yaml"
    if path.is_file() and yaml is not None:
        try:
            loaded = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
            if isinstance(loaded, dict):
                for k, v in loaded.items():
                    if isinstance(v, dict) and isinstance(cfg.get(k), dict):
                        cfg[k].update(v)
                    else:
                        cfg[k] = v
        except Exception:
            pass
    return cfg


def _draw_dashed_polyline(
    img: np.ndarray,
    pts: np.ndarray,
    color: Tuple[int, int, int],
    thickness: int = 3,
    dash_step: int = 14,
) -> None:
    if len(pts) < 2:
        return
    for i in range(0, len(pts) - 1, dash_step * 2):
        seg = pts[i : min(len(pts), i + dash_step)]
        if len(seg) >= 2:
            cv2.polylines(img, [seg.reshape((-1, 1, 2))], False, color, thickness, cv2.LINE_AA)


class CurveLaneDetector:
    """Curve-resilient IPM + 9-layer sliding window + quadratic polynomial lane detector."""

    def __init__(self, cfg: Optional[Dict[str, Any]] = None) -> None:
        self.cfg = cfg if cfg is not None else load_lane_config()
        ipm = self.cfg["ipm"]
        self.bev_w = int(ipm["bev_width"])
        self.bev_h = int(ipm["bev_height"])
        self.src_norm = np.asarray(ipm["src_norm"], dtype=np.float32)
        self.dst_norm = np.asarray(ipm["dst_norm"], dtype=np.float32)

        self._cached_shape: Optional[Tuple[int, int]] = None
        self._M: Optional[np.ndarray] = None
        self._Minv: Optional[np.ndarray] = None
        self._src_pts: Optional[np.ndarray] = None

        self._prev_left_fit: Optional[np.ndarray] = None
        self._prev_right_fit: Optional[np.ndarray] = None
        self._ema_lat: Optional[float] = None
        self._ema_ang: Optional[float] = None
        self._ema_lane_w: float = float(self.cfg["sliding_window"]["lane_width_px"])
        self._ploty = np.linspace(0, self.bev_h - 1, self.bev_h, dtype=np.float32)

    def reset_state(self) -> None:
        self._prev_left_fit = None
        self._prev_right_fit = None
        self._ema_lat = None
        self._ema_ang = None
        self._ema_lane_w = float(self.cfg["sliding_window"]["lane_width_px"])

    def _ensure_ipm(self, h: int, w: int) -> None:
        if self._cached_shape == (h, w) and self._M is not None:
            return
        src = np.stack([self.src_norm[:, 0] * w, self.src_norm[:, 1] * h], axis=1).astype(np.float32)
        dst = np.stack([self.dst_norm[:, 0] * self.bev_w, self.dst_norm[:, 1] * self.bev_h], axis=1).astype(np.float32)
        self._M = cv2.getPerspectiveTransform(src, dst)
        self._Minv = cv2.getPerspectiveTransform(dst, src)
        self._src_pts = src.astype(np.int32)
        self._cached_shape = (h, w)

    def _adaptive_binarize(self, bev_bgr: np.ndarray) -> np.ndarray:
        th = self.cfg["threshold"]
        hls = cv2.cvtColor(bev_bgr, cv2.COLOR_BGR2HLS)
        lab = cv2.cvtColor(bev_bgr, cv2.COLOR_BGR2LAB)
        l_ch = hls[:, :, 1]
        s_ch = hls[:, :, 2]
        b_ch = lab[:, :, 2]

        bg = cv2.GaussianBlur(l_ch, (41, 1), 0)
        local_l = cv2.subtract(l_ch, bg)

        white_mask = (l_ch >= int(th["white_l_min"])) & (s_ch <= int(th["white_s_max"])) & (local_l >= 14)
        yellow_mask = (b_ch >= int(th["yellow_b_min"])) & (s_ch >= int(th["yellow_s_min"]))

        sobelx = cv2.Sobel(l_ch, cv2.CV_32F, 1, 0, ksize=3)
        abs_sx = np.abs(sobelx)
        max_sx = float(abs_sx.max())
        scaled_sx = np.uint8(255.0 * abs_sx / max_sx) if max_sx > 1e-3 else np.zeros_like(l_ch)
        grad_mask = (scaled_sx >= int(th["sobel_x_min"])) & (scaled_sx <= int(th["sobel_x_max"])) & (local_l >= 10)

        combined = white_mask | yellow_mask | grad_mask
        if bool(th.get("dark_tape_mode", False)):
            inv_local = cv2.subtract(bg, l_ch)
            combined = combined | ((l_ch <= int(th["dark_l_max"])) & (inv_local >= 16))

        binary = (combined.astype(np.uint8)) * 255
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        return cv2.morphologyEx(binary, cv2.MORPH_OPEN, kernel)

    def _find_lane_pixels(
        self, binary: np.ndarray, bev_vis: np.ndarray
    ) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, bool]:
        sw = self.cfg["sliding_window"]
        n_windows = int(sw["n_windows"])
        margin = int(sw["margin_px"])
        minpix = int(sw["minpix_recenter"])
        warm_margin = int(sw["warm_start_margin"])
        min_lane_px = int(sw["min_lane_pixels"])

        nonzero = binary.nonzero()
        nonzeroy = np.array(nonzero[0])
        nonzerox = np.array(nonzero[1])

        if self._prev_left_fit is not None and self._prev_right_fit is not None and nonzeroy.size > 0:
            l_pred = self._prev_left_fit[0] * (nonzeroy ** 2) + self._prev_left_fit[1] * nonzeroy + self._prev_left_fit[2]
            r_pred = self._prev_right_fit[0] * (nonzeroy ** 2) + self._prev_right_fit[1] * nonzeroy + self._prev_right_fit[2]
            left_inds = (nonzerox > (l_pred - warm_margin)) & (nonzerox < (l_pred + warm_margin))
            right_inds = (nonzerox > (r_pred - warm_margin)) & (nonzerox < (r_pred + warm_margin))
            lx, ly = nonzerox[left_inds], nonzeroy[left_inds]
            rx, ry = nonzerox[right_inds], nonzeroy[right_inds]
            if lx.size >= min_lane_px or rx.size >= min_lane_px:
                return lx, ly, rx, ry, True

        histogram = np.sum(binary[self.bev_h // 2 :, :] > 0, axis=0)
        midpoint = self.bev_w // 2
        left_slice, right_slice = histogram[:midpoint], histogram[midpoint:]
        leftx_base = int(np.argmax(left_slice)) if int(left_slice.max()) > 5 else int(self.bev_w * 0.25)
        rightx_base = (int(np.argmax(right_slice)) + midpoint) if int(right_slice.max()) > 5 else int(self.bev_w * 0.75)

        window_height = self.bev_h // n_windows
        leftx_current, rightx_current = leftx_base, rightx_base
        left_lane_inds: List[np.ndarray] = []
        right_lane_inds: List[np.ndarray] = []

        for window in range(n_windows):
            win_y_low = self.bev_h - (window + 1) * window_height
            win_y_high = self.bev_h - window * window_height
            win_xleft_low, win_xleft_high = max(0, leftx_current - margin), min(self.bev_w - 1, leftx_current + margin)
            win_xright_low, win_xright_high = max(0, rightx_current - margin), min(self.bev_w - 1, rightx_current + margin)

            cv2.rectangle(bev_vis, (win_xleft_low, win_y_low), (win_xleft_high, win_y_high), (0, 220, 120), 1)
            cv2.rectangle(bev_vis, (win_xright_low, win_y_low), (win_xright_high, win_y_high), (255, 180, 0), 1)

            good_left = ((nonzeroy >= win_y_low) & (nonzeroy < win_y_high) & (nonzerox >= win_xleft_low) & (nonzerox < win_xleft_high)).nonzero()[0]
            good_right = ((nonzeroy >= win_y_low) & (nonzeroy < win_y_high) & (nonzerox >= win_xright_low) & (nonzerox < win_xright_high)).nonzero()[0]
            left_lane_inds.append(good_left)
            right_lane_inds.append(good_right)

            if good_left.size > minpix:
                leftx_current = int(np.mean(nonzerox[good_left]))
            if good_right.size > minpix:
                rightx_current = int(np.mean(nonzerox[good_right]))

        l_idx = np.concatenate(left_lane_inds) if left_lane_inds else np.array([], dtype=np.int64)
        r_idx = np.concatenate(right_lane_inds) if right_lane_inds else np.array([], dtype=np.int64)
        return nonzerox[l_idx], nonzeroy[l_idx], nonzerox[r_idx], nonzeroy[r_idx], False

    @staticmethod
    def _fit_poly(xs: np.ndarray, ys: np.ndarray, min_pixels: int) -> Optional[np.ndarray]:
        if xs.size < min_pixels:
            return None
        y_span = float(ys.max() - ys.min())
        if y_span < 35.0:
            return None
        deg = 2 if y_span >= 80.0 else 1
        try:
            coef = np.polyfit(ys.astype(np.float64), xs.astype(np.float64), deg)
            if coef.size == 2:
                coef = np.array([0.0, coef[0], coef[1]], dtype=np.float64)
            return coef
        except Exception:
            return None

    def process(self, frame_bgr: np.ndarray, fps: float = 0.0) -> Tuple[np.ndarray, Dict[str, Any]]:
        t0 = time.perf_counter()
        h, w = frame_bgr.shape[:2]
        self._ensure_ipm(h, w)

        bev = cv2.warpPerspective(frame_bgr, self._M, (self.bev_w, self.bev_h), flags=cv2.INTER_LINEAR)
        binary = self._adaptive_binarize(bev)
        bev_vis = np.dstack([binary, binary, binary])

        lx, ly, rx, ry, warm_used = self._find_lane_pixels(binary, bev_vis)
        sw = self.cfg["sliding_window"]
        min_px = int(sw["min_lane_pixels"])

        left_fit = self._fit_poly(lx, ly, min_px)
        right_fit = self._fit_poly(rx, ry, min_px)

        if lx.size > 0:
            bev_vis[ly, lx] = (60, 230, 120)
        if rx.size > 0:
            bev_vis[ry, rx] = (255, 170, 40)

        left_estimated, right_estimated, lock_state = False, False, "NONE"
        if left_fit is not None and right_fit is not None:
            lock_state = "DUAL"
            y_ref = self.bev_h * 0.85
            measured_w = float(np.polyval(right_fit, y_ref) - np.polyval(left_fit, y_ref))
            if 120.0 <= measured_w <= self.bev_w * 0.92:
                self._ema_lane_w = 0.15 * measured_w + 0.85 * self._ema_lane_w
        elif left_fit is not None:
            lock_state = "LEFT_ONLY"
            right_fit = left_fit.copy()
            right_fit[2] += self._ema_lane_w
            right_estimated = True
        elif right_fit is not None:
            lock_state = "RIGHT_ONLY"
            left_fit = right_fit.copy()
            left_fit[2] -= self._ema_lane_w
            left_estimated = True

        self._prev_left_fit = left_fit if (left_fit is not None and not left_estimated) else None
        self._prev_right_fit = right_fit if (right_fit is not None and not right_estimated) else None

        left_panel = cv2.resize(frame_bgr, (self.bev_w, self.bev_h))
        if self._src_pts is not None:
            sx, sy = self.bev_w / float(w), self.bev_h / float(h)
            scaled_poly = np.stack([self._src_pts[:, 0] * sx, self._src_pts[:, 1] * sy], axis=1).astype(np.int32)
            cv2.polylines(left_panel, [scaled_poly], True, (0, 200, 255), 1, cv2.LINE_AA)

        detected = left_fit is not None and right_fit is not None
        lat_err = ang_err = offset_px = angle_deg = curvature = confidence = 0.0

        if detected:
            ploty = self._ploty
            left_fitx = np.polyval(left_fit, ploty)
            right_fitx = np.polyval(right_fit, ploty)
            center_fitx = 0.5 * (left_fitx + right_fitx)
            center_fit = 0.5 * (left_fit + right_fit)

            l_pts = np.stack([np.clip(left_fitx, 0, self.bev_w - 1), ploty], axis=1).astype(np.int32)
            r_pts = np.stack([np.clip(right_fitx, 0, self.bev_w - 1), ploty], axis=1).astype(np.int32)
            c_pts = np.stack([np.clip(center_fitx, 0, self.bev_w - 1), ploty], axis=1).astype(np.int32)

            if left_estimated:
                _draw_dashed_polyline(bev_vis, l_pts, (0, 255, 255), 3)
            else:
                cv2.polylines(bev_vis, [l_pts.reshape((-1, 1, 2))], False, (0, 255, 120), 3, cv2.LINE_AA)

            if right_estimated:
                _draw_dashed_polyline(bev_vis, r_pts, (0, 255, 255), 3)
            else:
                cv2.polylines(bev_vis, [r_pts.reshape((-1, 1, 2))], False, (255, 160, 0), 3, cv2.LINE_AA)

            cv2.polylines(bev_vis, [c_pts.reshape((-1, 1, 2))], False, (255, 0, 255), 2, cv2.LINE_AA)

            y_eval = float(self.bev_h * float(sw["lookahead_y_ratio"]))
            cx_target = float(np.polyval(center_fit, y_eval))
            cx_img = self.bev_w * 0.5
            raw_off = cx_target - cx_img
            dx_dy = 2.0 * center_fit[0] * y_eval + center_fit[1]
            raw_ang_rad = math.atan2(-dx_dy, 1.0)
            curvature = float(abs(2.0 * center_fit[0]) / ((1.0 + dx_dy * dx_dy) ** 1.5))

            alpha = float(sw["ema_alpha"])
            if self._ema_lat is None:
                self._ema_lat, self._ema_ang = raw_off, raw_ang_rad
            else:
                self._ema_lat = alpha * raw_off + (1.0 - alpha) * self._ema_lat
                self._ema_ang = alpha * raw_ang_rad + (1.0 - alpha) * self._ema_ang

            offset_px = round(float(self._ema_lat), 1)
            lat_err = round(float(self._ema_lat) / max(1.0, self.bev_w * 0.5), 4)
            ang_err = round(float(self._ema_ang), 4)
            angle_deg = round(math.degrees(float(self._ema_ang)), 1)

            pix_score = min(1.0, (lx.size + rx.size) / 3500.0)
            confidence = round(0.60 + 0.40 * pix_score, 3) if lock_state == "DUAL" else round(0.42 + 0.28 * pix_score, 3)

            cv2.circle(bev_vis, (int(np.clip(cx_target, 0, self.bev_w - 1)), int(y_eval)), 7, (0, 0, 255), -1)
            cv2.arrowedLine(bev_vis, (int(cx_img), int(y_eval)), (int(np.clip(cx_target, 0, self.bev_w - 1)), int(y_eval)), (0, 255, 255), 2, tipLength=0.25)

            color_warp = np.zeros((self.bev_h, self.bev_w, 3), dtype=np.uint8)
            pts_left = np.array([np.transpose(np.vstack([left_fitx, ploty]))])
            pts_right = np.array([np.flipud(np.transpose(np.vstack([right_fitx, ploty])))])
            cv2.fillPoly(color_warp, np.hstack((pts_left, pts_right)).astype(np.int32), (0, 220, 100))
            cv2.circle(color_warp, (int(np.clip(cx_target, 0, self.bev_w - 1)), int(y_eval)), 10, (0, 0, 255), -1)

            unwarped = cv2.warpPerspective(color_warp, self._Minv, (w, h))
            left_panel = cv2.addWeighted(left_panel, 1.0, cv2.resize(unwarped, (self.bev_w, self.bev_h)), 0.35, 0.0)
        else:
            self._ema_lat = self._ema_ang = None

        infer_ms = round((time.perf_counter() - t0) * 1000.0, 2)
        split_vis = np.hstack([left_panel, bev_vis])

        cv2.rectangle(split_vis, (0, 0), (split_vis.shape[1], 44), (15, 23, 42), -1)
        st_col = (40, 230, 100) if lock_state == "DUAL" else ((0, 210, 255) if detected else (60, 80, 240))
        cv2.putText(split_vis, f"IPM CURVE LANE [{lock_state}] {'WARM' if warm_used else 'COLD'} | {infer_ms:.1f}ms ({fps:.1f} FPS)", (10, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.52, st_col, 1, cv2.LINE_AA)
        cv2.putText(split_vis, f"lat_err: {lat_err:+.3f} ({offset_px:+.1f}px)  ang_err: {angle_deg:+.1f}deg  curv: {curvature:.5f}  conf: {confidence:.2f}", (10, 38), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (240, 244, 248), 1, cv2.LINE_AA)

        state: Dict[str, Any] = {
            "detected": detected,
            "mode": "ipm_curve",
            "lock_state": lock_state,
            "left_estimated": left_estimated,
            "right_estimated": right_estimated,
            "warm_start": warm_used,
            "offset_px": offset_px,
            "angle_deg": angle_deg,
            "lateral_error": lat_err,
            "angular_error": ang_err,
            "curvature": round(curvature, 6),
            "confidence": confidence,
            "infer_ms": infer_ms,
            "fps": round(float(fps), 1),
            "control_enabled": False,
            "ts": round(time.time(), 3),
        }
        return split_vis, state
