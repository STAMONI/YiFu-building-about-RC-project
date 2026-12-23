#!/usr/bin/env python3
"""Two-stage CSI traffic light detector + intersection turn-intent & corridor geometry.

Stage 1: YOLOv8n TensorRT FP16 (COCO cls=9 traffic light) whole-pole detection with safe
         fallback to PyTorch FP16. Selects the nearest vertical traffic light pole by
         combined box area and bottom edge y2.
Stage 2: Inside the selected pole bbox [x1, y1, x2, y2]:
         - Top zone    (0.00 ~ 0.40 H): RED only (bright core + relative color purity)
         - Middle zone (0.40 ~ 0.60 H): SKIPPED (ignores yellow & unlit dark-orange middle lens)
         - Bottom zone (0.60 ~ 1.00 H): GREEN only (bright core + edge magenta compensation)
         When both top RED and bottom GREEN glow (4-sided pole oblique view), ranks by
         front-facing luminous core fullness (no unconditional RED priority).
         Includes 3-frame debounce and 2-frame short-term motion hold; never outputs YELLOW.
"""

from __future__ import annotations

import logging
import math
import time
from pathlib import Path
from typing import Any

import cv2
import numpy as np

logger = logging.getLogger("voxguard.traffic_light")
_REPO_ROOT = Path(__file__).resolve().parents[1]


def wrap_pi(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _path_heading_at(points: list[tuple[float, float]], idx: int, looping: bool = False) -> float:
    n = len(points)
    if n < 2:
        return 0.0
    if looping:
        p0 = points[(idx - 1) % n]
        p1 = points[(idx + 1) % n]
    else:
        p0 = points[max(0, idx - 1)]
        p1 = points[min(n - 1, idx + 1)]
        if p0 == p1:
            return 0.0
    return math.atan2(p1[1] - p0[1], p1[0] - p0[0])


def _walk_along_path(
    points: list[tuple[float, float]],
    start_idx: int,
    dist_m: float,
    direction: int,
    looping: bool = False,
) -> tuple[float, float]:
    n = len(points)
    if n == 0:
        return (0.0, 0.0)
    if n == 1:
        return points[0]
    acc = 0.0
    idx = start_idx
    steps = 0
    max_steps = n + 2
    while acc < dist_m and steps < max_steps:
        nxt = (idx + direction) % n if looping else (idx + direction)
        if not looping and (nxt < 0 or nxt >= n):
            return points[idx]
        seg = math.hypot(points[nxt][0] - points[idx][0], points[nxt][1] - points[idx][1])
        if acc + seg >= dist_m and seg > 1e-6:
            ratio = (dist_m - acc) / seg
            return (
                points[idx][0] + ratio * (points[nxt][0] - points[idx][0]),
                points[idx][1] + ratio * (points[nxt][1] - points[idx][1]),
            )
        acc += seg
        idx = nxt
        steps += 1
    return points[idx]


def classify_intersection_turn(
    path: list[list[float]] | list[tuple[float, float]],
    stop_x: float,
    stop_y: float,
    approach_yaw: float,
    turn_deg: float = 35.0,
    looping: bool = False,
    exit_lookahead_m: float = 1.0,
) -> tuple[str, float]:
    """Classify planned path through an intersection stop line as RIGHT_TURN, LEFT_TURN, or STRAIGHT."""
    if not path or len(path) < 2:
        return "STRAIGHT", 0.0
    pts = [(float(p[0]), float(p[1])) for p in path]

    best_idx = -1
    best_dist = 1e9
    for i, (px, py) in enumerate(pts):
        d = math.hypot(px - stop_x, py - stop_y)
        if d > 1.5:
            continue
        hdg = _path_heading_at(pts, i, looping=looping)
        if abs(math.degrees(wrap_pi(hdg - approach_yaw))) <= 75.0:
            if d < best_dist:
                best_dist = d
                best_idx = i
    if best_idx < 0:
        best_idx = min(range(len(pts)), key=lambda i: math.hypot(pts[i][0] - stop_x, pts[i][1] - stop_y))

    p_stop = pts[best_idx]
    p_entry = _walk_along_path(pts, best_idx, 0.50, -1, looping=looping)
    p_exit = _walk_along_path(pts, best_idx, max(0.45, float(exit_lookahead_m)), +1, looping=looping)
    dx_out = p_exit[0] - p_stop[0]
    dy_out = p_exit[1] - p_stop[1]
    if math.hypot(dx_out, dy_out) < 0.15:
        return "STRAIGHT", 0.0

    # Use actual route tangent before stop line as theta_in (approach_yaw is only for corridor/direction selection)
    dx_in = p_stop[0] - p_entry[0]
    dy_in = p_stop[1] - p_entry[1]
    theta_in = math.atan2(dy_in, dx_in) if math.hypot(dx_in, dy_in) >= 0.12 else float(approach_yaw)
    theta_out = math.atan2(dy_out, dx_out)
    delta_deg = math.degrees(wrap_pi(theta_out - theta_in))

    if delta_deg < -abs(turn_deg):
        return "RIGHT_TURN", round(delta_deg, 1)
    if delta_deg > abs(turn_deg):
        return "LEFT_TURN", round(delta_deg, 1)
    return "STRAIGHT", round(delta_deg, 1)


def evaluate_traffic_light_corridor(
    x: float,
    y: float,
    yaw: float,
    tl_list: list[dict[str, Any]],
    default_trigger_dist_m: float = 1.20,
    default_lane_half_width_m: float = 0.80,
    default_yaw_tol_deg: float = 55.0,
    robot_width_m: float = 0.30,
    lidar_to_front_m: float = 0.40,
) -> dict[str, Any] | None:
    """Return the closest matching traffic light using full-road stopline width, body sweep, front-bumper offset & ±55 deg direction gate."""
    best = None
    best_front = 1e9
    for tl in tl_list:
        sx = float(tl.get("x", 0.0))
        sy = float(tl.get("y", 0.0))
        ayaw = float(tl.get("approach_yaw", 0.0))
        trig = float(tl.get("trigger_dist_m", default_trigger_dist_m))
        stopline_hw = float(tl.get("stopline_half_width_m", default_lane_half_width_m))
        eff_half_w = stopline_hw + max(0.0, float(robot_width_m)) * 0.5
        yaw_tol = float(tl.get("yaw_tol_deg", default_yaw_tol_deg))

        # Strict approach direction gate (prevents opposite-lane traffic from ever triggering!)
        if abs(math.degrees(wrap_pi(yaw - ayaw))) > yaw_tol:
            continue

        ca, sa = math.cos(ayaw), math.sin(ayaw)
        dx = x - sx
        dy = y - sy
        center_along = -(dx * ca + dy * sa)
        front_dist = center_along - max(0.0, float(lidar_to_front_m))
        lateral = -dx * sa + dy * ca
        if -0.12 <= front_dist <= trig and abs(lateral) <= eff_half_w:
            if front_dist < best_front:
                best_front = front_dist
                best = {
                    "tl": tl,
                    "along_before_m": round(front_dist, 3),
                    "center_along_m": round(center_along, 3),
                    "lateral_m": round(lateral, 3),
                    "dist_m": round(math.hypot(dx, dy), 3),
                }
    return best


def select_primary_pole(
    poles: list[dict[str, Any]],
    img_h: int,
    roi_top: float = 0.02,
    roi_bottom: float = 0.80,
    min_aspect: float = 1.15,
    min_area: int = 100,
) -> tuple[dict[str, Any] | None, list[dict[str, Any]]]:
    """Filter vertical traffic light poles and choose the nearest one (largest area + lowest y2)."""
    valid: list[dict[str, Any]] = []
    for p in poles:
        x1, y1, x2, y2 = [float(v) for v in p["xyxy"]]
        bw = max(1.0, x2 - x1)
        bh = max(1.0, y2 - y1)
        area = bw * bh
        if area < min_area or (bh / bw) < min_aspect:
            continue
        cy = 0.5 * (y1 + y2)
        if cy < img_h * roi_top or cy > img_h * roi_bottom:
            continue
        # Proximity score: closer poles are both larger and sit lower in image (larger y2)
        y2_norm = max(0.05, min(1.0, y2 / float(max(1, img_h))))
        prox_score = area * (0.4 + 1.6 * y2_norm)
        item = {
            "xyxy": [int(round(x1)), int(round(y1)), int(round(x2)), int(round(y2))],
            "conf": round(float(p.get("conf", 0.0)), 3),
            "area": int(round(area)),
            "prox_score": round(prox_score, 1),
            "fallback": bool(p.get("fallback", False)),
        }
        valid.append(item)

    if not valid:
        return None, []
    valid.sort(key=lambda d: d["prox_score"], reverse=True)
    return valid[0], valid




def detect_poles_fallback(
    bgr: np.ndarray,
    roi_top: float = 0.08,
    roi_bottom: float = 0.80,
) -> list[dict[str, Any]]:
    """Close-range fallback when YOLO misses a 2-lamp/3-lamp pole: bright RED/GREEN core inside a vertical black housing."""
    h, w = bgr.shape[:2]
    y0 = max(0, min(h - 4, int(round(h * roi_top))))
    y1 = max(y0 + 4, min(h, int(round(h * roi_bottom))))
    roi = bgr[y0:y1, :]
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    v_chan = hsv[:, :, 2]

    b_c = roi[:, :, 0].astype(np.int16)
    g_c = roi[:, :, 1].astype(np.int16)
    r_c = roi[:, :, 2].astype(np.int16)

    # Strict glowing RED or GREEN seeds (V >= 230 peak checked per blob)
    red_m = cv2.bitwise_and(
        cv2.bitwise_or(cv2.inRange(hsv, (0, 95, 130), (12, 255, 255)), cv2.inRange(hsv, (166, 95, 130), (180, 255, 255))),
        ((r_c - g_c >= 55) & (r_c - b_c >= 55) & (r_c >= 130) & (g_c * 100 <= r_c * 60) & (b_c * 100 <= r_c * 62)).astype(np.uint8) * 255,
    )
    green_m = cv2.bitwise_and(
        cv2.inRange(hsv, (38, 55, 110), (98, 255, 255)),
        ((g_c - r_c >= 20) & (g_c - b_c >= 16) & (g_c >= 110)).astype(np.uint8) * 255,
    )

    # Merge overexposed white cores (V >= 230) surrounded by strong red/green halo
    white_core = cv2.inRange(hsv, (0, 0, 230), (180, 80, 255))
    if cv2.countNonZero(white_core) >= 4:
        halo_r = ((r_c - g_c >= 55) & (r_c - b_c >= 55) & (r_c >= 120) & (g_c * 100 <= r_c * 60) & (b_c * 100 <= r_c * 62)).astype(np.uint8) * 255
        halo_g = ((g_c - r_c >= 16) & (g_c - b_c >= 14) & (g_c >= 100)).astype(np.uint8) * 255
        n_wc, wc_lab, wc_st, _ = cv2.connectedComponentsWithStats(white_core, connectivity=8)
        k_ring = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))
        rh, rw = white_core.shape[:2]
        for i in range(1, n_wc):
            a = int(wc_st[i, cv2.CC_STAT_AREA])
            if a < 4 or a > 1200:
                continue
            bx, by, bw, bh = int(wc_st[i, 0]), int(wc_st[i, 1]), int(wc_st[i, 2]), int(wc_st[i, 3])
            if max(bw / float(max(1, bh)), bh / float(max(1, bw))) > 2.4:
                continue
            px0, py0, px1, py1 = max(0, bx - 6), max(0, by - 6), min(rw, bx + bw + 6), min(rh, by + bh + 6)
            sub_wc = (wc_lab[py0:py1, px0:px1] == i).astype(np.uint8) * 255
            ring = cv2.subtract(cv2.dilate(sub_wc, k_ring, iterations=1), sub_wc)
            rc = cv2.countNonZero(cv2.bitwise_and(ring, halo_r[py0:py1, px0:px1]))
            gc = cv2.countNonZero(cv2.bitwise_and(ring, halo_g[py0:py1, px0:px1]))
            min_h = max(6, int(round(a * 0.22)))
            if gc >= min_h and gc >= rc * 1.15:
                green_m[py0:py1, px0:px1] = cv2.bitwise_or(green_m[py0:py1, px0:px1], sub_wc)
            elif rc >= max(10, int(round(a * 0.28))) and rc >= gc * 1.25:
                red_m[py0:py1, px0:px1] = cv2.bitwise_or(red_m[py0:py1, px0:px1], sub_wc)

    k3 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
    lamp_union = cv2.morphologyEx(cv2.bitwise_or(red_m, green_m), cv2.MORPH_OPEN, k3)

    n_l, labels, stats, centroids = cv2.connectedComponentsWithStats(lamp_union, connectivity=8)
    if n_l <= 1:
        return []

    full_hsv_v = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)[:, :, 2]
    poles_out: list[dict[str, Any]] = []
    seen_boxes: list[tuple[int, int, int, int]] = []

    for i in range(1, n_l):
        area = int(stats[i, cv2.CC_STAT_AREA])
        if area < 12 or area > 3500:
            continue
        bx, by, bw, bh = int(stats[i, 0]), int(stats[i, 1]), int(stats[i, 2]), int(stats[i, 3])
        if max(bw / float(max(1, bh)), bh / float(max(1, bw))) > 2.4:
            continue
        cm = labels[by:by + bh, bx:bx + bw] == i
        lv = v_chan[by:by + bh, bx:bx + bw][cm]
        if int(lv.max()) < 230 or int((lv >= 210).sum()) < max(4, int(round(area * 0.06))):
            continue

        # Full-image coordinates of lamp center
        cx = int(round(centroids[i][0]))
        cy = y0 + int(round(centroids[i][1]))
        lx1, ly1, lx2, ly2 = bx, y0 + by, bx + bw, y0 + by + bh

        # Search local window around glowing lamp for dark vertical housing (V < 85)
        win_w = max(36, int(round(bw * 3.0)))
        win_h = max(80, int(round(bh * 5.2)))
        wx1 = max(0, cx - win_w)
        wx2 = min(w, cx + win_w)
        wy1 = max(0, cy - win_h)
        wy2 = min(h, cy + win_h)
        patch_v = full_hsv_v[wy1:wy2, wx1:wx2]
        dark = (patch_v < 85).astype(np.uint8) * 255
        # Bridge the glowing lamp hole inside the dark housing so the housing stays one vertical contour
        dark[max(0, ly1 - wy1):min(wy2 - wy1, ly2 - wy1), max(0, lx1 - wx1):min(wx2 - wx1, lx2 - wx1)] = 255
        k_close = cv2.getStructuringElement(cv2.MORPH_RECT, (7, 7))
        dark = cv2.morphologyEx(dark, cv2.MORPH_CLOSE, k_close)
        dark = cv2.morphologyEx(dark, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))

        nh, hlab, hst, _ = cv2.connectedComponentsWithStats(dark, connectivity=8)
        lamp_label = int(hlab[min(wy2 - wy1 - 1, max(0, cy - wy1)), min(wx2 - wx1 - 1, max(0, cx - wx1))])
        if lamp_label <= 0:
            continue
        hx = int(hst[lamp_label, cv2.CC_STAT_LEFT])
        hy = int(hst[lamp_label, cv2.CC_STAT_TOP])
        hw = int(hst[lamp_label, cv2.CC_STAT_WIDTH])
        hh = int(hst[lamp_label, cv2.CC_STAT_HEIGHT])
        h_box_area = hw * hh
        if hw < 14 or hh < 24 or h_box_area < 400:
            continue
        h_aspect = hh / float(max(1, hw))
        if h_aspect < 1.20 or h_aspect > 5.0:
            continue
        # Housing fill ratio (reject thin L-shaped shadows or scattered edges)
        if int(hst[lamp_label, cv2.CC_STAT_AREA]) / float(h_box_area) < 0.45:
            continue

        # Verify interior of housing (excluding the glowing lamp bbox) is truly dark (median_V <= 95)
        fx1, fy1, fx2, fy2 = wx1 + hx, wy1 + hy, wx1 + hx + hw, wy1 + hy + hh
        hp_v = full_hsv_v[fy1:fy2, fx1:fx2]
        mask_no_lamp = np.ones(hp_v.shape, dtype=bool)
        mask_no_lamp[max(0, ly1 - fy1):min(hp_v.shape[0], ly2 - fy1), max(0, lx1 - fx1):min(hp_v.shape[1], lx2 - fx1)] = False
        bg_vals = hp_v[mask_no_lamp]
        if bg_vals.size < 40 or float(np.median(bg_vals)) > 95.0:
            continue

        key = (fx1 // 8, fy1 // 8, fx2 // 8, fy2 // 8)
        if key in seen_boxes:
            continue
        seen_boxes.append(key)
        poles_out.append({"xyxy": [fx1, fy1, fx2, fy2], "conf": 0.50, "fallback": True})

    return poles_out


def _score_zone_lamp(
    zone_bgr: np.ndarray,
    color: str,
    ox: int,
    oy: int,
    pole_x1: int = 0,
    pole_w: int = 1,
    min_area: int = 12,
) -> tuple[float, int, tuple[int, int, int, int] | None, int, int, bool]:
    """Find best glowing RED (top zone) or GREEN (bottom zone) lamp inside a pole sub-zone."""
    if zone_bgr.size == 0 or zone_bgr.shape[0] < 4 or zone_bgr.shape[1] < 4:
        return 0.0, 0, None, 0, 0, False

    hsv = cv2.cvtColor(zone_bgr, cv2.COLOR_BGR2HSV)
    v_chan = hsv[:, :, 2]
    b_c = zone_bgr[:, :, 0].astype(np.int16)
    g_c = zone_bgr[:, :, 1].astype(np.int16)
    r_c = zone_bgr[:, :, 2].astype(np.int16)

    if color == "RED":
        rgb_m = ((r_c - g_c >= 50) & (r_c - b_c >= 50) & (r_c >= 120) & (g_c * 100 <= r_c * 62) & (b_c * 100 <= r_c * 64)).astype(np.uint8) * 255
        hsv_m = cv2.bitwise_or(
            cv2.inRange(hsv, (0, 85, 115), (13, 255, 255)),
            cv2.inRange(hsv, (165, 85, 115), (180, 255, 255)),
        )
        halo_m = ((r_c - g_c >= 48) & (r_c - b_c >= 48) & (r_c >= 115) & (g_c * 100 <= r_c * 62) & (b_c * 100 <= r_c * 64)).astype(np.uint8) * 255
    else:
        rgb_m = ((g_c - r_c >= 16) & (g_c - b_c >= 14) & (g_c >= 90)).astype(np.uint8) * 255
        hsv_m = cv2.inRange(hsv, (38, 40, 90), (98, 255, 255))
        halo_m = ((g_c - r_c >= 12) & (g_c - b_c >= 10) & (g_c >= 85)).astype(np.uint8) * 255

    mask = cv2.bitwise_and(hsv_m, rgb_m)

    # Merge overexposed white LED core if surrounded by local color halo
    white_core = cv2.inRange(hsv, (0, 0, 220), (180, 85, 255))
    if cv2.countNonZero(white_core) >= 3:
        n_wc, wc_lab, wc_st, _ = cv2.connectedComponentsWithStats(white_core, connectivity=8)
        k_ring = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
        zh, zw = white_core.shape[:2]
        for i in range(1, n_wc):
            a = int(wc_st[i, cv2.CC_STAT_AREA])
            if a < 3:
                continue
            bx, by, bw, bh = int(wc_st[i, 0]), int(wc_st[i, 1]), int(wc_st[i, 2]), int(wc_st[i, 3])
            px0, py0 = max(0, bx - 5), max(0, by - 5)
            px1, py1 = min(zw, bx + bw + 5), min(zh, by + bh + 5)
            sub_wc = (wc_lab[py0:py1, px0:px1] == i).astype(np.uint8) * 255
            ring = cv2.subtract(cv2.dilate(sub_wc, k_ring, iterations=1), sub_wc)
            hc = cv2.countNonZero(cv2.bitwise_and(ring, halo_m[py0:py1, px0:px1]))
            if hc >= max(4, int(round(a * 0.18))):
                mask[py0:py1, px0:px1] = cv2.bitwise_or(mask[py0:py1, px0:px1], sub_wc)

    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)

    n_l, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    best = (0.0, 0, None, 0, 0, False)
    for i in range(1, n_l):
        area = int(stats[i, cv2.CC_STAT_AREA])
        if area < min_area:
            continue
        bx, by, bw, bh = int(stats[i, 0]), int(stats[i, 1]), int(stats[i, 2]), int(stats[i, 3])
        if bw <= 0 or bh <= 0:
            continue
        aspect = max(bw / float(bh), bh / float(bw))
        if aspect > 2.5:
            continue
        fill = area / float(bw * bh)
        if fill < 0.22:
            continue

        comp_mask = labels[by:by + bh, bx:bx + bw] == i
        comp_v = v_chan[by:by + bh, bx:bx + bw][comp_mask]
        max_v = int(comp_v.max())
        p95_v = float(np.percentile(comp_v, 95))
        v200_cnt = int((comp_v >= 200).sum())
        v220_cnt = int((comp_v >= 220).sum())
        min_v200 = max(3, int(round(area * 0.05)))
        if max_v < 220 or v200_cnt < min_v200:
            continue

        core_ratio = v220_cnt / float(max(1, area))
        shape_factor = (0.5 + 0.5 * fill) / (0.55 + 0.45 * aspect)
        bright_mass = (v220_cnt * (1.2 + 2.5 * core_ratio)) + (v200_cnt * 0.45) + (area * 0.10)
        peak_factor = (p95_v / 255.0) ** 2
        # Suppress side-face lamps clinging to the leftmost/rightmost edges of a 4-sided pole
        cx_full = ox + bx + 0.5 * bw
        rel_x = (cx_full - pole_x1) / float(max(1, pole_w))
        is_center = (0.22 <= rel_x <= 0.78)
        edge_factor = 1.0 if is_center else (0.20 if (bh / float(max(1, bw))) >= 1.35 else 0.25)
        score = bright_mass * peak_factor * shape_factor * edge_factor
        if score > best[0]:
            best = (score, area, (ox + bx, oy + by, bw, bh), v220_cnt, max_v, is_center)
    return best



def _classify_pole_by_position(
    bgr: np.ndarray,
    x1: int,
    y1: int,
    x2: int,
    y2: int,
) -> dict[str, Any]:
    """Level 2 fallback for far/overexposed white-core lamps using vertical position prior.

    Compatible with both 3-lamp (R=17%, Y=50%, G=83%) and 2-lamp (R=25%, G=75%) poles:
      - Horizontal inner band 15%~85% (excludes bright wall bleed on bbox edges)
      - Dark housing baseline box_median_V <= 135
      - Compact bright core: max_V >= 200, max_V - box_median_V >= 75, area >= 3 px
      - Top 0.05~0.38 -> RED (if G-R <= 15); Mid 0.40~0.60 -> skip; Bot 0.62~0.95 -> GREEN (if R-G <= 15)
    """
    pw = x2 - x1
    ph = y2 - y1
    if pw < 5 or ph < 10:
        return {"state": "NONE", "area": 0, "bbox": None, "bright_core": 0, "max_v": 0, "score": 0.0, "source": "none"}

    ix1 = x1 + int(round(pw * 0.15))
    ix2 = x1 + max(ix1 - x1 + 2, int(round(pw * 0.85)))
    inner = bgr[y1:y2, ix1:ix2]
    if inner.size == 0:
        return {"state": "NONE", "area": 0, "bbox": None, "bright_core": 0, "max_v": 0, "score": 0.0, "source": "none"}

    hsv = cv2.cvtColor(inner, cv2.COLOR_BGR2HSV)
    v_chan = hsv[:, :, 2]
    box_median_v = float(np.median(v_chan))
    if box_median_v > 135.0:
        return {"state": "NONE", "area": 0, "bbox": None, "bright_core": 0, "max_v": 0, "score": 0.0, "source": "none"}

    thr = max(185, int(round(box_median_v + 65.0)))
    bright = (v_chan >= thr).astype(np.uint8) * 255
    n_l, labels, stats, centroids = cv2.connectedComponentsWithStats(bright, connectivity=8)
    inner_area = max(1, inner.shape[0] * inner.shape[1])

    g_c = inner[:, :, 1].astype(np.int16)
    r_c = inner[:, :, 2].astype(np.int16)

    best: tuple[float, str, int, list[int], int, int] | None = None
    for i in range(1, n_l):
        area = int(stats[i, cv2.CC_STAT_AREA])
        if area < 3 or area > max(20, int(round(inner_area * 0.42))):
            continue
        bx, by, bw, bh = int(stats[i, 0]), int(stats[i, 1]), int(stats[i, 2]), int(stats[i, 3])
        if bw <= 0 or bh <= 0:
            continue
        if max(bw / float(bh), bh / float(bw)) > 2.8:
            continue
        cm = labels[by:by + bh, bx:bx + bw] == i
        cv_vals = v_chan[by:by + bh, bx:bx + bw][cm]
        max_v = int(cv_vals.max())
        if max_v < 200 or (max_v - box_median_v) < 75.0:
            continue
        p95_v = float(np.percentile(cv_vals, 95))
        cy_rel = float(centroids[i][1]) / float(max(1, ph))

        mean_g = float(np.mean(g_c[by:by + bh, bx:bx + bw][cm]))
        mean_r = float(np.mean(r_c[by:by + bh, bx:bx + bw][cm]))

        label = None
        if 0.05 <= cy_rel <= 0.38:
            if (mean_g - mean_r) <= 15.0:
                label = "RED"
        elif 0.62 <= cy_rel <= 0.95:
            if (mean_r - mean_g) <= 15.0:
                label = "GREEN"
        else:
            continue

        if label is None:
            continue
        rel_x = (ix1 + float(centroids[i][0]) - x1) / float(max(1, pw))
        edge_f = 1.0 if (0.22 <= rel_x <= 0.78) else 0.25
        score = float(area) * max(1.0, p95_v - box_median_v) * edge_f
        v200_cnt = int((cv_vals >= 200).sum())
        if best is None or score > best[0]:
            best = (score, label, area, [ix1 + bx, y1 + by, bw, bh], v200_cnt, max_v)

    if best is None:
        return {"state": "NONE", "area": 0, "bbox": None, "bright_core": 0, "max_v": 0, "score": 0.0, "source": "none"}
    sc, lbl, ar, bb, vc, mv = best
    return {"state": lbl, "area": ar, "bbox": bb, "bright_core": vc, "max_v": mv, "score": round(sc, 2), "source": "pos"}


def classify_pole_lamp(
    bgr: np.ndarray,
    pole_xyxy: list[int] | tuple[int, int, int, int],
    min_area: int = 12,
) -> dict[str, Any]:
    """Stage 2: classify RED (top 0~40%) vs GREEN (bottom 60~100%) inside a detected pole bbox.

    Middle 40~60% is completely skipped (never outputs YELLOW, immune to unlit dark-orange lens).
    """
    h, w = bgr.shape[:2]
    x1 = max(0, min(w - 2, int(pole_xyxy[0])))
    y1 = max(0, min(h - 2, int(pole_xyxy[1])))
    x2 = max(x1 + 2, min(w, int(pole_xyxy[2])))
    y2 = max(y1 + 2, min(h, int(pole_xyxy[3])))
    ph = y2 - y1

    top_y2 = y1 + max(2, int(round(ph * 0.40)))
    bot_y1 = y1 + min(ph - 2, int(round(ph * 0.60)))

    top_zone = bgr[y1:top_y2, x1:x2]
    bot_zone = bgr[bot_y1:y2, x1:x2]

    pw = max(1, x2 - x1)
    r_score, r_area, r_bbox, r_core, r_maxv, r_center = _score_zone_lamp(top_zone, "RED", x1, y1, pole_x1=x1, pole_w=pw, min_area=min_area)
    g_score, g_area, g_bbox, g_core, g_maxv, g_center = _score_zone_lamp(bot_zone, "GREEN", x1, bot_y1, pole_x1=x1, pole_w=pw, min_area=min_area)

    if r_score > 0.0 or g_score > 0.0:
        # Fail-Safe: centered front-face RED strictly overrides side-edge GREEN on a 4-sided pole
        if r_score > 0.0 and r_center and (not g_center):
            return {"state": "RED", "area": r_area, "bbox": list(r_bbox) if r_bbox else None, "bright_core": r_core, "max_v": r_maxv, "score": round(r_score, 2), "source": "color"}
        if g_score > 0.0 and g_center and (not r_center):
            return {"state": "GREEN", "area": g_area, "bbox": list(g_bbox) if g_bbox else None, "bright_core": g_core, "max_v": g_maxv, "score": round(g_score, 2), "source": "color"}
        if g_score >= r_score:
            return {"state": "GREEN", "area": g_area, "bbox": list(g_bbox) if g_bbox else None, "bright_core": g_core, "max_v": g_maxv, "score": round(g_score, 2), "source": "color"}
        return {"state": "RED", "area": r_area, "bbox": list(r_bbox) if r_bbox else None, "bright_core": r_core, "max_v": r_maxv, "score": round(r_score, 2), "source": "color"}

    # Level 2: far-distance / overexposed white-core positional fallback
    return _classify_pole_by_position(bgr, x1, y1, x2, y2)


class TrafficLightDetector:
    """Two-stage YOLOv8n TensorRT FP16 (Stage 1) + zoned bright-core classifier (Stage 2)."""

    def __init__(
        self,
        engine_path: Path | str | None = None,
        pt_path: Path | str | None = None,
        enable_yolo: bool = True,
    ) -> None:
        self._engine_path = Path(engine_path) if engine_path else (_REPO_ROOT / "models" / "yolov8n_fp16.engine")
        self._pt_path = Path(pt_path) if pt_path else (_REPO_ROOT / "models" / "yolov8n.pt")
        self._enable_yolo = enable_yolo
        self._model = None
        self._backend = "uninitialized"
        self._load_attempted = False
        self._last_infer_mono = 0.0
        self._min_infer_interval = 0.11  # cap inference to ~9 Hz

        self._raw_state = "NONE"
        self._streak = 0
        self._none_streak = 0
        self._confirmed_state = "NONE"
        self._last_ts = 0.0
        self._last_result: dict[str, Any] = {
            "state": "NONE",
            "raw_state": "NONE",
            "streak": 0,
            "area": 0,
            "bbox": None,
            "pole_bbox": None,
            "pole_conf": 0.0,
            "poles": [],
            "confidence": 0.0,
            "bright_core": 0,
            "max_v": 0,
            "infer_ms": 0.0,
            "source": "none",
            "backend": "uninitialized",
            "ts": 0.0,
        }

    def reset(self) -> None:
        self._raw_state = "NONE"
        self._streak = 0
        self._none_streak = 0
        self._confirmed_state = "NONE"
        self._last_result["state"] = "NONE"
        self._last_result["raw_state"] = "NONE"
        self._last_result["streak"] = 0

    def _ensure_model(self) -> None:
        if self._load_attempted or not self._enable_yolo:
            return
        self._load_attempted = True
        try:
            from ultralytics import YOLO
        except Exception as exc:
            logger.warning("ultralytics unavailable (%s); traffic light Stage 1 disabled", exc)
            self._backend = "unavailable"
            return

        if self._engine_path.is_file():
            try:
                self._model = YOLO(str(self._engine_path), task="detect")
                self._backend = "tensorrt_fp16"
                logger.info("Loaded Stage 1 TensorRT engine: %s", self._engine_path)
                return
            except Exception as exc:
                logger.warning("Failed to load TensorRT engine %s (%s); falling back to PyTorch FP16", self._engine_path, exc)

        if self._pt_path.is_file():
            try:
                self._model = YOLO(str(self._pt_path))
                self._backend = "pytorch_fp16"
                logger.info("Loaded Stage 1 PyTorch fallback: %s", self._pt_path)
                return
            except Exception as exc:
                logger.warning("Failed to load PyTorch fallback %s (%s)", self._pt_path, exc)

        self._backend = "unavailable"

    def detect_poles(self, bgr: np.ndarray, conf_thresh: float = 0.18) -> tuple[list[dict[str, Any]], float]:
        self._ensure_model()
        if self._model is None:
            return [], 0.0
        t0 = time.perf_counter()
        try:
            res = self._model.predict(
                bgr,
                imgsz=640,
                conf=max(0.05, float(conf_thresh)),
                classes=[9],
                device=0,
                half=True,
                verbose=False,
            )[0]
        except Exception as exc:
            logger.warning("Stage 1 inference error: %s", exc)
            return [], 0.0
        infer_ms = round((time.perf_counter() - t0) * 1000.0, 2)
        poles: list[dict[str, Any]] = []
        if res.boxes is not None:
            for box in res.boxes:
                xyxy = [float(v) for v in box.xyxy[0].tolist()]
                poles.append({"xyxy": xyxy, "conf": float(box.conf[0])})
        return poles, infer_ms

    def _update_temporal(self, raw_state: str, debounce: int, hold_frames: int) -> None:
        if raw_state == "NONE":
            self._none_streak += 1
            if self._confirmed_state != "NONE":
                if self._none_streak > hold_frames:
                    self._confirmed_state = "NONE"
                    self._raw_state = "NONE"
                    self._streak = self._none_streak
            else:
                self._raw_state = "NONE"
                self._streak = self._none_streak
        else:
            self._none_streak = 0
            if raw_state == self._raw_state:
                self._streak += 1
            else:
                self._raw_state = raw_state
                self._streak = 1
            if self._streak >= debounce:
                self._confirmed_state = raw_state

    def process_frame(
        self,
        bgr: np.ndarray,
        cfg: dict[str, Any] | None = None,
        draw_overlay: bool = True,
        injected_poles: list[dict[str, Any]] | None = None,
    ) -> dict[str, Any]:
        c = cfg or {}
        roi_top = float(c.get("tl_roi_top", 0.02))
        # Ensure close-range poles in mid-lower frame (up to y_center <= 0.80) are never clipped
        roi_bottom = max(0.80, float(c.get("tl_roi_bottom", 0.80)))
        yolo_conf = float(c.get("tl_yolo_conf", 0.18))
        min_area = int(c.get("tl_min_area", 12))
        debounce = max(1, int(c.get("tl_debounce_frames", 3)))
        hold_frames = max(0, int(c.get("tl_hold_frames", 2)))

        now_mono = time.monotonic()
        if injected_poles is None and (now_mono - self._last_infer_mono) < self._min_infer_interval and self._last_result["ts"] > 0:
            if draw_overlay:
                self._draw_overlay(bgr, self._last_result)
            return dict(self._last_result)
        self._last_infer_mono = now_mono

        if injected_poles is not None:
            raw_poles, infer_ms = injected_poles, 0.0
        else:
            raw_poles, infer_ms = self.detect_poles(bgr, conf_thresh=yolo_conf)

        h, _w = bgr.shape[:2]
        primary_pole, valid_poles = select_primary_pole(
            raw_poles, img_h=h, roi_top=roi_top, roi_bottom=roi_bottom, min_aspect=1.15, min_area=100
        )
        # Close-range black-housing + glowing lamp fallback ONLY when YOLO finds no valid pole
        if primary_pole is None:
            fb_poles = detect_poles_fallback(bgr, roi_top=max(0.05, roi_top), roi_bottom=roi_bottom)
            if fb_poles:
                primary_pole, valid_poles = select_primary_pole(
                    fb_poles, img_h=h, roi_top=roi_top, roi_bottom=roi_bottom, min_aspect=1.15, min_area=400
                )

        if primary_pole is not None:
            s2 = classify_pole_lamp(bgr, primary_pole["xyxy"], min_area=min_area)
            raw_state = s2["state"]
            area = int(s2["area"])
            lamp_bbox = s2["bbox"]
            bright_core = int(s2["bright_core"])
            max_v = int(s2["max_v"])
            pole_bbox = primary_pole["xyxy"]
            pole_conf = float(primary_pole["conf"])
            pole_fallback = bool(primary_pole.get("fallback", False))
            source = str(s2.get("source", "none"))
            conf = pole_conf if raw_state != "NONE" else 0.0
        else:
            raw_state, area, lamp_bbox, bright_core, max_v = "NONE", 0, None, 0, 0
            pole_bbox, pole_conf, conf, source, pole_fallback = None, 0.0, 0.0, "none", False

        self._update_temporal(raw_state, debounce=debounce, hold_frames=hold_frames)

        now = time.time()
        self._last_ts = now
        self._last_result = {
            "state": self._confirmed_state,
            "raw_state": raw_state,
            "streak": self._streak,
            "area": area,
            "bbox": lamp_bbox,
            "pole_bbox": pole_bbox,
            "pole_conf": pole_conf,
            "pole_fallback": pole_fallback,
            "poles": valid_poles,
            "confidence": round(conf, 3),
            "bright_core": bright_core,
            "max_v": max_v,
            "infer_ms": infer_ms,
            "source": source,
            "backend": self._backend,
            "ts": now,
        }

        if draw_overlay:
            self._draw_overlay(bgr, self._last_result)
        return dict(self._last_result)

    @staticmethod
    def _draw_overlay(bgr: np.ndarray, res: dict[str, Any]) -> None:
        poles = res.get("poles") or []
        primary = res.get("pole_bbox")
        # Draw secondary/distant candidate poles in light gray
        for p in poles:
            xy = p.get("xyxy")
            if not xy or xy == primary:
                continue
            cv2.rectangle(bgr, (xy[0], xy[1]), (xy[2], xy[3]), (190, 190, 190), 1)

        # Draw primary Stage 1 pole bbox in cyan
        if primary:
            x1, y1, x2, y2 = primary
            cv2.rectangle(bgr, (x1, y1), (x2, y2), (235, 210, 30), 2)
            # Subtle horizontal zone dividers (40% and 60%)
            ph = y2 - y1
            cv2.line(bgr, (x1, y1 + int(ph * 0.40)), (x2, y1 + int(ph * 0.40)), (160, 160, 160), 1)
            cv2.line(bgr, (x1, y1 + int(ph * 0.60)), (x2, y1 + int(ph * 0.60)), (160, 160, 160), 1)
            cv2.putText(
                bgr,
                ("POLE(FB)" if res.get("pole_fallback") else f"POLE {res.get('pole_conf', 0.0):.2f}"),
                (max(2, x1), max(14, y1 - 4)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                (235, 210, 30),
                1,
                cv2.LINE_AA,
            )

        # Draw Stage 2 inner lamp bbox in RED or GREEN
        state = res.get("state", "NONE")
        lamp_bbox = res.get("bbox")
        color_map = {"RED": (38, 38, 230), "GREEN": (50, 210, 50), "NONE": (160, 160, 160)}
        col = color_map.get(state, (160, 160, 160))
        if lamp_bbox:
            bx, by, bw, bh = lamp_bbox
            cv2.rectangle(bgr, (bx - 2, by - 2), (bx + bw + 2, by + bh + 2), col, 2)
            cv2.putText(
                bgr,
                f"TL:{state}{('(POS)' if res.get('source') == 'pos' else '')} ({res.get('area', 0)}px)",
                (max(4, bx), min(bgr.shape[0] - 6, by + bh + 14)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.48,
                col,
                2,
                cv2.LINE_AA,
            )
        else:
            cv2.putText(
                bgr,
                f"TL:{state}",
                (8, 22),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.50,
                col,
                1,
                cv2.LINE_AA,
            )

    def get_snapshot(self) -> dict[str, Any]:
        return dict(self._last_result)
