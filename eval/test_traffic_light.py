#!/usr/bin/env python3
"""Offline unit tests for two-stage YOLOv8n + zoned traffic light detector & nav state machine."""

from __future__ import annotations

import sys
import tempfile
import threading
import time
from pathlib import Path

import cv2
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT))
sys.path.insert(0, str(REPO_ROOT / "web_console"))

from perception.traffic_light_detector import (
    TrafficLightDetector,
    classify_intersection_turn,
    classify_pole_lamp,
    select_primary_pole,
)
from nav_route_mixin import NavRouteMixin


def _make_pole_frame(
    top_red: bool = False,
    top_red_small: bool = False,
    mid_yellow: bool = False,
    mid_dark_orange: bool = False,
    bot_green: bool = False,
    white_core: bool = True,
    pole_xyxy=(215, 45, 265, 165),
) -> np.ndarray:
    img = np.full((360, 480, 3), (115, 110, 120), dtype=np.uint8)
    x1, y1, x2, y2 = pole_xyxy
    cx = (x1 + x2) // 2
    ph = y2 - y1
    cv2.rectangle(img, (x1, y1), (x2, y2), (16, 16, 16), -1)

    if top_red:
        ry = y1 + int(ph * 0.20)
        r_rad = 4 if top_red_small else 10
        cv2.circle(img, (cx, ry), r_rad, (20, 20, 240), -1)
        if white_core:
            cv2.circle(img, (cx, ry), max(2, r_rad // 2), (245, 245, 255), -1)
    if mid_yellow:
        my = y1 + int(ph * 0.50)
        cv2.circle(img, (cx, my), 10, (10, 225, 250), -1)
        cv2.circle(img, (cx, my), 5, (255, 255, 255), -1)
    if mid_dark_orange:
        my = y1 + int(ph * 0.50)
        cv2.ellipse(img, (cx, my), (8, 11), 0, 0, 360, (56, 66, 135), -1)
    if bot_green:
        gy = y1 + int(ph * 0.80)
        cv2.circle(img, (cx, gy), 10, (50, 210, 40), -1)
        if white_core:
            cv2.circle(img, (cx, gy), 5, (245, 255, 245), -1)
    return img


class _FakeUart:
    def __init__(self):
        self.cmds = []

    def send_structured(self, *args):
        self.cmds.append(args)
        return {"ok": True}

    def periodic_stop(self):
        pass

    def get_snapshot(self):
        return {"open": True, "c63a": {"estop_latch": False, "batt_latch": False, "voltage_v": 11.7}}


class _Harness(NavRouteMixin):
    def __init__(self, tmp_dir: Path):
        self.lock = threading.Lock()
        self.uart_mon = _FakeUart()
        self.pose = {"available": True, "x": 0.0, "y": 0.0, "yaw": 0.0}
        self.scan_points = []
        self.last_scan_ts = time.monotonic()
        self.map_raw = None
        self.map_meta = {"available": False}
        self.keepout_meta = {}
        self._drive_active = False
        self._last_drive_mono = 0.0
        self._active_map_id = "test_map"
        self._init_nav_route(tmp_dir)
        self._last_pose_mono = time.monotonic()

    def _nav_block_reason_locked(self):
        return None


def test_1_stage2_top_red_bot_green_and_debounce():
    det = TrafficLightDetector(enable_yolo=False)
    pole = [{"xyxy": [215, 45, 265, 165], "conf": 0.65}]

    red_img = _make_pole_frame(top_red=True, white_core=True)
    for i in range(2):
        r = det.process_frame(red_img.copy(), {"tl_debounce_frames": 3}, draw_overlay=False, injected_poles=pole)
        assert r["state"] == "NONE", f"frame {i} should not confirm yet: {r}"
    r = det.process_frame(red_img.copy(), {"tl_debounce_frames": 3}, draw_overlay=True, injected_poles=pole)
    assert r["state"] == "RED" and r["pole_bbox"] == [215, 45, 265, 165], r

    green_img = _make_pole_frame(bot_green=True, white_core=True)
    for _ in range(3):
        r = det.process_frame(green_img.copy(), {"tl_debounce_frames": 3}, draw_overlay=False, injected_poles=pole)
    assert r["state"] == "GREEN", r
    print("PASS test_1_stage2_top_red_bot_green_and_debounce")


def test_2_middle_zone_yellow_and_dark_orange_ignored():
    det = TrafficLightDetector(enable_yolo=False)
    pole = [{"xyxy": [215, 45, 265, 165], "conf": 0.72}]
    img = _make_pole_frame(mid_yellow=True, mid_dark_orange=False)
    for _ in range(3):
        r = det.process_frame(img.copy(), {"tl_debounce_frames": 3}, draw_overlay=False, injected_poles=pole)
    assert r["state"] == "NONE", f"Middle bright YELLOW must be skipped: {r}"

    img2 = _make_pole_frame(mid_dark_orange=True)
    for _ in range(3):
        r2 = det.process_frame(img2.copy(), {"tl_debounce_frames": 3}, draw_overlay=False, injected_poles=pole)
    assert r2["state"] == "NONE", f"Middle dark orange must be skipped: {r2}"
    print("PASS test_2_middle_zone_yellow_and_dark_orange_ignored")


def test_3_nearest_pole_selected_over_far_higher_conf():
    # Far pole has higher conf (0.85) but smaller area & higher y2; near pole has larger area & lower y2
    poles = [
        {"xyxy": [320, 40, 340, 85], "conf": 0.85},   # far: 20x45 = 900, y2=85
        {"xyxy": [30, 80, 75, 200], "conf": 0.32},    # near: 45x120 = 5400, y2=200
    ]
    primary, valid = select_primary_pole(poles, img_h=360)
    assert primary is not None and primary["xyxy"] == [30, 80, 75, 200], primary
    assert len(valid) == 2
    print("PASS test_3_nearest_pole_selected_over_far_higher_conf")


def test_4_same_pole_front_green_beats_side_small_red():
    img = _make_pole_frame(top_red=True, top_red_small=True, bot_green=True, white_core=True)
    s2 = classify_pole_lamp(img, [215, 45, 265, 165])
    assert s2["state"] == "GREEN", f"Large front GREEN must beat small side RED: {s2}"
    print(f"PASS test_4_same_pole_front_green_beats_side_small_red (score={s2['score']}, core={s2['bright_core']})")


def test_5_crosswalk_without_pole_rejected():
    det = TrafficLightDetector(enable_yolo=False)
    img = np.full((360, 480, 3), (120, 115, 128), dtype=np.uint8)
    for y in range(135, 195, 14):
        cv2.rectangle(img, (385, y), (455, y + 8), (168, 154, 196), -1)
    for _ in range(3):
        r = det.process_frame(img.copy(), draw_overlay=False, injected_poles=[])
    assert r["state"] == "NONE", r
    print("PASS test_5_crosswalk_without_pole_rejected")


def test_6_motion_brief_dropout_hold_state():
    det = TrafficLightDetector(enable_yolo=False)
    pole = [{"xyxy": [215, 45, 265, 165], "conf": 0.55}]
    green_img = _make_pole_frame(bot_green=True, white_core=True)
    for _ in range(3):
        r = det.process_frame(green_img.copy(), {"tl_debounce_frames": 3, "tl_hold_frames": 2}, draw_overlay=False, injected_poles=pole)
    assert r["state"] == "GREEN"
    blank_img = np.full((360, 480, 3), 120, dtype=np.uint8)
    # 2 missed frames -> hold GREEN
    for _ in range(2):
        r = det.process_frame(blank_img.copy(), {"tl_debounce_frames": 3, "tl_hold_frames": 2}, draw_overlay=False, injected_poles=[])
        assert r["state"] == "GREEN", r
    # 3rd missed frame -> clear to NONE
    r = det.process_frame(blank_img.copy(), {"tl_debounce_frames": 3, "tl_hold_frames": 2}, draw_overlay=False, injected_poles=[])
    assert r["state"] == "NONE", r
    print("PASS test_6_motion_brief_dropout_hold_state")


def test_7_turn_classification_and_right_exempt():
    straight_path = [[0.0, 0.0], [1.0, 0.0], [2.0, 0.0], [3.0, 0.0], [4.0, 0.0]]
    left_path = [[0.0, 0.0], [1.0, 0.0], [2.0, 0.0], [2.2, 0.4], [2.2, 1.2], [2.2, 2.0]]
    right_path = [[0.0, 0.0], [1.0, 0.0], [2.0, 0.0], [2.2, -0.4], [2.2, -1.2], [2.2, -2.0]]
    assert classify_intersection_turn(straight_path, 2.0, 0.0, 0.0)[0] == "STRAIGHT"
    assert classify_intersection_turn(left_path, 2.0, 0.0, 0.0)[0] == "LEFT_TURN"
    assert classify_intersection_turn(right_path, 2.0, 0.0, 0.0)[0] == "RIGHT_TURN"

    with tempfile.TemporaryDirectory() as td:
        h = _Harness(Path(td))
        h.add_traffic_light({"x": 2.0, "y": 0.0, "approach_yaw": 0.0, "name": "东口"})
        h.update_traffic_light_detection({"state": "RED", "raw_state": "RED", "streak": 4, "area": 120, "ts": time.time()})
        h.pose = {"available": True, "x": 1.45, "y": 0.0, "yaw": 0.0}
        h.nav_state["active"] = True
        h.nav_state["state"] = "NAVIGATING"
        h.nav_state["path"] = right_path
        h.nav_state["goal"] = [2.2, -2.0]
        h._run_nav_tick_locked(time.monotonic())
        assert h.nav_state["state"] == "NAVIGATING"
        assert h.nav_state["tl_state"]["action"] == "RIGHT_EXEMPT"
        assert h.nav_state["vx"] >= 150
    print("PASS test_7_turn_classification_and_right_exempt")


def test_8_straight_left_red_stop_green_go_and_yellow_pass():
    with tempfile.TemporaryDirectory() as td:
        h = _Harness(Path(td))
        assert h.nav_state["cfg"]["tl_stop_on_yellow"] is False
        assert abs(h.nav_state["cfg"]["tl_yolo_conf"] - 0.18) < 1e-6
        h.add_traffic_light({"x": 2.0, "y": 0.0, "approach_yaw": 0.0, "name": "北口"})
        h.nav_state["active"] = True
        h.nav_state["state"] = "NAVIGATING"
        h.nav_state["path"] = [[0.0, 0.0], [1.0, 0.0], [2.0, 0.0], [2.2, 0.5], [2.2, 1.8]]
        h.nav_state["goal"] = [2.2, 1.8]

        # YELLOW never stops
        h.update_traffic_light_detection({"state": "YELLOW", "raw_state": "YELLOW", "streak": 5, "area": 140, "ts": time.time()})
        h.pose = {"available": True, "x": 1.45, "y": 0.0, "yaw": 0.0}
        h._run_nav_tick_locked(time.monotonic())
        assert h.nav_state["state"] == "NAVIGATING" and h.nav_state["vx"] >= 150

        # RED stops at stop line
        h.update_traffic_light_detection({"state": "RED", "raw_state": "RED", "streak": 4, "area": 140, "ts": time.time()})
        h._run_nav_tick_locked(time.monotonic())
        assert h.nav_state["state"] == "TRAFFIC_LIGHT_WAIT" and h.nav_state["active"] is True and h.nav_state["vx"] == 0

        # GREEN resumes
        h.update_traffic_light_detection({"state": "GREEN", "raw_state": "GREEN", "streak": 3, "area": 150, "ts": time.time()})
        h._run_nav_tick_locked(time.monotonic())
        assert h.nav_state["state"] == "NAVIGATING" and h.nav_state["vx"] >= 150
    print("PASS test_8_straight_left_red_stop_green_go_and_yellow_pass")


def test_9_radar_obstacle_overrides_green_and_loop_rearm():
    with tempfile.TemporaryDirectory() as td:
        h = _Harness(Path(td))
        h.nav_state["cfg"]["obs_enabled"] = True
        h.nav_state["cfg"]["obs_auto_resume"] = False
        h.nav_state["cfg"]["obs_debounce_frames"] = 1
        h.nav_state["cfg"]["obs_min_points"] = 3
        res = h.add_traffic_light({"x": 2.0, "y": 0.0, "approach_yaw": 0.0})
        tl_id = res["item"]["id"]
        h.update_traffic_light_detection({"state": "GREEN", "raw_state": "GREEN", "streak": 5, "area": 150, "ts": time.time()})
        h.pose = {"available": True, "x": 1.45, "y": 0.0, "yaw": 0.0}
        h.scan_points = [(0.60, -0.02), (0.60, 0.0), (0.60, 0.02), (0.61, 0.01)]
        h.last_scan_ts = time.monotonic()
        h.nav_state["active"] = True
        h.nav_state["state"] = "NAVIGATING"
        h.nav_state["path"] = [[0.0, 0.0], [2.0, 0.0], [5.0, 0.0]]
        h.nav_state["goal"] = [5.0, 0.0]
        h._run_nav_tick_locked(time.monotonic())
        assert h.nav_state["state"] == "OBSTACLE_STOP" and h.nav_state["active"] is False

        # Loop re-arm after moving >1.5m away
        h.scan_points = []
        h._tl_cleared_ids.add(tl_id)
        h.pose = {"available": True, "x": 4.2, "y": 0.0, "yaw": 0.0}
        h.nav_state["active"] = True
        h.nav_state["state"] = "NAVIGATING"
        h._run_nav_tick_locked(time.monotonic())
        assert tl_id not in h._tl_cleared_ids
    print("PASS test_9_radar_obstacle_overrides_green_and_loop_rearm")



def test_10_far_pole_white_core_position_3lamp_and_2lamp():
    """Small far pole (16x40) with pure white overexposed core: top=RED, mid=NONE, bot=GREEN (3-lamp & 2-lamp)."""
    # Verify Stage 1 min_area=100 accepts tiny 8x14 = 112 px pole
    p_tiny, _ = select_primary_pole([{"xyxy": [200, 60, 208, 74], "conf": 0.22}], img_h=360)
    assert p_tiny is not None and p_tiny["area"] >= 100

    pole = [200, 60, 216, 100]  # 16x40 px
    for frac, expected in ((0.17, "RED"), (0.25, "RED"), (0.50, "NONE"), (0.75, "GREEN"), (0.83, "GREEN")):
        img = np.full((360, 480, 3), (120, 120, 120), dtype=np.uint8)
        cv2.rectangle(img, (pole[0], pole[1]), (pole[2], pole[3]), (22, 22, 22), -1)
        cy = pole[1] + int(round((pole[3] - pole[1]) * frac))
        cx = (pole[0] + pole[2]) // 2
        # Pure white overexposed 4x4 core (zero colored halo -> Level 1 misses, Level 2 handles!)
        cv2.circle(img, (cx, cy), 2, (248, 250, 252), -1)
        res = classify_pole_lamp(img, pole)
        assert res["state"] == expected, f"frac={frac} expected {expected}, got {res}"
        if expected != "NONE":
            assert res["source"] == "pos", f"Expected Level 2 source='pos', got {res}"
    print("PASS test_10_far_pole_white_core_position_3lamp_and_2lamp")


def test_11_unlit_housing_with_edge_white_wall_rejected():
    """Unlit dark housing with bright white wall leaking on left/right 12% edges must output NONE."""
    pole = [200, 60, 220, 110]  # 20x50 px
    img = np.full((360, 480, 3), (235, 235, 235), dtype=np.uint8)  # bright white wall behind pole
    # Inner dark housing slightly narrower than bbox so 2px white wall leaks into left/right edges (<15%)
    cv2.rectangle(img, (pole[0] + 2, pole[1]), (pole[2] - 2, pole[3]), (25, 25, 25), -1)
    res = classify_pole_lamp(img, pole)
    assert res["state"] == "NONE", f"Edge white wall bleed wrongly triggered pos fallback: {res}"
    print("PASS test_11_unlit_housing_with_edge_white_wall_rejected")


def test_12_level2_stronger_front_core_beats_weak_opposite():
    """When Level 2 sees both a tiny dim top spot and a larger brighter bottom core, bottom GREEN wins."""
    pole = [200, 60, 220, 110]  # 20x50 px
    img = np.full((360, 480, 3), (120, 120, 120), dtype=np.uint8)
    cv2.rectangle(img, (pole[0], pole[1]), (pole[2], pole[3]), (20, 20, 20), -1)
    # Weak tiny spot in top (20%)
    cv2.rectangle(img, (209, 69), (211, 70), (205, 205, 205), -1)
    # Strong bright core in bottom (80%)
    cv2.circle(img, (210, 100), 3, (250, 255, 250), -1)
    res = classify_pole_lamp(img, pole)
    assert res["state"] == "GREEN" and res["source"] == "pos", f"Expected strong bottom GREEN(POS), got {res}"
    print(f"PASS test_12_level2_stronger_front_core_beats_weak_opposite (area={res['area']}, score={res['score']})")



def test_13_red_wait_survives_watchdog_and_resumes_on_green_color_and_pos():
    """TRAFFIC_LIGHT_WAIT must clear _drive_active (no deadman watchdog cancel), then resume on GREEN (color & pos) without re-locking."""
    for src_kind in ("color", "pos"):
        with tempfile.TemporaryDirectory() as td:
            h = _Harness(Path(td))
            res = h.add_traffic_light({"x": 2.0, "y": 0.0, "approach_yaw": 0.0, "name": "路口#1"})
            tl_id = res["item"]["id"]
            h.nav_state["active"] = True
            h.nav_state["state"] = "NAVIGATING"
            h.nav_state["path"] = [[0.0, 0.0], [1.0, 0.0], [2.0, 0.0], [2.2, 0.5], [2.2, 1.8]]
            h.nav_state["goal"] = [2.2, 1.8]

            # Car was actively driving before hitting red light
            h._drive_active = True
            h._last_drive_mono = time.monotonic() - 0.1
            h.pose = {"available": True, "x": 1.45, "y": 0.0, "yaw": 0.0}
            h.update_traffic_light_detection({"state": "RED", "raw_state": "RED", "streak": 5, "area": 150, "source": src_kind, "ts": time.time()})
            h._run_nav_tick_locked(time.monotonic())

            assert h.nav_state["state"] == "TRAFFIC_LIGHT_WAIT"
            assert h.nav_state["active"] is True
            assert h.nav_state["vx"] == 0
            # Crucial: _drive_active MUST be False so deadman watchdog (>300ms) never cancels nav during red-light wait!
            assert h._drive_active is False, "_drive_active stayed True during TRAFFIC_LIGHT_WAIT -> watchdog would kill nav!"

            # Light turns GREEN (either color or pos) -> immediately resumes with non-zero vx >= 150
            h.update_traffic_light_detection({"state": "GREEN", "raw_state": "GREEN", "streak": 3, "area": 40, "source": src_kind, "ts": time.time()})
            h._run_nav_tick_locked(time.monotonic())
            assert h.nav_state["state"] == "NAVIGATING", h.nav_state
            assert h.nav_state["active"] is True
            assert h.nav_state["vx"] >= 150, h.nav_state["vx"]
            assert h._drive_active is True
            assert tl_id in h._tl_cleared_ids

            # Next tick still at stop line, even if light briefly becomes NONE/RED -> green-passed latch prevents re-locking!
            h.update_traffic_light_detection({"state": "NONE", "raw_state": "NONE", "streak": 3, "area": 0, "source": "none", "ts": time.time()})
            h._run_nav_tick_locked(time.monotonic())
            assert h.nav_state["state"] == "NAVIGATING" and h.nav_state["vx"] >= 150
    print("PASS test_13_red_wait_survives_watchdog_and_resumes_on_green_color_and_pos")



def test_14_straight_line_smooth_convergence_no_oscillation():
    """Verify 0.05m resampling, continuous lookahead, micro-deadband, and non-oscillatory straight convergence."""
    import math
    from nav_route_mixin import _smooth_and_resample_path, CENTER_CMD

    noisy = [[i * 0.20, (0.018 if i % 2 == 0 else -0.018)] for i in range(21)]
    smooth = _smooth_and_resample_path(noisy, spacing_m=0.05, closed=False)
    assert len(smooth) >= 75, f"Expected 0.05m resampled points, got {len(smooth)}"
    max_y = max(abs(pt[1]) for pt in smooth[6:-6])
    assert max_y < 0.010, f"Path jitter not smoothed enough: max_y={max_y}"

    with tempfile.TemporaryDirectory() as td:
        h = _Harness(Path(td))
        h.nav_state["cfg"]["lookahead_m"] = 0.45
        h.nav_state["cfg"]["kp"] = 0.85
        h.nav_state["cfg"]["ki"] = 0.02
        h.nav_state["cfg"]["kd"] = 0.08
        h.nav_state["cfg"]["obs_enabled"] = False
        h._begin_nav_locked([[0.0, 0.0], [1.0, 0.0], [2.0, 0.0], [4.0, 0.0]], [4.0, 0.0], "test", preview=False)

        x, y, yaw = 0.2, 0.06, 0.0
        L = 0.26
        v_mps = 0.35
        dt = 0.10
        ys = []
        sign_flips = 0
        prev_y = y
        t_sim = time.monotonic()
        for _ in range(45):
            h.pose = {"available": True, "x": x, "y": y, "yaw": yaw}
            h._last_pose_mono = t_sim
            h._run_nav_tick_locked(t_sim)
            rel = h.nav_state["steer"] - CENTER_CMD
            delta = -(rel / 1450.0) * 0.38
            x += v_mps * math.cos(yaw) * dt
            y += v_mps * math.sin(yaw) * dt
            yaw += (v_mps / L) * math.tan(delta) * dt
            ys.append(y)
            if (prev_y > 0.008 and y < -0.008) or (prev_y < -0.008 and y > 0.008):
                sign_flips += 1
            prev_y = y
            t_sim += dt

        assert abs(ys[-1]) < 0.025, f"Did not converge onto straight line: final y={ys[-1]:.4f}m"
        assert min(ys) > -0.025, f"Overshot opposite side too much: min_y={min(ys):.4f}m"
        assert sign_flips <= 1, f"Oscillated across centerline (sign_flips={sign_flips})"

        h.pose = {"available": True, "x": 1.5, "y": 0.012, "yaw": math.radians(1.0)}
        h._nav_prev_steer = 0
        h._run_nav_tick_locked(t_sim)
        assert h.nav_state["steer"] == CENTER_CMD, f"Expected deadband CENTER_CMD={CENTER_CMD}, got {h.nav_state['steer']}"
    print(f"PASS test_14_straight_line_smooth_convergence_no_oscillation (final_y={ys[-1]*100:.2f}cm, min_y={min(ys)*100:.2f}cm, flips={sign_flips})")



def test_15_close_range_2lamp_fallback_when_yolo_empty_and_negatives():
    """When YOLO returns [], close-range black 2-lamp housing in lower-mid frame (y~0.50..0.78) triggers POLE(FB) -> GREEN/RED; orange chair/crosswalk -> NONE."""
    det = TrafficLightDetector(enable_yolo=False)

    # 1) Close-range 2-lamp black housing in lower-mid frame (y: 175..285 => cy=230=0.64H, bottom=0.79H) with glowing GREEN
    img_g = _make_pole_frame(bot_green=True, white_core=True, pole_xyxy=(210, 175, 265, 285))
    for _ in range(3):
        rg = det.process_frame(img_g.copy(), {"tl_debounce_frames": 3, "tl_roi_bottom": 0.58}, draw_overlay=True, injected_poles=[])
    assert rg["state"] == "GREEN" and rg["pole_fallback"] is True and rg["pole_bbox"] is not None, f"Fallback GREEN failed: {rg}"

    # 2) Same close-range black housing with glowing RED in top half
    det.reset()
    img_r = _make_pole_frame(top_red=True, white_core=True, pole_xyxy=(210, 175, 265, 285))
    for _ in range(3):
        rr = det.process_frame(img_r.copy(), {"tl_debounce_frames": 3}, draw_overlay=False, injected_poles=[])
    assert rr["state"] == "RED" and rr["pole_fallback"] is True, f"Fallback RED failed: {rr}"

    # 3) Negative: bright orange chair + white wall + pink crosswalk (no vertical black housing!) -> MUST output NONE
    det.reset()
    neg = np.full((360, 480, 3), (185, 185, 190), dtype=np.uint8)
    # Orange chair backrest
    cv2.rectangle(neg, (80, 120), (170, 260), (40, 120, 235), -1)
    # Pinkish crosswalk stripes
    for yy in range(180, 250, 14):
        cv2.rectangle(neg, (340, yy), (440, yy + 8), (175, 160, 210), -1)
    for _ in range(3):
        rn = det.process_frame(neg.copy(), {"tl_debounce_frames": 3}, draw_overlay=False, injected_poles=[])
    assert rn["state"] == "NONE" and rn["pole_bbox"] is None, f"Negative chair/crosswalk triggered fallback: {rn}"
    print(f"PASS test_15_close_range_2lamp_fallback_when_yolo_empty_and_negatives (fb_bbox={rg['pole_bbox']})")



def test_16_side_face_green_does_not_override_front_red():
    """On a 4-sided pole at an oblique turn angle, a larger side-edge GREEN (rel_x < 0.22) must NOT override a centered front RED."""
    pole = [200, 50, 260, 170]  # w=60, h=120
    img = np.full((360, 480, 3), (115, 115, 120), dtype=np.uint8)
    cv2.rectangle(img, (pole[0], pole[1]), (pole[2], pole[3]), (16, 16, 16), -1)

    # Front-facing small RED lamp in upper-center (cx=232 => rel_x=0.53, r=6)
    cv2.circle(img, (232, 74), 6, (20, 20, 240), -1)
    cv2.circle(img, (232, 74), 3, (250, 250, 255), -1)

    # Larger bright GREEN lamp squeezed on leftmost side face (x=202..211 => cx=206.5 => rel_x=0.11 < 0.22, area ~200 px)
    cv2.rectangle(img, (202, 132), (211, 155), (45, 225, 35), -1)
    cv2.rectangle(img, (204, 138), (209, 149), (245, 255, 245), -1)

    res = classify_pole_lamp(img, pole)
    assert res["state"] == "RED", f"Side-edge GREEN wrongly overrode centered front RED: {res}"
    assert res["bbox"] is not None and res["bbox"][0] >= 220, f"Expected centered RED bbox, got {res}"
    print(f"PASS test_16_side_face_green_does_not_override_front_red (state={res['state']}, bbox={res['bbox']}, area={res['area']})")



def test_17_misaligned_annotation_yaw_still_classifies_straight():
    """Even when manual approach_yaw is off by +22 deg on a gentle curve, route-tangent theta_in classifies it as STRAIGHT (not RIGHT_TURN)."""
    import math
    # Route going along -166 deg with a gentle -18 deg curve after stop line (total -39.8 deg vs bad annotation, but only -18 deg vs true route tangent!)
    pts = []
    # Entry segment (0..1.5m along -166 deg)
    a_in = math.radians(-166.0)
    a_out = math.radians(-184.0)  # gentle 18 deg right bend
    for k in range(30):
        s = k * 0.05
        pts.append([s * math.cos(a_in), s * math.sin(a_in)])
    sx, sy = pts[-1]
    for k in range(1, 30):
        s = k * 0.05
        pts.append([sx + s * math.cos(a_out), sy + s * math.sin(a_out)])

    bad_annotation_yaw = math.radians(-144.0)  # +22 deg off from true route (-166 deg)!
    intent, delta_deg = classify_intersection_turn(pts, sx, sy, bad_annotation_yaw, turn_deg=35.0, looping=False)
    assert intent == "STRAIGHT", f"Misaligned annotation yaw wrongly caused {intent} (delta={delta_deg}deg)"
    assert abs(delta_deg) < 25.0, f"Expected true tangent delta ~-18 deg, got {delta_deg}"
    print(f"PASS test_17_misaligned_annotation_yaw_still_classifies_straight (intent={intent}, delta={delta_deg:+.1f}deg)")



def test_18_wide_stopline_borrow_lane_triggers_and_opposite_ignored():
    """Borrowing opposite lane (lateral=0.85m <= 0.80+0.15=0.95m) in forward direction MUST trigger RED stop; same spot heading 180 deg MUST be ignored."""
    import math
    with tempfile.TemporaryDirectory() as td:
        h = _Harness(Path(td))
        h.nav_state["cfg"]["obs_enabled"] = False
        h.add_traffic_light({"x": 2.0, "y": 0.0, "approach_yaw": 0.0, "name": "宽停止线路口"})
        h.update_traffic_light_detection({"state": "RED", "raw_state": "RED", "streak": 4, "area": 120, "ts": time.time()})
        h.nav_state["active"] = True
        h.nav_state["state"] = "NAVIGATING"
        h.nav_state["path"] = [[0.0, 0.85], [1.0, 0.85], [2.0, 0.85], [3.5, 0.85]]
        h.nav_state["goal"] = [3.5, 0.85]

        # 1) Forward direction (yaw=0) with lateral offset 0.85m (borrowing lane!), front bumper at 1.85m (0.15m before x=2.0) -> MUST STOP
        h.pose = {"available": True, "x": 1.45, "y": 0.85, "yaw": 0.0}
        h._run_nav_tick_locked(time.monotonic())
        assert h.nav_state["state"] == "TRAFFIC_LIGHT_WAIT" and h.nav_state["vx"] == 0, h.nav_state

        # 2) Same borrowed-lane spot heading OPPOSITE direction (yaw=pi, 180 deg) -> MUST IGNORE and keep driving!
        h2 = _Harness(Path(td))
        h2.nav_state["cfg"]["obs_enabled"] = False
        h2.add_traffic_light({"x": 2.0, "y": 0.0, "approach_yaw": 0.0, "name": "宽停止线路口"})
        h2.update_traffic_light_detection({"state": "RED", "raw_state": "RED", "streak": 4, "area": 120, "ts": time.time()})
        h2.nav_state["active"] = True
        h2.nav_state["state"] = "NAVIGATING"
        h2.nav_state["path"] = [[3.5, 0.85], [2.0, 0.85], [1.0, 0.85], [0.0, 0.85]]
        h2.nav_state["goal"] = [0.0, 0.85]
        h2.pose = {"available": True, "x": 1.45, "y": 0.85, "yaw": math.pi}
        h2._run_nav_tick_locked(time.monotonic())
        assert h2.nav_state["state"] == "NAVIGATING" and h2.nav_state["vx"] >= 150, f"Opposite lane wrongly stopped: {h2.nav_state}"
    print("PASS test_18_wide_stopline_borrow_lane_triggers_and_opposite_ignored")


def test_19_front_bumper_offset_stops_before_line():
    """With lidar_to_front_m=0.40m and tl_stop_dist_m=0.25m, robot stops when lidar center is ~0.65m before line (front bumper 0.25m before line, never protruding)."""
    with tempfile.TemporaryDirectory() as td:
        h = _Harness(Path(td))
        h.nav_state["cfg"]["obs_enabled"] = False
        h.nav_state["cfg"]["lidar_to_front_m"] = 0.40
        h.nav_state["cfg"]["tl_stop_dist_m"] = 0.25
        h.add_traffic_light({"x": 2.0, "y": 0.0, "approach_yaw": 0.0, "name": "前悬测距路口"})
        h.update_traffic_light_detection({"state": "RED", "raw_state": "RED", "streak": 4, "area": 120, "ts": time.time()})
        h.nav_state["active"] = True
        h.nav_state["state"] = "NAVIGATING"
        h.nav_state["path"] = [[0.0, 0.0], [1.0, 0.0], [2.0, 0.0], [3.5, 0.0]]
        h.nav_state["goal"] = [3.5, 0.0]

        # Lidar center at x=1.00 (center_along=1.00m -> front_dist=0.60m > 0.25m) -> RED_APPROACH (still moving smoothly)
        h.pose = {"available": True, "x": 1.00, "y": 0.0, "yaw": 0.0}
        h._run_nav_tick_locked(time.monotonic())
        assert h.nav_state["state"] == "NAVIGATING" and h.nav_state["tl_state"]["action"] == "RED_APPROACH", h.nav_state

        # Lidar center at x=1.36 (center_along=0.64m -> front_dist=0.24m <= 0.25m) -> STOPS BEFORE LINE!
        h.pose = {"available": True, "x": 1.36, "y": 0.0, "yaw": 0.0}
        h._run_nav_tick_locked(time.monotonic())
        assert h.nav_state["state"] == "TRAFFIC_LIGHT_WAIT" and h.nav_state["vx"] == 0, h.nav_state
        assert abs(h.nav_state["tl_state"]["along_m"] - 0.24) < 0.02, h.nav_state["tl_state"]
    print("PASS test_19_front_bumper_offset_stops_before_line (lidar_dist=0.64m, front_dist=0.24m)")




def test_20_direct_green_pass_announces_once():
    """Approaching intersection directly on GREEN (without prior RED wait) announces tl_green_go once and never repeats in the same intersection."""
    class _SpyAnnouncer:
        def __init__(self):
            self.calls = []
        def announce(self, key, force=False):
            self.calls.append(key)
            return True

    with tempfile.TemporaryDirectory() as td:
        h = _Harness(Path(td))
        spy = _SpyAnnouncer()
        h.announcer = spy
        h.nav_state["cfg"]["obs_enabled"] = False
        h.add_traffic_light({"x": 2.0, "y": 0.0, "approach_yaw": 0.0, "name": "直接绿灯路口"})
        h.update_traffic_light_detection({"state": "GREEN", "raw_state": "GREEN", "streak": 4, "area": 130, "ts": time.time()})
        h.nav_state["active"] = True
        h.nav_state["state"] = "NAVIGATING"
        h.nav_state["path"] = [[0.0, 0.0], [1.0, 0.0], [2.0, 0.0], [3.5, 0.0]]
        h.nav_state["goal"] = [3.5, 0.0]

        # First tick inside trigger corridor on GREEN -> announces tl_green_go once
        h.pose = {"available": True, "x": 1.10, "y": 0.0, "yaw": 0.0}
        h._run_nav_tick_locked(time.monotonic())
        assert h.nav_state["state"] == "NAVIGATING" and h.nav_state["vx"] >= 150, h.nav_state
        assert h.nav_state["tl_state"]["action"] == "GREEN_GO", h.nav_state["tl_state"]
        assert spy.calls == ["tl_green_go"], f"Expected 1 tl_green_go, got {spy.calls}"

        # Second tick closer to line -> already in _tl_cleared_ids -> CLEARED, no duplicate announce
        h.pose = {"available": True, "x": 1.35, "y": 0.0, "yaw": 0.0}
        h._run_nav_tick_locked(time.monotonic())
        assert h.nav_state["state"] == "NAVIGATING" and h.nav_state["tl_state"]["action"] == "CLEARED", h.nav_state["tl_state"]
        assert spy.calls == ["tl_green_go"], f"Unexpected duplicate announce: {spy.calls}"
    print("PASS test_20_direct_green_pass_announces_once")


if __name__ == "__main__":
    test_1_stage2_top_red_bot_green_and_debounce()
    test_2_middle_zone_yellow_and_dark_orange_ignored()
    test_3_nearest_pole_selected_over_far_higher_conf()
    test_4_same_pole_front_green_beats_side_small_red()
    test_5_crosswalk_without_pole_rejected()
    test_6_motion_brief_dropout_hold_state()
    test_7_turn_classification_and_right_exempt()
    test_8_straight_left_red_stop_green_go_and_yellow_pass()
    test_9_radar_obstacle_overrides_green_and_loop_rearm()
    test_10_far_pole_white_core_position_3lamp_and_2lamp()
    test_11_unlit_housing_with_edge_white_wall_rejected()
    test_12_level2_stronger_front_core_beats_weak_opposite()
    test_13_red_wait_survives_watchdog_and_resumes_on_green_color_and_pos()
    test_14_straight_line_smooth_convergence_no_oscillation()
    test_15_close_range_2lamp_fallback_when_yolo_empty_and_negatives()
    test_16_side_face_green_does_not_override_front_red()
    test_17_misaligned_annotation_yaw_still_classifies_straight()
    test_18_wide_stopline_borrow_lane_triggers_and_opposite_ignored()
    test_19_front_bumper_offset_stops_before_line()
    test_20_direct_green_pass_announces_once()
    print("ALL 20 TRAFFIC LIGHT & SMOOTH TRACKING TESTS PASSED")
