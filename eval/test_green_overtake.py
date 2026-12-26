"""Offline unit tests for Astra Pro RGB-D green-tag lead car detection & virtual obstacle overtaking."""

from __future__ import annotations

import math
import sys
import tempfile
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "web_console"))
sys.path.insert(0, str(ROOT / "eval"))

from perception.green_car_detector import (
    GreenCarDetector,
    estimate_depth_median_m,
    project_camera_to_body_xy,
)
from test_obstacle_avoidance import _make_straight


def _make_bgr(w=480, h=360, fill=(40, 40, 40)):
    img = np.zeros((h, w, 3), dtype=np.uint8)
    img[:, :] = fill
    return img


def test_1_lower_roi_isolates_upper_green_traffic_light_and_low_sat_noise():
    det = GreenCarDetector()
    bgr = _make_bgr(480, 360)
    # 1) Bright pure green traffic light in UPPER half (y=40..90 < 45% of 360 = 162) -> MUST be ignored
    cv2.rectangle(bgr, (220, 40), (260, 90), (0, 220, 0), -1)
    # 2) Low-saturation gray-cyan floor reflection in LOWER half (H~78, S~70, V~65) -> MUST be rejected by S>=95
    low_sat_hsv = np.full((50, 80, 3), (78, 70, 65), dtype=np.uint8)
    bgr[290:340, 50:130] = cv2.cvtColor(low_sat_hsv, cv2.COLOR_HSV2BGR)
    depth = np.full((360, 480), 1.0, dtype=np.float32)

    res = det.process_frame(bgr, depth, now_ts=10.0)
    assert not res["raw_detected"] and not res["detected"], res
    print("PASS test_1_lower_roi_isolates_upper_green_traffic_light_and_low_sat_noise")


def test_2_depth_median_filters_zeros_outliers_and_projects_body_xy():
    depth = np.zeros((480, 640), dtype=np.float32)
    # Place valid 1.05m depth in center 50% of bbox (280, 260, 80, 80) mixed with zeros and 0.05m noise
    depth[280:320, 300:340] = 1.05
    depth[280:290, 300:340] = 0.0   # zeros must be ignored
    depth[315:320, 300:340] = 0.05  # < 0.20m noise must be ignored
    med, cnt = estimate_depth_median_m(depth, (280, 260, 80, 80), (480, 640))
    assert med is not None and abs(med - 1.05) < 1e-3 and cnt > 0, (med, cnt)

    # Center pixel -> dy ~ 0, dx ~ dist
    dx0, dy0 = project_camera_to_body_xy(1.05, 320.0, 640, hfov_deg=60.0)
    assert abs(dx0 - 1.05) < 1e-3 and abs(dy0) < 1e-3, (dx0, dy0)
    # Left of center (cx=160 -> norm_left=+0.25 -> +15 deg) -> positive dy_left
    dxL, dyL = project_camera_to_body_xy(1.00, 160.0, 640, hfov_deg=60.0)
    assert abs(dxL - math.cos(math.radians(15.0))) < 1e-3
    assert abs(dyL - math.sin(math.radians(15.0))) < 1e-3 and dyL > 0
    print(f"PASS test_2_depth_median_filters_zeros_outliers_and_projects_body_xy (med={med:.2f}m)")


def test_3_debounce_3_frames_and_distance_gate():
    det = GreenCarDetector()
    bgr = _make_bgr(480, 360)
    # Realistic green sticker matching Orin calibration (H=64, S=180, V=85) in lower half
    tag_hsv = np.full((44, 30, 3), (64, 180, 85), dtype=np.uint8)
    bgr[210:254, 225:255] = cv2.cvtColor(tag_hsv, cv2.COLOR_HSV2BGR)

    # Out-of-range distance (2.20m > 1.80m) -> rejected
    d_far = np.full((360, 480), 2.20, dtype=np.float32)
    r_far = det.process_frame(bgr, d_far, now_ts=1.0)
    assert not r_far["raw_detected"] and not r_far["detected"], r_far

    # Grounded compact car depth cluster (1.02m) containing green sticker: requires 3 consecutive frames
    d_ok = np.full((360, 480), 3.50, dtype=np.float32)
    d_ok[195:290, 175:305] = 1.02
    r1 = det.process_frame(bgr, d_ok, now_ts=2.0)
    r2 = det.process_frame(bgr, d_ok, now_ts=2.2)
    r3 = det.process_frame(bgr, d_ok, now_ts=2.4)
    assert r1["raw_detected"] and not r1["detected"] and r1["streak"] == 1
    assert r2["raw_detected"] and not r2["detected"] and r2["streak"] == 2
    assert r3["detected"] and r3["streak"] == 3 and r3["source"] == "depth+green" and abs(r3["dist_m"] - 1.02) < 0.02, r3
    print("PASS test_3_debounce_3_frames_and_distance_gate")


def test_4_virtual_obstacle_triggers_left_detour_passes_returns_and_respects_priority():
    with tempfile.TemporaryDirectory() as td:
        h = _make_straight(Path(td))
        h.nav_state["active"] = True
        h.nav_state["state"] = "NAVIGATING"
        h.nav_state["cfg"]["overtake_enabled"] = True
        h.nav_state["cfg"]["overtake_trigger_dist_m"] = 1.10
        h.nav_state["cfg"]["overtake_hold_dist_m"] = 0.80
        h.nav_state["cfg"]["obs_detour_enabled"] = True
        h.nav_state["cfg"]["obs_detour_clear_s"] = 0.5
        h.pose = {"available": True, "x": 1.0, "y": 0.0, "yaw": 0.0}
        h.scan_points = []
        t = 100.0

        # 1) Confirmed green lead car at 1.05m ahead, -0.04m lat -> injects virtual obstacle & starts LEFT detour
        h.update_green_car_detection({
            "detected": True, "raw_detected": True, "streak": 3,
            "dist_m": 1.05, "dx_m": 1.05, "dy_m": -0.04, "ts": t,
        })
        h.pose_ts = time.monotonic()
        h.last_scan_ts = t
        h._run_nav_tick_locked(t)
        assert h._detour_active and h._detour_side == 1, (h._detour_active, h._detour_side)
        assert h._virtual_obs_map is not None and abs(h._virtual_obs_map["x"] - 2.05) < 0.02, h._virtual_obs_map
        ov_logs = [e for e in h.get_event_logs() if e["tag"] == "OVERTAKE" and "发现绿色前车" in e["msg"]]
        assert len(ov_logs) == 1, ov_logs

        # 2) While alongside virtual obstacle (x=1.80 -> v_fx=+0.25 > -0.25), stays in left detour (no premature return)
        for step in range(8):
            t += 0.1
            h.pose["x"] = 1.1 + step * 0.10
            h.pose_ts = time.monotonic()
            h.last_scan_ts = t
            h._run_nav_tick_locked(t)
        assert h._detour_active and not getattr(h, "_detour_returning", False), (h._detour_active, h._detour_returning)

        # 3) Pass beyond virtual obstacle & finish hold distance (0.80m) + return ramp -> clears virtual obs
        for step in range(45):
            t += 0.1
            h.pose["x"] = 2.45 + step * 0.05
            h.pose_ts = time.monotonic()
            h.last_scan_ts = t
            h._run_nav_tick_locked(t)
        assert not h._detour_active and h._virtual_obs_map is None, (h._detour_active, h._virtual_obs_map)
        ov_msgs = [e["msg"] for e in h.get_event_logs() if e["tag"] == "OVERTAKE"]
        assert any("发现绿色前车" in m for m in ov_msgs) and any("直行保持" in m for m in ov_msgs) and any("平滑回正" in m for m in ov_msgs), ov_msgs

        # 4) Cancel / stop clears any residual virtual obstacle
        h._virtual_obs_map = {"x": 3.0, "y": 0.0}
        h._reset_nav_pid()
        assert h._virtual_obs_map is None
    print("PASS test_4_virtual_obstacle_triggers_left_detour_passes_returns_and_respects_priority")



def test_5_no_green_tag_depth_car_with_wheels_detected():
    det = GreenCarDetector()
    # Completely gray/white car with NO green pixels, dark wheels at bottom
    bgr = _make_bgr(480, 360, fill=(140, 140, 140))
    # Car body (neutral silver/gray) + two dark wheels at bottom of bbox
    cv2.rectangle(bgr, (170, 180), (310, 310), (160, 160, 160), -1)
    cv2.rectangle(bgr, (180, 270), (215, 310), (20, 20, 20), -1)
    cv2.rectangle(bgr, (265, 270), (300, 310), (20, 20, 20), -1)

    # Depth map: far background 3.5m everywhere, compact foreground car at 0.92m
    depth = np.full((360, 480), 3.50, dtype=np.float32)
    depth[180:310, 170:310] = 0.92
    # Add a roadside pillar far to the right (lat > 0.50m) at 1.40m -> must be ignored
    depth[180:300, 420:460] = 1.40

    r1 = det.process_frame(bgr, depth, now_ts=1.0)
    r2 = det.process_frame(bgr, depth, now_ts=1.2)
    r3 = det.process_frame(bgr, depth, now_ts=1.4, draw_overlay=True)
    assert r1["raw_detected"] and not r1["detected"]
    assert r2["raw_detected"] and not r2["detected"]
    assert r3["detected"] and r3['source'] == "depth", r3
    assert abs(r3['dist_m'] - 0.92) < 0.02 and abs(r3["dy_m"]) < 0.05, r3
    bx, by, bw, bh = r3['bbox']
    assert bw >= 120 and bh >= 110, r3['bbox']
    print(f"PASS test_5_no_green_tag_depth_car_with_wheels_detected (bbox={r3['bbox']}, dist={r3['dist_m']}m, src={r3['source']})")



def test_6_overtake_three_stage_cut_hold_return():
    with tempfile.TemporaryDirectory() as td:
        h = _make_straight(Path(td))
        h.nav_state["active"] = True
        h.nav_state["state"] = "NAVIGATING"
        h.nav_state["cfg"]["overtake_enabled"] = True
        h.nav_state["cfg"]["overtake_trigger_dist_m"] = 1.45
        h.nav_state["cfg"]["overtake_hold_dist_m"] = 0.80
        h.nav_state["cfg"]["overtake_hold_max_s"] = 3.0
        h.nav_state["cfg"]["obs_detour_enabled"] = True
        h.nav_state["cfg"]["obs_detour_offset_m"] = 0.50
        h.pose = {"available": True, "x": 1.0, "y": 0.0, "yaw": 0.0}
        h.scan_points = []
        t = 200.0

        # Stage 1: Trigger at 1.35m -> cut_out toward 0.75m left offset
        h.update_green_car_detection({
            "detected": True, "raw_detected": True, "streak": 2,
            "dist_m": 1.35, "dx_m": 1.35, "dy_m": 0.0, "ts": t,
        })
        h.pose_ts = time.monotonic()
        h.last_scan_ts = t
        h._run_nav_tick_locked(t)
        assert h._detour_active and abs(h._detour_target_offset_m - 0.75) < 1e-3, h._detour_target_offset_m
        assert h._virtual_obs_map["phase"] == "cut_out", h._virtual_obs_map

        # Ramp up to >= 85% of 0.75m (0.6375m) at 0.85m/s -> ~8 ticks (0.8s) enters "hold"
        for _ in range(9):
            t += 0.1
            h.pose["x"] += 0.08
            h.pose_ts = time.monotonic()
            h.last_scan_ts = t
            h._run_nav_tick_locked(t)
        assert h._virtual_obs_map["phase"] == "hold", h._virtual_obs_map
        assert abs(h._detour_offset_m - 0.75) < 0.05, h._detour_offset_m

        # Stage 2: Drive 0.40m in adjacent lane (< 0.80m) -> MUST stay in "hold"
        for _ in range(5):
            t += 0.1
            h.pose["x"] += 0.08
            h.pose_ts = time.monotonic()
            h.last_scan_ts = t
            h._run_nav_tick_locked(t)
        assert h._virtual_obs_map is not None and h._virtual_obs_map["phase"] == "hold", h._virtual_obs_map
        assert abs(h._detour_target_offset_m - 0.75) < 1e-3

        # Continue another 0.56m (total hold_dist >= 0.80m) -> transitions to Stage 3 "return"
        for _ in range(7):
            t += 0.1
            h.pose["x"] += 0.08
            h.pose_ts = time.monotonic()
            h.last_scan_ts = t
            h._run_nav_tick_locked(t)
        assert h._virtual_obs_map is not None and h._virtual_obs_map["phase"] == "return", h._virtual_obs_map
        assert h._detour_target_offset_m == 0.0

        # Finish smooth return ramp back to 0.0
        for _ in range(18):
            t += 0.1
            h.pose["x"] += 0.08
            h.pose_ts = time.monotonic()
            h.last_scan_ts = t
            h._run_nav_tick_locked(t)
        assert not h._detour_active and h._virtual_obs_map is None and abs(h._detour_offset_m) < 1e-4
        ov_msgs = [e["msg"] for e in h.get_event_logs() if e["tag"] == "OVERTAKE"]
        assert any("直行保持" in m for m in ov_msgs) and any("平滑回正" in m for m in ov_msgs), ov_msgs
    print("PASS test_6_overtake_three_stage_cut_hold_return")



def test_7_traffic_light_pole_and_floating_green_never_detected():
    det = GreenCarDetector()
    bgr = _make_bgr(480, 360, fill=(40, 40, 40))
    # 1) Floating green traffic light box in upper-mid (y=60..140) with 1.1m depth
    cv2.rectangle(bgr, (210, 60), (270, 140), (0, 235, 0), -1)
    # 2) Slender vertical traffic light pole extending down to ground (w=24, h=140 -> aspect 0.17 < 0.65)
    cv2.rectangle(bgr, (228, 175), (252, 315), (20, 20, 20), -1)
    cv2.rectangle(bgr, (232, 185), (248, 210), (0, 235, 0), -1)
    depth = np.full((360, 480), 3.50, dtype=np.float32)
    depth[60:140, 210:270] = 1.10
    depth[175:315, 228:252] = 1.10
    for k in range(4):
        res = det.process_frame(bgr, depth, now_ts=10.0 + k * 0.2)
        assert not res["raw_detected"] and not res["detected"], res
    print("PASS test_7_traffic_light_pole_and_floating_green_never_detected")


def test_8_green_plus_black_without_grounded_depth_entity_rejected():
    det = GreenCarDetector()
    bgr = _make_bgr(480, 360, fill=(50, 50, 50))
    # Big vivid green + black patch in lower half, but depth is far background (3.0m) or void (0.0)
    cv2.rectangle(bgr, (180, 200), (300, 300), (15, 15, 15), -1)
    cv2.rectangle(bgr, (210, 215), (270, 265), (0, 220, 0), -1)
    for d_val in (0.0, 3.0):
        depth = np.full((360, 480), d_val, dtype=np.float32)
        for k in range(3):
            res = det.process_frame(bgr, depth, now_ts=20.0 + k * 0.2)
            assert not res["raw_detected"] and not res["detected"], res
    print("PASS test_8_green_plus_black_without_grounded_depth_entity_rejected")


def test_9_overtake_lookahead_lies_on_left_normal_and_survives_long_hold():
    with tempfile.TemporaryDirectory() as td:
        h = _make_straight(Path(td))
        h.nav_state["active"] = True
        h.nav_state["state"] = "NAVIGATING"
        h.nav_state["cfg"]["overtake_enabled"] = True
        h.nav_state["cfg"]["overtake_trigger_dist_m"] = 1.45
        h.nav_state["cfg"]["overtake_extra_offset_m"] = 0.25
        h.nav_state["cfg"]["overtake_hold_dist_m"] = 2.00
        h.nav_state["cfg"]["overtake_hold_max_s"] = 6.0
        h.nav_state["cfg"]["obs_detour_enabled"] = True
        h.nav_state["cfg"]["obs_detour_offset_m"] = 0.50
        h.nav_state["cfg"]["obs_detour_max_dist_m"] = 2.20
        h.pose = {"available": True, "x": 0.5, "y": 0.0, "yaw": 0.0}
        h.scan_points = []
        t = 300.0

        h.update_green_car_detection({
            "detected": True, "raw_detected": True, "streak": 3,
            "dist_m": 1.30, "dx_m": 1.30, "dy_m": 0.0, "ts": t,
        })
        # Drive 2.8m (> old obs_detour_max_dist_m=2.2m) during cut_out + hold -> must NOT be prematurely aborted
        for step in range(28):
            t += 0.1
            h.pose["x"] = 0.5 + step * 0.10
            h.pose_ts = time.monotonic()
            h.last_scan_ts = t
            h._run_nav_tick_locked(t)
        assert h._detour_active and h._virtual_obs_map is not None, (h._detour_active, h._virtual_obs_map)
        assert h._virtual_obs_map["phase"] == "hold", h._virtual_obs_map
        la = h.nav_state["lookahead"]
        # Straight path along +x (y=0) -> left normal is +y, so lookahead y MUST be +0.75m!
        assert la is not None and abs(la[1] - 0.75) < 0.03, f"Expected lookahead y=+0.75m, got {la}"
    print(f"PASS test_9_overtake_lookahead_lies_on_left_normal_and_survives_long_hold (lookahead={la})")



def test_10_non_straight_zone_blocks_overtake():
    with tempfile.TemporaryDirectory() as td:
        h = _make_straight(Path(td))
        # Create an L-shaped route: 2m short leg (0..2m), 90 deg turn, then 6m long straight (2..8m)
        pts = [[i * 0.2, 0.0] for i in range(11)] + [[2.0, j * 0.2] for j in range(1, 31)]
        h.nav_state["active"] = True
        h.nav_state["state"] = "NAVIGATING"
        h.nav_state["path"] = pts
        h.nav_state["cfg"]["overtake_enabled"] = True
        h.nav_state["cfg"]["overtake_trigger_dist_m"] = 1.45
        h.nav_state["cfg"]["overtake_zone_start_m"] = 0.0
        h.nav_state["cfg"]["overtake_zone_end_m"] = 0.0
        h._route_cum_s = []
        h._auto_straight_zone = None
        h._nav_wp_idx = 3  # s=0.6m -> inside short leg (NOT the longest 6m straight!)
        h.pose = {"available": True, "x": 0.6, "y": 0.0, "yaw": 0.0}
        h.scan_points = []
        t = 400.0

        h.update_green_car_detection({
            "detected": True, "raw_detected": True, "streak": 3,
            "dist_m": 1.10, "dx_m": 1.10, "dy_m": 0.0, "ts": t,
        })
        h.pose_ts = time.monotonic()
        h.last_scan_ts = t
        h._run_nav_tick_locked(t)
        assert not h._detour_active and h._virtual_obs_map is None, "Must NOT trigger overtake outside longest straight!"
        assert not h.should_run_overtake_detector(), "Detector must be skipped outside straight zone!"

        # Move into the 6m longest straight (idx=20 -> s=4.0m) -> now MUST trigger!
        h._nav_wp_idx = 20
        h.pose = {"available": True, "x": 2.0, "y": 2.0, "yaw": math.pi / 2}
        t += 0.1
        h.update_green_car_detection({
            "detected": True, "raw_detected": True, "streak": 3,
            "dist_m": 1.10, "dx_m": 1.10, "dy_m": 0.0, "ts": t,
        })
        h.pose_ts = time.monotonic()
        h.last_scan_ts = t
        h._run_nav_tick_locked(t)
        assert h._detour_active and h._virtual_obs_map is not None, "Should trigger overtake inside longest straight!"
    print("PASS test_10_non_straight_zone_blocks_overtake")


def test_11_no_time_fallback_holds_full_4m_even_after_15s():
    with tempfile.TemporaryDirectory() as td:
        h = _make_straight(Path(td))
        # Extend straight path to 12m so robot can drive > 4.0m hold cleanly
        h.nav_state["path"] = [[i * 0.2, 0.0] for i in range(61)]
        h.nav_state["goal"] = [12.0, 0.0]
        h.nav_state["active"] = True
        h.nav_state["state"] = "NAVIGATING"
        h.nav_state["cfg"]["overtake_enabled"] = True
        h.nav_state["cfg"]["overtake_trigger_dist_m"] = 1.45
        h.nav_state["cfg"]["overtake_hold_dist_m"] = 4.0
        h.nav_state["cfg"]["overtake_hold_max_s"] = 3.0  # deprecated, must have ZERO effect
        h.nav_state["cfg"]["obs_detour_enabled"] = True
        h.nav_state["cfg"]["obs_detour_offset_m"] = 0.50
        h.nav_state["cfg"]["obs_detour_max_dist_m"] = 2.20
        h.pose = {"available": True, "x": 0.5, "y": 0.0, "yaw": 0.0}
        h.scan_points = []
        t = 500.0

        h.update_green_car_detection({
            "detected": True, "raw_detected": True, "streak": 3,
            "dist_m": 1.30, "dx_m": 1.30, "dy_m": 0.0, "ts": t,
        })
        # Cut out (~9 ticks) into hold
        for _ in range(10):
            t += 0.1
            h.pose["x"] += 0.05
            h.pose_ts = time.monotonic()
            h.last_scan_ts = t
            h._run_nav_tick_locked(t)
        assert h._virtual_obs_map["phase"] == "hold", h._virtual_obs_map

        # Creep slowly for 15.0 seconds (150 ticks * 0.02m = 3.0m < 4.0m) -> MUST stay in hold!
        for _ in range(150):
            t += 0.1
            h.pose["x"] += 0.02
            h.pose_ts = time.monotonic()
            h.last_scan_ts = t
            h._run_nav_tick_locked(t)
        assert h._virtual_obs_map is not None and h._virtual_obs_map["phase"] == "hold", h._virtual_obs_map
        assert abs(h._detour_target_offset_m - 0.75) < 1e-3

        # Drive final 1.2m (total hold_dist >= 4.0m) -> NOW transitions to return!
        for _ in range(15):
            t += 0.1
            h.pose["x"] += 0.08
            h.pose_ts = time.monotonic()
            h.last_scan_ts = t
            h._run_nav_tick_locked(t)
        assert h._virtual_obs_map is not None and h._virtual_obs_map["phase"] == "return", h._virtual_obs_map
        assert h._detour_target_offset_m == 0.0
    print("PASS test_11_no_time_fallback_holds_full_4m_even_after_15s")




def test_12_overtake_three_stage_voice_and_switch():
    with tempfile.TemporaryDirectory() as td:
        # Part A: overtake_voice_enabled=True -> blocked (rate-limited >=5s), cut_out, hold, return each fire once
        h = _make_straight(Path(td))
        spoken: list[str] = []
        class _StubAnnouncer:
            def announce(self, key: str, force: bool = False) -> bool:
                spoken.append(key)
                return True
        h.announcer = _StubAnnouncer()
        h.nav_state["path"] = [[i * 0.2, 0.0] for i in range(61)]
        h.nav_state["goal"] = [12.0, 0.0]
        h.nav_state["active"] = True
        h.nav_state["state"] = "NAVIGATING"
        h.nav_state["cfg"]["overtake_enabled"] = True
        h.nav_state["cfg"]["overtake_voice_enabled"] = True
        h.nav_state["cfg"]["overtake_trigger_dist_m"] = 1.45
        h.nav_state["cfg"]["overtake_hold_dist_m"] = 0.40
        h.nav_state["cfg"]["overtake_extra_offset_m"] = 0.25
        h.nav_state["cfg"]["obs_detour_enabled"] = True
        h.nav_state["cfg"]["obs_detour_offset_m"] = 0.50
        h.pose = {"available": True, "x": 1.0, "y": 0.0, "yaw": 0.0}
        h.pose_ts = time.monotonic()

        t = 100.0
        # 1) Left corridor blocked -> overtake_blocked fires once (not repeated within 5s)
        h.scan_points = [(0.9, 0.55), (0.95, 0.60), (1.0, 0.65), (1.05, 0.70)]
        h.update_green_car_detection({"detected": True, "dist_m": 1.15, "lat_m": 0.0, "dx_m": 1.15, "dy_m": 0.0, "ts": t})
        for _ in range(5):
            t += 0.2
            h.last_scan_ts = t
            h.pose_ts = time.monotonic()
            h._run_nav_tick_locked(t)
        assert spoken == ["overtake_blocked"], f"expected single overtake_blocked, got {spoken}"

        # 2) Clear left corridor -> cut_out -> hold -> return
        h.scan_points = []
        for _ in range(40):
            t += 0.1
            h.pose["x"] += 0.06
            h.last_scan_ts = t
            h.pose_ts = time.monotonic()
            h._run_nav_tick_locked(t)
        assert spoken == ["overtake_blocked", "overtake_cut_out", "overtake_hold", "overtake_return"], (
            f"unexpected voice sequence: {spoken}"
        )

        # Part B: overtake_voice_enabled=False -> silent
        spoken2: list[str] = []
        h2 = _make_straight(Path(td))
        class _StubAnnouncer2:
            def announce(self, key: str, force: bool = False) -> bool:
                spoken2.append(key)
                return True
        h2.announcer = _StubAnnouncer2()
        h2.nav_state["path"] = [[i * 0.2, 0.0] for i in range(61)]
        h2.nav_state["goal"] = [12.0, 0.0]
        h2.nav_state["active"] = True
        h2.nav_state["state"] = "NAVIGATING"
        h2.nav_state["cfg"]["overtake_enabled"] = True
        h2.nav_state["cfg"]["overtake_voice_enabled"] = False
        h2.nav_state["cfg"]["overtake_trigger_dist_m"] = 1.45
        h2.nav_state["cfg"]["overtake_hold_dist_m"] = 0.40
        h2.nav_state["cfg"]["overtake_extra_offset_m"] = 0.25
        h2.nav_state["cfg"]["obs_detour_enabled"] = True
        h2.nav_state["cfg"]["obs_detour_offset_m"] = 0.50
        h2.pose = {"available": True, "x": 1.0, "y": 0.0, "yaw": 0.0}
        t = 200.0
        h2.update_green_car_detection({"detected": True, "dist_m": 1.15, "lat_m": 0.0, "dx_m": 1.15, "dy_m": 0.0, "ts": t})
        for _ in range(40):
            t += 0.1
            h2.pose["x"] += 0.06
            h2.last_scan_ts = t
            h2.pose_ts = time.monotonic()
            h2._run_nav_tick_locked(t)
        assert spoken2 == [], f"expected silent when overtake_voice_enabled=False, got {spoken2}"
    print("PASS test_12_overtake_three_stage_voice_and_switch")




def test_13_route2_special_points_and_route1_isolation():
    with tempfile.TemporaryDirectory() as td:
        # Part A: Route 2
        #   - r2_stop_s_m = 0.2m (coincides with start!) -> MUST NOT stop on departure!
        #   - r2_overtake_voice_s_m = 4.0m -> stops 2.0s + announces overtake_cut_out + resumes
        #   - after leaving r2_stop_s_m >= 3.0m (armed) and returning to s=0.2m -> stops 10.0s + arrived/resume
        h = _make_straight(Path(td))
        spoken: list[str] = []
        class _StubAnn:
            def announce(self, key: str, force: bool = False) -> bool:
                spoken.append(key)
                return True
        h.announcer = _StubAnn()
        sp_events: list[tuple[str, str, str]] = []
        _orig_push = h.push_event_log
        def _cap_push(lv, tag, msg):
            sp_events.append((lv, tag, msg))
            return _orig_push(lv, tag, msg)
        h.push_event_log = _cap_push
        h._map_routes = [
            {"id": "rt_1", "name": "路线1", "closed_loop": True, "points": []},
            {"id": "rt_2", "name": "超车绕行", "closed_loop": True, "points": []},
        ]
        h._active_route_id = "rt_2"
        h.route_state["active_route_id"] = "rt_2"
        h.route_state["active_route_name"] = "超车绕行"
        h.route_state["lap"] = 1
        h.nav_state["path"] = [[i * 0.2, 0.0] for i in range(61)]  # 0..12m
        h.nav_state["goal"] = [12.0, 0.0]
        h.nav_state["active"] = True
        h.nav_state["state"] = "NAVIGATING"
        h.nav_state["cfg"]["overtake_enabled"] = False
        h.nav_state["cfg"]["r2_special_enabled"] = True
        h.nav_state["cfg"]["r2_overtake_voice_s_m"] = 4.0
        h.nav_state["cfg"]["r2_overtake_wait_s"] = 2.0
        h.nav_state["cfg"]["r2_stop_s_m"] = 0.2
        h.nav_state["cfg"]["r2_stop_wait_s"] = 10.0

        t = 100.0
        # 1) Departure right on top of r2_stop_s_m=0.2m -> MUST NOT stop or announce!
        for x_pos in (0.0, 0.2, 0.4, 1.0, 2.5):
            t += 0.2
            h.pose = {"available": True, "x": x_pos, "y": 0.0, "yaw": 0.0}
            h.pose_ts = time.monotonic()
            h.last_scan_ts = t
            h._run_nav_tick_locked(t)
            assert h.nav_state["state"] != "STATION_STOP", f"must not stop on departure at x={x_pos}"
            assert h.nav_state["vx"] > 0
        assert spoken == [], f"unexpected departure voice: {spoken}"
        assert getattr(h, "_r2_stop_armed", False) is False

        # 2) Reach s=4.0m (also >= 3.0m from r2_stop_s_m=0.2m -> arms return stop AND triggers 2s overtake pause)
        t += 0.2
        h.pose = {"available": True, "x": 4.0, "y": 0.0, "yaw": 0.0}
        h.pose_ts = time.monotonic()
        h.last_scan_ts = t
        h._run_nav_tick_locked(t)
        assert h.nav_state["active"] is True
        assert h.nav_state["state"] == "STATION_STOP"
        assert h.nav_state["vx"] == 0
        assert spoken == ["overtake_cut_out"], spoken

        # Stay paused for 1.8s (< 2.0s)
        for _ in range(9):
            t += 0.2
            h.pose_ts = time.monotonic()
            h.last_scan_ts = t
            h._run_nav_tick_locked(t)
            assert h.nav_state["state"] == "STATION_STOP"
            assert h.nav_state["vx"] == 0

        # Cross 2.0s -> automatically resumes driving & arms return stop at s=4.5m
        t += 0.3
        h.pose = {"available": True, "x": 4.5, "y": 0.0, "yaw": 0.0}
        h.pose_ts = time.monotonic()
        h.last_scan_ts = t
        h._run_nav_tick_locked(t)
        assert h.nav_state["state"] != "STATION_STOP"
        assert h.nav_state["vx"] > 0
        assert getattr(h, "_r2_stop_armed", False) is True

        # 3) Return to s=0.2m (now armed!) -> immediately stops 10s & announces route2_arrived
        t += 0.2
        h.pose = {"available": True, "x": 0.2, "y": 0.0, "yaw": 0.0}
        h.pose_ts = time.monotonic()
        h.last_scan_ts = t
        h._run_nav_tick_locked(t)
        assert h.nav_state["active"] is True
        assert h.nav_state["state"] == "STATION_STOP", h.nav_state
        assert h.nav_state["vx"] == 0
        assert spoken == ["overtake_cut_out", "route2_arrived"], spoken

        # Stay stopped for 9.5s (< 10.0s)
        for _ in range(19):
            t += 0.5
            h.pose_ts = time.monotonic()
            h.last_scan_ts = t
            h._run_nav_tick_locked(t)
            assert h.nav_state["state"] == "STATION_STOP"
            assert h.nav_state["vx"] == 0

        # Cross 10.0s -> announces route2_resume, resumes vx > 0, disarms so no duplicate stop
        t += 0.6
        h.pose_ts = time.monotonic()
        h.last_scan_ts = t
        h._run_nav_tick_locked(t)
        assert h.nav_state["active"] is True
        assert h.nav_state["state"] != "STATION_STOP"
        assert h.nav_state["vx"] > 0
        assert spoken == ["overtake_cut_out", "route2_arrived", "route2_resume"], spoken
        assert getattr(h, "_r2_stop_armed", False) is False

        # Stay near s=0.2m -> must NOT re-trigger
        for x_pos in (0.25, 0.30, 0.35):
            t += 0.2
            h.pose = {"available": True, "x": x_pos, "y": 0.0, "yaw": 0.0}
            h.pose_ts = time.monotonic()
            h.last_scan_ts = t
            h._run_nav_tick_locked(t)
            assert h.nav_state["vx"] > 0
        sp_logs = [e for e in sp_events if e[1] == "SPECIAL_POINT"]
        assert len(sp_logs) == 3, sp_logs

        # Part B: Route 1 must NEVER trigger Route 2 special points
        spoken1: list[str] = []
        h1 = _make_straight(Path(td))
        class _StubAnn1:
            def announce(self, key: str, force: bool = False) -> bool:
                spoken1.append(key)
                return True
        h1.announcer = _StubAnn1()
        h1._map_routes = list(h._map_routes)
        h1._active_route_id = "rt_1"
        h1.route_state["active_route_id"] = "rt_1"
        h1.route_state["active_route_name"] = "路线1"
        h1.nav_state["path"] = [[i * 0.2, 0.0] for i in range(61)]
        h1.nav_state["goal"] = [12.0, 0.0]
        h1.nav_state["active"] = True
        h1.nav_state["state"] = "NAVIGATING"
        h1.nav_state["cfg"]["overtake_enabled"] = False
        h1.nav_state["cfg"]["r2_special_enabled"] = True
        h1.nav_state["cfg"]["r2_overtake_voice_s_m"] = 4.0
        h1.nav_state["cfg"]["r2_stop_s_m"] = 0.2
        t1 = 200.0
        for x_pos in (0.2, 4.0, 0.2):
            t1 += 0.2
            h1.pose = {"available": True, "x": x_pos, "y": 0.0, "yaw": 0.0}
            h1.pose_ts = time.monotonic()
            h1.last_scan_ts = t1
            h1._run_nav_tick_locked(t1)
            assert h1.nav_state["state"] != "STATION_STOP"
            assert h1.nav_state["vx"] > 0
        assert spoken1 == [], f"route 1 must not trigger route 2 voice, got {spoken1}"
    print("PASS test_13_route2_special_points_and_route1_isolation")




def test_14_route2_delayed_start_voice():
    with tempfile.TemporaryDirectory() as td:
        # Part A: Route 2 delayed start voice fires once at >= 7.0s without stopping robot
        h = _make_straight(Path(td))
        spoken: list[str] = []
        class _StubAnn:
            def announce(self, key: str, force: bool = False) -> bool:
                spoken.append(key)
                return True
        h.announcer = _StubAnn()
        sp_events: list[tuple[str, str, str]] = []
        _orig_push = h.push_event_log
        def _cap_push(lv, tag, msg):
            sp_events.append((lv, tag, msg))
            return _orig_push(lv, tag, msg)
        h.push_event_log = _cap_push
        h._map_routes = [
            {"id": "rt_1", "name": "路线1", "closed_loop": True, "points": []},
            {"id": "rt_2", "name": "超车绕行", "closed_loop": True, "points": []},
        ]
        h._active_route_id = "rt_2"
        h.route_state["active_route_id"] = "rt_2"
        h.route_state["active_route_name"] = "超车绕行"
        h.nav_state["path"] = [[i * 0.2, 0.0] for i in range(61)]
        h.nav_state["goal"] = [12.0, 0.0]
        h.nav_state["active"] = True
        h.nav_state["state"] = "NAVIGATING"
        h.nav_state["cfg"]["overtake_enabled"] = False
        h.nav_state["cfg"]["r2_special_enabled"] = True
        h.nav_state["cfg"]["r2_start_voice_enabled"] = True
        h.nav_state["cfg"]["r2_start_voice_delay_s"] = 7.0
        h.nav_state["cfg"]["r2_overtake_voice_s_m"] = 0.0
        h.nav_state["cfg"]["r2_stop_s_m"] = 0.0

        t0 = 300.0
        h._r2_start_voice_due_t = t0 + 7.0
        h._r2_start_voice_done = False

        # Before 7.0s -> stationary START_WAIT (vx==0), silent, nav_active stays True
        for dt in (0.1, 1.0, 3.0, 6.5, 6.9):
            t = t0 + dt
            h.pose = {"available": True, "x": 0.5, "y": 0.0, "yaw": 0.0}
            h.pose_ts = time.monotonic()
            h.last_scan_ts = t
            h._run_nav_tick_locked(t)
            assert h.nav_state["active"] is True
            assert h.nav_state["state"] == "START_WAIT", h.nav_state
            assert h.nav_state["vx"] == 0, h.nav_state
        assert spoken == [], f"must not announce before 7.0s, got {spoken}"

        # At 7.0s and beyond -> announces route2_start exactly once and departs (vx > 0)
        for dt in (7.0, 7.5, 9.0):
            t = t0 + dt
            h.pose = {"available": True, "x": 0.5 + (dt - 7.0) * 0.2, "y": 0.0, "yaw": 0.0}
            h.pose_ts = time.monotonic()
            h.last_scan_ts = t
            h._run_nav_tick_locked(t)
            assert h.nav_state["state"] != "START_WAIT", h.nav_state
            assert h.nav_state["vx"] > 0, h.nav_state
        assert spoken == ["route2_start"], f"expected single route2_start, got {spoken}"
        assert any(e[1] == "SPECIAL_POINT" and "开启自动巡航" in e[2] for e in sp_events), sp_events

        # Part B: Stop nav before 7.0s -> pending delayed voice cleared, never announces after stop
        spoken_b: list[str] = []
        hb = _make_straight(Path(td))
        class _StubAnnB:
            def announce(self, key: str, force: bool = False) -> bool:
                spoken_b.append(key)
                return True
        hb.announcer = _StubAnnB()
        hb._map_routes = list(h._map_routes)
        hb._active_route_id = "rt_2"
        hb.route_state["active_route_id"] = "rt_2"
        hb.route_state["active_route_name"] = "超车绕行"
        hb.nav_state["path"] = [[i * 0.2, 0.0] for i in range(61)]
        hb.nav_state["active"] = True
        hb.nav_state["state"] = "NAVIGATING"
        hb.nav_state["cfg"]["r2_special_enabled"] = True
        hb.nav_state["cfg"]["r2_start_voice_enabled"] = True
        hb.nav_state["cfg"]["r2_start_voice_delay_s"] = 7.0
        hb._r2_start_voice_due_t = 407.0
        hb._r2_start_voice_done = False
        hb._finish_nav_locked("STOPPED", "用户取消导航")
        assert hb._r2_start_voice_due_t == 0.0 and hb._r2_start_voice_done is True
        hb.last_scan_ts = 410.0
        hb._run_nav_tick_locked(410.0)
        assert spoken_b == [], f"must not announce after stop, got {spoken_b}"

        # Part C: Route 1 never triggers route2_start
        spoken_c: list[str] = []
        hc = _make_straight(Path(td))
        class _StubAnnC:
            def announce(self, key: str, force: bool = False) -> bool:
                spoken_c.append(key)
                return True
        hc.announcer = _StubAnnC()
        hc._map_routes = list(h._map_routes)
        hc._active_route_id = "rt_1"
        hc.route_state["active_route_id"] = "rt_1"
        hc.route_state["active_route_name"] = "路线1"
        hc.nav_state["path"] = [[i * 0.2, 0.0] for i in range(61)]
        hc.nav_state["goal"] = [12.0, 0.0]
        hc.nav_state["active"] = True
        hc.nav_state["state"] = "NAVIGATING"
        hc.nav_state["cfg"]["r2_special_enabled"] = True
        hc.nav_state["cfg"]["r2_start_voice_enabled"] = True
        hc.nav_state["cfg"]["r2_start_voice_delay_s"] = 7.0
        hc._r2_start_voice_due_t = 507.0
        hc._r2_start_voice_done = False
        hc.pose = {"available": True, "x": 1.0, "y": 0.0, "yaw": 0.0}
        hc.pose_ts = time.monotonic()
        hc.last_scan_ts = 510.0
        hc._run_nav_tick_locked(505.0)
        assert hc.nav_state["state"] != "START_WAIT" and hc.nav_state["vx"] > 0
        hc._run_nav_tick_locked(510.0)
        assert spoken_c == [], f"route 1 must not trigger route2_start, got {spoken_c}"
    print("PASS test_14_route2_delayed_start_voice")




def test_15_route2_rotated_loop_path_preserves_original_special_points():
    with tempfile.TemporaryDirectory() as td:
        h = _make_straight(Path(td))
        spoken: list[str] = []
        class _StubAnn:
            def announce(self, key: str, force: bool = False) -> bool:
                spoken.append(key)
                return True
        h.announcer = _StubAnn()
        h._map_routes = [
            {"id": "rt_1", "name": "路线1", "closed_loop": True, "points": []},
            {"id": "rt_2", "name": "超车绕行", "closed_loop": True, "points": []},
        ]
        h._active_route_id = "rt_2"
        h.route_state["active_route_id"] = "rt_2"
        h.route_state["active_route_name"] = "超车绕行"
        h.route_state["looping"] = True
        h.route_state["lap"] = 1

        # Original saved route: 12m straight along y=0 (x=0.0..12.0, s_orig == x)
        orig_pts = [[round(i * 0.5, 2), 0.0] for i in range(25)]
        h.route_state["points"] = orig_pts

        # Simulate start_route_loop starting at mid-route x=6.0m + 2m approach prefix!
        # nav_state["path"] is rotated by 6.0m AND shifted by +2.0m approach -> total +8.0m offset if buggy!
        approach = [[6.0, -2.0], [6.0, -1.0]]
        rotated_loop = orig_pts[12:] + orig_pts[:12]
        h.nav_state["path"] = approach + rotated_loop
        h.nav_state["goal"] = [12.0, 0.0]
        h.nav_state["active"] = True
        h.nav_state["state"] = "NAVIGATING"
        h.nav_state["cfg"]["overtake_enabled"] = False
        h.nav_state["cfg"]["r2_special_enabled"] = True
        h.nav_state["cfg"]["r2_start_voice_enabled"] = False
        h.nav_state["cfg"]["r2_overtake_voice_s_m"] = 4.0  # physical x=4.0m
        h.nav_state["cfg"]["r2_overtake_wait_s"] = 2.0
        h.nav_state["cfg"]["r2_stop_s_m"] = 0.2            # physical x=0.2m
        h.nav_state["cfg"]["r2_stop_wait_s"] = 10.0

        t = 600.0
        # Drive at x=6.0..10.0 (which would falsely look like s=2..6m on rotated path!) -> MUST NOT trigger overtake voice!
        for x_pos in (6.0, 7.0, 8.0, 9.0, 10.0):
            t += 0.2
            h.pose = {"available": True, "x": x_pos, "y": 0.0, "yaw": 0.0}
            h.pose_ts = time.monotonic()
            h.last_scan_ts = t
            h._run_nav_tick_locked(t)
            assert h.nav_state["state"] != "STATION_STOP", f"false trigger at x={x_pos}"
        assert spoken == [], f"unexpected false trigger on rotated path: {spoken}"
        # Since robot was at x>=6.0 (>3.0m away from r2_stop_s_m=0.2), return stop is now armed!
        assert getattr(h, "_r2_stop_armed", False) is True

        # Reach true physical x=4.0m -> MUST trigger overtake voice + 2s stop right here!
        t += 0.2
        h.pose = {"available": True, "x": 4.0, "y": 0.0, "yaw": 0.0}
        h.pose_ts = time.monotonic()
        h.last_scan_ts = t
        h._run_nav_tick_locked(t)
        assert h.nav_state["state"] == "STATION_STOP" and h.nav_state["vx"] == 0
        assert spoken == ["overtake_cut_out"], spoken

        # Wait out 2s pause
        t += 2.2
        h.pose_ts = time.monotonic()
        h.last_scan_ts = t
        h._run_nav_tick_locked(t)
        assert h.nav_state["vx"] > 0

        # Reach true physical x=0.2m -> MUST trigger 10s stop + route2_arrived right here!
        t += 0.2
        h.pose = {"available": True, "x": 0.2, "y": 0.0, "yaw": 0.0}
        h.pose_ts = time.monotonic()
        h.last_scan_ts = t
        h._run_nav_tick_locked(t)
        assert h.nav_state["state"] == "STATION_STOP" and h.nav_state["vx"] == 0
        assert spoken == ["overtake_cut_out", "route2_arrived"], spoken
    print("PASS test_15_route2_rotated_loop_path_preserves_original_special_points")


if __name__ == "__main__":
    test_1_lower_roi_isolates_upper_green_traffic_light_and_low_sat_noise()
    test_2_depth_median_filters_zeros_outliers_and_projects_body_xy()
    test_3_debounce_3_frames_and_distance_gate()
    test_4_virtual_obstacle_triggers_left_detour_passes_returns_and_respects_priority()
    test_5_no_green_tag_depth_car_with_wheels_detected()
    test_6_overtake_three_stage_cut_hold_return()
    test_7_traffic_light_pole_and_floating_green_never_detected()
    test_8_green_plus_black_without_grounded_depth_entity_rejected()
    test_9_overtake_lookahead_lies_on_left_normal_and_survives_long_hold()
    test_10_non_straight_zone_blocks_overtake()
    test_11_no_time_fallback_holds_full_4m_even_after_15s()
    test_12_overtake_three_stage_voice_and_switch()
    test_13_route2_special_points_and_route1_isolation()
    test_14_route2_delayed_start_voice()
    test_15_route2_rotated_loop_path_preserves_original_special_points()
    print("ALL 15 RGB-D CAR OVERTAKE TESTS PASSED")
