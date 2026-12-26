#!/usr/bin/env python3
"""Offline unit tests for front-bumper rectangular obstacle pause & smooth OBSTACLE_DETOUR."""
from pathlib import Path
import sys
import tempfile
import threading
import time

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "web_console"))

from web_console.nav_route_mixin import NavRouteMixin


class _DummyUart:
    def __init__(self):
        self.cmds = []

    def send_structured(self, a, b, vx, d, steer):
        self.cmds.append((vx, steer))
        return {"ok": True}

    def get_snapshot(self):
        return {"c63a": {"voltage_v": 11.8}}


class _Harness(NavRouteMixin):
    def __init__(self, tmpdir: Path):
        self.lock = threading.RLock()
        self._estop_latched = False
        self._drive_active = False
        self._last_drive_mono = 0.0
        self.ros_c63a = {}
        self.ros_c63a_ts = 0.0
        self.uart_mon = _DummyUart()
        self.pose = {"available": True, "x": 0.0, "y": 0.0, "yaw": 0.0}
        self.pose_ts = time.monotonic()
        self.scan_points = []
        self.last_scan_ts = time.monotonic()
        self.map_raw = None
        self.map_meta = {"available": False, "resolution": 0.05}
        self.keepout_raw = None
        self.keepout_meta = {"available": False, "resolution": 0.05}
        self._init_nav_route(tmpdir)
        self.nav_state["cfg"]["obs_enabled"] = True
        self.nav_state["cfg"]["tl_enabled"] = False
        self.nav_state["cfg"]["obs_auto_resume"] = True
        self.nav_state["cfg"]["obs_detour_enabled"] = True
        self.nav_state["cfg"]["lidar_to_front_m"] = 0.40
        self.nav_state["cfg"]["robot_width_m"] = 0.30
        self.nav_state["cfg"]["obs_lat_margin_m"] = 0.08
        self.nav_state["cfg"]["obs_stop_dist_m"] = 0.35
        self.nav_state["cfg"]["obs_min_points"] = 3
        self.nav_state["cfg"]["obs_debounce_frames"] = 3
        self.nav_state["cfg"]["obs_detour_wait_s"] = 2.5
        self.nav_state["cfg"]["obs_detour_offset_m"] = 0.50
        self.nav_state["cfg"]["obs_detour_vx_scale"] = 0.65
        self.nav_state["cfg"]["obs_detour_clear_s"] = 1.0
        self.nav_state["cfg"]["obs_pause_timeout_s"] = 10.0

    def _nav_block_reason_locked(self):
        return None


def _make_straight(tmpdir: Path):
    h = _Harness(tmpdir)
    h.nav_state["active"] = True
    h.nav_state["state"] = "NAVIGATING"
    h.nav_state["path"] = [[0.0, 0.0], [1.0, 0.0], [2.0, 0.0], [3.0, 0.0], [5.0, 0.0]]
    h.nav_state["goal"] = [5.0, 0.0]
    h.pose = {"available": True, "x": 0.5, "y": 0.0, "yaw": 0.0}
    return h


def test_1_front_bumper_rect_corridor_and_sidewall_ignored():
    """Subtracting lidar_to_front_m=0.40m stops at front_gap<=0.35m (px<=0.75m); roadside points |py|>0.23m never trigger."""
    with tempfile.TemporaryDirectory() as td:
        h = _make_straight(Path(td))
        t = 100.0
        h.scan_points = [(0.58, 0.32), (0.60, 0.33), (0.62, 0.34), (0.64, -0.35)]
        for _ in range(5):
            t += 0.1
            h.pose_ts = time.monotonic()
            h.last_scan_ts = t
            h._run_nav_tick_locked(t)
        assert h.nav_state["state"] == "NAVIGATING" and h.nav_state["vx"] >= 150, h.nav_state

        h.scan_points = [(0.73, -0.05), (0.73, 0.0), (0.74, 0.05)]
        for _ in range(3):
            t += 0.1
            h.pose_ts = time.monotonic()
            h.last_scan_ts = t
            h._run_nav_tick_locked(t)
        assert h.nav_state["state"] == "OBSTACLE_PAUSE" and h.nav_state["vx"] == 0, h.nav_state
        assert abs(h.nav_state["front_min_m"] - 0.33) < 0.01, h.nav_state["front_min_m"]
    print("PASS test_1_front_bumper_rect_corridor_and_sidewall_ignored")


def test_2_brief_obstacle_clears_within_1s_resumes_without_detour():
    """Obstacle cleared within 1.0s resumes NAVIGATING directly after 3 clear frames without entering OBSTACLE_DETOUR."""
    with tempfile.TemporaryDirectory() as td:
        h = _make_straight(Path(td))
        t = 200.0
        h.scan_points = [(0.65, -0.04), (0.65, 0.0), (0.66, 0.04)]
        for _ in range(4):
            t += 0.1
            h.pose_ts = time.monotonic()
            h.last_scan_ts = t
            h._run_nav_tick_locked(t)
        assert h.nav_state["state"] == "OBSTACLE_PAUSE", h.nav_state

        t += 0.5
        h.scan_points = [(1.20, 0.0), (1.21, 0.02), (1.22, -0.02)]
        for _ in range(3):
            t += 0.1
            h.pose_ts = time.monotonic()
            h.last_scan_ts = t
            h._run_nav_tick_locked(t)
        assert h.nav_state["state"] == "NAVIGATING" and h.nav_state["vx"] >= 150, h.nav_state
        assert h.nav_state["detour_side"] == "" and abs(h.nav_state["detour_offset_m"]) < 1e-3
    print("PASS test_2_brief_obstacle_clears_within_1s_resumes_without_detour")


def test_3_persistent_obstacle_triggers_left_detour_and_smooth_return():
    """Obstacle persisting >=2.5s with clear left corridor enters OBSTACLE_DETOUR (+0.50m left), then smoothly returns to 0.0 after original lane clears for 1.0s."""
    with tempfile.TemporaryDirectory() as td:
        h = _make_straight(Path(td))
        t = 300.0
        h.scan_points = [
            (0.65, -0.05), (0.65, 0.0), (0.66, 0.05),
            (0.70, -0.45), (0.72, -0.50), (0.74, -0.55),
        ]
        for _ in range(3):
            t += 0.1
            h.pose_ts = time.monotonic()
            h.last_scan_ts = t
            h._run_nav_tick_locked(t)
        assert h.nav_state["state"] == "OBSTACLE_PAUSE", h.nav_state

        t += 2.6
        h.pose_ts = time.monotonic()
        h.last_scan_ts = t
        h._run_nav_tick_locked(t)
        assert h.nav_state["state"] == "OBSTACLE_DETOUR" and h.nav_state["detour_side"] == "LEFT", h.nav_state

        max_off = 0.0
        for _ in range(16):
            t += 0.1
            h.pose_ts = time.monotonic()
            h.last_scan_ts = t
            cur_off = h._detour_offset_m
            h.scan_points = [(0.70, -max(0.30, cur_off)), (0.72, -max(0.30, cur_off) - 0.03), (0.74, -max(0.30, cur_off) + 0.03)]
            h._run_nav_tick_locked(t)
            max_off = max(max_off, h._detour_offset_m)
        assert max_off >= 0.45 and h.nav_state["lookahead"][1] >= 0.40, (max_off, h.nav_state["lookahead"])
        assert h.nav_state["vx"] <= round(h.nav_state["cfg"]["max_vx"] * 0.65) + 1 or h.nav_state["vx"] == 150

        h.scan_points = []
        for _ in range(30):
            t += 0.1
            h.pose_ts = time.monotonic()
            h.last_scan_ts = t
            h._run_nav_tick_locked(t)
        assert h.nav_state["state"] == "NAVIGATING", h.nav_state
        assert abs(h.nav_state["detour_offset_m"]) < 0.01 and h.nav_state["detour_side"] == "", h.nav_state
    print(f"PASS test_3_persistent_obstacle_triggers_left_detour_and_smooth_return (max_off={max_off:.2f}m)")


def test_4_both_sides_blocked_stays_paused_never_forces_detour():
    """When both left and right corridors are blocked, robot remains safely in OBSTACLE_PAUSE until timeout, never entering OBSTACLE_DETOUR."""
    with tempfile.TemporaryDirectory() as td:
        h = _make_straight(Path(td))
        t = 400.0
        h.scan_points = [
            (0.65, -0.03), (0.65, 0.0), (0.66, 0.03),
            (0.70, +0.45), (0.72, +0.50), (0.74, +0.55),
            (0.70, -0.45), (0.72, -0.50), (0.74, -0.55),
        ]
        for _ in range(3):
            t += 0.1
            h.pose_ts = time.monotonic()
            h.last_scan_ts = t
            h._run_nav_tick_locked(t)
        assert h.nav_state["state"] == "OBSTACLE_PAUSE", h.nav_state

        t += 4.0
        h.pose_ts = time.monotonic()
        h.last_scan_ts = t
        h._run_nav_tick_locked(t)
        assert h.nav_state["state"] == "OBSTACLE_PAUSE" and h.nav_state["vx"] == 0, h.nav_state
        assert h.nav_state["detour_side"] == "" and abs(h.nav_state["detour_offset_m"]) < 1e-3

        t += 6.5
        h.pose_ts = time.monotonic()
        h.last_scan_ts = t
        h._run_nav_tick_locked(t)
        assert h.nav_state["state"] == "OBSTACLE_STOP" and h.nav_state["active"] is False, h.nav_state
    print("PASS test_4_both_sides_blocked_stays_paused_never_forces_detour")




def test_5_event_log_ring_buffer_and_key_events():
    """Verify ring buffer maxlen=150, reject/start/obstacle/TL/voice event log recording, since_seq and clear."""
    with tempfile.TemporaryDirectory() as td:
        h = _Harness(Path(td))
        res = h.start_route_loop({"motion_confirmed": True})
        assert not res.get("ok"), res
        logs = h.get_event_logs()
        assert any(e["tag"] == "NAV" and "拒绝启动" in e["msg"] for e in logs), logs

        h.nav_state["active"] = True
        h.nav_state["state"] = "NAVIGATING"
        h.nav_state["path"] = [[0.0, 0.0], [1.0, 0.0], [2.0, 0.0], [4.0, 0.0]]
        h.nav_state["goal"] = [4.0, 0.0]
        h.pose = {"available": True, "x": 0.5, "y": 0.0, "yaw": 0.0}
        h.scan_points = [(0.65, -0.02), (0.65, 0.0), (0.66, 0.02)]
        t = 500.0
        for _ in range(3):
            t += 0.1
            h.pose_ts = time.monotonic()
            h.last_scan_ts = t
            h._run_nav_tick_locked(t)
        logs = h.get_event_logs()
        assert any(e["tag"] == "OBS" and "临停" in e["msg"] for e in logs), logs

        h.scan_points = []
        h.nav_state["cfg"]["obs_enabled"] = False
        h.nav_state["cfg"]["tl_enabled"] = True
        h.nav_state["state"] = "NAVIGATING"
        h.add_traffic_light({"x": 2.0, "y": 0.0, "approach_yaw": 0.0, "name": "日志测试路口"})
        h.update_traffic_light_detection({"state": "RED", "raw_state": "RED", "streak": 4, "area": 120, "ts": time.time()})
        h.pose = {"available": True, "x": 1.45, "y": 0.0, "yaw": 0.0}
        t += 0.1
        h.pose_ts = time.monotonic()
        h.last_scan_ts = t
        h._run_nav_tick_locked(t)
        logs = h.get_event_logs()
        assert any(e["tag"] == "TL" and "红灯停车等待" in e["msg"] for e in logs), logs

        for i in range(180):
            h.push_event_log("info", "NAV", f"bulk-{i}")
        all_logs = h.get_event_logs(limit=150)
        assert len(all_logs) == 150 and all_logs[-1]["msg"] == "bulk-179"
        slim = h.get_nav_slim()
        assert len(slim["event_logs"]) == 60
        h.clear_event_logs()
        assert h.get_event_logs() == []
    print("PASS test_5_event_log_ring_buffer_and_key_events")




def test_6_left_priority_fast_clear_and_max_dist_forced_return():
    """Verify strict left (opposite lane) priority, 0.5s fast clear return [clear], and max_dist forced return [max_dist]."""
    # Part A: Both sides clear (even with 1 stray point on left < min_points) -> strictly chooses LEFT & returns in 0.5s
    with tempfile.TemporaryDirectory() as td:
        h = _make_straight(Path(td))
        h.nav_state["cfg"]["obs_detour_clear_s"] = 0.5
        t = 600.0
        # Obstacle ahead + 1 stray point on left (still <3 so left_ok=True), right completely empty
        h.scan_points = [(0.65, -0.02), (0.65, 0.0), (0.66, 0.02), (0.70, 0.40)]
        for _ in range(3):
            t += 0.1
            h.pose_ts = time.monotonic()
            h.last_scan_ts = t
            h._run_nav_tick_locked(t)
        t += 2.6
        h.pose_ts = time.monotonic()
        h.last_scan_ts = t
        h._run_nav_tick_locked(t)
        assert h.nav_state["state"] == "OBSTACLE_DETOUR" and h.nav_state["detour_side"] == "LEFT", h.nav_state

        # Reach full offset, then clear original lane for 0.5s -> should trigger [clear] and return fast at 0.55 m/s
        for _ in range(14):
            t += 0.1
            h.pose_ts = time.monotonic()
            h.last_scan_ts = t
            oy = -max(0.28, h._detour_offset_m)
            h.scan_points = [(0.65, oy), (0.66, oy - 0.02), (0.67, oy + 0.02)]
            h._run_nav_tick_locked(t)
        assert h._detour_offset_m >= 0.45

        h.scan_points = []
        # 0.5s clear + ~1.0s fast return at 0.55 m/s -> 17 ticks (1.7s) must complete return
        for _ in range(17):
            t += 0.1
            h.pose_ts = time.monotonic()
            h.last_scan_ts = t
            h._run_nav_tick_locked(t)
        assert h.nav_state["state"] == "NAVIGATING" and abs(h._detour_offset_m) < 0.01, (h.nav_state["state"], h._detour_offset_m)
        logs = h.get_event_logs()
        assert any(e["tag"] == "DETOUR" and "[clear]" in e["msg"] for e in logs), logs

    # Part B: Original lane remains blocked, but travel exceeds obs_detour_max_dist_m=2.2m -> forced [max_dist] return
    with tempfile.TemporaryDirectory() as td:
        h = _make_straight(Path(td))
        h.nav_state["cfg"]["obs_detour_max_dist_m"] = 2.2
        t = 700.0
        h.scan_points = [(0.65, -0.02), (0.65, 0.0), (0.66, 0.02)]
        for _ in range(3):
            t += 0.1
            h.pose_ts = time.monotonic()
            h.last_scan_ts = t
            h._run_nav_tick_locked(t)
        t += 2.6
        h.pose_ts = time.monotonic()
        h.last_scan_ts = t
        h._run_nav_tick_locked(t)
        assert h.nav_state["state"] == "OBSTACLE_DETOUR", h.nav_state

        # Advance robot forward 2.4m while original lane stays busy (front clear)
        for step in range(24):
            t += 0.1
            h.pose["x"] += 0.10
            h.pose_ts = time.monotonic()
            h.last_scan_ts = t
            off = max(0.35, h._detour_offset_m)
            h.scan_points = [(0.60, -off), (0.62, -off + 0.02), (0.64, -off - 0.02)]
            h._run_nav_tick_locked(t)
        logs = h.get_event_logs()
        assert any(e["tag"] == "DETOUR" and "[max_dist]" in e["msg"] for e in logs), logs
        # Continue 12 ticks -> completes return to NAVIGATING
        for _ in range(12):
            t += 0.1
            h.pose_ts = time.monotonic()
            h.last_scan_ts = t
            h._run_nav_tick_locked(t)
        assert h.nav_state["state"] == "NAVIGATING" and abs(h._detour_offset_m) < 0.01, (h.nav_state["state"], h._detour_offset_m)
    print("PASS test_6_left_priority_fast_clear_and_max_dist_forced_return")




def test_7_static_map_wall_ignored_while_dynamic_box_stops():
    """Points landing on static map walls are ignored (car keeps cruising), while dynamic box in free lane still triggers OBSTACLE_PAUSE."""
    import numpy as np
    with tempfile.TemporaryDirectory() as td:
        h = _make_straight(Path(td))
        h.nav_state["cfg"]["obs_lat_margin_m"] = 0.03
        h.nav_state["cfg"]["obs_ignore_static_wall"] = True
        # Build 100x100 occupancy grid (res=0.05m, origin=[-1.0, -2.5]): static wall at y = +0.16m
        grid = np.zeros((100, 100), dtype=np.int8)
        wall_row = int(round((0.16 - (-2.5)) / 0.05))
        grid[wall_row, :] = 100
        h.map_raw = grid
        h.map_meta = {"available": True, "resolution": 0.05, "origin_x": -1.0, "origin_y": -2.5, "origin_yaw": 0.0, "width": 100, "height": 100}

        t = 800.0
        # 1) Lidar hits along static wall y=+0.16m (inside rect_half_w=0.18m!) -> ignored, stays NAVIGATING
        h.scan_points = [(0.62, 0.16), (0.65, 0.16), (0.68, 0.16), (0.71, 0.16)]
        for _ in range(4):
            t += 0.1
            h.pose_ts = time.monotonic()
            h.last_scan_ts = t
            h._run_nav_tick_locked(t)
        assert h.nav_state["state"] == "NAVIGATING" and h.nav_state["vx"] >= 150, h.nav_state
        logs = h.get_event_logs()
        assert any(e["tag"] == "OBS" and "忽略静态墙体点" in e["msg"] for e in logs), logs

        # 2) Dynamic box in center of free lane (y=0.0, grid=0) -> triggers OBSTACLE_PAUSE!
        h.scan_points = [(0.65, -0.02), (0.65, 0.0), (0.66, 0.02)]
        for _ in range(3):
            t += 0.1
            h.pose_ts = time.monotonic()
            h.last_scan_ts = t
            h._run_nav_tick_locked(t)
        assert h.nav_state["state"] == "OBSTACLE_PAUSE" and h.nav_state["vx"] == 0, h.nav_state
    print("PASS test_7_static_map_wall_ignored_while_dynamic_box_stops")



def test_8_special_zone_force_left_full_lifecycle_and_safety():
    import math
    from steering_calibration import LEFT_LIMIT_CMD
    with tempfile.TemporaryDirectory() as td:
        h = _make_straight(Path(td))
        # Seed active route in memory & test CRUD persistence
        h._map_routes = [{
            "id": "default", "name": "默认路线", "closed_loop": False, "length_m": 4.0,
            "saved_at": "", "points": [[0.0, 0.0], [1.0, 0.0], [2.0, 0.0], [2.0, 1.5], [2.0, 3.0]],
        }]
        h._active_route_id = "default"
        h._sync_active_route_locked("test_map")
        res = h.add_special_zone({
            "start": {"x": 1.0, "y": 0.0, "radius_m": 0.35},
            "end": {"x": 2.0, "y": 1.2, "radius_m": 0.40},
        })
        assert res["ok"] and len(res["special_zones"]) == 1, res
        zid = res["item"]["id"]

        # Reload from disk to verify JSON persistence
        h._load_saved_route("test_map")
        assert len(h.route_state["special_zones"]) == 1 and h.route_state["special_zones"][0]["id"] == zid

        # Prepare active navigation along the route
        h.nav_state["active"] = True
        h.nav_state["state"] = "NAVIGATING"
        h.nav_state["path"] = [[0.0, 0.0], [0.5, 0.0], [1.0, 0.0], [1.5, 0.3], [1.9, 0.8], [2.0, 1.2], [2.0, 2.2]]
        h._nav_wp_idx = 0
        h.scan_points = []
        t = 900.0

        # 1) Arrive at start point (1.05, 0.05) -> unconditionally force LEFT_LIMIT_CMD (-1500)
        h.pose = {"available": True, "x": 1.05, "y": 0.05, "yaw": 0.0}
        h.pose_ts = time.monotonic()
        h.last_scan_ts = t
        h._run_nav_tick_locked(t)
        assert h.nav_state["state"] == "FORCE_LEFT_FULL", h.nav_state
        assert h.nav_state["steer"] == LEFT_LIMIT_CMD, h.nav_state
        assert h.nav_state["special_zone"]["id"] == zid, h.nav_state

        # 2) Mid-turn with large yaw swing -> still holds LEFT_LIMIT_CMD and never triggers BEHIND_STOP
        t += 0.1
        h.pose = {"available": True, "x": 1.60, "y": 0.45, "yaw": 2.8}
        h.pose_ts = time.monotonic()
        h.last_scan_ts = t
        h._run_nav_tick_locked(t)
        assert h.nav_state["state"] == "FORCE_LEFT_FULL" and h.nav_state["steer"] == LEFT_LIMIT_CMD, h.nav_state

        # 3) Dynamic obstacle still overrides FORCE_LEFT_FULL (safety first!)
        h.scan_points = [(0.60, 0.0), (0.61, 0.02), (0.62, -0.02)]
        for _ in range(3):
            t += 0.1
            h.pose_ts = time.monotonic()
            h.last_scan_ts = t
            h._run_nav_tick_locked(t)
        assert h.nav_state["state"] == "OBSTACLE_PAUSE" and h.nav_state["vx"] == 0, h.nav_state

        # 4) Clear obstacle & arrive at end point (1.95, 1.15) -> exits zone and resumes normal Pure Pursuit
        h.scan_points = []
        h.pose = {"available": True, "x": 1.95, "y": 1.15, "yaw": math.pi / 2}
        for _ in range(4):
            t += 0.1
            h.pose_ts = time.monotonic()
            h.last_scan_ts = t
            h._run_nav_tick_locked(t)
        assert h.nav_state["state"] == "NAVIGATING", h.nav_state
        assert h.nav_state["special_zone"] is None, h.nav_state
        assert h.nav_state["steer"] != LEFT_LIMIT_CMD, h.nav_state

        # 5) Delete & clear APIs work cleanly
        dres = h.delete_special_zone({"id": zid})
        assert dres["ok"] and len(dres["special_zones"]) == 0, dres
    print("PASS test_8_special_zone_force_left_full_lifecycle_and_safety")


if __name__ == "__main__":
    test_1_front_bumper_rect_corridor_and_sidewall_ignored()
    test_2_brief_obstacle_clears_within_1s_resumes_without_detour()
    test_3_persistent_obstacle_triggers_left_detour_and_smooth_return()
    test_4_both_sides_blocked_stays_paused_never_forces_detour()
    test_5_event_log_ring_buffer_and_key_events()
    test_6_left_priority_fast_clear_and_max_dist_forced_return()
    test_7_static_map_wall_ignored_while_dynamic_box_stops()
    test_8_special_zone_force_left_full_lifecycle_and_safety()
    print("ALL 8 OBSTACLE AVOIDANCE & SPECIAL ZONE TESTS PASSED")
