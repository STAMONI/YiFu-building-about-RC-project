from collections import deque
"""Map navigation, route recording and chassis telemetry for the web console."""

from copy import deepcopy
from pathlib import Path
import re
import sys
_REPO_ROOT = Path(__file__).resolve().parents[1]
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))
from perception.traffic_light_detector import classify_intersection_turn, evaluate_traffic_light_corridor
from datetime import datetime, timezone
import heapq
from itertools import chain
import json
import math
import os
from pathlib import Path
import shlex
import subprocess
import tempfile
import threading
import time

import cv2
import numpy as np

from voice_announcer import VoiceAnnouncer
from steering_calibration import CENTER_CMD, LEFT_LIMIT_CMD, RIGHT_LIMIT_CMD, calibrated_steer


_NEIGHBORS = (
    (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
    (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)),
    (-1, 1, math.sqrt(2)), (-1, -1, math.sqrt(2)),
)


def _clamp(value, low, high):
    return max(low, min(high, value))


def _as_float(value):
    if isinstance(value, bool):
        raise ValueError("expected a finite number")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError("expected a finite number")
    return result


def _angle(value):
    return math.atan2(math.sin(value), math.cos(value))


def _world_to_cells(meta, x, y):
    yaw = meta.get("origin_yaw", 0.0)
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = x - meta["origin_x"], y - meta["origin_y"]
    res = meta["resolution"]
    return np.floor((c * dx + s * dy) / res), np.floor((-s * dx + c * dy) / res)


def _cells_to_world(meta, x, y):
    yaw = meta.get("origin_yaw", 0.0)
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = (x + 0.5) * meta["resolution"], (y + 0.5) * meta["resolution"]
    return meta["origin_x"] + c * dx - s * dy, meta["origin_y"] + s * dx + c * dy


def _astar(blocked, start, goal):
    height, width = blocked.shape
    seen = set()
    parents = {}
    scores = {start: 0.0}
    queue = [(math.dist(start, goal), 0.0, start)]
    while queue and len(seen) < 45000:
        _, g, current = heapq.heappop(queue)
        if current in seen:
            continue
        if current == goal:
            path = [current]
            while path[-1] != start:
                path.append(parents[path[-1]])
            return path[::-1]
        seen.add(current)
        x, y = current
        for dx, dy, cost in _NEIGHBORS:
            nx, ny = x + dx, y + dy
            nxt = nx, ny
            if not (0 <= nx < width and 0 <= ny < height) or blocked[ny, nx]:
                continue
            if dx and dy and (blocked[y, nx] or blocked[ny, x]):
                continue
            new_g = g + cost
            if new_g >= scores.get(nxt, math.inf):
                continue
            parents[nxt] = current
            scores[nxt] = new_g
            heapq.heappush(queue, (new_g + math.dist(nxt, goal), new_g, nxt))
    return []


def _collision_free(blocked, a, b):
    samples = max(1, math.ceil(4.0 * math.dist(a, b)))
    points = np.floor(np.linspace(a, b, samples + 1) + 0.5).astype(int)
    xs, ys = points.T
    if blocked[ys, xs].any():
        return False
    return not (blocked[ys[:-1], xs[1:]] | blocked[ys[1:], xs[:-1]]).any()


def _simplify_path(blocked, grid_path, resolution):
    path = [grid_path[0]]
    dist = 0.0
    for a, b in zip(grid_path, grid_path[1:]):
        dist += math.dist(a, b) * resolution
        if dist >= 0.12:
            if not _collision_free(blocked, path[-1], b):
                path.append(a)
            path.append(b)
            dist = 0.0
        elif not _collision_free(blocked, path[-1], b):
            path.append(a)
            dist = math.dist(a, b) * resolution
    if path[-1] != grid_path[-1]:
        path.append(grid_path[-1])
    smoothed = path.copy()
    for idx in range(1, len(path) - 1):
        point = tuple((a + 2 * b + c) / 4 for a, b, c in zip(*path[idx-1:idx+2]))
        if (_collision_free(blocked, smoothed[idx - 1], point)
                and _collision_free(blocked, point, path[idx + 1])):
            smoothed[idx] = point
    return smoothed




def _smooth_and_resample_path(points, spacing_m: float = 0.05, closed: bool = False):
    """Shape-preserving light smoothing (clamped displacement <=2.5cm) + equal-arc-length resampling."""
    if not points or len(points) < 2:
        return [list(pt) for pt in (points or [])]
    pts = [(float(pt[0]), float(pt[1])) for pt in points]
    dedup = [pts[0]]
    for pt in pts[1:]:
        if math.hypot(pt[0] - dedup[-1][0], pt[1] - dedup[-1][1]) > 1e-4:
            dedup.append(pt)
    if len(dedup) < 2:
        return [[round(dedup[0][0], 4), round(dedup[0][1], 4)]]

    orig = list(dedup)
    cur = list(dedup)
    n = len(cur)
    if n >= 3:
        for _ in range(2):
            nxt = list(cur)
            for i in range(n):
                if not closed and (i == 0 or i == n - 1):
                    continue
                a = cur[(i - 1) % n]
                b = cur[i]
                c = cur[(i + 1) % n]
                sx = 0.25 * a[0] + 0.50 * b[0] + 0.25 * c[0]
                sy = 0.25 * a[1] + 0.50 * b[1] + 0.25 * c[1]
                dx, dy = sx - orig[i][0], sy - orig[i][1]
                d = math.hypot(dx, dy)
                if d > 0.025:
                    scale = 0.025 / d
                    sx, sy = orig[i][0] + dx * scale, orig[i][1] + dy * scale
                nxt[i] = (sx, sy)
            cur = nxt

    segs = list(cur)
    if closed and math.hypot(segs[-1][0] - segs[0][0], segs[-1][1] - segs[0][1]) > 1e-3:
        segs.append(segs[0])
    out = [[round(segs[0][0], 4), round(segs[0][1], 4)]]
    carry = 0.0
    for a, b in zip(segs, segs[1:]):
        seg_len = math.hypot(b[0] - a[0], b[1] - a[1])
        if seg_len < 1e-5:
            continue
        dist = spacing_m - carry
        while dist <= seg_len + 1e-9:
            t = dist / seg_len
            out.append([round(a[0] + t * (b[0] - a[0]), 4), round(a[1] + t * (b[1] - a[1]), 4)])
            dist += spacing_m
        carry = seg_len - (dist - spacing_m)
    if not closed and math.hypot(out[-1][0] - segs[-1][0], out[-1][1] - segs[-1][1]) > 0.01:
        out.append([round(segs[-1][0], 4), round(segs[-1][1], 4)])
    elif closed and len(out) > 2 and math.hypot(out[-1][0] - out[0][0], out[-1][1] - out[0][1]) < spacing_m * 0.5:
        out.pop()
    return out


class NavRouteMixin:
    _NAV_FLOAT_BOUNDS = {
        "kp": (0.2, 3.0),
        "ki": (0.0, 1.0),
        "kd": (0.0, 1.0),
        "lookahead_m": (0.24, 1.0),
        "stop_dist_m": (0.15, 1.50),
        "obs_stop_dist_m": (0.15, 1.50),
        "obs_lat_margin_m": (0.02, 0.30),
        "obs_min_range_m": (0.0, 0.25),
        "obs_half_angle_deg": (15.0, 50.0),
        "obs_pause_timeout_s": (2.0, 30.0),
        "obs_detour_wait_s": (0.5, 10.0),
        "obs_detour_offset_m": (0.20, 1.00),
        "obs_detour_vx_scale": (0.40, 1.00),
        "obs_detour_clear_s": (0.2, 5.0),
        "obs_detour_max_dist_m": (0.8, 5.0),
        "scan_timeout_s": (0.5, 3.0),
        "behind_deg": (110.0, 170.0),
        "pose_timeout_s": (0.8, 5.0),
        "corner_slow_35": (0.35, 1.0),
        "corner_slow_20": (0.50, 1.0),
        "max_wz": (0.40, 2.50),
        "tl_trigger_dist_m": (0.50, 3.00),
        "tl_stop_dist_m": (0.10, 0.80),
        "tl_lane_half_width_m": (0.20, 1.50),
        "tl_stopline_half_width_m": (0.25, 1.50),
        "robot_width_m": (0.15, 0.60),
        "lidar_to_front_m": (0.00, 0.80),
        "tl_yaw_tol_deg": (15.0, 75.0),
        "tl_turn_deg": (20.0, 65.0),
        "tl_roi_top": (0.00, 0.45),
        "tl_roi_bottom": (0.25, 0.90),
        "tl_timeout_s": (0.5, 5.0),
        "tl_yolo_conf": (0.08, 0.60),
        "voice_obs_cooldown_s": (1.0, 30.0),
        "voice_low_battery_v": (10.5, 12.2),
        "voice_battery_cooldown_s": (10.0, 300.0),
        "overtake_trigger_dist_m": (0.60, 2.00),
        "overtake_min_dist_m": (0.30, 1.20),
        "overtake_max_dist_m": (0.80, 3.00),
        "overtake_roi_top": (0.20, 0.80),
        "overtake_hfov_deg": (40.0, 90.0),
        "overtake_extra_offset_m": (0.00, 0.60),
        "overtake_hold_dist_m": (0.20, 6.00),
        "overtake_hold_max_s": (0.5, 60.0),
        "overtake_zone_start_m": (0.0, 50.0),
        "overtake_zone_end_m": (0.0, 50.0),
        "r2_overtake_voice_s_m": (0.0, 50.0),
        "r2_overtake_wait_s": (0.0, 10.0),
        "r2_stop_s_m": (0.0, 50.0),
        "r2_stop_wait_s": (1.0, 60.0),
        "r2_start_voice_delay_s": (0.0, 60.0),
    }
    _NAV_INT_BOUNDS = {
        "max_vx": (150, 300),
        "turn_vx": (150, 260),
        "max_steer": (150, 1500),
        "obs_min_points": (1, 10),
        "obs_debounce_frames": (1, 8),
        "behind_frames": (2, 10),
        "steer_center_cmd": (-650, -150),
        "tl_min_area": (8, 500),
        "tl_debounce_frames": (1, 8),
        "voice_volume_pct": (0, 150),
        "overtake_debounce_frames": (1, 10),
        "overtake_min_area": (15, 500),
        "overtake_hsv_h_min": (0, 179),
        "overtake_hsv_h_max": (0, 179),
        "overtake_hsv_s_min": (0, 255),
        "overtake_hsv_v_min": (0, 255),
    }
    _NAV_BOOL_KEYS = ("use_keepout", "obs_enabled", "obs_auto_resume", "obs_detour_enabled", "obs_ignore_static_wall", "behind_enabled", "tl_enabled", "tl_stop_on_yellow", "tl_draw_overlay", "voice_enabled", "overtake_enabled", "overtake_voice_enabled", "r2_special_enabled", "r2_start_voice_enabled")

    def _default_nav_cfg(self) -> dict:
        return {
            "max_vx": 180,
            "turn_vx": 175,
            "max_wz": 1.20,
            "max_steer": 1450,
            "kp": 1.2,
            "ki": 0.08,
            "kd": 0.10,
            "lookahead_m": 0.36,
            "corner_slow_35": 0.55,
            "corner_slow_20": 0.75,
            "steer_center_cmd": int(CENTER_CMD),
            "obs_enabled": bool(self._expo_backend),
            "stop_dist_m": 0.35,
            "obs_stop_dist_m": 0.35,
            "obs_lat_margin_m": 0.03,
            "obs_ignore_static_wall": True,
            "obs_min_range_m": 0.06,
            "obs_half_angle_deg": 35.0,
            "obs_min_points": 3,
            "obs_debounce_frames": 3,
            "obs_auto_resume": True,
            "obs_pause_timeout_s": 10.0,
            "obs_detour_enabled": True,
            "obs_detour_wait_s": 2.5,
            "obs_detour_offset_m": 0.50,
            "obs_detour_vx_scale": 0.65,
            "obs_detour_clear_s": 0.5,
            "obs_detour_max_dist_m": 2.2,
            "scan_timeout_s": 1.0,
            "behind_enabled": True,
            "behind_deg": 155.0,
            "behind_frames": 4,
            "pose_timeout_s": 2.0,
            "use_keepout": True,
            "tl_enabled": True,
            "tl_stop_on_yellow": False,
            "tl_draw_overlay": True,
            "tl_trigger_dist_m": 1.20,
            "tl_stop_dist_m": 0.25,
            "tl_lane_half_width_m": 0.80,
            "tl_stopline_half_width_m": 0.80,
            "robot_width_m": 0.30,
            "lidar_to_front_m": 0.40,
            "tl_yaw_tol_deg": 55.0,
            "tl_turn_deg": 45.0,
            "tl_roi_top": 0.05,
            "tl_roi_bottom": 0.58,
            "tl_min_area": 25,
            "tl_debounce_frames": 3,
            "tl_timeout_s": 2.0,
            "tl_yolo_conf": 0.18,
            "voice_enabled": True,
            "voice_volume_pct": 100,
            "voice_obs_cooldown_s": 5.0,
            "voice_low_battery_v": 11.4,
            "voice_battery_cooldown_s": 60.0,
            "overtake_enabled": True,
            "overtake_voice_enabled": True,
            "overtake_trigger_dist_m": 1.45,
            "overtake_min_dist_m": 0.60,
            "overtake_max_dist_m": 1.80,
            "overtake_debounce_frames": 3,
            "overtake_roi_top": 0.48,
            "overtake_min_area": 40,
            "overtake_hsv_h_min": 45,
            "overtake_hsv_h_max": 82,
            "overtake_hsv_s_min": 95,
            "overtake_hsv_v_min": 50,
            "overtake_hfov_deg": 60.0,
            "overtake_extra_offset_m": 0.25,
            "overtake_hold_dist_m": 4.00,
            "overtake_hold_max_s": 0.0,
            "overtake_zone_start_m": 0.0,
            "overtake_zone_end_m": 0.0,
            "r2_special_enabled": True,
            "r2_overtake_voice_s_m": 0.0,
            "r2_overtake_wait_s": 2.0,
            "r2_stop_s_m": 0.0,
            "r2_stop_wait_s": 10.0,
            "r2_start_voice_enabled": True,
            "r2_start_voice_delay_s": 7.0,
        }

    def _sanitize_nav_cfg_updates(self, body: dict) -> dict:
        updates = {}
        if "obs_stop_dist_m" in body and body["obs_stop_dist_m"] is not None:
            v_sd = _as_float(body["obs_stop_dist_m"])
            if v_sd <= 0.0:
                updates["obs_enabled"] = False
            else:
                clamped = round(_clamp(v_sd, *self._NAV_FLOAT_BOUNDS["obs_stop_dist_m"]), 3)
                updates["obs_stop_dist_m"] = clamped
                updates["stop_dist_m"] = clamped
        elif "stop_dist_m" in body and body["stop_dist_m"] is not None:
            v_sd = _as_float(body["stop_dist_m"])
            if v_sd <= 0.0:
                updates["obs_enabled"] = False
            else:
                clamped = round(_clamp(v_sd, *self._NAV_FLOAT_BOUNDS["stop_dist_m"]), 3)
                updates["stop_dist_m"] = clamped
                updates["obs_stop_dist_m"] = clamped
        for key, (lo, hi) in self._NAV_INT_BOUNDS.items():
            if key in body and body[key] is not None:
                updates[key] = int(round(_clamp(_as_float(body[key]), lo, hi)))
        for key, (lo, hi) in self._NAV_FLOAT_BOUNDS.items():
            if key in ("stop_dist_m", "obs_stop_dist_m"):
                continue
            if key in body and body[key] is not None:
                updates[key] = round(_clamp(_as_float(body[key]), lo, hi), 3)
        for key in self._NAV_BOOL_KEYS:
            if key in body and body[key] is not None:
                updates[key] = bool(body[key])
        return updates

    def _load_nav_tuning_file(self) -> None:
        if not self._tuning_file.is_file():
            return
        try:
            raw = json.loads(self._tuning_file.read_text(encoding="utf-8"))
            if isinstance(raw, dict):
                updates = self._sanitize_nav_cfg_updates(raw)
                self.nav_state["cfg"].update(updates)
        except Exception:
            pass

    def _calibrated_steer_with_center(self, command: int, full_scale: int, center_cmd: int) -> int:
        bounded = max(-full_scale, min(full_scale, int(command)))
        c_cmd = int(_clamp(center_cmd, -650, -150))
        span = (c_cmd - LEFT_LIMIT_CMD) if bounded < 0 else (RIGHT_LIMIT_CMD - c_cmd)
        delta = (2 * bounded * span + full_scale) // (2 * full_scale)
        return int(_clamp(c_cmd + delta, LEFT_LIMIT_CMD, RIGHT_LIMIT_CMD))

    def _record_stop_event_locked(self, state: str, reason: str, detail: dict | None = None) -> None:
        ev = {
            "ts": time.strftime("%H:%M:%S"),
            "state": state,
            "reason": reason,
            "detail": detail or {},
        }
        self.nav_state["stop_reason"] = reason
        hist = self.nav_state.setdefault("stop_history", [])
        hist.insert(0, ev)

    def push_event_log(self, level: str, tag: str, msg: str) -> dict:
        if not hasattr(self, "_event_logs"):
            self._event_logs = deque(maxlen=150)
            self._event_log_seq = 0
            self._event_log_lock = threading.Lock()
        lv = str(level or "info").lower()
        if lv not in ("info", "warn", "error", "ok"):
            lv = "info"
        tg = str(tag or "NAV").upper()[:12]
        with self._event_log_lock:
            self._event_log_seq += 1
            entry = {
                "seq": self._event_log_seq,
                "ts": time.strftime("%H:%M:%S"),
                "level": lv,
                "tag": tg,
                "msg": str(msg or ""),
            }
            self._event_logs.append(entry)
            return entry

    def get_event_logs(self, since_seq: int = 0, limit: int = 60) -> list[dict]:
        if not hasattr(self, "_event_logs"):
            return []
        lim = max(1, min(150, int(limit)))
        s_seq = max(0, int(since_seq))
        with self._event_log_lock:
            if s_seq > 0:
                items = [e for e in self._event_logs if e["seq"] > s_seq]
            else:
                items = list(self._event_logs)
        return items[-lim:]

    def clear_event_logs(self) -> dict:
        if hasattr(self, "_event_logs"):
            with self._event_log_lock:
                self._event_logs.clear()
        return {"ok": True, "cleared": True}
        del hist[5:]

    def _init_nav_route(self, voxguard_dir: Path):
        self.keepout_raw = None
        self.relocalizing = False
        self.relocalize_msg = ""
        self._expo_backend = os.environ.get("VOXGUARD_EXPO_BACKEND") == "1"
        self._tuning_file = voxguard_dir / "config" / "nav_tuning.json"
        self.nav_state = {
            "active": False, "state": "IDLE", "msg": "待机（点击地图选点导航）",
            "goal": None, "path": [], "lookahead": None, "path_seq": 0,
            "dist_m": 0.0, "alpha_deg": 0.0, "cte_cm": 0.0, "vx": 0, "steer": 0,
            "special_zone": None,
            "front_min_m": None, "detour_side": "", "detour_offset_m": 0.0, "stop_reason": "", "stop_history": [],
            "tl_state": {"light": "NONE", "raw_light": "NONE", "action": "IDLE", "intent": "", "tl_name": "", "along_m": None, "fresh": False, "area": 0},
            "cfg": self._default_nav_cfg(),
        }
        self._load_nav_tuning_file()
        self.nav_state["active"] = False
        self._reset_nav_pid()
        self._last_pose_mono = 0.0
        self._nav_generation = 0
        self._nav_wp_idx = 0
        self._nav_plan_lock = threading.Lock()
        self._routes_dir = voxguard_dir / "config" / "routes"
        self._legacy_route_file = voxguard_dir / "config" / "demo_route.json"
        self._route_file = self._legacy_route_file
        self._map_routes: list[dict] = []
        self._active_route_id: str = ""
        self.route_state = {
            "recording": False, "points": [], "length_m": 0.0, "closed_loop": False,
            "looping": False, "lap": 0, "saved_at": "", "seq": 0, "special_zones": [],
        }
        self._load_saved_route()
        self._tl_dir = voxguard_dir / "config" / "traffic_lights"
        self._tl_items: list[dict] = []
        self._tl_seq = 0
        self._tl_det: dict = {"state": "NONE", "raw_state": "NONE", "streak": 0, "area": 0, "bbox": None, "confidence": 0.0, "ts": 0.0}
        self._green_car_det: dict = {"detected": False, "raw_detected": False, "streak": 0, "dist_m": None, "dx_m": None, "dy_m": None, "bbox": None, "area": 0, "ts": 0.0}
        self._virtual_obs_map: dict | None = None
        self._overtake_logged_active: bool = False
        self._route_cum_s: list[float] = []
        self._auto_straight_zone: tuple[float, float, float] | None = None
        self._in_overtake_zone: bool = False
        self._overtake_zone_logged: bool | None = None
        self._load_traffic_lights()
        self._tl_right_announced_ids: set[str] = set()
        self._low_batt_since: float = 0.0
        _log_fn = (lambda m: self.get_logger().info(m)) if hasattr(self, "get_logger") else None
        self._event_logs = deque(maxlen=150)
        self._event_log_seq = 0
        self._event_log_lock = threading.Lock()
        self.announcer = VoiceAnnouncer(
            voxguard_dir / "assets" / "audio",
            preferred_alsa=str(getattr(self, "alsa_playback_dev", "") or ""),
            log_fn=_log_fn,
            detect_hardware=hasattr(self, "get_logger"),
        )
        self.announcer.apply_config(self.nav_state["cfg"])
        self.announcer.set_on_announce(lambda k, txt: self.push_event_log("info", "VOICE", f"语音播报: {txt} ({k})"))
        self.announcer.set_on_device_change(lambda lv, msg: self.push_event_log(lv, "VOICE", msg))
        self._pending_voices: list[str] = []
        self._defer_voice: bool = False

    def _reset_nav_pid(self):
        self._nav_int = self._nav_prev_alpha = self._nav_prev_ts = self._nav_d_filt = 0.0
        self._nav_prev_steer = 0
        self._behind_frames = 0
        self._active_special_zone_id = None
        self._active_special_zone_since = 0.0
        self._special_zone_cooldown_ids = set()
        self._virtual_obs_map = None
        self._overtake_logged_active = False
        if hasattr(self, "nav_state"):
            self.nav_state["special_zone"] = None
        self._obs_hit_frames = 0
        self._obs_clear_frames = 0
        self._obs_pause_since = 0.0
        self._detour_active = False
        self._virtual_obs_map = None
        self._overtake_logged_active = False
        self._detour_side = 0
        self._detour_target_offset_m = 0.0
        self._detour_offset_m = 0.0
        self._detour_clear_since = 0.0
        self._detour_last_ts = 0.0
        self._detour_travel_m = 0.0
        self._detour_prev_xy = None
        self._detour_returning = False
        self._tl_cleared_ids = set()
        self._tl_wait_logged_id = None
        self._tl_right_announced_ids = set()
        self._r2_last_lap = None
        self._r2_overtake_voice_done = False
        self._r2_ov_stop_until = 0.0
        self._r2_stop_done = False
        self._r2_stop_until = 0.0
        self._r2_stop_armed = False
        self._r2_start_voice_due_t = 0.0
        self._r2_start_voice_done = True


    def _current_tl_map_id(self) -> str:
        raw_id = str(getattr(self, "active_map", "") or "").strip()
        if not raw_id and hasattr(self, "_detect_active_map"):
            try:
                raw_id = str(self._detect_active_map() or "").strip()
            except Exception:
                raw_id = ""
        if not raw_id:
            raw_id = str(getattr(self, "_active_map_id", "") or "default").strip()
        return re.sub(r"[^A-Za-z0-9_.-]+", "_", raw_id).strip("._") or "default"

    def _tl_storage_path(self) -> Path:
        return self._tl_dir / f"{self._current_tl_map_id()}.json"

    def _load_traffic_lights(self) -> None:
        self._tl_dir.mkdir(parents=True, exist_ok=True)
        self._tl_loaded_map_id = self._current_tl_map_id()
        path = self._tl_storage_path()
        if not path.is_file():
            fallback = self._tl_dir / "default.json"
            if fallback.is_file():
                path = fallback
            else:
                self._tl_items = []
                return
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
            items = data.get("items", data) if isinstance(data, dict) else data
            if isinstance(items, list):
                self._tl_items = [it for it in items if isinstance(it, dict) and "x" in it and "y" in it]
            else:
                self._tl_items = []
        except Exception:
            self._tl_items = []

    def _save_traffic_lights_locked(self) -> Path:
        self._tl_dir.mkdir(parents=True, exist_ok=True)
        path = self._tl_storage_path()
        payload = {"version": 1, "updated_at": time.strftime("%Y-%m-%d %H:%M:%S"), "items": self._tl_items}
        tmp = path.with_suffix(".json.tmp")
        tmp.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        os.replace(tmp, path)
        return path

    def _reset_tl_wait_if_needed_locked(self, removed_id: str | None = None) -> None:
        if removed_id is not None:
            self._tl_cleared_ids.discard(removed_id)
        else:
            self._tl_cleared_ids.clear()
        if removed_id is None or self._tl_wait_logged_id == removed_id:
            self._tl_wait_logged_id = None
            if self.nav_state.get("state") == "TRAFFIC_LIGHT_WAIT":
                self.nav_state["state"] = "NAVIGATING" if self.nav_state.get("active") else "IDLE"
                self.nav_state["msg"] = "红绿灯标注已移除，恢复状态"
            st = self.nav_state.setdefault("tl_state", {})
            st["action"] = "IDLE"
            st["tl_name"] = ""
            st["along_m"] = None

    def get_traffic_lights(self) -> dict:
        map_id = self._current_tl_map_id()
        with self.lock:
            if getattr(self, "_tl_loaded_map_id", None) != map_id:
                self._load_traffic_lights()
            return {
                "ok": True,
                "map_id": map_id,
                "seq": self._tl_seq,
                "items": deepcopy(self._tl_items),
                "det": deepcopy(self._tl_det),
                "tl_state": deepcopy(self.nav_state.get("tl_state", {})),
            }

    def add_traffic_light(self, body: dict) -> dict:
        try:
            x = float(body["x"])
            y = float(body["y"])
            approach_yaw = float(body.get("approach_yaw", 0.0))
        except Exception:
            return {"ok": False, "error": "缺少有效的 x / y / approach_yaw 坐标"}
        with self.lock:
            idx = len(self._tl_items) + 1
            tl_id = f"tl_{int(time.time() * 1000)}_{idx}"
            name = str(body.get("name") or f"路口#{idx}").strip()[:32]
            item = {
                "id": tl_id,
                "name": name,
                "x": round(x, 3),
                "y": round(y, 3),
                "approach_yaw": round(_angle(approach_yaw), 4),
            }
            for opt_k, lo, hi in (
                ("trigger_dist_m", 0.50, 3.00),
                ("stop_dist_m", 0.10, 0.80),
                ("lane_half_width_m", 0.20, 1.00),
                ("yaw_tol_deg", 15.0, 60.0),
            ):
                if opt_k in body and body[opt_k] is not None:
                    item[opt_k] = round(_clamp(_as_float(body[opt_k]), lo, hi), 3)
            self._tl_items.append(item)
            self._tl_seq += 1
            saved_path = self._save_traffic_lights_locked()
            return {"ok": True, "item": deepcopy(item), "items": deepcopy(self._tl_items), "seq": self._tl_seq, "path": str(saved_path)}

    def delete_traffic_light(self, body: dict) -> dict:
        tl_id = str(body.get("id", "")).strip()
        if not tl_id:
            return {"ok": False, "error": "缺少 id"}
        with self.lock:
            before = len(self._tl_items)
            self._tl_items = [it for it in self._tl_items if str(it.get("id")) != tl_id]
            self._reset_tl_wait_if_needed_locked(tl_id)
            saved_path = self._save_traffic_lights_locked()
            if len(self._tl_items) != before:
                self._tl_seq += 1
            return {
                "ok": True,
                "deleted_id": tl_id,
                "map_id": self._current_tl_map_id(),
                "path": str(saved_path),
                "items": deepcopy(self._tl_items),
                "seq": self._tl_seq,
            }

    def undo_traffic_light(self) -> dict:
        with self.lock:
            if not self._tl_items:
                return {"ok": True, "deleted_id": None, "map_id": self._current_tl_map_id(), "items": [], "seq": self._tl_seq}
            removed = self._tl_items.pop()
            rem_id = str(removed.get("id", ""))
            self._reset_tl_wait_if_needed_locked(rem_id)
            self._tl_seq += 1
            saved_path = self._save_traffic_lights_locked()
            return {
                "ok": True,
                "deleted_id": rem_id,
                "map_id": self._current_tl_map_id(),
                "path": str(saved_path),
                "items": deepcopy(self._tl_items),
                "seq": self._tl_seq,
            }

    def clear_traffic_lights(self) -> dict:
        with self.lock:
            self._tl_items = []
            self._reset_tl_wait_if_needed_locked(None)
            self._tl_seq += 1
            saved_path = self._save_traffic_lights_locked()
            return {
                "ok": True,
                "map_id": self._current_tl_map_id(),
                "path": str(saved_path),
                "items": [],
                "seq": self._tl_seq,
            }

    @staticmethod
    def _compute_longest_straight_zone(pts: list, looping: bool = True) -> tuple[list[float], tuple[float, float, float] | None]:
        """Return (cumulative_s, (s_start, s_end, length_m)) for the longest contiguous straight segment."""
        if not pts or len(pts) < 3:
            return [], None
        n = len(pts)
        cum_s = [0.0]
        for i in range(n - 1):
            cum_s.append(cum_s[-1] + math.hypot(float(pts[i + 1][0]) - float(pts[i][0]), float(pts[i + 1][1]) - float(pts[i][1])))
        if cum_s[-1] < 1.0:
            return cum_s, None
        pts_ext = list(pts) + (list(pts[1:]) if looping else [])
        yaws = []
        lens = []
        for i in range(len(pts_ext) - 1):
            dx = float(pts_ext[i + 1][0]) - float(pts_ext[i][0])
            dy = float(pts_ext[i + 1][1]) - float(pts_ext[i][1])
            seg_l = math.hypot(dx, dy)
            yaws.append(math.atan2(dy, dx))
            lens.append(seg_l)
        max_steps = (n - 1) if looping else len(yaws)
        best = (0.0, 0, 0)
        for i in range(n - 1):
            ref = yaws[i]
            acc = 0.0
            j = i
            limit = min(len(yaws), i + max_steps)
            while j < limit:
                diff = abs((yaws[j] - ref + math.pi) % (2.0 * math.pi) - math.pi)
                if diff > math.radians(20.0):
                    break
                acc += lens[j]
                j += 1
            if acc > best[0]:
                best = (acc, i, j)
        acc, bi, bj = best
        if acc < 1.0:
            return cum_s, None
        s_start = round(cum_s[bi % n], 2)
        s_end = round(cum_s[bj % n], 2)
        return cum_s, (s_start, s_end, round(acc, 2))

    def _get_effective_overtake_zone_locked(self) -> tuple[float, float] | None:
        cfg = self.nav_state.get("cfg") or {}
        zs = float(cfg.get("overtake_zone_start_m", 0.0))
        ze = float(cfg.get("overtake_zone_end_m", 0.0))
        if zs > 0.0 or ze > 0.0:
            return (zs, ze)
        az = getattr(self, "_auto_straight_zone", None)
        if az is not None:
            return (float(az[0]), float(az[1]))
        # Lazy compute from active nav path or saved route points
        pts = self.nav_state.get("path") or self.route_state.get("points") or []
        looping = bool(self.route_state.get("looping") or self.route_state.get("closed_loop"))
        if len(pts) >= 3:
            cum_s, az = self._compute_longest_straight_zone(pts, looping=looping)
            self._route_cum_s = cum_s
            self._auto_straight_zone = az
            if az is not None:
                return (float(az[0]), float(az[1]))
        return None

    def _project_pose_to_saved_route_s_locked(self, x: float, y: float) -> tuple[float | None, float]:
        """Project (x, y) continuously onto original saved route_state['points'] (fixed s=0 origin).
        Falls back to nav_state['path'] only when saved points are absent.
        Immune to loop start rotation (points[index:] + points[:index]) and A* approach prefix.
        """
        saved_pts = self.route_state.get("points") or []
        pts = saved_pts if len(saved_pts) >= 2 else (self.nav_state.get("path") or [])
        if len(pts) < 2:
            return None, 0.0
        cum_s = 0.0
        best_d2 = 1e18
        best_s = 0.0
        for i in range(len(pts) - 1):
            x1, y1 = float(pts[i][0]), float(pts[i][1])
            x2, y2 = float(pts[i + 1][0]), float(pts[i + 1][1])
            dx, dy = x2 - x1, y2 - y1
            seg_len2 = dx * dx + dy * dy
            seg_len = math.sqrt(seg_len2)
            t = 0.0
            if seg_len2 > 1e-12:
                t = max(0.0, min(1.0, ((x - x1) * dx + (y - y1) * dy) / seg_len2))
            px = x1 + t * dx
            py = y1 + t * dy
            d2 = (x - px) ** 2 + (y - py) ** 2
            if d2 < best_d2:
                best_d2 = d2
                best_s = cum_s + t * seg_len
            cum_s += seg_len
        return best_s, cum_s

    def _current_route_arc_s_locked(self, x: float, y: float) -> float | None:
        s_val, _ = self._project_pose_to_saved_route_s_locked(x, y)
        return s_val

    @staticmethod
    def _s_in_zone(s_m: float, z_start: float, z_end: float) -> bool:
        if z_start <= z_end:
            return z_start <= s_m <= z_end
        # Wrap-around closed-loop zone (e.g. 15.89m -> 1.10m)
        return (s_m >= z_start) or (s_m <= z_end)

    def is_in_overtake_zone_locked(self, x: float | None = None, y: float | None = None) -> tuple[bool, float | None, tuple[float, float] | None]:
        pts = self.nav_state.get("path") or self.route_state.get("points") or []
        if len(pts) < 3:
            return (not bool(self.nav_state.get("active"))), None, None
        zone = self._get_effective_overtake_zone_locked()
        if zone is None:
            return False, None, None
        if x is None or y is None:
            if not self.pose.get("available"):
                return False, None, zone
            x, y = float(self.pose["x"]), float(self.pose["y"])
        s_m = self._current_route_arc_s_locked(x, y)
        if s_m is None:
            return False, None, zone
        return self._s_in_zone(s_m, zone[0], zone[1]), s_m, zone

    def _is_route2_active_locked(self) -> bool:
        routes = getattr(self, "_map_routes", None) or []
        act_id = str(getattr(self, "_active_route_id", "") or self.route_state.get("active_route_id") or "").strip()
        act_name = str(self.route_state.get("active_route_name") or "").strip()
        if len(routes) >= 2:
            if act_id and act_id == str(routes[1].get("id") or "").strip():
                return True
            if act_id and act_id == str(routes[0].get("id") or "").strip():
                return False
        low_name = act_name.lower().replace(" ", "")
        low_id = act_id.lower().replace(" ", "")
        for token in ("路线2", "route2", "route_2", "超车绕行"):
            if token in low_name or token in low_id:
                return True
        return False

    @staticmethod
    def _route_s_diff(s_a: float, s_b: float, total_s: float, looping: bool) -> float:
        d = abs(s_a - s_b)
        if looping and total_s > 0.5:
            d = min(d, abs(total_s - d))
        return d

    def should_run_overtake_detector(self) -> bool:
        with self.lock:
            if not bool((self.nav_state.get("cfg") or {}).get("overtake_enabled", True)):
                return False
            in_zone, _, _ = self.is_in_overtake_zone_locked()
            return in_zone

    def update_green_car_detection(self, det: dict) -> None:
        if not isinstance(det, dict):
            return
        with self.lock:
            self._green_car_det = dict(det)

    def update_traffic_light_detection(self, det: dict) -> None:
        if not isinstance(det, dict):
            return
        with self.lock:
            self._tl_det = dict(det)
            ts = float(det.get("ts", 0.0))
            tl_to = float(self.nav_state["cfg"].get("tl_timeout_s", 2.0))
            fresh = (time.time() - ts) <= tl_to if ts > 0 else False
            st = self.nav_state.setdefault("tl_state", {})
            st["light"] = str(det.get("state", "NONE")) if fresh else "NONE"
            st["raw_light"] = str(det.get("raw_state", "NONE")) if fresh else "NONE"
            st["fresh"] = fresh
            st["area"] = int(det.get("area", 0))
            if not self.nav_state.get("active"):
                st["action"] = "IDLE"
                st["intent"] = ""
                st["tl_name"] = ""
                st["along_m"] = None

    def _cancel_nav_locked(self, reason="导航已取消", stop_uart=False):
        was_active = self.nav_state["active"]
        self._nav_generation += 1
        self.nav_state.update(active=False, state="IDLE", msg=reason, vx=0, steer=0, lookahead=None)
        self.route_state["looping"] = False
        self._reset_nav_pid()
        if stop_uart and was_active:
            c_cmd = int(self.nav_state["cfg"].get("steer_center_cmd", CENTER_CMD))
            result = self.uart_mon.send_structured(0, 0, 0, 0, c_cmd)
            self._drive_active = not result.get("ok", False)

    def _finish_nav_locked(self, state, reason, detail=None):
        self._cancel_nav_locked(reason, stop_uart=True)
        self.nav_state["state"] = state
        if state not in ("IDLE", "ARRIVED"):
            self._record_stop_event_locked(state, reason, detail=detail)
            ev_tag = "OBS" if state == "OBSTACLE_STOP" else "SAFETY"
            self.push_event_log("error", ev_tag, f"{state}: {reason}")
        elif state == "ARRIVED":
            self.push_event_log("ok", "NAV", f"已到达目的地: {reason}")
            if hasattr(self, "announcer"):
                self._queue_voice_locked("nav_arrived")

    def cancel_nav(self, reason="用户取消导航"):
        with self.lock:
            self._cancel_nav_locked(reason, stop_uart=True)
            self.push_event_log("info", "NAV", f"导航已停止: {reason}")
            self.nav_state.update(goal=None, path=[], dist_m=0.0, alpha_deg=0.0, front_min_m=None)
            self.nav_state["path_seq"] += 1
            return {"ok": True, **self.get_nav_slim()}

    def update_nav_config(self, body):
        try:
            updates = self._sanitize_nav_cfg_updates(body if isinstance(body, dict) else {})
        except (TypeError, ValueError, OverflowError) as exc:
            return {"ok": False, "error": str(exc)}
        with self.lock:
            self.nav_state["cfg"].update(updates)
            if updates:
                self._nav_generation += 1
            return {
                "ok": True,
                "cfg": dict(self.nav_state["cfg"]),
                "defaults": self._default_nav_cfg(),
                "stop_reason": self.nav_state.get("stop_reason", ""),
                "stop_history": list(self.nav_state.get("stop_history", [])),
                "hard_limits": {
                    "estop_disableable": False,
                    "uart_watchdog_disableable": False,
                    "pose_timeout_disableable": False,
                },
            }

    def save_nav_config(self, body=None):
        if isinstance(body, dict) and body:
            res = self.update_nav_config(body)
            if not res.get("ok"):
                return res
        with self.lock:
            cfg_copy = dict(self.nav_state["cfg"])
        try:
            self._tuning_file.parent.mkdir(parents=True, exist_ok=True)
            with tempfile.NamedTemporaryFile(
                "w", encoding="utf-8", dir=str(self._tuning_file.parent), prefix=".nav_tuning_", suffix=".tmp", delete=False
            ) as tf:
                json.dump(cfg_copy, tf, ensure_ascii=False, indent=2)
                tf.write("\n")
                tmp_path = tf.name
            os.replace(tmp_path, str(self._tuning_file))
            return {"ok": True, "path": str(self._tuning_file), "cfg": cfg_copy}
        except Exception as exc:
            return {"ok": False, "error": f"配置保存失败: {exc}"}

    def reset_nav_config(self, save_disk: bool = True):
        defaults = self._default_nav_cfg()
        with self.lock:
            self.nav_state["cfg"] = dict(defaults)
            if hasattr(self, "announcer"):
                self.announcer.apply_config(self.nav_state["cfg"])
        if save_disk:
            return self.save_nav_config()
        return {"ok": True, "cfg": dict(defaults)}

    def get_nav_snapshot(self):
        with self.lock:
            return {"ok": True, **deepcopy(self.nav_state), "relocalizing": self.relocalizing,
                    "relocalize_msg": self.relocalize_msg}

    def get_nav_slim(self):
        with self.lock:
            nav = {k: v for k, v in self.nav_state.items() if k not in ("path", "cfg")}
            route = {k: v for k, v in self.route_state.items() if k not in ("points", "saved_at")}
            route["count"] = len(self.route_state["points"])
            vsnap = self.announcer.get_snapshot() if hasattr(self, "announcer") else {}
            return {**nav, "route": route, "tl_seq": self._tl_seq, "tl_count": len(self._tl_items),
                    "last_voice_text": vsnap.get("last_voice_text", ""),
                    "last_voice_ts": vsnap.get("last_voice_ts", 0.0),
                    "voice_device": vsnap.get("voice_device", "none"),
                    "tl_stopline_half_width_m": float(self.nav_state["cfg"].get("tl_stopline_half_width_m", 0.80)),
                    "event_logs": self.get_event_logs(limit=60),
                    "relocalizing": self.relocalizing,
                    "relocalize_msg": self.relocalize_msg}

    def _plan_astar_path(self, sx, sy, gx, gy, use_keepout=True):
        # ROS callbacks replace these grids, so no copying or planning while holding the drive lock.
        with self.lock:
            grid, meta = self.map_raw, self.map_meta
            mask, mask_meta = self.keepout_raw, self.keepout_meta
        if grid is None or not meta.get("available") or meta["resolution"] <= 0:
            return [], "地图未就绪"
        height, width = grid.shape
        start = tuple(map(int, _world_to_cells(meta, sx, sy)))
        goal = tuple(map(int, _world_to_cells(meta, gx, gy)))
        if any(not (0 <= x < width and 0 <= y < height) for x, y in (start, goal)):
            return [], "起点或目标超出地图"
        raw = (grid >= 65) | (grid < 0)
        if any(raw[y, x] for x, y in (start, goal)):
            return [], "起点或目标落在墙体或未知区域"
        keepout = np.zeros(grid.shape, dtype=bool)
        if use_keepout and mask is not None and mask_meta.get("available") and mask_meta["resolution"] > 0:
            y, x = np.nonzero(mask >= 65)
            wx, wy = _cells_to_world(mask_meta, x, y)
            cols, rows = _world_to_cells(meta, wx, wy)
            inside = (cols >= 0) & (rows >= 0) & (cols < width) & (rows < height)
            keepout[rows[inside].astype(int), cols[inside].astype(int)] = True
        rad = max(1, int(round(0.20 / meta["resolution"])))
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * rad + 1, 2 * rad + 1))
        has_keepout = bool(keepout.any())
        attempts = (True,) if has_keepout and self._expo_backend else ((True, False) if has_keepout else (False,))
        for apply_keepout in attempts:
            base = raw | keepout if apply_keepout else raw
            if any(base[y, x] for x, y in (start, goal)):
                continue
            inflated = cv2.dilate(base.astype(np.uint8), kernel)
            for point in (start, goal):
                cv2.circle(inflated, point, max(1, rad), 0, -1)
            blocked = (inflated > 0) | base
            path = _astar(blocked, start, goal)
            if path:
                points = [_cells_to_world(meta, x, y) for x, y in _simplify_path(blocked, path, meta["resolution"])]
                points = [[round(float(x), 4), round(float(y), 4)] for x, y in points]
                if [gx, gy] != points[-1]:
                    points.append([gx, gy])
                message = "已回退到未叠加 CAD 禁行区的路径" if has_keepout and not apply_keepout else ""
                return points, message
        return [], "未找到可通行路径"

    def _nav_block_reason_locked(self):
        if self._estop_latched:
            return "急停已锁存"
        if self.relocalizing:
            return "正在重定位"
        if self.route_state["recording"]:
            return "正在采集路线"
        pose_to = float(self.nav_state["cfg"].get("pose_timeout_s", 2.0))
        if not self.pose.get("available") or time.monotonic() - self._last_pose_mono > pose_to:
            age = round(time.monotonic() - self._last_pose_mono, 2) if self._last_pose_mono > 0 else -1
            return f"定位未就绪或位姿超时 ({age}s > {pose_to:.1f}s)"
        return ""

    def _begin_nav_locked(self, path, goal, msg, preview, loop_start=None):
        if self._expo_backend and not preview:
            if (not self.keepout_meta.get("available") or not self.nav_state["cfg"]["use_keepout"]
                    or time.monotonic() - self.last_scan_ts > 1.0 or not self.scan_points):
                self.push_event_log("error", "NAV", "拒绝启动巡航: 实车循迹需要有效禁行区和近期雷达数据")
                return {"ok": False, "error": "实车循迹需要有效禁行区和近期雷达数据"}
        self._reset_nav_pid()
        self._nav_wp_idx = 0
        if loop_start is not None and 0 < loop_start < len(path):
            app_res = _smooth_and_resample_path(path[:loop_start], spacing_m=0.05, closed=False)
            loop_res = _smooth_and_resample_path(path[loop_start:], spacing_m=0.05, closed=True)
            path = app_res + loop_res
            self._loop_start_idx = len(app_res)
        elif loop_start is not None:
            path = _smooth_and_resample_path(path, spacing_m=0.05, closed=True)
            self._loop_start_idx = 0
        else:
            path = _smooth_and_resample_path(path, spacing_m=0.05, closed=False)
            self._loop_start_idx = 0
        self._loop_crossing = False
        self._nav_generation += 1
        self.route_state.update(looping=loop_start is not None and not preview, lap=int(loop_start is not None and not preview))
        if not preview:
            self.uart_mon.periodic_stop()
            mode_cn = "循环巡航" if loop_start is not None else "单程导航"
            r_len = float(self.route_state.get("length_m", 0.0)) if loop_start is not None else 0.0
            extra = f" / {r_len:.2f}m" if r_len > 0 else ""
            self.push_event_log("ok", "NAV", f"开始{mode_cn}: {len(path)} 航点{extra}")
            _r2_cfg = self.nav_state.get("cfg") or {}
            if (
                self._is_route2_active_locked()
                and bool(_r2_cfg.get("r2_special_enabled", True))
                and bool(_r2_cfg.get("r2_start_voice_enabled", True))
            ):
                _r2_delay = max(0.0, float(_r2_cfg.get("r2_start_voice_delay_s", 7.0)))
                if _r2_delay > 0.0:
                    self._r2_start_voice_due_t = time.monotonic() + _r2_delay
                    self._r2_start_voice_done = False
                else:
                    self._r2_start_voice_due_t = 0.0
                    self._r2_start_voice_done = True
                    if hasattr(self, "announcer"):
                        threading.Thread(target=self.announcer.announce, args=("route2_start",), daemon=True).start()
            elif hasattr(self, "announcer"):
                threading.Thread(target=self.announcer.announce, args=("nav_start",), daemon=True).start()
        self.nav_state.update(
            active=not preview, state="PREVIEW" if preview else "NAVIGATING",
            msg=msg or ("路径预览（零速）" if preview else "正在导航"),
            goal=goal, path=path, lookahead=None, vx=0, steer=0, alpha_deg=0.0, front_min_m=None,
            dist_m=round(math.dist((self.pose["x"], self.pose["y"]), goal), 3) if goal else 0.0,
        )
        self.nav_state["path_seq"] += 1
        return self.get_nav_snapshot()

    def _try_plan_cad_road_route(self, sx: float, sy: float, gx: float, gy: float, start_yaw: float | None = None) -> tuple[list | None, str]:
        """Fail-safe circuit-breaker hook to standalone ~/VoxGuard/cad_road_planner.py."""
        try:
            root_str = str(Path(__file__).resolve().parents[1])
            if root_str not in sys.path:
                sys.path.insert(0, root_str)
            import cad_aligner as _cad_al
            import cad_road_planner as _crp
            mid = self._current_tl_map_id()
            al_res = _cad_al.get_alignment(mid)
            al = al_res.get("alignment") if (isinstance(al_res, dict) and al_res.get("exists")) else None
            if not al:
                return None, ""
            pts = _crp.plan_route_map_to_map((sx, sy), (gx, gy), al, start_yaw=start_yaw)
            if isinstance(pts, list) and len(pts) >= 2:
                return pts, "CAD 路网规划"
        except Exception:
            pass
        return None, ""

    def set_nav_goal(self, body):
        try:
            gx, gy = _as_float(body["x"]), _as_float(body["y"])
            if max(abs(gx), abs(gy)) > 1e6:
                raise ValueError("coordinates exceed map limits")
        except (KeyError, TypeError, ValueError, OverflowError):
            return {"ok": False, "error": "需要有效的地图坐标 x、y"}
        preview = body.get("dry_run") is True
        if not preview and body.get("motion_confirmed") is not True:
            return {"ok": False, "error": "需要明确确认场地与车辆安全"}
        if not self._nav_plan_lock.acquire(blocking=False):
            return {"ok": False, "error": "正在规划路径"}
        try:
            with self.lock:
                reason = self._nav_block_reason_locked()
                if reason or self.nav_state["active"] or (self._drive_active and not preview):
                    return {"ok": False, "error": reason or "请先停止当前驾驶"}
                sx, sy, syaw = self.pose["x"], self.pose["y"], self.pose.get("yaw")
                generation, meta = self._nav_generation, self.map_meta
                keepout = self.nav_state["cfg"]["use_keepout"]
            path, msg = self._try_plan_cad_road_route(sx, sy, gx, gy, start_yaw=syaw)
            if not path:
                path, msg = self._plan_astar_path(sx, sy, gx, gy, use_keepout=keepout)
            if not path:
                return {"ok": False, "error": msg}
            with self.lock:
                reason = self._nav_block_reason_locked()
                if (reason or self._nav_generation != generation or self.map_meta is not meta
                        or (self._drive_active and not preview)
                        or math.dist((sx, sy), (self.pose["x"], self.pose["y"])) > 0.15):
                    return {"ok": False, "error": reason or "地图、位姿或导航状态已更新，请重试"}
                return self._begin_nav_locked(path, [gx, gy], msg, preview)
        finally:
            self._nav_plan_lock.release()

    @staticmethod
    def _route_info(points):
        length = round(sum(math.dist(a, b) for a, b in zip(points, points[1:])), 3)
        closed = len(points) >= 4 and math.dist(points[0], points[-1]) <= 1.2
        return {"points": points, "length_m": length, "closed_loop": closed}

    def _route_storage_path(self, map_id: str | None = None) -> Path:
        mid = re.sub(r"[^A-Za-z0-9_.-]+", "_", str(map_id or self._current_tl_map_id())).strip("._") or "default"
        return self._routes_dir / f"{mid}.json"

    def _route_summaries_locked(self) -> list[dict]:
        return [
            {
                "id": str(rt["id"]),
                "name": str(rt["name"]),
                "length_m": float(rt.get("length_m", 0.0)),
                "closed_loop": bool(rt.get("closed_loop", False)),
                "count": len(rt.get("points") or []),
                "saved_at": str(rt.get("saved_at", "")),
            }
            for rt in self._map_routes
        ]

    @staticmethod
    def _sanitize_special_zones(raw_zones) -> list[dict]:
        zones: list[dict] = []
        if not isinstance(raw_zones, list):
            return zones
        seen: set[str] = set()
        for idx, z in enumerate(raw_zones, 1):
            if not isinstance(z, dict):
                continue
            st = z.get("start")
            ed = z.get("end")
            if not isinstance(st, dict) or not isinstance(ed, dict):
                continue
            try:
                sx, sy = _as_float(st.get("x")), _as_float(st.get("y"))
                ex, ey = _as_float(ed.get("x")), _as_float(ed.get("y"))
                sr = round(_clamp(_as_float(st.get("radius_m", 0.35)), 0.10, 1.50), 3)
                er = round(_clamp(_as_float(ed.get("radius_m", 0.40)), 0.10, 1.50), 3)
            except (TypeError, ValueError):
                continue
            zid = str(z.get("id") or f"zone_{idx}").strip()[:32] or f"zone_{idx}"
            while zid in seen:
                idx += 1
                zid = f"zone_{idx}"
            seen.add(zid)
            ztype = str(z.get("type") or "force_left_full").strip()
            if ztype not in ("force_left_full",):
                ztype = "force_left_full"
            zones.append({
                "id": zid,
                "type": ztype,
                "start": {"x": round(sx, 3), "y": round(sy, 3), "radius_m": sr},
                "end": {"x": round(ex, 3), "y": round(ey, 3), "radius_m": er},
            })
        return zones

    def _sync_active_route_locked(self, mid: str) -> None:
        chosen = None
        if self._active_route_id:
            for rt in self._map_routes:
                if rt["id"] == self._active_route_id:
                    chosen = rt
                    break
        if chosen is None and self._map_routes:
            chosen = self._map_routes[0]
            self._active_route_id = chosen["id"]
        self._active_special_zone_id = None
        self._special_zone_cooldown_ids = set()
        self._virtual_obs_map = None
        self._overtake_logged_active = False
        if hasattr(self, "nav_state"):
            self.nav_state["special_zone"] = None
        if chosen is None:
            self._active_route_id = ""
            self.route_state.update(
                recording=False, points=[], length_m=0.0,
                closed_loop=False, looping=False, lap=0, saved_at="",
                map_id=mid, active_route_id="", active_route_name="",
                routes=[], special_zones=[],
            )
        else:
            pts = [[_as_float(x), _as_float(y)] for x, y in chosen.get("points") or []]
            sz = self._sanitize_special_zones(chosen.get("special_zones"))
            chosen["special_zones"] = sz
            self.route_state.update(
                self._route_info(pts),
                recording=False,
                looping=False,
                lap=0,
                saved_at=str(chosen.get("saved_at", "")),
                map_id=mid,
                active_route_id=chosen["id"],
                active_route_name=chosen["name"],
                routes=self._route_summaries_locked(),
                special_zones=deepcopy(sz),
            )
        self._route_cum_s = []
        self._auto_straight_zone = None
        self._overtake_zone_logged = None
        if self.route_state.get("points"):
            self._route_cum_s, self._auto_straight_zone = self._compute_longest_straight_zone(
                self.route_state["points"], looping=bool(self.route_state.get("closed_loop"))
            )
        self.route_state["seq"] += 1

    def reload_routes_for_current_map(self) -> dict:
        with self.lock:
            mid = self._current_tl_map_id()
            self._load_map_routes_locked(mid)
            return self.get_route_snapshot()

    def get_route_for_cad_bind(self, route_id: str = "") -> tuple[dict | None, int | None, str]:
        with self.lock:
            mid = self._current_tl_map_id()
            rid = str(route_id or self._active_route_id or "").strip()
            for idx, rt in enumerate(self._map_routes):
                if (not rid) or str(rt.get("id") or "") == rid:
                    return deepcopy(rt), idx, mid
            return None, None, mid

    def _save_map_routes_locked(self, mid: str) -> None:
        target = self._route_storage_path(mid)
        if not self._map_routes:
            target.unlink(missing_ok=True)
            return
        payload = {
            "map_id": mid,
            "active_route_id": self._active_route_id,
            "routes": self._map_routes,
        }
        tmp_path = None
        try:
            target.parent.mkdir(parents=True, exist_ok=True)
            with tempfile.NamedTemporaryFile(mode="w", dir=target.parent, encoding="utf-8", delete=False) as stream:
                tmp_path = Path(stream.name)
                json.dump(payload, stream, indent=2, ensure_ascii=False)
            tmp_path.replace(target)
        finally:
            if tmp_path is not None and tmp_path.exists():
                tmp_path.unlink(missing_ok=True)

    def _load_saved_route(self, map_id: str | None = None):
        mid = re.sub(r"[^A-Za-z0-9_.-]+", "_", str(map_id or self._current_tl_map_id())).strip("._") or "default"
        rfile = self._route_storage_path(mid)
        src_file = rfile if rfile.is_file() else (
            self._legacy_route_file if (mid == "map_20261222_155110" and self._legacy_route_file.is_file()) else None
        )
        with self.lock:
            self._map_routes = []
            self._active_route_id = ""
            if src_file is not None:
                try:
                    saved = json.loads(src_file.read_text(encoding="utf-8"))
                    if isinstance(saved, dict) and isinstance(saved.get("routes"), list):
                        for idx, rt in enumerate(saved["routes"]):
                            pts = [[_as_float(x), _as_float(y)] for x, y in (rt.get("points") or [])]
                            if len(pts) < 2:
                                continue
                            info = self._route_info(pts)
                            self._map_routes.append({
                                "id": str(rt.get("id") or f"rt_{idx+1}"),
                                "name": str(rt.get("name") or f"路线{idx+1}"),
                                "closed_loop": info["closed_loop"],
                                "length_m": info["length_m"],
                                "saved_at": str(rt.get("saved_at", "")),
                                "points": info["points"],
                                "special_zones": self._sanitize_special_zones(rt.get("special_zones")),
                            })
                        self._active_route_id = str(saved.get("active_route_id") or "")
                    elif isinstance(saved, dict) and isinstance(saved.get("points"), list):
                        pts = [[_as_float(x), _as_float(y)] for x, y in saved["points"]]
                        if len(pts) >= 2:
                            info = self._route_info(pts)
                            self._map_routes.append({
                                "id": "default",
                                "name": "默认路线",
                                "closed_loop": info["closed_loop"],
                                "length_m": info["length_m"],
                                "saved_at": str(saved.get("saved_at", "")),
                                "points": info["points"],
                                "special_zones": self._sanitize_special_zones(saved.get("special_zones")),
                            })
                            self._active_route_id = "default"
                except (OSError, ValueError, TypeError, KeyError, OverflowError) as exc:
                    if hasattr(self, "get_logger"):
                        self.get_logger().warning(f"读取地图({mid})路线失败: {exc}")
            self._sync_active_route_locked(mid)

    def _maybe_record_route_point(self):
        with self.lock:
            if not self.route_state["recording"] or not self.pose.get("available"):
                return
            point = [round(self.pose["x"], 3), round(self.pose["y"], 3)]
            points = self.route_state["points"]
            if not points or math.dist(points[-1], point) >= 0.15:
                if points:
                    self.route_state["length_m"] += math.dist(points[-1], point)
                points.append(point)
                self.route_state["closed_loop"] = len(points) >= 4 and math.dist(points[0], point) <= 1.2
                self.route_state["seq"] += 1

    def get_route_snapshot(self):
        with self.lock:
            return {"ok": True, **deepcopy(self.route_state)}

    def get_route_list(self):
        with self.lock:
            return {
                "ok": True,
                "map_id": str(self.route_state.get("map_id") or self._current_tl_map_id()),
                "active_route_id": self._active_route_id,
                "routes": self._route_summaries_locked(),
            }

    def start_route_record(self):
        with self.lock:
            reason = self._nav_block_reason_locked()
            if reason or self.nav_state["active"]:
                return {"ok": False, "error": reason or "请先取消导航"}
            self._nav_generation += 1
            self.route_state.update(recording=True, points=[], length_m=0.0,
                                    closed_loop=False, lap=0, saved_at="")
            self.route_state["seq"] += 1
            self._maybe_record_route_point()
            return self.get_route_snapshot()

    def stop_route_record(self, body: dict | None = None):
        body = body if isinstance(body, dict) else {}
        with self.lock:
            points = self.route_state["points"]
            if not self.route_state["recording"] or len(points) < 3:
                return {"ok": False, "error": "采集有效路线至少需要 3 个点"}
            smooth = [points[0]]
            for a, b, c in zip(points, points[1:], points[2:]):
                smooth.append([round(0.2 * x + 0.6 * y + 0.2 * z, 3) for x, y, z in zip(a, b, c)])
            smooth.append(points[-1])
            info = self._route_info(smooth)
            mid = self._current_tl_map_id()
            existing_names = {str(r.get("name", "")) for r in self._map_routes}
            req_name = str(body.get("name") or "").strip()[:32]
            if not req_name:
                n = len(self._map_routes) + 1
                while f"路线{n}" in existing_names:
                    n += 1
                req_name = f"路线{n}"
            req_id = str(body.get("route_id") or "").strip()
            if not req_id:
                req_id = f"rt_{int(time.time() * 1000)}"
            existing_zones = []
            for rt in self._map_routes:
                if rt["id"] == req_id:
                    existing_zones = self._sanitize_special_zones(rt.get("special_zones"))
                    break
            new_entry = {
                "id": req_id,
                "name": req_name,
                "closed_loop": info["closed_loop"],
                "length_m": info["length_m"],
                "saved_at": datetime.now(timezone.utc).isoformat(timespec="seconds"),
                "points": info["points"],
                "special_zones": existing_zones,
            }
            replaced = False
            for idx, rt in enumerate(self._map_routes):
                if rt["id"] == req_id:
                    self._map_routes[idx] = new_entry
                    replaced = True
                    break
            if not replaced:
                self._map_routes.append(new_entry)
            self._active_route_id = req_id
            try:
                self._save_map_routes_locked(mid)
            except OSError as exc:
                return {"ok": False, "error": f"保存路线失败: {exc}"}
            self._sync_active_route_locked(mid)
            self.push_event_log("ok", "NAV", f"已保存新路线: {req_name} ({len(info['points'])} 点 / {info['length_m']:.2f}m)")
            return self.get_route_snapshot()

    def select_route(self, body: dict | None = None):
        body = body if isinstance(body, dict) else {}
        rid = str(body.get("route_id") or body.get("id") or "").strip()
        with self.lock:
            if self.nav_state["active"]:
                return {"ok": False, "error": "请先停止当前巡航再切换路线"}
            if self.route_state.get("recording"):
                return {"ok": False, "error": "正在采集路线，请先结束保存"}
            target = next((rt for rt in self._map_routes if rt["id"] == rid), None)
            if target is None:
                return {"ok": False, "error": f"未找到路线: {rid}"}
            mid = self._current_tl_map_id()
            self._active_route_id = rid
            self._sync_active_route_locked(mid)
            try:
                self._save_map_routes_locked(mid)
            except OSError:
                pass
            self.push_event_log("info", "NAV", f"已切换巡航路线: {target['name']} ({len(target['points'])} 点 / {target['length_m']:.2f}m)")
            return self.get_route_snapshot()

    def add_special_zone(self, body: dict | None = None):
        body = body if isinstance(body, dict) else {}
        with self.lock:
            active_rt = None
            for rt in self._map_routes:
                if rt["id"] == self._active_route_id:
                    active_rt = rt
                    break
            if active_rt is None:
                return {"ok": False, "error": "当前地图暂无激活路线，请先采集或选择路线"}
            st = body.get("start") if isinstance(body.get("start"), dict) else {}
            ed = body.get("end") if isinstance(body.get("end"), dict) else {}
            try:
                sx = _as_float(st.get("x", body.get("start_x")))
                sy = _as_float(st.get("y", body.get("start_y")))
                ex = _as_float(ed.get("x", body.get("end_x")))
                ey = _as_float(ed.get("y", body.get("end_y")))
                sr = round(_clamp(_as_float(st.get("radius_m", body.get("start_radius_m", 0.35))), 0.10, 1.50), 3)
                er = round(_clamp(_as_float(ed.get("radius_m", body.get("end_radius_m", 0.40))), 0.10, 1.50), 3)
            except (TypeError, ValueError):
                return {"ok": False, "error": "区间起点或终点坐标无效"}
            if math.hypot(ex - sx, ey - sy) < 0.15:
                return {"ok": False, "error": "起点与终点距离过近（至少 0.15m）"}
            zones = self._sanitize_special_zones(active_rt.get("special_zones"))
            used_ids = {z["id"] for z in zones}
            idx = len(zones) + 1
            while f"zone_{idx}" in used_ids:
                idx += 1
            zid = str(body.get("id") or f"zone_{idx}").strip()[:32] or f"zone_{idx}"
            if zid in used_ids:
                zid = f"zone_{idx}"
            item = {
                "id": zid,
                "type": "force_left_full",
                "start": {"x": round(sx, 3), "y": round(sy, 3), "radius_m": sr},
                "end": {"x": round(ex, 3), "y": round(ey, 3), "radius_m": er},
            }
            zones.append(item)
            active_rt["special_zones"] = zones
            mid = str(self.route_state.get("map_id") or self._current_tl_map_id())
            try:
                self._save_map_routes_locked(mid)
            except OSError as exc:
                return {"ok": False, "error": f"保存区间失败: {exc}"}
            self.route_state["special_zones"] = deepcopy(zones)
            self.route_state["seq"] += 1
            self.push_event_log("info", "NAV", f"新增强制左打满区间 {zid}: ({sx:.2f},{sy:.2f}) -> ({ex:.2f},{ey:.2f})")
            return {"ok": True, "item": item, "special_zones": deepcopy(zones), "route": deepcopy(self.route_state)}

    def delete_special_zone(self, body: dict | None = None):
        body = body if isinstance(body, dict) else {}
        zid = str(body.get("id") or "").strip()
        with self.lock:
            active_rt = None
            for rt in self._map_routes:
                if rt["id"] == self._active_route_id:
                    active_rt = rt
                    break
            if active_rt is None:
                return {"ok": False, "error": "当前无激活路线"}
            zones = self._sanitize_special_zones(active_rt.get("special_zones"))
            if not zones:
                return {"ok": False, "error": "当前路线暂无强制左打满区间"}
            removed = None
            if zid == "last" or not zid:
                removed = zones.pop()
            else:
                kept = []
                for z in zones:
                    if z["id"] == zid and removed is None:
                        removed = z
                    else:
                        kept.append(z)
                zones = kept
            if removed is None:
                return {"ok": False, "error": f"未找到区间: {zid}"}
            active_rt["special_zones"] = zones
            if self._active_special_zone_id == removed["id"]:
                self._active_special_zone_id = None
                self.nav_state["special_zone"] = None
            self._special_zone_cooldown_ids.discard(removed["id"])
            mid = str(self.route_state.get("map_id") or self._current_tl_map_id())
            try:
                self._save_map_routes_locked(mid)
            except OSError as exc:
                return {"ok": False, "error": f"删除区间失败: {exc}"}
            self.route_state["special_zones"] = deepcopy(zones)
            self.route_state["seq"] += 1
            self.push_event_log("info", "NAV", f"已删除强制左打满区间 {removed['id']}")
            return {"ok": True, "removed": removed, "special_zones": deepcopy(zones), "route": deepcopy(self.route_state)}

    def clear_special_zones(self):
        with self.lock:
            active_rt = None
            for rt in self._map_routes:
                if rt["id"] == self._active_route_id:
                    active_rt = rt
                    break
            if active_rt is None:
                return {"ok": False, "error": "当前无激活路线"}
            active_rt["special_zones"] = []
            self._active_special_zone_id = None
            self._special_zone_cooldown_ids = set()
            self._virtual_obs_map = None
            self._overtake_logged_active = False
            self.nav_state["special_zone"] = None
            mid = str(self.route_state.get("map_id") or self._current_tl_map_id())
            try:
                self._save_map_routes_locked(mid)
            except OSError as exc:
                return {"ok": False, "error": f"清空区间失败: {exc}"}
            self.route_state["special_zones"] = []
            self.route_state["seq"] += 1
            self.push_event_log("info", "NAV", "已清空当前路线全部强制左打满区间")
            return {"ok": True, "special_zones": [], "route": deepcopy(self.route_state)}

    def delete_route(self, body: dict | None = None):
        body = body if isinstance(body, dict) else {}
        with self.lock:
            if self.nav_state["active"]:
                return {"ok": False, "error": "请先停止当前巡航再删除路线"}
            rid = str(body.get("route_id") or body.get("id") or self._active_route_id or "").strip()
            mid = self._current_tl_map_id()
            if body.get("all") is True:
                self._map_routes = []
                self._active_route_id = ""
                removed_name = "全部路线"
            else:
                target = next((rt for rt in self._map_routes if rt["id"] == rid), None)
                if target is None:
                    self._sync_active_route_locked(mid)
                    return self.get_route_snapshot()
                removed_name = str(target.get("name", rid))
                self._map_routes = [rt for rt in self._map_routes if rt["id"] != rid]
                if self._active_route_id == rid:
                    self._active_route_id = self._map_routes[0]["id"] if self._map_routes else ""
            try:
                self._save_map_routes_locked(mid)
            except OSError as exc:
                return {"ok": False, "error": f"删除路线失败: {exc}"}
            self._sync_active_route_locked(mid)
            self.push_event_log("info", "NAV", f"已删除路线: {removed_name}")
            return self.get_route_snapshot()

    def clear_route(self):
        return self.delete_route({})

    def start_route_loop(self, body):
        preview = body.get("dry_run") is True
        one_way = body.get("one_way") is True
        if not preview and body.get("motion_confirmed") is not True:
            return {"ok": False, "error": "需要明确确认场地与车辆安全"}
        if not self._nav_plan_lock.acquire(blocking=False):
            return {"ok": False, "error": "正在规划路径"}
        try:
            with self.lock:
                reason = self._nav_block_reason_locked()
                if reason or self.nav_state["active"] or (self._drive_active and not preview):
                    err_m = reason or "请先停止当前驾驶"
                    self.push_event_log("error", "NAV", f"拒绝启动巡航: {err_m}")
                    return {"ok": False, "error": err_m}
                if len(self.route_state["points"]) < 3:
                    self.push_event_log("warn", "NAV", "拒绝启动巡航: 当前地图暂无绑定路线，请先采集")
                    return {"ok": False, "error": "当前地图暂无绑定路线，请先采集"}
                points = deepcopy(self.route_state["points"])
                generation, meta = self._nav_generation, self.map_meta
                keepout = self.nav_state["cfg"]["use_keepout"]
                pose = self.pose["x"], self.pose["y"]
            messages = []
            if (not one_way) and math.dist(points[-1], points[0]) > 0.18:
                back, msg = self._plan_astar_path(*points[-1], *points[0], use_keepout=keepout)
                if not back:
                    return {"ok": False, "error": f"返程规划失败: {msg}"}
                points.extend(back[:-1])
                if msg:
                    messages.append(msg)
            if one_way:
                loop = points
            else:
                index = min(range(len(points)), key=lambda i: math.dist(pose, points[i]))
                loop = points[index:] + points[:index]
            approach = []
            if math.dist(pose, loop[0]) > 0.18:
                approach, msg = self._plan_astar_path(*pose, *loop[0], use_keepout=keepout)
                if not approach:
                    return {"ok": False, "error": f"路线接入失败: {msg}"}
                approach = approach[:-1]
                if msg:
                    messages.append(msg)
            with self.lock:
                reason = self._nav_block_reason_locked()
                if (reason or self._nav_generation != generation or self.map_meta is not meta
                        or (self._drive_active and not preview)
                        or math.dist(pose, (self.pose["x"], self.pose["y"])) > 0.15):
                    return {"ok": False, "error": reason or "地图、位姿或导航状态已更新，请重试"}
                goal_pt = loop[-1] if one_way else None
                lstart = None if one_way else len(approach)
                return self._begin_nav_locked(approach + loop, goal_pt, "；".join(dict.fromkeys(messages)),
                                              preview, loop_start=lstart)
        finally:
            self._nav_plan_lock.release()

    def _is_static_wall_world(self, wx: float, wy: float, cell_pad: int = 2) -> bool:
        grid = getattr(self, "map_raw", None)
        meta = getattr(self, "map_meta", None) or {}
        if grid is None or not meta.get("available") or float(meta.get("resolution", 0.0)) <= 0.0:
            return False
        try:
            col, row = _world_to_cells(meta, wx, wy)
            c, r = int(col), int(row)
            h, w = grid.shape
            r0 = max(0, r - cell_pad)
            r1 = min(h, r + cell_pad + 1)
            c0 = max(0, c - cell_pad)
            c1 = min(w, c + cell_pad + 1)
            if r0 < r1 and c0 < c1:
                return bool((grid[r0:r1, c0:c1] >= 65).any())
        except Exception:
            return False
        return False

    def _is_keepout_blocked_world(self, wx: float, wy: float, margin_m: float = 0.0) -> bool:
        mask = getattr(self, "keepout_raw", None)
        mask_meta = getattr(self, "keepout_meta", None) or {}
        if mask is None or not mask_meta.get("available") or float(mask_meta.get("resolution", 0.0)) <= 0.0:
            return False
        try:
            h, w = mask.shape
            pts = [(wx, wy)]
            if margin_m > 1e-3:
                pts.extend([(wx + margin_m, wy), (wx - margin_m, wy), (wx, wy + margin_m), (wx, wy - margin_m)])
            for px_w, py_w in pts:
                col, row = _world_to_cells(mask_meta, px_w, py_w)
                c, r = int(col), int(row)
                if 0 <= r < h and 0 <= c < w and mask[r, c] >= 65:
                    return True
        except Exception:
            return False
        return False

    def _project_and_lookahead_locked(self, path, x, y, yaw, looping, lateral_offset_m: float = 0.0):
        """Project (x, y) onto nearest path segment, advance index/lap, and interpolate continuous lookahead."""
        n = len(path)
        if n == 0:
            return [x, y], 0.0, yaw
        if n == 1:
            return list(path[0]), math.dist((x, y), path[0]), yaw

        cur = max(0, min(n - 1, self._nav_wp_idx))
        loop_start = max(0, min(n - 1, getattr(self, "_loop_start_idx", 0)))
        loop_len = max(1, n - loop_start)

        cand_segs = []
        if looping:
            win = min(65, loop_len)
            for off in range(-4, win + 1):
                if cur + off < loop_start:
                    if cur < loop_start and cur + off >= 0:
                        i = cur + off
                        nxt = i + 1
                        did_wrap = False
                    else:
                        continue
                elif cur + off < n:
                    i = cur + off
                    nxt = (i + 1) if (i + 1 < n) else loop_start
                    did_wrap = (i + 1 >= n)
                else:
                    i = loop_start + ((cur + off - loop_start) % loop_len)
                    nxt = (i + 1) if (i + 1 < n) else loop_start
                    did_wrap = True
                cand_segs.append((i, nxt, did_wrap))
        else:
            s_i = max(0, cur - 4)
            e_i = min(n - 2, cur + 65)
            for i in range(s_i, e_i + 1):
                cand_segs.append((i, i + 1, False))

        best_d = 1e9
        best_i = cur
        best_proj = (float(path[cur][0]), float(path[cur][1]))
        best_yaw = yaw
        wrapped_best = False

        for i, nxt, did_wrap in cand_segs:
            ax, ay = float(path[i][0]), float(path[i][1])
            bx, by = float(path[nxt][0]), float(path[nxt][1])
            dx, dy = bx - ax, by - ay
            seg_sq = dx * dx + dy * dy
            if seg_sq > 1e-9:
                t = _clamp(((x - ax) * dx + (y - ay) * dy) / seg_sq, 0.0, 1.0)
                px, py = ax + t * dx, ay + t * dy
                syaw = math.atan2(dy, dx)
            else:
                px, py = ax, ay
                syaw = yaw
            d = math.hypot(x - px, y - py)
            if d < best_d - 1e-4:
                best_d = d
                best_i = i
                best_proj = (px, py)
                best_yaw = syaw
                wrapped_best = did_wrap

        if looping and wrapped_best and best_i < cur and cur >= loop_start:
            self.route_state["lap"] += 1
        self._nav_wp_idx = best_i

        nominal = float(self.nav_state["cfg"]["lookahead_m"])
        hdg_err = abs(_angle(best_yaw - yaw))
        remaining = max(0.30, nominal - 0.14 * min(1.0, hdg_err / 1.2))

        px, py = best_proj
        idx = best_i
        nxt = (idx + 1) if (idx + 1 < n) else (loop_start if looping else n - 1)
        seg_rem = math.hypot(float(path[nxt][0]) - px, float(path[nxt][1]) - py)
        if seg_rem >= remaining and seg_rem > 1e-6:
            ratio = remaining / seg_rem
            tx = px + ratio * (float(path[nxt][0]) - px)
            ty = py + ratio * (float(path[nxt][1]) - py)
            if abs(lateral_offset_m) > 1e-4:
                seg_yaw = math.atan2(float(path[nxt][1]) - py, float(path[nxt][0]) - px)
                tx += -math.sin(seg_yaw) * lateral_offset_m
                ty += math.cos(seg_yaw) * lateral_offset_m
                ox = best_proj[0] - math.sin(best_yaw) * lateral_offset_m
                oy = best_proj[1] + math.cos(best_yaw) * lateral_offset_m
                best_d = math.hypot(x - ox, y - oy)
            return [tx, ty], best_d, best_yaw

        remaining -= seg_rem
        idx = nxt
        steps = 0
        while remaining > 1e-4 and steps < n + 2:
            nxt = (idx + 1) if (idx + 1 < n) else (loop_start if looping else -1)
            if nxt < 0:
                return [float(path[-1][0]), float(path[-1][1])], best_d, best_yaw
            ax, ay = float(path[idx][0]), float(path[idx][1])
            bx, by = float(path[nxt][0]), float(path[nxt][1])
            seg_len = math.hypot(bx - ax, by - ay)
            if seg_len >= remaining and seg_len > 1e-6:
                ratio = remaining / seg_len
                tx, ty = ax + ratio * (bx - ax), ay + ratio * (by - ay)
                if abs(lateral_offset_m) > 1e-4:
                    seg_yaw = math.atan2(by - ay, bx - ax)
                    tx += -math.sin(seg_yaw) * lateral_offset_m
                    ty += math.cos(seg_yaw) * lateral_offset_m
                    ox = best_proj[0] - math.sin(best_yaw) * lateral_offset_m
                    oy = best_proj[1] + math.cos(best_yaw) * lateral_offset_m
                    best_d = math.hypot(x - ox, y - oy)
                return [tx, ty], best_d, best_yaw
            remaining -= seg_len
            idx = nxt
            steps += 1
        tx, ty = float(path[idx][0]), float(path[idx][1])
        if abs(lateral_offset_m) > 1e-4:
            tx += -math.sin(best_yaw) * lateral_offset_m
            ty += math.cos(best_yaw) * lateral_offset_m
            ox = best_proj[0] - math.sin(best_yaw) * lateral_offset_m
            oy = best_proj[1] + math.cos(best_yaw) * lateral_offset_m
            best_d = math.hypot(x - ox, y - oy)
        return [tx, ty], best_d, best_yaw

    def _queue_voice_locked(self, key: str) -> None:
        if not hasattr(self, "announcer"):
            return
        if getattr(self, "_defer_voice", False):
            pv = getattr(self, "_pending_voices", None)
            if pv is None:
                self._pending_voices = [key]
            else:
                pv.append(key)
        else:
            self.announcer.announce(key)

    def _flush_pending_voices(self) -> None:
        if not hasattr(self, "announcer"):
            return
        pv = getattr(self, "_pending_voices", None)
        if not pv:
            return
        keys = list(pv)
        pv.clear()
        for k in keys:
            try:
                self.announcer.announce(k)
            except Exception:
                pass

    def _nav_control_tick(self):
        with self.lock:
            if not self.nav_state["active"]:
                return
            self._defer_voice = True
            try:
                self._run_nav_tick_locked(time.monotonic())
            except Exception as exc:
                self.get_logger().error(f"导航控制失败: {exc}")
                self._finish_nav_locked("ERROR", "导航控制异常，已停止")
            finally:
                self._defer_voice = False
        self._flush_pending_voices()

    def _run_nav_tick_locked(self, now):
        reason = self._nav_block_reason_locked()
        if reason:
            self._finish_nav_locked("STOPPED", reason)
            return
        nav = self.nav_state
        cfg, path, goal = nav["cfg"], nav["path"], nav["goal"]
        try:
            c6 = (self.uart_mon.get_snapshot().get("c63a") or {})
            vv = float(c6.get("voltage_v") or 0.0)
            low_v_thr = float(cfg.get("voice_low_battery_v", 11.4))
            if 5.0 < vv < low_v_thr:
                if not getattr(self, "_low_batt_since", 0.0):
                    self._low_batt_since = now
                elif (now - self._low_batt_since) >= 3.0:
                    if not getattr(self, "_low_batt_logged", False):
                        self._low_batt_logged = True
                        self.push_event_log("warn", "SAFETY", f"底盘电量较低: {vv:.2f}V < {low_v_thr:.1f}V")
                    if hasattr(self, "announcer"):
                        self._queue_voice_locked("low_battery")
            else:
                self._low_batt_since = 0.0
                self._low_batt_logged = False
        except Exception:
            pass
        looping = self.route_state["looping"]
        x, y, yaw = (self.pose[k] for k in ("x", "y", "yaw"))
        distance = math.dist((x, y), goal) if goal else 0.0
        nav["dist_m"] = round(distance, 3)
        if not looping and distance <= 0.18:
            self._finish_nav_locked("ARRIVED", "已抵达目标")
            return

        # Route 2 start hold: stay stationary (vx=0, START_WAIT) for r2_start_voice_delay_s, then announce & depart
        if (
            bool(cfg.get("r2_special_enabled", True))
            and bool(cfg.get("r2_start_voice_enabled", True))
            and self._is_route2_active_locked()
            and (not getattr(self, "_r2_start_voice_done", True))
            and float(getattr(self, "_r2_start_voice_due_t", 0.0)) > 0.0
        ):
            _start_remain = float(self._r2_start_voice_due_t) - now
            if _start_remain > 0.0:
                self._behind_frames = 0
                steer_zero = int(cfg.get("steer_center_cmd", -400))
                result = self.uart_mon.send_structured(0, 0, 0, 0, steer_zero)
                if not result.get("ok"):
                    self._finish_nav_locked("UART_ERROR", "串口发送失败，已停止导航")
                    return
                self._drive_active = True
                self._last_drive_mono = now
                nav.update(
                    state="START_WAIT",
                    vx=0,
                    steer=steer_zero,
                    msg=f"路线2启动原地等待 · 剩余 {_start_remain:.1f}s 后播报出发",
                )
                return
            self._r2_start_voice_done = True
            self._r2_start_voice_due_t = 0.0
            self._queue_voice_locked("route2_start")
            self.push_event_log(
                "ok",
                "SPECIAL_POINT",
                f"路线2启动原地等待满 {float(cfg.get('r2_start_voice_delay_s', 7.0)):.1f}s，播报开启自动巡航并出发",
            )
            if nav.get("state") == "START_WAIT":
                nav["state"] = "NAVIGATING"

        scan_timeout_s = float(cfg.get("scan_timeout_s", 1.0))
        obs_stop_dist_m = float(cfg.get("obs_stop_dist_m", cfg.get("stop_dist_m", 0.35)))
        obs_enabled = bool(cfg.get("obs_enabled", True)) and obs_stop_dist_m > 0.0
        obs_min_r = float(cfg.get("obs_min_range_m", 0.06))
        robot_width_m = float(cfg.get("robot_width_m", 0.30))
        lidar_to_front_m = float(cfg.get("lidar_to_front_m", 0.40))
        obs_lat_margin_m = float(cfg.get("obs_lat_margin_m", 0.03))
        obs_ignore_static_wall = bool(cfg.get("obs_ignore_static_wall", True))
        rect_half_w = robot_width_m * 0.5 + obs_lat_margin_m
        obs_min_pts = int(cfg.get("obs_min_points", 3))
        obs_debounce = int(cfg.get("obs_debounce_frames", 3))
        obs_auto_resume = bool(cfg.get("obs_auto_resume", True))
        obs_pause_to = float(cfg.get("obs_pause_timeout_s", 10.0))
        obs_detour_enabled = bool(cfg.get("obs_detour_enabled", True))
        obs_detour_wait_s = float(cfg.get("obs_detour_wait_s", 2.5))
        obs_detour_offset_m = float(cfg.get("obs_detour_offset_m", 0.50))
        obs_detour_vx_scale = float(cfg.get("obs_detour_vx_scale", 0.65))
        obs_detour_clear_s = float(cfg.get("obs_detour_clear_s", 0.5))
        obs_detour_max_dist_m = float(cfg.get("obs_detour_max_dist_m", 2.2))
        use_keepout = bool(cfg.get("use_keepout", True))

        if not hasattr(self, "_detour_active"):
            self._detour_active = False
            self._virtual_obs_map = None
            self._overtake_logged_active = False
            self._detour_side = 0
            self._detour_target_offset_m = 0.0
            self._detour_offset_m = 0.0
            self._detour_clear_since = 0.0
            self._detour_last_ts = 0.0

        front = None
        nearest_pt = None
        hit_count = 0
        wall_ignored_count = 0
        hit_pts = []
        cos_y_w, sin_y_w = math.cos(yaw), math.sin(yaw)
        has_static_map = bool(
            obs_ignore_static_wall
            and getattr(self, "map_raw", None) is not None
            and (getattr(self, "map_meta", None) or {}).get("available")
        )
        scan_age = now - self.last_scan_ts
        if scan_age <= scan_timeout_s:
            for px, py in self.scan_points:
                fx = float(px)
                fy = float(py)
                if fx <= obs_min_r:
                    continue
                front_gap = fx - lidar_to_front_m
                if front_gap <= 0.0:
                    continue
                if abs(fy) > rect_half_w:
                    continue
                if has_static_map and front_gap <= obs_stop_dist_m:
                    bx = fx - 0.10
                    wx = x + cos_y_w * bx - sin_y_w * fy
                    wy = y + sin_y_w * bx + cos_y_w * fy
                    if self._is_static_wall_world(wx, wy, cell_pad=2):
                        wall_ignored_count += 1
                        continue
                if front is None or front_gap < front:
                    front = front_gap
                    nearest_pt = (round(front_gap, 3), round(fy, 3))
                if front_gap <= obs_stop_dist_m:
                    hit_count += 1
                    hit_pts.append((fx, fy))
        nav["front_min_m"] = round(front, 3) if front is not None else None
        if wall_ignored_count >= obs_min_pts and hit_count < obs_min_pts:
            if (now - getattr(self, "_wall_log_mono", 0.0)) >= 5.0:
                self._wall_log_mono = now
                self.push_event_log("info", "OBS", f"忽略静态墙体点 {wall_ignored_count} 个，正常通行")
        # Edge-graze geometric wall heuristic (when no static map matched): all hits in outer strip |py|>robot_width/2 on one side
        if (
            obs_ignore_static_wall
            and (not has_static_map)
            and obs_detour_enabled
            and hit_count >= obs_min_pts
            and (not self._detour_active)
            and all(abs(hy) > robot_width_m * 0.5 for _, hy in hit_pts)
        ):
            all_right = all(hy < 0.0 for _, hy in hit_pts)
            all_left = all(hy > 0.0 for _, hy in hit_pts)
            fx_span = (max(hx for hx, _ in hit_pts) - min(hx for hx, _ in hit_pts)) if len(hit_pts) >= 2 else 0.0
            if (all_right or all_left) and fx_span >= 0.08:
                nudge_side = 1 if all_right else -1
                nudge_off = min(0.30, obs_detour_offset_m)
                opp_pts = sum(
                    1 for px, py in self.scan_points
                    if 0.0 <= float(px) <= (lidar_to_front_m + obs_stop_dist_m + 0.40)
                    and ((0.20 <= float(py) <= 0.20 + nudge_off + 0.20) if nudge_side > 0 else (-(0.20 + nudge_off + 0.20) <= float(py) <= -0.20))
                )
                if opp_pts < obs_min_pts:
                    self._detour_active = True
                    self._detour_side = nudge_side
                    self._detour_target_offset_m = nudge_side * nudge_off
                    self._detour_clear_since = 0.0
                    self._detour_last_ts = now
                    self._detour_travel_m = 0.0
                    self._detour_prev_xy = (x, y)
                    self._detour_returning = False
                    hit_count = 0
                    self._obs_hit_frames = 0
                    side_cn = "左" if nudge_side > 0 else "右"
                    self.push_event_log("info", "DETOUR", f"贴墙避让: 边缘纵向墙面点，向{side_cn}轻微偏移 {self._detour_target_offset_m:+.2f}m")

        if obs_enabled:
            if scan_age > scan_timeout_s:
                self._finish_nav_locked(
                    "OBSTACLE_STOP",
                    f"雷达数据超时 ({scan_age:.2f}s > {scan_timeout_s:.1f}s)",
                    detail={"scan_age_s": round(scan_age, 2), "timeout_s": scan_timeout_s},
                )
                return

            if hit_count >= obs_min_pts:
                self._obs_hit_frames += 1
                self._obs_clear_frames = 0
                if self._detour_active and self._obs_hit_frames >= obs_debounce:
                    self.push_event_log("warn", "OBS", f"绕行途中突发新障碍(净空 {front:.2f}m)，立即刹停")
                    self._detour_active = False
                    self._detour_side = 0
                    self._virtual_obs_map = None
                    self._overtake_logged_active = False
                    self._detour_target_offset_m = 0.0
                    self._detour_clear_since = 0.0
                    self._obs_pause_since = now
                    nav["state"] = "OBSTACLE_PAUSE"
            else:
                self._obs_hit_frames = 0
                if nav["state"] == "OBSTACLE_PAUSE" and (front is None or front > obs_stop_dist_m + 0.15):
                    self._obs_clear_frames += 1
                    if self._obs_clear_frames >= 3:
                        nav["state"] = "NAVIGATING"
                        self.push_event_log("ok", "OBS", "前方障碍物已清空，自动恢复巡航")
                        self._obs_pause_since = 0.0
                        self._obs_clear_frames = 0
                        self._nav_prev_ts = 0.0
                else:
                    self._obs_clear_frames = 0

            if self._obs_hit_frames >= obs_debounce or nav["state"] == "OBSTACLE_PAUSE":
                pt_txt = f"({nearest_pt[0]:.2f},{nearest_pt[1]:.2f})m" if nearest_pt else "--"
                f_txt = f"{front:.2f}m" if front is not None else "--"
                detail = {
                    "front_min_m": round(front, 3) if front is not None else None,
                    "nearest_xy": nearest_pt,
                    "hit_points": hit_count,
                    "streak_frames": self._obs_hit_frames,
                    "obs_stop_dist_m": obs_stop_dist_m,
                    "rect_half_w_m": round(rect_half_w, 3),
                }
                if obs_auto_resume:
                    if not self._obs_pause_since:
                        self._obs_pause_since = now
                        if hasattr(self, "announcer"):
                            self._queue_voice_locked("obs_pause")
                        self._record_stop_event_locked(
                            "OBSTACLE_PAUSE",
                            f"车头前向避障暂停: {f_txt}<={obs_stop_dist_m:.2f}m 点={hit_count} 帧={self._obs_hit_frames} 最近={pt_txt}",
                            detail=detail,
                        )
                        self.push_event_log("warn", "OBS", f"前方障碍物临停: 车头净空 {f_txt} <= {obs_stop_dist_m:.2f}m (点={hit_count})")
                    paused_s = now - self._obs_pause_since

                    entered_detour = False
                    if obs_detour_enabled and paused_s >= 0.6:
                        x_max_side = lidar_to_front_m + obs_stop_dist_m + 0.60
                        y_in = 0.20
                        y_out = 0.20 + obs_detour_offset_m + 0.25
                        left_pts = 0
                        right_pts = 0
                        left_min_y = 9.9
                        right_min_y = 9.9
                        for px, py in self.scan_points:
                            fx, fy = float(px), float(py)
                            if 0.0 <= fx <= x_max_side:
                                if y_in <= fy <= y_out:
                                    left_pts += 1
                                    if fy < left_min_y:
                                        left_min_y = fy
                                elif -y_out <= fy <= -y_in:
                                    right_pts += 1
                                    if -fy < right_min_y:
                                        right_min_y = -fy
                        left_ko = False
                        right_ko = False
                        if use_keepout:
                            cos_y, sin_y = math.cos(yaw), math.sin(yaw)
                            ko_margin = robot_width_m * 0.5
                            for fwd in (0.4, 0.8, 1.2):
                                lx_w = x + cos_y * fwd - sin_y * obs_detour_offset_m
                                ly_w = y + sin_y * fwd + cos_y * obs_detour_offset_m
                                if self._is_keepout_blocked_world(lx_w, ly_w, margin_m=ko_margin):
                                    left_ko = True
                                rx_w = x + cos_y * fwd + sin_y * obs_detour_offset_m
                                ry_w = y + sin_y * fwd - cos_y * obs_detour_offset_m
                                if self._is_keepout_blocked_world(rx_w, ry_w, margin_m=ko_margin):
                                    right_ko = True
                        left_ok = (left_pts < obs_min_pts) and (not left_ko)
                        right_ok = (right_pts < obs_min_pts) and (not right_ko)
                        wall_escape = False
                        chosen = 0
                        target_off_mag = obs_detour_offset_m
                        if paused_s >= obs_detour_wait_s:
                            # Strictly prefer left (opposite lane) to avoid right curb; only try right if left is blocked
                            chosen = 1 if left_ok else (-1 if right_ok else 0)
                        elif (right_pts >= 8 and left_ok) or (left_pts >= 8 and right_ok):
                            # Fast wall-escape: densely walled on one side while opposite side is wide open
                            chosen = 1 if (right_pts >= 8 and left_ok) else -1
                            target_off_mag = min(0.30, obs_detour_offset_m)
                            wall_escape = True
                        if chosen != 0:
                            self._detour_active = True
                            self._detour_side = chosen
                            self._detour_target_offset_m = chosen * target_off_mag
                            self._detour_clear_since = 0.0
                            self._detour_last_ts = now
                            self._detour_travel_m = 0.0
                            self._detour_prev_xy = (x, y)
                            self._detour_returning = False
                            self._obs_hit_frames = 0
                            self._obs_clear_frames = 0
                            self._obs_pause_since = 0.0
                            self._nav_prev_ts = 0.0
                            nav["state"] = "OBSTACLE_DETOUR"
                            side_cn = "左借道" if chosen > 0 else "右借道"
                            if wall_escape:
                                self.push_event_log("info", "DETOUR", f"贴墙避让: 靠墙临停 {paused_s:.1f}s (L={left_pts}/R={right_pts})，向{side_cn}脱离 {self._detour_target_offset_m:+.2f}m")
                            else:
                                self.push_event_log("warn", "DETOUR", f"临停满 {paused_s:.1f}s，切入 OBSTACLE_DETOUR ({side_cn} {self._detour_target_offset_m:+.2f}m)")
                            if hasattr(self, "get_logger"):
                                self.get_logger().info(
                                    f"[OBS] 临停满{paused_s:.1f}s，切入 OBSTACLE_DETOUR ({side_cn} offset={self._detour_target_offset_m:+.2f}m, L={left_pts}/R={right_pts})"
                                )
                            entered_detour = True

                    if not entered_detour:
                        if paused_s >= obs_pause_to:
                            self._finish_nav_locked(
                                "OBSTACLE_STOP",
                                f"避障暂停超时({paused_s:.1f}s>={obs_pause_to:.1f}s): {f_txt} 最近={pt_txt}",
                                detail=detail,
                            )
                            return
                        c_cmd = int(cfg.get("steer_center_cmd", CENTER_CMD))
                        ures = self.uart_mon.send_structured(0, 0, 0, 0, c_cmd)
                        if ures.get("ok"):
                            self._drive_active = False
                            self._last_drive_mono = now
                        else:
                            self._finish_nav_locked("UART_ERROR", "避障暂停串口发送失败，已停止导航")
                            return
                        nav.update(
                            state="OBSTACLE_PAUSE",
                            vx=0,
                            steer=c_cmd,
                            detour_side="",
                            detour_offset_m=round(self._detour_offset_m, 3),
                            msg=f"暂停避障 ({f_txt}, {paused_s:.1f}/{obs_pause_to:.0f}s) · 清空自动恢复",
                        )
                        return
                else:
                    self._finish_nav_locked(
                        "OBSTACLE_STOP",
                        f"车头前方障碍物 {f_txt} <= {obs_stop_dist_m:.2f}m (点={hit_count}, 帧={self._obs_hit_frames}, 最近={pt_txt})",
                        detail=detail,
                    )
                    return

            # Green-tagged lead vehicle RGB-D overtake injection (lower priority than real LiDAR stop / red light / E-stop)
            overtake_en = bool(cfg.get("overtake_enabled", True))
            in_ov_zone, cur_s_m, eff_zone = self.is_in_overtake_zone_locked(x, y)
            self._in_overtake_zone = in_ov_zone
            if overtake_en and eff_zone is not None and cur_s_m is not None:
                prev_zl = getattr(self, "_overtake_zone_logged", None)
                if in_ov_zone and prev_zl is not True:
                    self._overtake_zone_logged = True
                    self.push_event_log("info", "OVERTAKE", f"进入大直道超车区 (s={cur_s_m:.2f}m, 区间=[{eff_zone[0]:.1f}..{eff_zone[1]:.1f}m])")
                elif (not in_ov_zone) and prev_zl is True:
                    self._overtake_zone_logged = False
                    self.push_event_log("info", "OVERTAKE", f"离开大直道超车区 (s={cur_s_m:.2f}m)，暂停超车检测")
            if overtake_en and in_ov_zone and obs_detour_enabled and (not self._detour_active):
                gdet = getattr(self, "_green_car_det", None) or {}
                g_fresh = (now - float(gdet.get("ts", 0.0))) <= 1.2
                g_dist = gdet.get("dist_m")
                ov_trig = float(cfg.get("overtake_trigger_dist_m", 1.45))
                if g_fresh and bool(gdet.get("detected")) and g_dist is not None and float(g_dist) <= ov_trig:
                    g_dx = float(gdet.get("dx_m") if gdet.get("dx_m") is not None else g_dist)
                    g_dy = float(gdet.get("dy_m") or 0.0)
                    cos_y, sin_y = math.cos(yaw), math.sin(yaw)
                    wx = x + g_dx * cos_y - g_dy * sin_y
                    wy = y + g_dx * sin_y + g_dy * cos_y
                    # Extra +0.25m left clearance for full-car overtake (0.50 -> 0.75m, capped at 0.90m)
                    ov_extra = float(cfg.get("overtake_extra_offset_m", 0.25))
                    ov_target_off = min(1.10, obs_detour_offset_m + ov_extra)
                    left_pts = 0
                    for px, py in self.scan_points:
                        fx_l, fy_l = float(px), float(py)
                        if not (0.0 <= fx_l <= (lidar_to_front_m + obs_stop_dist_m + 0.60) and (0.20 <= fy_l <= (0.20 + ov_target_off + 0.20))):
                            continue
                        # Ignore lead-car own body neighborhood (already represented by virtual obstacle)
                        if math.hypot(fx_l - g_dx, fy_l - g_dy) <= 0.45:
                            continue
                        # Ignore known static map walls in left corridor
                        if obs_ignore_static_wall and has_static_map:
                            pwx = x + cos_y * (fx_l - 0.10) - sin_y * fy_l
                            pwy = y + sin_y * (fx_l - 0.10) + cos_y * fy_l
                            if self._is_static_wall_world(pwx, pwy, cell_pad=2):
                                continue
                        left_pts += 1
                    left_ko = False
                    if use_keepout and self.keepout_meta.get("available"):
                        ko_margin = robot_width_m * 0.5
                        for fwd in (0.40, 0.80, 1.20):
                            lx_w = x + cos_y * fwd - sin_y * ov_target_off
                            ly_w = y + sin_y * fwd + cos_y * ov_target_off
                            if self._is_keepout_blocked_world(lx_w, ly_w, margin_m=ko_margin):
                                left_ko = True
                                break
                    if left_pts < obs_min_pts and (not left_ko):
                        self._virtual_obs_map = {
                            "x": round(wx, 3), "y": round(wy, 3),
                            "dist_m": round(float(g_dist), 2), "lat_m": round(g_dy, 2),
                            "target_off_m": round(ov_target_off, 2),
                            "phase": "cut_out",
                            "hold_dist_m": 0.0,
                            "hold_since": 0.0,
                            "ts": now,
                        }
                        self._detour_active = True
                        self._detour_side = 1
                        self._detour_target_offset_m = ov_target_off
                        self._detour_clear_since = 0.0
                        self._detour_last_ts = now
                        self._detour_travel_m = 0.0
                        self._detour_prev_xy = (x, y)
                        self._detour_returning = False
                        if not getattr(self, "_overtake_logged_active", False):
                            self._overtake_logged_active = True
                            self.push_event_log(
                                "warn",
                                "OVERTAKE",
                                f"发现绿色前车 dist={float(g_dist):.2f}m, lat={g_dy:+.2f}m，注入虚拟障碍物 ({wx:.2f},{wy:.2f}) 左借道超车",
                            )
                            if bool(cfg.get("overtake_voice_enabled", True)):
                                self._queue_voice_locked("overtake_cut_out")
                    else:
                        last_blk_ts = float(getattr(self, "_ov_blk_log_ts", 0.0))
                        if (now - last_blk_ts) >= 5.0:
                            self._ov_blk_log_ts = now
                            ko_s = ", keepout受阻" if left_ko else ""
                            self.push_event_log(
                                "warn",
                                "OVERTAKE",
                                f"发现前车 dist={float(g_dist):.2f}m 但左侧走廊受阻 (动态点数={left_pts}{ko_s})，暂不超车",
                            )
                            if bool(cfg.get("overtake_voice_enabled", True)):
                                self._queue_voice_locked("overtake_blocked")

            if self._detour_active or abs(self._detour_offset_m) > 1e-3:
                dt_d = _clamp(now - self._detour_last_ts, 0.02, 0.30) if self._detour_last_ts else 0.10
                self._detour_last_ts = now
                if self._detour_active:
                    prev_xy = getattr(self, "_detour_prev_xy", None)
                    step_travel = math.hypot(x - prev_xy[0], y - prev_xy[1]) if prev_xy is not None else 0.0
                    self._detour_travel_m = getattr(self, "_detour_travel_m", 0.0) + step_travel
                    self._detour_prev_xy = (x, y)

                    # Narrowed original-lane forward check (avoids side/rear old obstacle & curb graze)
                    orig_x_max = lidar_to_front_m + obs_stop_dist_m + 0.25
                    orig_y_center = -self._detour_offset_m
                    clear_half_w = max(0.14, rect_half_w - 0.06)
                    orig_hits = 0
                    for px, py in self.scan_points:
                        fx, fy = float(px), float(py)
                        if 0.25 <= fx <= orig_x_max and abs(fy - orig_y_center) <= clear_half_w:
                            orig_hits += 1
                    v_obs = getattr(self, "_virtual_obs_map", None)
                    ov_block_clear = False
                    if v_obs is not None:
                        v_fx = (float(v_obs["x"]) - x) * math.cos(yaw) + (float(v_obs["y"]) - y) * math.sin(yaw)
                        ov_hold_dist = float(cfg.get("overtake_hold_dist_m", 0.80))
                        ov_hold_max_s = float(cfg.get("overtake_hold_max_s", 3.0))
                        v_phase = str(v_obs.get("phase") or "cut_out")
                        t_off = float(v_obs.get("target_off_m") or max(obs_detour_offset_m, 0.50))
                        if v_phase == "cut_out":
                            ov_block_clear = True
                            if abs(self._detour_offset_m) >= 0.85 * t_off:
                                v_obs["phase"] = "hold"
                                v_obs["hold_since"] = now
                                v_obs["hold_dist_m"] = 0.0
                                self.push_event_log(
                                    "info",
                                    "OVERTAKE",
                                    f"进入相邻车道直行保持 (target_off={t_off:+.2f}m, cur_off={self._detour_offset_m:+.2f}m, 目标直行 {ov_hold_dist:.2f}m · 无时间兜底)",
                                )
                                if bool(cfg.get("overtake_voice_enabled", True)):
                                    self._queue_voice_locked("overtake_hold")
                        elif v_phase == "hold":
                            # Strictly distance-based hold (no time fallback!): accumulate real travel in adjacent lane
                            v_obs["hold_dist_m"] = float(v_obs.get("hold_dist_m", 0.0)) + step_travel
                            hold_elapsed = now - float(v_obs.get("hold_since") or now)
                            hold_done = float(v_obs.get("hold_dist_m", 0.0)) >= ov_hold_dist
                            if hold_done and orig_hits < obs_min_pts:
                                v_obs["phase"] = "return"
                                self._detour_target_offset_m = 0.0
                                self._detour_returning = True
                                hd_done = float(v_obs.get('hold_dist_m', 0.0))
                                cte_now = float(nav.get('cte_cm', 0.0)) / 100.0
                                self.push_event_log(
                                    "ok",
                                    "OVERTAKE",
                                    f"相邻车道保持完成 (target_off={t_off:+.2f}m, hold_dist={hd_done:.2f}m, {hold_elapsed:.1f}s, cte={cte_now:.2f}m)，开始平滑回正",
                                )
                                if bool(cfg.get("overtake_voice_enabled", True)):
                                    self._queue_voice_locked("overtake_return")
                            else:
                                ov_block_clear = True
                        else:
                            # phase == "return": let ramp return smoothly to 0
                            ov_block_clear = True
                    if (not ov_block_clear) and orig_hits < obs_min_pts and abs(self._detour_offset_m) >= 0.5 * obs_detour_offset_m:
                        if self._detour_clear_since == 0.0:
                            self._detour_clear_since = now
                        elif (not getattr(self, "_detour_returning", False)) and (now - self._detour_clear_since) >= obs_detour_clear_s:
                            self._detour_target_offset_m = 0.0
                            self._detour_returning = True
                            self.push_event_log(
                                "info",
                                "DETOUR",
                                f"触发回轨 [clear]: 原车道清空 {obs_detour_clear_s:.1f}s (已绕行 {self._detour_travel_m:.2f}m)",
                            )
                    else:
                        self._detour_clear_since = 0.0

                    # Max detour distance forced return (applies to non-overtake obstacle detour; 3-stage overtake returns strictly by hold_dist_m)
                    if (
                        v_obs is None
                        and (not getattr(self, "_detour_returning", False))
                        and getattr(self, "_detour_travel_m", 0.0) >= obs_detour_max_dist_m
                        and (front is None or front > obs_stop_dist_m)
                    ):
                        self._detour_target_offset_m = 0.0
                        self._detour_returning = True
                        self.push_event_log(
                            "warn",
                            "DETOUR",
                            f"触发回轨 [max_dist]: 已绕行 {self._detour_travel_m:.2f}m >= {obs_detour_max_dist_m:.1f}m，强制平滑回正",
                        )

                # Asymmetric ramp rate: smooth 0.40 m/s cut-out, faster 0.55 m/s return to lane
                ramp_rate = 0.55 if abs(self._detour_target_offset_m) < abs(self._detour_offset_m) else 0.40
                if abs(self._detour_target_offset_m) > 1e-3 and getattr(self, "_virtual_obs_map", None) is not None:
                    ramp_rate = max(ramp_rate, 0.85)
                max_step = ramp_rate * dt_d
                diff = self._detour_target_offset_m - self._detour_offset_m
                if abs(diff) <= max_step:
                    self._detour_offset_m = self._detour_target_offset_m
                else:
                    self._detour_offset_m += max_step if diff > 0 else -max_step

                if abs(self._detour_target_offset_m) < 1e-4 and abs(self._detour_offset_m) <= 0.01:
                    self._detour_offset_m = 0.0
                    self._detour_active = False
                    self._virtual_obs_map = None
                    self._overtake_logged_active = False
                    self._detour_side = 0
                    self._detour_clear_since = 0.0
                    self._detour_travel_m = 0.0
                    self._detour_prev_xy = None
                    self._detour_returning = False
                    if nav["state"] == "OBSTACLE_DETOUR":
                        nav["state"] = "NAVIGATING"
                        self.push_event_log("ok", "DETOUR", "障碍已绕过，平滑回轨恢复巡航")
                        if hasattr(self, "get_logger"):
                            self.get_logger().info("[OBS] 绕行完成，已平滑回轨恢复 NAVIGATING")
                else:
                    nav["state"] = "OBSTACLE_DETOUR"
            nav["detour_side"] = "LEFT" if self._detour_side > 0 else ("RIGHT" if self._detour_side < 0 else "")
            nav["detour_offset_m"] = round(self._detour_offset_m, 3)

        # === Traffic light intersection gating (strictly AFTER radar obstacle avoidance) ===
        tl_approach_slow = False
        tl_enabled = bool(cfg.get("tl_enabled", True))
        det_snap = getattr(self, "_tl_det", {}) or {}
        tl_timeout_s = float(cfg.get("tl_timeout_s", 2.0))
        det_ts = float(det_snap.get("ts", 0.0))
        det_fresh = (time.time() - det_ts) <= tl_timeout_s if det_ts > 0 else False
        det_light = str(det_snap.get("state", "NONE")) if det_fresh else "NONE"
        tl_st = nav.setdefault("tl_state", {})
        tl_st.update(
            light=det_light,
            raw_light=str(det_snap.get("raw_state", "NONE")) if det_fresh else "NONE",
            fresh=det_fresh,
            area=int(det_snap.get("area", 0)),
            action="IDLE",
            intent="",
            tl_name="",
            along_m=None,
        )
        # Re-arm cleared traffic lights once robot has moved >1.5m away (supports looping routes)
        if (self._tl_cleared_ids or getattr(self, "_tl_right_announced_ids", None)) and self._tl_items:
            by_id = {str(it.get("id")): it for it in self._tl_items}
            for cid in list(self._tl_cleared_ids):
                it = by_id.get(cid)
                if it is None or math.hypot(x - float(it["x"]), y - float(it["y"])) > 1.50:
                    self._tl_cleared_ids.discard(cid)
            for rid in list(getattr(self, "_tl_right_announced_ids", set())):
                it = by_id.get(rid)
                if it is None or math.hypot(x - float(it["x"]), y - float(it["y"])) > 1.50:
                    self._tl_right_announced_ids.discard(rid)

        if tl_enabled and self._tl_items:
            match = evaluate_traffic_light_corridor(
                x, y, yaw, self._tl_items,
                default_trigger_dist_m=float(cfg.get("tl_trigger_dist_m", 1.20)),
                default_lane_half_width_m=float(cfg.get("tl_stopline_half_width_m", 0.80)),
                default_yaw_tol_deg=float(cfg.get("tl_yaw_tol_deg", 55.0)),
                robot_width_m=float(cfg.get("robot_width_m", 0.30)),
                lidar_to_front_m=float(cfg.get("lidar_to_front_m", 0.40)),
            )
            if match is not None:
                tl_item = match["tl"]
                tl_id = str(tl_item.get("id", ""))
                tl_name = str(tl_item.get("name", "路口"))
                along_before = float(match["along_before_m"])
                tl_stop_d = float(tl_item.get("stop_dist_m", cfg.get("tl_stop_dist_m", 0.25)))
                intent, delta_deg = classify_intersection_turn(
                    path,
                    float(tl_item["x"]),
                    float(tl_item["y"]),
                    float(tl_item["approach_yaw"]),
                    turn_deg=float(cfg.get("tl_turn_deg", 35.0)),
                    looping=looping,
                )
                intent_cn = {"RIGHT_TURN": "右转", "LEFT_TURN": "左转", "STRAIGHT": "直行"}.get(intent, "直行")
                tl_st.update(intent=intent, tl_name=tl_name, along_m=round(along_before, 2), delta_deg=delta_deg)

                if intent == "RIGHT_TURN":
                    # Right turn is exempt from traffic light!
                    tl_st["action"] = "RIGHT_EXEMPT"
                    if tl_id not in getattr(self, "_tl_right_announced_ids", set()):
                        self._tl_right_announced_ids.add(tl_id)
                        self.push_event_log("info", "TL", f"右转豁免通行: {tl_name} (转角 {delta_deg:+.0f}°)")
                        if hasattr(self, "announcer"):
                            self._queue_voice_locked("tl_right_exempt")
                    if nav["state"] == "TRAFFIC_LIGHT_WAIT":
                        nav["state"] = "NAVIGATING"
                        self._tl_wait_logged_id = None
                        self._nav_prev_ts = 0.0
                        if hasattr(self, "get_logger"):
                            self.get_logger().info(f"[TL] 右转豁免恢复通行: {tl_name} (delta={delta_deg:.1f}°)")
                elif tl_id in self._tl_cleared_ids:
                    tl_st["action"] = "CLEARED"
                else:
                    # Yellow light never triggers slow/stop (only RED stops, GREEN goes)
                    is_red = det_fresh and (det_light == "RED")
                    is_green = det_fresh and (det_light == "GREEN")
                    det_src = str(det_snap.get("source", "color"))
                    if is_green:
                        was_waiting = (nav["state"] == "TRAFFIC_LIGHT_WAIT")
                        self._tl_cleared_ids.add(tl_id)
                        self._tl_wait_logged_id = None
                        tl_st["action"] = "GREEN_GO"
                        if hasattr(self, "announcer"):
                            self._queue_voice_locked("tl_green_go")
                        if was_waiting:
                            nav["state"] = "NAVIGATING"
                            # Reset PID derivative/integral clock after long red-light stop
                            self._nav_prev_ts = 0.0
                            self._nav_int = 0.0
                            self.push_event_log("ok", "TL", f"绿灯放行恢复起步: {tl_name}({intent_cn}) 车头距线={along_before:.2f}m [{det_src}]")
                            if hasattr(self, "get_logger"):
                                self.get_logger().info(
                                    f"[TL] 绿灯放行恢复起步: {tl_name}({intent_cn}) source={det_src} 车头距线={along_before:.2f}m"
                                )
                        else:
                            self.push_event_log("ok", "TL", f"绿灯直接通行: {tl_name}({intent_cn}) 车头距线={along_before:.2f}m [{det_src}]")
                            if hasattr(self, "get_logger"):
                                self.get_logger().info(
                                    f"[TL] 绿灯直接通行: {tl_name}({intent_cn}) source={det_src} 车头距线={along_before:.2f}m"
                                )
                    elif is_red:
                        if along_before <= tl_stop_d or nav["state"] == "TRAFFIC_LIGHT_WAIT":
                            tl_st["action"] = "RED_WAIT"
                            if self._tl_wait_logged_id != tl_id:
                                self._tl_wait_logged_id = tl_id
                                if hasattr(self, "announcer"):
                                    self._queue_voice_locked("tl_red_wait")
                                self._record_stop_event_locked(
                                    "TRAFFIC_LIGHT_WAIT",
                                    f"红绿灯停车({tl_name}·{intent_cn}): {det_light} 车头距停止线 {along_before:.2f}m",
                                    detail={"tl_id": tl_id, "tl_name": tl_name, "intent": intent, "light": det_light, "along_m": round(along_before, 2), "source": det_src},
                                )
                                self.push_event_log("warn", "TL", f"红灯停车等待: {tl_name}({intent_cn}) 车头距线={along_before:.2f}m [{det_src}]")
                                if hasattr(self, "get_logger"):
                                    self.get_logger().info(
                                        f"[TL] 进入红灯等待: {tl_name}({intent_cn}) source={det_src} 车头距线={along_before:.2f}m"
                                    )
                            c_cmd = int(cfg.get("steer_center_cmd", CENTER_CMD))
                            ures = self.uart_mon.send_structured(0, 0, 0, 0, c_cmd)
                            if ures.get("ok"):
                                # Intentionally stopped at zero speed: clear _drive_active so deadman watchdog won't cancel nav!
                                self._drive_active = False
                                self._last_drive_mono = now
                            else:
                                self._finish_nav_locked("UART_ERROR", "红灯等待串口发送失败，已停止导航")
                                return
                            nav.update(
                                state="TRAFFIC_LIGHT_WAIT",
                                vx=0,
                                steer=c_cmd,
                                msg=f"🚦 {tl_name}({intent_cn}) 红灯等待中 · 车头距停止线 {along_before:.2f}m · 等待变绿",
                            )
                            return
                        else:
                            tl_st["action"] = "RED_APPROACH"
                            tl_approach_slow = True
                    else:
                        if nav["state"] == "TRAFFIC_LIGHT_WAIT":
                            tl_st["action"] = "RED_WAIT"
                            c_cmd = int(cfg.get("steer_center_cmd", CENTER_CMD))
                            ures = self.uart_mon.send_structured(0, 0, 0, 0, c_cmd)
                            if ures.get("ok"):
                                self._drive_active = False
                                self._last_drive_mono = now
                            else:
                                self._finish_nav_locked("UART_ERROR", "红灯等待串口发送失败，已停止导航")
                                return
                            nav.update(
                                state="TRAFFIC_LIGHT_WAIT",
                                vx=0,
                                steer=c_cmd,
                                msg=f"🚦 {tl_name}({intent_cn}) 等待绿灯确认 (当前:{det_light})",
                            )
                            return
                        tl_st["action"] = "WATCHING"
            else:
                if nav["state"] == "TRAFFIC_LIGHT_WAIT":
                    nav["state"] = "NAVIGATING"
                    self._tl_wait_logged_id = None

        # Route 2 special waypoints: (1) overtake voice + brief pause (default 2s), (2) return-only station stop (default 10s)
        if bool(cfg.get("r2_special_enabled", True)) and self._is_route2_active_locked():
            r2_ov_s = float(cfg.get("r2_overtake_voice_s_m", 0.0))
            r2_ov_wait_s = float(cfg.get("r2_overtake_wait_s", 2.0))
            r2_stop_s = float(cfg.get("r2_stop_s_m", 0.0))
            r2_wait_s = float(cfg.get("r2_stop_wait_s", 10.0))
            if (
                r2_ov_s > 0.0
                or r2_stop_s > 0.0
                or float(getattr(self, "_r2_ov_stop_until", 0.0)) > 0.0
                or float(getattr(self, "_r2_stop_until", 0.0)) > 0.0
            ):
                s_now, total_s_r2 = self._project_pose_to_saved_route_s_locked(x, y)

                cur_lap = int(self.route_state.get("lap", 0))
                last_lap = getattr(self, "_r2_last_lap", None)
                if last_lap is None:
                    self._r2_last_lap = cur_lap
                elif cur_lap != last_lap:
                    self._r2_last_lap = cur_lap
                    self._r2_overtake_voice_done = False
                    self._r2_stop_done = False

                # Special point 1: fixed-arc overtake voice announcement + brief stop (default 2s)
                ov_stop_until = float(getattr(self, "_r2_ov_stop_until", 0.0))
                if ov_stop_until > 0.0:
                    ov_remain = ov_stop_until - now
                    if ov_remain > 0.0:
                        self._behind_frames = 0
                        steer_zero = int(cfg.get("steer_center_cmd", -400))
                        result = self.uart_mon.send_structured(0, 0, 0, 0, steer_zero)
                        if not result.get("ok"):
                            self._finish_nav_locked("UART_ERROR", "串口发送失败，已停止导航")
                            return
                        self._drive_active = True
                        self._last_drive_mono = now
                        s_disp = f"{s_now:.2f}" if s_now is not None else "--"
                        nav.update(
                            state="STATION_STOP",
                            vx=0,
                            steer=steer_zero,
                            msg=f"路线2超车播报停顿 · 剩余 {ov_remain:.1f}s (s={s_disp}m)",
                        )
                        return
                    else:
                        self._r2_ov_stop_until = 0.0
                        if nav.get("state") == "STATION_STOP":
                            nav["state"] = "NAVIGATING"
                elif s_now is not None and r2_ov_s > 0.0 and (not getattr(self, "_r2_overtake_voice_done", False)):
                    ds_ov = self._route_s_diff(s_now, r2_ov_s, total_s_r2, looping)
                    if ds_ov <= 0.35:
                        self._r2_overtake_voice_done = True
                        self._queue_voice_locked("overtake_cut_out")
                        self.push_event_log(
                            "info",
                            "SPECIAL_POINT",
                            f"路线2定点超车播报触发 (s={s_now:.2f}m, 坐标=({x:.2f},{y:.2f}))，停顿 {r2_ov_wait_s:.1f}s 后继续",
                        )
                        if r2_ov_wait_s > 0.0:
                            self._r2_ov_stop_until = now + r2_ov_wait_s
                            self._behind_frames = 0
                            steer_zero = int(cfg.get("steer_center_cmd", -400))
                            result = self.uart_mon.send_structured(0, 0, 0, 0, steer_zero)
                            if not result.get("ok"):
                                self._finish_nav_locked("UART_ERROR", "串口发送失败，已停止导航")
                                return
                            self._drive_active = True
                            self._last_drive_mono = now
                            nav.update(
                                state="STATION_STOP",
                                vx=0,
                                steer=steer_zero,
                                msg=f"路线2超车播报停顿 · 剩余 {r2_ov_wait_s:.1f}s (s={s_now:.2f}m)",
                            )
                            return

                # Special point 2: return-only station stop (must leave >= 3.0m first to arm, never stops on departure)
                stop_until = float(getattr(self, "_r2_stop_until", 0.0))
                if stop_until > 0.0:
                    remain_s = stop_until - now
                    if remain_s > 0.0:
                        self._behind_frames = 0
                        steer_zero = int(cfg.get("steer_center_cmd", -400))
                        result = self.uart_mon.send_structured(0, 0, 0, 0, steer_zero)
                        if not result.get("ok"):
                            self._finish_nav_locked("UART_ERROR", "串口发送失败，已停止导航")
                            return
                        self._drive_active = True
                        self._last_drive_mono = now
                        s_disp = f"{s_now:.2f}" if s_now is not None else "--"
                        nav.update(
                            state="STATION_STOP",
                            vx=0,
                            steer=steer_zero,
                            msg=f"路线2站点停车等待 · 剩余 {remain_s:.1f}s (s={s_disp}m)",
                        )
                        return
                    else:
                        self._r2_stop_until = 0.0
                        self._r2_stop_done = True
                        self._r2_stop_armed = False
                        self._queue_voice_locked("route2_resume")
                        s_disp = f"{s_now:.2f}" if s_now is not None else "--"
                        self.push_event_log(
                            "ok",
                            "SPECIAL_POINT",
                            f"路线2站点停车满 {r2_wait_s:.1f}s，开启自动巡航继续出发 (s={s_disp}m)",
                        )
                        if nav.get("state") == "STATION_STOP":
                            nav["state"] = "NAVIGATING"
                elif s_now is not None and r2_stop_s > 0.0:
                    ds_st = self._route_s_diff(s_now, r2_stop_s, total_s_r2, looping)
                    if (not getattr(self, "_r2_stop_armed", False)) and ds_st >= 3.0:
                        self._r2_stop_armed = True
                    if getattr(self, "_r2_stop_armed", False) and (not getattr(self, "_r2_stop_done", False)) and ds_st <= 0.35:
                        self._r2_stop_until = now + r2_wait_s
                        self._behind_frames = 0
                        self._queue_voice_locked("route2_arrived")
                        self.push_event_log(
                            "warn",
                            "SPECIAL_POINT",
                            f"路线2返程到达停车点 (s={s_now:.2f}m, 坐标=({x:.2f},{y:.2f}))，停车等待 {r2_wait_s:.1f}s",
                        )
                        steer_zero = int(cfg.get("steer_center_cmd", -400))
                        result = self.uart_mon.send_structured(0, 0, 0, 0, steer_zero)
                        if not result.get("ok"):
                            self._finish_nav_locked("UART_ERROR", "串口发送失败，已停止导航")
                            return
                        self._drive_active = True
                        self._last_drive_mono = now
                        nav.update(
                            state="STATION_STOP",
                            vx=0,
                            steer=steer_zero,
                            msg=f"路线2站点停车等待 · 剩余 {r2_wait_s:.1f}s (s={s_now:.2f}m)",
                        )
                        return

        # Special zone check: force_left_full (runs AFTER safety/obstacle/traffic-light gates)
        special_zones = self.route_state.get("special_zones") or []
        if special_zones:
            cd_ids = getattr(self, "_special_zone_cooldown_ids", set())
            if cd_ids:
                for z in special_zones:
                    zid = z.get("id")
                    if zid in cd_ids:
                        zs = z.get("start") or {}
                        if math.hypot(x - float(zs.get("x", 0.0)), y - float(zs.get("y", 0.0))) > float(zs.get("radius_m", 0.35)) + 0.30:
                            cd_ids.discard(zid)
            active_zid = getattr(self, "_active_special_zone_id", None)
            active_zone = None
            if active_zid:
                for z in special_zones:
                    if z.get("id") == active_zid:
                        active_zone = z
                        break
                if active_zone is None:
                    self._active_special_zone_id = None
                    nav["special_zone"] = None
            if active_zone is None:
                for z in special_zones:
                    zid = z.get("id")
                    if zid in cd_ids or z.get("type", "force_left_full") != "force_left_full":
                        continue
                    zs = z.get("start") or {}
                    if math.hypot(x - float(zs.get("x", 0.0)), y - float(zs.get("y", 0.0))) <= float(zs.get("radius_m", 0.35)):
                        active_zone = z
                        self._active_special_zone_id = zid
                        self._active_special_zone_since = now
                        self.push_event_log("warn", "NAV", f"进入强制左打满区间 {zid} (起点触发，锁定满左舵)")
                        break
            if active_zone is not None:
                ze = active_zone.get("end") or {}
                end_dist = math.hypot(x - float(ze.get("x", 0.0)), y - float(ze.get("y", 0.0)))
                end_rad = float(ze.get("radius_m", 0.40))
                if end_dist <= end_rad:
                    zid = active_zone.get("id")
                    self._active_special_zone_id = None
                    self._special_zone_cooldown_ids.add(zid)
                    nav["special_zone"] = None
                    # Re-anchor waypoint index to nearest point on path so Pure Pursuit resumes smoothly
                    if path:
                        best_idx = min(range(len(path)), key=lambda i: math.hypot(float(path[i][0]) - x, float(path[i][1]) - y))
                        self._nav_wp_idx = best_idx
                    self._behind_frames = 0
                    self.push_event_log("ok", "NAV", f"到达恢复点，退出强制左打满区间 {zid}，恢复正常循迹")
                else:
                    zid = active_zone.get("id")
                    self._behind_frames = 0
                    steer = int(LEFT_LIMIT_CMD)
                    self._nav_prev_steer = -1500
                    turn_vx = int(cfg.get("turn_vx", 175))
                    base_vx = min(turn_vx, int(cfg["max_vx"]))
                    if tl_approach_slow:
                        base_vx = min(base_vx, round(cfg["max_vx"] * 0.70))
                    vx = int(_clamp(base_vx, 150, cfg["max_vx"]))
                    result = self.uart_mon.send_structured(0, 0, vx, 0, steer)
                    if not result.get("ok"):
                        self._finish_nav_locked("UART_ERROR", "串口发送失败，已停止导航")
                        return
                    self._drive_active = True
                    self._last_drive_mono = now
                    nav.update(
                        state="FORCE_LEFT_FULL",
                        vx=vx,
                        steer=steer,
                        special_zone={"id": zid, "type": "force_left_full", "end_dist_m": round(end_dist, 2)},
                        msg=f"强制左打满 ({zid}) · 距恢复点 {end_dist:.2f}m · vx={vx}",
                    )
                    return
        else:
            self._active_special_zone_id = None
            nav["special_zone"] = None

        detour_off = float(getattr(self, '_detour_offset_m', 0.0))
        target, cte_m, path_yaw = self._project_and_lookahead_locked(path, x, y, yaw, looping, lateral_offset_m=detour_off)
        alpha = _angle(math.atan2(target[1] - y, target[0] - x) - yaw)
        hdg_err_deg = abs(math.degrees(_angle(path_yaw - yaw)))
        degrees = abs(math.degrees(alpha))
        nav.update(alpha_deg=round(math.degrees(alpha), 1), lookahead=[round(v, 3) for v in target])
        if bool(cfg.get("behind_enabled", True)):
            b_deg = float(cfg.get("behind_deg", 155.0)) if looping else min(float(cfg.get("behind_deg", 155.0)), 135.0)
            b_req = int(cfg.get("behind_frames", 4))
            if degrees > b_deg:
                self._behind_frames = getattr(self, "_behind_frames", 0) + 1
                if self._behind_frames >= b_req:
                    self._finish_nav_locked(
                        "BEHIND_STOP",
                        f"目标在车后方 ({degrees:.1f}° > {b_deg:.0f}°, 连续{self._behind_frames}帧)",
                        detail={"alpha_deg": round(degrees, 1), "limit_deg": b_deg, "frames": self._behind_frames},
                    )
                    return
            else:
                self._behind_frames = 0
        else:
            self._behind_frames = 0

        dt = _clamp(now - self._nav_prev_ts, 0.03, 0.3) if self._nav_prev_ts else 0.1
        rate = _angle(alpha - self._nav_prev_alpha) / dt if self._nav_prev_ts else 0.0
        self._nav_d_filt = 0.70 * self._nav_d_filt + 0.30 * rate
        # Conditional anti-windup: only integrate on gentle straight-line errors (<15 deg), decay rapidly in turns!
        if degrees < 15.0:
            self._nav_int = _clamp(self._nav_int + alpha * dt, -0.25, 0.25)
        else:
            self._nav_int *= 0.70
        self._nav_prev_alpha, self._nav_prev_ts = alpha, now

        # Smooth Ackermann Pure Pursuit curvature (calibrated to measured R_min ~ 0.76m, L_eff = 0.26m, delta_max = 0.38 rad)
        ld_act = max(0.26, math.dist((x, y), target))
        delta = math.atan2(2.0 * 0.26 * math.sin(alpha), ld_act)
        derivative_gain = _clamp((35.0 - degrees) / 20.0, 0.0, 1.0)
        turn = (delta / 0.38) * cfg["kp"] + self._nav_int * cfg["ki"] + self._nav_d_filt * cfg["kd"] * derivative_gain
        # Large-error full-lock assist: alpha >= 35 deg guarantees full lock in turn direction
        if degrees >= 35.0 and abs(alpha) > 1e-4:
            turn = math.copysign(1.0, alpha)
        turn = _clamp(turn, -1.0, 1.0)

        # Unified symmetric logical full scale (1500); cfg["max_steer"] >= 1450 reaches full physical endpoints
        full_scale = 1500
        steer_scale = int(round(full_scale * _clamp(float(cfg["max_steer"]) / 1450.0, 0.1, 1.0)))
        prev_rel = getattr(self, "_nav_prev_steer", 0)
        # Straight-line micro-error deadband (<2.5cm CTE and <2 deg heading error) suppresses S-curve hunting
        if cte_m < 0.025 and hdg_err_deg < 2.0 and degrees < 3.0:
            self._nav_int *= 0.80
            raw_rel_steer = 0
        else:
            raw_rel_steer = -round(turn * steer_scale)
            if cte_m < 0.06 and degrees < 10.0:
                raw_rel_steer = round(0.45 * prev_rel + 0.55 * raw_rel_steer)

        large_err = (degrees >= 30.0) or (hdg_err_deg >= 25.8) or (cte_m >= 0.18)
        if large_err:
            # Release rate limit on sharp turns / large deviations -> single-tick full lock
            max_ds = 2 * full_scale
        elif degrees < 12.0 and hdg_err_deg < 12.0 and cte_m < 0.08:
            max_ds = 180
        else:
            max_wz = float(cfg.get("max_wz", 1.20))
            corner_ds = int(_clamp(round(480.0 * (max_wz / 1.20)), 260, 1000))
            step_gap = abs(raw_rel_steer - prev_rel)
            max_ds = max(corner_ds, int(round(0.65 * step_gap)))
        if raw_rel_steer - prev_rel > max_ds:
            relative_steer = prev_rel + max_ds
        elif raw_rel_steer - prev_rel < -max_ds:
            relative_steer = prev_rel - max_ds
        else:
            relative_steer = raw_rel_steer
        self._nav_prev_steer = relative_steer
        c_cmd = int(cfg.get("steer_center_cmd", CENTER_CMD))
        steer = self._calibrated_steer_with_center(relative_steer, full_scale, c_cmd)

        # Corner pre-braking: peek ~0.85m ahead along the route to slow down BEFORE entering sharp turns
        upcoming_deg = degrees
        if len(path) >= 4:
            n_p = len(path)
            ahead_i = (self._nav_wp_idx + 16) % n_p if looping else min(n_p - 1, self._nav_wp_idx + 16)
            far_pt = path[ahead_i]
            if math.dist((x, y), far_pt) > 0.25:
                far_a = abs(math.degrees(_angle(math.atan2(far_pt[1] - y, far_pt[0] - x) - yaw)))
                upcoming_deg = max(degrees, far_a)
        slow35 = float(cfg.get("corner_slow_35", 0.55))
        slow20 = float(cfg.get("corner_slow_20", 0.75))
        turn_vx = int(cfg.get("turn_vx", 175))
        scale = slow35 if upcoming_deg >= 35 else slow20 if upcoming_deg >= 20 else 1.0
        base_vx = round(cfg["max_vx"] * scale)
        if upcoming_deg >= 20:
            base_vx = max(base_vx, min(turn_vx, cfg["max_vx"]))
        if tl_approach_slow:
            base_vx = min(base_vx, round(cfg["max_vx"] * 0.70))
        in_detour = bool(getattr(self, "_detour_active", False) or abs(detour_off) > 0.01)
        if in_detour:
            base_vx = min(base_vx, round(cfg["max_vx"] * float(cfg.get("obs_detour_vx_scale", 0.65))))
            if getattr(self, "_virtual_obs_map", None) is not None:
                base_vx = min(base_vx, max(150, turn_vx - 15))
        vx = _clamp(base_vx, 150, cfg["max_vx"])
        result = self.uart_mon.send_structured(0, 0, vx, 0, steer)
        if not result.get("ok"):
            self._finish_nav_locked("UART_ERROR", "串口发送失败，已停止导航")
            return
        self._drive_active = True
        self._last_drive_mono = now
        cte_cm = round(cte_m * 100.0, 1)
        if in_detour:
            side_cn = "左借道" if getattr(self, "_detour_side", 0) >= 0 else "右借道"
            nav["state"] = "OBSTACLE_DETOUR"
            nav["msg"] = f"OBSTACLE_DETOUR ({side_cn} {detour_off:+.2f}m) · 偏线 {cte_cm:.0f}cm · vx={vx}"
        elif looping:
            if nav.get("state") == "FORCE_LEFT_FULL":
                nav["state"] = "NAVIGATING"
            nav["msg"] = f"循迹第{self.route_state['lap']}圈 ({self._nav_wp_idx+1}/{len(path)}) · 偏线 {cte_cm:.0f}cm · 航向 {math.degrees(alpha):+.0f}° · vx={vx}"
        else:
            if nav.get("state") == "FORCE_LEFT_FULL":
                nav["state"] = "NAVIGATING"
            nav["msg"] = f"行驶中 · 距终点 {distance:.2f}m · 偏线 {cte_cm:.0f}cm · 航向 {math.degrees(alpha):+.0f}° · vx={vx}"
        nav.update(vx=vx, steer=steer, cte_cm=cte_cm)

    def _get_servo_snapshot(self):
        with self.uart_mon.lock:
            telemetry = dict(self.uart_mon.c63a)
        if time.time() - telemetry.get("last_ts", 0.0) > 2.5:
            telemetry = {}
        with self.lock:
            if self.ros_c63a and time.monotonic() - self.ros_c63a_ts < 2.5:
                telemetry.update(self.ros_c63a)
            steer = self.nav_state["steer"]
            estimated = not bool(telemetry.get("d12_us"))
            pulse = telemetry.get("d12_us") or round(1500 + steer / (3.0 if steer <= 0 else 3.75))
            pulse = int(_clamp(pulse, 1000, 1880))
            pct = 100.0 * (pulse - 1500) / (500 if pulse <= 1500 else 380)
            return {
                "active": bool(telemetry.get("active")) or self.nav_state["active"],
                "mode": telemetry.get("mode", "--"), "voltage_v": telemetry.get("voltage_v"),
                "d12_us": pulse, "d13_us": telemetry.get("d13_us"),
                "center_steer_cmd": CENTER_CMD,
                "steer_pct": telemetry.get("steer_pct", round(pct, 1)),
                "steer_deg_est": telemetry.get("steer_deg_est", round(pct * 0.30, 1)),
                "estimated": estimated,
            }

    def trigger_relocalize(self, body=None):
        body = body if isinstance(body, dict) else {}
        near_x = body.get("x")
        near_y = body.get("y")
        with self.lock:
            if self.relocalizing:
                return {"ok": False, "error": "重定位已在运行"}
            if self.nav_state["active"] or self._drive_active or self.route_state["recording"]:
                return {"ok": False, "error": "请先停车并结束路线采集"}
            self._nav_generation += 1
            self.relocalizing = True
            self.relocalize_msg = "正在围绕指定位置精确吸附..." if (near_x is not None and near_y is not None) else "正在 360° 全局扫描匹配..."
        threading.Thread(target=self._run_relocalization, args=(near_x, near_y), daemon=True).start()
        return {"ok": True, "relocalizing": True}

    def _run_relocalization(self, near_x=None, near_y=None):
        msg = "重定位未完成"
        try:
            # Prefer instant in-memory relocalizer in imu_scan_localizer.py (< 0.4s, strict +/-1.2m local search)
            status_path = Path("/tmp/imu_localizer_status.json")
            use_imu_loc = False
            if status_path.exists():
                try:
                    st = json.loads(status_path.read_text(encoding="utf-8"))
                    if time.time() - float(st.get("ts", 0.0)) < 3.0:
                        use_imu_loc = True
                except Exception:
                    pass
            if use_imu_loc:
                req_id = f"reloc_{int(time.time() * 1000)}"
                req = {
                    "req_id": req_id,
                    "near_x": float(near_x) if near_x is not None else None,
                    "near_y": float(near_y) if near_y is not None else None,
                    "radius_m": 1.2,
                }
                req_path = Path("/tmp/imu_localizer_req.json")
                resp_path = Path("/tmp/imu_localizer_resp.json")
                tmp_path = Path(f"/tmp/imu_localizer_req.json.tmp.{os.getpid()}")
                tmp_path.write_text(json.dumps(req, ensure_ascii=False), encoding="utf-8")
                os.replace(tmp_path, req_path)

                deadline = time.monotonic() + 4.0
                got = None
                while time.monotonic() < deadline:
                    time.sleep(0.03)
                    if not resp_path.exists():
                        continue
                    try:
                        data = json.loads(resp_path.read_text(encoding="utf-8"))
                        if data.get("req_id") == req_id:
                            got = data
                            break
                    except Exception:
                        pass
                if got is not None:
                    if got.get("ok"):
                        tag = "指定位置精准校准" if got.get("mode") == "local" else "全图 360° 匹配"
                        msg = (
                            f"{tag}完成 ({got.get('x', 0):.2f}, {got.get('y', 0):.2f}, "
                            f"{got.get('yaw_deg', 0):.0f}°) · 命中率 {got.get('hit10', 0):.0f}% · "
                            f"{got.get('ms', 0):.0f}ms"
                        )
                    else:
                        msg = f"重定位失败：{got.get('error', '未知错误')}"
                    return

            # Fallback to legacy global_scan_match_init.py when imu_scan_localizer is not running
            ws = Path("/home/nvidia/jetson_robot_ws")
            script = ws / "slam_mapping/scripts/global_scan_match_init.py"
            extra = ""
            if near_x is not None and near_y is not None:
                extra = f" --near-x {float(near_x):.3f} --near-y {float(near_y):.3f}"
            shell = f"source /opt/ros/humble/setup.bash && timeout 20s python3 {shlex.quote(str(script))}"
            shell += f" --min-range 0.26 --max-range 3.8 --laser-offset-x -0.10{extra}"
            proc = subprocess.run(["bash", "-c", shell], cwd=ws, capture_output=True, text=True, timeout=22)
            try:
                (ws / "logs/global_init.log").write_text((proc.stdout or "") + (proc.stderr or ""), encoding="utf-8")
            except Exception:
                pass
            if hasattr(self, "_ensure_localization_snapper"):
                self._ensure_localization_snapper()
            if proc.returncode:
                output = (proc.stderr or proc.stdout).strip()
                msg = f"重定位失败（退出码 {proc.returncode}）"
                if output:
                    self.get_logger().warning(f"{msg}: {output[-500:]}")
            else:
                msg = "全局扫描匹配已完成（实时吸附已开启）"
        except (OSError, subprocess.TimeoutExpired) as exc:
            msg = "重定位未完成"
            self.get_logger().warning(f"{msg}: {exc}")
        finally:
            with self.lock:
                self.relocalizing = False
                self.relocalize_msg = msg
