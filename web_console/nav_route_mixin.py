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


class NavRouteMixin:
    _NAV_FLOAT_BOUNDS = {
        "kp": (0.2, 3.0),
        "ki": (0.0, 1.0),
        "kd": (0.0, 1.0),
        "lookahead_m": (0.24, 1.0),
        "stop_dist_m": (0.15, 1.50),
        "obs_min_range_m": (0.0, 0.25),
        "obs_half_angle_deg": (15.0, 50.0),
        "obs_pause_timeout_s": (2.0, 30.0),
        "scan_timeout_s": (0.5, 3.0),
        "behind_deg": (110.0, 170.0),
        "pose_timeout_s": (0.8, 5.0),
        "corner_slow_35": (0.35, 1.0),
        "corner_slow_20": (0.50, 1.0),
        "tl_trigger_dist_m": (0.50, 3.00),
        "tl_stop_dist_m": (0.10, 0.80),
        "tl_lane_half_width_m": (0.20, 1.00),
        "tl_yaw_tol_deg": (15.0, 60.0),
        "tl_turn_deg": (20.0, 65.0),
        "tl_roi_top": (0.00, 0.45),
        "tl_roi_bottom": (0.25, 0.90),
        "tl_timeout_s": (0.5, 5.0),
        "tl_yolo_conf": (0.08, 0.60),
    }
    _NAV_INT_BOUNDS = {
        "max_vx": (150, 300),
        "max_steer": (150, 1500),
        "obs_min_points": (1, 10),
        "obs_debounce_frames": (1, 8),
        "behind_frames": (2, 10),
        "steer_center_cmd": (-650, -150),
        "tl_min_area": (8, 500),
        "tl_debounce_frames": (1, 8),
    }
    _NAV_BOOL_KEYS = ("use_keepout", "obs_enabled", "obs_auto_resume", "behind_enabled", "tl_enabled", "tl_stop_on_yellow", "tl_draw_overlay")

    def _default_nav_cfg(self) -> dict:
        return {
            "max_vx": 180,
            "max_steer": 1450,
            "kp": 1.2,
            "ki": 0.08,
            "kd": 0.10,
            "lookahead_m": 0.36,
            "corner_slow_35": 0.55,
            "corner_slow_20": 0.75,
            "steer_center_cmd": int(CENTER_CMD),
            "obs_enabled": bool(self._expo_backend),
            "stop_dist_m": 0.25,
            "obs_min_range_m": 0.06,
            "obs_half_angle_deg": 35.0,
            "obs_min_points": 3,
            "obs_debounce_frames": 3,
            "obs_auto_resume": False,
            "obs_pause_timeout_s": 8.0,
            "scan_timeout_s": 1.0,
            "behind_enabled": True,
            "behind_deg": 155.0,
            "behind_frames": 4,
            "pose_timeout_s": 2.0,
            "use_keepout": True,
            "tl_enabled": True,
            "tl_stop_on_yellow": False,
            "tl_draw_overlay": True,
            "tl_trigger_dist_m": 1.30,
            "tl_stop_dist_m": 0.25,
            "tl_lane_half_width_m": 0.45,
            "tl_yaw_tol_deg": 35.0,
            "tl_turn_deg": 35.0,
            "tl_roi_top": 0.05,
            "tl_roi_bottom": 0.58,
            "tl_min_area": 25,
            "tl_debounce_frames": 3,
            "tl_timeout_s": 2.0,
            "tl_yolo_conf": 0.18,
        }

    def _sanitize_nav_cfg_updates(self, body: dict) -> dict:
        updates = {}
        if "stop_dist_m" in body and body["stop_dist_m"] is not None:
            v_sd = _as_float(body["stop_dist_m"])
            if v_sd <= 0.0:
                updates["obs_enabled"] = False
            else:
                updates["stop_dist_m"] = round(_clamp(v_sd, *self._NAV_FLOAT_BOUNDS["stop_dist_m"]), 3)
        for key, (lo, hi) in self._NAV_INT_BOUNDS.items():
            if key in body and body[key] is not None:
                updates[key] = int(round(_clamp(_as_float(body[key]), lo, hi)))
        for key, (lo, hi) in self._NAV_FLOAT_BOUNDS.items():
            if key == "stop_dist_m":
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
            "front_min_m": None, "stop_reason": "", "stop_history": [],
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
        self._route_file = voxguard_dir / "config" / "demo_route.json"
        self.route_state = {
            "recording": False, "points": [], "length_m": 0.0, "closed_loop": False,
            "looping": False, "lap": 0, "saved_at": "", "seq": 0,
        }
        self._load_saved_route()
        self._tl_dir = voxguard_dir / "config" / "traffic_lights"
        self._tl_items: list[dict] = []
        self._tl_seq = 0
        self._tl_det: dict = {"state": "NONE", "raw_state": "NONE", "streak": 0, "area": 0, "bbox": None, "confidence": 0.0, "ts": 0.0}
        self._load_traffic_lights()

    def _reset_nav_pid(self):
        self._nav_int = self._nav_prev_alpha = self._nav_prev_ts = self._nav_d_filt = 0.0
        self._nav_prev_steer = 0
        self._behind_frames = 0
        self._obs_hit_frames = 0
        self._obs_clear_frames = 0
        self._obs_pause_since = 0.0
        self._tl_cleared_ids = set()
        self._tl_wait_logged_id = None


    def _tl_storage_path(self) -> Path:
        raw_id = str(getattr(self, "_active_map_id", "") or "default").strip()
        safe_id = re.sub(r"[^A-Za-z0-9_.-]+", "_", raw_id).strip("._") or "default"
        return self._tl_dir / f"{safe_id}.json"

    def _load_traffic_lights(self) -> None:
        self._tl_dir.mkdir(parents=True, exist_ok=True)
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

    def get_traffic_lights(self) -> dict:
        with self.lock:
            return {
                "ok": True,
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
            self._tl_cleared_ids.discard(tl_id)
            if len(self._tl_items) != before:
                self._tl_seq += 1
                self._save_traffic_lights_locked()
            return {"ok": True, "items": deepcopy(self._tl_items), "seq": self._tl_seq}

    def clear_traffic_lights(self) -> dict:
        with self.lock:
            self._tl_items = []
            self._tl_cleared_ids.clear()
            self._tl_wait_logged_id = None
            self._tl_seq += 1
            self._save_traffic_lights_locked()
            return {"ok": True, "items": [], "seq": self._tl_seq}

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

    def cancel_nav(self, reason="用户取消导航"):
        with self.lock:
            self._cancel_nav_locked(reason, stop_uart=True)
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
            return {**nav, "route": route, "tl_seq": self._tl_seq, "tl_count": len(self._tl_items), "relocalizing": self.relocalizing,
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
                return {"ok": False, "error": "实车循迹需要有效禁行区和近期雷达数据"}
        self._reset_nav_pid()
        self._nav_wp_idx = 0
        self._loop_start_idx = loop_start or 0
        self._loop_crossing = False
        self._nav_generation += 1
        self.route_state.update(looping=loop_start is not None and not preview, lap=int(loop_start is not None and not preview))
        if not preview:
            self.uart_mon.periodic_stop()
        self.nav_state.update(
            active=not preview, state="PREVIEW" if preview else "NAVIGATING",
            msg=msg or ("路径预览（零速）" if preview else "正在导航"),
            goal=goal, path=path, lookahead=None, vx=0, steer=0, alpha_deg=0.0, front_min_m=None,
            dist_m=round(math.dist((self.pose["x"], self.pose["y"]), goal), 3) if goal else 0.0,
        )
        self.nav_state["path_seq"] += 1
        return self.get_nav_snapshot()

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
                sx, sy = self.pose["x"], self.pose["y"]
                generation, meta = self._nav_generation, self.map_meta
                keepout = self.nav_state["cfg"]["use_keepout"]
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

    def _load_saved_route(self):
        try:
            saved = json.loads(self._route_file.read_text(encoding="utf-8"))
            points = [[_as_float(x), _as_float(y)] for x, y in saved["points"]]
            self.route_state.update(self._route_info(points), saved_at=str(saved.get("saved_at", "")))
        except FileNotFoundError:
            pass
        except (OSError, ValueError, TypeError, KeyError, OverflowError) as exc:
            self.get_logger().warning(f"读取展示路线失败: {exc}")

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

    def stop_route_record(self):
        with self.lock:
            points = self.route_state["points"]
            if not self.route_state["recording"] or len(points) < 3:
                return {"ok": False, "error": "采集有效路线至少需要 3 个点"}
            smooth = [points[0]]
            for a, b, c in zip(points, points[1:], points[2:]):
                smooth.append([round(0.2 * x + 0.6 * y + 0.2 * z, 3) for x, y, z in zip(a, b, c)])
            smooth.append(points[-1])
            data = self._route_info(smooth)
            data["saved_at"] = datetime.now(timezone.utc).isoformat(timespec="seconds")
            tmp_path = None
            try:
                self._route_file.parent.mkdir(parents=True, exist_ok=True)
                with tempfile.NamedTemporaryFile(mode="w", dir=self._route_file.parent, encoding="utf-8", delete=False) as stream:
                    tmp_path = Path(stream.name)
                    json.dump(data, stream, indent=2)
                tmp_path.replace(self._route_file)
            except OSError as exc:
                return {"ok": False, "error": f"保存路线失败: {exc}"}
            finally:
                if tmp_path is not None:
                    tmp_path.unlink(missing_ok=True)
            self.route_state.update(data, recording=False)
            self.route_state["seq"] += 1
            self._nav_generation += 1
            return self.get_route_snapshot()

    def clear_route(self):
        with self.lock:
            if self.route_state["looping"]:
                self.cancel_nav("已停止巡航")
            try:
                self._route_file.unlink(missing_ok=True)
            except OSError as exc:
                return {"ok": False, "error": f"清除路线失败: {exc}"}
            self.route_state.update(recording=False, points=[], length_m=0.0, closed_loop=False, lap=0, saved_at="")
            self.route_state["seq"] += 1
            self._nav_generation += 1
            return self.get_route_snapshot()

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
                    return {"ok": False, "error": reason or "请先停止当前驾驶"}
                if len(self.route_state["points"]) < 3:
                    return {"ok": False, "error": "未采集到有效路线"}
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

    def _advance_waypoint_locked(self, path, x, y, looping):
        n = len(path)
        if n < 2:
            return
        cur = self._nav_wp_idx
        if looping:
            loop_len = max(1, n - self._loop_start_idx)
            win = min(24, loop_len)
            best_i = cur
            best_d = math.dist((x, y), path[cur])
            wrapped_best = False
            for off in range(1, win + 1):
                if cur + off < n:
                    cand = cur + off
                    did_wrap = False
                else:
                    cand = self._loop_start_idx + ((cur + off - self._loop_start_idx) % loop_len)
                    did_wrap = True
                d = math.dist((x, y), path[cand])
                if d <= best_d + 0.02:
                    best_d = d
                    best_i = cand
                    wrapped_best = did_wrap
            if wrapped_best and best_i < cur:
                self.route_state["lap"] += 1
            self._nav_wp_idx = best_i
        else:
            end_i = min(n - 1, cur + 24)
            best_i = cur
            best_d = math.dist((x, y), path[cur])
            for cand in range(cur + 1, end_i + 1):
                d = math.dist((x, y), path[cand])
                if d <= best_d + 0.02:
                    best_d = d
                    best_i = cand
            while best_i < n - 1 and math.dist((x, y), path[best_i]) <= 0.20:
                best_i += 1
            self._nav_wp_idx = best_i

    def _lookahead_locked(self, path, x, y, yaw, looping):
        index = self._nav_wp_idx
        first = path[index]
        initial_angle = abs(_angle(math.atan2(first[1] - y, first[0] - x) - yaw))
        nominal = self.nav_state["cfg"]["lookahead_m"]
        remaining = max(0.28, nominal - 0.20 * min(1.0, initial_angle / math.radians(40.0)))
        target = x, y
        indices = chain(range(index, len(path)), range(self._loop_start_idx, index + 1) if looping else ())
        for i in indices:
            point = path[i]
            segment = math.dist(target, point)
            if segment >= remaining:
                fraction = remaining / segment
                return [a + (b - a) * fraction for a, b in zip(target, point)]
            remaining -= segment
            target = point
        return list(target)

    def _nav_control_tick(self):
        with self.lock:
            if not self.nav_state["active"]:
                return
            try:
                self._run_nav_tick_locked(time.monotonic())
            except Exception as exc:
                self.get_logger().error(f"导航控制失败: {exc}")
                self._finish_nav_locked("ERROR", "导航控制异常，已停止")

    def _run_nav_tick_locked(self, now):
        reason = self._nav_block_reason_locked()
        if reason:
            self._finish_nav_locked("STOPPED", reason)
            return
        nav = self.nav_state
        cfg, path, goal = nav["cfg"], nav["path"], nav["goal"]
        looping = self.route_state["looping"]
        x, y, yaw = (self.pose[k] for k in ("x", "y", "yaw"))
        distance = math.dist((x, y), goal) if goal else 0.0
        nav["dist_m"] = round(distance, 3)
        if not looping and distance <= 0.18:
            self._finish_nav_locked("ARRIVED", "已抵达目标")
            return

        scan_timeout_s = float(cfg.get("scan_timeout_s", 1.0))
        obs_enabled = bool(cfg.get("obs_enabled", True)) and float(cfg.get("stop_dist_m", 0.25)) > 0.0
        stop_dist_m = float(cfg.get("stop_dist_m", 0.25))
        obs_min_r = float(cfg.get("obs_min_range_m", 0.06))
        tan_half = math.tan(math.radians(float(cfg.get("obs_half_angle_deg", 35.0))))
        obs_min_pts = int(cfg.get("obs_min_points", 3))
        obs_debounce = int(cfg.get("obs_debounce_frames", 3))
        obs_auto_resume = bool(cfg.get("obs_auto_resume", False))
        obs_pause_to = float(cfg.get("obs_pause_timeout_s", 8.0))

        front = None
        nearest_pt = None
        hit_count = 0
        scan_age = now - self.last_scan_ts
        if scan_age <= scan_timeout_s:
            for px, py in self.scan_points:
                # scan_points are in laser_frame (x=-0.10m behind base_link) -> convert to base_link
                lx = float(px) - 0.10
                ly = float(py)
                if lx <= 0.0 or abs(ly) > tan_half * lx:
                    continue
                d = math.hypot(lx, ly)
                if d <= obs_min_r:
                    continue
                if front is None or d < front:
                    front = d
                    nearest_pt = (round(lx, 3), round(ly, 3))
                if d <= stop_dist_m:
                    hit_count += 1
        nav["front_min_m"] = round(front, 3) if front is not None else None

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
            else:
                self._obs_hit_frames = 0
                if nav["state"] == "OBSTACLE_PAUSE" and (front is None or front > stop_dist_m + 0.10):
                    self._obs_clear_frames += 1
                    if self._obs_clear_frames >= 3:
                        nav["state"] = "NAVIGATING"
                        self._obs_pause_since = 0.0
                        self._obs_clear_frames = 0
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
                    "stop_dist_m": stop_dist_m,
                }
                if obs_auto_resume:
                    if not self._obs_pause_since:
                        self._obs_pause_since = now
                        self._record_stop_event_locked(
                            "OBSTACLE_PAUSE",
                            f"前向避障暂停: {f_txt}<={stop_dist_m:.2f}m 点={hit_count} 帧={self._obs_hit_frames} 最近={pt_txt}",
                            detail=detail,
                        )
                    paused_s = now - self._obs_pause_since
                    if paused_s >= obs_pause_to:
                        self._finish_nav_locked(
                            "OBSTACLE_STOP",
                            f"避障暂停超时({paused_s:.1f}s>={obs_pause_to:.1f}s): {f_txt} 最近={pt_txt}",
                            detail=detail,
                        )
                        return
                    c_cmd = int(cfg.get("steer_center_cmd", CENTER_CMD))
                    self.uart_mon.send_structured(0, 0, 0, 0, c_cmd)
                    nav.update(
                        state="OBSTACLE_PAUSE",
                        vx=0,
                        steer=c_cmd,
                        msg=f"避障暂停 ({paused_s:.1f}/{obs_pause_to:.0f}s) · 最近 {f_txt} {pt_txt} · 命中{hit_count}点",
                    )
                    return
                self._finish_nav_locked(
                    "OBSTACLE_STOP",
                    f"前向避障: {f_txt}<={stop_dist_m:.2f}m (命中{hit_count}点, 连续{self._obs_hit_frames}帧, 最近{pt_txt})",
                    detail=detail,
                )
                return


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
        if self._tl_cleared_ids and self._tl_items:
            by_id = {str(it.get("id")): it for it in self._tl_items}
            for cid in list(self._tl_cleared_ids):
                it = by_id.get(cid)
                if it is None or math.hypot(x - float(it["x"]), y - float(it["y"])) > 1.50:
                    self._tl_cleared_ids.discard(cid)

        if tl_enabled and self._tl_items:
            match = evaluate_traffic_light_corridor(
                x, y, yaw, self._tl_items,
                default_trigger_dist_m=float(cfg.get("tl_trigger_dist_m", 1.30)),
                default_lane_half_width_m=float(cfg.get("tl_lane_half_width_m", 0.45)),
                default_yaw_tol_deg=float(cfg.get("tl_yaw_tol_deg", 35.0)),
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
                    if nav["state"] == "TRAFFIC_LIGHT_WAIT":
                        nav["state"] = "NAVIGATING"
                        self._tl_wait_logged_id = None
                elif tl_id in self._tl_cleared_ids:
                    tl_st["action"] = "CLEARED"
                else:
                    # Yellow light never triggers slow/stop (only RED stops, GREEN goes)
                    is_red = det_fresh and (det_light == "RED")
                    is_green = det_fresh and (det_light == "GREEN")
                    if is_green:
                        self._tl_cleared_ids.add(tl_id)
                        self._tl_wait_logged_id = None
                        tl_st["action"] = "GREEN_GO"
                        if nav["state"] == "TRAFFIC_LIGHT_WAIT":
                            nav["state"] = "NAVIGATING"
                    elif is_red:
                        if along_before <= tl_stop_d or nav["state"] == "TRAFFIC_LIGHT_WAIT":
                            tl_st["action"] = "RED_WAIT"
                            if self._tl_wait_logged_id != tl_id:
                                self._tl_wait_logged_id = tl_id
                                self._record_stop_event_locked(
                                    "TRAFFIC_LIGHT_WAIT",
                                    f"红绿灯停车({tl_name}·{intent_cn}): {det_light} 距停止线 {along_before:.2f}m",
                                    detail={"tl_id": tl_id, "tl_name": tl_name, "intent": intent, "light": det_light, "along_m": round(along_before, 2)},
                                )
                            c_cmd = int(cfg.get("steer_center_cmd", CENTER_CMD))
                            self.uart_mon.send_structured(0, 0, 0, 0, c_cmd)
                            nav.update(
                                state="TRAFFIC_LIGHT_WAIT",
                                vx=0,
                                steer=c_cmd,
                                msg=f"🚦 {tl_name}({intent_cn}) 红灯等待中 · 距停止线 {along_before:.2f}m · 等待变绿",
                            )
                            return
                        else:
                            tl_st["action"] = "RED_APPROACH"
                            tl_approach_slow = True
                    else:
                        if nav["state"] == "TRAFFIC_LIGHT_WAIT":
                            tl_st["action"] = "RED_WAIT"
                            c_cmd = int(cfg.get("steer_center_cmd", CENTER_CMD))
                            self.uart_mon.send_structured(0, 0, 0, 0, c_cmd)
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

        self._advance_waypoint_locked(path, x, y, looping)
        target = self._lookahead_locked(path, x, y, yaw, looping)
        alpha = _angle(math.atan2(target[1] - y, target[0] - x) - yaw)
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
        turn = _clamp(turn, -1.0, 1.0)

        full_scale = 1500 if turn >= 0 else 1425
        raw_rel_steer = -round(turn * min(cfg["max_steer"], full_scale))
        # Steering slew-rate limiter (max 380 units per 0.1s tick) for silky smooth cornering & stable AMCL
        prev_rel = getattr(self, "_nav_prev_steer", 0)
        max_ds = 380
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
            ahead_i = (self._nav_wp_idx + 5) % n_p if looping else min(n_p - 1, self._nav_wp_idx + 5)
            far_pt = path[ahead_i]
            if math.dist((x, y), far_pt) > 0.25:
                far_a = abs(math.degrees(_angle(math.atan2(far_pt[1] - y, far_pt[0] - x) - yaw)))
                upcoming_deg = max(degrees, far_a)
        slow35 = float(cfg.get("corner_slow_35", 0.55))
        slow20 = float(cfg.get("corner_slow_20", 0.75))
        scale = slow35 if upcoming_deg >= 35 else slow20 if upcoming_deg >= 20 else 1.0
        if tl_approach_slow:
            scale = min(scale, 0.70)
        vx = _clamp(round(cfg["max_vx"] * scale), 150, cfg["max_vx"])
        result = self.uart_mon.send_structured(0, 0, vx, 0, steer)
        if not result.get("ok"):
            self._finish_nav_locked("UART_ERROR", "串口发送失败，已停止导航")
            return
        self._drive_active = True
        self._last_drive_mono = now
        cte_cm = round(math.dist((x, y), path[self._nav_wp_idx]) * 100.0, 1) if path else 0.0
        if looping:
            nav["msg"] = f"循迹第{self.route_state['lap']}圈 ({self._nav_wp_idx+1}/{len(path)}) · 偏线 {cte_cm:.0f}cm · 航向 {math.degrees(alpha):+.0f}° · vx={vx}"
        else:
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
