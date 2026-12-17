"""Map navigation, route recording and chassis telemetry for the web console."""

from copy import deepcopy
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

from steering_calibration import CENTER_CMD, calibrated_steer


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
    def _init_nav_route(self, voxguard_dir: Path):
        self.keepout_raw = None
        self.relocalizing = False
        self.relocalize_msg = ""
        self.nav_state = {
            "active": False, "state": "IDLE", "msg": "待机（点击地图选点导航）",
            "goal": None, "path": [], "lookahead": None, "path_seq": 0,
            "dist_m": 0.0, "alpha_deg": 0.0, "vx": 0, "steer": 0, "front_min_m": None,
            "cfg": {
                "max_vx": 180, "max_steer": 1450, "kp": 1.2, "ki": 0.08, "kd": 0.10,
                "lookahead_m": 0.36, "stop_dist_m": 0.0, "use_keepout": True,
            },
        }
        self._expo_backend = os.environ.get("VOXGUARD_EXPO_BACKEND") == "1"
        if self._expo_backend:
            self.nav_state["cfg"]["stop_dist_m"] = 0.25
        self._reset_nav_pid()
        self._last_pose_mono = 0.0
        self._nav_wp_idx = 0
        self._loop_start_idx = 0
        self._loop_crossing = False
        self._nav_generation = 0
        self._nav_plan_lock = threading.Lock()
        self._route_file = voxguard_dir / "config" / "demo_route.json"
        self.route_state = {
            "recording": False, "points": [], "length_m": 0.0, "closed_loop": False,
            "looping": False, "lap": 0, "saved_at": "", "seq": 0,
        }
        self._load_saved_route()

    def _reset_nav_pid(self):
        self._nav_int = self._nav_prev_alpha = self._nav_prev_ts = self._nav_d_filt = 0.0
        self._nav_prev_steer = 0
        self._behind_frames = 0

    def _cancel_nav_locked(self, reason="导航已取消", stop_uart=False):
        was_active = self.nav_state["active"]
        self._nav_generation += 1
        self.nav_state.update(active=False, state="IDLE", msg=reason, vx=0, steer=0, lookahead=None)
        self.route_state["looping"] = False
        self._reset_nav_pid()
        if stop_uart and was_active:
            result = self.uart_mon.send_structured(0, 0, 0, 0, 0)
            # Leave the watchdog eligible to retry failed zero frames.
            self._drive_active = not result.get("ok", False)

    def _finish_nav_locked(self, state, reason):
        self._cancel_nav_locked(reason, stop_uart=True)
        self.nav_state["state"] = state

    def cancel_nav(self, reason="用户取消导航"):
        with self.lock:
            self._cancel_nav_locked(reason, stop_uart=True)
            self.nav_state.update(goal=None, path=[], dist_m=0.0, alpha_deg=0.0, front_min_m=None)
            self.nav_state["path_seq"] += 1
            return {"ok": True, **self.get_nav_slim()}

    def update_nav_config(self, body):
        limits = {
            "max_vx": (150, 300), "max_steer": (150, 1500), "kp": (0.2, 3.0),
            "ki": (0.0, 1.0), "kd": (0.0, 1.0), "lookahead_m": (0.24, 1.0),
            "stop_dist_m": (0.0, 3.8),
        }
        try:
            patch = {k: _clamp(_as_float(body[k]), *bounds) for k, bounds in limits.items() if k in body}
            for key in ("max_vx", "max_steer"):
                if key in patch:
                    patch[key] = int(round(patch[key]))
            if "use_keepout" in body:
                if type(body["use_keepout"]) is not bool:
                    raise ValueError("use_keepout must be boolean")
                patch["use_keepout"] = body["use_keepout"]
        except (TypeError, ValueError, OverflowError) as exc:
            return {"ok": False, "error": str(exc)}
        with self.lock:
            self.nav_state["cfg"].update(patch)
            if patch:
                self._nav_generation += 1
            return {"ok": True, "cfg": dict(self.nav_state["cfg"])}

    def get_nav_snapshot(self):
        with self.lock:
            return {"ok": True, **deepcopy(self.nav_state), "relocalizing": self.relocalizing,
                    "relocalize_msg": self.relocalize_msg}

    def get_nav_slim(self):
        with self.lock:
            nav = {k: v for k, v in self.nav_state.items() if k not in ("path", "cfg")}
            route = {k: v for k, v in self.route_state.items() if k not in ("points", "saved_at")}
            route["count"] = len(self.route_state["points"])
            return {**nav, "route": route, "relocalizing": self.relocalizing,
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
        if not self.pose.get("available") or time.monotonic() - self._last_pose_mono > 2.0:
            return "定位未就绪或位姿超时"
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

        front = None
        if now - self.last_scan_ts <= 1.0:
            forward = [(float(px) - 0.10, float(py)) for px, py in self.scan_points]
            front = min((math.hypot(lx, ly) for lx, ly in forward if lx > 0 and abs(ly) <= 0.70 * lx), default=None)
        nav["front_min_m"] = round(front, 3) if front is not None else None
        if cfg["stop_dist_m"] > 0 and (now - self.last_scan_ts > 1.0 or
                                      (front is not None and front <= cfg["stop_dist_m"])):
            self._finish_nav_locked("OBSTACLE_STOP", "前方障碍或雷达数据超时")
            return

        self._advance_waypoint_locked(path, x, y, looping)
        target = self._lookahead_locked(path, x, y, yaw, looping)
        alpha = _angle(math.atan2(target[1] - y, target[0] - x) - yaw)
        degrees = abs(math.degrees(alpha))
        nav.update(alpha_deg=round(math.degrees(alpha), 1), lookahead=[round(v, 3) for v in target])
        # Debounce BEHIND_STOP (require 4 consecutive frames = 0.4s) so a single pose jitter never aborts a lap
        if degrees > (155 if looping else 135):
            self._behind_frames = getattr(self, "_behind_frames", 0) + 1
            if self._behind_frames >= 4:
                self._finish_nav_locked("BEHIND_STOP", "目标在车后方，已停车")
                return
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
        steer = calibrated_steer(relative_steer, full_scale)

        # Corner pre-braking: peek ~0.85m ahead along the route to slow down BEFORE entering sharp turns
        upcoming_deg = degrees
        if len(path) >= 4:
            n_p = len(path)
            ahead_i = (self._nav_wp_idx + 5) % n_p if looping else min(n_p - 1, self._nav_wp_idx + 5)
            far_pt = path[ahead_i]
            if math.dist((x, y), far_pt) > 0.25:
                far_a = abs(math.degrees(_angle(math.atan2(far_pt[1] - y, far_pt[0] - x) - yaw)))
                upcoming_deg = max(degrees, far_a)
        scale = 0.55 if upcoming_deg >= 35 else 0.75 if upcoming_deg >= 20 else 1.0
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
