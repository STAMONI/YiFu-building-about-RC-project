"""Dual-port exhibition and teaching console, with an optional legacy safety backend."""

from __future__ import annotations

import argparse
from collections import deque
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import ipaddress
import json
import math
import mimetypes
import signal
import os
from pathlib import Path
import re
import secrets
import shutil
import sqlite3
import subprocess
import sys
import threading
import time
from urllib.error import HTTPError, URLError
from urllib.parse import parse_qs, quote, urlsplit
from urllib.request import Request, urlopen

import yaml

from expo_bridge import ExpoBridge

_REPO_ROOT = Path(__file__).resolve().parent.parent
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))
try:
    from planning.mission_scheduler import MissionScheduler
except Exception:
    MissionScheduler = None

ROOT = Path(__file__).resolve().parent
STATIC = ROOT / "expo_static"
SCENARIOS = {
    "slam": "SLAM 实时建图", "cruise": "基础自动循迹", "shuttle": "萝卜快跑 · 乘客接驳", "delivery": "货拉拉 · 大车借道送货",
    "detour": "施工区借道与障碍绕行", "reverse": "倒车入库", "parallel": "侧方入库",
    "overtake": "鱼香 ROS · 双车超越", "meeting": "窄路会车礼让", "signals": "红绿灯与坡道",
}
PROFILES = {"exhibition": "展览模式", "teaching": "教学实验模式", "voxguard": "VoxGuard 大模型安全模式"}
LABS = ("pursuit", "avoidance", "parking")
TUNING = {"lookahead_m": (.22, 1.0, .42), "cruise_speed": (.08, .45, .27), "k_soft": (0, 1, .55)}
SAME_ORIGIN_ASSETS = {
    "/assets/expo.css": "expo.css", "/assets/common.js": "common.js", "/assets/expo.js": "expo.js",
    "/assets/teaching.js": "teaching.js",
}
CAMERA_PATHS = {
    "/api/camera/csi": "/api/camera/frame.jpg?topic=/csi_camera/image_raw",
    "/api/camera/depth": "/api/camera/frame.jpg?topic=/camera/color/image_raw",
    "/api/map/image": "/api/map.png",
    "/api/map/cad": "/api/lane_vis.png",
    "/api/map/keepout": "/api/keepout.png",
}
MAX_BODY = 24_000
MAP_NAME = re.compile(r"[A-Za-z0-9_-]{1,48}\Z")
TAILNET_V4 = ipaddress.ip_network("100.64.0.0/10")


def cross_track_cm(pose, points):
    px, py = pose["x"], pose["y"]
    nearest = math.inf
    for (ax, ay, *_), (bx, by, *_) in zip(points, points[1:]):
        dx, dy = bx - ax, by - ay
        length_squared = dx * dx + dy * dy
        if length_squared > 0:
            along = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / length_squared))
            nearest = min(nearest, math.hypot(px - ax - dx * along, py - ay - dy * along))
    return round(nearest * 100, 2) if math.isfinite(nearest) else None


class APIError(Exception):
    def __init__(self, status, message):
        super().__init__(message)
        self.status = status


class NoRedirect:
    """Reject redirects from the explicit loopback backend."""
    def __init__(self):
        from urllib.request import build_opener, HTTPRedirectHandler, ProxyHandler

        class DenyRedirect(HTTPRedirectHandler):
            def redirect_request(self, *args, **kwargs):
                return None

        self.opener = build_opener(ProxyHandler({}), DenyRedirect())


class ExpoState:
    def __init__(self, args):
        self.args = args
        self.lock = threading.RLock()
        self.bridge = ExpoBridge(not args.no_ros)
        self.legacy = NoRedirect().opener
        self.profile = {"id": "exhibition", "status": "local", "request_id": None}
        self.preview_stop = False
        self.safety_epoch = secrets.token_urlsafe(12)
        self.scenario = {"id": "cruise", "mode": "preview", "request_id": None, "status": "local"}
        self.events = deque(maxlen=30)
        self.evaluations = {}
        self.eval_slots = threading.BoundedSemaphore(2)
        self.media_slots = threading.BoundedSemaphore(8)
        self.legacy_snapshot = {}
        self.legacy_safety = {"available": False}
        self.db = args.data / "leaderboard.sqlite"
        self.closing = threading.Event()
        self.semantics_path = _REPO_ROOT / "config" / "exhibition_map_semantics.yaml"
        self.scheduler = None
        if MissionScheduler is not None and self.semantics_path.exists():
            try:
                self.scheduler = MissionScheduler(self.semantics_path, mode=self.scenario["id"])
            except Exception:
                self.scheduler = None
        if self.args.legacy_url:
            threading.Thread(target=self._poll_legacy, daemon=True).start()

    def add_event(self, name, title, mode):
        self.events.appendleft({"kind": name, "title": title, "mode": mode,
                                "time": datetime.now(timezone.utc).isoformat(timespec="seconds")})

    def legacy_open(self, path, body=None, timeout=1.2):
        if not self.args.legacy_url:
            raise APIError(503, "实车接口尚未连接")
        data = None if body is None else json.dumps(body).encode()
        req = Request(self.args.legacy_url + path, data=data, headers={"Content-Type": "application/json"})
        return self.legacy.open(req, timeout=timeout)

    def legacy_json(self, path, body=None, timeout=1.2):
        try:
            with self.legacy_open(path, body, timeout=timeout) as response:
                return response.status, json.loads(response.read(512_000))
        except HTTPError as exc:
            if exc.code in (409, 423):
                return exc.code, json.loads(exc.read(24_000))
            raise APIError(503, "原控制台接口不可用") from exc
        except (OSError, URLError, ValueError) as exc:
            raise APIError(503, "原控制台接口不可用") from exc

    def _poll_legacy(self):
        while not self.closing.is_set():
            try:
                _, pose = self.legacy_json("/api/fast_pose")
                with self.lock:
                    self.legacy_snapshot.update(pose=pose.get("pose"), map=pose.get("map"),
                                                lane_vis=pose.get("lane_vis"), seen=time.monotonic())
            except APIError:
                pass
            for key, path in (("nav", "/api/nav/state"), ("route", "/api/route")):
                try:
                    _, value = self.legacy_json(path)
                    with self.lock:
                        self.legacy_snapshot[key] = value
                except APIError:
                    with self.lock:
                        self.legacy_snapshot.pop(key, None)
            self.check_live_safety()
            self.closing.wait(.45)

    def check_live_safety(self):
        safety = {"available": False}
        try:
            _, data = self.legacy_json("/api/live/state")
            if type(data.get("estop_latched")) is bool:
                safety = {"available": True, "latched": data["estop_latched"], "epoch": data.get("drive_epoch")}
            anchor = data.get("anchor")
            with self.lock:
                self.legacy_snapshot["anchor"] = (
                    {key: anchor.get(key) for key in ("bbox", "bbox_space", "bbox_320x240",
                                                      "bbox_frame_id", "label", "source_topic")}
                    if isinstance(anchor, dict) else None
                )
        except APIError:
            pass
        with self.lock:
            self.legacy_safety = safety
        return safety

    def snapshot(self):
        ros = self.bridge.snapshot()
        now = time.monotonic()
        with self.lock:
            profile = dict(self.profile)
            ack = ros["topics"].get("profile_status", {}).get("data", {})
            if profile["request_id"] and ack.get("request_id") == profile["request_id"]:
                profile.update({"status": ack.get("status", "acknowledged"),
                                "freed_mb": ack.get("freed_mb")})
            legacy = dict(self.legacy_snapshot) if now - self.legacy_snapshot.get("seen", 0) < 2.0 else {}
            topics = ros["topics"]
            pose = legacy.get("pose") or {}
            plan = topics.get("plan", {})
            for key in ("nav", "route"):
                if plan.get("age_s", 999) <= 2:
                    break
                points = (legacy.get(key) or {}).get("path" if key == "nav" else "points")
                if isinstance(points, list) and len(points) >= 2:
                    stride = max(1, math.ceil(len(points) / 200))
                    path = points[::stride]
                    if path[-1] != points[-1]:
                        path.append(points[-1])
                    plan = {"age_s": 0, "data": {"frame_id": "map", "selected": path,
                                                 "global_path": path, "source": key}}
            if topics.get("trajectory", {}).get("age_s", 999) > 2 and plan.get("age_s", 999) <= 2:
                topics["trajectory"] = plan
            if topics.get("pose", {}).get("age_s", 999) > 2 and pose.get("available"):
                topics["pose"] = {"age_s": 0, "data": pose}
            if topics.get("telemetry", {}).get("age_s", 999) > 2:
                fallback = {}
                for key in ("imu", "odometry"):
                    entry = topics.get(key, {})
                    if entry.get("age_s", 999) <= 2:
                        fallback.update(entry["data"])
                path = topics.get("trajectory", {}).get("data", {}).get("selected")
                current_pose = topics.get("pose", {})
                if isinstance(path, list) and current_pose.get("age_s", 999) <= 2:
                    try:
                        fallback["tracking_error_cm"] = cross_track_cm(current_pose["data"], path[:250])
                    except (ValueError, TypeError, KeyError, OverflowError):
                        pass
                nav = legacy.get("nav") or {}
                if nav.get("active") and type(nav.get("vx")) in (float, int):
                    fallback["target_speed_mps"] = nav["vx"] / 1000
                if fallback:
                    topics["telemetry"] = {"age_s": 0, "data": fallback}
            return {"ok": True, "scenarios": SCENARIOS, "profiles": PROFILES, "scenario": dict(self.scenario),
                    "profile": profile, "ros": ros, "legacy": legacy, "media": bool(legacy),
                    "safety": {"preview": {"latched": self.preview_stop, "epoch": self.safety_epoch},
                               "live": dict(self.legacy_safety)}, "events": list(self.events), "mission": self._mission_directive_locked(pose)}

    def map_catalog(self):
        _, data = self.legacy_json("/api/maps")
        return {"ok": True, "maps": [
            {key: item.get(key) for key in ("name", "resolution", "origin", "width", "height")}
            for item in data.get("maps", []) if MAP_NAME.fullmatch(item.get("name", ""))
        ][:80]}

    def operator_action(self, body):
        action = body.get("action")
        if action == "save_map":
            name = body.get("name")
            if not isinstance(name, str) or not MAP_NAME.fullmatch(name):
                raise APIError(400, "地图名须为 1–48 位字母、数字、下划线或连字符")
            _, result = self.legacy_json("/api/map/save", {"name": name})
            if not result.get("ok"):
                raise APIError(409, result.get("error", "地图保存失败"))
            return {"ok": True, "name": result["name"]}
        if action not in ("calibrate", "goal", "loop", "cancel"):
            raise APIError(400, "未知的操作")
        data = {}
        if action in ("calibrate", "goal"):
            for key in ("x", "y", "yaw") if action == "calibrate" else ("x", "y"):
                value = body.get(key)
                if type(value) not in (float, int) or not -10000 <= value <= 10000:
                    raise APIError(400, f"地图坐标 {key} 无效")
                data[key] = value
        if action == "calibrate":
            _, nav = self.legacy_json("/api/nav/state")
            if nav.get("active") or body.get("confirm") is not True:
                raise APIError(409, "请结束导航并确认校准位姿")
            if not self.bridge.calibrate_pose(**data):
                raise APIError(503, "没有定位节点订阅 /initialpose")
            return {"ok": True, "status": "initialpose_published"}
        if action != "cancel":
            safety = self.check_live_safety()
            if not safety["available"]:
                raise APIError(503, "实车急停状态无法确认")
            if safety["latched"]:
                raise APIError(423, "实车急停已锁存")
            data["dry_run"] = body.get("motion_confirmed") is not True
            if not data["dry_run"]:
                data["motion_confirmed"] = True
        path = {"goal": "/api/nav/goal", "loop": "/api/route/loop", "cancel": "/api/nav/cancel"}[action]
        _, result = self.legacy_json(path, data, timeout=8)
        if not result.get("ok"):
            raise APIError(409, result.get("error", "基础循迹操作失败"))
        return result

    def _current_pose_xyyaw(self, pose_dict=None):
        pose = pose_dict if isinstance(pose_dict, dict) else (self.legacy_snapshot.get("pose") or {})
        if pose.get("available"):
            return float(pose.get("x", 0.0)), float(pose.get("y", 0.0)), float(pose.get("yaw", 0.0))
        return 0.0, 0.0, 0.0

    def _mission_directive_locked(self, pose_dict=None):
        if self.scheduler is None:
            return None
        try:
            x, y, yaw = self._current_pose_xyyaw(pose_dict)
            return self.scheduler.step(x, y, yaw).to_dict()
        except Exception as exc:
            return {"error": str(exc)}

    def get_semantics(self):
        with self.lock:
            if not self.semantics_path.exists():
                raise APIError(404, "语义地图配置文件不存在")
            with self.semantics_path.open("r", encoding="utf-8") as f:
                data = yaml.safe_load(f) or {}
            return {
                "ok": True,
                "path": str(self.semantics_path),
                "frame_id": data.get("frame_id", "map"),
                "units": data.get("units", {"length": "meter", "angle": "radian"}),
                "alignment_source": data.get("alignment_source", {}),
                "scheduler_defaults": data.get("scheduler_defaults", {}),
                "stations": data.get("stations", []),
                "parking_bays": data.get("parking_bays", []),
                "zones": data.get("zones", []),
                "mission": self._mission_directive_locked(),
            }

    def save_semantics(self, body):
        payload = body.get("semantics") if isinstance(body.get("semantics"), dict) else body
        with self.lock:
            existing = {}
            if self.semantics_path.exists():
                with self.semantics_path.open("r", encoding="utf-8") as f:
                    existing = yaml.safe_load(f) or {}
            merged = dict(existing)
            merged.setdefault("frame_id", "map")
            merged.setdefault("units", {"length": "meter", "angle": "radian"})
            for key in ("stations", "parking_bays", "zones"):
                if key in payload:
                    if not isinstance(payload[key], list):
                        raise APIError(400, f"{key} 必须是列表")
                    merged[key] = payload[key]
            # Always preserve existing alignment_source & scheduler_defaults
            if "alignment_source" in existing:
                merged["alignment_source"] = existing["alignment_source"]
            if "scheduler_defaults" in existing:
                merged["scheduler_defaults"] = existing["scheduler_defaults"]
            self.semantics_path.parent.mkdir(parents=True, exist_ok=True)
            tmp_path = self.semantics_path.with_suffix(".yaml.tmp")
            with tmp_path.open("w", encoding="utf-8") as f:
                yaml.safe_dump(merged, f, allow_unicode=True, sort_keys=False)
            os.replace(tmp_path, self.semantics_path)
            if MissionScheduler is not None:
                if self.scheduler is None:
                    self.scheduler = MissionScheduler(self.semantics_path, mode=self.scenario["id"])
                else:
                    self.scheduler.reload()
                    self.scheduler.set_mode(self.scenario["id"])
            self.add_event("semantics", "语义地图点位已更新", "config")
            return self.get_semantics()

    def set_scenario(self, body):
        scenario, mode = body.get("id"), body.get("mode", "preview")
        if not isinstance(scenario, str) or scenario not in SCENARIOS or mode not in ("preview", "live"):
            raise APIError(400, "未知场景或数据源")
        observe = mode == "live" and scenario in ("slam", "cruise")
        if mode == "live" and not observe:
            safety = self.check_live_safety()
            if not safety["available"]:
                raise APIError(503, "实车急停状态无法确认")
            if safety["latched"]:
                raise APIError(423, "实车急停已锁存")
        with self.lock:
            if self.preview_stop and mode == "preview":
                raise APIError(423, "预览急停已锁存")
            request_id = secrets.token_hex(8)
            payload = {"schema": 1, "id": scenario, "mode": mode, "request_id": request_id,
                       "enable_control": False, "dry_run": True}
            status = ("observing" if observe else
                      self.bridge.publish("scenario", payload) if mode == "live" else "preview")
            self.scenario = {"id": scenario, "mode": mode, "request_id": request_id, "status": status}
            if self.scheduler is not None:
                try:
                    self.scheduler.set_mode(scenario)
                except Exception:
                    pass
            self.add_event("scenario", SCENARIOS[scenario], mode)
            return {"ok": True, **self.scenario, "mission": self._mission_directive_locked()}

    def set_profile(self, body):
        profile = body.get("id")
        if not isinstance(profile, str) or profile not in PROFILES:
            raise APIError(400, "未知系统模式")
        with self.lock:
            request_id = secrets.token_hex(8)
            payload = {"schema": 1, "id": profile, "agent_enabled": profile == "voxguard",
                       "enable_control": False, "request_id": request_id}
            dry_run = body.get("dry_run", False)
            if type(dry_run) is not bool:
                raise APIError(400, "dry_run 必须是布尔值")
            status = "dry_run"
            self.profile = {"id": profile, "status": status, "request_id": request_id}
            self.add_event("profile", PROFILES[profile], "system")
            return {"ok": True, **self.profile}

    def estop(self, body):
        mode = body.get("mode", "preview")
        release = body.get("release", False)
        if type(release) is not bool or mode not in ("preview", "live"):
            raise APIError(400, "无效的急停请求")
        if release and body.get("confirm") is not True:
            raise APIError(409, "需要手动确认解除急停")
        if mode == "live":
            if not release:
                status, data = self.legacy_json("/api/estop", {})
                self.check_live_safety()
                return status, data
            safety = self.check_live_safety()
            if not safety["available"] or not safety.get("epoch"):
                raise APIError(503, "无法核验原控制台急停令牌")
            if body.get("epoch") != safety["epoch"]:
                raise APIError(409, "急停令牌已更新")
            status, data = self.legacy_json("/api/control", {"estop": False, "epoch": safety["epoch"]})
            self.check_live_safety()
            return status, data
        with self.lock:
            if release and body.get("epoch") != self.safety_epoch:
                raise APIError(409, "急停令牌已更新")
            self.preview_stop = not release
            self.safety_epoch = secrets.token_urlsafe(12)
            self.add_event("estop", "解除预览急停" if release else "预览急停已锁存", "preview")
            return 200, {"ok": True, "estop_latched": self.preview_stop, "epoch": self.safety_epoch}

    def voice(self, body):
        cmd, mode = body.get("text"), body.get("mode", "preview")
        if not isinstance(cmd, str) or not cmd.strip() or len(cmd) > 240 or mode not in ("live", "preview"):
            raise APIError(400, "请输入 1–240 字符的消息")
        if mode == "live":
            safety = self.check_live_safety()
            if not safety["available"]:
                raise APIError(503, "实车急停状态无法确认")
            if safety["latched"]:
                raise APIError(423, "实车急停已锁存")
        status = self.bridge.publish("voice", cmd.strip()) if mode == "live" else "preview"
        with self.lock:
            self.add_event("voice", cmd.strip(), mode)
        return {"ok": True, "status": status, "text": cmd.strip()}

    def evaluate(self, body):
        experiment, code = body.get("experiment"), body.get("code")
        if not isinstance(experiment, str) or experiment not in LABS or not isinstance(code, str) or len(code) > 8_000:
            raise APIError(400, "实验或代码格式无效")
        tuning = body.get("tuning", {})
        if not isinstance(tuning, dict):
            raise APIError(400, "调参格式无效")
        clean_tuning = {}
        for name, (low, high, default) in TUNING.items():
            val = tuning.get(name, default)
            if not isinstance(val, (int, float)) or isinstance(val, bool) or not low <= val <= high:
                raise APIError(400, f"{name} 超出实验范围")
            clean_tuning[name] = val
        request = {"experiment": experiment, "code": code, "tuning": clean_tuning}
        source = body.get("source", "replay")
        if source not in ("replay", "live"):
            raise APIError(400, "未知实验数据源")
        if source == "live":
            topics = self.snapshot()["ros"]["topics"]
            planned = topics.get("trajectory", {})
            pose = topics.get("pose", {})
            if experiment != "pursuit" or planned.get("age_s", 100) > 1.5 or pose.get("age_s", 100) > 1.5:
                raise APIError(503, "实时影子实验需要近期的地图位姿和参考轨迹")
            plan = planned.get("data", {})
            points = plan.get("selected")
            if plan.get("frame_id") != "map" or not isinstance(points, list):
                raise APIError(503, "实时参考轨迹需要 map 坐标系")
            step = max(1, math.ceil(len(points) / 160))
            request["live"] = {"path": points[::step], "pose": [pose["data"][key] for key in ("x", "y", "yaw")]}
        if not self.eval_slots.acquire(blocking=False):
            raise APIError(429, "评测队列已满")
        try:
            env = {key: os.environ[key] for key in ("PATH", "LANG") if key in os.environ}
            env.update(OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1", VECLIB_MAXIMUM_THREADS="1")
            sandbox = shutil.which("bwrap")
            if not sandbox:
                raise APIError(503, "评测隔离器不可用")
            command = [sandbox, "--unshare-all", "--die-with-parent", "--new-session",
                       "--ro-bind", "/usr", "/usr", "--symlink", "usr/lib", "/lib",
                       "--symlink", "usr/bin", "/bin", "--dev", "/dev", "--proc", "/proc",
                       "--ro-bind", str(ROOT / "expo_teaching.py"), "/lab.py",
                       "--chdir", "/", "/usr/bin/python3", "-IB", "/lab.py"]
            result = subprocess.run(command, input=json.dumps(request),
                                    stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True,
                                    timeout=4, cwd=ROOT, env=env)
            if result.returncode != 0:
                raise APIError(422, "评测达到资源上限或运行异常")
            output = json.loads(result.stdout)
        except subprocess.TimeoutExpired as exc:
            raise APIError(422, "评测超过总时限") from exc
        except (OSError, ValueError) as exc:
            raise APIError(503, "无法启动隔离评测") from exc
        finally:
            self.eval_slots.release()
        if not output.get("ok"):
            raise APIError(422, output.get("error", "评测失败"))

        output["leaderboard_eligible"] = bool(output["leaderboard_eligible"]) and all(
            clean_tuning[name] == bounds[2] for name, bounds in TUNING.items()
        )
        if output["leaderboard_eligible"]:
            with self.lock:
                now = time.monotonic()
                self.evaluations = {key: val for key, val in self.evaluations.items() if now < val[0]}
                if len(self.evaluations) >= 200:
                    self.evaluations.pop(next(iter(self.evaluations)))
                token = secrets.token_urlsafe(24)
                self.evaluations[token] = (now + 900, experiment, output["scores"])
                output["evaluation_id"] = token
        return output

    def leaderboard(self, body=None):
        if body is not None:
            token, name = body.get("evaluation_id"), body.get("name")
            if not isinstance(token, str) or not isinstance(name, str) or not 1 <= len(name.strip()) <= 28:
                raise APIError(400, "需要评测凭证和 1–28 字符的显示名称")
            with self.lock:
                evaluation = self.evaluations.get(token)
                if not evaluation or time.monotonic() >= evaluation[0]:
                    raise APIError(409, "评测凭证失效，请重新运行标准回放评测")
                _, experiment, scores = evaluation
                score = round(sum(scores[key] for key in ("tracking", "smoothness", "safety", "latency")) / 4, 1)
                self.db.parent.mkdir(parents=True, exist_ok=True)
                with sqlite3.connect(self.db) as connection:
                    connection.execute("CREATE TABLE IF NOT EXISTS scores "
                                       "(experiment TEXT, name TEXT, score REAL, latency REAL, "
                                       "PRIMARY KEY(experiment,name))")
                    connection.execute("INSERT INTO scores VALUES (?,?,?,?) "
                                       "ON CONFLICT(experiment,name) DO UPDATE SET score=excluded.score, latency=excluded.latency "
                                       "WHERE excluded.score > scores.score",
                                       (experiment, name.strip(), score, scores["latency_ms"]))
                self.evaluations.pop(token, None)
        leaders = []
        if self.db.exists():
            with sqlite3.connect(self.db) as connection:
                for experiment in LABS:
                    leaders.extend(connection.execute("SELECT experiment,name,score,latency FROM scores "
                                                      "WHERE experiment=? ORDER BY score DESC, latency LIMIT 10",
                                                      (experiment,)))
        return {"ok": True, "leaders": [dict(zip(("experiment", "name", "score", "latency_ms"), row))
                                         for row in leaders]}


def handler_for(state, page):
    class ConsoleHandler(BaseHTTPRequestHandler):
        server_version = "VoxGuardExpo/1"

        def _send(self, status, body, kind):
            self.send_response(status)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Referrer-Policy", "same-origin")
            self.send_header("Content-Security-Policy", "default-src 'self'; img-src 'self' data: blob:; "
                             "style-src 'self'; script-src 'self'; object-src 'none'; frame-ancestors 'none'; base-uri 'none'")
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def _json(self, status, value):
            self._send(status, json.dumps(value, ensure_ascii=False, allow_nan=False).encode(),
                       "application/json; charset=utf-8")

        def setup(self):
            super().setup()
            self.connection.settimeout(8)

        def _operator(self):
            address = ipaddress.ip_address(self.client_address[0])
            if not (address.is_loopback or address in TAILNET_V4):
                raise APIError(403, "实车操作请通过 Tailscale 登录")
            header = self.headers.get("Authorization", "")
            if not state.args.operator_token or not secrets.compare_digest(
                header.encode(), ("Bearer " + state.args.operator_token).encode()
            ):
                raise APIError(401, "请输入展览操作员口令")

        def _get_media(self, target):
            if not state.media_slots.acquire(blocking=False):
                raise APIError(429, "视频请求过多")
            try:
                with state.legacy_open(target) as response:
                    kind = response.headers.get_content_type()
                    data = response.read(2_000_001)
                if kind not in ("image/jpeg", "image/png") or len(data) > 2_000_000:
                    raise APIError(503, "没有有效的画面帧")
                self._send(200, data, kind)
            except (OSError, URLError) as exc:
                raise APIError(503, "画面暂不可用") from exc
            finally:
                state.media_slots.release()

        def do_GET(self):
            url = urlsplit(self.path)
            path = url.path
            try:
                if path == "/api/state":
                    self._json(200, state.snapshot())
                elif page == "teaching" and path == "/api/teaching/templates":
                    from expo_teaching import TEMPLATES
                    self._json(200, {"ok": True, "templates": TEMPLATES,
                                     "tuning": {name: {"min": val[0], "max": val[1], "default": val[2]}
                                                for name, val in TUNING.items()}})
                elif page == "teaching" and path == "/api/teaching/leaderboard":
                    self._json(200, state.leaderboard())
                elif page == "expo" and path == "/api/exhibition/maps":
                    self._json(200, state.map_catalog())
                elif page == "expo" and path == "/api/map/semantics":
                    self._json(200, state.get_semantics())
                elif page == "expo" and path in CAMERA_PATHS:
                    self._get_media(CAMERA_PATHS[path])
                elif page == "expo" and path == "/api/map/saved":
                    name = parse_qs(url.query).get("name", [""])[0]
                    if not MAP_NAME.fullmatch(name):
                        raise APIError(400, "无效地图名")
                    self._get_media("/api/maps/preview?name=" + quote(name))
                elif page == "expo" and path == "/api/camera/anchor":
                    frame = parse_qs(url.query).get("id", [""])[0]
                    if not re.fullmatch(r"[0-9]{1,32}", frame):
                        raise APIError(400, "无效推理帧")
                    self._get_media("/api/camera/anchor.jpg?id=" + frame)
                elif path == "/" or path in SAME_ORIGIN_ASSETS:
                    asset = STATIC / (f"{page}.html" if path == "/" else SAME_ORIGIN_ASSETS[path])
                    kind = mimetypes.guess_type(asset.name)[0] or "application/octet-stream"
                    content = asset.read_bytes()
                    if path == "/":
                        content = content.replace(b'data-port="8080"', f'data-port="{state.args.exhibition_port}"'.encode())
                        content = content.replace(b'data-port="8081"', f'data-port="{state.args.teaching_port}"'.encode())
                    self._send(200, content, kind + "; charset=utf-8")
                else:
                    self._json(404, {"ok": False, "error": "接口不存在"})
            except APIError as exc:
                self._json(exc.status, {"ok": False, "error": str(exc)})

        def do_POST(self):
            path = urlsplit(self.path).path
            try:
                origins = self.headers.get_all("Origin", [])
                if origins and (
                    len(origins) != 1 or urlsplit(origins[0]).scheme not in ("http", "https")
                    or urlsplit(origins[0]).netloc.lower() != self.headers.get("Host", "").lower()
                ):
                    raise APIError(403, "请从当前页面提交")
                if self.headers.get_content_type() != "application/json":
                    raise APIError(415, "需要 application/json")
                size = int(self.headers.get("Content-Length", "0"))
                if not 1 <= size <= MAX_BODY:
                    raise APIError(413, "请求长度超出限制")
                self.connection.settimeout(5)
                body = json.loads(self.rfile.read(size))
                if not isinstance(body, dict):
                    raise APIError(400, "请求必须是 JSON 对象")
                routes = ({
                    "/api/exhibition/scenario": state.set_scenario, "/api/system/profile": state.set_profile,
                    "/api/exhibition/voice": state.voice, "/api/exhibition/action": state.operator_action,
                    "/api/map/semantics": state.save_semantics,
                } if page == "expo" else {
                    "/api/teaching/evaluate": state.evaluate, "/api/teaching/leaderboard": state.leaderboard,
                })
                observe = path == "/api/exhibition/scenario" and body.get("id") in ("slam", "cruise")
                if page == "expo" and (path == "/api/exhibition/action" or (
                    path in ("/api/exhibition/scenario", "/api/exhibition/voice", "/api/exhibition/estop")
                    and body.get("mode") == "live" and not observe
                )):
                    self._operator()
                if (path == "/api/exhibition/action" and body.get("motion_confirmed") is True
                        and not ipaddress.ip_address(self.client_address[0]).is_loopback):
                    raise APIError(403, "实车执行限 Orin 本机，远程可预览规划")
                if path in routes:
                    self._json(200, routes[path](body))
                elif page == "expo" and path == "/api/exhibition/estop":
                    status, value = state.estop(body)
                    self._json(status, value)
                else:
                    self._json(404, {"ok": False, "error": "接口不存在"})
            except APIError as exc:
                self._json(exc.status, {"ok": False, "error": str(exc)})
            except (ValueError, RecursionError, TimeoutError):
                self._json(400, {"ok": False, "error": "无效的 JSON 请求"})

    return ConsoleHandler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--exhibition-port", type=int, default=8080)
    parser.add_argument("--teaching-port", type=int, default=8081)
    parser.add_argument("--legacy-url", help="Loopback URL of existing web_console ROS / safety backend")
    parser.add_argument("--no-ros", action="store_true")
    parser.add_argument("--data", type=Path, default=ROOT / ".expo-data")
    parser.add_argument("--operator-token-file", type=Path)
    args = parser.parse_args()
    args.operator_token = args.operator_token_file.read_text().strip() if args.operator_token_file else ""
    if args.operator_token_file and len(args.operator_token) < 24:
        parser.error("operator token must contain at least 24 characters")
    if args.legacy_url:
        url = urlsplit(args.legacy_url)
        if (url.scheme != "http" or url.hostname not in ("127.0.0.1", "::1")
                or url.username or url.password or not url.port
                or url.path not in ("", "/") or url.query or url.fragment
                or url.port in (args.exhibition_port, args.teaching_port)):
            parser.error("--legacy-url must be a separate localhost HTTP listener")
        args.legacy_url = args.legacy_url.rstrip("/")
    state = ExpoState(args)
    servers = []
    try:
        for page, port in (("expo", args.exhibition_port), ("teaching", args.teaching_port)):
            servers.append(ThreadingHTTPServer((args.host, port), handler_for(state, page)))
    except OSError as exc:
        for server in servers:
            server.server_close()
        parser.exit(1, f"Could not bind both ports: {exc}\n")
    for server in servers:
        threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f"Exhibition :{args.exhibition_port}, teaching :{args.teaching_port}", flush=True)
    try:
        signal.signal(signal.SIGTERM, lambda *_: state.closing.set())
        state.closing.wait()
    except KeyboardInterrupt:
        pass
    finally:
        state.closing.set()
        state.bridge.stop.set()
        for server in servers:
            server.shutdown()
            server.server_close()


if __name__ == "__main__":
    main()
