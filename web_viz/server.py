#!/usr/bin/env python3
"""Jetson Orin Nano Interactive Autonomous Driving Web Console (SLAM + Lane + YOLO + FSM + Tuning + Control)."""
import argparse
from collections import deque
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import signal
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import String
import tf2_ros
import sys
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'voice_ai'))
from module_manager import ModuleManager
from uart_monitor import UartLiveMonitor
from ai_copilot import HybridAICopilot
from tts_speaker import HybridTTSSpeaker


ROOT_DIR = Path(__file__).resolve().parent.parent
STATIC_DIR = Path(__file__).resolve().parent / "static"
PARAMS_FILE = ROOT_DIR / "config" / "runtime_params.json"
VOICE_RULES_FILE = ROOT_DIR / "voice_ai" / "custom_rules.json"

DEFAULT_PARAMS = {
    "roi_top_ratio": 0.56,
    "mask_thresh": 0.45,
    "kp": 1.2,
    "kd": 0.15,
    "base_speed": 0.25,
    "stop_dist_m": 0.25,
    "avoid_dist_m": 0.55,
    "enable_yolo": True,
    "yolo_conf": 0.35,
}


def quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def make_placeholder_jpeg(text: str = "Waiting for /lane/image_overlay ...") -> bytes:
    img = np.full((360, 640, 3), (24, 29, 42), dtype=np.uint8)
    cv2.putText(img, "JETSON ORIN NANO - VISION FEED", (135, 160),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (56, 189, 248), 2, cv2.LINE_AA)
    cv2.putText(img, text, (145, 205),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (148, 163, 184), 1, cv2.LINE_AA)
    ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
    return buf.tobytes() if ok else b""


class RateTracker:
    def __init__(self, window_s: float = 3.0):
        self.window_s = window_s
        self.times = deque()

    def tick(self, now: float | None = None):
        now = time.monotonic() if now is None else now
        self.times.append(now)
        self._prune(now)

    def _prune(self, now: float):
        cutoff = now - self.window_s
        while self.times and self.times[0] < cutoff:
            self.times.popleft()

    def hz(self) -> float:
        now = time.monotonic()
        self._prune(now)
        if len(self.times) < 2:
            return 0.0
        span = self.times[-1] - self.times[0]
        return round((len(self.times) - 1) / span, 2) if span > 1e-3 else 0.0


class WebVizNode(Node):
    def __init__(self):
        super().__init__("jetson_web_viz")
        self.lock = threading.RLock()
        self.mod_mgr = ModuleManager(ROOT_DIR)
        self.uart_mon = UartLiveMonitor("auto", 115200)
        self.copilot = HybridAICopilot(ROOT_DIR / 'config' / 'ai_copilot.json')
        self.tts = HybridTTSSpeaker(card='plughw:0,0', config_path=ROOT_DIR / 'config' / 'tts_config.json')
        self.chat_feed = deque(maxlen=40)
        self.chat_seq = 0
        self._last_voice_cmd = ''
        self._last_voice_reply = ''

        self.map_png: bytes | None = None
        self.map_raw = None
        self.map_meta: dict = {
            "available": False, "width": 0, "height": 0,
            "resolution": 0.05, "origin_x": 0.0, "origin_y": 0.0, "version": 0,
        }
        self.pose: dict = {"available": False, "x": 0.0, "y": 0.0, "yaw": 0.0, "source": "none"}
        self.scan_points: list = []
        self.scan_topic: str = "none"
        self.last_scan_ts: float = 0.0
        self.lane_jpeg: bytes | None = None
        self.csi_jpeg: bytes | None = None
        self.last_csi_ts = 0.0
        self.rate_csi = RateTracker()
        self.csi_flip = 0
        self.ros_c63a = None
        self.ros_c63a_ts = 0.0
        self.ros_c63a_cnt = 0
        self.csi_placeholder = make_placeholder_jpeg("CAM1 (CSI) OFF - Toggle in Vision Card")
        self.last_lane_ts: float = 0.0
        self.lane_info: dict = {}
        self.detections: dict = {}
        self.voice: dict = {"mic_active": False, "mic_level": 0.0, "ch340_ok": False, "last_cmd": "--", "last_hex": "--", "last_reply": "--"}
        self.autonomy: dict = {
            "fsm_state": "MANUAL", "mode": "MANUAL", "estop": False, "lidar_brake": False,
            "reason": "等待决策节点", "linear_m_s": 0.0, "angular_rad_s": 0.0,
            "front_min_cm": None, "stop_dist_cm": 25.0, "uart_mode": "MOCK", "uart_hex": "--",
        }
        self.params: dict = dict(DEFAULT_PARAMS)
        if PARAMS_FILE.is_file():
            try:
                self.params.update(json.loads(PARAMS_FILE.read_text(encoding="utf-8")))
            except Exception:
                pass

        self.rate_scan = RateTracker()
        self.rate_map = RateTracker()
        self.rate_lane = RateTracker()

        map_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1,
            reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        img_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=2,
            reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
        )

        self.create_subscription(OccupancyGrid, "/map", self._on_map, map_qos)
        self.create_subscription(LaserScan, "/scan_slam", lambda m: self._on_scan(m, "/scan_slam"), qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/scan", lambda m: self._on_scan(m, "/scan"), qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, "/pose", self._on_pose, 10)
        self.create_subscription(Image, "/lane/image_overlay", self._on_lane_image, img_qos)
        self.create_subscription(Image, "/csi/image_overlay", self._on_csi_image, img_qos)
        self.create_subscription(String, "/lane/info", self._on_lane_info, 10)
        self.create_subscription(String, "/vision/detections", self._on_detections, 10)
        self.create_subscription(String, "/autonomy/state", self._on_autonomy, 10)
        self.create_subscription(String, "/c63a/status", self._on_c63a_status, 10)

        self.pub_control = self.create_publisher(String, "/web/control", 10)
        self.pub_params = self.create_publisher(String, "/web/params", 10)
        self.pub_voice_sim = self.create_publisher(String, "/voice/sim_cmd", 10)
        self.create_subscription(String, "/voice/state", self._on_voice, 10)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_timer(0.2, self._poll_tf)
        self.create_timer(2.0, self._broadcast_params)

    def _broadcast_params(self):
        with self.lock:
            payload = json.dumps(self.params)
        m = String(); m.data = payload; self.pub_params.publish(m)

    def send_control(self, data: dict):
        m = String(); m.data = json.dumps(data); self.pub_control.publish(m)

    def update_params(self, data: dict, save: bool = False) -> dict:
        with self.lock:
            for k, v in data.items():
                if k in DEFAULT_PARAMS:
                    self.params[k] = type(DEFAULT_PARAMS[k])(v)
            current = dict(self.params)
        if save:
            PARAMS_FILE.parent.mkdir(parents=True, exist_ok=True)
            PARAMS_FILE.write_text(json.dumps(current, indent=2), encoding="utf-8")
        m = String(); m.data = json.dumps(current); self.pub_params.publish(m)
        return current

    def _on_map(self, msg: OccupancyGrid):
        w, h = int(msg.info.width), int(msg.info.height)
        if w <= 0 or h <= 0:
            return
        grid = np.asarray(msg.data, dtype=np.int16).reshape((h, w))
        rgb = np.full((h, w, 3), (30, 41, 59), dtype=np.uint8)
        rgb[(grid >= 0) & (grid < 50)] = (226, 232, 240)
        rgb[grid >= 50] = (15, 23, 42)
        raw_copy = grid.copy()
        ok, buf = cv2.imencode(".png", np.flipud(rgb))
        if not ok:
            return
        with self.lock:
            self.map_png = buf.tobytes()
            self.map_raw = raw_copy
            self.map_meta = {
                "available": True, "width": w, "height": h,
                "resolution": float(msg.info.resolution),
                "origin_x": float(msg.info.origin.position.x),
                "origin_y": float(msg.info.origin.position.y),
                "version": self.map_meta.get("version", 0) + 1,
            }
            self.rate_map.tick()

    def _on_scan(self, msg: LaserScan, topic_name: str):
        now = time.monotonic()
        with self.lock:
            if topic_name == "/scan" and self.scan_topic == "/scan_slam" and (now - self.last_scan_ts) < 2.0:
                return
        ranges = np.asarray(msg.ranges, dtype=np.float32)
        n = len(ranges)
        if n == 0:
            return
        step = max(1, n // 360)
        idx = np.arange(0, n, step)
        r = ranges[idx]
        valid = np.isfinite(r) & (r >= max(0.02, msg.range_min)) & (r <= msg.range_max)
        angles = msg.angle_min + idx[valid] * msg.angle_increment
        rv = r[valid]
        pts = [[round(float(x), 3), round(float(y), 3)] for x, y in zip(rv * np.cos(angles), rv * np.sin(angles))]
        with self.lock:
            self.scan_points = pts
            self.scan_topic = topic_name
            self.last_scan_ts = now
            self.rate_scan.tick(now)

    def _on_pose(self, msg: PoseWithCovarianceStamped):
        p = msg.pose.pose.position
        with self.lock:
            self.pose = {"available": True, "x": round(float(p.x), 3), "y": round(float(p.y), 3),
                         "yaw": round(quat_to_yaw(msg.pose.pose.orientation), 4), "source": "/pose"}

    def _poll_tf(self):
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_link", rclpy.time.Time())
            t = tf.transform.translation
            with self.lock:
                self.pose = {"available": True, "x": round(float(t.x), 3), "y": round(float(t.y), 3),
                             "yaw": round(quat_to_yaw(tf.transform.rotation), 4), "source": "tf(map->base_link)"}
        except Exception:
            pass

    def _on_lane_image(self, msg: Image):
        try:
            enc = (msg.encoding or "bgr8").lower()
            h, w = int(msg.height), int(msg.width)
            if enc in ("bgr8", "rgb8"):
                arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((h, w, 3))
                if enc == "rgb8":
                    arr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
            else:
                return
            ok, buf = cv2.imencode(".jpg", arr, [int(cv2.IMWRITE_JPEG_QUALITY), 76])
            if ok:
                now = time.monotonic()
                with self.lock:
                    self.lane_jpeg = buf.tobytes()
                    self.last_lane_ts = now
                    self.rate_lane.tick(now)
        except Exception:
            pass

    def _on_lane_info(self, msg: String):
        try:
            with self.lock:
                self.lane_info = json.loads(msg.data)
        except Exception:
            pass

    def _on_detections(self, msg: String):
        try:
            with self.lock:
                self.detections = json.loads(msg.data)
        except Exception:
            pass


    def push_chat(self, role: str, content: str, source: str = ""):
        txt = (content or "").strip()
        if not txt:
            return
        ts = time.strftime("%H:%M:%S")
        with self.lock:
            self.chat_seq += 1
            self.chat_feed.append({
                "seq": self.chat_seq,
                "time": ts,
                "role": role,      # user | assistant | system
                "source": source,  # 🎙语音 | ⌨网页 | ⚡离线 | 🤖云端 | ⚙系统
                "content": txt,
            })

    def clear_chat(self):
        with self.lock:
            self.chat_feed.clear()
            self.chat_seq += 1

    def _on_voice(self, msg: String):
        try:
            v = json.loads(msg.data)
            with self.lock:
                self.voice = v
            cmd = str(v.get("last_cmd", "")).strip()
            rep = str(v.get("last_reply", "")).strip()
            if cmd and cmd != self._last_voice_cmd:
                self._last_voice_cmd = cmd
                # 忽略纯待命/ASR重复（ASR会在/api/ai/chat里立刻写入更完整的记录）
                if not any(k in cmd for k in ("等待唤醒", "🎙 你说:", "🎙 识别:", "正在思考")):
                    if "正在聆听" in cmd or "唤醒" in cmd:
                        self.push_chat("system", cmd, "🎙唤醒")
                    elif "退出唤醒" not in cmd and "无人说话" not in cmd:
                        self.push_chat("user", cmd, "⚡离线词")
            if rep and rep != self._last_voice_reply:
                self._last_voice_reply = rep
                if rep.startswith("播报:") or rep.startswith("发送:"):
                    self.push_chat("assistant", rep, "🔊模块播报")
        except Exception:
            pass

    def send_voice_cmd(self, text: str):
        m = String(); m.data = text; self.pub_voice_sim.publish(m)

    def _on_c63a_status(self, msg: String):
        try:
            d = json.loads(msg.data)
            fl = int(d.get("flags", 0))
            with self.lock:
                self.ros_c63a_cnt += 1
                self.ros_c63a_ts = time.monotonic()
                self.ros_c63a = {
                    "active": True,
                    "mode": d.get("mode_name", "--"),
                    "voltage_v": round(float(d.get("mv", 0)) / 1000.0, 2),
                    "flags": fl,
                    "imu_valid": bool(fl & 0x20),
                    "estop_latch": bool(fl & 0x40),
                    "batt_latch": bool(fl & 0x80),
                    "gyro": [round(float(v), 3) for v in d.get("gyro", [0, 0, 0])],
                    "acc": [round(float(v), 3) for v in d.get("acc", [0, 0, 0])],
                    "counts": {"imu": int(d.get("imu_hz", 0)), "status": self.ros_c63a_cnt, "legacy": 0, "debug": 0},
                    "source": "ros2:/c63a/status",
                }
        except Exception:
            pass

    def _on_autonomy(self, msg: String):
        try:
            with self.lock:
                self.autonomy = json.loads(msg.data)
        except Exception:
            pass

    def _get_merged_uart_mon(self) -> dict:
        um = self.uart_mon.get_status()
        with self.lock:
            if self.ros_c63a is not None and (time.monotonic() - self.ros_c63a_ts) < 2.5:
                um["c63a"] = dict(self.ros_c63a)
        return um

    def get_status(self) -> dict:
        now = time.monotonic()
        with self.lock:
            scan_fresh = (now - self.last_scan_ts) < 3.0
            lane_fresh = (now - self.last_lane_ts) < 3.0
            return {
                "timestamp": round(time.time(), 2),
                "map": dict(self.map_meta),
                "pose": dict(self.pose),
                "scan": {"topic": self.scan_topic, "fresh": scan_fresh,
                         "points": self.scan_points if scan_fresh else []},
                "rates": {"scan_hz": self.rate_scan.hz(), "map_hz": self.rate_map.hz(), "lane_hz": self.rate_lane.hz()},
                "lane_fresh": lane_fresh,
                "lane_info": dict(self.lane_info),
                "detections": dict(self.detections),
                "autonomy": dict(self.autonomy),
                "voice": dict(self.voice),
                "params": dict(self.params),
                "modules": self.mod_mgr.get_all_status(),
                "csi": self.get_csi_status(),
                "uart_mon": self._get_merged_uart_mon(),
                "ai_status": self.copilot.get_status(),
                "tts_config": self.tts.get_config(),
                "chat_seq": self.chat_seq,
                "chat_feed": list(self.chat_feed),
            }

    def save_map(self, name: str = "") -> dict:
        with self.lock:
            if self.map_raw is None or not self.map_meta.get("available"):
                return {"ok": False, "error": "当前还没有可用的地图数据，请先开启建图等待出图"}
            grid = self.map_raw.copy()
            meta = dict(self.map_meta)
        maps_dir = ROOT_DIR / "maps"
        maps_dir.mkdir(parents=True, exist_ok=True)
        tag = "".join(c for c in (name or "") if c.isalnum() or c in ("-", "_")) or time.strftime("map_%Y%m%d_%H%M%S")
        pgm_path = maps_dir / f"{tag}.pgm"
        yaml_path = maps_dir / f"{tag}.yaml"
        pgm = np.full(grid.shape, 205, dtype=np.uint8)
        pgm[(grid >= 0) & (grid < 25)] = 254
        pgm[grid >= 65] = 0
        cv2.imwrite(str(pgm_path), np.flipud(pgm))
        yaml_txt = (
            f"image: {pgm_path.name}\n"
            f"mode: trinary\n"
            f"resolution: {meta['resolution']:.6f}\n"
            f"origin: [{meta['origin_x']:.6f}, {meta['origin_y']:.6f}, 0.0]\n"
            f"negate: 0\n"
            f"occupied_thresh: 0.65\n"
            f"free_thresh: 0.25\n"
        )
        yaml_path.write_text(yaml_txt, encoding="utf-8")
        return {"ok": True, "name": tag, "pgm": str(pgm_path), "yaml": str(yaml_path), "size": f"{meta['width']}x{meta['height']}"}

    def get_map_png(self) -> bytes | None:
        with self.lock:
            return self.map_png

    def get_lane_jpeg(self) -> bytes | None:
        now = time.monotonic()
        with self.lock:
            if self.lane_jpeg is not None and (now - self.last_lane_ts) < 5.0:
                return self.lane_jpeg
            return None

    def _on_csi_image(self, msg: Image):
        try:
            arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, 3))
            if msg.encoding == "rgb8":
                arr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
            ok, buf = cv2.imencode(".jpg", arr, [int(cv2.IMWRITE_JPEG_QUALITY), 78])
            if ok:
                with self.lock:
                    self.csi_jpeg = buf.tobytes()
                    self.last_csi_ts = time.monotonic()
                    self.rate_csi.tick()
        except Exception:
            pass

    def get_csi_jpeg(self) -> bytes:
        now = time.monotonic()
        with self.lock:
            if self.csi_jpeg is not None and (now - self.last_csi_ts) < 4.0:
                return self.csi_jpeg
            return self.csi_placeholder

    def get_csi_status(self) -> dict:
        now = time.monotonic()
        with self.lock:
            fresh = (now - self.last_csi_ts) < 3.0 and self.csi_jpeg is not None
            return {
                "connected": fresh,
                "sensor_id": 0 if fresh else None,
                "fps": self.rate_csi.hz() if fresh else 0.0,
                "flip_method": self.csi_flip,
                "error": "" if fresh else "CAM1 已关闭或启动中",
            }

    def update_csi_config(self, cfg: dict) -> dict:
        if "flip_method" in cfg:
            fm = int(cfg["flip_method"])
            if fm in (0, 2):
                with self.lock:
                    self.csi_flip = fm
                self.update_params({"csi_flip": fm})
        if cfg.get("reconnect"):
            self.mod_mgr.stop_module("vision_csi")
            time.sleep(0.4)
            self.mod_mgr.start_module("vision_csi")
        return self.get_csi_status()


def make_handler(ros_node: WebVizNode):
    placeholder = make_placeholder_jpeg()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            return

        def _send_json(self, obj, code=HTTPStatus.OK):
            payload = json.dumps(obj).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(payload)))
            self.end_headers()
            self.wfile.write(payload)

        def do_GET(self):
            path = self.path.split("?", 1)[0]
            if path in ("/", "/index.html"):
                html = (STATIC_DIR / "index.html").read_bytes()
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(html)))
                self.end_headers()
                self.wfile.write(html)
            elif path == "/api/status":
                self._send_json(ros_node.get_status())
            elif path == "/api/params":
                self._send_json(ros_node.get_status()["params"])
            elif path == "/api/modules":
                self._send_json(ros_node.mod_mgr.get_all_status())
            elif path == "/api/voice/rules":
                rules = json.loads(VOICE_RULES_FILE.read_text(encoding="utf-8")) if VOICE_RULES_FILE.is_file() else []
                self._send_json({"ok": True, "rules": rules})
            elif path == "/api/map.png":
                png = ros_node.get_map_png()
                if png is None:
                    self.send_response(HTTPStatus.NO_CONTENT)
                    self.end_headers()
                    return
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "image/png")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(png)))
                self.end_headers()
                self.wfile.write(png)
            elif path == "/video_feed":
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                try:
                    while True:
                        jpg = ros_node.get_lane_jpeg()
                        frame = jpg if jpg is not None else placeholder
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n")
                        self.wfile.write(f"Content-Length: {len(frame)}\r\n\r\n".encode("ascii"))
                        self.wfile.write(frame)
                        self.wfile.write(b"\r\n")
                        time.sleep(0.05 if jpg is not None else 0.5)
                except (BrokenPipeError, ConnectionResetError):
                    pass
            elif path == "/video_feed_csi":
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                try:
                    while True:
                        frame = ros_node.get_csi_jpeg()
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n")
                        self.wfile.write(f"Content-Length: {len(frame)}\r\n\r\n".encode("ascii"))
                        self.wfile.write(frame)
                        self.wfile.write(b"\r\n")
                        time.sleep(0.045 if ros_node.get_csi_status()['connected'] else 0.5)
                except (BrokenPipeError, ConnectionResetError):
                    pass
            else:
                self.send_error(HTTPStatus.NOT_FOUND)

        def do_POST(self):
            path = self.path.split("?", 1)[0]
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(length) if length > 0 else b"{}"
            try:
                body = json.loads(raw.decode("utf-8"))
            except Exception:
                self._send_json({"ok": False, "error": "invalid json"}, HTTPStatus.BAD_REQUEST)
                return
            if path == "/api/voice":
                val = body.get("text", "")
                ros_node.send_voice_cmd(json.dumps(val) if isinstance(val, dict) else str(val))
                self._send_json({"ok": True})
            elif path == "/api/tts/config":
                cfg = ros_node.tts.update_config(body)
                self._send_json({"ok": True, "tts_config": cfg})
            elif path == "/api/uart/send":
                mode = str(body.get("mode", "chassis"))
                if mode == "structured":
                    r = ros_node.uart_mon.send_structured(
                        int(body.get("state", 1)),
                        int(body.get("flags", 3)),
                        int(body.get("vx", 0)),
                        int(body.get("vy", 0)),
                        int(body.get("steer", 0)),
                    )
                elif mode == "chassis":
                    r = ros_node.uart_mon.send_chassis_test(
                        int(body.get("lin", 150)), int(body.get("ang", -50)), int(body.get("flags", 1))
                    )
                elif mode == "burst":
                    r = ros_node.uart_mon.send_loopback_burst(int(body.get("count", 5)))
                else:
                    r = ros_node.uart_mon.send_custom(mode, str(body.get("data", "")))
                self._send_json(r)
            elif path == "/api/uart/port":
                r = ros_node.uart_mon.set_port(str(body.get("port", "auto")), body.get("baud"))
                self._send_json(r)
            elif path == "/api/uart/periodic":
                if body.get("action") == "stop":
                    self._send_json(ros_node.uart_mon.periodic_stop())
                else:
                    self._send_json(ros_node.uart_mon.periodic_start(str(body.get("data", "")), float(body.get("interval", 0.1))))
            elif path == "/api/map/save":
                self._send_json(ros_node.save_map(str(body.get("name", ""))))
            elif path == "/api/uart/clear":
                ros_node.uart_mon.clear()
                self._send_json({"ok": True})
            elif path == "/api/csi/config":
                st = ros_node.update_csi_config(body)
                self._send_json({"ok": True, "csi": st})
            elif path == "/api/chat/clear":
                ros_node.clear_chat()
                self._send_json({"ok": True})
            elif path == "/api/tts/test":
                ros_node.tts.speak_async(str(body.get("text", "你好，这是当前云端音色与音量试听。")), force=True)
                self._send_json({"ok": True})
            elif path == "/api/ai/config":
                st = ros_node.copilot.update_config(body)
                self._send_json({"ok": True, "ai_status": st})
            elif path == "/api/ai/chat":
                user_text = str(body.get("text", "")).strip()
                if not user_text:
                    self._send_json({"ok": False, "error": "empty text"}, HTTPStatus.BAD_REQUEST)
                    return
                src_tag = "🎙语音" if body.get("from_voice", False) else "⌨网页"
                ros_node.push_chat("user", user_text, src_tag)
                st = ros_node.get_status()
                au, det, r = st.get("autonomy", {}), st.get("detections", {}), st.get("rates", {})
                vctx = {"fsm_state": au.get("fsm_state"), "mode": au.get("mode"), "front_min_cm": au.get("front_min_cm"),
                        "linear_m_s": au.get("linear_m_s"), "scan_hz": r.get("scan_hz"),
                        "has_red_light": det.get("has_red_light"), "has_stop_sign": det.get("has_stop_sign")}
                want_speak = bool(body.get("speak", True)) and ros_node.tts.get_config().get("enabled", True)
                if want_speak and body.get("from_voice", False):
                    ros_node.tts.play_filler()
                res = ros_node.copilot.chat(user_text, vctx)
                if res.get("ctrl"):
                    ros_node.send_control(res["ctrl"])
                mode_tag = "☁DeepSeek" if res.get("mode") == "CLOUD" else ("⚡Ollama" if res.get("mode") == "LOCAL_OLLAMA" else "🛡离线")
                ctrl_note = f"  [控车: {json.dumps(res['ctrl'], ensure_ascii=False)}]" if res.get("ctrl") else ""
                ros_node.push_chat("assistant", (res.get("reply") or "") + ctrl_note, mode_tag)
                if res.get("reply") and want_speak:
                    if body.get("speak_sync", False):
                        ros_node.tts.speak_sync(res["reply"])
                    else:
                        ros_node.tts.speak_async(res["reply"])
                else:
                    ros_node.tts.stop_filler()
                self._send_json(res)
            elif path == "/api/voice/rules":
                rules = body.get("rules", [])
                VOICE_RULES_FILE.parent.mkdir(parents=True, exist_ok=True)
                VOICE_RULES_FILE.write_text(json.dumps(rules, ensure_ascii=False, indent=2), encoding="utf-8")
                ros_node.send_voice_cmd("__RELOAD_RULES__")
                self._send_json({"ok": True, "count": len(rules)})
            elif path == "/api/control":
                ros_node.send_control(body)
                self._send_json({"ok": True, "control": body})
            elif path == "/api/params":
                save = bool(body.pop("save", False))
                updated = ros_node.update_params(body, save=save)
                self._send_json({"ok": True, "saved": save, "params": updated})
            elif path == "/api/modules":
                mod = str(body.get("module", ""))
                act = str(body.get("action", ""))
                if act == "start":
                    res = ros_node.mod_mgr.start_module(mod)
                elif act == "stop":
                    res = ros_node.mod_mgr.stop_module(mod)
                elif act == "set_mode" and mod == "slam":
                    res = ros_node.mod_mgr.set_slam_mode(str(body.get("mode", "normal")))
                else:
                    res = {"ok": False, "error": "invalid action"}
                self._send_json(res)
            else:
                self.send_error(HTTPStatus.NOT_FOUND)

    return Handler


def main():
    parser = argparse.ArgumentParser(description="Jetson Autonomous Driving Web Console")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8080)
    args = parser.parse_args()

    rclpy.init()
    node = WebVizNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()

    server = ThreadingHTTPServer((args.host, args.port), make_handler(node))

    def _handle_term(signum, frame):
        threading.Thread(target=server.shutdown, daemon=True).start()
    signal.signal(signal.SIGTERM, _handle_term)

    print(f"[web_viz] Serving interactive console on http://{args.host}:{args.port}", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
