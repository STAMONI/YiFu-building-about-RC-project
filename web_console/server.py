#!/usr/bin/env python3
"""Jetson Orin Nano Unified Autonomous Driving & VoxGuard Fast-Slow Brain Console (Port 8080)."""
from urllib.parse import parse_qs, unquote
import urllib.request
import os
import subprocess
import re
import base64
import binascii
import socket
import argparse
from collections import deque
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import fcntl
import json
import struct
import math
from pathlib import Path
import signal
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import CompressedImage, Image, Imu, LaserScan
from std_msgs.msg import String
import tf2_ros
import sys

VOXGUARD_DIR = Path(__file__).resolve().parent.parent
ROBOT_WS_DIR = Path("/home/nvidia/jetson_robot_ws")
ROOT_DIR = ROBOT_WS_DIR
STATIC_DIR = Path(__file__).resolve().parent / "static"
START_SCRIPT = VOXGUARD_DIR / "scripts" / "start_voxguard.sh"
RGB_TOPIC = os.environ.get("VOXGUARD_RGB_TOPIC", "/camera/color/image_raw")
PARAMS_FILE = ROOT_DIR / "config" / "runtime_params.json"
VOICE_RULES_FILE = ROOT_DIR / "voice_ai" / "custom_rules.json"

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(ROBOT_WS_DIR / "voice_ai"))
sys.path.insert(0, str(ROBOT_WS_DIR / "chassis_ctrl"))
from module_manager import ModuleManager
import cad_aligner
from nav_route_mixin import NavRouteMixin
from perception.traffic_light_detector import TrafficLightDetector
from perception.green_car_detector import GreenCarDetector
from steering_calibration import CENTER_CMD, calibrated_steer
from uart_monitor import UartLiveMonitor
from ai_copilot import HybridAICopilot
from tts_speaker import HybridTTSSpeaker


def read_orin_mem_info() -> dict:
    meminfo = Path("/proc/meminfo")
    if not meminfo.is_file():
        return {"total_gb": 7.4, "avail_gb": 1.7, "used_gb": 5.7, "source": "simulated"}
    vals = {}
    for line in meminfo.read_text(encoding="utf-8", errors="ignore").splitlines():
        parts = line.split()
        if len(parts) >= 2:
            vals[parts[0].rstrip(":")] = int(parts[1])
    total_gb = round(vals.get("MemTotal", 7759462) / 1048576.0, 2)
    avail_gb = round(vals.get("MemAvailable", 1782579) / 1048576.0, 2)
    used_gb = round(max(0.0, total_gb - avail_gb), 2)
    return {"total_gb": total_gb, "avail_gb": avail_gb, "used_gb": used_gb, "source": "proc"}


def read_orin_temp_c() -> float | None:
    try:
        temps = []
        for tz in Path("/sys/devices/virtual/thermal").glob("thermal_zone*/temp"):
            raw = tz.read_text(encoding="utf-8", errors="ignore").strip()
            if raw.isdigit():
                val = int(raw) / 1000.0
                if 10.0 <= val <= 115.0:
                    temps.append(val)
        return round(max(temps), 1) if temps else None
    except Exception:
        return None


def _pgrep_alive(pattern: str) -> bool:
    """Zero-fork /proc cmdline scan (avoids CUDA/TRT page-table copy overhead of pgrep fork)."""
    parts = [p for p in str(pattern or "").split("|") if p]
    if not parts:
        return False
    my_pid = os.getpid()
    try:
        for entry in os.listdir("/proc"):
            if not entry.isdigit():
                continue
            pid = int(entry)
            if pid == my_pid:
                continue
            try:
                raw = open(f"/proc/{pid}/cmdline", "rb").read()
                if not raw:
                    continue
                cmd = raw.replace(b"\x00", b" ").decode("utf-8", errors="ignore")
                if any(p in cmd for p in parts):
                    return True
            except OSError:
                continue
    except OSError:
        return False
    return False


def _vlm_health_ok() -> bool:
    try:
        with urllib.request.urlopen("http://127.0.0.1:11435/health", timeout=0.35) as resp:
            if resp.status == 200:
                return b"ok" in resp.read(128).lower()
    except Exception:
        pass
    return False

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


def _sock_outq(sock) -> int:
    try:
        return struct.unpack("I", fcntl.ioctl(sock.fileno(), 0x5411, b"\x00\x00\x00\x00"))[0]
    except Exception:
        return 0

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


def _detect_usb_alsa_card(default_dev: str = "plughw:3,0") -> str:
    """Auto-detect USB PnP Audio Device via `aplay -l`, overridable by VOXGUARD_ALSA_DEV."""
    env_dev = os.environ.get("VOXGUARD_ALSA_DEV", "").strip()
    if env_dev:
        return env_dev
    try:
        r = subprocess.run(["aplay", "-l"], capture_output=True, text=True, timeout=2.0)
        if r.returncode == 0:
            for line in (r.stdout or "").splitlines():
                if "USB PnP Audio" in line or "USB Audio" in line:
                    m = re.search(r"card\s+(\d+).*?device\s+(\d+)", line)
                    if m:
                        return f"plughw:{m.group(1)},{m.group(2)}"
    except Exception:
        pass
    return default_dev


class WebVizNode(NavRouteMixin, Node):
    def __init__(self):
        super().__init__("jetson_web_viz")
        self.lock = threading.RLock()
        self._sse_clients = 0
        self._sse_lock = threading.Lock()
        self.mod_mgr = ModuleManager(ROOT_DIR)
        self._topic_ts_map: dict[str, float] = {}
        self.mod_mgr.set_topic_active_fn(self._is_module_topic_active)
        self.uart_mon = UartLiveMonitor("auto", 115200)
        self.copilot = HybridAICopilot(ROOT_DIR / 'config' / 'ai_copilot.json')
        alsa_dev = _detect_usb_alsa_card()
        self.alsa_playback_dev = alsa_dev
        self.tts = HybridTTSSpeaker(card=alsa_dev, config_path=ROOT_DIR / 'config' / 'tts_config.json')
        self.chat_feed = deque(maxlen=40)
        self.chat_seq = 0
        self._last_voice_cmd = ''
        self._last_voice_reply = ''

        self.map_png: bytes | None = None
        self.keepout_png: bytes | None = None
        self.keepout_meta: dict = {"available": False, "width": 0, "height": 0, "resolution": 0.02, "origin_x": 0.0, "origin_y": 0.0, "origin_yaw": 0.0, "version": 0}
        self.lane_vis_png: bytes | None = None
        self.lane_vis_meta: dict = {"available": False, "width": 0, "height": 0, "resolution": 0.02, "origin_x": 0.0, "origin_y": 0.0, "origin_yaw": 0.0, "version": 0}
        self._active_cad_origin: list | None = None
        self.map_raw = None
        self.map_meta: dict = {
            "available": False, "width": 0, "height": 0,
            "resolution": 0.05, "origin_x": 0.0, "origin_y": 0.0, "version": 0,
        }
        self.pose: dict = {"available": False, "x": 0.0, "y": 0.0, "yaw": 0.0, "source": "none"}
        self.scan_points: list = []
        self.scan_topic: str = "none"
        self.scan_frame_id: str = "laser"
        self.scan_raw_count: int = 0
        self.scan_min_dist_m: float | None = None
        self.last_scan_ts: float = 0.0
        self.lane_jpeg: bytes | None = None
        self.csi_jpeg: bytes | None = None
        self.last_csi_ts = 0.0
        self.csi_frame_topic = ""
        self.rate_csi = RateTracker()
        self.csi_flip = 0
        self.ros_c63a = None
        self.ros_c63a_ts = 0.0
        self.ros_c63a_cnt = 0
        self.csi_placeholder = make_placeholder_jpeg("CAM1 (CSI) OFF - Toggle in Vision Card")
        self.last_lane_ts: float = 0.0
        self.lane_seq: int = 0
        self.lane_cond = threading.Condition()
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
        self.create_subscription(OccupancyGrid, "/keepout_filter_mask", lambda m: self._on_overlay_map(m, "keepout"), map_qos)
        self.create_subscription(OccupancyGrid, "/lane_markings_vis", lambda m: self._on_overlay_map(m, "lane_vis"), map_qos)
        if os.environ.get("VOXGUARD_EXPO_BACKEND") != "1":
            threading.Thread(target=self._ensure_keepout_overlay, daemon=True).start()
            threading.Thread(target=self._ensure_localization_snapper, daemon=True).start()
        self.create_subscription(LaserScan, "/scan_slam", lambda m: self._on_scan(m, "/scan_slam"), qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/scan", lambda m: self._on_scan(m, "/scan"), qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, "/pose", self._on_pose, 10)
        self.create_subscription(CompressedImage, "/lane/image_overlay/compressed", self._on_lane_compressed, qos_profile_sensor_data)
        self.create_subscription(CompressedImage, "/csi/image_overlay/compressed", self._on_csi_compressed, qos_profile_sensor_data)
        self.create_subscription(String, "/lane/info", self._on_lane_info, 10)
        self.create_subscription(String, "/vision/detections", self._on_detections, 10)
        self.create_subscription(String, "/autonomy/state", self._on_autonomy, 10)
        self.create_subscription(String, "/c63a/status", self._on_c63a_status, 10)

        self.pub_control = self.create_publisher(String, "/web/control", 10)
        self.pub_params = self.create_publisher(String, "/web/params", 10)
        self.pub_voice_sim = self.create_publisher(String, "/voice/sim_cmd", 10)
        self.nav2_cancel = self.create_client(CancelGoal, "/navigate_to_pose/_action/cancel_goal")
        self.pub_cmd_vel = self.create_publisher(Twist, "/cmd_vel", 10)
        self.pub_imu = self.create_publisher(Imu, "/imu/data", 50)
        self.create_subscription(String, "/voice/state", self._on_voice, 10)

        # --- Dead-man Watchdog (300ms auto-stop for manual drive) & E-STOP Latch ---
        self._drive_active: bool = False
        self._last_drive_mono: float = 0.0
        self._watchdog_stops: int = 0
        self._estop_latched: bool = False
        self._drive_epoch = str(time.time_ns())
        self._drive_seq = -1
        self._manual_drive_active = False
        self._last_nav2_cancel_mono: float = 0.0
        self._anchor_ts_mono: float = 0.0
        self._anchor_frame: tuple[str, bytes] | None = None
        self._init_nav_route(VOXGUARD_DIR)
        self.tl_detector = TrafficLightDetector()
        self.green_car_detector = GreenCarDetector()
        self._latest_depth_m = None
        self._latest_depth_ts = 0.0
        self._green_infer_mono = 0.0
        self._servo_sweep: dict = {
            "active": False,
            "mode": "right_center",
            "max_steer": 1425,
            "dwell_s": 2.0,
            "step_idx": 0,
            "cur_steer": 0,
            "target_steer": 0,
            "hold_since": None,
            "phase": "待机",
            "cycles": 0,
        }
        self._cb_tf = MutuallyExclusiveCallbackGroup()
        self._cb_ctrl = MutuallyExclusiveCallbackGroup()
        self._cb_imu = MutuallyExclusiveCallbackGroup()
        self._cb_vision = MutuallyExclusiveCallbackGroup()
        self._cb_csi = MutuallyExclusiveCallbackGroup()
        self.create_timer(0.05, self._servo_sweep_tick, callback_group=self._cb_ctrl)
        self.create_timer(0.02, self._publish_uart_imu_tick, callback_group=self._cb_imu)
        self.create_timer(0.05, self._deadman_watchdog_tick, callback_group=self._cb_ctrl)
        self.create_timer(0.10, self._nav_control_tick, callback_group=self._cb_ctrl)

        # --- VoxGuard Fast-Slow Brain State & ROS 2 Subscriptions ---
        self._vox_start_lock = threading.Lock()
        self._dev_lock = threading.Lock()
        self._slam_lock = threading.Lock()
        self._vox_cam_jpeg: bytes | None = None
        self._vox_cam_ts: float = 0.0
        self._vox_cam_encode_mono: float = 0.0
        self._vox_cam_res: list[int] = [320, 240]
        self.rate_vox_cam = RateTracker()
        self._vox_cam_source: str = "auto"  # auto | csi | rgb | lane | /custom/topic
        self._vox_cam_topic: str = RGB_TOPIC
        self._vox_health_ts: float = 0.0
        self._vox_health_cache: dict = {"vlm": False, "slow": False, "tracker": False, "detector": False, "nav2": False}
        self._vox_temp_c: float | None = None
        self.vox_state: dict = {
            "ros_connected": True,
            "camera_online": False,
            "camera_topic": RGB_TOPIC,
            "camera_source": "auto",
            "camera_fps": 0.0,
            "camera_res": [320, 240],
            "slow_brain_image_topic": "",
            "slow_brain_image_label": "未收到图像",
            "system_status": "idle",  # idle | starting | running | error
            "system_message": "",
            "inferring": False,
            "infer_start_ts": 0.0,
            "infer_cmd": "",
            "fast_hz": 0.0,
            "slow_latency_s": 0.0,
            "ego": {"x": 0.0, "y": 0.0, "yaw": 0.0},
            "targets": [],
            "anchor": {
                "label": "",
                "bbox_320x240": None,
                "safety_margin_m": 0.0,
                "prompt_ms": 0.0,
                "decode_ms": 0.0,
                "total_ms": 0.0,
                "command": "",
                "matched_id": "",
                "timestamp": 0.0,
            },
            "events": [],
            "mem": read_orin_mem_info(),
            "temp_c": read_orin_temp_c(),
            "services": dict(self._vox_health_cache),
            "lane_detect": {"online": False, "detected": False, "offset_px": 0.0, "angle_deg": 0.0, "confidence": 0.0, "fps": 0.0, "mode": "dual_lane"},
        }
        self._lane_detect_ts: float = 0.0
        self.pub_vox_cmd = self.create_publisher(String, "/voxguard/command", 10)
        self.pub_vox_anchors = self.create_publisher(String, "/voxguard/semantic_anchors", 10)
        self._vox_rgb_subs: dict = {}
        self._vox_rgb_subs[RGB_TOPIC] = self.create_subscription(
            Image, RGB_TOPIC, lambda m, t=RGB_TOPIC: self._on_vox_rgb(m, t), 5, callback_group=self._cb_vision
        )
        if RGB_TOPIC != "/csi_camera/image_raw":
            self._vox_rgb_subs["/csi_camera/image_raw"] = self.create_subscription(
                Image, "/csi_camera/image_raw", lambda m: self._on_vox_rgb(m, "/csi_camera/image_raw"), 5, callback_group=self._cb_csi
            )
        self._cam_jpegs: dict[str, bytes] = {}
        self._cam_ts: dict[str, float] = {}
        self._cam_enc_mono: dict[str, float] = {}
        self._vox_rgb_subs["/lane_detect/image_debug"] = self.create_subscription(
            Image, "/lane_detect/image_debug", lambda m: self._on_vox_rgb(m, "/lane_detect/image_debug"), 5, callback_group=self._cb_vision
        )
        self._vox_rgb_subs["/camera/depth/image_raw"] = self.create_subscription(
            Image, "/camera/depth/image_raw", self._on_depth_preview, 5, callback_group=self._cb_vision
        )
        self.create_subscription(String, "/lane_detect/state", self._on_lane_detect_state, 10)
        self.create_subscription(String, "/voxguard/semantic_anchors", self._on_vox_anchor, 10)
        self.create_subscription(String, "/voxguard/slow_brain_status", self._on_vox_slow_status, 10)
        self.create_subscription(String, "/voxguard/tracker_markers", self._on_vox_tracker, 10)
        self.create_subscription(String, "/voxguard/tracked_obstacles", self._on_vox_tracker, 10)
        self.create_subscription(String, "/voxguard/reground_trigger", self._on_vox_reground, 10)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_timer(0.05, self._poll_tf, callback_group=self._cb_tf)
        self.create_timer(2.0, self._broadcast_params)


    def _publish_uart_imu_tick(self) -> None:
        with self.uart_mon.lock:
            c6 = dict(self.uart_mon.c63a)
        if not c6.get("active") or (time.time() - float(c6.get("last_ts", 0.0))) > 1.0:
            return
        g = c6.get("gyro") or [0.0, 0.0, 0.0]
        a = c6.get("acc") or [0.0, 0.0, 9.8]
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "imu_link"
        msg.orientation_covariance[0] = -1.0
        msg.angular_velocity.x = float(g[0])
        msg.angular_velocity.y = float(g[1])
        msg.angular_velocity.z = float(g[2])
        msg.linear_acceleration.x = float(a[0])
        msg.linear_acceleration.y = float(a[1])
        msg.linear_acceleration.z = float(a[2])
        try:
            self.pub_imu.publish(msg)
        except Exception:
            pass

    def _broadcast_params(self):
        with self.lock:
            payload = json.dumps(self.params)
        m = String(); m.data = payload; self.pub_params.publish(m)

    def _publish_zero_cmd_vel(self, repeat: int = 1) -> None:
        z = Twist()
        for _ in range(repeat):
            try:
                self.pub_cmd_vel.publish(z)
            except Exception:
                pass

    def _invalidate_drive_locked(self) -> None:
        self._drive_epoch = str(time.time_ns())
        self._drive_seq = -1
        self._drive_active = False
        self._manual_drive_active = False


    def _stop_servo_sweep_locked(self, reason: str = "已停止并回中", send_zero: bool = False) -> None:
        was_active = bool(self._servo_sweep.get("active"))
        self._servo_sweep["active"] = False
        self._servo_sweep["cur_steer"] = 0
        self._servo_sweep["target_steer"] = 0
        self._servo_sweep["hold_since"] = None
        self._servo_sweep["phase"] = reason
        if was_active and send_zero:
            self.uart_mon.send_structured(0, 0, 0, 0, 0)
            self._publish_zero_cmd_vel(3)
            self._drive_active = False

    def get_servo_sweep_snapshot(self) -> dict:
        with self.lock:
            snap = dict(self._servo_sweep)
            snap["center_steer_cmd"] = CENTER_CMD
            hs = snap.pop("hold_since", None)
            if snap["active"] and hs is not None:
                snap["hold_elapsed_s"] = round(max(0.0, time.monotonic() - hs), 1)
            else:
                snap["hold_elapsed_s"] = 0.0
            return snap

    def start_servo_sweep(self, body: dict) -> tuple[dict, int]:
        with self.lock:
            if self._estop_latched:
                return self.uart_mon._locked_response(), HTTPStatus.LOCKED
            if self.nav_state.get("active"):
                self._cancel_nav_locked("开启舵机自动循环测试")
            self.uart_mon.periodic_stop()
            mode = "right_center_left" if str(body.get("mode", "")) == "right_center_left" else "right_center"
            max_st = max(150, min(1500, int(body.get("max_steer", 1425))))
            dwell_s = max(0.5, min(10.0, float(body.get("dwell_s", 2.0))))
            self._servo_sweep.update({
                "active": True,
                "mode": mode,
                "max_steer": max_st,
                "dwell_s": dwell_s,
                "step_idx": 0,
                "cur_steer": 0,
                "target_steer": max_st,
                "hold_since": None,
                "phase": f"正在打向最右边 (+{max_st})...",
                "cycles": 1,
            })
            return {"ok": True, "servo_sweep": self.get_servo_sweep_snapshot()}, HTTPStatus.OK

    def stop_servo_sweep(self, reason: str = "已停止舵机测试并下发安全零帧") -> dict:
        with self.lock:
            self._stop_servo_sweep_locked(reason, send_zero=True)
            return {"ok": True, "servo_sweep": self.get_servo_sweep_snapshot()}

    def _servo_sweep_tick(self) -> None:
        now = time.monotonic()
        with self.lock:
            if not self._servo_sweep.get("active"):
                return
            if self._estop_latched:
                self._stop_servo_sweep_locked("急停已锁存：舵机测试已中止", send_zero=False)
                return
            if self.nav_state.get("active"):
                self._stop_servo_sweep_locked("自动导航接管：舵机测试已停止", send_zero=False)
                return

            max_st = int(self._servo_sweep["max_steer"])
            dwell_s = float(self._servo_sweep["dwell_s"])
            if self._servo_sweep["mode"] == "right_center_left":
                steps = [("最右边", max_st), ("中间", 0), ("最左边", -min(1500, max_st)), ("中间", 0)]
            else:
                steps = [("最右边", max_st), ("中间", 0)]

            idx = int(self._servo_sweep["step_idx"]) % len(steps)
            lbl, tgt = steps[idx]
            cur = int(self._servo_sweep["cur_steer"])

            # Smooth 20Hz ramp (200 PWM units per 50ms -> ~0.35s full travel) to protect servo gears
            slew = 200
            if cur != tgt:
                diff = tgt - cur
                cur = tgt if abs(diff) <= slew else (cur + slew if diff > 0 else cur - slew)
                self._servo_sweep["cur_steer"] = cur
                self._servo_sweep["target_steer"] = tgt
                self._servo_sweep["hold_since"] = None
                self._servo_sweep["phase"] = f"转向{lbl} ({cur:+d} → {tgt:+d})"
            else:
                if self._servo_sweep["hold_since"] is None:
                    self._servo_sweep["hold_since"] = now
                elapsed = now - self._servo_sweep["hold_since"]
                rem = max(0.0, dwell_s - elapsed)
                self._servo_sweep["phase"] = f"{lbl}保持中 (剩余 {rem:.1f}s)"
                if elapsed >= dwell_s:
                    next_idx = (idx + 1) % len(steps)
                    self._servo_sweep["step_idx"] = next_idx
                    self._servo_sweep["hold_since"] = None
                    if next_idx == 0:
                        self._servo_sweep["cycles"] = int(self._servo_sweep["cycles"]) + 1

            # Bench calibration drives only the steering field on the existing UART path.
            steer = calibrated_steer(cur)
            res = self.uart_mon.send_structured(0, 0, 0, 0, steer)
            if res.get("ok"):
                self._drive_active = True
                self._last_drive_mono = now

    def send_manual_drive(self, data: dict) -> tuple[dict, int]:
        vx, vy, steer = (int(data.get(key, 0)) for key in ("vx", "vy", "steer"))
        moving = bool(vx or vy or steer)
        seq = data.get("seq")
        with self.lock:
            if self._estop_latched and moving:
                return self.uart_mon._locked_response(), HTTPStatus.LOCKED
            if moving:
                if (data.get("epoch") != self._drive_epoch or type(seq) is not int
                        or seq < 0 or seq > 2**53 - 1 or seq <= self._drive_seq):
                    return {"ok": False, "code": "stale_drive", "error": "遥控序号已过期"}, HTTPStatus.CONFLICT
                self._drive_seq = seq
                if self._servo_sweep.get("active"):
                    self._stop_servo_sweep_locked("手动遥控接管：已停止舵机测试", send_zero=False)
                if self.nav_state["active"]:
                    self._cancel_nav_locked("手动遥控接管")
                self._manual_drive_active = True
                if self._vox_health_cache.get("nav2"):
                    self.send_control({"mode": "MANUAL"})
                    self._cancel_nav2_async("手动遥控接管：正在尝试取消 Nav2 目标")
            else:
                # Zero-speed stop frame is ALWAYS exempt from HTTP 409 seq rejection.
                # However, ignore passive browser blur/visibilitychange/focusin stopDrive() pings
                # while autonomous navigation or servo sweep is running (use SPACE E-STOP, 停止导航, or WASD to stop).
                if (self.nav_state["active"] or self._servo_sweep.get("active")) and not self._manual_drive_active:
                    return {"ok": True, "ignored_passive_zero": True}, HTTPStatus.OK
                self._manual_drive_active = False
                self.uart_mon.periodic_stop()
            result = self.uart_mon.send_structured(
                int(data.get("state", 0)) if moving else 0,
                int(data.get("flags", 0)) if moving else 0, vx, vy, steer,
            )
            if result.get("ok"):
                self._drive_active = moving
                self._last_drive_mono = time.monotonic()
            return result, HTTPStatus.OK

    def _deadman_watchdog_tick(self) -> None:
        triggered_gap_ms = 0
        triggered_limit_ms = 300
        with self.lock:
            if not self._drive_active:
                return
            is_auto_nav = bool(self.nav_state.get("active"))
            limit_s = 1.0 if is_auto_nav else 0.30
            gap_s = time.monotonic() - self._last_drive_mono
            if gap_s <= limit_s:
                return
            triggered_gap_ms = int(round(gap_s * 1000.0))
            triggered_limit_ms = int(round(limit_s * 1000.0))
            self.uart_mon.periodic_stop()
            self._watchdog_stops += 1
            if is_auto_nav:
                self._cancel_nav_locked("看门狗停车")
                self.push_event_log(
                    "error",
                    "SAFETY",
                    f"看门狗停车: {triggered_gap_ms}ms 无控制续帧 (阈值 {triggered_limit_ms}ms)",
                )
            uart_res = self.uart_mon.send_structured(0, 0, 0, 0, 0)
            self._publish_zero_cmd_vel(1)
            if uart_res.get("ok"):
                self._invalidate_drive_locked()
            else:
                # Keep _drive_active=True so watchdog retries stop frame until write succeeds
                self._last_drive_mono = time.monotonic() - (limit_s - 0.05)
        self._vox_push_event(
            f"Dead-man 看门狗触发 ({triggered_gap_ms}ms > {triggered_limit_ms}ms 无续帧)：已自动下发零速停车并停止周期发送",
            "warn",
        )

    def _cancel_nav2_async(self, reason: str = "") -> None:
        now = time.monotonic()
        with self.lock:
            if (now - self._last_nav2_cancel_mono) < 2.0:
                return
            self._last_nav2_cancel_mono = now
        def _worker():
            if self.nav2_cancel.wait_for_service(timeout_sec=1.0):
                self.nav2_cancel.call_async(CancelGoal.Request())

        threading.Thread(target=_worker, daemon=True).start()
        if reason:
            self._vox_push_event(reason, "info")

    def trigger_estop(self) -> dict:
        with self.lock:
            self._estop_latched = True
            self._stop_servo_sweep_locked("急停已触发：舵机测试中止", send_zero=False)
            self._cancel_nav_locked("急停停车")
            self._invalidate_drive_locked()
            self.uart_mon.set_estop(True)
            self._last_nav2_cancel_mono = 0.0
            self.send_control({"estop": True})
            uart = self.uart_mon.send_structured(1, 1, 0, 0, 0)
            self._publish_zero_cmd_vel(3)
            epoch = self._drive_epoch
        self._cancel_nav2_async()
        self._vox_push_event("急停已锁存：已发布 ROS 零速并尝试取消 Nav2", "warn")
        if hasattr(self, "push_event_log"):
            self.push_event_log("error", "SAFETY", "已触发急停 (E-STOP)")
        if hasattr(self, "announcer"):
            self.announcer.announce("estop")
        return {"ok": True, "estop_latched": True, "uart_zero": bool(uart.get("ok")), "drive_epoch": epoch}

    def release_estop(self, epoch: str) -> dict:
        with self.lock:
            if epoch != self._drive_epoch:
                return {"ok": False, "error": "急停状态已变化，请刷新后重试"}
            self.uart_mon.periodic_stop()
            uart = self.uart_mon.send_structured(0, 0, 0, 0, 0)
            if not uart.get("ok") and self.uart_mon.is_open:
                return {
                    "ok": False,
                    "estop_latched": True,
                    "drive_epoch": self._drive_epoch,
                    "error": f"停车帧写入失败，保持急停锁存: {uart.get('error', 'unknown')}",
                }
            self._invalidate_drive_locked()
            self.send_control({"estop": False})
            self.uart_mon.set_estop(False)
            self._estop_latched = False
            return {"ok": True, "estop_latched": False, "drive_epoch": self._drive_epoch, "uart_zero": bool(uart.get("ok"))}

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
                "origin_yaw": quat_to_yaw(msg.info.origin.orientation),
                "version": self.map_meta.get("version", 0) + 1,
            }
            self.rate_map.tick()

    def _on_overlay_map(self, msg: OccupancyGrid, kind: str):
        w, h = int(msg.info.width), int(msg.info.height)
        if w <= 0 or h <= 0:
            return
        grid = np.asarray(msg.data, dtype=np.int16).reshape((h, w))
        bgra = np.zeros((h, w, 4), dtype=np.uint8)
        if kind == "keepout":
            bgra[grid >= 50] = (244, 190, 35, 115)   # cyan semi-transparent
        else:
            bgra[grid >= 50] = (52, 174, 255, 225)   # orange crisp lane markings
        ok, buf = cv2.imencode(".png", np.flipud(bgra))
        if not ok:
            return
        q = msg.info.origin.orientation
        oyaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        with self.lock:
            prev = self.keepout_meta if kind == "keepout" else self.lane_vis_meta
            ox_eff = float(msg.info.origin.position.x)
            oy_eff = float(msg.info.origin.position.y)
            oyaw_eff = float(oyaw)
            if self._active_cad_origin and len(self._active_cad_origin) >= 3:
                ox_eff, oy_eff, oyaw_eff = float(self._active_cad_origin[0]), float(self._active_cad_origin[1]), float(self._active_cad_origin[2])
            new_meta = {
                "available": True, "width": w, "height": h,
                "resolution": float(msg.info.resolution),
                "origin_x": ox_eff,
                "origin_y": oy_eff,
                "origin_yaw": oyaw_eff,
                "version": prev.get("version", 0) + 1,
            }
            if kind == "keepout":
                self.keepout_raw = grid
                self.keepout_png = buf.tobytes()
                self.keepout_meta = new_meta
            else:
                self.lane_vis_png = buf.tobytes()
                self.lane_vis_meta = new_meta

    def get_keepout_png(self) -> bytes | None:
        with self.lock:
            return self.keepout_png

    def get_lane_vis_png(self) -> bytes | None:
        with self.lock:
            return self.lane_vis_png

    def _on_scan(self, msg: LaserScan, topic_name: str):
        now = time.monotonic()
        with self.lock:
            if topic_name == "/scan" and self.scan_topic == "/scan_slam" and (now - self.last_scan_ts) < 2.0:
                return
        ranges = np.asarray(msg.ranges, dtype=np.float32)
        n = len(ranges)
        if n == 0:
            return
        step = max(1, (n + 359) // 360)
        idx = np.arange(0, n, step)[:360]
        r = ranges[idx]
        valid = np.isfinite(r) & (r >= max(0.02, msg.range_min)) & (r <= msg.range_max)
        angles = msg.angle_min + idx[valid] * msg.angle_increment
        rv = r[valid]
        pts = [[round(float(x), 3), round(float(y), 3)] for x, y in zip(rv * np.cos(angles), rv * np.sin(angles))]
        min_d = round(float(np.min(rv)), 3) if rv.size > 0 else None
        fid = (msg.header.frame_id or "laser").strip() or "laser"
        with self.lock:
            self.scan_points = pts
            self.scan_topic = topic_name
            self.scan_frame_id = fid
            self.scan_raw_count = n
            self.scan_min_dist_m = min_d
            self.last_scan_ts = now
            self.rate_scan.tick(now)

    def get_lidar_scan(self) -> dict:
        now = time.monotonic()
        with self.lock:
            if self.last_scan_ts <= 0.0:
                return {
                    "ok": True,
                    "online": False,
                    "topic": "/scan",
                    "frame_id": self.scan_frame_id,
                    "age_ms": None,
                    "hz": 0.0,
                    "min_dist_m": None,
                    "raw_count": 0,
                    "points": [],
                }
            age_ms = int(round((now - self.last_scan_ts) * 1000.0))
            online = age_ms <= 1500
            return {
                "ok": True,
                "online": online,
                "topic": self.scan_topic if self.scan_topic != "none" else "/scan",
                "frame_id": self.scan_frame_id,
                "age_ms": age_ms,
                "hz": self.rate_scan.hz() if online else 0.0,
                "min_dist_m": self.scan_min_dist_m if online else None,
                "raw_count": self.scan_raw_count if online else 0,
                "points": list(self.scan_points) if online else [],
            }

    def _update_nav_pose(self, position, orientation, stamp, source):
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        age_s = (self.get_clock().now().nanoseconds - stamp_ns) / 1e9
        if stamp_ns == 0 or not -0.5 <= age_s <= 3.0:
            return
        x, y, yaw = float(position.x), float(position.y), quat_to_yaw(orientation)
        if not all(map(math.isfinite, (x, y, yaw))):
            return
        with self.lock:
            self.pose = {"available": True, "x": round(x, 3), "y": round(y, 3),
                         "yaw": round(yaw, 4), "source": source}
            self._last_pose_mono = time.monotonic() - max(0.0, age_s)
            self._maybe_record_route_point()

    def _on_pose(self, msg: PoseWithCovarianceStamped):
        if msg.header.frame_id in ("map", "/map"):
            self._update_nav_pose(msg.pose.pose.position, msg.pose.pose.orientation, msg.header.stamp, "/pose")

    def _poll_tf(self):
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_link", rclpy.time.Time())
        except tf2_ros.TransformException:
            return
        self._update_nav_pose(tf.transform.translation, tf.transform.rotation, tf.header.stamp, "tf(map->base_link)")

    def _on_lane_compressed(self, msg: CompressedImage):
        try:
            raw = bytes(msg.data)
            if not raw:
                return
            now = time.monotonic()
            with self.lock:
                self.lane_jpeg = raw
                self.last_lane_ts = now
                self.lane_seq += 1
                self.rate_lane.tick(now)
            with self.lane_cond:
                self.lane_cond.notify_all()
        except Exception:
            pass

    def _on_csi_compressed(self, msg: CompressedImage):
        try:
            raw = bytes(msg.data)
            if not raw:
                return
            with self.lock:
                self.csi_jpeg = raw
                self.csi_frame_topic = "/csi/image_overlay/compressed"
                self.last_csi_ts = time.monotonic()
                self.rate_csi.tick()
        except Exception:
            pass

    def get_lane_jpeg_wait(self, last_seq: int, timeout: float = 0.5):
        with self.lane_cond:
            self.lane_cond.wait_for(lambda: self.lane_seq != last_seq, timeout=timeout)
        now_mono = time.monotonic()
        now_wall = time.time()
        with self.lock:
            seq = self.lane_seq
            src = self._vox_cam_source
            lane_ok = self.lane_jpeg is not None and (now_mono - self.last_lane_ts) < 4.0
            csi_ok = self.csi_jpeg is not None and (now_mono - self.last_csi_ts) < 4.0
            vox_ok = self._vox_cam_jpeg is not None and (now_wall - self._vox_cam_ts) <= 3.0
            if src == "lane":
                return (self.lane_jpeg if lane_ok else None), seq
            if src == "csi":
                if vox_ok and ("csi" in self._vox_cam_topic or self._vox_cam_topic == "/image_raw"):
                    return self._vox_cam_jpeg, seq
                return (self.csi_jpeg if csi_ok else (self._vox_cam_jpeg if vox_ok else None)), seq
            if src == "rgb" or src.startswith("/"):
                return (self._vox_cam_jpeg if vox_ok else None), seq
            # auto mode
            if lane_ok:
                return self.lane_jpeg, seq
            if vox_ok:
                return self._vox_cam_jpeg, seq
            if csi_ok:
                return self.csi_jpeg, seq
            return None, seq

    # --- VoxGuard Fast-Slow Brain Methods ---
    def list_camera_sources(self) -> dict:
        topics = []
        try:
            for name, types in self.get_topic_names_and_types():
                if any(t in ("sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage") for t in types):
                    if "depth" not in name.lower():
                        topics.append({"topic": name, "types": types})
        except Exception:
            pass
        with self.lock:
            return {
                "ok": True,
                "source": self._vox_cam_source,
                "active_topic": self._vox_cam_topic,
                "topics": sorted(topics, key=lambda x: x["topic"]),
            }

    def set_camera_source(self, source: str) -> dict:
        src = (source or "auto").strip()
        target_topic = RGB_TOPIC
        if src == "csi":
            # Prefer live CSI topic if present, else default /csi_camera/image_raw
            avail = [t["topic"] for t in self.list_camera_sources().get("topics", [])]
            for cand in ("/csi_camera/image_raw", "/image_raw", "/csi/image_raw"):
                if cand in avail:
                    target_topic = cand
                    break
            else:
                target_topic = "/csi_camera/image_raw"
        elif src == "rgb":
            target_topic = RGB_TOPIC
        elif src == "lane":
            target_topic = "/lane_detect/image_debug"
        elif src.startswith("/"):
            target_topic = src
        else:
            src = "auto"
            target_topic = RGB_TOPIC

        with self.lock:
            self._vox_cam_source = src
            self._vox_cam_topic = target_topic
            self.vox_state["camera_source"] = src
            self.vox_state["camera_topic"] = target_topic
            self._vox_cam_jpeg = None
            self._vox_cam_ts = 0.0

        # Subscribe on-demand only if not already subscribed (never destroy permanent RGB/CSI subs)
        if not target_topic.endswith("/compressed") and target_topic not in self._vox_rgb_subs:
            try:
                self._vox_rgb_subs[target_topic] = self.create_subscription(
                    Image, target_topic, lambda m, t=target_topic: self._on_vox_rgb(m, t), 5
                )
            except Exception:
                pass
        self._vox_push_event(f"切换摄像头源: {src} ({target_topic})", "info")
        return {"ok": True, "source": src, "topic": target_topic}

    def _is_module_topic_active(self, mod_name: str) -> bool:
        now = time.time()
        with self.lock:
            if mod_name == "vision_csi":
                return (
                    (now - self._topic_ts_map.get("/csi_camera/image_raw", 0.0)) <= 2.0
                    or (now - self._topic_ts_map.get("/lane_detect/image_debug", 0.0)) <= 2.0
                )
            if mod_name == "vision_orbbec":
                return (now - self._topic_ts_map.get("/camera/color/image_raw", 0.0)) <= 2.0
            if mod_name == "slam":
                return (time.monotonic() - self.last_scan_ts) <= 2.0 and self.map_meta.get("available", False)
            return False

    def _on_lane_detect_state(self, msg: String):
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict):
                return
            with self.lock:
                self._lane_detect_ts = time.time()
                self.vox_state["lane_detect"] = {
                    "online": True,
                    "detected": bool(data.get("detected", False)),
                    "mode": str(data.get("mode", "dual_lane")),
                    "offset_px": float(data.get("offset_px", 0.0)),
                    "angle_deg": float(data.get("angle_deg", 0.0)),
                    "lateral_error": float(data.get("lateral_error", 0.0)),
                    "angular_error": float(data.get("angular_error", 0.0)),
                    "confidence": float(data.get("confidence", 0.0)),
                    "fps": float(data.get("fps", 0.0)),
                    "control_enabled": bool(data.get("control_enabled", False)),
                }
        except Exception:
            pass

    def _on_depth_preview(self, msg: Image):
        """Convert 16UC1(mm) / 32FC1(m) depth image into near-warm far-cool JET colormap JPEG."""
        now_wall = time.time()
        topic = "/camera/depth/image_raw"
        with self.lock:
            self._topic_ts_map[topic] = now_wall
        now_mono = time.monotonic()
        if (now_mono - self._cam_enc_mono.get(topic, 0.0)) < 0.12:  # ~8 Hz preview
            return
        self._cam_enc_mono[topic] = now_mono
        try:
            h, w = int(msg.height), int(msg.width)
            if h <= 0 or w <= 0:
                return
            enc = (msg.encoding or "").lower()
            if enc == "16uc1":
                depth_m = np.frombuffer(msg.data, dtype=np.uint16).reshape((h, w)).astype(np.float32) * 0.001
            elif enc == "32fc1":
                depth_m = np.frombuffer(msg.data, dtype=np.float32).reshape((h, w))
            else:
                return
            with self.lock:
                self._latest_depth_m = depth_m
                self._latest_depth_ts = now_mono
            valid = np.isfinite(depth_m) & (depth_m > 0.10) & (depth_m < 8.0)
            # Near (0.2m) -> 255 (warm red), Far (4.5m) -> 0 (cool blue)
            norm = np.clip((4.5 - depth_m) / (4.5 - 0.2), 0.0, 1.0)
            u8 = np.where(valid, (norm * 255.0).astype(np.uint8), 0)
            color = cv2.applyColorMap(u8, cv2.COLORMAP_JET)
            color[~valid] = (38, 41, 48)  # dark slate for invalid/0 depth
            out_w = min(480, w)
            out_h = max(1, int(round(h * (out_w / float(w)))))
            resized = cv2.resize(color, (out_w, out_h), interpolation=cv2.INTER_AREA)
            ok, jpg = cv2.imencode(".jpg", resized, [int(cv2.IMWRITE_JPEG_QUALITY), 72])
            if ok:
                with self.lock:
                    self._cam_jpegs[topic] = jpg.tobytes()
                    self._cam_ts[topic] = time.time()
        except Exception:
            pass

    def get_topic_camera_jpeg(self, topic: str) -> tuple[bytes | None, bool]:
        now = time.time()
        with self.lock:
            jpg = self._cam_jpegs.get(topic)
            ts = self._cam_ts.get(topic, 0.0)
            if jpg is not None and (now - ts) <= 2.5:
                return jpg, True
            return None, False

    def _on_vox_rgb(self, msg: Image, topic_name: str = ""):
        now_wall = time.time()
        if topic_name:
            with self.lock:
                self._topic_ts_map[topic_name] = now_wall
        now_mono = time.monotonic()
        with self.lock:
            wanted = self._vox_cam_topic
            src_mode = self._vox_cam_source
            active_ft = getattr(self, "_vox_cam_frame_topic", "")
            wanted_fresh = (now_wall - self._topic_ts_map.get(wanted, 0.0)) <= 2.0
        is_primary = (not topic_name) or (src_mode != "auto" and topic_name == wanted) or (
            src_mode == "auto" and (
                topic_name == wanted
                or (not wanted_fresh and topic_name == active_ft)
                or (now_wall - self._vox_cam_ts) > 2.0
            )
        )
        need_feed_cache = bool(topic_name) and ((now_mono - self._cam_enc_mono.get(topic_name, 0.0)) >= 0.25)
        need_primary = is_primary and ((now_mono - self._vox_cam_encode_mono) >= 0.11)
        if not need_primary and not need_feed_cache:
            return
        if need_primary:
            self._vox_cam_encode_mono = now_mono
        if need_feed_cache and topic_name:
            self._cam_enc_mono[topic_name] = now_mono
        try:
            h, w = int(msg.height), int(msg.width)
            if h <= 0 or w <= 0:
                return
            enc = (msg.encoding or "").lower()
            arr = np.frombuffer(msg.data, dtype=np.uint8)
            if enc == "bgr8":
                bgr = arr.reshape((h, w, 3))
            elif enc == "rgb8":
                bgr = cv2.cvtColor(arr.reshape((h, w, 3)), cv2.COLOR_RGB2BGR)
            elif enc == "bgra8":
                bgr = cv2.cvtColor(arr.reshape((h, w, 4)), cv2.COLOR_BGRA2BGR)
            elif enc == "rgba8":
                bgr = cv2.cvtColor(arr.reshape((h, w, 4)), cv2.COLOR_RGBA2BGR)
            else:
                return
            out_w = min(480, w)
            out_h = max(1, int(round(h * (out_w / float(w)))))
            resized = cv2.resize(bgr, (out_w, out_h), interpolation=cv2.INTER_LINEAR)
            if topic_name == "/csi_camera/image_raw" or is_primary:
                try:
                    with self.lock:
                        tl_cfg = dict(self.nav_state.get("cfg", {}))
                    if tl_cfg.get("tl_enabled", True):
                        last_tl_m = float(getattr(self, "_tl_infer_mono", 0.0))
                        draw_tl = bool(tl_cfg.get("tl_draw_overlay", True))
                        if (now_mono - last_tl_m) >= 0.20:
                            self._tl_infer_mono = now_mono
                            tl_res = self.tl_detector.process_frame(
                                resized,
                                cfg=tl_cfg,
                                draw_overlay=draw_tl,
                            )
                            self._last_tl_overlay = tl_res
                            self.update_traffic_light_detection(tl_res)
                        elif draw_tl:
                            prev_tl = getattr(self, "_last_tl_overlay", None)
                            if prev_tl and (now_mono - last_tl_m) <= 0.60:
                                self.tl_detector._draw_overlay(resized, prev_tl)
                except Exception:
                    pass
            if topic_name == "/camera/color/image_raw":
                try:
                    with self.lock:
                        ov_cfg = dict(self.nav_state.get("cfg", {}))
                        d_map = self._latest_depth_m if (now_mono - self._latest_depth_ts) <= 1.5 else None
                    if ov_cfg.get("overtake_enabled", True) and self.should_run_overtake_detector():
                        if (now_mono - self._green_infer_mono) >= 0.20:
                            self._green_infer_mono = now_mono
                            g_res = self.green_car_detector.process_frame(
                                resized,
                                d_map,
                                cfg=ov_cfg,
                                draw_overlay=True,
                                now_ts=now_mono,
                            )
                            self._last_green_overlay = g_res
                            self.update_green_car_detection(g_res)
                        else:
                            prev_g = getattr(self, "_last_green_overlay", None)
                            if prev_g and (now_mono - float(prev_g.get("ts", 0.0))) <= 0.6:
                                self.green_car_detector.draw_overlay(resized, prev_g)
                except Exception:
                    pass
            enc_img = resized
            if out_w > 360:
                enc_h = max(1, int(round(out_h * (360.0 / float(out_w)))))
                enc_img = cv2.resize(resized, (360, enc_h), interpolation=cv2.INTER_AREA)
            ok, jpg = cv2.imencode(".jpg", enc_img, [int(cv2.IMWRITE_JPEG_QUALITY), 45])
            if ok:
                jpg_bytes = jpg.tobytes()
                with self.lock:
                    if topic_name:
                        self._cam_jpegs[topic_name] = jpg_bytes
                        self._cam_ts[topic_name] = time.time()
                    if need_primary:
                        self._vox_cam_jpeg = jpg_bytes
                        self._vox_cam_ts = time.time()
                        self._vox_cam_frame_topic = topic_name or self._vox_cam_topic
                        self._vox_cam_res = [w, h]
                        self.lane_seq += 1
                        self.rate_vox_cam.tick(now_mono)
                if need_primary:
                    with self.lane_cond:
                        self.lane_cond.notify_all()
        except Exception:
            pass

    @staticmethod
    def _format_topic_label(topic: str) -> str:
        if not topic:
            return "未收到图像"
        if "csi" in topic.lower() or topic == "/image_raw":
            return f"CSI 摄像头 ({topic})"
        if "camera/color" in topic.lower():
            return f"深度相机 RGB ({topic})"
        return f"ROS 图像 ({topic})"

    def _on_vox_slow_status(self, msg: String):
        try:
            d = json.loads(msg.data)
            topic = str(d.get("source_topic", "") or "").strip()
            with self.lock:
                self.vox_state["slow_brain_image_topic"] = topic
                self.vox_state["slow_brain_image_label"] = self._format_topic_label(topic)
        except Exception:
            pass

    def _vox_camera_frame(self) -> tuple[bytes | None, str]:
        now_mono = time.monotonic()
        now_wall = time.time()
        with self.lock:
            vox_ok = (self._vox_cam_jpeg is not None) and ((now_wall - self._vox_cam_ts) <= 3.0)
            lane_ok = (self.lane_jpeg is not None) and ((now_mono - self.last_lane_ts) < 4.0)
            csi_ok = (self.csi_jpeg is not None) and ((now_mono - self.last_csi_ts) < 4.0)
            src = self._vox_cam_source
            if src == "lane":
                return (self.lane_jpeg if lane_ok else None), "/lane/image_overlay/compressed" if lane_ok else ""
            csi_raw_jpg = self._cam_jpegs.get("/csi_camera/image_raw")
            csi_raw_ok = (csi_raw_jpg is not None) and ((now_wall - self._cam_ts.get("/csi_camera/image_raw", 0.0)) <= 3.0)
            if src == "csi":
                if vox_ok:
                    return self._vox_cam_jpeg, self._vox_cam_topic
                if csi_raw_ok:
                    return csi_raw_jpg, "/csi_camera/image_raw"
                return (self.csi_jpeg if csi_ok else None), self.csi_frame_topic if csi_ok else ""
            if src == "rgb" or src.startswith("/"):
                return (self._vox_cam_jpeg if vox_ok else None), self._vox_cam_topic if vox_ok else ""
            # auto
            if vox_ok:
                return self._vox_cam_jpeg, self._vox_cam_topic
            if csi_raw_ok:
                return csi_raw_jpg, "/csi_camera/image_raw"
            if lane_ok:
                return self.lane_jpeg, "/lane/image_overlay/compressed"
            if csi_ok:
                return self.csi_jpeg, self.csi_frame_topic
            return None, ""

    def get_vox_camera_jpeg(self) -> tuple[bytes | None, bool]:
        jpeg, _ = self._vox_camera_frame()
        return jpeg, jpeg is not None

    def _vox_push_event(self, text: str, level: str = "info"):
        ts = time.strftime("%H:%M:%S")
        with self.lock:
            self.vox_state["events"].insert(0, {"ts": ts, "level": level, "text": text})
            self.vox_state["events"] = self.vox_state["events"][:25]
        src_map = {"vlm": "🧠慢脑", "cmd": "🎯指令", "warn": "⚠VoxGuard", "info": "⚙VoxGuard"}
        self.push_chat("system", text, src_map.get(level, "⚙VoxGuard"))

    def _on_vox_tracker(self, msg: String):
        try:
            d = json.loads(msg.data)
            with self.lock:
                if isinstance(d, dict):
                    for k in ("fast_hz", "ego", "targets"):
                        if k in d:
                            self.vox_state[k] = d[k]
                    if "obstacles" in d and "targets" not in d:
                        self.vox_state["targets"] = d["obstacles"]
                elif isinstance(d, list):
                    self.vox_state["targets"] = d
        except Exception:
            pass

    def _on_vox_anchor(self, msg: String):
        try:
            d = json.loads(msg.data)
            if not isinstance(d, dict) or d.get("action") == "clear_all":
                return
            if "cam_topic" not in d and d.get("source_topic"):
                d["cam_topic"] = d.get("source_topic")
            encoded_frame = d.pop("bbox_frame_jpeg_b64", "")
            frame = None
            if isinstance(encoded_frame, str) and 0 < len(encoded_frame) <= 512_000:
                try:
                    jpeg = base64.b64decode(encoded_frame, validate=True)
                    if jpeg.startswith(b"\xff\xd8") and jpeg.endswith(b"\xff\xd9"):
                        frame = (str(time.monotonic_ns()), jpeg)
                except (ValueError, binascii.Error):
                    pass
            if frame:
                d["bbox_frame_id"] = frame[0]
            t_obj = d.get("timings") or {}
            p_ms = float(d.get("prompt_ms", t_obj.get("prompt_ms", 0.0)))
            dec_ms = float(d.get("decode_ms", t_obj.get("decode_ms", 0.0)))
            tot_ms = float(d.get("total_ms", t_obj.get("total_ms", p_ms + dec_ms)))
            d["prompt_ms"] = round(p_ms, 1)
            d["decode_ms"] = round(dec_ms, 1)
            d["total_ms"] = round(tot_ms, 1)
            lbl = d.get("label") or "目标"
            margin = d.get("safety_margin_m", 0)
            with self.lock:
                self.vox_state["anchor"] = d
                self._anchor_frame = frame
                self.vox_state["slow_latency_s"] = round(tot_ms / 1000.0, 2)
                self.vox_state["inferring"] = False
                self._anchor_ts_mono = time.monotonic()
                st_topic = str(d.get("source_topic", "") or "").strip()
                if st_topic:
                    self.vox_state["slow_brain_image_topic"] = st_topic
                    self.vox_state["slow_brain_image_label"] = self._format_topic_label(st_topic)
            self._vox_push_event(
                f"[慢脑] 目标: {lbl} ({margin}m) | 编码 {p_ms:.0f}ms + 解码 {dec_ms:.0f}ms = {tot_ms/1000.0:.2f}s",
                "vlm",
            )
        except Exception:
            pass

    def get_anchor_frame(self, frame_id: str) -> bytes | None:
        with self.lock:
            frame = self._anchor_frame
            return frame[1] if frame and frame[0] == frame_id else None

    def clear_vox_anchor(self) -> dict:
        with self.lock:
            self._anchor_frame = None
            self._anchor_ts_mono = 0.0
            self.vox_state["anchor"] = {
                "label": "",
                "bbox_320x240": None,
                "safety_margin_m": 0.0,
                "prompt_ms": 0.0,
                "decode_ms": 0.0,
                "total_ms": 0.0,
                "command": "",
                "matched_id": "",
                "timestamp": 0.0,
            }
            self.vox_state["targets"] = []
            self.vox_state["inferring"] = False
        try:
            clr = String()
            clr.data = json.dumps({"action": "clear_all", "ts": round(time.time(), 3)})
            self.pub_vox_anchors.publish(clr)
        except Exception:
            pass
        self._vox_push_event("已清除当前目标锚定与安全圈显示（已通知快脑清零）", "info")
        return {"ok": True}

    def _on_vox_reground(self, msg: String):
        self._vox_push_event(f"触发 VLM 重定位 (Re-grounding): {msg.data}", "warn")

    def publish_vox_command(self, cmd_text: str) -> dict:
        # Force fresh health check before dispatching
        self._vox_health_ts = 0.0
        self._csi_error_state = None
        self._ensure_bg_health_thread()
        snap = self.get_vox_snapshot()
        svcs = snap.get("services") or {}
        if not svcs.get("vlm") or not svcs.get("slow"):
            missing = []
            if not svcs.get("vlm"):
                missing.append("VLM(:11435)")
            if not svcs.get("slow"):
                missing.append("Slow慢脑节点")
            reason = f"慢脑未启动（缺少 {' + '.join(missing)}），请先点击顶栏「⚡ 一键启动」"
            self._vox_push_event(f"指令拦截: {reason}", "warn")
            return {"ok": False, "code": "slow_not_running", "error": reason}
        if not snap.get("camera_online"):
            reason = f"摄像头离线（当前话题 {snap.get('camera_topic')} 无画面），请先开启相机或切换图像源"
            self._vox_push_event(f"指令拦截: {reason}", "warn")
            return {"ok": False, "code": "camera_offline", "error": reason}
        self._vox_push_event(f"下发语义指令: {cmd_text}", "cmd")
        try:
            with self.lock:
                self.vox_state["inferring"] = True
                self.vox_state["infer_start_ts"] = time.time()
                self.vox_state["infer_cmd"] = cmd_text
            m = String()
            m.data = cmd_text
            self.pub_vox_cmd.publish(m)
            return {"ok": True, "published_ros": True, "command": cmd_text}
        except Exception as exc:
            with self.lock:
                self.vox_state["inferring"] = False
            return {"ok": False, "code": "publish_error", "error": str(exc)}

    def trigger_vox_start(self) -> tuple[bool, str]:
        if not self._vox_start_lock.acquire(blocking=False):
            return False, "系统正在启动中，请勿重复点击"

        def _worker():
            try:
                with self.lock:
                    self.vox_state["system_status"] = "starting"
                self._vox_push_event("一键启动：正在清理旧快慢脑进程...", "info")
                proc = subprocess.Popen(
                    ["bash", str(START_SCRIPT), "--keep-web"],
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    text=True,
                    bufsize=1,
                )
                assert proc.stdout is not None
                for line in proc.stdout:
                    s = line.strip()
                    if not s:
                        continue
                    if "[step 2] Starting full-CUDA llama-server" in s:
                        self._vox_push_event("一键启动：正在启动满血 CUDA llama-server (:11435)...", "info")
                    elif "llama-server HEALTH OK" in s:
                        self._vox_push_event(f"一键启动：{s}", "vlm")
                    elif "[step 3] Starting Fast-Slow Brain" in s:
                        self._vox_push_event("一键启动：正在拉起快慢双脑 ROS 2 节点...", "info")
                    elif "[WARNING]" in s or "[WARN]" in s or "[ERROR]" in s or "[FAIL]" in s:
                        self._vox_push_event(s, "warn")
                rc = proc.wait()
                with self.lock:
                    self.vox_state["system_status"] = "running" if rc == 0 else "error"
                if rc == 0:
                    self._vox_push_event("一键启动：全部就绪（VLM + 快慢双脑在线）", "vlm")
                else:
                    self._vox_push_event(f"一键启动失败（退出码 {rc}），请查看 ~/VoxGuard/logs/llama_server.log", "warn")
            except Exception as exc:
                with self.lock:
                    self.vox_state["system_status"] = "error"
                self._vox_push_event(f"一键启动异常: {exc}", "warn")
            finally:
                self._vox_start_lock.release()

        threading.Thread(target=_worker, daemon=True).start()
        return True, "started"

    def control_device(self, name: str, action: str) -> tuple[dict, int]:
        dev = (name or "").strip().lower()
        act = (action or "").strip().lower()
        if dev not in ("csi", "depth", "lidar", "voice") or act not in ("start", "stop"):
            return {"ok": False, "error": f"不支持的器件或操作: {dev}/{act}"}, HTTPStatus.BAD_REQUEST
        if not self._dev_lock.acquire(blocking=False):
            return {"ok": False, "error": "器件状态切换中，请稍后再试"}, HTTPStatus.CONFLICT
        try:
            log_dir = VOXGUARD_DIR / "logs"
            log_dir.mkdir(parents=True, exist_ok=True)
            if dev == "csi":
                if act == "start":
                    if not _pgrep_alive("csi_lane_node.py"):
                        # Release /dev/video0 if legacy pure-capture node is running
                        if _pgrep_alive("csi_camera_node.py"):
                            subprocess.run(["pkill", "-TERM", "-f", "csi_camera_node.py"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                            time.sleep(0.5)
                            subprocess.run(["pkill", "-KILL", "-f", "csi_camera_node.py"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                        log_f = open(log_dir / "csi_lane.log", "wb")
                        p = subprocess.Popen(
                            ["bash", "-lc", f"source /opt/ros/humble/setup.bash && exec python3 {VOXGUARD_DIR}/perception/lane_vision/nodes/csi_lane_node.py"],
                            stdout=log_f, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                            start_new_session=True, close_fds=True,
                        )
                        (log_dir / "csi_lane.pid").write_text(str(p.pid), encoding="utf-8")
                    self._vox_push_event("器件管理：已开启 CSI 摄像头与车道识别 (IMX219)", "info")
                else:
                    subprocess.run(["pkill", "-TERM", "-f", "csi_lane_node.py"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                    subprocess.run(["pkill", "-TERM", "-f", "csi_camera_node.py"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                    time.sleep(0.4)
                    subprocess.run(["pkill", "-KILL", "-f", "csi_lane_node.py"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                    subprocess.run(["pkill", "-KILL", "-f", "csi_camera_node.py"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                    self._vox_push_event("器件管理：已关闭 CSI 摄像头 (IMX219)", "info")
                return {"ok": True, "device": dev, "action": act}, HTTPStatus.OK

            if dev == "depth":
                if act == "start":
                    if not _pgrep_alive("astra_camera_node"):
                        log_f = open(log_dir / "astra_camera.log", "wb")
                        p = subprocess.Popen(
                            ["bash", "-lc", "source /opt/ros/humble/setup.bash && source /home/nvidia/jetson_robot_ws/slam_mapping/ws/install/setup.bash && exec ros2 launch astra_camera astra_pro.launch.xml depth_registration:=true"],
                            stdout=log_f, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                            start_new_session=True, close_fds=True,
                        )
                        (log_dir / "astra_camera.pid").write_text(str(p.pid), encoding="utf-8")
                    self._vox_push_event("器件管理：已开启深度摄像头 (Orbbec Astra Pro)", "info")
                else:
                    subprocess.run(["pkill", "-TERM", "-f", "astra_camera"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                    time.sleep(0.5)
                    subprocess.run(["pkill", "-KILL", "-f", "astra_camera"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                    self._vox_push_event("器件管理：已关闭深度摄像头 (Orbbec Astra Pro)", "info")
                return {"ok": True, "device": dev, "action": act}, HTTPStatus.OK

            if dev == "lidar":
                if act == "start":
                    lidar_script = ROBOT_WS_DIR / "sensors" / "ld06" / "scripts" / "ros_scan_node.py"
                    filter_script = VOXGUARD_DIR / "perception" / "lidar_filter" / "nodes" / "scan_bracket_filter_node.py"
                    if not lidar_script.is_file():
                        return {"ok": False, "error": f"未找到只读雷达驱动脚本: {lidar_script}"}, HTTPStatus.NOT_IMPLEMENTED
                    # Idempotent start: skip spawning duplicate driver if already alive (avoids /dev/ttyUSB0 busy)
                    driver_alive = _pgrep_alive("ros_scan_node.py|ldlidar|sllidar")
                    if not driver_alive:
                        log_f = open(log_dir / "lidar_driver.log", "wb")
                        p1 = subprocess.Popen(
                            ["bash", "-lc", f"source /opt/ros/humble/setup.bash && exec python3 {lidar_script} --ros-args -r scan:=/scan_raw"],
                            stdout=log_f, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                            start_new_session=True, close_fds=True,
                        )
                        (log_dir / "lidar_driver.pid").write_text(str(p1.pid), encoding="utf-8")
                    if filter_script.is_file() and not _pgrep_alive("scan_bracket_filter_node.py"):
                        flog = open(log_dir / "scan_filter.log", "wb")
                        p2 = subprocess.Popen(
                            ["bash", "-lc", f"source /opt/ros/humble/setup.bash && exec python3 {filter_script}"],
                            stdout=flog, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                            start_new_session=True, close_fds=True,
                        )
                        (log_dir / "scan_filter.pid").write_text(str(p2.pid), encoding="utf-8")
                    msg_note = "已复用在线雷达驱动并确保支架滤波在线" if driver_alive else "已原子开启 2D 激光雷达 (/scan_raw) + 支架滤波 (/scan)"
                    self._vox_push_event(f"器件管理：{msg_note}", "info")
                    return {"ok": True, "device": dev, "action": act, "reused_driver": driver_alive}, HTTPStatus.OK
                else:
                    subprocess.run(["pkill", "-TERM", "-f", "ros_scan_node.py|ldlidar|scan_bracket_filter_node.py"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                    time.sleep(0.4)
                    subprocess.run(["pkill", "-KILL", "-f", "ros_scan_node.py|ldlidar|scan_bracket_filter_node.py"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                    self._vox_push_event("器件管理：已原子关闭 2D 激光雷达与支架滤波节点", "info")
                return {"ok": True, "device": dev, "action": act}, HTTPStatus.OK

            if dev == "voice":
                res = self.mod_mgr.start_module("voice") if act == "start" else self.mod_mgr.stop_module("voice")
                self._vox_push_event(f"器件管理：{'开启' if act == 'start' else '关闭'} AI 语音交互设备", "info")
                return (res if isinstance(res, dict) else {"ok": True}), (HTTPStatus.OK if res.get("ok", True) else HTTPStatus.CONFLICT)
        except Exception as exc:
            return {"ok": False, "error": str(exc)}, HTTPStatus.INTERNAL_SERVER_ERROR
        finally:
            self._vox_health_ts = 0.0
            self._dev_lock.release()

    def set_slam_mode_exclusive(self, mode: str) -> tuple[dict, int]:
        m = (mode or "off").strip().lower()
        if m not in ("off", "standard", "ekf"):
            return {"ok": False, "error": f"无效的建图模式: {m}"}, HTTPStatus.BAD_REQUEST
        if not self._slam_lock.acquire(blocking=False):
            return {"ok": False, "error": "建图模式切换中，请稍候"}, HTTPStatus.CONFLICT
        try:
            # Always cleanly stop any existing SLAM process first (mutual exclusion)
            self.mod_mgr.stop_module("slam")
            if m == "off":
                self._vox_push_event("建图控制：已停止 SLAM 建图", "info")
                return {"ok": True, "mode": "off"}, HTTPStatus.OK
            target = "normal" if m == "standard" else "ekf_fusion"
            self.mod_mgr.set_slam_mode(target)
            res = self.mod_mgr.start_module("slam")
            if not res.get("ok", True):
                return {"ok": False, "mode": "off", "error": res.get("error", "启动建图失败")}, HTTPStatus.CONFLICT
            self._vox_push_event(f"建图控制：已启动 {'普通 SLAM 建图' if m == 'standard' else 'EKF 多传感器建图'}（互斥保护生效）", "info")
            return {"ok": True, "mode": m}, HTTPStatus.OK
        except Exception as exc:
            return {"ok": False, "error": str(exc)}, HTTPStatus.INTERNAL_SERVER_ERROR
        finally:
            self._slam_lock.release()

    def _check_csi_health_edge(self, svcs: dict | None = None) -> bool:
        """Edge-triggered CSI camera health monitor (writes at most 1 CAMERA log per state transition)."""
        now_wall = time.time()
        with self.lock:
            csi_ts = max(
                float(self._topic_ts_map.get("/csi_camera/image_raw", 0.0)),
                float(self._cam_ts.get("/csi_camera/image_raw", 0.0)),
            )
            csi_live = (csi_ts > 0.0) and ((now_wall - csi_ts) <= 4.0)
        csi_err = False
        if not csi_live:
            log_path = VOXGUARD_DIR / "logs" / "csi_lane.log"
            tail_txt = ""
            try:
                if log_path.is_file():
                    with log_path.open("rb") as f:
                        f.seek(0, os.SEEK_END)
                        sz = f.tell()
                        f.seek(max(0, sz - 2048), os.SEEK_SET)
                        tail_txt = f.read().decode("utf-8", errors="ignore")
            except OSError:
                tail_txt = ""
            if "No cameras available" in tail_txt or "Cannot open camera" in tail_txt:
                csi_err = True
            elif (svcs or {}).get("csi") and not any(
                os.path.exists(f"/dev/video{i}") for i in range(4)
            ):
                csi_err = True
        prev_err = getattr(self, "_csi_error_state", None)
        with self.lock:
            self.vox_state["csi_error"] = bool(csi_err)
        if csi_err:
            if prev_err is not True:
                self._csi_error_state = True
                self.push_event_log(
                    "warn",
                    "CAMERA",
                    "CSI摄像头未检测到 (No cameras available)，请断电检查排线或查看 IMX219 I²C 枚举",
                )
        elif csi_live:
            if prev_err is True:
                self._csi_error_state = False
                self.push_event_log("ok", "CAMERA", "CSI摄像头已恢复在线")
            elif prev_err is None:
                self._csi_error_state = False
        return csi_err

    def _ensure_bg_health_thread(self) -> None:
        if getattr(self, "_bg_health_started", False):
            return
        self._bg_health_started = True
        self._bg_mods_cache = {}
        self._bg_mem_cache = {}

        def _loop():
            while True:
                try:
                    svcs = {
                        "vlm": _vlm_health_ok(),
                        "slow": _pgrep_alive("semantic_grounding_node.py"),
                        "tracker": _pgrep_alive("dynamic_tracker_node.py"),
                        "detector": _pgrep_alive("fast_detector_node.py"),
                        "nav2": _pgrep_alive("bt_navigator|controller_server|planner_server"),
                        "csi": _pgrep_alive("csi_lane_node.py|csi_camera_node.py"),
                        "depth": _pgrep_alive("astra_camera_node"),
                        "lidar": _pgrep_alive("ros_scan_node.py|ldlidar"),
                    }
                    temp_c = read_orin_temp_c()
                    mem_info = read_orin_mem_info()
                    mods = self.mod_mgr.get_all_status(force=True)
                    with self.lock:
                        self._vox_health_cache = svcs
                        self._vox_temp_c = temp_c
                        self._bg_mods_cache = mods
                        self._bg_mem_cache = mem_info
                        self._vox_health_ts = time.monotonic()
                        if self.vox_state["system_status"] != "starting":
                            if svcs["vlm"] and svcs["slow"] and svcs["tracker"]:
                                self.vox_state["system_status"] = "running"
                    self._check_csi_health_edge(svcs)
                except Exception:
                    pass
                time.sleep(5.0)

        threading.Thread(target=_loop, daemon=True).start()

    def get_vox_snapshot(self) -> dict:
        self._ensure_bg_health_thread()
        mods = getattr(self, "_bg_mods_cache", None) or {}
        with self.lock:
            self.vox_state["mem"] = getattr(self, "_bg_mem_cache", None) or {}
            self.vox_state["temp_c"] = self._vox_temp_c
            self.vox_state["services"] = dict(self._vox_health_cache)
            vox_cam_ok = (self._vox_cam_jpeg is not None and (time.time() - self._vox_cam_ts) <= 3.0)
            lane_ok = (self.lane_jpeg is not None and (time.monotonic() - self.last_lane_ts) < 4.0)
            csi_ok = (self.csi_jpeg is not None and (time.monotonic() - self.last_csi_ts) < 4.0)
            frame, frame_topic = self._vox_camera_frame()
            self.vox_state["camera_online"] = frame is not None
            self.vox_state["camera_frame_topic"] = frame_topic
            self.vox_state["camera_fps"] = self.rate_vox_cam.hz() if vox_cam_ok else (self.rate_lane.hz() if lane_ok else (self.rate_csi.hz() if csi_ok else 0.0))
            self.vox_state["camera_res"] = list(self._vox_cam_res)
            self.vox_state["camera_source"] = self._vox_cam_source
            self.vox_state["camera_topic"] = self._vox_cam_topic
            # Auto-timeout inferring flag after 20s to avoid stuck spinner
            if self.vox_state.get("inferring") and (time.time() - float(self.vox_state.get("infer_start_ts") or 0)) > 20.0:
                self.vox_state["inferring"] = False
            # Anchor TTL (15s): only preserve anchor while an anchored ACTIVE/COASTING target remains
            targets = self.vox_state.get("targets") or []
            has_live_target = any(
                bool(t.get("has_semantic")) and str(t.get("state", "")).upper() in ("ACTIVE", "COASTING")
                for t in targets if isinstance(t, dict)
            )
            if self._anchor_ts_mono > 0 and (not has_live_target) and (time.monotonic() - self._anchor_ts_mono) > 15.0:
                self._anchor_ts_mono = 0.0
                self.vox_state["anchor"]["bbox_320x240"] = None
                self.vox_state["anchor"]["bbox"] = None
                self.vox_state["anchor"].pop("bbox_frame_id", None)
                self._anchor_frame = None
                self.vox_state["anchor"]["label"] = ""
            self.vox_state["watchdog_stops"] = self._watchdog_stops
            self.vox_state["estop_latched"] = self._estop_latched
            self.vox_state["drive_epoch"] = self._drive_epoch
            slam_mod = mods.get("slam") or {}
            slam_running = bool(slam_mod.get("running"))
            slam_sub = slam_mod.get("mode", "normal")
            self.vox_state["slam_mode"] = ("ekf" if slam_sub == "ekf_fusion" else "standard") if slam_running else "off"
            scan_online = (self.last_scan_ts > 0.0) and ((time.monotonic() - self.last_scan_ts) <= 2.5)
            now_wall = time.time()
            if self._lane_detect_ts > 0 and (now_wall - self._lane_detect_ts) > 2.5:
                if isinstance(self.vox_state.get("lane_detect"), dict):
                    self.vox_state["lane_detect"]["online"] = False
            csi_topic_ok = (
                (now_wall - self._topic_ts_map.get("/csi_camera/image_raw", 0.0)) <= 2.5
                or (now_wall - self._topic_ts_map.get("/lane_detect/image_debug", 0.0)) <= 2.5
            )
            depth_topic_ok = (now_wall - self._topic_ts_map.get("/camera/color/image_raw", 0.0)) <= 2.5
            self.vox_state["camera_feeds"] = {
                "/camera/color/image_raw": (now_wall - self._cam_ts.get("/camera/color/image_raw", 0.0)) <= 2.5,
                "/camera/depth/image_raw": (now_wall - self._cam_ts.get("/camera/depth/image_raw", 0.0)) <= 2.5,
                "/csi_camera/image_raw": (now_wall - self._cam_ts.get("/csi_camera/image_raw", 0.0)) <= 2.5,
                "/lane_detect/image_debug": (now_wall - self._cam_ts.get("/lane_detect/image_debug", 0.0)) <= 2.5,
            }
            self.vox_state["devices"] = {
                "csi": {"running": bool(self._vox_health_cache.get("csi") or csi_topic_ok), "topic": "/csi_camera/image_raw"},
                "depth": {"running": bool(self._vox_health_cache.get("depth") or depth_topic_ok), "topic": "/camera/color/image_raw"},
                "lidar": {"running": bool(self._vox_health_cache.get("lidar") or scan_online), "online": scan_online, "hz": self.rate_scan.hz() if scan_online else 0.0},
                "voice": {"running": bool((mods.get("voice") or {}).get("running"))},
            }
            return json.loads(json.dumps(self.vox_state))

    def _on_lane_image(self, msg: Image):
        try:
            _now_l = time.monotonic()
            if (_now_l - getattr(self, "_lane_enc_mono", 0.0)) < 0.10:
                return
            self._lane_enc_mono = _now_l
            enc = (msg.encoding or "bgr8").lower()
            h, w = int(msg.height), int(msg.width)
            if enc in ("bgr8", "rgb8"):
                arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((h, w, 3))
                if enc == "rgb8":
                    arr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
            else:
                return
            ok, buf = cv2.imencode(".jpg", arr, [int(cv2.IMWRITE_JPEG_QUALITY), 55])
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
                for key in ("d12_us", "d13_us", "steer_pct", "steer_deg_est"):
                    value = d.get(key, d.get(key.removesuffix("_us")))
                    if isinstance(value, (int, float)) and math.isfinite(value):
                        self.ros_c63a[key] = value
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

    def get_fast_pose(self) -> dict:
        now = time.monotonic()
        with self.lock:
            scan_fresh = (now - self.last_scan_ts) < 3.0
            pts = self.scan_points if scan_fresh else []
            if len(pts) > 260:
                step = max(1, len(pts) // 260)
                pts = pts[::step]
            return {
                "pose": dict(self.pose),
                "scan": {"topic": self.scan_topic, "fresh": scan_fresh, "points": pts},
                "rates": {"scan_hz": self.rate_scan.hz(), "map_hz": self.rate_map.hz()},
                "map": dict(self.map_meta),
                "keepout": dict(self.keepout_meta),
                "lane_vis": dict(self.lane_vis_meta),
            }

    def _get_copilot_status_cached(self) -> dict:
        now = time.monotonic()
        cached = getattr(self, "_copilot_status_cache", None)
        last_ts = float(getattr(self, "_copilot_status_ts", 0.0))
        if cached is not None and (now - last_ts) < 10.0:
            return cached
        if not getattr(self, "_copilot_refreshing", False):
            self._copilot_refreshing = True
            self._copilot_status_ts = now
            def _bg():
                try:
                    self._copilot_status_cache = self.copilot.get_status()
                except Exception:
                    pass
                finally:
                    self._copilot_refreshing = False
            threading.Thread(target=_bg, daemon=True).start()
        return cached if cached is not None else {"active_mode": "CLOUD", "cloud_online": False, "ollama_online": False, "last_error": ""}

    def get_status(self) -> dict:
        # Perform potentially slow I/O (VLM probe, subprocess, log tails) OUTSIDE self.lock
        # so /api/estop and 50ms deadman watchdog are never blocked.
        self._ensure_bg_health_thread()
        modules_snap = getattr(self, "_bg_mods_cache", None) or {}
        csi_snap = self.get_csi_status()
        uart_snap = self._get_merged_uart_mon()
        ai_snap = self._get_copilot_status_cached()
        tts_snap = self.tts.get_config()
        vox_snap = self.get_vox_snapshot()

        now = time.monotonic()
        with self.lock:
            scan_fresh = (now - self.last_scan_ts) < 3.0
            lane_fresh = (now - self.last_lane_ts) < 3.0
            return {
                "timestamp": round(time.time(), 2),
                "map": dict(self.map_meta),
                "keepout": dict(self.keepout_meta),
                "lane_vis": dict(self.lane_vis_meta),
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
                "modules": modules_snap,
                "csi": csi_snap,
                "uart_mon": uart_snap,
                "ai_status": ai_snap,
                "tts_config": tts_snap,
                "alsa_playback_dev": self.alsa_playback_dev,
                "chat_seq": self.chat_seq,
                "chat_feed": list(self.chat_feed),
                "voxguard": vox_snap,
                "servo_sweep": self.get_servo_sweep_snapshot(),
            }

    def reset_mapping(self) -> dict:
        try:
            self.mod_mgr.slam_mode = "ekf_fusion"
            self.mod_mgr.stop_module("slam")
            with self.lock:
                self.map_png = None
                self.map_raw = None
                self.active_map = ""
                self.map_meta = {
                    "available": False, "width": 0, "height": 0,
                    "resolution": 0.05, "origin_x": 0.0, "origin_y": 0.0,
                    "version": self.map_meta.get("version", 0) + 1,
                }
            time.sleep(0.4)
            res = self.mod_mgr.start_module("slam")
            res["mode"] = self.mod_mgr.slam_mode
            return res
        except Exception as e:
            return {"ok": False, "error": str(e)}

    def save_map(self, name: str = "", stop_slam: bool = False) -> dict:
        with self.lock:
            if self.map_raw is None or not self.map_meta.get("available"):
                return {"ok": False, "saved": False, "slam_stopped": False, "error": "当前还没有可用的地图数据，请先开启建图等待出图"}
            grid = self.map_raw.copy()
            meta = dict(self.map_meta)
        occupied_cells = int(np.count_nonzero(grid >= 65))
        free_cells = int(np.count_nonzero((grid >= 0) & (grid < 25)))
        unknown_cells = int(np.count_nonzero(grid < 0))
        if occupied_cells < 20 or free_cells < 50:
            return {
                "ok": False,
                "saved": False,
                "slam_stopped": False,
                "error": f"地图有效栅格过少（占据 {occupied_cells} / 空闲 {free_cells}），请等待雷达稳定出图后再保存",
                "occupied_cells": occupied_cells,
                "free_cells": free_cells,
            }
        maps_dir = self._maps_dir()
        ts_suffix = time.strftime("%Y%m%d_%H%M%S")
        tag = self._safe_map_name(name) or f"map_{ts_suffix}"
        if tag == "map_20261210_152729" or (maps_dir / f"{tag}.yaml").exists() or (maps_dir / f"{tag}.pgm").exists():
            tag = f"{tag}_{ts_suffix}"
        pgm_path = maps_dir / f"{tag}.pgm"
        yaml_path = maps_dir / f"{tag}.yaml"
        pgm = np.full(grid.shape, 205, dtype=np.uint8)
        pgm[(grid >= 0) & (grid < 25)] = 254
        pgm[grid >= 65] = 0
        if not cv2.imwrite(str(pgm_path), np.flipud(pgm)):
            return {"ok": False, "saved": False, "slam_stopped": False, "error": "地图图像写入失败"}
        res_m = float(meta["resolution"])
        width_m = round(float(meta["width"]) * res_m, 2)
        height_m = round(float(meta["height"]) * res_m, 2)
        yaml_txt = (
            f"image: {pgm_path.name}\n"
            f"mode: trinary\n"
            f"resolution: {res_m:.6f}\n"
            f"origin: [{meta['origin_x']:.6f}, {meta['origin_y']:.6f}, {meta.get('origin_yaw', 0.0):.6f}]\n"
            f"negate: 0\n"
            f"occupied_thresh: 0.65\n"
            f"free_thresh: 0.25\n"
        )
        yaml_path.write_text(yaml_txt, encoding="utf-8")
        if not (pgm_path.is_file() and pgm_path.stat().st_size > 0 and yaml_path.is_file()):
            return {"ok": False, "saved": False, "slam_stopped": False, "error": "地图落盘校验失败"}
        slam_stopped = False
        if stop_slam:
            try:
                self.mod_mgr.stop_module("slam")
                slam_stopped = True
            except Exception:
                slam_stopped = False
        return {
            "ok": True,
            "saved": True,
            "map_id": tag,
            "name": tag,
            "pgm": str(pgm_path),
            "yaml": str(yaml_path),
            "size": f"{meta['width']}x{meta['height']}",
            "resolution": round(res_m, 6),
            "width_m": width_m,
            "height_m": height_m,
            "size_m": f"{width_m:.2f}m x {height_m:.2f}m",
            "occupied_cells": occupied_cells,
            "free_cells": free_cells,
            "unknown_cells": unknown_cells,
            "default_cad_available": cad_aligner.is_default_cad_available(),
            "fit_url": f"/cad_fit?map={tag}&autofit=1",
            "slam_stopped": slam_stopped,
        }


    def _maps_dir(self) -> Path:
        d = (Path(__file__).resolve().parent / ".expo-data" / "maps"
             if os.environ.get("VOXGUARD_EXPO_BACKEND") == "1" else ROOT_DIR / "maps")
        d.mkdir(parents=True, exist_ok=True)
        return d

    @staticmethod
    def _safe_map_name(name: str) -> str:
        base = Path((name or "").strip()).stem
        clean = re.sub(r"[^A-Za-z0-9_.-]+", "_", base).strip("._")
        return clean

    def _detect_active_map(self) -> str:
        cur = getattr(self, "active_map", "") or ""
        if cur:
            return cur
        try:
            for entry in os.scandir("/proc"):
                if not entry.name.isdigit():
                    continue
                try:
                    raw = open(f"/proc/{entry.name}/cmdline", "rb").read()
                    if b"ld06_slam.launch.py" in raw and b"map:=" in raw:
                        cmd = raw.replace(b"\x00", b" ").decode("utf-8", "ignore")
                        m = re.search(r"map:=\S+/([^/\s]+)\.yaml", cmd)
                        if m:
                            self.active_map = m.group(1)
                            return self.active_map
                except OSError:
                    continue
        except Exception:
            pass
        return ""

    def list_maps(self) -> dict:
        mdir = self._maps_dir()
        items = []
        for yp in sorted(mdir.glob("*.yaml"), key=lambda p: p.stat().st_mtime, reverse=True):
            name = yp.stem
            pgm_path = mdir / f"{name}.pgm"
            meta = {"resolution": None, "origin": None, "width": None, "height": None}
            try:
                txt = yp.read_text(encoding="utf-8", errors="ignore")
                m_img = re.search(r"^image:\s*(.+)$", txt, re.M)
                if m_img:
                    cand = mdir / m_img.group(1).strip()
                    if cand.is_file():
                        pgm_path = cand
                m_res = re.search(r"^resolution:\s*([0-9.eE+-]+)", txt, re.M)
                if m_res:
                    meta["resolution"] = float(m_res.group(1))
                m_ori = re.search(r"^origin:\s*\[([^\]]+)\]", txt, re.M)
                if m_ori:
                    meta["origin"] = [round(float(x.strip()), 3) for x in m_ori.group(1).split(",")[:3]]
            except Exception:
                pass
            size_kb = 0.0
            if pgm_path.is_file():
                size_kb = round(pgm_path.stat().st_size / 1024.0, 1)
                try:
                    im = cv2.imread(str(pgm_path), cv2.IMREAD_GRAYSCALE)
                    if im is not None:
                        meta["height"], meta["width"] = int(im.shape[0]), int(im.shape[1])
                except Exception:
                    pass
            mtime = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(yp.stat().st_mtime))
            items.append({
                "name": name,
                "yaml": str(yp),
                "pgm": str(pgm_path) if pgm_path.is_file() else "",
                "has_pgm": pgm_path.is_file(),
                "size_kb": size_kb,
                "mtime": mtime,
                **meta,
            })
        return {"ok": True, "active_map": self._detect_active_map(), "maps": items}

    def preview_map_png(self, name: str) -> bytes | None:
        clean = self._safe_map_name(name)
        if not clean:
            return None
        mdir = self._maps_dir()
        pgm_path = mdir / f"{clean}.pgm"
        yp = mdir / f"{clean}.yaml"
        if not pgm_path.is_file() and yp.is_file():
            try:
                m_img = re.search(r"^image:\s*(.+)$", yp.read_text(encoding="utf-8", errors="ignore"), re.M)
                if m_img:
                    pgm_path = mdir / m_img.group(1).strip()
            except Exception:
                pass
        if not pgm_path.is_file():
            return None
        gray = cv2.imread(str(pgm_path), cv2.IMREAD_GRAYSCALE)
        if gray is None:
            return None
        # Render in crisp light theme palette: unknown=slate-200, free=white, occupied=slate-900
        rgb = np.full((gray.shape[0], gray.shape[1], 3), (226, 232, 240), dtype=np.uint8)
        rgb[gray >= 230] = (255, 255, 255)
        rgb[gray <= 50] = (15, 23, 42)
        ok, buf = cv2.imencode(".png", rgb)
        return buf.tobytes() if ok else None



    def _ensure_localization_snapper(self):
        """If nav2_amcl is running, ensure scan_to_map_snap.py is running with max_range=8.5 & offset=-0.10."""
        try:
            if subprocess.run(["pgrep", "-f", "[i]mu_scan_localizer.py"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode == 0:
                return
            r_amcl = subprocess.run(["pgrep", "-f", "/opt/ros/humble/lib/nav2_amcl/amcl"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            if r_amcl.returncode != 0:
                return
            r_snap = subprocess.run(["pgrep", "-f", "scan_to_map_snap.py"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            if r_snap.returncode == 0:
                return
            log_dir = Path("/home/nvidia/jetson_robot_ws/logs")
            log_dir.mkdir(parents=True, exist_ok=True)
            cmd = "source /opt/ros/humble/setup.bash && exec python3 /home/nvidia/jetson_robot_ws/slam_mapping/scripts/scan_to_map_snap.py --min-range 0.26 --max-range 3.8 --laser-offset-x -0.10 --hz 4.0 --search-xy 0.25 --search-deg 15.0 --min-score 0.78 --min-hit-pct 80.0 --min-gain 0.03 --min-shift 0.035 --min-dyaw-deg 2.0 --cooldown 0.4"
            log_f = open(log_dir / "scan_snap.log", "ab")
            subprocess.Popen(["bash", "-lc", cmd], stdout=log_f, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, start_new_session=True, close_fds=True)
            print("[web_viz] Auto-started scan_to_map_snap.py for active AMCL", flush=True)
        except Exception as e:
            print(f"[web_viz] _ensure_localization_snapper warn: {e}", flush=True)

    def _ensure_keepout_overlay(self):
        """Ensure keepout_mask_server & lane_markings_vis_server are running so CAD overlays appear on :8080."""
        mask_yaml = Path("/home/nvidia/VoxGuard/lane_map/maps/lane_keepout_mask.yaml")
        launch_py = Path("/home/nvidia/VoxGuard/lane_map/launch/keepout_mask.launch.py")
        if not mask_yaml.is_file() or not launch_py.is_file():
            return
        try:
            r = subprocess.run(["pgrep", "-f", "keepout_mask_server"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            if r.returncode == 0:
                return
            log_dir = Path("/home/nvidia/jetson_robot_ws/logs")
            log_dir.mkdir(parents=True, exist_ok=True)
            cmd = f"source /opt/ros/humble/setup.bash && exec ros2 launch {launch_py} enable_vis_map:=true"
            log_f = open(log_dir / "keepout_mask.log", "ab")
            subprocess.Popen(
                ["bash", "-lc", cmd],
                stdout=log_f, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                start_new_session=True, close_fds=True,
            )
            print("[web_viz] Auto-started keepout_mask.launch.py (CAD keepout + lane_markings_vis)", flush=True)
        except Exception as e:
            print(f"[web_viz] _ensure_keepout_overlay warn: {e}", flush=True)

    def _preload_slam_map_to_ui(self, clean: str, mdir: Path) -> None:
        ok_m, info, _ = cad_aligner.resolve_slam_map(clean, mdir)
        if not ok_m:
            return
        im = info["image"]
        h, w = im.shape
        # Convert PGM (254=free, 0=occ, 205=unknown) to OccupancyGrid-style int8 for server.py
        grid = np.full((h, w), -1, dtype=np.int8)
        grid[im > 220] = 0
        grid[im < 100] = 100
        grid = np.flipud(grid)
        ok_png, png_bytes, _ = cad_aligner.render_slam_map_png(clean, mdir)
        with self.lock:
            self.map_raw = grid
            if ok_png:
                self.map_png = png_bytes
            self.map_meta = {
                "available": True,
                "width": w,
                "height": h,
                "resolution": float(info["resolution"]),
                "origin_x": float(info["origin"][0]),
                "origin_y": float(info["origin"][1]),
                "origin_yaw": float(info["origin"][2]) if len(info["origin"]) > 2 else 0.0,
                "version": self.map_meta.get("version", 0) + 1,
            }

    def _apply_map_cad_alignment(self, clean: str) -> dict:
        al_res = cad_aligner.get_alignment(clean)
        cid = "default"
        origin_override = None
        if al_res.get("ok") and al_res.get("exists") and isinstance(al_res.get("alignment"), dict):
            al = al_res["alignment"]
            cid = str(al.get("cad_id") or "default")
            ro = al.get("ros_origin")
            if isinstance(ro, list) and len(ro) >= 3:
                origin_override = [float(ro[0]), float(ro[1]), float(ro[2])]
        cad_meta = cad_aligner.load_cad_meta(cid)
        if not cad_meta.get("ok"):
            self._active_cad_origin = None
            return {"applied": False, "reason": cad_meta.get("error", "default_cad_unavailable")}
        eff_origin = origin_override if origin_override is not None else cad_meta["origin"]
        self._active_cad_origin = list(eff_origin) if origin_override is not None else None
        ok_k, png_k, _ = cad_aligner.render_cad_overlay_png(cid, layer="keepout")
        ok_m, png_m, _ = cad_aligner.render_cad_overlay_png(cid, layer="markings")
        with self.lock:
            if ok_k:
                self.keepout_png = png_k
                self.keepout_meta = {
                    "available": True,
                    "width": int(cad_meta["width"]),
                    "height": int(cad_meta["height"]),
                    "resolution": float(cad_meta["resolution"]),
                    "origin_x": float(eff_origin[0]),
                    "origin_y": float(eff_origin[1]),
                    "origin_yaw": float(eff_origin[2]),
                    "version": self.keepout_meta.get("version", 0) + 1,
                }
            if ok_m:
                self.lane_vis_png = png_m
                self.lane_vis_meta = {
                    "available": True,
                    "width": int(cad_meta["width"]),
                    "height": int(cad_meta["height"]),
                    "resolution": float(cad_meta["resolution"]),
                    "origin_x": float(eff_origin[0]),
                    "origin_y": float(eff_origin[1]),
                    "origin_yaw": float(eff_origin[2]),
                    "version": self.lane_vis_meta.get("version", 0) + 1,
                }
        return {"applied": bool(origin_override is not None), "cad_id": cid, "ros_origin": eff_origin}

    def load_map(self, name: str) -> dict:
        clean = self._safe_map_name(name)
        if not clean:
            return {"ok": False, "error": "地图名称无效"}
        mdir = self._maps_dir()
        yp = mdir / f"{clean}.yaml"
        if not yp.is_file():
            return {"ok": False, "error": f"找不到地图文件: {yp}"}
        try:
            # Immediately preload SLAM map & per-map CAD alignment into UI state
            self.active_map = clean
            with self.lock:
                self._load_traffic_lights()
                self._tl_seq += 1
            self._load_saved_route(clean)
            self._preload_slam_map_to_ui(clean, mdir)
            cad_info = self._apply_map_cad_alignment(clean)

            backend = os.environ.get("LOCALIZER_BACKEND", "v5").strip().lower()
            if backend != "legacy_amcl":
                loc_script = Path(__file__).resolve().parent.parent / "scripts" / "start_stable_localization.sh"
                loc_log = Path(__file__).resolve().parent.parent / "logs" / "localization_v5_launch.log"
                loc_log.parent.mkdir(parents=True, exist_ok=True)
                with open(loc_log, "wb") as lf:
                    subprocess.Popen(
                        [str(loc_script), str(yp)],
                        stdout=lf, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                        start_new_session=True, close_fds=True,
                    )
                self.mod_mgr.slam_mode = "localization"
                return {
                    "ok": True,
                    "name": clean,
                    "yaml": str(yp),
                    "mode": "localization",
                    "backend": "v5",
                    "cad_alignment": cad_info,
                }

            # Legacy AMCL fallback (LOCALIZER_BACKEND=legacy_amcl)
            self.mod_mgr.stop_module("slam")
            subprocess.run(
                ["pkill", "-f", "--", "fusion_slam.launch.py|sensors_and_tf.launch.py|ros_scan_node.py|scan_bracket_filter_node.py|scan_adapter.py|ekf_node|c63a_imu_node.py|rf2o_laser_odometry|async_slam_toolbox_node|__node:=map_server|__node:=amcl|lifecycle_manager_localization|start_mapping.sh|scan_to_map_snap.py"],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
            )
            time.sleep(1.0)
            log_path = Path("/home/nvidia/jetson_robot_ws/logs/slam.log")
            log_f = open(log_path, "wb")
            subprocess.Popen(
                ["/home/nvidia/jetson_robot_ws/slam_mapping/scripts/start_mapping.sh", "localization", f"map:={yp}"],
                stdout=log_f, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                start_new_session=True, close_fds=True,
            )
            threading.Thread(target=self._ensure_keepout_overlay, daemon=True).start()
            # Ensure map_server & amcl are active (auto-recover Humble amcl startup SIGSEGV), then global-match + start snapper
            def _kick_amcl():
                try:
                    time.sleep(7.0)
                    cmd = (
                        "source /opt/ros/humble/setup.bash; "
                        "MS=$(timeout 6s ros2 lifecycle get /map_server 2>/dev/null || true); "
                        "echo $MS | grep -q 'inactive' && timeout 6s ros2 lifecycle set /map_server activate >/dev/null 2>&1 || true; "
                        "if ! pgrep -f '/opt/ros/humble/lib/nav2_amcl/amcl' >/dev/null 2>&1; then "
                        "  nohup /opt/ros/humble/lib/nav2_amcl/amcl --ros-args -r __node:=amcl --params-file /home/nvidia/jetson_robot_ws/slam_mapping/config/amcl.yaml >/tmp/amcl_live.log 2>&1 </dev/null & "
                        "  sleep 3; "
                        "fi; "
                        "AS=$(timeout 6s ros2 lifecycle get /amcl 2>/dev/null || true); "
                        "echo $AS | grep -q 'unconfigured' && timeout 8s ros2 lifecycle set /amcl configure >/dev/null 2>&1 || true; "
                        "sleep 1; "
                        "AS=$(timeout 6s ros2 lifecycle get /amcl 2>/dev/null || true); "
                        "echo $AS | grep -q 'inactive' && timeout 8s ros2 lifecycle set /amcl activate >/dev/null 2>&1 || true; "
                        "sleep 1; "
                        "timeout 20s python3 /home/nvidia/jetson_robot_ws/slam_mapping/scripts/global_scan_match_init.py --min-range 0.26 --max-range 3.8 --laser-offset-x -0.10 >/home/nvidia/jetson_robot_ws/logs/global_init.log 2>&1 || true; "
                        "pkill -f '[s]can_to_map_snap.py' 2>/dev/null || true; "
                        "nohup python3 /home/nvidia/jetson_robot_ws/slam_mapping/scripts/scan_to_map_snap.py --min-range 0.26 --max-range 3.8 --laser-offset-x -0.10 --hz 4.0 --search-xy 0.25 --search-deg 15.0 --min-score 0.78 --min-hit-pct 80.0 --min-gain 0.03 --min-shift 0.035 --min-dyaw-deg 2.0 --cooldown 0.4 >/home/nvidia/jetson_robot_ws/logs/scan_snap.log 2>&1 </dev/null &"
                    )
                    subprocess.run(["bash", "-lc", cmd], timeout=55)
                except Exception as ex:
                    print(f"[load_map._kick_amcl] warn: {ex}", flush=True)
            threading.Thread(target=_kick_amcl, daemon=True).start()
            return {"ok": True, "name": clean, "yaml": str(yp), "mode": "localization"}
        except Exception as e:
            return {"ok": False, "error": str(e)}

    def upload_map(self, name: str, yaml_text: str, pgm_b64: str, auto_load: bool = False) -> dict:
        clean = self._safe_map_name(name)
        if not clean:
            clean = time.strftime("imported_%Y%m%d_%H%M%S")
        if not yaml_text or not pgm_b64:
            return {"ok": False, "error": "需要同时提供 .yaml 和 .pgm 文件"}
        try:
            if "," in pgm_b64:
                pgm_b64 = pgm_b64.split(",", 1)[1]
            pgm_bytes = base64.b64decode(pgm_b64)
            if len(pgm_bytes) < 16 or len(pgm_bytes) > 25 * 1024 * 1024:
                return {"ok": False, "error": "PGM 文件大小异常"}
            mdir = self._maps_dir()
            pgm_path = mdir / f"{clean}.pgm"
            yaml_path = mdir / f"{clean}.yaml"
            pgm_path.write_bytes(pgm_bytes)
            # Ensure image field in YAML matches saved pgm filename
            if re.search(r"^image:\s*.+$", yaml_text, re.M):
                yaml_fixed = re.sub(r"^image:\s*.+$", f"image: {clean}.pgm", yaml_text, count=1, flags=re.M)
            else:
                yaml_fixed = f"image: {clean}.pgm\n" + yaml_text
            yaml_path.write_text(yaml_fixed, encoding="utf-8")
            res = {"ok": True, "name": clean, "yaml": str(yaml_path), "pgm": str(pgm_path)}
            if auto_load:
                res["load"] = self.load_map(clean)
            return res
        except Exception as e:
            return {"ok": False, "error": str(e)}

    def delete_map(self, name: str) -> dict:
        clean = self._safe_map_name(name)
        if not clean:
            return {"ok": False, "error": "地图名称无效"}
        mdir = self._maps_dir()
        deleted = []
        for ext in (".yaml", ".pgm"):
            fp = mdir / f"{clean}{ext}"
            if fp.is_file():
                fp.unlink()
                deleted.append(fp.name)
        if getattr(self, "active_map", "") == clean:
            self.active_map = ""
        return {"ok": bool(deleted), "deleted": deleted, "error": "" if deleted else "未找到对应地图文件"}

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
                    self.csi_frame_topic = "/image_raw"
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
        def do_DELETE(self):
            path = self.path.split("?", 1)[0]
            if path.startswith("/api/cad/routes/"):
                rid = unquote(path[len("/api/cad/routes/"):]).strip()
                qs = parse_qs(self.path.split("?", 1)[1]) if "?" in self.path else {}
                cid = (qs.get("cad_id") or [""])[0].strip()
                res = cad_aligner.unbind_cad_route(rid, cad_id=cid)
                self._send_json(res, HTTPStatus.OK if res.get("ok") else HTTPStatus.NOT_FOUND)
                return
            self._send_json({"ok": False, "error": f"not found: {path}"}, HTTPStatus.NOT_FOUND)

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
            if path in ("/", "/index.html", "/static/index.html"):
                html = (STATIC_DIR / "index.html").read_bytes()
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
                self.send_header("Content-Length", str(len(html)))
                self.end_headers()
                self.wfile.write(html)
            elif path.startswith("/static/"):
                rel = path[len("/static/"):].lstrip("/")
                try:
                    target = (STATIC_DIR / rel).resolve()
                    target.relative_to(STATIC_DIR.resolve())
                except Exception:
                    self.send_error(HTTPStatus.FORBIDDEN)
                    return
                if not target.is_file():
                    self.send_error(HTTPStatus.NOT_FOUND)
                    return
                ctype = {
                    ".css": "text/css; charset=utf-8",
                    ".js": "application/javascript; charset=utf-8",
                    ".html": "text/html; charset=utf-8",
                    ".png": "image/png",
                    ".jpg": "image/jpeg",
                    ".svg": "image/svg+xml",
                }.get(target.suffix.lower(), "application/octet-stream")
                data = target.read_bytes()
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", ctype)
                self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            elif path == "/api/fast_pose":
                self._send_json(ros_node.get_fast_pose())
            elif path == "/api/pose_stream":
                with ros_node._sse_lock:
                    if ros_node._sse_clients >= 8:
                        self._send_json({"ok": False, "error": "SSE 连接数已达上限"}, HTTPStatus.SERVICE_UNAVAILABLE)
                        return
                    ros_node._sse_clients += 1
                try:
                    try:
                        self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                        self.connection.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 32768)
                        self.connection.settimeout(4.0)
                    except Exception:
                        pass
                    self.send_response(HTTPStatus.OK)
                    self.send_header("Content-Type", "text/event-stream; charset=utf-8")
                    self.send_header("Cache-Control", "no-store")
                    self.send_header("Connection", "keep-alive")
                    self.send_header("X-Accel-Buffering", "no")
                    self.end_headers()
                    _tick_i = 0
                    while True:
                        if _sock_outq(self.connection) > 16384:
                            time.sleep(0.03)
                            continue
                        fp = ros_node.get_fast_pose()
                        sc = fp.get("scan") or {}
                        pts = sc.get("points") or []
                        step = max(1, math.ceil(len(pts) / 180))
                        slim = {
                            "pose": fp.get("pose"),
                            "scan": {"fresh": sc.get("fresh", False), "points": [[round(p[0], 2), round(p[1], 2)] for p in pts[::step]]},
                        }
                        # Send map metadata every 10th frame (or first frame)
                        if (_tick_i % 10) == 0:
                            slim["map"] = fp.get("map")
                        if (_tick_i % 2) == 0:
                            nav = ros_node.get_nav_slim()
                            slim["nav"] = {k: nav[k] for k in ("active", "state", "path_seq", "lookahead",
                                                               "dist_m", "alpha_deg", "vx", "steer", "relocalizing")}
                            slim["route_seq"] = nav["route"]["seq"]
                            slim["servo"] = ros_node._get_servo_snapshot()

                        _tick_i += 1
                        payload = json.dumps(slim, separators=(",", ":"), ensure_ascii=False)
                        while len(payload.encode("utf-8")) >= 4500 and slim["scan"]["points"]:
                            slim["scan"]["points"] = slim["scan"]["points"][::2] if len(slim["scan"]["points"]) > 1 else []
                            payload = json.dumps(slim, separators=(",", ":"), ensure_ascii=False)
                        self.wfile.write(f"data: {payload}\n\n".encode("utf-8"))
                        self.wfile.flush()
                        time.sleep(0.05)
                except (BrokenPipeError, ConnectionResetError, TimeoutError, socket.timeout, OSError):
                    pass
                finally:
                    with ros_node._sse_lock:
                        ros_node._sse_clients = max(0, ros_node._sse_clients - 1)
            elif path == "/api/nav/state":
                self._send_json(ros_node.get_nav_snapshot())
            elif path == "/api/nav/config":
                self._send_json(ros_node.update_nav_config({}))
            elif path == "/api/route":
                self._send_json(ros_node.get_route_snapshot())
            elif path == "/api/route/list":
                self._send_json(ros_node.get_route_list())
            elif path == "/api/servo":
                self._send_json({"ok": True, **ros_node._get_servo_snapshot()})
            elif path == "/api/nav/traffic_lights":
                self._send_json(ros_node.get_traffic_lights())
            elif path == "/api/nav/status":
                self._send_json({"ok": True, **ros_node.get_nav_slim()})
            elif path == "/api/nav/logs":
                qs = parse_qs(self.path.partition("?")[2])
                since_seq = int((qs.get("since_seq") or ["0"])[0] or 0)
                limit = int((qs.get("limit") or ["60"])[0] or 60)
                self._send_json({"ok": True, "logs": ros_node.get_event_logs(since_seq=since_seq, limit=limit)})
            elif path == "/api/status":
                self._send_json(ros_node.get_status())
            elif path == "/api/live/state":
                self._send_json(ros_node.get_vox_snapshot())
            elif path == "/api/devices/status":
                self._send_json({"ok": True, "devices": ros_node.get_vox_snapshot().get("devices", {})})
            elif path == "/api/lidar/scan":
                self._send_json(ros_node.get_lidar_scan())
            elif path == "/api/camera/sources":
                self._send_json(ros_node.list_camera_sources())
            elif path == "/api/camera/anchor.jpg":
                frame_id = parse_qs(self.path.partition("?")[2]).get("id", [""])[0]
                jpg = ros_node.get_anchor_frame(frame_id)
                if jpg is None:
                    self._send_json({"ok": False, "error": "推理帧已过期"}, HTTPStatus.NOT_FOUND)
                    return
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(jpg)))
                self.end_headers()
                self.wfile.write(jpg)
            elif path == "/api/camera/frame.jpg":
                req_topic = parse_qs(self.path.partition("?")[2]).get("topic", [""])[0].strip()
                if req_topic:
                    jpg, online = ros_node.get_topic_camera_jpeg(req_topic)
                else:
                    jpg, online = ros_node.get_vox_camera_jpeg()
                if online and jpg is not None:
                    self.send_response(HTTPStatus.OK)
                    self.send_header("Content-Type", "image/jpeg")
                    self.send_header("Cache-Control", "no-store")
                    self.send_header("Content-Length", str(len(jpg)))
                    self.end_headers()
                    self.wfile.write(jpg)
                else:
                    self._send_json({"ok": False, "camera_online": False, "topic": req_topic or RGB_TOPIC}, HTTPStatus.SERVICE_UNAVAILABLE)
            elif path == "/api/camera/stream":
                import socket as _sock
                client_ip = str(self.client_address[0] if self.client_address else "unknown")
                if not hasattr(ros_node, "_mjpeg_lock"):
                    ros_node._mjpeg_lock = threading.Lock()
                    ros_node._mjpeg_seq = 0
                    ros_node._mjpeg_active = {}
                with ros_node._mjpeg_lock:
                    ros_node._mjpeg_seq += 1
                    my_tok = ros_node._mjpeg_seq
                    prev_entry = ros_node._mjpeg_active.get(client_ip)
                    ros_node._mjpeg_active[client_ip] = (my_tok, self.connection)
                if prev_entry is not None:
                    _prev_tok, prev_conn = prev_entry
                    try:
                        prev_conn.shutdown(_sock.SHUT_RDWR)
                    except Exception:
                        pass
                    try:
                        prev_conn.close()
                    except Exception:
                        pass
                try:
                    self.connection.setsockopt(_sock.SOL_SOCKET, _sock.SO_SNDBUF, 32768)
                    self.connection.settimeout(2.0)
                except Exception:
                    pass
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-cache, no-store, must-revalidate")
                self.end_headers()
                try:
                    last_seq = -1
                    last_send_mono = 0.0
                    fast_interval = 0.135  # ~7.4 FPS on healthy/LAN links
                    slow_interval = 0.40   # 2.5 FPS on congested / DERP relay links
                    cur_interval = fast_interval
                    fast_ok_streak = 0
                    while True:
                        with ros_node._mjpeg_lock:
                            cur_entry = ros_node._mjpeg_active.get(client_ip)
                            if cur_entry is None or cur_entry[0] != my_tok:
                                break
                        with ros_node.lane_cond:
                            if ros_node.lane_seq == last_seq:
                                ros_node.lane_cond.wait(timeout=0.35)
                            cur_seq = ros_node.lane_seq
                        if cur_seq == last_seq:
                            continue
                        now_m = time.monotonic()
                        wait_rem = cur_interval - (now_m - last_send_mono)
                        if wait_rem > 0.005:
                            time.sleep(wait_rem)
                        jpg, online = ros_node.get_vox_camera_jpeg()
                        if online and jpg is not None:
                            t_w0 = time.monotonic()
                            self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n")
                            self.wfile.write(f"Content-Length: {len(jpg)}\r\n\r\n".encode("ascii"))
                            self.wfile.write(jpg)
                            self.wfile.write(b"\r\n")
                            self.wfile.flush()
                            t_w1 = time.monotonic()
                            write_ms = (t_w1 - t_w0) * 1000.0
                            if write_ms > 80.0:
                                cur_interval = slow_interval
                                fast_ok_streak = 0
                            elif write_ms <= 40.0:
                                fast_ok_streak += 1
                                if fast_ok_streak >= 6:
                                    cur_interval = fast_interval
                            last_seq = cur_seq
                            last_send_mono = t_w1
                except (BrokenPipeError, ConnectionResetError, TimeoutError, _sock.timeout, OSError):
                    pass
                finally:
                    with ros_node._mjpeg_lock:
                        cur_entry = ros_node._mjpeg_active.get(client_ip)
                        if cur_entry is not None and cur_entry[0] == my_tok:
                            ros_node._mjpeg_active.pop(client_ip, None)
            elif path == "/api/params":
                self._send_json(ros_node.get_status()["params"])
            elif path == "/api/modules":
                self._send_json(ros_node.mod_mgr.get_all_status())
            elif path == "/api/voice/rules":
                rules = json.loads(VOICE_RULES_FILE.read_text(encoding="utf-8")) if VOICE_RULES_FILE.is_file() else []
                self._send_json({"ok": True, "rules": rules})
            elif path == "/cad_fit":
                fit_html = STATIC_DIR / "cad_fit.html"
                if not fit_html.is_file():
                    self.send_response(HTTPStatus.NOT_FOUND)
                    self.end_headers()
                    return
                body_bytes = fit_html.read_bytes()
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(body_bytes)))
                self.end_headers()
                self.wfile.write(body_bytes)
            elif path == "/api/map/cad/default":
                qs = parse_qs(self.path.split("?", 1)[1]) if "?" in self.path else {}
                cid = (qs.get("cad_id") or ["default"])[0]
                meta = cad_aligner.load_cad_meta(cid)
                meta["available_cads"] = cad_aligner.list_available_cads()
                self._send_json(meta)
            elif path == "/api/map/cad/image":
                qs = parse_qs(self.path.split("?", 1)[1]) if "?" in self.path else {}
                cid = (qs.get("cad_id") or ["default"])[0]
                layer = (qs.get("layer") or ["keepout"])[0]
                ok_img, png, err_img = cad_aligner.render_cad_overlay_png(cid, layer=layer)
                if not ok_img:
                    self._send_json({"ok": False, "error": err_img}, HTTPStatus.NOT_FOUND)
                    return
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "image/png")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(png)))
                self.end_headers()
                self.wfile.write(png)
            elif path == "/api/map/slam/meta":
                qs = parse_qs(self.path.split("?", 1)[1]) if "?" in self.path else {}
                mid = (qs.get("map_id") or qs.get("map") or [""])[0]
                ok_m, info, err_m = cad_aligner.resolve_slam_map(mid, ros_node._maps_dir())
                if not ok_m:
                    self._send_json({"ok": False, "error": err_m}, HTTPStatus.BAD_REQUEST)
                    return
                info_out = {k: v for k, v in info.items() if k != "image"}
                info_out["ok"] = True
                info_out["image_url"] = f"/api/map/slam/image?map_id={info['map_id']}"
                self._send_json(info_out)
            elif path == "/api/map/slam/image":
                qs = parse_qs(self.path.split("?", 1)[1]) if "?" in self.path else {}
                mid = (qs.get("map_id") or qs.get("map") or [""])[0]
                ok_img, png, err_img = cad_aligner.render_slam_map_png(mid, ros_node._maps_dir())
                if not ok_img:
                    self._send_json({"ok": False, "error": err_img}, HTTPStatus.NOT_FOUND)
                    return
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "image/png")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(png)))
                self.end_headers()
                self.wfile.write(png)
            elif path == "/api/map/cad/alignment":
                qs = parse_qs(self.path.split("?", 1)[1]) if "?" in self.path else {}
                mid = (qs.get("map_id") or qs.get("map") or [""])[0]
                res = cad_aligner.get_alignment(mid)
                self._send_json(res, HTTPStatus.OK if res.get("ok") else HTTPStatus.BAD_REQUEST)
            elif path == "/api/cad/routes":
                qs = parse_qs(self.path.split("?", 1)[1]) if "?" in self.path else {}
                cur_mid = ros_node._current_tl_map_id() if hasattr(ros_node, "_current_tl_map_id") else ""
                al_res = cad_aligner.get_alignment(cur_mid) if cur_mid else {"exists": False}
                al = al_res.get("alignment") if al_res.get("exists") else None
                cid = (qs.get("cad_id") or [(al or {}).get("cad_id") or "default"])[0]
                inc_pts = (qs.get("include_points") or ["0"])[0].strip() in ("1", "true", "yes")
                res = cad_aligner.get_cad_bound_routes(cid, include_points=inc_pts)
                if res.get("ok"):
                    res["current_map_id"] = cur_mid
                    res["current_map_aligned"] = bool(al is not None)
                self._send_json(res, HTTPStatus.OK if res.get("ok") else HTTPStatus.BAD_REQUEST)
            elif path == "/api/cad/source_routes":
                qs = parse_qs(self.path.split("?", 1)[1]) if "?" in self.path else {}
                req_mid = (qs.get("map_id") or [""])[0].strip()
                res = cad_aligner.list_source_maps_and_routes(ros_node._routes_dir, map_id=req_mid)
                self._send_json(res, HTTPStatus.OK)
            elif path == "/api/maps":
                self._send_json(ros_node.list_maps())
            elif path == "/api/maps/preview":
                qs = parse_qs(self.path.split("?", 1)[1]) if "?" in self.path else {}
                mname = (qs.get("name") or [""])[0]
                png = ros_node.preview_map_png(mname)
                if png is None:
                    self.send_response(HTTPStatus.NOT_FOUND)
                    self.end_headers()
                    return
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "image/png")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(png)))
                self.end_headers()
                self.wfile.write(png)
            elif path == "/api/keepout.png":
                png = ros_node.get_keepout_png()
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
            elif path == "/api/lane_vis.png":
                png = ros_node.get_lane_vis_png()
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
                try:
                    self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    self.connection.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 32768)
                except Exception:
                    pass
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                try:
                    last_seq = -1
                    while True:
                        if _sock_outq(self.connection) > 8192:
                            time.sleep(0.16)
                            continue
                        jpg, last_seq = ros_node.get_lane_jpeg_wait(last_seq, timeout=0.5)
                        frame = jpg if jpg is not None else placeholder
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n")
                        self.wfile.write(f"Content-Length: {len(frame)}\r\n\r\n".encode("ascii"))
                        self.wfile.write(frame)
                        self.wfile.write(b"\r\n")
                        self.wfile.flush()
                        time.sleep(0.15)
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
            try:
                length = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                self._send_json({"ok": False, "error": "invalid Content-Length"}, HTTPStatus.BAD_REQUEST)
                return
            if length < 0 or length > 30 * 1024 * 1024:
                self._send_json({"ok": False, "error": "payload too large (max 30MB)"}, HTTPStatus.REQUEST_ENTITY_TOO_LARGE)
                return
            raw = self.rfile.read(length) if length > 0 else b"{}"
            try:
                body = json.loads(raw.decode("utf-8"))
            except Exception:
                self._send_json({"ok": False, "error": "invalid json"}, HTTPStatus.BAD_REQUEST)
                return
            if not isinstance(body, dict):
                self._send_json({"ok": False, "error": "expected a JSON object"}, HTTPStatus.BAD_REQUEST)
                return
            if path == "/api/servo/sweep/start":
                res, code = ros_node.start_servo_sweep(body)
                self._send_json(res, code)
                return
            elif path == "/api/servo/sweep/stop":
                self._send_json(ros_node.stop_servo_sweep())
                return
            if path == "/api/nav/config":
                self._send_json(ros_node.update_nav_config(body))
            elif path == "/api/nav/config/save":
                self._send_json(ros_node.save_nav_config(body))
            elif path == "/api/nav/config/reset":
                self._send_json(ros_node.reset_nav_config(save_disk=bool(body.get("save_disk", True))))
            elif path == "/api/nav/goal":
                self._send_json(ros_node.set_nav_goal(body))
            elif path == "/api/nav/cancel":
                self._send_json(ros_node.cancel_nav())
            elif path == "/api/route/record/start":
                self._send_json(ros_node.start_route_record())
            elif path == "/api/route/record/stop":
                self._send_json(ros_node.stop_route_record(body))
            elif path == "/api/route/select":
                self._send_json(ros_node.select_route(body))
            elif path == "/api/route/delete":
                self._send_json(ros_node.delete_route(body))
            elif path == "/api/route/clear":
                self._send_json(ros_node.clear_route())
            elif path == "/api/route/loop":
                self._send_json(ros_node.start_route_loop(body))
            elif path == "/api/route/special_zone/add":
                self._send_json(ros_node.add_special_zone(body))
            elif path == "/api/route/special_zone/delete":
                self._send_json(ros_node.delete_special_zone(body))
            elif path == "/api/route/special_zone/clear":
                self._send_json(ros_node.clear_special_zones())
            elif path == "/api/nav/traffic_lights/add":
                self._send_json(ros_node.add_traffic_light(body))
            elif path == "/api/nav/traffic_lights/delete":
                self._send_json(ros_node.delete_traffic_light(body))
            elif path == "/api/nav/traffic_lights/undo":
                self._send_json(ros_node.undo_traffic_light())
            elif path == "/api/nav/traffic_lights/clear":
                self._send_json(ros_node.clear_traffic_lights())
            elif path == "/api/nav/relocalize":
                self._send_json(ros_node.trigger_relocalize(body))
            elif path == "/api/nav/logs/clear":
                self._send_json(ros_node.clear_event_logs())
            elif path == "/api/voice/test":
                key = str(body.get("key", "tl_green_go")).strip()
                force = bool(body.get("force", True))
                ok_a = ros_node.announcer.announce(key, force=force) if hasattr(ros_node, "announcer") else False
                self._send_json({"ok": bool(ok_a), "key": key, "voice": ros_node.announcer.get_snapshot() if hasattr(ros_node, "announcer") else {}})
            elif path == "/api/voice":
                val = body.get("text", "")
                ros_node.send_voice_cmd(json.dumps(val) if isinstance(val, dict) else str(val))
                self._send_json({"ok": True})
            elif path == "/api/tts/config":
                cfg = ros_node.tts.update_config(body)
                self._send_json({"ok": True, "tts_config": cfg})
            elif path == "/api/uart/send":
                mode = str(body.get("mode", "chassis"))
                if mode == "structured":
                    result, status = ros_node.send_manual_drive(body)
                    self._send_json(result, status)
                    return
                elif ros_node.get_nav_slim()["active"]:
                    self._send_json({"ok": False, "error": "请先停止导航"}, HTTPStatus.CONFLICT)
                    return
                elif mode == "chassis":
                    r = ros_node.uart_mon.send_chassis_test(
                        int(body.get("lin", 150)), int(body.get("ang", -50)), int(body.get("flags", 1))
                    )
                elif mode == "burst":
                    r = ros_node.uart_mon.send_loopback_burst(int(body.get("count", 5)))
                else:
                    r = ros_node.uart_mon.send_custom(mode, str(body.get("data", "")))
                self._send_json(r, HTTPStatus.LOCKED if r.get("code") == "estop_locked" else HTTPStatus.OK)
            elif path == "/api/uart/port":
                r = ros_node.uart_mon.set_port(str(body.get("port", "auto")), body.get("baud"))
                self._send_json(r)
            elif path == "/api/uart/periodic":
                if body.get("action") == "stop":
                    self._send_json(ros_node.uart_mon.periodic_stop())
                elif ros_node.get_nav_slim()["active"]:
                    self._send_json({"ok": False, "error": "请先停止导航"}, HTTPStatus.CONFLICT)
                else:
                    result = ros_node.uart_mon.periodic_start(str(body.get("data", "")), float(body.get("interval", 0.1)))
                    self._send_json(result, HTTPStatus.LOCKED if result.get("code") == "estop_locked" else HTTPStatus.OK)
            elif path == "/api/map/save":
                self._send_json(ros_node.save_map(str(body.get("name", "")), stop_slam=bool(body.get("stop_slam", False))))
            elif path == "/api/map/cad/autofit":
                res = cad_aligner.autofit_cad_to_slam(
                    map_id=str(body.get("map_id") or body.get("map") or ""),
                    maps_dir=ros_node._maps_dir(),
                    cad_id=str(body.get("cad_id") or "default"),
                    initial_guess=body.get("initial_guess") if isinstance(body.get("initial_guess"), dict) else None,
                    allow_scale=bool(body.get("allow_scale", False)),
                    scale_override=float(body.get("scale", 1.0) or 1.0),
                )
                self._send_json(res, HTTPStatus.OK)
            elif path == "/api/map/cad/alignment":
                res = cad_aligner.save_alignment(body, maps_dir=ros_node._maps_dir())
                if res.get("ok") and isinstance(res.get("alignment"), dict):
                    al = res["alignment"]
                    store_cfg = cad_aligner.load_cad_bound_routes()
                    want_auto = bool(body.get("auto_apply_routes", store_cfg.get("auto_apply", True)))
                    if want_auto:
                        sel_ids = body.get("selected_route_ids")
                        if not isinstance(sel_ids, list):
                            sel_ids = None
                        proj = cad_aligner.project_cad_routes_to_map(
                            map_id=str(al.get("map_id") or ""),
                            alignment=al,
                            routes_dir=ros_node._routes_dir,
                            selected_ids=sel_ids,
                        )
                        res["projected_routes"] = proj
                        if proj.get("ok") and int(proj.get("applied_count", 0)) > 0:
                            cur_mid = ros_node._current_tl_map_id()
                            if cur_mid == str(al.get("map_id") or ""):
                                ros_node.reload_routes_for_current_map()
                            ros_node.push_event_log(
                                "ok",
                                "NAV",
                                f"CAD 拟合完成，自动投影覆盖 {proj['applied_count']} 条绑定路线到 {al.get('map_id')}: {', '.join(proj.get('route_names') or [])}",
                            )
                self._send_json(res, HTTPStatus.OK if res.get("ok") else HTTPStatus.BAD_REQUEST)
            elif path == "/api/cad/routes/bind":
                req_rid = str(body.get("route_id") or "").strip()
                src_mid = str(body.get("source_map_id") or body.get("map_id") or "").strip()
                if src_mid:
                    rt_entry, slot_idx = cad_aligner.load_route_from_map_file(src_mid, req_rid, ros_node._routes_dir)
                    mid = src_mid
                else:
                    rt_entry, slot_idx, mid = ros_node.get_route_for_cad_bind(req_rid)
                if rt_entry is None:
                    self._send_json({"ok": False, "error": f"地图 {mid or '(未指定)'} 暂无可绑定的路线，请先选择源地图与路线"}, HTTPStatus.BAD_REQUEST)
                    return
                al = body.get("alignment") if isinstance(body.get("alignment"), dict) else None
                if al is None:
                    al_res = cad_aligner.get_alignment(mid)
                    al = al_res.get("alignment") if al_res.get("exists") else None
                if al is None:
                    self._send_json({"ok": False, "error": f"地图 {mid} 尚未完成 CAD 拟合配准，无法绑定路线"}, HTTPStatus.BAD_REQUEST)
                    return
                cid = str(body.get("cad_id") or al.get("cad_id") or "default").strip() or "default"
                res = cad_aligner.bind_route_to_cad(
                    cad_id=cid,
                    route_entry=rt_entry,
                    alignment=al,
                    source_map_id=mid,
                    slot_index=slot_idx,
                )
                if res.get("ok"):
                    ros_node.push_event_log(
                        "ok",
                        "NAV",
                        f"已将路线「{rt_entry.get('name')}」绑定至 CAD ({cid})，共 {res.get('point_count')} 点",
                    )
                self._send_json(res, HTTPStatus.OK if res.get("ok") else HTTPStatus.BAD_REQUEST)
            elif path == "/api/cad/routes/auto_apply":
                res = cad_aligner.set_cad_routes_auto_apply(bool(body.get("auto_apply", True)))
                self._send_json(res, HTTPStatus.OK)
            elif path == "/api/cad/routes/apply":
                cur_mid = ros_node._current_tl_map_id()
                mid = str(body.get("map_id") or cur_mid or "").strip()
                al = body.get("alignment") if isinstance(body.get("alignment"), dict) else None
                if al is None:
                    al_res = cad_aligner.get_alignment(mid)
                    al = al_res.get("alignment") if al_res.get("exists") else None
                if al is None:
                    self._send_json({"ok": False, "error": f"地图 {mid} 尚未完成 CAD 拟合配准，无法投影路线"}, HTTPStatus.BAD_REQUEST)
                    return
                res = cad_aligner.project_cad_routes_to_map(
                    map_id=mid,
                    alignment=al,
                    routes_dir=ros_node._routes_dir,
                )
                if res.get("ok") and mid == cur_mid:
                    res["route_snapshot"] = ros_node.reload_routes_for_current_map()
                    if int(res.get("applied_count", 0)) > 0:
                        ros_node.push_event_log(
                            "ok",
                            "NAV",
                            f"已从 CAD ({res.get('cad_id')}) 投影覆盖 {res['applied_count']} 条路线到 {mid}: {', '.join(res.get('route_names') or [])}",
                        )
                self._send_json(res, HTTPStatus.OK if res.get("ok") else HTTPStatus.BAD_REQUEST)
            elif path == "/api/map/cad/upload":
                res = cad_aligner.save_uploaded_cad(
                    name=str(body.get("name", "")),
                    image_b64=str(body.get("image_b64", "")),
                    resolution=float(body.get("resolution", 0.02) or 0.02),
                )
                self._send_json(res, HTTPStatus.OK if res.get("ok") else HTTPStatus.BAD_REQUEST)
            elif path == "/api/map/reset":
                ros_node.cancel_nav("地图重置")
                self._send_json(ros_node.reset_mapping())
            elif path == "/api/map/load":
                ros_node.cancel_nav("切换地图")
                self._send_json(ros_node.load_map(str(body.get("name", ""))))
            elif path == "/api/map/upload":
                self._send_json(ros_node.upload_map(str(body.get("name", "")), str(body.get("yaml_text", "")), str(body.get("pgm_b64", "")), bool(body.get("auto_load", False))))
            elif path == "/api/map/delete":
                self._send_json(ros_node.delete_map(str(body.get("name", ""))))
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
                if "estop" not in body:
                    ros_node.send_control(body)
                    self._send_json({"ok": True, "control": body})
                elif body["estop"] is True:
                    self._send_json(ros_node.trigger_estop())
                elif body["estop"] is False:
                    result = ros_node.release_estop(body.get("epoch"))
                    self._send_json(result, HTTPStatus.OK if result.get("ok") else HTTPStatus.CONFLICT)
                else:
                    self._send_json({"ok": False, "error": "estop must be boolean"}, HTTPStatus.BAD_REQUEST)
            elif path == "/api/params":
                save = bool(body.pop("save", False))
                updated = ros_node.update_params(body, save=save)
                self._send_json({"ok": True, "saved": save, "params": updated})
            elif path == "/api/command":
                cmd = str(body.get("command", "")).strip()
                if not cmd:
                    self._send_json({"ok": False, "error": "指令不能为空"}, HTTPStatus.BAD_REQUEST)
                    return
                res = ros_node.publish_vox_command(cmd)
                self._send_json(res, HTTPStatus.OK if res.get("ok") else HTTPStatus.BAD_REQUEST)
            elif path == "/api/anchor/clear":
                self._send_json(ros_node.clear_vox_anchor())
            elif path == "/api/camera/source":
                src = str(body.get("source", "auto")).strip()
                self._send_json(ros_node.set_camera_source(src))
            elif path == "/api/system/start":
                ok, msg = ros_node.trigger_vox_start()
                st = ros_node.get_vox_snapshot().get("system_status", "idle")
                self._send_json({"ok": ok, "message": msg, "system_status": st}, HTTPStatus.OK if ok else HTTPStatus.CONFLICT)
            elif path == "/api/estop":
                self._send_json(ros_node.trigger_estop())
            elif path.startswith("/api/devices/"):
                parts = [p for p in path.split("/") if p]
                if len(parts) == 4:
                    res, code = ros_node.control_device(parts[2], parts[3])
                    self._send_json(res, code)
                else:
                    self._send_json({"ok": False, "error": "usage: POST /api/devices/<name>/<start|stop>"}, HTTPStatus.BAD_REQUEST)
            elif path == "/api/slam/mode":
                res, code = ros_node.set_slam_mode_exclusive(str(body.get("mode", "off")))
                self._send_json(res, code)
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
    executor = MultiThreadedExecutor(num_threads=6)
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
        with node.lock:
            if node.nav_state["active"]:
                node._cancel_nav_locked("Web 控制台关闭", stop_uart=True)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
