#!/usr/bin/env python3
"""
VoxGuard Slow-Brain Semantic Grounding Node (ROS 2 Humble).

Connects:
  - /voxguard/command (std_msgs/String)          <- Web Console (:8082) or Voice ASR
  - /voxguard/reground_trigger (std_msgs/String) <- Fast-Brain tracker (1.5s throttle)
  - /camera/color/image_raw, /camera/depth/image_raw, /camera/color/camera_info
  -> Local CUDA 12.6 llama-server (http://127.0.0.1:11435/v1/chat/completions)
  -> /voxguard/semantic_anchors (std_msgs/String JSON for :8082 Live UI & Fast-Brain)

Strictly non-intrusive: lives in ~/VoxGuard/slow_brain/, never touches jetson_robot_ws.
"""

from __future__ import annotations

import base64
from collections import deque
import json
import os
import re
import threading
import time
import urllib.request
from pathlib import Path
from typing import Any, Optional

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener

SYSTEM_PROMPT = """You are a bbox locator. Output exactly ONE line. No words, no explanation, no markdown.
Target present -> [x1,y1,x2,y2,m]
Target absent  -> NONE
Coordinates: integer pixels on the {width}x{height} image (x: 0-{width}, y: 0-{height}). Top-left origin. Tight box. x1<x2, y1<y2.
m: safety distance in meters from the command, 0-9.9, at most one decimal (e.g. 80cm -> 0.8). No distance stated -> 0.
Stop immediately after ] or NONE."""

GBNF_GRAMMAR = r'''
root   ::= "NONE" | bbox
bbox   ::= "[" num "," num "," num "," num ("," margin)? "]"
num    ::= "0" | [1-9] [0-9]? [0-9]?
margin ::= [0-9] | [0-9] "." [0-9]
'''.strip()

BBOX_RE = re.compile(
    r"\[\s*(\d{1,3})\s*,\s*(\d{1,3})\s*,\s*(\d{1,3})\s*,\s*(\d{1,3})(?:\s*,\s*(\d+(?:\.\d+)?))?\s*\]"
)
DIST_RE = re.compile(r"(\d+(?:\.\d+)?)\s*(米|m|cm|厘米)", re.IGNORECASE)

LABEL_KEYWORDS = [
    (("锥桶", "雪糕筒", "路障", "cone"), "锥桶"),
    (("箱子", "纸箱", "货箱", "box"), "箱子"),
    (("小车", "汽车", "车辆", "robot", "car"), "小车"),
    (("行人", "人", "person", "pedestrian"), "行人"),
    (("椅子", "座椅", "chair"), "椅子"),
    (("桌子", "桌面", "table", "desk"), "桌子"),
    (("瓶子", "水瓶", "bottle"), "瓶子"),
    (("门", "door"), "门"),
    (("柱子", "立柱", "pillar"), "柱子"),
    (("障碍", "obstacle"), "障碍物"),
]


def extract_target_label(cmd: str) -> str:
    low = cmd.lower()
    for keys, label in LABEL_KEYWORDS:
        if any(k in low for k in keys):
            return label
    return "目标"


def extract_explicit_margin(cmd: str) -> Optional[float]:
    m = DIST_RE.search(cmd)
    if not m:
        return None
    val = float(m.group(1))
    unit = m.group(2).lower()
    if unit in ("cm", "厘米"):
        val /= 100.0
    return round(max(0.1, min(9.9, val)), 2)


def parse_vlm_output(raw: str, cmd: str, width: int, height: int) -> tuple[Optional[list[int]], float, bool]:
    """Parse '[x1,y1,x2,y2,m]' or 'NONE'. Returns (bbox_in_model_pixels_or_None, safety_margin_m, fallback_used)."""
    cmd_margin = extract_explicit_margin(cmd)
    default_margin = cmd_margin if cmd_margin is not None else 0.8
    text = raw.strip()
    if text.upper() == "NONE":
        return None, default_margin, True
    m = BBOX_RE.fullmatch(text)
    if not m:
        return None, default_margin, True
    x1, y1, x2, y2 = map(int, m.groups()[:4])
    if not (0 <= x1 < x2 <= width and 0 <= y1 < y2 <= height):
        return None, default_margin, True
    vlm_margin = float(m.group(5)) if m.group(5) is not None else 0.0
    if vlm_margin > 0.0:
        # If user stated an explicit distance and VLM returned a clearly mismatched default, prefer explicit
        if cmd_margin is not None and abs(vlm_margin - cmd_margin) > 0.05:
            return [x1, y1, x2, y2], cmd_margin, True
        return [x1, y1, x2, y2], round(vlm_margin, 2), False
    return [x1, y1, x2, y2], default_margin, True


def ros_image_to_bgr(msg: Image) -> Optional[np.ndarray]:
    """Convert ROS 2 sensor_msgs/Image (rgb8/bgr8/rgba8/bgra8) to OpenCV BGR ndarray."""
    h, w = msg.height, msg.width
    if h <= 0 or w <= 0:
        return None
    enc = msg.encoding.lower()
    arr = np.frombuffer(msg.data, dtype=np.uint8)
    if enc == "bgr8":
        return arr.reshape((h, w, 3)).copy()
    if enc == "rgb8":
        return cv2.cvtColor(arr.reshape((h, w, 3)), cv2.COLOR_RGB2BGR)
    if enc == "bgra8":
        return cv2.cvtColor(arr.reshape((h, w, 4)), cv2.COLOR_BGRA2BGR)
    if enc == "rgba8":
        return cv2.cvtColor(arr.reshape((h, w, 4)), cv2.COLOR_RGBA2BGR)
    return None


def ros_depth_to_meters(msg: Image) -> Optional[np.ndarray]:
    """Convert 16UC1 (mm) or 32FC1 (m) depth image to float32 meters."""
    h, w = msg.height, msg.width
    if h <= 0 or w <= 0:
        return None
    enc = msg.encoding.lower()
    if enc in ("16uc1", "mono16"):
        return np.frombuffer(msg.data, dtype=np.uint16).reshape((h, w)).astype(np.float32) / 1000.0
    if enc == "32fc1":
        return np.frombuffer(msg.data, dtype=np.float32).reshape((h, w)).copy()
    return None


class SlowBrainGroundingNode(Node):
    def __init__(self) -> None:
        super().__init__("voxguard_slow_brain_node")

        self.declare_parameter("llama_api_url", "http://127.0.0.1:11435/v1/chat/completions")
        self.declare_parameter("rgb_topic", os.environ.get("VOXGUARD_RGB_TOPIC", "/camera/color/image_raw"))
        self.declare_parameter("depth_topic", "/camera/depth/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/color/camera_info")
        self.declare_parameter("target_frame", "map")
        self.declare_parameter("reground_throttle_sec", 1.5)
        self.declare_parameter("allow_fallback_image", False)
        self.declare_parameter("fallback_image_path", str(Path.home() / "VoxGuard" / "assets" / "test_scene.jpg"))

        self.llama_api_url = self.get_parameter("llama_api_url").value
        self.rgb_topic = str(self.get_parameter("rgb_topic").value)
        self.target_frame = self.get_parameter("target_frame").value
        self.reground_throttle = float(self.get_parameter("reground_throttle_sec").value)
        self.allow_fallback_image = bool(self.get_parameter("allow_fallback_image").value)
        self.fallback_image_path = Path(self.get_parameter("fallback_image_path").value)

        self._lock = threading.RLock()
        self._latest_bgr: Optional[np.ndarray] = None
        self._latest_rgb_frame_id: str = "camera_color_optical_frame"
        self._latest_rgb_topic: str = ""
        self._latest_rgb_stamp: float = 0.0
        self._latest_rgb_capture_time: Optional[Time] = None
        self._primary_rgb_stamp: float = 0.0
        self._latest_depth: Optional[np.ndarray] = None
        self._depth_buf: deque = deque(maxlen=10)
        self._latest_cam_info: Optional[CameraInfo] = None
        self._last_command: str = ""
        self._pending_cmd: Optional[str] = None
        self._last_reground_ts: float = 0.0
        self._infer_running = False

        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)

        rgb_topic = str(self.get_parameter("rgb_topic").value)
        self.create_subscription(Image, rgb_topic, lambda m, t=rgb_topic: self._on_rgb(m, t), 5)
        if rgb_topic != "/csi_camera/image_raw":
            self.create_subscription(Image, "/csi_camera/image_raw", lambda m: self._on_rgb(m, "/csi_camera/image_raw"), 5)
        self.create_subscription(Image, self.get_parameter("depth_topic").value, self._on_depth, 5)
        self.create_subscription(CameraInfo, self.get_parameter("camera_info_topic").value, self._on_cam_info, 5)
        self.create_subscription(String, "/voxguard/command", self._on_command, 10)
        self.create_subscription(String, "/voxguard/reground_trigger", self._on_reground, 10)

        self.anchor_pub = self.create_publisher(String, "/voxguard/semantic_anchors", 10)
        self.status_pub = self.create_publisher(String, "/voxguard/slow_brain_status", 10)
        self.create_timer(2.0, self._publish_status)
        self.get_logger().info(
            f"SlowBrain ready | llama={self.llama_api_url} | pub=/voxguard/semantic_anchors"
        )

    def _publish_status(self) -> None:
        with self._lock:
            online = (self._latest_bgr is not None) and ((time.time() - self._latest_rgb_stamp) <= 3.0)
            topic = self._latest_rgb_topic if online else ""
        msg = String()
        msg.data = json.dumps({"source_topic": topic, "camera_online": online}, ensure_ascii=False)
        self.status_pub.publish(msg)

    def _on_rgb(self, msg: Image, topic_name: str = "") -> None:
        now = time.time()
        is_primary = (not topic_name) or (topic_name == self.rgb_topic)
        with self._lock:
            # Strictly prioritize primary RGB (/camera/color/image_raw): ignore CSI fallback while primary is fresh (<=2.0s)
            if (not is_primary) and ((now - self._primary_rgb_stamp) <= 2.0):
                return
        bgr = ros_image_to_bgr(msg)
        if bgr is None:
            return
        capture_time = Time.from_msg(msg.header.stamp)
        with self._lock:
            if is_primary:
                self._primary_rgb_stamp = now
            self._latest_bgr = bgr
            self._latest_rgb_frame_id = msg.header.frame_id or "camera_color_optical_frame"
            self._latest_rgb_stamp = now
            self._latest_rgb_capture_time = capture_time if capture_time.nanoseconds else None
            if topic_name:
                self._latest_rgb_topic = topic_name

    def _on_depth(self, msg: Image) -> None:
        depth = ros_depth_to_meters(msg)
        if depth is None:
            return
        with self._lock:
            self._latest_depth = depth
            d_sec = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
            self._latest_depth_stamp = d_sec if d_sec > 0.0 else time.time()
            self._depth_buf.append((self._latest_depth_stamp, time.monotonic(), depth))

    def _on_cam_info(self, msg: CameraInfo) -> None:
        with self._lock:
            self._latest_cam_info = msg

    def _on_command(self, msg: String) -> None:
        cmd = msg.data.strip()
        if not cmd:
            return
        with self._lock:
            self._last_command = cmd
        self.get_logger().info(f"[command] Received: {cmd!r}")
        self._submit_inference(cmd, "command")

    def _on_reground(self, msg: String) -> None:
        now = time.monotonic()
        with self._lock:
            cmd = self._last_command
            if not cmd:
                self.get_logger().warn("[reground] Ignored: no previous command cached.")
                return
            if (now - self._last_reground_ts) < self.reground_throttle:
                return
            self._last_reground_ts = now
        self.get_logger().info(f"[reground] Triggered ({msg.data.strip()}) -> reusing {cmd!r}")
        self._submit_inference(cmd, "reground")

    def _backproject_to_map(
        self,
        bbox_norm: list[float],
        depth_m: Optional[np.ndarray],
        cam_info: Optional[CameraInfo],
        frame_id: str,
        t0_time: Optional[Time],
    ) -> Optional[list[float]]:
        if depth_m is None or cam_info is None:
            return None
        dh, dw = depth_m.shape[:2]
        x1, y1, x2, y2 = bbox_norm
        dx1, dy1 = int(round(x1 * dw)), int(round(y1 * dh))
        dx2, dy2 = int(round(x2 * dw)), int(round(y2 * dh))

        # Round the central 40% bounds to pixels and keep at least one sample.
        bw, bh = dx2 - dx1, dy2 - dy1
        cx1 = max(0, min(dw - 1, round(dx1 + bw * 0.3)))
        cx2 = max(cx1 + 1, min(dw, round(dx2 - bw * 0.3)))
        cy1 = max(0, min(dh - 1, round(dy1 + bh * 0.3)))
        cy2 = max(cy1 + 1, min(dh, round(dy2 - bh * 0.3)))

        patch = depth_m[cy1:cy2, cx1:cx2]
        valid = patch[np.isfinite(patch) & (patch > 0.15) & (patch < 10.0)]
        if valid.size == 0:
            return None
        d_med = float(np.median(valid))

        k = cam_info.k  # [fx, 0, cx, 0, fy, cy, 0, 0, 1]
        fx, fy, cx, cy = float(k[0]), float(k[4]), float(k[2]), float(k[5])
        if fx <= 1e-6 or fy <= 1e-6:
            return None

        u = 0.5 * (dx1 + dx2)
        v = 0.5 * (dy1 + dy2)
        pc_x = (u - cx) * d_med / fx
        pc_y = (v - cy) * d_med / fy

        pt = PointStamped()
        pt.header.frame_id = frame_id
        pt.point.x, pt.point.y, pt.point.z = pc_x, pc_y, d_med

        tf = None
        tf_status = "historical_t0"
        if t0_time is not None:
            pt.header.stamp = t0_time.to_msg()
            try:
                tf = self.tf_buffer.lookup_transform(
                    self.target_frame, frame_id, t0_time, timeout=Duration(seconds=0.05)
                )
            except TransformException as exc:
                self.get_logger().warn(f"[anchor] Capture-time TF unavailable; trying latest TF: {exc}")
        else:
            self.get_logger().warn("[anchor] RGB capture stamp missing; trying latest TF.")

        if tf is None:
            tf_status = "fallback_latest"
            try:
                tf = self.tf_buffer.lookup_transform(
                    self.target_frame, frame_id, Time(), timeout=Duration(seconds=0.1)
                )
            except TransformException as exc:
                self.get_logger().warn(f"[anchor] Latest TF unavailable: {exc}")
                return None, "tf_unavailable", round(float(d_med), 3)
            pt.header.stamp = tf.header.stamp
        pw = do_transform_point(pt, tf)
        return [round(pw.point.x, 3), round(pw.point.y, 3), round(pw.point.z, 3)], tf_status, round(float(d_med), 3)

    def _submit_inference(self, cmd: str, source: str) -> None:
        with self._lock:
            if self._infer_running:
                if source == "command":
                    self._pending_cmd = cmd
                return
            self._infer_running = True
        threading.Thread(target=self._drain_inference, args=(cmd, source), daemon=True).start()

    def _drain_inference(self, cmd: str, source: str) -> None:
        while True:
            self._run_inference(cmd, source)
            with self._lock:
                if self._pending_cmd is None:
                    self._infer_running = False
                    return
                cmd, self._pending_cmd = self._pending_cmd, None
                source = "command"

    def _run_inference(self, cmd: str, source: str) -> None:
        try:
            # Latch the inputs and the RGB message's acquisition time together.
            t_img = time.time()
            rgb_mono = time.monotonic()
            with self._lock:
                frame_fresh = (self._latest_bgr is not None) and ((t_img - self._latest_rgb_stamp) <= 3.0)
                bgr = self._latest_bgr.copy() if frame_fresh else None
                cam_info = self._latest_cam_info
                frame_id = self._latest_rgb_frame_id
                source_topic = self._latest_rgb_topic if frame_fresh else ""
                t0_time = self._latest_rgb_capture_time if frame_fresh else None
                t0_stamp = t0_time.nanoseconds / 1e9 if t0_time is not None else None
                # Match nearest depth frame at t0 from 10-frame ring buffer
                depth = None
                depth_dt_s = float("inf")
                if self._depth_buf:
                    best_d = None
                    best_dt = float("inf")
                    for d_st, d_mono, d_arr in self._depth_buf:
                        if t0_stamp is not None and abs(d_st - t0_stamp) < 10.0:
                            dt = abs(d_st - t0_stamp)
                        else:
                            dt = abs(d_mono - rgb_mono)
                        if dt < best_dt:
                            best_dt = dt
                            best_d = d_arr
                    if best_d is not None:
                        depth = best_d.copy()
                        depth_dt_s = best_dt

            if bgr is None:
                if self.allow_fallback_image and self.fallback_image_path.is_file():
                    bgr = cv2.imread(str(self.fallback_image_path))
                    self.get_logger().warn(f"[infer] Camera offline; using fallback {self.fallback_image_path.name}")
                else:
                    self.get_logger().warn(
                        f"[infer] Real camera offline (>3s no frame on {self.rgb_topic}); aborting inference."
                    )
                    return

            # Qwen2.5-VL uses absolute pixels after vision preprocessing. Send
            # dimensions aligned to its 28 px spatial merge factor.
            source_h, source_w = bgr.shape[:2]
            scale = min(1.0, 448 / max(source_w, source_h))
            width, height = (max(28, 28 * round(size * scale / 28))
                             for size in (source_w, source_h))
            resized = cv2.resize(bgr, (width, height), interpolation=cv2.INTER_AREA)
            ok, enc = cv2.imencode(".jpg", resized, [int(cv2.IMWRITE_JPEG_QUALITY), 75])
            if not ok:
                self.get_logger().error("[infer] JPEG encode failed.")
                return
            jpeg_b64 = base64.b64encode(enc.tobytes()).decode("ascii")
            data_url = "data:image/jpeg;base64," + jpeg_b64

            # 3. Call local CUDA 12.6 llama-server (:11435)
            payload: dict[str, Any] = {
                "model": "qwen2.5vl-3b",
                "temperature": 0.0,
                "top_k": 1,
                "max_tokens": 32,
                "cache_prompt": True,
                "stream": False,
                "grammar": GBNF_GRAMMAR,
                "messages": [
                    {"role": "system", "content": SYSTEM_PROMPT.format(width=width, height=height)},
                    {
                        "role": "user",
                        "content": [
                            {"type": "image_url", "image_url": {"url": data_url}},
                            {"type": "text", "text": cmd},
                        ],
                    },
                ],
            }
            req = urllib.request.Request(
                self.llama_api_url,
                data=json.dumps(payload).encode("utf-8"),
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            infer_start = time.perf_counter()
            with urllib.request.urlopen(req, timeout=30) as resp:
                body = json.loads(resp.read().decode("utf-8"))
            t1_stamp = self.get_clock().now().nanoseconds / 1e9
            wall_ms = (time.perf_counter() - infer_start) * 1000.0

            raw_out = body["choices"][0]["message"]["content"].strip()
            timings = body.get("timings", {})
            prompt_ms = round(float(timings.get("prompt_ms", 0.0)), 1)
            decode_ms = round(float(timings.get("predicted_ms", 0.0)), 1)
            total_ms = round(wall_ms, 1)

            label = extract_target_label(cmd)
            bbox, margin_m, fallback_used = parse_vlm_output(raw_out, cmd, width, height)
            bbox_norm = [value / size for value, size in zip(bbox, (width, height, width, height))] if bbox else None
            # The independent CSI camera has no registered RGB-D depth; enforce <=0.35s RGB-D sync at t0.
            anchor_map = None
            tf_status = "no_depth"
            depth_m = None
            if bbox_norm and source_topic and source_topic == self.rgb_topic and source_topic != "/csi_camera/image_raw":
                if depth is not None and depth.size > 0 and np.any(depth > 0) and depth_dt_s <= 0.35:
                    res = self._backproject_to_map(bbox_norm, depth, cam_info, frame_id, t0_time)
                    if isinstance(res, tuple):
                        anchor_map, tf_status, depth_m = res
                        self.get_logger().info(
                            f"[anchor] RGB-D paired dt={depth_dt_s*1000.0:.1f}ms depth={depth_m}m tf_status={tf_status} map={anchor_map}"
                        )
                else:
                    tf_status = "depth_stale"
                    self.get_logger().warn(
                        f"[anchor] RGB-D timestamp skew dt={depth_dt_s*1000.0:.1f}ms (>350ms) or invalid depth; skipping 3D projection"
                    )

            out_msg: dict[str, Any] = {
                "t_img": round(t_img, 3),
                "t0_stamp": t0_stamp,
                "t1_stamp": t1_stamp,
                "anchor_map": anchor_map,
                "tf_status": tf_status,
                "depth_m": depth_m,
                "cam_topic": source_topic,
                "label": label if bbox else "",
                "bbox": bbox,
                "bbox_space": [width, height],
                "bbox_320x240": ([round(v * n) for v, n in zip(bbox_norm, (320, 240, 320, 240))]
                                  if bbox_norm else None),
                "source_size": [source_w, source_h],
                "raw_vlm_output": raw_out,
                "bbox_frame_jpeg_b64": jpeg_b64 if bbox else "",
                "safety_margin_m": margin_m,
                "prompt_ms": prompt_ms,
                "decode_ms": decode_ms,
                "total_ms": total_ms,
                "timings": {
                    "prompt_ms": prompt_ms,
                    "decode_ms": decode_ms,
                    "total_ms": total_ms,
                },
                "command": cmd,
                "matched_id": "",
                "source_topic": source_topic,
            }
            ros_out = String()
            ros_out.data = json.dumps(out_msg, ensure_ascii=False)
            self.anchor_pub.publish(ros_out)

            self.get_logger().info(
                f"[anchor/{source}] cmd={cmd!r} | raw_vlm_output={raw_out!r} | "
                f"parsed=(label={label}, bbox={bbox} space={width}x{height} source={source_w}x{source_h}, margin={margin_m}m, fallback={fallback_used}) | "
                f"map={anchor_map} | prompt={prompt_ms}ms decode={decode_ms}ms total={total_ms}ms"
            )
        except Exception as exc:
            self.get_logger().error(f"[infer] Error: {exc}")


def main() -> None:
    rclpy.init()
    node = SlowBrainGroundingNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
