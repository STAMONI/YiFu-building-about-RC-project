#!/usr/bin/env python3
"""
VoxGuard - Non-Intrusive ROS 2 3D Semantic Grounding Node
Runs on Jetson Orin Nano Super (or any ROS 2 Humble host) under ~/VoxGuard/ros2_nodes/.

Pipeline:
  1. Subscribes to Orbbec Astra Pro aligned RGB (/camera/color/image_raw),
     aligned Depth (/camera/depth/image_raw, 16UC1 mm or 32FC1 m),
     and CameraInfo (/camera/color/camera_info).
  2. Maintains a >= 10s historical TF2 Buffer (map -> odom -> base_link -> camera_color_optical_frame).
  3. On /voxguard/command (std_msgs/String), atomically latches current RGB, Depth, and exact
     capture timestamp t0, then queries VLM asynchronously in a worker thread via configurable
     ROS 2 parameter `vlm_api_url` (default: http://192.168.50.1:11434/api/chat).
  4. Back-projects the VLM 2D BBox center patch depth median z into 3D camera coordinates:
       p_c = z * K^{-1} * [u, v, 1]^T
     and transforms p_c using historical TF T_c^w(t0) into world frame (map, fallback odom).
  5. Publishes:
       - /voxguard/semantic_marker (visualization_msgs/Marker: sphere + text label for Foxglove :8765)
       - /voxguard/semantic_target (std_msgs/String: structured JSON with 3D coords, intent, constraint, dt)
"""

import base64
import io
import json
import math
import threading
import time
import urllib.error
import urllib.request
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
from PIL import Image as PILImage

VALID_INTENTS = {"increase_clearance", "stop_near", "slow_down", "avoid", "cancel"}
VALID_SCOPES = {"temporary", "persistent"}

SLIM_JSON_SCHEMA: Dict[str, Any] = {
    "type": "object",
    "properties": {
        "intent": {
            "type": "string",
            "enum": ["increase_clearance", "stop_near", "slow_down", "avoid", "cancel"],
        },
        "target": {
            "type": "object",
            "properties": {
                "label": {"type": "string"},
                "bbox": {
                    "type": "array",
                    "items": {"type": "integer"},
                    "minItems": 4,
                    "maxItems": 4,
                },
            },
            "required": ["label", "bbox"],
        },
        "constraint": {
            "type": "object",
            "properties": {
                "clearance_m": {"type": ["number", "null"]},
                "speed_limit_mps": {"type": ["number", "null"]},
            },
            "required": ["clearance_m", "speed_limit_mps"],
        },
        "scope": {
            "type": "string",
            "enum": ["temporary", "persistent"],
        },
    },
    "required": ["intent", "target", "constraint", "scope"],
}

SYSTEM_PROMPT = (
    "You are VoxGuard, a robot safety semantic grounding VLM. "
    "Given a front-camera image and a human voice command, locate the referenced object "
    "with a tight 2D bounding box [x1, y1, x2, y2] in image pixel coordinates and output "
    "ONLY minified JSON matching the schema: intent, target{label, bbox}, "
    "constraint{clearance_m, speed_limit_mps}, scope."
)


def compute_qwen25vl_proc_size(
    in_w: int,
    in_h: int,
    min_pixels: int = 802816,
    max_pixels: int = 802816,
    factor: int = 28,
) -> Tuple[int, int]:
    """Compute Qwen2.5-VL internal smart_resize (proc_w, proc_h) used by Ollama mtmd."""
    h_bar = round(in_h / factor) * factor
    w_bar = round(in_w / factor) * factor
    if h_bar * w_bar > max_pixels:
        beta = math.sqrt((in_h * in_w) / max_pixels)
        h_bar = max(factor, math.floor(in_h / beta / factor) * factor)
        w_bar = max(factor, math.floor(in_w / beta / factor) * factor)
    elif h_bar * w_bar < min_pixels:
        beta = math.sqrt(min_pixels / (in_h * in_w))
        h_bar = math.ceil(in_h * beta / factor) * factor
        w_bar = math.ceil(in_w * beta / factor) * factor
    return w_bar, h_bar


def validate_slim_schema(obj: Any) -> bool:
    if not isinstance(obj, dict):
        return False
    if obj.get("intent") not in VALID_INTENTS:
        return False
    if obj.get("scope") not in VALID_SCOPES:
        return False
    target = obj.get("target")
    if not isinstance(target, dict) or not isinstance(target.get("label"), str):
        return False
    bbox = target.get("bbox")
    if not (isinstance(bbox, list) and len(bbox) == 4 and all(isinstance(v, (int, float)) for v in bbox)):
        return False
    constraint = obj.get("constraint")
    if not isinstance(constraint, dict):
        return False
    if "clearance_m" not in constraint or "speed_limit_mps" not in constraint:
        return False
    return True


def map_vlm_bbox_to_image(
    bbox: List[float],
    orig_w: int,
    orig_h: int,
    sent_w: int,
    sent_h: int,
    use_qwen25vl_proc_scale: bool = True,
) -> Tuple[int, int, int, int]:
    """Map Qwen2.5-VL native 2D bbox [x1, y1, x2, y2] back to original RGB/Depth image pixels."""
    x1, y1, x2, y2 = [float(v) for v in bbox]
    if use_qwen25vl_proc_scale:
        proc_w, proc_h = compute_qwen25vl_proc_size(sent_w, sent_h)
        # If coordinates exceed sent_w/sent_h, they are in Qwen2.5-VL internal proc space
        if max(x1, x2) > sent_w * 1.05 or max(y1, y2) > sent_h * 1.05:
            ref_w, ref_h = proc_w, proc_h
        else:
            ref_w, ref_h = sent_w, sent_h
    else:
        ref_w, ref_h = sent_w, sent_h

    sx = orig_w / max(1.0, float(ref_w))
    sy = orig_h / max(1.0, float(ref_h))
    px1 = int(max(0, min(orig_w - 1, round(x1 * sx))))
    py1 = int(max(0, min(orig_h - 1, round(y1 * sy))))
    px2 = int(max(0, min(orig_w - 1, round(x2 * sx))))
    py2 = int(max(0, min(orig_h - 1, round(y2 * sy))))
    if px2 < px1:
        px1, px2 = px2, px1
    if py2 < py1:
        py1, py2 = py2, py1
    return px1, py1, px2, py2


def backproject_bbox_to_camera_3d(
    bbox_px: Tuple[int, int, int, int],
    depth_m: np.ndarray,
    k_matrix: List[float],
    min_depth_m: float = 0.15,
    max_depth_m: float = 6.0,
) -> Optional[Dict[str, Any]]:
    """
    Compute 3D point p_c = z * K^{-1} * [u, v, 1]^T in the camera optical frame
    using the median valid depth z around the BBox center patch.

    Args:
        bbox_px: (x1, y1, x2, y2) in depth image pixel coordinates.
        depth_m: 2D float32 array in meters (shape H x W).
        k_matrix: 9-element row-major camera intrinsic matrix K = [fx, 0, cx, 0, fy, cy, 0, 0, 1].
    """
    if depth_m is None or depth_m.ndim != 2 or len(k_matrix) != 9:
        return None
    dh, dw = depth_m.shape
    x1, y1, x2, y2 = bbox_px
    u = 0.5 * (x1 + x2)
    v = 0.5 * (y1 + y2)

    # Extract center patch (middle 30% of bbox, at least 5x5 px)
    rx = max(2, int(round((x2 - x1) * 0.15)))
    ry = max(2, int(round((y2 - y1) * 0.15)))
    cx_i, cy_i = int(round(u)), int(round(v))
    patch = depth_m[max(0, cy_i - ry):min(dh, cy_i + ry + 1), max(0, cx_i - rx):min(dw, cx_i + rx + 1)]
    valid = patch[np.isfinite(patch) & (patch >= min_depth_m) & (patch <= max_depth_m)]
    if valid.size < 3:
        # Fallback: full bbox interior
        patch_full = depth_m[max(0, y1):min(dh, y2 + 1), max(0, x1):min(dw, x2 + 1)]
        valid = patch_full[np.isfinite(patch_full) & (patch_full >= min_depth_m) & (patch_full <= max_depth_m)]
    if valid.size == 0:
        return None

    z = float(np.median(valid))
    fx, _, cx, _, fy, cy, _, _, _ = [float(val) for val in k_matrix]
    if fx <= 1e-6 or fy <= 1e-6:
        return None

    # p_c = z * K^{-1} * [u, v, 1]^T
    x_c = (u - cx) * z / fx
    y_c = (v - cy) * z / fy
    return {
        "u": round(u, 1),
        "v": round(v, 1),
        "depth_m": round(z, 4),
        "valid_samples": int(valid.size),
        "p_c": [round(x_c, 4), round(y_c, 4), round(z, 4)],
    }


def apply_rigid_transform(
    p: List[float],
    translation: Tuple[float, float, float],
    quat_xyzw: Tuple[float, float, float, float],
) -> List[float]:
    """Pure-NumPy quaternion rigid transform p_w = R(q) * p_c + t (no extra tf_transformations dep)."""
    qx, qy, qz, qw = quat_xyzw
    # Rotation matrix from unit quaternion (x, y, z, w)
    r00 = 1.0 - 2.0 * (qy * qy + qz * qz)
    r01 = 2.0 * (qx * qy - qz * qw)
    r02 = 2.0 * (qx * qz + qy * qw)
    r10 = 2.0 * (qx * qy + qz * qw)
    r11 = 1.0 - 2.0 * (qx * qx + qz * qz)
    r12 = 2.0 * (qy * qz - qx * qw)
    r20 = 2.0 * (qx * qz - qy * qw)
    r21 = 2.0 * (qy * qz + qx * qw)
    r22 = 1.0 - 2.0 * (qx * qx + qy * qy)

    px, py, pz = float(p[0]), float(p[1]), float(p[2])
    tx, ty, tz = translation
    wx = r00 * px + r01 * py + r02 * pz + tx
    wy = r10 * px + r11 * py + r12 * pz + ty
    wz = r20 * px + r21 * py + r22 * pz + tz
    return [round(wx, 4), round(wy, 4), round(wz, 4)]


def encode_rgb_for_vlm(rgb_array: np.ndarray, target_w: int = 480, target_h: int = 360, quality: int = 85) -> str:
    pil_img = PILImage.fromarray(rgb_array)
    resample = getattr(PILImage, "Resampling", PILImage).BILINEAR
    if pil_img.size != (target_w, target_h):
        pil_img = pil_img.resize((target_w, target_h), resample)
    buf = io.BytesIO()
    pil_img.save(buf, format="JPEG", quality=quality)
    return base64.b64encode(buf.getvalue()).decode("ascii")


def call_vlm_api(
    vlm_api_url: str,
    model: str,
    jpeg_b64: str,
    command_text: str,
    timeout_s: float = 30.0,
) -> Tuple[Optional[Dict[str, Any]], float, Dict[str, Any]]:
    """Call Ollama /api/chat with slim JSON schema and return (parsed_obj, latency_s, meta)."""
    payload = {
        "model": model,
        "stream": False,
        "format": SLIM_JSON_SCHEMA,
        "options": {
            "temperature": 0.0,
            "num_ctx": 2048,
            "num_predict": 128,
        },
        "messages": [
            {"role": "system", "content": SYSTEM_PROMPT},
            {
                "role": "user",
                "content": f"Human command: {command_text}",
                "images": [jpeg_b64],
            },
        ],
    }
    req = urllib.request.Request(
        vlm_api_url,
        data=json.dumps(payload).encode("utf-8"),
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    t0 = time.monotonic()
    with urllib.request.urlopen(req, timeout=timeout_s) as resp:
        raw = json.loads(resp.read().decode("utf-8"))
    dt = time.monotonic() - t0
    content = raw.get("message", {}).get("content", "")
    parsed = json.loads(content)
    meta = {
        "eval_count": raw.get("eval_count", 0),
        "prompt_eval_duration_s": round(raw.get("prompt_eval_duration", 0) / 1e9, 3),
        "eval_duration_s": round(raw.get("eval_duration", 0) / 1e9, 3),
    }
    if not validate_slim_schema(parsed):
        raise ValueError(f"VLM output failed slim schema validation: {parsed}")
    return parsed, dt, meta


def run_ros2_node() -> None:
    import rclpy
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, Image
    from std_msgs.msg import String
    from visualization_msgs.msg import Marker
    import tf2_ros

    class SemanticGroundingNode(Node):
        def __init__(self) -> None:
            super().__init__("voxguard_semantic_grounding_node")

            # Configurable ROS 2 parameters (change vlm_api_url to localhost for edge-only mode)
            self.declare_parameter("vlm_api_url", "http://192.168.50.1:11434/api/chat")
            self.declare_parameter("vlm_model", "qwen2.5vl:3b")
            self.declare_parameter("rgb_topic", "/camera/color/image_raw")
            self.declare_parameter("depth_topic", "/camera/depth/image_raw")
            self.declare_parameter("camera_info_topic", "/camera/color/camera_info")
            self.declare_parameter("command_topic", "/voxguard/command")
            self.declare_parameter("target_frame", "map")
            self.declare_parameter("fallback_frame", "odom")
            self.declare_parameter("input_width", 480)
            self.declare_parameter("input_height", 360)
            self.declare_parameter("tf_cache_sec", 10.0)

            self.vlm_api_url = str(self.get_parameter("vlm_api_url").value)
            self.vlm_model = str(self.get_parameter("vlm_model").value)
            rgb_topic = str(self.get_parameter("rgb_topic").value)
            depth_topic = str(self.get_parameter("depth_topic").value)
            info_topic = str(self.get_parameter("camera_info_topic").value)
            cmd_topic = str(self.get_parameter("command_topic").value)
            self.target_frame = str(self.get_parameter("target_frame").value)
            self.fallback_frame = str(self.get_parameter("fallback_frame").value)
            self.input_w = int(self.get_parameter("input_width").value)
            self.input_h = int(self.get_parameter("input_height").value)
            cache_sec = max(5.0, float(self.get_parameter("tf_cache_sec").value))

            # Historical TF2 Buffer (>= 5s, default 10s)
            self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=cache_sec))
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

            self._lock = threading.Lock()
            self._latest_rgb: Optional[np.ndarray] = None
            self._latest_rgb_stamp = None
            self._latest_rgb_frame: str = "camera_color_optical_frame"
            self._latest_depth_m: Optional[np.ndarray] = None
            self._latest_k: Optional[List[float]] = None
            self._busy = False

            self.create_subscription(Image, rgb_topic, self._on_rgb, qos_profile_sensor_data)
            self.create_subscription(Image, depth_topic, self._on_depth, qos_profile_sensor_data)
            self.create_subscription(CameraInfo, info_topic, self._on_camera_info, qos_profile_sensor_data)
            self.create_subscription(String, cmd_topic, self._on_command, 10)

            self.pub_marker = self.create_publisher(Marker, "/voxguard/semantic_marker", 10)
            self.pub_target = self.create_publisher(String, "/voxguard/semantic_target", 10)

            self.get_logger().info(
                f"VoxGuard SemanticGroundingNode started | VLM={self.vlm_api_url} ({self.vlm_model}) "
                f"| RGB={rgb_topic} | Depth={depth_topic} | Info={info_topic} | TF cache={cache_sec}s"
            )

        def _on_rgb(self, msg: Image) -> None:
            try:
                enc = (msg.encoding or "rgb8").lower()
                arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((int(msg.height), int(msg.width), 3))
                if enc == "bgr8":
                    arr = arr[:, :, ::-1].copy()
                else:
                    arr = arr.copy()
                with self._lock:
                    self._latest_rgb = arr
                    self._latest_rgb_stamp = msg.header.stamp
                    if msg.header.frame_id:
                        self._latest_rgb_frame = msg.header.frame_id
            except Exception as e:
                self.get_logger().warn(f"RGB decode error: {e}")

        def _on_depth(self, msg: Image) -> None:
            try:
                enc = (msg.encoding or "16UC1").upper()
                h, w = int(msg.height), int(msg.width)
                if enc in ("16UC1", "MONO16"):
                    arr_mm = np.frombuffer(msg.data, dtype=np.uint16).reshape((h, w))
                    depth_m = arr_mm.astype(np.float32) * 0.001
                elif enc == "32FC1":
                    depth_m = np.frombuffer(msg.data, dtype=np.float32).reshape((h, w)).copy()
                else:
                    return
                with self._lock:
                    self._latest_depth_m = depth_m
            except Exception as e:
                self.get_logger().warn(f"Depth decode error: {e}")

        def _on_camera_info(self, msg: CameraInfo) -> None:
            if len(msg.k) == 9 and msg.k[0] > 0.0:
                with self._lock:
                    self._latest_k = list(msg.k)

        def _on_command(self, msg: String) -> None:
            cmd = (msg.data or "").strip()
            if not cmd:
                return
            with self._lock:
                if self._busy:
                    self.get_logger().warn(f"Busy processing previous VLM command; ignoring: {cmd}")
                    return
                if self._latest_rgb is None or self._latest_depth_m is None or self._latest_k is None:
                    self.get_logger().warn(
                        f"Missing sensor data (rgb={self._latest_rgb is not None}, "
                        f"depth={self._latest_depth_m is not None}, K={self._latest_k is not None})"
                    )
                    return
                # Atomically latch frame, depth, K, and exact capture timestamp t0
                rgb_snap = self._latest_rgb.copy()
                depth_snap = self._latest_depth_m.copy()
                k_snap = list(self._latest_k)
                t0_stamp = self._latest_rgb_stamp
                cam_frame = self._latest_rgb_frame
                self._busy = True

            threading.Thread(
                target=self._process_grounding,
                args=(cmd, rgb_snap, depth_snap, k_snap, t0_stamp, cam_frame),
                daemon=True,
            ).start()

        def _lookup_historical_tf(self, cam_frame: str, t0_stamp) -> Tuple[Optional[Any], str, str]:
            """Query T_c^w(t0) at exact capture timestamp t0; fallback to latest or odom."""
            t0_time = Time.from_msg(t0_stamp)
            for frame in (self.target_frame, self.fallback_frame):
                try:
                    tf_msg = self.tf_buffer.lookup_transform(frame, cam_frame, t0_time, timeout=Duration(seconds=0.2))
                    return tf_msg, frame, "historical_t0"
                except Exception:
                    try:
                        tf_msg = self.tf_buffer.lookup_transform(frame, cam_frame, Time(), timeout=Duration(seconds=0.1))
                        return tf_msg, frame, "latest_fallback"
                    except Exception:
                        continue
            return None, cam_frame, "camera_frame_only"

        def _publish_markers(self, frame_id: str, pos: List[float], label: str, intent: str, clearance_m: Optional[float]) -> None:
            now = self.get_clock().now().to_msg()
            # 1. Sphere marker at 3D anchored position
            sp = Marker()
            sp.header.stamp = now
            sp.header.frame_id = frame_id
            sp.ns = "voxguard_semantic"
            sp.id = 0
            sp.type = Marker.SPHERE
            sp.action = Marker.ADD
            sp.pose.position.x = float(pos[0])
            sp.pose.position.y = float(pos[1])
            sp.pose.position.z = float(pos[2])
            sp.pose.orientation.w = 1.0
            diam = float(clearance_m) * 0.5 if clearance_m else 0.25
            sp.scale.x = sp.scale.y = sp.scale.z = max(0.15, min(0.8, diam))
            sp.color.r = 1.0
            sp.color.g = 0.35
            sp.color.b = 0.1
            sp.color.a = 0.85
            self.pub_marker.publish(sp)

            # 2. Text label marker above the sphere
            tx = Marker()
            tx.header.stamp = now
            tx.header.frame_id = frame_id
            tx.ns = "voxguard_semantic"
            tx.id = 1
            tx.type = Marker.TEXT_VIEW_FACING
            tx.action = Marker.ADD
            tx.pose.position.x = float(pos[0])
            tx.pose.position.y = float(pos[1])
            tx.pose.position.z = float(pos[2]) + 0.35
            tx.pose.orientation.w = 1.0
            tx.scale.z = 0.18
            tx.color.r = 1.0
            tx.color.g = 1.0
            tx.color.b = 1.0
            tx.color.a = 1.0
            clr = f" ({clearance_m:.1f}m)" if clearance_m is not None else ""
            tx.text = f"{label} [{intent}{clr}]"
            self.pub_marker.publish(tx)

        def _process_grounding(self, cmd: str, rgb: np.ndarray, depth_m: np.ndarray, k_mat: List[float], t0_stamp, cam_frame: str) -> None:
            t_start = time.monotonic()
            try:
                orig_h, orig_w = rgb.shape[:2]
                b64 = encode_rgb_for_vlm(rgb, self.input_w, self.input_h)
                vlm_obj, vlm_dt, meta = call_vlm_api(self.vlm_api_url, self.vlm_model, b64, cmd)

                bbox_raw = vlm_obj["target"]["bbox"]
                bbox_px = map_vlm_bbox_to_image(bbox_raw, orig_w, orig_h, self.input_w, self.input_h)
                proj = backproject_bbox_to_camera_3d(bbox_px, depth_m, k_mat)
                if proj is None:
                    self.get_logger().warn(f"No valid depth inside bbox {bbox_px} for '{vlm_obj['target']['label']}'")
                    return

                tf_msg, world_frame, tf_src = self._lookup_historical_tf(cam_frame, t0_stamp)
                if tf_msg is not None:
                    tr = tf_msg.transform.translation
                    q = tf_msg.transform.rotation
                    p_w = apply_rigid_transform(proj["p_c"], (tr.x, tr.y, tr.z), (q.x, q.y, q.z, q.w))
                else:
                    p_w = proj["p_c"]

                total_dt = time.monotonic() - t_start
                out = {
                    "command": cmd,
                    "t0_sec": round(t0_stamp.sec + t0_stamp.nanosec * 1e-9, 3),
                    "world_frame": world_frame,
                    "tf_source": tf_src,
                    "position_world": p_w,
                    "position_camera": proj["p_c"],
                    "depth_m": proj["depth_m"],
                    "bbox_px": list(bbox_px),
                    "vlm_result": vlm_obj,
                    "vlm_latency_s": round(vlm_dt, 3),
                    "total_latency_s": round(total_dt, 3),
                    "vlm_meta": meta,
                }
                s_msg = String()
                s_msg.data = json.dumps(out, ensure_ascii=False)
                self.pub_target.publish(s_msg)
                self._publish_markers(
                    world_frame,
                    p_w,
                    vlm_obj["target"]["label"],
                    vlm_obj["intent"],
                    vlm_obj["constraint"].get("clearance_m"),
                )
                self.get_logger().info(
                    f"Anchored '{vlm_obj['target']['label']}' ({vlm_obj['intent']}) -> "
                    f"{world_frame}{p_w} (z={proj['depth_m']}m, vlm={vlm_dt:.2f}s, tf={tf_src})"
                )
            except Exception as e:
                self.get_logger().error(f"Semantic grounding failed: {e}")
            finally:
                with self._lock:
                    self._busy = False

    rclpy.init()
    node = SemanticGroundingNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    run_ros2_node()
