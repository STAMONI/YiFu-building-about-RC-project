#!/usr/bin/env python3
"""ROS 2 wrapper node for VoxGuard CSI curve-enhanced lane detection.

Safety redline: enable_control is hard-locked to False (never publishes /cmd_vel).
"""

from __future__ import annotations

import array
import json
import os
from pathlib import Path
import signal
import sys
import threading
import time

import cv2
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[3]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from common.topics import TOPIC_CSI_IMAGE_RAW, TOPIC_LANE_DEBUG_IMAGE, TOPIC_LANE_STATE
from perception.lane_vision.algo.curve_fitter import CurveLaneDetector, load_lane_config


def build_gst_pipeline(
    sensor_id: int = 0,
    sensor_mode: int = 4,
    capture_w: int = 1280,
    capture_h: int = 720,
    out_w: int = 640,
    out_h: int = 480,
    fps: int = 30,
    flip_method: int = 2,
    exp_range: str = "1000000 33000000",
    gain_range: str = "1 10.6",
    isp_gain_range: str = "1 8",
) -> str:
    return (
        f'nvarguscamerasrc sensor-id={sensor_id} sensor-mode={sensor_mode} '
        f'exposuretimerange="{exp_range}" gainrange="{gain_range}" '
        f'ispdigitalgainrange="{isp_gain_range}" ! '
        f"video/x-raw(memory:NVMM), width=(int){capture_w}, height=(int){capture_h}, "
        f"format=(string)NV12, framerate=(fraction){fps}/1 ! "
        f"nvvidconv flip-method={flip_method} ! "
        f"video/x-raw, width=(int){out_w}, height=(int){out_h}, format=(string)BGRx ! "
        f"videoconvert ! "
        f"video/x-raw, format=(string)BGR ! "
        f"appsink max-buffers=1 drop=true sync=false"
    )


def main() -> None:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Image
    from std_msgs.msg import String

    class CsiLaneNode(Node):
        def __init__(self) -> None:
            super().__init__("voxguard_csi_lane_node")
            cfg = load_lane_config()
            cam = cfg["camera"]
            self.declare_parameter("sensor_id", int(os.environ.get("CSI_SENSOR_ID", str(cam["sensor_id"]))))
            self.declare_parameter("sensor_mode", int(os.environ.get("CSI_SENSOR_MODE", str(cam["sensor_mode"]))))
            self.declare_parameter("width", int(os.environ.get("CSI_WIDTH", str(cam["width"]))))
            self.declare_parameter("height", int(os.environ.get("CSI_HEIGHT", str(cam["height"]))))
            self.declare_parameter("fps", int(os.environ.get("CSI_FPS", "12")))
            self.declare_parameter("flip_method", int(os.environ.get("CSI_FLIP_METHOD", str(cam["flip_method"]))))
            self.declare_parameter("raw_topic", os.environ.get("CSI_TOPIC", TOPIC_CSI_IMAGE_RAW))
            self.declare_parameter("debug_topic", os.environ.get("LANE_DEBUG_TOPIC", TOPIC_LANE_DEBUG_IMAGE))
            self.declare_parameter("state_topic", os.environ.get("LANE_STATE_TOPIC", TOPIC_LANE_STATE))
            self.declare_parameter("enable_control", False)

            self.sensor_id = int(self.get_parameter("sensor_id").value)
            self.sensor_mode = int(self.get_parameter("sensor_mode").value)
            self.out_w = int(self.get_parameter("width").value)
            self.out_h = int(self.get_parameter("height").value)
            self.fps = max(10, min(60, int(self.get_parameter("fps").value)))
            self.flip_method = int(self.get_parameter("flip_method").value)
            self.raw_topic = str(self.get_parameter("raw_topic").value)
            self.debug_topic = str(self.get_parameter("debug_topic").value)
            self.state_topic = str(self.get_parameter("state_topic").value)
            self.enable_control = False  # Hard-locked off

            self.enable_lane_fit = os.environ.get("CSI_ENABLE_LANE_FIT", "0").strip().lower() in ("1", "true", "yes")
            self.detector = CurveLaneDetector(cfg) if self.enable_lane_fit else None
            self.pub_raw = self.create_publisher(Image, self.raw_topic, 5)
            self.pub_debug = self.create_publisher(Image, self.debug_topic, 5)
            self.pub_state = self.create_publisher(String, self.state_topic, 10)

            self.pipe = build_gst_pipeline(
                sensor_id=self.sensor_id,
                sensor_mode=self.sensor_mode,
                out_w=self.out_w,
                out_h=self.out_h,
                fps=self.fps,
                flip_method=self.flip_method,
            )
            self.get_logger().info(
                f"Opening CSI lane node sensor={self.sensor_id} ({self.out_w}x{self.out_h}@{self.fps}fps) -> "
                f"{self.raw_topic}, {self.debug_topic}, {self.state_topic}"
            )
            self.cap = cv2.VideoCapture(self.pipe, cv2.CAP_GSTREAMER)
            if not self.cap.isOpened():
                self.get_logger().error("Failed to open nvarguscamerasrc GStreamer pipeline!")

            self._stop_evt = threading.Event()
            self._thread = threading.Thread(target=self._capture_loop, daemon=True)
            self._thread.start()

        @staticmethod
        def _make_img_msg(frame: np.ndarray, stamp, frame_id: str) -> Image:
            h, w = frame.shape[:2]
            msg = Image()
            msg.header.stamp = stamp
            msg.header.frame_id = frame_id
            msg.height = h
            msg.width = w
            msg.encoding = "bgr8"
            msg.is_bigendian = 0
            msg.step = w * 3
            msg._data = array.array("B", frame.tobytes())
            return msg

        def _capture_loop(self) -> None:
            frame_count = 0
            fail_count = 0
            backoff_seq = (1.0, 2.0, 5.0, 10.0)
            backoff_idx = 0
            last_log_ts = time.monotonic()
            current_fps = 0.0

            while not self._stop_evt.is_set() and rclpy.ok():
                if self.cap is None or not self.cap.isOpened():
                    wait_s = backoff_seq[min(backoff_idx, len(backoff_seq) - 1)]
                    time.sleep(wait_s)
                    if not self._stop_evt.is_set():
                        self.cap = cv2.VideoCapture(self.pipe, cv2.CAP_GSTREAMER)
                        backoff_idx = min(backoff_idx + 1, len(backoff_seq) - 1)
                    continue

                ok, frame = self.cap.read()
                if not ok or frame is None:
                    fail_count += 1
                    if fail_count >= 30:
                        try:
                            self.cap.release()
                        except Exception:
                            pass
                        self.cap = None
                        fail_count = 0
                    continue

                fail_count = 0
                backoff_idx = 0
                stamp = self.get_clock().now().to_msg()
                self.pub_raw.publish(self._make_img_msg(frame, stamp, "csi_camera_optical_frame"))

                if self.enable_lane_fit and self.detector is not None:
                    debug_vis, state = self.detector.process(frame, fps=current_fps)
                    self.pub_debug.publish(self._make_img_msg(debug_vis, stamp, "csi_camera_optical_frame"))
                    st_msg = String()
                    st_msg.data = json.dumps(state, ensure_ascii=False)
                    self.pub_state.publish(st_msg)

                frame_count += 1
                now = time.monotonic()
                if (now - last_log_ts) >= 2.0:
                    current_fps = frame_count / (now - last_log_ts)
                    frame_count = 0
                    last_log_ts = now

        def close(self) -> None:
            self._stop_evt.set()
            if self._thread.is_alive():
                self._thread.join(timeout=1.5)
            if self.cap is not None:
                try:
                    self.cap.release()
                except Exception:
                    pass
                self.cap = None

    rclpy.init()
    node = CsiLaneNode()

    def _sig_handler(signum, frame):
        node._stop_evt.set()
        if node.cap is not None:
            try:
                node.cap.release()
            except Exception:
                pass
            node.cap = None
        os._exit(0)

    signal.signal(signal.SIGTERM, _sig_handler)
    signal.signal(signal.SIGINT, _sig_handler)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
