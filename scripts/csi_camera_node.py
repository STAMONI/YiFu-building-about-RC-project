#!/usr/bin/env python3
"""
VoxGuard High-FPS Lightweight CSI Camera ROS 2 Publisher (IMX219 / nvarguscamerasrc).
Locks sensor-mode=4 (1280x720) + 33ms max exposure + dedicated capture thread for 25-30 FPS.

Environment variables (or ROS 2 params):
  CSI_SENSOR_ID      (default: 0)
  CSI_SENSOR_MODE    (default: 4; IMX219 1280x720@60fps)
  CSI_WIDTH          (default: 640)
  CSI_HEIGHT         (default: 480)
  CSI_FPS            (default: 30)
  CSI_FLIP_METHOD    (default: 0; set 2 for 180-deg flip)
  CSI_EXP_RANGE      (default: "1000000 33000000" -> max 33ms for >=30 FPS)
  CSI_GAIN_RANGE     (default: "1 16")
  CSI_ISP_GAIN_RANGE (default: "1 8")
  CSI_TOPIC          (default: /csi_camera/image_raw)
"""

from __future__ import annotations

import array
import os
import signal
import sys
import threading
import time

import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image


def build_gst_pipeline(
    sensor_id: int = 0,
    sensor_mode: int = 4,
    capture_w: int = 1280,
    capture_h: int = 720,
    out_w: int = 640,
    out_h: int = 480,
    fps: int = 30,
    flip_method: int = 0,
    exp_range: str = "1000000 33000000",
    gain_range: str = "1 16",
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


class CsiCameraNode(Node):
    def __init__(self) -> None:
        super().__init__("voxguard_csi_camera")
        self.declare_parameter("sensor_id", int(os.environ.get("CSI_SENSOR_ID", "0")))
        self.declare_parameter("sensor_mode", int(os.environ.get("CSI_SENSOR_MODE", "4")))
        self.declare_parameter("width", int(os.environ.get("CSI_WIDTH", "640")))
        self.declare_parameter("height", int(os.environ.get("CSI_HEIGHT", "480")))
        self.declare_parameter("fps", int(os.environ.get("CSI_FPS", "30")))
        self.declare_parameter("flip_method", int(os.environ.get("CSI_FLIP_METHOD", "2")))
        self.declare_parameter("exp_range", os.environ.get("CSI_EXP_RANGE", "1000000 33000000"))
        self.declare_parameter("gain_range", os.environ.get("CSI_GAIN_RANGE", "1 10.6"))
        self.declare_parameter("isp_gain_range", os.environ.get("CSI_ISP_GAIN_RANGE", "1 8"))
        self.declare_parameter("topic", os.environ.get("CSI_TOPIC", "/csi_camera/image_raw"))

        self.sensor_id = int(self.get_parameter("sensor_id").value)
        self.sensor_mode = int(self.get_parameter("sensor_mode").value)
        self.out_w = int(self.get_parameter("width").value)
        self.out_h = int(self.get_parameter("height").value)
        self.fps = max(10, min(60, int(self.get_parameter("fps").value)))
        self.flip_method = int(self.get_parameter("flip_method").value)
        self.exp_range = str(self.get_parameter("exp_range").value)
        self.gain_range = str(self.get_parameter("gain_range").value)
        self.isp_gain_range = str(self.get_parameter("isp_gain_range").value)
        self.topic = str(self.get_parameter("topic").value)

        self.pub = self.create_publisher(Image, self.topic, 5)
        self.pipe = build_gst_pipeline(
            sensor_id=self.sensor_id,
            sensor_mode=self.sensor_mode,
            out_w=self.out_w,
            out_h=self.out_h,
            fps=self.fps,
            flip_method=self.flip_method,
            exp_range=self.exp_range,
            gain_range=self.gain_range,
            isp_gain_range=self.isp_gain_range,
        )
        self.get_logger().info(
            f"Opening CSI sensor-id={self.sensor_id} mode={self.sensor_mode} "
            f"({self.out_w}x{self.out_h}@{self.fps}fps, flip={self.flip_method}, exp={self.exp_range}) -> {self.topic}"
        )
        self.cap = cv2.VideoCapture(self.pipe, cv2.CAP_GSTREAMER)
        if not self.cap.isOpened():
            self.get_logger().error("Failed to open nvarguscamerasrc GStreamer pipeline!")

        self._stop_evt = threading.Event()
        self._thread = threading.Thread(target=self._capture_loop, daemon=True)
        self._thread.start()

    def _capture_loop(self) -> None:
        frame_count = 0
        fail_count = 0
        backoff_seq = (1.0, 2.0, 5.0, 10.0)
        backoff_idx = 0
        last_log_ts = time.monotonic()
        while not self._stop_evt.is_set() and rclpy.ok():
            if self.cap is None or not self.cap.isOpened():
                wait_s = backoff_seq[min(backoff_idx, len(backoff_seq) - 1)]
                time.sleep(wait_s)
                if not self._stop_evt.is_set():
                    self.get_logger().warn(f"CSI pipeline closed; reconnecting (backoff={wait_s:.0f}s)...")
                    self.cap = cv2.VideoCapture(self.pipe, cv2.CAP_GSTREAMER)
                    backoff_idx = min(backoff_idx + 1, len(backoff_seq) - 1)
                continue
            ok, frame = self.cap.read()
            if not ok or frame is None:
                fail_count += 1
                if fail_count >= 30:
                    self.get_logger().warn("CSI cap.read() failed 30 times consecutively; rebuilding GStreamer pipeline...")
                    try:
                        self.cap.release()
                    except Exception:
                        pass
                    self.cap = None
                    fail_count = 0
                continue
            fail_count = 0
            backoff_idx = 0
            h, w = frame.shape[:2]
            msg = Image()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "csi_camera_optical_frame"
            msg.height = h
            msg.width = w
            msg.encoding = "bgr8"
            msg.is_bigendian = 0
            msg.step = w * 3
            # Fast C-buffer assignment (avoids rclpy 140ms Python per-byte validation loop)
            msg._data = array.array("B", frame.tobytes())
            self.pub.publish(msg)

            frame_count += 1
            now = time.monotonic()
            if (now - last_log_ts) >= 5.0:
                hz = frame_count / (now - last_log_ts)
                mean_luma = float(frame.mean())
                self.get_logger().info(f"CSI streaming {w}x{h} @ {hz:.1f} FPS (mean_luma={mean_luma:.1f})")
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


def main() -> None:
    rclpy.init()
    node = CsiCameraNode()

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
