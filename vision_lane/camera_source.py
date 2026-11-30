"""Unified camera source supporting USB (Astra Pro / V4L2) and CSI (GStreamer nvarguscamerasrc)."""
import glob
import os
import cv2


def resolve_usb_video_device(requested: str = "/dev/video0") -> str:
    """Resolve USB UVC camera path, skipping Jetson CSI vi-output nodes."""
    def _is_csi_node(dev: str) -> bool:
        base = os.path.basename(os.path.realpath(dev))
        name_f = f"/sys/class/video4linux/{base}/name"
        if os.path.isfile(name_f):
            try:
                return "vi-output" in open(name_f, encoding="utf-8", errors="ignore").read().lower()
            except Exception:
                pass
        return False

    if requested and os.path.exists(requested) and not _is_csi_node(requested):
        return requested

    for pat in ("/dev/v4l/by-id/*Astra*-video-index0", "/dev/v4l/by-id/*-video-index0"):
        for m in sorted(glob.glob(pat)):
            real = os.path.realpath(m)
            if os.path.exists(real) and not _is_csi_node(real):
                return real

    for v in sorted(glob.glob("/dev/video*")):
        if not _is_csi_node(v):
            return v
    return requested


def _v4l2_target(dev: str):
    if isinstance(dev, str) and dev.startswith("/dev/video") and dev[10:].isdigit():
        return int(dev[10:])
    return dev


class CameraSource:
    def __init__(self, source: str = "usb", device: str = "/dev/video0",
                 width: int = 1280, height: int = 720, fps: int = 30, sensor_id: int = 0):
        self.source = source.lower()
        self.device = device
        self.width = width
        self.height = height
        self.fps = fps
        self.sensor_id = sensor_id
        self.cap = None

    def open(self) -> bool:
        if self.source == "csi":
            pipeline = (
                f"nvarguscamerasrc sensor-id={self.sensor_id} ! "
                f"video/x-raw(memory:NVMM), width=(int){self.width}, height=(int){self.height}, "
                f"format=(string)NV12, framerate=(fraction){self.fps}/1 ! "
                f"nvvidconv ! video/x-raw, format=(string)BGRx ! "
                f"videoconvert ! video/x-raw, format=(string)BGR ! appsink drop=1 max-buffers=1 sync=false"
            )
            self.cap = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
            return bool(self.cap and self.cap.isOpened())

        dev = resolve_usb_video_device(self.device)
        self.device = dev
        target = _v4l2_target(dev)
        self.cap = cv2.VideoCapture(target, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            return False
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        self.cap.set(cv2.CAP_PROP_FPS, self.fps)
        ok, _ = self.cap.read()
        if not ok:
            self.cap.release()
            self.cap = cv2.VideoCapture(target, cv2.CAP_V4L2)
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            self.cap.set(cv2.CAP_PROP_FPS, 30)
            ok, _ = self.cap.read()
        return bool(ok)

    def read(self):
        if self.cap is None:
            return False, None
        return self.cap.read()

    def release(self):
        if self.cap is not None:
            self.cap.release()
            self.cap = None
