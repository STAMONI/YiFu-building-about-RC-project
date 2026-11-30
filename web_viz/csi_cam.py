#!/usr/bin/env python3
"""Onboard Jetson CSI (CAM1) camera MJPEG streamer via nvarguscamerasrc."""
import threading
import time
import cv2
import numpy as np


def _make_csi_placeholder(line1: str, line2: str) -> bytes:
    img = np.full((360, 640, 3), (241, 245, 249), dtype=np.uint8)
    cv2.rectangle(img, (16, 16), (624, 344), (203, 213, 225), 2)
    cv2.putText(img, "ONBOARD CSI CAMERA (CAM1)", (155, 145),
                cv2.FONT_HERSHEY_SIMPLEX, 0.72, (37, 99, 235), 2, cv2.LINE_AA)
    cv2.putText(img, line1, (115, 195),
                cv2.FONT_HERSHEY_SIMPLEX, 0.56, (51, 65, 85), 1, cv2.LINE_AA)
    cv2.putText(img, line2, (95, 230),
                cv2.FONT_HERSHEY_SIMPLEX, 0.48, (100, 116, 139), 1, cv2.LINE_AA)
    ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 82])
    return buf.tobytes() if ok else b""


class CsiCameraStreamer:
    def __init__(self, preferred_sensor_ids=(1, 0), width=640, height=360):
        self.preferred_sensor_ids = tuple(preferred_sensor_ids)
        self.width = width
        self.height = height
        self.lock = threading.Lock()
        self.flip_method = 0  # 0=normal, 2=rotate-180
        self.sensor_id = None
        self.connected = False
        self.fps = 0.0
        self.error = "正在检测板载 CSI (CAM1)..."
        self.jpeg = None
        self.last_ts = 0.0
        self._stop = threading.Event()
        self._reconnect = threading.Event()
        self._placeholder = _make_csi_placeholder(
            "Waiting for CSI CAM1 (nvarguscamerasrc)...",
            "Enable JetsonIO IMX219 overlay & reboot if not detected"
        )
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _pipeline(self, sid: int, flip: int) -> str:
        return (
            f"nvarguscamerasrc sensor-id={sid} ! "
            f"video/x-raw(memory:NVMM), width=1280, height=720, format=NV12, framerate=30/1 ! "
            f"nvvidconv flip-method={flip} ! "
            f"video/x-raw, width={self.width}, height={self.height}, format=BGRx ! "
            f"videoconvert ! video/x-raw, format=BGR ! "
            f"appsink drop=1 max-buffers=1 sync=false"
        )

    def _open_camera(self):
        with self.lock:
            flip = self.flip_method
        for sid in self.preferred_sensor_ids:
            if self._stop.is_set():
                return None, None
            cap = cv2.VideoCapture(self._pipeline(sid, flip), cv2.CAP_GSTREAMER)
            if cap.isOpened():
                ok, frame = cap.read()
                if ok and frame is not None and frame.size > 0:
                    return cap, sid
            cap.release()
        return None, None

    def _run(self):
        cap = None
        frame_times = []
        while not self._stop.is_set():
            if cap is None or self._reconnect.is_set():
                self._reconnect.clear()
                if cap is not None:
                    try:
                        cap.release()
                    except Exception:
                        pass
                    cap = None
                cap, sid = self._open_camera()
                if cap is None:
                    with self.lock:
                        self.connected = False
                        self.sensor_id = None
                        self.fps = 0.0
                        self.error = "未检测到板载 CSI 摄像头（需确认排线并启用 JetsonIO 驱动重启）"
                    # Wait 6s or until reconnect requested
                    self._reconnect.wait(timeout=6.0)
                    continue
                with self.lock:
                    self.connected = True
                    self.sensor_id = sid
                    self.error = ""
                frame_times.clear()

            ok, frame = cap.read()
            if not ok or frame is None:
                try:
                    cap.release()
                except Exception:
                    pass
                cap = None
                with self.lock:
                    self.connected = False
                    self.fps = 0.0
                    self.error = "CSI 画面中断，正在自动重连..."
                time.sleep(1.0)
                continue

            enc_ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 78])
            now = time.monotonic()
            if enc_ok:
                frame_times.append(now)
                frame_times = [t for t in frame_times if now - t <= 2.0]
                fps = round(len(frame_times) / max(0.2, (frame_times[-1] - frame_times[0]) if len(frame_times) > 1 else 1.0), 1)
                with self.lock:
                    self.jpeg = buf.tobytes()
                    self.last_ts = now
                    self.fps = fps
            time.sleep(0.055)  # ~15-18 FPS to keep Jetson CPU light

        if cap is not None:
            try:
                cap.release()
            except Exception:
                pass

    def get_jpeg(self) -> bytes:
        now = time.monotonic()
        with self.lock:
            if self.connected and self.jpeg is not None and (now - self.last_ts) < 4.0:
                return self.jpeg
        return self._placeholder

    def get_status(self) -> dict:
        with self.lock:
            return {
                "connected": self.connected,
                "sensor_id": self.sensor_id,
                "fps": self.fps,
                "flip_method": self.flip_method,
                "error": self.error,
            }

    def update_config(self, cfg: dict) -> dict:
        need_reopen = False
        with self.lock:
            if "flip_method" in cfg:
                fm = int(cfg["flip_method"])
                if fm in (0, 2) and fm != self.flip_method:
                    self.flip_method = fm
                    need_reopen = True
            if cfg.get("reconnect"):
                need_reopen = True
        if need_reopen:
            self._reconnect.set()
        return self.get_status()

    def stop(self):
        self._stop.set()
        self._reconnect.set()
