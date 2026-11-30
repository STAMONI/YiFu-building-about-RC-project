"""YOLO traffic-element & obstacle detector with red/green traffic-light color classification and distance estimation."""
from pathlib import Path
import time
import cv2
import numpy as np


TRAFFIC_CLASSES = {
    "traffic light", "stop sign", "person", "car", "bus", "truck",
    "bicycle", "motorcycle", "bottle", "cup", "chair", "sports ball",
}


class YoloTrafficDetector:
    def __init__(self, model_path: str | None = None, conf: float = 0.35):
        base = Path(__file__).resolve().parent / "models"
        engine = base / "yolov8n.engine"
        pt = base / "yolov8n.pt"
        if model_path:
            chosen = Path(model_path)
        elif engine.is_file():
            chosen = engine
        else:
            chosen = pt
        self.model_path = chosen
        self.conf = conf
        self.backend = "disabled"
        self.model = None
        self.use_half = False
        self._load()

    def _load(self):
        if not self.model_path.is_file():
            return
        try:
            import torch
            from ultralytics import YOLO
            self.model = YOLO(str(self.model_path), task="detect")
            if self.model_path.suffix == ".engine":
                self.backend = "yolo-tensorrt-fp16"
                self.use_half = True
            elif torch.cuda.is_available():
                self.backend = "yolo-cuda-fp16"
                self.use_half = True
            else:
                self.backend = "yolo-cpu"
        except Exception as e:
            print(f"[yolo] load failed: {e}", flush=True)
            self.model = None

    @staticmethod
    def _classify_traffic_light(roi_bgr: np.ndarray) -> str:
        if roi_bgr.size == 0:
            return "traffic_light"
        hsv = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2HSV)
        r1 = cv2.inRange(hsv, (0, 90, 120), (12, 255, 255))
        r2 = cv2.inRange(hsv, (165, 90, 120), (180, 255, 255))
        red_px = int(cv2.countNonZero(cv2.bitwise_or(r1, r2)))
        green_px = int(cv2.countNonZero(cv2.inRange(hsv, (40, 80, 100), (95, 255, 255))))
        yellow_px = int(cv2.countNonZero(cv2.inRange(hsv, (15, 90, 120), (38, 255, 255))))
        if red_px > max(green_px, yellow_px, 12):
            return "red_light"
        if green_px > max(red_px, yellow_px, 12):
            return "green_light"
        if yellow_px > 12:
            return "yellow_light"
        return "traffic_light"

    @staticmethod
    def _estimate_distance_cm(box_h: float, frame_h: int) -> float:
        # Approximate pinhole distance for miniature track (~15cm reference height)
        if box_h <= 1.0:
            return 999.0
        focal = frame_h * 0.9
        dist = (15.0 * focal) / box_h
        return round(float(np.clip(dist, 12.0, 500.0)), 1)

    def detect(self, frame_bgr: np.ndarray, conf: float | None = None):
        if self.model is None:
            return [], {"yolo_backend": "disabled", "yolo_fps": 0.0, "has_red_light": False,
                        "has_stop_sign": False, "closest_obstacle_cm": None, "items": []}
        t0 = time.perf_counter()
        c = self.conf if conf is None else float(conf)
        h, w = frame_bgr.shape[:2]
        res = self.model.predict(
            frame_bgr, imgsz=416, conf=c, device=0 if "cuda" in self.backend or "tensorrt" in self.backend else "cpu",
            half=self.use_half, verbose=False
        )[0]
        items = []
        has_red = False
        has_stop = False
        closest_cm = None
        names = res.names
        if res.boxes is not None and len(res.boxes) > 0:
            for box in res.boxes:
                cls_id = int(box.cls[0])
                raw_label = str(names.get(cls_id, cls_id))
                score = round(float(box.conf[0]), 2)
                x1, y1, x2, y2 = [int(v) for v in box.xyxy[0].tolist()]
                x1, y1 = max(0, x1), max(0, y1)
                x2, y2 = min(w - 1, x2), min(h - 1, y2)
                label = raw_label
                if raw_label == "traffic light":
                    label = self._classify_traffic_light(frame_bgr[y1:y2, x1:x2])
                    if label == "red_light":
                        has_red = True
                elif raw_label == "stop sign":
                    has_stop = True
                dist_cm = self._estimate_distance_cm(max(1, y2 - y1), h)
                if raw_label in TRAFFIC_CLASSES and (closest_cm is None or dist_cm < closest_cm):
                    closest_cm = dist_cm
                items.append({
                    "label": label, "raw": raw_label, "conf": score,
                    "bbox": [x1, y1, x2, y2], "dist_cm": dist_cm,
                })
        fps = round(1.0 / max(1e-4, time.perf_counter() - t0), 1)
        summary = {
            "yolo_backend": self.backend,
            "yolo_fps": fps,
            "has_red_light": has_red,
            "has_stop_sign": has_stop,
            "closest_obstacle_cm": closest_cm,
            "items": items[:12],
        }
        return items, summary

    @staticmethod
    def draw(frame_bgr: np.ndarray, items: list):
        for it in items:
            x1, y1, x2, y2 = it["bbox"]
            lbl = it["label"]
            color = (239, 68, 68) if lbl in ("red_light", "stop sign") else (
                (34, 197, 94) if lbl == "green_light" else (56, 189, 248)
            )
            cv2.rectangle(frame_bgr, (x1, y1), (x2, y2), color, 2)
            txt = f"{lbl} {it['conf']:.2f} ({it['dist_cm']}cm)"
            cv2.putText(frame_bgr, txt, (x1, max(18, y1 - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.52, color, 2, cv2.LINE_AA)
        return frame_bgr
