#!/usr/bin/env python3
"""ROS 2 & standalone dual-camera vision node:
  - role=csi_lane:    Onboard CSI CAM1 -> high-FPS TensorRT FP16 lane detection (/csi/image_overlay + /lane/info)
  - role=orbbec_yolo: Orbbec Astra Pro (USB or RGB-D ROS topic) -> YOLOv8n traffic/obstacle + real depth (/lane/image_overlay + /vision/detections)
  - role=both:        Legacy single-camera combined lane + YOLO mode
"""
import argparse
import json
from pathlib import Path
import time

import cv2
import numpy as np
from camera_source import CameraSource
from lane_detector import LaneDetector
from yolo_detector import YoloTrafficDetector


def _apply_real_depth(items: list, depth_mm: np.ndarray | None, rgb_shape: tuple) -> float | None:
    """Fuse real millimeter depth from Orbbec /camera/depth/image_raw into YOLO bounding boxes."""
    if depth_mm is None or not items:
        return None
    dh, dw = depth_mm.shape[:2]
    rh, rw = rgb_shape[:2]
    sx, sy = dw / max(1, rw), dh / max(1, rh)
    closest = None
    for it in items:
        box = it.get("bbox") or it.get("box")
        if not box or len(box) != 4:
            continue
        x1, y1, x2, y2 = box
        cx = int(((x1 + x2) * 0.5) * sx)
        cy = int(((y1 + y2) * 0.5) * sy)
        rx = max(2, int((x2 - x1) * 0.15 * sx))
        ry = max(2, int((y2 - y1) * 0.15 * sy))
        patch = depth_mm[max(0, cy - ry):min(dh, cy + ry + 1), max(0, cx - rx):min(dw, cx + rx + 1)]
        valid = patch[(patch > 150) & (patch < 6000)]
        if valid.size >= 5:
            cm = round(float(np.median(valid)) / 10.0, 1)
            it["dist_cm"] = cm
            it["depth_src"] = "rgbd"
            if closest is None or cm < closest:
                closest = cm
    return closest


def run_standalone(args):
    cam = CameraSource(args.source, args.device, args.width, args.height, args.fps, args.sensor_id)
    if not cam.open():
        raise RuntimeError(f"Failed to open camera: source={args.source} device={args.device}")
    det = LaneDetector(backend=args.backend, model_path=args.model, engine_path=args.engine)
    yolo = YoloTrafficDetector(conf=args.yolo_conf) if not args.no_yolo else None
    fps_list = []
    last_vis, last_det = None, {}
    try:
        for _ in range(args.frames):
            ok, frame = cam.read()
            if not ok or frame is None:
                continue
            vis, info = det.process(frame)
            if yolo is not None:
                items, dsum = yolo.detect(frame)
                yolo.draw(vis, items)
                last_det = dsum
            fps_list.append(info["fps"])
            last_vis = vis
        if args.save_sample and last_vis is not None:
            Path(args.save_sample).parent.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(args.save_sample, last_vis)
        avg_fps = round(sum(fps_list) / len(fps_list), 2) if fps_list else 0.0
        print(f"[lane_node] Standalone done: frames={len(fps_list)}, lane_backend={det.backend}, avg_fps={avg_fps}, yolo={last_det.get('yolo_backend')}/{last_det.get('yolo_fps')}fps")
    finally:
        cam.release()


def run_ros2(args):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from std_msgs.msg import String

    rclpy.init()
    role = args.role
    node_name = {
        "csi_lane": "vision_csi_lane_node",
        "orbbec_yolo": "vision_orbbec_yolo_node",
        "both": "vision_lane_node",
    }[role]
    node = Node(node_name)

    img_qos = QoSProfile(
        history=HistoryPolicy.KEEP_LAST, depth=2,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )
    overlay_topic = "/csi/image_overlay" if role == "csi_lane" else "/lane/image_overlay"
    pub_overlay = node.create_publisher(Image, overlay_topic, img_qos)
    pub_info = node.create_publisher(String, "/lane/info", 10) if role in ("csi_lane", "both") else None
    pub_det = node.create_publisher(String, "/vision/detections", 10) if role in ("orbbec_yolo", "both") else None
    pub_raw = node.create_publisher(Image, "/camera/image_raw", img_qos) if args.publish_raw else None

    latest_ros_frame = {"img": None}
    latest_depth = {"mm": None, "ts": 0.0}
    cam = None

    if args.source == "ros_topic":
        def _on_ros_img(msg):
            try:
                enc = (msg.encoding or "rgb8").lower()
                arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((int(msg.height), int(msg.width), 3))
                if enc == "rgb8":
                    arr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
                latest_ros_frame["img"] = arr.copy()
            except Exception:
                pass
        node.create_subscription(Image, args.ros_topic, _on_ros_img, qos_profile_sensor_data)
        node.get_logger().info(f"[{role}] Subscribed to shared RGB topic: {args.ros_topic}")
    else:
        cam = CameraSource(args.source, args.device, args.width, args.height, args.fps, args.sensor_id)
        if not cam.open():
            node.get_logger().error(f"[{role}] Failed to open camera: source={args.source} device={args.device}")
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            raise SystemExit(1)

    if role in ("orbbec_yolo", "both"):
        def _on_depth(msg):
            try:
                if msg.encoding in ("16UC1", "mono16"):
                    arr = np.frombuffer(msg.data, dtype=np.uint16).reshape((int(msg.height), int(msg.width)))
                    latest_depth["mm"] = arr
                    latest_depth["ts"] = time.monotonic()
            except Exception:
                pass
        node.create_subscription(Image, "/camera/depth/image_raw", _on_depth, qos_profile_sensor_data)

    det = LaneDetector(backend=args.backend, model_path=args.model, engine_path=args.engine) if role in ("csi_lane", "both") else None
    yolo = YoloTrafficDetector(conf=args.yolo_conf) if (role in ("orbbec_yolo", "both") and not args.no_yolo) else None
    runtime_cfg = {
        "enable_yolo": (yolo is not None),
        "yolo_conf": args.yolo_conf,
        "csi_flip": int(args.flip_method),
    }

    def _on_params(msg: String):
        try:
            d = json.loads(msg.data)
            if det is not None:
                if "roi_top_ratio" in d:
                    det.roi_top_ratio = float(max(0.30, min(0.80, float(d["roi_top_ratio"]))))
                if "mask_thresh" in d:
                    det.mask_thresh = float(max(0.10, min(0.90, float(d["mask_thresh"]))))
            if "enable_yolo" in d:
                runtime_cfg["enable_yolo"] = bool(d["enable_yolo"])
            if "yolo_conf" in d:
                runtime_cfg["yolo_conf"] = float(max(0.15, min(0.90, float(d["yolo_conf"]))))
            if "csi_flip" in d:
                runtime_cfg["csi_flip"] = int(d["csi_flip"])
        except Exception:
            pass

    node.create_subscription(String, "/web/params", _on_params, 10)
    node.get_logger().info(
        f"[{role}] Started: source={args.source}, overlay={overlay_topic}, "
        f"lane={det.backend if det else 'off'}, yolo={yolo.backend if yolo else 'off'}"
    )

    def to_img_msg(bgr, stamp):
        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = "csi_camera_frame" if role == "csi_lane" else "camera_color_frame"
        msg.height, msg.width = bgr.shape[:2]
        msg.encoding = "bgr8"
        msg.step = msg.width * 3
        msg.data = bgr.tobytes()
        return msg

    frame_idx = 0
    cached_items, cached_det = [], {
        "yolo_backend": yolo.backend if yolo else "disabled",
        "yolo_fps": 0.0, "has_red_light": False, "has_stop_sign": False,
        "closest_obstacle_cm": None, "depth_fused": False, "items": [],
    }

    try:
        while rclpy.ok():
            if args.source == "ros_topic":
                rclpy.spin_once(node, timeout_sec=0.02)
                frame = latest_ros_frame["img"]
                latest_ros_frame["img"] = None
                if frame is None:
                    continue
            else:
                ok, frame = cam.read()
                if not ok or frame is None:
                    time.sleep(0.02)
                    continue

            if role == "csi_lane" and runtime_cfg["csi_flip"] == 2:
                frame = cv2.rotate(frame, cv2.ROTATE_180)

            # Resize CSI to exact 16:9 640x360 for fast smooth streaming
            if role == "csi_lane" and (frame.shape[1] != 640 or frame.shape[0] != 360):
                frame = cv2.resize(frame, (640, 360), interpolation=cv2.INTER_LINEAR)

            stamp = node.get_clock().now().to_msg()
            if pub_raw is not None:
                pub_raw.publish(to_img_msg(frame, stamp))

            if role == "csi_lane":
                vis, info = det.process(frame)
                info["source"] = "csi_cam1"
                info["roi_top_ratio"] = round(det.roi_top_ratio, 2)
                info["mask_thresh"] = round(det.mask_thresh, 2)
                pub_overlay.publish(to_img_msg(vis, stamp))
                s1 = String(); s1.data = json.dumps(info); pub_info.publish(s1)
            elif role == "orbbec_yolo":
                vis = frame.copy()
                depth_active = (latest_depth["mm"] is not None) and ((time.monotonic() - latest_depth["ts"]) < 2.0)
                if yolo is not None and runtime_cfg["enable_yolo"]:
                    cached_items, cached_det = yolo.detect(frame, conf=runtime_cfg["yolo_conf"])
                    if depth_active:
                        real_closest = _apply_real_depth(cached_items, latest_depth["mm"], frame.shape)
                        if real_closest is not None:
                            cached_det["closest_obstacle_cm"] = real_closest
                    cached_det["depth_fused"] = depth_active
                    yolo.draw(vis, cached_items)
                # Subtle top-left badge showing RGB-D vs USB YOLO mode
                badge = "Orbbec RGB-D YOLO (Real Depth)" if depth_active else "Orbbec USB YOLO + Est. Dist"
                cv2.putText(vis, badge, (12, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (16, 185, 129) if depth_active else (56, 189, 248), 2, cv2.LINE_AA)
                pub_overlay.publish(to_img_msg(vis, stamp))
                s2 = String(); s2.data = json.dumps(cached_det); pub_det.publish(s2)
            else:
                vis, info = det.process(frame)
                if yolo is not None and runtime_cfg["enable_yolo"]:
                    if frame_idx % 2 == 0:
                        cached_items, cached_det = yolo.detect(frame, conf=runtime_cfg["yolo_conf"])
                    yolo.draw(vis, cached_items)
                info["source"] = args.source
                info["roi_top_ratio"] = round(det.roi_top_ratio, 2)
                info["mask_thresh"] = round(det.mask_thresh, 2)
                info["yolo_backend"] = cached_det.get("yolo_backend", "disabled")
                info["yolo_fps"] = cached_det.get("yolo_fps", 0.0)
                info["det_count"] = len(cached_det.get("items", []))
                pub_overlay.publish(to_img_msg(vis, stamp))
                s1 = String(); s1.data = json.dumps(info); pub_info.publish(s1)
                s2 = String(); s2.data = json.dumps(cached_det); pub_det.publish(s2)

            frame_idx += 1
            rclpy.spin_once(node, timeout_sec=0.001)
    except KeyboardInterrupt:
        pass
    finally:
        if cam is not None:
            cam.release()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    p = argparse.ArgumentParser(description="Jetson Dual-Camera Vision Node")
    p.add_argument("--role", default="both", choices=["csi_lane", "orbbec_yolo", "both"])
    p.add_argument("--source", default="usb", choices=["usb", "csi", "ros_topic"])
    p.add_argument("--device", default="/dev/video0")
    p.add_argument("--ros-topic", default="/camera/color/image_raw")
    p.add_argument("--sensor-id", type=int, default=0)
    p.add_argument("--flip-method", type=int, default=0)
    p.add_argument("--width", type=int, default=1280)
    p.add_argument("--height", type=int, default=720)
    p.add_argument("--fps", type=int, default=30)
    p.add_argument("--backend", default="auto", choices=["auto", "trt", "onnx", "opencv"])
    p.add_argument("--model", default=None)
    p.add_argument("--engine", default=None)
    p.add_argument("--yolo-conf", type=float, default=0.35)
    p.add_argument("--no-yolo", action="store_true")
    p.add_argument("--publish-raw", action="store_true")
    p.add_argument("--no-ros", action="store_true")
    p.add_argument("--frames", type=int, default=10)
    p.add_argument("--save-sample", default=None)
    args = p.parse_args()
    if args.no_ros:
        run_standalone(args)
    else:
        run_ros2(args)


if __name__ == "__main__":
    main()
