"""Optional ROS boundary for the exhibition UI. No actuator publishers or serial access."""

from __future__ import annotations

import json
import math
import threading
import time


JSON_TOPICS = {
    "envelope": "/voxguard/swept_envelope",
    "trajectory": "/voxguard/local_trajectory",
    "fleet": "/voxguard/v2v/neighbor_pose",
    "decision": "/voxguard/exhibition_decision",
    "telemetry": "/voxguard/teaching_telemetry",
    "detections": "/voxguard/exhibition_detections",
    "scene": "/voxguard/exhibition_map",
    "profile_status": "/voxguard/system_profile_status",
}
PUBLISH_TOPICS = {
    "scenario": "/voxguard/exhibition_scenario",
    "profile": "/voxguard/system_profile",
    "voice": "/voxguard/command",
}


def _finite(value):
    if isinstance(value, float):
        return math.isfinite(value)
    if isinstance(value, list):
        return all(_finite(val) for val in value)
    if isinstance(value, dict):
        return all(_finite(val) for val in value.values())
    return True


class ExpoBridge:
    def __init__(self, enabled):
        self.lock = threading.Lock()
        self.messages = {}
        self.publishers = {}
        self.heartbeats = {}
        self.ready = False
        self.status = "disabled" if not enabled else "starting"
        self.stop = threading.Event()
        self.thread = None
        if enabled:
            self.thread = threading.Thread(target=self._run, name="expo-ros", daemon=True)
            self.thread.start()

    def _put(self, key, value):
        with self.lock:
            self.messages[key] = (time.monotonic(), value)

    def _json_message(self, key, message):
        if len(message.data) > 160_000:
            return
        try:
            value = json.loads(message.data)
            if isinstance(value, dict) and _finite(value):
                self._put(key, value)
        except (ValueError, RecursionError):
            return

    def _pose_msg(self, message):
        p = message.pose.pose.position
        q = message.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        if all(map(math.isfinite, (p.x, p.y, yaw))) and (message.header.frame_id or "map") == "map":
            self._put("pose", {"x": p.x, "y": p.y, "yaw": yaw})

    def snapshot(self):
        now = time.monotonic()
        with self.lock:
            messages = {key: {"age_s": round(now - when, 2), "data": value}
                        for key, (when, value) in self.messages.items()}
            return {"connected": self.ready, "status": self.status, "topics": messages,
                    "publishers": dict(self.heartbeats)}

    def publish(self, kind, data):
        with self.lock:
            pub = self.publishers.get(kind)
            if not pub or not self.ready:
                return "offline"
            if pub.get_subscription_count() == 0:
                return "no_subscriber"
            message = self.string_type()
            message.data = data if isinstance(data, str) else json.dumps(data, ensure_ascii=False, allow_nan=False)
            pub.publish(message)
            return "published"

    def calibrate_pose(self, x, y, yaw):
        with self.lock:
            if not self.ready or not self.initial_pose.get_subscription_count():
                return False
            msg = self.pose_type()
            msg.header.stamp = self.ros_node.get_clock().now().to_msg()
            msg.header.frame_id = "map"
            msg.pose.pose.position.x = x
            msg.pose.pose.position.y = y
            msg.pose.pose.orientation.z = math.sin(yaw / 2)
            msg.pose.pose.orientation.w = math.cos(yaw / 2)
            covariance = [0.0] * 36
            covariance[0] = covariance[7] = 0.25
            covariance[35] = 0.0685
            msg.pose.covariance = covariance
            self.initial_pose.publish(msg)
            return True

    def _path(self, message):
        if message.header.frame_id != "map" or len(message.poses) < 2:
            return
        poses = message.poses
        step = max(1, math.ceil(len(poses) / 240))
        points = [[pose.pose.position.x, pose.pose.position.y] for pose in poses[::step]]
        end = poses[-1].pose.position
        if points[-1] != [end.x, end.y]:
            points.append([end.x, end.y])
        if _finite(points):
            self._put("plan", {"frame_id": "map", "selected": points, "source": "/plan"})

    def _odom(self, message):
        velocity = message.twist.twist.linear
        if math.isfinite(velocity.x):
            self._put("odometry", {"actual_speed_mps": velocity.x})

    def _imu(self, message):
        q = message.orientation
        pitch = 2 * (q.w * q.y - q.z * q.x)
        if message.orientation_covariance[0] != -1 and math.isfinite(pitch):
            self._put("imu", {"pitch_deg": math.degrees(math.asin(max(-1.0, min(1.0, pitch))))})

    def _run(self):
        node = context = None
        try:
            import rclpy
            from geometry_msgs.msg import PoseWithCovarianceStamped
            from rclpy.context import Context
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
            from nav_msgs.msg import OccupancyGrid, Odometry, Path
            from sensor_msgs.msg import Imu
            from std_msgs.msg import String

            context = Context()
            from rclpy.signals import SignalHandlerOptions
            rclpy.init(context=context, signal_handler_options=SignalHandlerOptions.NO)
            node = rclpy.create_node("voxguard_exhibition_web", context=context)
            executor = SingleThreadedExecutor(context=context)
            executor.add_node(node)
            realtime = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
            for key, topic in JSON_TOPICS.items():
                qos = latched if key in ("scene", "profile_status") else realtime
                node.create_subscription(String, topic, lambda msg, key=key: self._json_message(key, msg), qos)
            for topic in ("/amcl_pose", "/pose"):
                node.create_subscription(PoseWithCovarianceStamped, topic, self._pose_msg, realtime)
            node.create_subscription(Path, "/plan", self._path, realtime)
            node.create_subscription(Odometry, "/odometry/filtered", self._odom, realtime)
            for topic in ("/imu/data", "/imu/data_raw"):
                node.create_subscription(Imu, topic, self._imu, realtime)
            node.create_subscription(OccupancyGrid, "/map", lambda _: self._put("map", {"source": "/map"}), latched)
            with self.lock:
                self.string_type = String
                self.pose_type = PoseWithCovarianceStamped
                self.ros_node = node
                self.initial_pose = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 5)
                self.publishers = {key: node.create_publisher(String, topic, 5)
                                   for key, topic in PUBLISH_TOPICS.items()}
                self.ready, self.status = True, "ready"
            last_graph_check = 0.0
            while not self.stop.is_set() and context.ok():
                executor.spin_once(timeout_sec=.2)
                now = time.monotonic()
                if now - last_graph_check >= 1:
                    last_graph_check = now
                    topics = ("/map", "/odometry/filtered", "/plan", "/csi_camera/image_raw",
                              "/camera/color/image_raw")
                    heartbeats = {topic: node.count_publishers(topic) for topic in topics}
                    with self.lock:
                        self.heartbeats = heartbeats
        except ImportError:
            with self.lock:
                self.status = "rclpy_unavailable"
        except Exception as exc:
            with self.lock:
                self.status = f"ros_unavailable:{type(exc).__name__}"
        finally:
            with self.lock:
                self.ready = False
                self.publishers.clear()
            if node is not None:
                node.destroy_node()
            if context is not None and context.ok():
                context.shutdown()
