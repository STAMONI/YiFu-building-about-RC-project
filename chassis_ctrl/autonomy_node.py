#!/usr/bin/env python3
"""Autonomous Driving FSM + Visual Lane PID + LiDAR Emergency Collision Guard + UART Frame Bridge."""
import argparse
import json
import math
import os
import termios
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from uart_protocol import pack_control_frame, to_hex


class UartSender:
    """Zero-dependency POSIX termios UART sender (falls back cleanly to mock mode if chassis is absent)."""
    def __init__(self, port: str, mock: bool = True):
        self.port = port
        self.mock = mock
        self.fd = None
        if not mock and os.path.exists(port):
            try:
                self.fd = os.open(port, os.O_WRONLY | os.O_NOCTTY | os.O_NONBLOCK)
                attrs = termios.tcgetattr(self.fd)
                attrs[0] = attrs[1] = attrs[3] = 0
                attrs[2] = (attrs[2] & ~(termios.CSIZE | termios.PARENB | termios.CSTOPB | termios.CRTSCTS)) | termios.CS8 | termios.CLOCAL
                attrs[4] = attrs[5] = termios.B115200
                termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
            except Exception:
                self.fd = None
                self.mock = True
        else:
            self.mock = True

    def send(self, frame: bytes):
        if self.fd is not None:
            try:
                os.write(self.fd, frame)
            except Exception:
                pass

    def close(self):
        if self.fd is not None:
            try:
                os.close(self.fd)
            except Exception:
                pass
            self.fd = None


class AutonomyNode(Node):
    def __init__(self, uart_port: str, uart_mock: bool):
        super().__init__("autonomy_fsm_node")
        self.uart = UartSender(uart_port, mock=uart_mock)

        # Tunable runtime parameters (also updatable live from Web UI)
        self.params = {
            "kp": 1.2,
            "kd": 0.15,
            "base_speed": 0.25,
            "stop_dist_m": 0.25,     # 25cm hard collision brake
            "avoid_dist_m": 0.55,    # 55cm slow-down / obstacle avoid
            "roi_top_ratio": 0.56,
            "mask_thresh": 0.45,
            "enable_yolo": True,
            "yolo_conf": 0.35,
        }

        # Web control state
        self.mode = "MANUAL"         # MANUAL | AUTO
        self.estop = False
        self.manual_linear = 0.0
        self.manual_angular = 0.0
        self.last_manual_ts = 0.0

        # Sensor state
        self.lane_info = {}
        self.last_lane_ts = 0.0
        self.detections = {}
        self.last_det_ts = 0.0
        self.front_min_m = None
        self.left_clear_m = 2.0
        self.right_clear_m = 2.0
        self.last_scan_ts = 0.0
        self.prev_err = 0.0

        self.pub_cmd = self.create_publisher(Twist, "/cmd_vel", 10)
        self.pub_state = self.create_publisher(String, "/autonomy/state", 10)
        self.pub_uart_tx = self.create_publisher(String, "/chassis/uart_tx", 10)

        self.create_subscription(String, "/lane/info", self._on_lane, 10)
        self.create_subscription(String, "/vision/detections", self._on_det, 10)
        self.create_subscription(LaserScan, "/scan_slam", self._on_scan, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)
        self.create_subscription(String, "/web/control", self._on_web_control, 10)
        self.create_subscription(String, "/web/params", self._on_web_params, 10)

        self.create_timer(0.05, self._step)  # 20 Hz control loop
        self.get_logger().info(f"Autonomy FSM started (UART={'MOCK' if self.uart.mock else self.uart.port})")

    def _on_lane(self, msg: String):
        try:
            self.lane_info = json.loads(msg.data)
            self.last_lane_ts = time.monotonic()
        except Exception:
            pass

    def _on_det(self, msg: String):
        try:
            self.detections = json.loads(msg.data)
            self.last_det_ts = time.monotonic()
        except Exception:
            pass

    def _on_scan(self, msg: LaserScan):
        ranges = np.asarray(msg.ranges, dtype=np.float32)
        if ranges.size == 0:
            return
        angles = msg.angle_min + np.arange(ranges.size, dtype=np.float32) * msg.angle_increment
        # Normalize angles to [-pi, pi]
        angles = (angles + math.pi) % (2.0 * math.pi) - math.pi
        valid = np.isfinite(ranges) & (ranges >= max(0.04, msg.range_min)) & (ranges <= msg.range_max)

        front_mask = valid & (np.abs(angles) <= math.radians(35.0))
        left_mask = valid & (angles > math.radians(20.0)) & (angles <= math.radians(80.0))
        right_mask = valid & (angles < -math.radians(20.0)) & (angles >= -math.radians(80.0))

        self.front_min_m = float(np.min(ranges[front_mask])) if np.any(front_mask) else None
        self.left_clear_m = float(np.median(ranges[left_mask])) if np.any(left_mask) else 2.0
        self.right_clear_m = float(np.median(ranges[right_mask])) if np.any(right_mask) else 2.0
        self.last_scan_ts = time.monotonic()

    def _on_web_control(self, msg: String):
        try:
            d = json.loads(msg.data)
            if "estop" in d:
                self.estop = bool(d["estop"])
            if "mode" in d and d["mode"] in ("MANUAL", "AUTO"):
                self.mode = d["mode"]
            if "linear" in d:
                self.manual_linear = float(np.clip(float(d["linear"]), -0.6, 0.6))
                self.last_manual_ts = time.monotonic()
            if "angular" in d:
                self.manual_angular = float(np.clip(float(d["angular"]), -1.5, 1.5))
                self.last_manual_ts = time.monotonic()
        except Exception:
            pass

    def _on_web_params(self, msg: String):
        try:
            d = json.loads(msg.data)
            for k in self.params:
                if k in d:
                    self.params[k] = type(self.params[k])(d[k])
        except Exception:
            pass

    def _step(self):
        now = time.monotonic()
        scan_fresh = (now - self.last_scan_ts) < 2.0
        front_m = self.front_min_m if scan_fresh else None
        stop_m = float(self.params["stop_dist_m"])
        avoid_m = float(self.params["avoid_dist_m"])

        lidar_brake = (front_m is not None) and (front_m < stop_m)
        lin, ang = 0.0, 0.0
        fsm_state = "MANUAL"
        reason = "等待控制指令"

        if self.estop:
            fsm_state = "E_STOP"
            reason = "Web 红色一键急停已触发"
            lin, ang = 0.0, 0.0
        elif lidar_brake and (self.mode == "AUTO" or self.manual_linear > 0.0):
            fsm_state = "EMERGENCY_BRAKE"
            reason = f"雷达前方 {front_m*100:.1f}cm < {stop_m*100:.0f}cm，强制防撞刹停"
            lin, ang = 0.0, 0.0
        elif self.mode == "MANUAL":
            fsm_state = "MANUAL"
            if (now - self.last_manual_ts) < 1.5:
                lin, ang = self.manual_linear, self.manual_angular
                reason = f"手动遥控 v={lin:.2f}m/s, w={ang:.2f}rad/s"
            else:
                lin, ang = 0.0, 0.0
                reason = "手动待命（安全超时归零）"
        else:
            # AUTO mode FSM
            det_fresh = (now - self.last_det_ts) < 2.0
            has_red = bool(self.detections.get("has_red_light")) if det_fresh else False
            has_stop = bool(self.detections.get("has_stop_sign")) if det_fresh else False
            if has_red or has_stop:
                fsm_state = "WAIT_LIGHT"
                reason = "视觉检测到红灯/停车标志，等待通行"
                lin, ang = 0.0, 0.0
            elif front_m is not None and front_m < avoid_m:
                fsm_state = "OBSTACLE_AVOID"
                turn_dir = 1.0 if self.left_clear_m >= self.right_clear_m else -1.0
                lin = round(float(self.params["base_speed"]) * 0.45, 3)
                ang = round(0.65 * turn_dir, 3)
                side = "左侧" if turn_dir > 0 else "右侧"
                reason = f"前方 {front_m*100:.0f}cm 有障碍，减速向{side}绕行"
            else:
                fsm_state = "CRUISE"
                lane_fresh = (now - self.last_lane_ts) < 2.0
                err = float(self.lane_info.get("offset_norm", 0.0)) if lane_fresh else 0.0
                d_err = err - self.prev_err
                self.prev_err = err
                ang = float(np.clip(-(self.params["kp"] * err + self.params["kd"] * d_err), -1.2, 1.2))
                lin = float(self.params["base_speed"])
                reason = f"视觉 PID 巡线中 (偏移 {err:+.2f})" if lane_fresh else "巡航保持（等待车道线）"

        # Publish /cmd_vel
        tw = Twist()
        tw.linear.x = float(lin)
        tw.angular.z = float(ang)
        self.pub_cmd.publish(tw)

        # Encode & send UART frame
        frame = pack_control_frame(lin, ang, auto_mode=(self.mode == "AUTO"),
                                   estop=self.estop, lidar_brake=lidar_brake)
        self.uart.send(frame)
        frame_hex = to_hex(frame)

        u_msg = String(); u_msg.data = frame_hex; self.pub_uart_tx.publish(u_msg)
        st = {
            "fsm_state": fsm_state,
            "mode": self.mode,
            "estop": self.estop,
            "lidar_brake": lidar_brake,
            "reason": reason,
            "linear_m_s": round(lin, 3),
            "angular_rad_s": round(ang, 3),
            "front_min_cm": round(front_m * 100.0, 1) if front_m is not None else None,
            "stop_dist_cm": round(stop_m * 100.0, 1),
            "uart_mode": "MOCK" if self.uart.mock else self.uart.port,
            "uart_hex": frame_hex,
            "params": self.params,
        }
        s_msg = String(); s_msg.data = json.dumps(st); self.pub_state.publish(s_msg)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--uart-port", default="/dev/ttyTHS1")
    p.add_argument("--real-uart", action="store_true", help="Send frames to real UART device instead of mock")
    args = p.parse_args()
    rclpy.init()
    node = AutonomyNode(args.uart_port, uart_mock=not args.real_uart)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.uart.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
