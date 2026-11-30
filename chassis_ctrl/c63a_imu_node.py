#!/usr/bin/env python3
"""ROS 2 lightweight Wheeltec C63A IMU node (/imu/data + /c63a/status).
Auto-prefers 100Hz v2 IMU frames (A5 5A 02 24), falls back to 20Hz v1 Status IMU (A5 5A 01 28).
Ignores invalid wheel encoder /odom completely.
"""
import argparse
import json
import os
import select
import sys
import termios
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from c63a_protocol import parse_stream


def open_serial_raw(port: str, baud: int = 115200) -> int:
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0
    attrs[1] = 0
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    attrs[3] = 0
    spd = {115200: termios.B115200, 230400: termios.B230400, 921600: termios.B921600}.get(baud, termios.B115200)
    attrs[4] = spd
    attrs[5] = spd
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    termios.tcflush(fd, termios.TCIFLUSH)
    return fd


def run_ros2(args):
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Imu
    from std_msgs.msg import String

    rclpy.init()
    node = Node("c63a_imu_node")
    pub_imu = node.create_publisher(Imu, "/imu/data", 50)
    pub_status = node.create_publisher(String, "/c63a/status", 10)

    fd = None
    buf = bytearray()
    last_seq7 = None
    drops = 0
    imu_cnt = 0
    t_win = time.monotonic()
    imu_hz = 0.0
    last_v2_ts = 0.0

    node.get_logger().info(f"C63A IMU node starting on {args.port} @ {args.baud} (frame_id={args.frame_id})")
    try:
        while rclpy.ok():
            if fd is None:
                if os.path.exists(args.port):
                    try:
                        fd = open_serial_raw(args.port, args.baud)
                        node.get_logger().info(f"Connected to C63A on {args.port}")
                    except Exception as e:
                        node.get_logger().warn(f"Open {args.port} failed: {e}")
                        time.sleep(1.0)
                        continue
                else:
                    time.sleep(1.0)
                    continue

            try:
                r, _, _ = select.select([fd], [], [], 0.02)
                if not r:
                    rclpy.spin_once(node, timeout_sec=0.0)
                    continue
                try:
                    chunk = os.read(fd, 512)
                except BlockingIOError:
                    continue
                if not chunk:
                    os.close(fd)
                    fd = None
                    continue
                buf.extend(chunk)
                events, buf = parse_stream(buf)
                now_stamp = node.get_clock().now().to_msg()
                for kind, data in events:
                    gyro_v, acc_v = None, None
                    if kind == "imu" and data["valid"] == 1:
                        last_v2_ts = time.monotonic()
                        if last_seq7 is not None:
                            ds = (data["seq7"] - last_seq7) & 0xFF
                            if ds > 1:
                                drops += (ds - 1)
                        last_seq7 = data["seq7"]
                        gyro_v, acc_v = data["gyro"], data["acc"]
                    elif kind == "status":
                        now_m = time.monotonic()
                        if (data["flags"] & 0x20) and (now_m - last_v2_ts > 0.5):
                            gyro_v, acc_v = data["gyro"], data["acc"]
                        if now_m - t_win >= 1.0:
                            imu_hz = round(imu_cnt / (now_m - t_win), 1)
                            imu_cnt = 0
                            t_win = now_m
                        st_msg = String()
                        data["imu_hz"] = imu_hz
                        data["imu_drops"] = drops
                        st_msg.data = json.dumps(data)
                        pub_status.publish(st_msg)

                    if gyro_v is not None:
                        imu_cnt += 1
                        msg = Imu()
                        msg.header.stamp = now_stamp
                        msg.header.frame_id = args.frame_id
                        msg.orientation_covariance[0] = -1.0
                        msg.angular_velocity.x = float(gyro_v[0])
                        msg.angular_velocity.y = float(gyro_v[1])
                        msg.angular_velocity.z = float(gyro_v[2])
                        msg.angular_velocity_covariance = [0.002, 0.0, 0.0, 0.0, 0.002, 0.0, 0.0, 0.0, 0.002]
                        msg.linear_acceleration.x = float(acc_v[0])
                        msg.linear_acceleration.y = float(acc_v[1])
                        msg.linear_acceleration.z = float(acc_v[2])
                        msg.linear_acceleration_covariance = [0.04, 0.0, 0.0, 0.0, 0.04, 0.0, 0.0, 0.0, 0.04]
                        pub_imu.publish(msg)
            except OSError as e:
                node.get_logger().warn(f"Serial error: {e}, reconnecting...")
                try:
                    os.close(fd)
                except Exception:
                    pass
                fd = None
                time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        if fd is not None:
            os.close(fd)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    p = argparse.ArgumentParser(description="Wheeltec C63A IMU ROS 2 Node")
    p.add_argument("--port", default="/dev/ttyACM0")
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--frame-id", default="imu_link")
    args = p.parse_args()
    run_ros2(args)


if __name__ == "__main__":
    main()
