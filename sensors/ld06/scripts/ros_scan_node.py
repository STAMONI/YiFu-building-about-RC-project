"""Publish LD06 serial scans as ROS 2 LaserScan using the verified parser."""
from math import inf, tau
from time import monotonic

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from ld06_parser import Parser, RANGE_MAX_M, RANGE_MIN_M, Revolutions
from serial_test import PORT, SerialInput

BINS = 450


def scan_message(scan, frame_id, stamp):
    msg = LaserScan()
    msg.header.frame_id = frame_id
    msg.header.stamp = stamp
    # Device angles increase clockwise. Keep rays in their acquisition order.
    msg.angle_min = 0.0
    msg.angle_increment = -tau / BINS
    msg.angle_max = (BINS - 1) * msg.angle_increment
    msg.scan_time = scan.period_s
    msg.time_increment = scan.period_s / BINS
    msg.range_min = RANGE_MIN_M
    msg.range_max = RANGE_MAX_M
    distances, strengths = [inf] * BINS, [0.0] * BINS
    step = 360 / BINS
    for point in scan.points:
        slot = int(point.angle_deg / step + 0.5)
        if slot >= BINS or not point.valid:
            continue
        distance = point.distance_mm * 0.001
        if distance < distances[slot]:
            distances[slot] = distance
            strengths[slot] = float(point.confidence)
    msg.ranges, msg.intensities = distances, strengths
    return msg


class Driver(Node):
    def __init__(self, port):
        super().__init__("ld06_serial")
        self.port = port
        self.parser = Parser()
        self.revolutions = Revolutions()
        self.frame_id = self.declare_parameter("frame_id", "base_laser").value
        self.pub = self.create_publisher(LaserScan, "scan", qos_profile_sensor_data)
        self.problem = None
        self.last_scan = monotonic()
        self.create_timer(0.005, self.poll)
        self.get_logger().info(f"只读串口 {port.port}，发布 /scan，坐标系 {self.frame_id}")

    def poll(self):
        try:
            received = monotonic()
            for _ in range(8):
                chunk = self.port.read(0)
                if not chunk:
                    break
                for packet in self.parser.feed(chunk):
                    for scan in self.revolutions.feed(packet, received):
                        now = self.get_clock().now()
                        elapsed = max(0.0, monotonic() - scan.first_receipt)
                        stamp = (now - Duration(seconds=elapsed)).to_msg()
                        self.pub.publish(scan_message(scan, self.frame_id, stamp))
                        self.last_scan = monotonic()
            if monotonic() - self.last_scan > 3:
                self.get_logger().warning("过去 3 秒没有完整扫描")
                self.last_scan = monotonic()
        except OSError as error:
            self.problem = error
            raise


def main():
    import argparse
    from rclpy.utilities import remove_ros_args
    args = argparse.ArgumentParser(description="LD06 实时 LaserScan 节点")
    args.add_argument("--port", default=PORT)
    options = args.parse_args(remove_ros_args()[1:])
    rclpy.init()
    try:
        with SerialInput(options.port) as port:
            driver = Driver(port)
            try:
                rclpy.spin(driver)
            finally:
                driver.destroy_node()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except OSError as error:
        args.exit(1, f"串口读取失败：{error}\n")
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
