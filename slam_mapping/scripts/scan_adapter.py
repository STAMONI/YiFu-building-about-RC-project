#!/usr/bin/env python3
"""Convert the known clockwise LD06 layout to RF2O's centered, CCW geometry."""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanAdapter(Node):
    def __init__(self):
        super().__init__('ld06_scan_adapter')
        self.output = self.create_publisher(LaserScan, '/scan_slam', 5)
        self.create_subscription(LaserScan, '/scan', self.convert, qos_profile_sensor_data)

    def convert(self, msg):
        count = len(msg.ranges)
        if (count != 450 or abs(msg.angle_min) > 1e-6
                or not math.isclose(msg.angle_increment, -math.tau / count, abs_tol=1e-6)):
            self.get_logger().error('Unexpected LD06 scan geometry', throttle_duration_sec=5)
            return
        indices = [(-angle) % count for angle in range(-224, 225)]
        ranges = [msg.ranges[index] for index in indices]
        if sum(msg.range_min <= value <= msg.range_max for value in ranges) < 30:
            self.get_logger().warning('Too few valid rays for scan matching', throttle_duration_sec=5)
            return
        if len(msg.intensities) == count:
            msg.intensities = [msg.intensities[index] for index in indices]
        msg.ranges = ranges
        msg.angle_increment = math.tau / count
        msg.angle_min = -224 * msg.angle_increment
        msg.angle_max = 224 * msg.angle_increment
        # Reordered rays represent one rigid scan. No per-ray deskew is available.
        msg.time_increment = 0.0
        self.output.publish(msg)


def main():
    rclpy.init()
    node = ScanAdapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
