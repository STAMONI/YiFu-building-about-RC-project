#!/usr/bin/env python3
"""Publish an archived LD06 capture in an isolated offline acceptance test."""
from pathlib import Path
import sys
from time import sleep

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'sensors/ld06/scripts'))
from ld06_parser import Parser, Revolutions
from ros_scan_node import scan_message


def main():
    parser, revolutions = Parser(), Revolutions()
    rclpy.init()
    node = Node('archived_ld06')
    publisher = node.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
    try:
        with Path(sys.argv[1]).open('rb') as capture:
            while data := capture.read(4096):
                for packet in parser.feed(data):
                    for scan in revolutions.feed(packet):
                        publisher.publish(scan_message(scan, 'base_laser', node.get_clock().now().to_msg()))
                        sleep(scan.period_s)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
