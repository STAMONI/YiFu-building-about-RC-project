#!/usr/bin/env python3
"""Publish a known planar trajectory in an isolated ROS domain and check RF2O."""
import math
import os
from time import monotonic

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

# Axis-aligned room with two asymmetric rectangular features.
SEGMENTS = np.array([
    [-3, -2, 4, -2], [4, -2, 4, 3], [4, 3, -3, 3], [-3, 3, -3, -2],
    [1.9, -2, 1.9, -0.8], [1.9, -0.8, 3, -0.8], [3, -0.8, 3, -2],
    [-3, 0.8, -1.4, 0.8], [-1.4, 0.8, -1.4, 1.5], [-1.4, 1.5, -3, 1.5],
])
STEP = math.tau / 450
ANGLES = -STEP * np.arange(450)
TARGET = (0.65, 0.23, 0.30)


def scan(node, fraction):
    x, y, yaw = (value * fraction for value in TARGET)
    ux, uy = np.cos(ANGLES + yaw), np.sin(ANGLES + yaw)
    ranges = np.full(450, np.inf)
    for ax, ay, bx, by in SEGMENTS:
        axis, cross, origin, other = (ux, uy, x, y) if ax == bx else (uy, ux, y, x)
        line, ends = (ax, (ay, by)) if ax == bx else (ay, (ax, bx))
        with np.errstate(divide='ignore', invalid='ignore'):
            distance = (line - origin) / axis
            hit = other + distance * cross
        valid = (distance > 0.02) & (hit >= min(ends)) & (hit <= max(ends))
        ranges[valid] = np.minimum(ranges[valid], distance[valid])
    msg = LaserScan()
    msg.header.frame_id = 'base_laser'
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.angle_min, msg.angle_max, msg.angle_increment = 0.0, float(ANGLES[-1]), -STEP
    msg.range_min, msg.range_max, msg.scan_time = 0.02, 12.0, 0.1
    msg.ranges = ranges.tolist()
    return msg


def main():
    if os.environ.get('ROS_DOMAIN_ID') != '92' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise SystemExit('Run this fixture with ROS_DOMAIN_ID=92 and ROS_LOCALHOST_ONLY=1')
    rclpy.init()
    node = Node('rf2o_motion_fixture')
    publisher = node.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
    estimates = []
    node.create_subscription(Odometry, '/odom', estimates.append, qos_profile_sensor_data)
    start = monotonic()
    motion_start = None

    def publish():
        nonlocal motion_start
        if motion_start is None and len(estimates) >= 5:
            motion_start = monotonic()
        elapsed = 0.0 if motion_start is None else monotonic() - motion_start
        publisher.publish(scan(node, min(1.0, elapsed / 7.0)))

    node.create_timer(0.1, publish)
    try:
        while monotonic() - start < 19.0:
            if motion_start is not None and monotonic() - motion_start >= 9.0:
                break
            rclpy.spin_once(node, timeout_sec=0.15)
        if motion_start is None:
            print('RF2O published no estimates')
            return 1
        pose = estimates[-1].pose.pose
        yaw = 2 * math.atan2(pose.orientation.z, pose.orientation.w)
        measured = (pose.position.x, pose.position.y, yaw)
        error = math.hypot(measured[0] - TARGET[0], measured[1] - TARGET[1])
        yaw_error = abs(math.remainder(yaw - TARGET[2], math.tau))
        print(f'Expected x,y,yaw={TARGET}; measured={tuple(round(x, 4) for x in measured)}')
        print(f'Odom samples={len(estimates)}; error={error:.4f} m, {yaw_error:.4f} rad')
        lateral = max(abs(message.twist.twist.linear.y) for message in estimates)
        print(f'Peak lateral body speed={lateral:.4f} m/s')
        stamps = [msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec for msg in estimates]
        advancing = all(older < newer for older, newer in zip(stamps, stamps[1:]))
        print(f'Odom stamps strictly increasing: {advancing}')
        passed = (len(estimates) >= 65 and error < 0.10 and yaw_error < 0.08
                  and lateral > 0.01 and advancing)
        return 0 if passed else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
