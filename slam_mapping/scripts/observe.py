#!/usr/bin/env python3
"""Sample DDS data with publisher identity and report scan/TF health."""
import argparse
from collections import defaultdict
import math
from statistics import median
import subprocess
from time import monotonic

from ament_index_python.packages import get_package_prefix
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from nav_msgs.msg import MapMetaData, OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan

LATCHED = QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Observer(Node):
    def __init__(self, mode, base, laser):
        super().__init__('indoor_slam_observer')
        self.scans = []
        self.odom = []
        self.edges = defaultdict(set)
        self.parents = defaultdict(set)
        self.maps = []
        self.metadata = 0
        self.create_subscription(LaserScan, '/scan', self.scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.odom.append, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, '/map', self.map, LATCHED)
        self.create_subscription(MapMetaData, '/map_metadata', self.on_metadata, LATCHED)
        self.mode, self.base, self.laser = mode, base, laser

    def scan(self, msg):
        if len(self.scans) >= 10000:
            return
        stamp = Time.from_msg(msg.header.stamp).nanoseconds / 1e9
        delay = self.get_clock().now().nanoseconds / 1e9 - stamp
        values = [v for v in msg.ranges if math.isfinite(v) and msg.range_min <= v <= msg.range_max]
        self.scans.append((stamp, delay, len(values), min(values, default=math.nan),
                           max(values, default=math.nan), msg.header.frame_id, msg.angle_min,
                           msg.angle_max, msg.angle_increment, msg.range_min, msg.range_max))

    def record_tf(self, output):
        for row in output.splitlines():
            parent, child, channel, gid = row.split('\t')
            self.edges[parent, child].add((gid, channel))
            self.parents[child].add(parent)

    def map(self, msg):
        self.maps.append((msg.info.width, msg.info.height, hash(bytes(memoryview(msg.data)))))

    def on_metadata(self, _):
        self.metadata += 1

    def report(self):
        if self.mode == 'mount-free':
            valid = self.laser not in self.parents and self.base not in self.parents
            print(f'Handheld mount frames available: {valid}')
            return valid
        if self.mode == 'mount':
            required = (self.base, self.laser)
            valid = (len(self.edges.get(required, ())) == 1
                     and any(channel == '/tf_static' for _, channel in self.edges[required])
                     and len(self.parents[self.laser]) == 1)
            print(f'Mount TF {required}: {valid}')
            return valid
        if self.mode == 'guard':
            blocked = [('map', 'odom'), ('rgbd_map', 'rgbd_odom'), ('rgbd_odom', 'camera_link')]
            if self.base == 'rf2o':
                blocked.append(('odom', 'base_link'))
            active = [edge for edge in blocked if edge in self.edges]
            publishers = {topic: self.count_publishers(topic) for topic in
                          ('/scan', '/scan_slam', '/odom', '/map', '/map_metadata',
                           '/camera/color/image_raw', '/camera/depth/image_raw',
                           '/camera/color/camera_info', '/rgbd/odom', '/rgbd/map')}
            owned = ['/scan_slam', '/map', '/map_metadata', '/rgbd/odom', '/rgbd/map']
            if self.base == 'rf2o':
                owned.append('/odom')
            if self.laser == 'driver':
                owned.append('/scan')
            elif self.laser == 'camera':
                owned = ['/camera/color/image_raw', '/camera/depth/image_raw', '/camera/color/camera_info']
                active = [edge for edge in self.edges if edge[0] == 'camera_link']
            if self.laser == 'existing' and publishers['/scan'] != 1:
                print('Expected exactly one existing /scan publisher')
                return False
            if self.laser == 'rgbd' and 'camera_link' in self.parents:
                print('camera_link already has a TF parent')
                return False
            active_topics = [topic for topic in owned if publishers[topic]]
            print(f'Publishers: {publishers}; blocking TF: {active}; blocking topics: {active_topics}')
            return not (active or active_topics)
        print(f'/scan publishers={self.count_publishers("/scan")}, samples={len(self.scans)}')
        valid = False
        if len(self.scans) > 1:
            stamps, delay, count, lo, hi, frames, amin, amax, increment, rmin, rmax = zip(*self.scans)
            periods = [b - a for a, b in zip(stamps, stamps[1:])]
            valid = min(periods) > 0 and min(count) > 0 and len(set(frames)) == 1
            hz = (len(stamps) - 1) / (stamps[-1] - stamps[0]) if stamps[-1] > stamps[0] else 0
            print(f'{hz:.2f} Hz, max gap {max(periods):.3f}s, median stamp age {median(delay):.3f}s')
            print(f'frame={frames[-1]}, angle={amin[-1]:.5f} to {amax[-1]:.5f}, step={increment[-1]:.5f}')
            print(f'reported range={rmin[-1]:.2f} to {rmax[-1]:.2f}m, median valid rays={median(count)}, '
                  f'observed min/max={min(lo):.3f}/{max(hi):.3f}m')
        print(f'/odom samples={len(self.odom)}, /map samples={len(self.maps)}, '
              f'unique grids={len(set(self.maps))}, /map_metadata samples={self.metadata}')
        if len(self.odom) >= 2:
            odom_span = (Time.from_msg(self.odom[-1].header.stamp)
                         - Time.from_msg(self.odom[0].header.stamp)).nanoseconds / 1e9
            if odom_span > 0:
                print(f'/odom rate={(len(self.odom) - 1) / odom_span:.2f} Hz')
        if self.odom:
            positions = [m.pose.pose.position for m in self.odom]
            distance = sum(math.hypot(b.x - a.x, b.y - a.y)
                           for a, b in zip(positions, positions[1:]))
            displacement = math.hypot(positions[-1].x - positions[0].x,
                                      positions[-1].y - positions[0].y)
            print(f'odom endpoint x={positions[-1].x:.3f}m y={positions[-1].y:.3f}m, '
                  f'path={distance:.3f}m, net displacement={displacement:.3f}m')
        for edge, publishers in sorted(self.edges.items()):
            print(f'{edge[0]} -> {edge[1]}: {sorted(publishers)}')
        conflicts = any(len(group) > 1 for group in (*self.edges.values(), *self.parents.values()))
        if self.mode == 'scan':
            return valid and self.count_publishers('/scan') == 1
        required = [('odom', self.base), (self.base, self.laser)]
        if self.mode == 'slam':
            required.append(('map', 'odom'))
        good_odom = all(
            math.isfinite(v) for odom in self.odom
            for v in (odom.pose.pose.position.x, odom.pose.pose.position.y,
                      odom.pose.pose.orientation.z, odom.pose.pose.orientation.w))
        return (valid and good_odom and not conflicts and self.count_publishers('/scan') == 1
                and all(edge in self.edges for edge in required)
                and bool(self.odom) and (self.mode != 'slam' or bool(self.maps and self.metadata)))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('mode', choices=['scan', 'odom', 'slam', 'guard', 'mount', 'mount-free'])
    parser.add_argument('--seconds', type=float, default=8)
    parser.add_argument('--base', default='base_link')
    parser.add_argument('--laser', default='base_laser')
    args = parser.parse_args()
    rclpy.init()
    node = Observer(args.mode, args.base, args.laser)
    end = monotonic() + args.seconds
    prefix = Path(get_package_prefix('indoor_tf_audit'))
    sampler = prefix / 'lib/indoor_tf_audit/sample_tf'
    with subprocess.Popen([str(sampler), str(args.seconds)], stdout=subprocess.PIPE, text=True) as process:
        try:
            while monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.15)
            output, _ = process.communicate(timeout=4)
            if process.returncode:
                return 2
            node.record_tf(output)
            return 0 if node.report() else 1
        finally:
            if process.poll() is None:
                process.terminate()
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
