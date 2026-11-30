#!/usr/bin/env python3
"""Check live ROS 2 camera geometry and host-stamp alignment."""
import argparse
from bisect import bisect_left
from collections import defaultdict
from statistics import median
from time import monotonic

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2


def stamp(message):
    return message.header.stamp.sec + message.header.stamp.nanosec * 1e-9


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--rgb', default='/camera/color/image_raw')
    parser.add_argument('--depth', default='/camera/depth/image_raw')
    parser.add_argument('--rgb-info', default='/camera/color/camera_info')
    parser.add_argument('--depth-info', default='/camera/depth/camera_info')
    parser.add_argument('--cloud', default='/camera/depth/points')
    parser.add_argument('--seconds', type=float, default=8)
    parser.add_argument('--registered', action='store_true')
    args = parser.parse_args()
    rclpy.init()
    node = Node('indoor_camera_check')
    stats, last, nonzero_frames = defaultdict(list), {}, defaultdict(int)

    def record(name, msg):
        stats[name].append(stamp(msg))
        last[name] = msg
        if name == 'depth' and msg.encoding in ('16UC1', '32FC1'):
            fmt = 'u2' if msg.encoding == '16UC1' else 'f4'
            dtype = np.dtype(('>' if msg.is_bigendian else '<') + fmt)
            depth = np.ndarray((msg.height, msg.width), dtype, buffer=msg.data,
                               strides=(msg.step, dtype.itemsize))
            nonzero_frames[name] += bool(np.any(np.isfinite(depth) & (depth > 0)))

    streams = [('rgb', Image, args.rgb), ('depth', Image, args.depth),
               ('rgb_info', CameraInfo, args.rgb_info), ('depth_info', CameraInfo, args.depth_info),
               ('cloud', PointCloud2, args.cloud)]
    for name, kind, topic in streams:
        node.create_subscription(kind, topic, lambda msg, key=name: record(key, msg),
                                 qos_profile_sensor_data)
    end = monotonic() + args.seconds
    try:
        while monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.15)
        for name, _, topic in streams:
            times = stats[name]
            recent = last.get(name)
            gaps = [b - a for a, b in zip(times, times[1:])]
            rate = (len(times) - 1) / (times[-1] - times[0]) if gaps and times[-1] > times[0] else 0
            print(f'{topic}: {len(times)} samples; {rate:.2f} Hz; max gap {max(gaps, default=0):.3f}s')
            if recent is not None:
                print(f'  {recent.header.frame_id}, {recent.width}x{recent.height}, '
                      f'{getattr(recent, "encoding", "")}')
            if isinstance(recent, CameraInfo):
                print(f'  K={list(recent.k)}, D={list(recent.d)}')
        print(f'Positive depth: {nonzero_frames["depth"]}/{len(stats["depth"])} frames')
        rgb_times = sorted(stats['rgb'])
        differences = []
        if rgb_times:
            for value in stats['depth']:
                index = bisect_left(rgb_times, value)
                differences.append(min(abs(value - other) for other in
                                       rgb_times[max(0, index - 1):index + 1]))
        paired = sum(delta <= 0.030 for delta in differences) / max(1, len(differences))
        if differences:
            print(f'Nearest RGB/depth stamps: median {median(differences)*1000:.1f} ms; '
                  f'within 30 ms {paired:.1%}')
        if not all(len(stats[name]) >= 5 for name in ('rgb', 'depth', 'rgb_info')):
            return 1
        rgb, depth, info = (last[name] for name in ('rgb', 'depth', 'rgb_info'))
        valid = (nonzero_frames['depth'] >= 5 and all(info.k[index] > 0 for index in (0, 4))
                 and rgb.width == info.width and rgb.height == info.height
                 and rgb.header.frame_id == info.header.frame_id)
        if args.registered:
            valid &= ((rgb.width, rgb.height, rgb.header.frame_id)
                      == (depth.width, depth.height, depth.header.frame_id) and paired >= 0.9)
        else:
            depth_info = last.get('depth_info')
            valid &= bool(depth_info and depth_info.k[0] > 0 and depth_info.k[4] > 0
                          and (depth.width, depth.height, depth.header.frame_id)
                          == (depth_info.width, depth_info.height, depth_info.header.frame_id)
                          and stats['cloud'])
        return 0 if valid else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
