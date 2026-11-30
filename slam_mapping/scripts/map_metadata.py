#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import MapMetaData, OccupancyGrid
from observe import LATCHED


def main():
    rclpy.init()
    node = Node('indoor_map_metadata')
    publisher = node.create_publisher(MapMetaData, '/map_metadata', LATCHED)
    subscription = node.create_subscription(
        OccupancyGrid, '/map', lambda grid: publisher.publish(grid.info), LATCHED)
    try:
        while rclpy.ok():
            # Some SLAM versions provide this topic themselves.
            if node.count_publishers('/map_metadata') > 1:
                break
            rclpy.spin_once(node, timeout_sec=0.5)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
