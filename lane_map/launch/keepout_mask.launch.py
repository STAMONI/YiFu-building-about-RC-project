#!/usr/bin/env python3
"""
Standalone ROS 2 launch file for VoxGuard dual-map separation:
  - keepout_mask_server        (nav2_map_server/map_server) -> /keepout_filter_mask
  - costmap_filter_info_server (nav2_map_server/costmap_filter_info_server) -> /costmap_filter_info
  - [optional] lane_markings_vis_server -> /lane_markings_vis (enable_vis_map:=true)
  - keepout_lifecycle_manager  (nav2_lifecycle_manager/lifecycle_manager)

Non-intrusive: uses dedicated node names and topics so it never conflicts with
the existing SLAM /map or AMCL /map_server in /home/nvidia/jetson_robot_ws.

Usage:
  ros2 launch ~/VoxGuard/lane_map/launch/keepout_mask.launch.py
  ros2 launch ~/VoxGuard/lane_map/launch/keepout_mask.launch.py enable_vis_map:=true
"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _build_nodes(context, *args, **kwargs):
    mask_yaml = LaunchConfiguration("mask_yaml").perform(context)
    vis_yaml = LaunchConfiguration("vis_yaml").perform(context)
    frame_id = LaunchConfiguration("frame_id").perform(context)
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).lower() == "true"
    enable_vis_map = LaunchConfiguration("enable_vis_map").perform(context).lower() == "true"

    nodes = [
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="keepout_mask_server",
            output="screen",
            emulate_tty=True,
            parameters=[
                {
                    "use_sim_time": use_sim_time,
                    "yaml_filename": mask_yaml,
                    "topic_name": "/keepout_filter_mask",
                    "frame_id": frame_id,
                }
            ],
        ),
        Node(
            package="nav2_map_server",
            executable="costmap_filter_info_server",
            name="costmap_filter_info_server",
            output="screen",
            emulate_tty=True,
            parameters=[
                {
                    "use_sim_time": use_sim_time,
                    "type": 0,  # 0 = Keepout Filter
                    "filter_info_topic": "/costmap_filter_info",
                    "mask_topic": "/keepout_filter_mask",
                    "base": 0.0,
                    "multiplier": 1.0,
                }
            ],
        ),
    ]

    managed_nodes = [
        "keepout_mask_server",
        "costmap_filter_info_server",
    ]

    if enable_vis_map:
        nodes.append(
            Node(
                package="nav2_map_server",
                executable="map_server",
                name="lane_markings_vis_server",
                output="screen",
                emulate_tty=True,
                parameters=[
                    {
                        "use_sim_time": use_sim_time,
                        "yaml_filename": vis_yaml,
                        "topic_name": "/lane_markings_vis",
                        "frame_id": frame_id,
                    }
                ],
            )
        )
        managed_nodes.append("lane_markings_vis_server")

    nodes.append(
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="keepout_lifecycle_manager",
            output="screen",
            emulate_tty=True,
            parameters=[
                {
                    "use_sim_time": use_sim_time,
                    "autostart": True,
                    "bond_timeout": 4.0,
                    "node_names": managed_nodes,
                }
            ],
        )
    )

    return nodes


def generate_launch_description():
    lane_map_dir = Path(__file__).resolve().parent.parent
    default_mask_yaml = str(lane_map_dir / "maps" / "lane_keepout_mask.yaml")
    default_vis_yaml = str(lane_map_dir / "maps" / "lane_markings_vis.yaml")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "mask_yaml",
                default_value=default_mask_yaml,
                description="Path to keepout mask YAML file",
            ),
            DeclareLaunchArgument(
                "vis_yaml",
                default_value=default_vis_yaml,
                description="Path to lane markings visualization YAML file",
            ),
            DeclareLaunchArgument(
                "frame_id",
                default_value="map",
                description="TF frame ID for published mask (must match real localization /map)",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use simulation clock if true",
            ),
            DeclareLaunchArgument(
                "enable_vis_map",
                default_value="false",
                description="Also publish /lane_markings_vis for Foxglove visual alignment",
            ),
            OpaqueFunction(function=_build_nodes),
        ]
    )
