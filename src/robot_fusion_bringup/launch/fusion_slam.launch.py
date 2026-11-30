"""Phase 3: Full Encoderless Fusion Localization & Mapping (2D LiDAR + RGB-D + C63A IMU + EKF + SLAM Toolbox + Foxglove)."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("robot_fusion_bringup")
    ekf_cfg = os.path.join(pkg_share, "config", "ekf_fusion.yaml")
    slam_cfg = os.path.join(pkg_share, "config", "slam_toolbox_fusion.yaml")

    # 1. Sensors + Static TF (LD06 /scan, Astra Pro RGB-D, C63A /imu/data)
    sensors_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, "launch", "sensors_and_tf.launch.py")
        )
    )

    # 2. Laser Odometry (rf2o) -> /odom_rf2o (publish_tf=False, EKF owns odom->base_link)
    rf2o_node = Node(
        package="rf2o_laser_odometry",
        executable="rf2o_laser_odometry_node",
        name="rf2o_laser_odometry",
        output="screen",
        parameters=[{
            "laser_scan_topic": "/scan",
            "odom_topic": "/odom_rf2o",
            "publish_tf": False,
            "base_frame_id": "base_link",
            "odom_frame_id": "odom",
            "init_pose_from_topic": "",
            "freq": 10.0,
        }],
    )

    # 3. Visual Odometry (rtabmap_odom / rgbd_odometry) -> /odom_rgbd (publish_tf=False, Jetson-light)
    rgbd_odom_node = Node(
        package="rtabmap_odom",
        executable="rgbd_odometry",
        name="rgbd_odometry",
        output="screen",
        parameters=[{
            "frame_id": "base_link",
            "odom_frame_id": "odom",
            "publish_tf": False,
            "approx_sync": True,
            "approx_sync_max_interval": 0.08,
            "queue_size": 10,
            "Odom/Strategy": "0",
            "Vis/MaxFeatures": "400",
            "OdomF2M/MaxSize": "1000",
            "Odom/ResetCountdown": "1",
        }],
        remappings=[
            ("rgb/image", "/camera/color/image_raw"),
            ("depth/image", "/camera/depth/image_raw"),
            ("rgb/camera_info", "/camera/color/camera_info"),
            ("odom", "/odom_rgbd"),
        ],
    )

    # 4. EKF Fusion (robot_localization) -> /odometry/filtered + odom->base_link TF
    ekf_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[ekf_cfg],
    )

    # 5. SLAM Toolbox (async online) -> /map + map->odom TF
    slam_node = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        output="screen",
        parameters=[slam_cfg],
    )

    # 6. Foxglove Bridge (WebSocket port 8765)
    foxglove_node = Node(
        package="foxglove_bridge",
        executable="foxglove_bridge",
        name="foxglove_bridge",
        output="screen",
        parameters=[{
            "port": 8765,
            "address": "0.0.0.0",
            "send_buffer_limit": 10000000,
        }],
    )

    return LaunchDescription([
        sensors_launch,
        TimerAction(period=2.5, actions=[rf2o_node, rgbd_odom_node, ekf_node]),
        TimerAction(period=4.5, actions=[slam_node, foxglove_node]),
    ])
