from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

ROOT = Path(__file__).resolve().parents[1]


def generate_launch_description():
    db_path = str(ROOT / "maps" / "rtabmap_fusion.db")
    cfg_path = str(ROOT / "config" / "rtabmap_fusion.yaml")
    return LaunchDescription([
        # 1. 激光扫描适配 (/scan -> /scan_slam)
        ExecuteProcess(cmd=[sys.executable, str(ROOT / "scripts/scan_adapter.py")], output="screen"),
        # 2. 静态 TF: base_link -> base_laser & base_link -> camera_link
        Node(package="tf2_ros", executable="static_transform_publisher",
             arguments=["--frame-id", "base_link", "--child-frame-id", "base_laser"]),
        Node(package="tf2_ros", executable="static_transform_publisher",
             arguments=["--x", "0.08", "--y", "0.0", "--z", "0.05",
                        "--frame-id", "base_link", "--child-frame-id", "camera_link"]),
        # 3. 激光里程计 (rf2o)
        Node(package="rf2o_laser_odometry", executable="rf2o_laser_odometry_node",
             parameters=[{
                 "laser_scan_topic": "/scan_slam",
                 "odom_topic": "/odom",
                 "init_pose_from_topic": "",
                 "freq": 20.0,
                 "base_frame_id": "base_link",
                 "publish_tf": True,
             }]),
        # 4. Astra Pro RGB-D 深度相机驱动
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(ROOT / "launch/camera.launch.py")),
            launch_arguments={
                "enable_point_cloud": "false",
                "enable_colored_point_cloud": "false",
                "depth_registration": "true",
                "color_width": "640",
                "color_height": "480",
                "color_fps": "15",
                "depth_width": "640",
                "depth_height": "480",
                "depth_fps": "15",
            }.items(),
        ),
        # 5. RTAB-Map RGB-D + 2D LiDAR 联合融合建图节点
        Node(
            package="rtabmap_slam",
            executable="rtabmap",
            name="rtabmap",
            output="screen",
            arguments=["-d"],  # 每次新建干净地图数据库
            parameters=[cfg_path, {"database_path": db_path}],
            remappings=[
                ("rgb/image", "/camera/color/image_raw"),
                ("rgb/camera_info", "/camera/color/camera_info"),
                ("depth/image", "/camera/depth/image_raw"),
                ("scan", "/scan_slam"),
                ("odom", "/odom"),
                ("grid_map", "/map"),
            ],
        ),
    ])
