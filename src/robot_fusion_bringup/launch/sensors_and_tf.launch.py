"""Phase 2: Launch 3 sensors (LD06 /scan, Astra Pro RGB-D, C63A /imu/data) + Static TF tree."""
import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch_ros.actions import Node


def _make_static_tf(name: str, cfg: dict) -> Node:
    return Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name=f"static_tf_{name}",
        arguments=[
            "--x", str(cfg["x"]),
            "--y", str(cfg["y"]),
            "--z", str(cfg["z"]),
            "--roll", str(cfg["roll"]),
            "--pitch", str(cfg["pitch"]),
            "--yaw", str(cfg["yaw"]),
            "--frame-id", str(cfg["parent"]),
            "--child-frame-id", str(cfg["child"]),
        ],
    )


def generate_launch_description():
    ws_root = "/home/nvidia/jetson_robot_ws"
    pkg_share = get_package_share_directory("robot_fusion_bringup")
    tf_cfg = yaml.safe_load(open(os.path.join(pkg_share, "config", "static_tf.yaml"), encoding="utf-8"))["transforms"]

    # 1. Static TF tree: base_link -> laser_frame, camera_link, imu_link
    tf_nodes = [_make_static_tf(k, v) for k, v in tf_cfg.items()]

    # 2. LD06 2D LiDAR -> /scan (frame_id=laser_frame)
    ld06_proc = ExecuteProcess(
        cmd=[
            "python3", f"{ws_root}/sensors/ld06/scripts/ros_scan_node.py",
            "--port", "/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0",
            "--ros-args", "-p", "frame_id:=laser_frame",
        ],
        output="screen",
    )

    # 3. Orbbec Astra Pro RGB-D (depth_registration=true for aligned depth)
    astra_launch = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(get_package_share_directory("astra_camera"), "launch", "astra_pro.launch.xml")
        ),
        launch_arguments={
            "camera_name": "camera",
            "color_width": "640",
            "color_height": "480",
            "color_fps": "15",
            "depth_width": "640",
            "depth_height": "480",
            "depth_fps": "15",
            "depth_registration": "true",
            "enable_point_cloud": "false",
            "enable_colored_point_cloud": "false",
        }.items(),
    )

    # 4. Wheeltec C63A IMU -> /imu/data (ignores wheel odom)
    c63a_imu_proc = ExecuteProcess(
        cmd=[
            "python3", f"{ws_root}/chassis_ctrl/c63a_imu_node.py",
            "--port", "/dev/ttyACM0",
            "--baud", "115200",
            "--frame-id", "imu_link",
        ],
        output="screen",
    )

    return LaunchDescription(tf_nodes + [ld06_proc, astra_launch, c63a_imu_proc])
