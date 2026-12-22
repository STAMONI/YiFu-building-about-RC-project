"""VoxGuard Stable 2D Fusion Mapping Launch (Zero /dev/ttyACM0 conflict).

Chain:
  LD06 (/scan_raw) -> scan_bracket_filter_node.py (/scan) -> scan_adapter.py (/scan_slam)
  :18080 server.py -> /imu/data (50 Hz, frame_id=imu_link)
  rf2o_laser_odometry (/scan_slam -> /odom_rf2o, publish_tf=False)
  ekf_filter_node (/odom_rf2o + /imu/data -> /odometry/filtered + TF odom->base_link)
  async_slam_toolbox_node (/scan_slam -> /map + TF map->odom)

Static TF (real vehicle geometry):
  base_link -> laser_frame : x=-0.10, y=0.0, z=0.14
  base_link -> imu_link    : x= 0.00, y=0.0, z=0.05
  base_link -> camera_link : x= 0.12, y=0.0, z=0.10
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _make_static_tf(name: str, parent: str, child: str, x: float, y: float, z: float,
                    roll: float = 0.0, pitch: float = 0.0, yaw: float = 0.0) -> Node:
    return Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name=f"static_tf_{name}",
        arguments=[
            "--x", str(x),
            "--y", str(y),
            "--z", str(z),
            "--roll", str(roll),
            "--pitch", str(pitch),
            "--yaw", str(yaw),
            "--frame-id", parent,
            "--child-frame-id", child,
        ],
    )


def generate_launch_description():
    ws_root = "/home/nvidia/jetson_robot_ws"
    vox_root = "/home/nvidia/VoxGuard"
    pkg_share = get_package_share_directory("robot_fusion_bringup")
    ekf_cfg = os.path.join(pkg_share, "config", "ekf_fusion.yaml")
    slam_cfg = os.path.join(pkg_share, "config", "slam_toolbox_fusion.yaml")

    ld06_port_arg = DeclareLaunchArgument(
        "ld06_port",
        default_value="/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0",
        description="LD06 LiDAR serial device path",
    )
    launch_bracket_filter_arg = DeclareLaunchArgument(
        "launch_bracket_filter",
        default_value="true",
        description="Whether to launch scan_bracket_filter_node.py (false if already running)",
    )

    ld06_port = LaunchConfiguration("ld06_port")
    launch_bracket_filter = LaunchConfiguration("launch_bracket_filter")

    # 1. Static TF tree aligned with real vehicle installation (base_link -> laser_frame x = -0.10 m)
    tf_nodes = [
        _make_static_tf("laser", "base_link", "laser_frame", x=-0.10, y=0.00, z=0.14),
        _make_static_tf("imu", "base_link", "imu_link", x=0.00, y=0.00, z=0.05),
        _make_static_tf("camera", "base_link", "camera_link", x=0.12, y=0.00, z=0.10),
    ]

    # 2. LD06 LiDAR -> /scan_raw (remapped from scan)
    ld06_proc = ExecuteProcess(
        cmd=[
            "python3", f"{ws_root}/sensors/ld06/scripts/ros_scan_node.py",
            "--port", ld06_port,
            "--ros-args",
            "-r", "scan:=/scan_raw",
            "-p", "frame_id:=laser_frame",
            "-p", "min_range:=0.26",
            "-p", "max_range:=3.8",
        ],
        output="screen",
    )

    # 3. CSI bracket filter (/scan_raw -> /scan)
    bracket_filter_proc = ExecuteProcess(
        cmd=[
            "python3", f"{vox_root}/perception/lidar_filter/nodes/scan_bracket_filter_node.py",
        ],
        output="screen",
        condition=IfCondition(launch_bracket_filter),
    )

    # 4. Scan adapter (/scan CW 450 rays -> /scan_slam CCW 449 rays)
    scan_adapter_proc = ExecuteProcess(
        cmd=["python3", f"{ws_root}/slam_mapping/scripts/scan_adapter.py"],
        output="screen",
    )

    # 5. Laser Odometry (rf2o) -> /odom_rf2o (publish_tf=False, EKF owns odom->base_link)
    rf2o_node = Node(
        package="rf2o_laser_odometry",
        executable="rf2o_laser_odometry_node",
        name="rf2o_laser_odometry",
        output="screen",
        parameters=[{
            "laser_scan_topic": "/scan_slam",
            "odom_topic": "/odom_rf2o",
            "publish_tf": False,
            "base_frame_id": "base_link",
            "odom_frame_id": "odom",
            "init_pose_from_topic": "",
            "freq": 10.0,
        }],
    )

    # 6. EKF Fusion -> /odometry/filtered + ONLY odom->base_link TF publisher
    #    Reuses :18080 server.py /imu/data (50 Hz, frame_id=imu_link) with zero /dev/ttyACM0 conflict.
    ekf_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[ekf_cfg],
    )

    # 7. SLAM Toolbox -> /map + ONLY map->odom TF publisher
    slam_node = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        output="screen",
        parameters=[slam_cfg],
    )

    return LaunchDescription([
        ld06_port_arg,
        launch_bracket_filter_arg,
        *tf_nodes,
        bracket_filter_proc,
        scan_adapter_proc,
        ld06_proc,
        TimerAction(period=2.0, actions=[rf2o_node, ekf_node]),
        TimerAction(period=4.0, actions=[slam_node]),
    ])
