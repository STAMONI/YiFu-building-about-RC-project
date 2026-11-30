import math
from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROOT = Path(__file__).resolve().parents[1]


def setup(context):
    mode = LaunchConfiguration('mode').perform(context)
    nodes = [ExecuteProcess(cmd=[sys.executable, str(ROOT / 'scripts/scan_adapter.py')], output='screen')]
    if LaunchConfiguration('mount').perform(context) == 'handheld':
        # Define the reference frame at the rigidly held scanner origin and axes.
        nodes.append(Node(package='tf2_ros', executable='static_transform_publisher',
                          arguments=['--frame-id', 'base_link', '--child-frame-id', 'base_laser']))
    if LaunchConfiguration('odometry').perform(context) == 'rf2o':
        nodes += [
            Node(package='rf2o_laser_odometry', executable='rf2o_laser_odometry_node',
                 parameters=[{'laser_scan_topic': '/scan_slam', 'odom_topic': '/odom',
                                           'init_pose_from_topic': '', 'freq': 20.0,
                                           'base_frame_id': 'base_link', 'publish_tf': True}]),
        ]
    if mode == 'mapping':
        nodes.append(Node(package='slam_toolbox', executable='async_slam_toolbox_node',
                          name='slam_toolbox', output='screen',
                          parameters=[str(ROOT / 'config/slam_toolbox.yaml')]))
    elif mode == 'toolbox-localization':
        graph = LaunchConfiguration('pose_graph').perform(context)
        if not graph:
            raise RuntimeError('Supply pose_graph:=/path/to/map without a file extension')
        prefix = Path(graph).expanduser().resolve()
        if not all(Path(f'{prefix}.{suffix}').is_file() for suffix in ('posegraph', 'data')):
            raise RuntimeError(f'Missing posegraph/data pair: {prefix}')
        start = [float(LaunchConfiguration(f'start_{axis}').perform(context))
                 for axis in ('x', 'y', 'yaw')]
        if not all(math.isfinite(value) for value in start):
            raise RuntimeError('Initial pose must be finite')
        nodes.append(Node(
            package='slam_toolbox', executable='localization_slam_toolbox_node',
            name='slam_toolbox', output='screen',
            parameters=[str(ROOT / 'config/slam_toolbox.yaml'),
                        {'mode': 'localization', 'map_file_name': str(prefix),
                         'map_start_pose': start, 'do_loop_closing': False}]))
    elif mode == 'localization':
        yaml = Path(LaunchConfiguration('map').perform(context)).expanduser().resolve()
        if not yaml.is_file():
            raise RuntimeError(f'Map YAML is required: {yaml}')
        nodes += [
            Node(package='nav2_map_server', executable='map_server', name='map_server',
                 parameters=[{'yaml_filename': str(yaml)}]),
            Node(package='nav2_amcl', executable='amcl', name='amcl',
                 parameters=[str(ROOT / 'config/amcl.yaml')]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='lifecycle_manager_localization',
                 parameters=[{'autostart': True, 'node_names': ['map_server', 'amcl']}]),
        ]
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='mapping', choices=['mapping', 'toolbox-localization', 'localization', 'odom']),
        DeclareLaunchArgument('odometry', default_value='rf2o', choices=['rf2o', 'external']),
        DeclareLaunchArgument('mount', default_value='handheld', choices=['handheld', 'external']),
        DeclareLaunchArgument('map', default_value=''),
        DeclareLaunchArgument('pose_graph', default_value=''),
        *(DeclareLaunchArgument(f'start_{axis}', default_value='0.0')
          for axis in ('x', 'y', 'yaw')),
        OpaqueFunction(function=setup),
    ])
