from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROOT = Path(__file__).resolve().parents[1]


def setup(context):
    mode = LaunchConfiguration('mode').perform(context)
    database = Path(LaunchConfiguration('database').perform(context)).expanduser().resolve()
    if database.suffix != '.db' or not database.parent.is_dir():
        raise RuntimeError('Provide a .db path with an existing parent directory')
    if (mode == 'localization' and not database.is_file()) or (mode == 'mapping' and database.exists()):
        raise RuntimeError(f'Database does not match mode {mode}: {database}')
    remaps = [
        ('rgb/image', LaunchConfiguration('rgb')),
        ('depth/image', LaunchConfiguration('registered_depth')),
        ('rgb/camera_info', LaunchConfiguration('rgb_info')),
    ]
    config = str(ROOT / 'config/rgbd.yaml')
    return [
        Node(package='rtabmap_odom', executable='rgbd_odometry', name='rgbd_odometry',
             parameters=[config], remappings=remaps + [('odom', '/rgbd/odom')]),
        Node(package='rtabmap_slam', executable='rtabmap', name='rtabmap',
             parameters=[config, {'database_path': str(database),
                                  'Mem/IncrementalMemory': str(mode == 'mapping').lower(),
                                  'Mem/InitWMWithAllNodes': str(mode == 'localization').lower()}],
             remappings=remaps + [('map', '/rgbd/map')]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='mapping', choices=['mapping', 'localization']),
        DeclareLaunchArgument('database'),
        DeclareLaunchArgument('rgb', default_value='/camera/color/image_raw'),
        DeclareLaunchArgument('rgb_info', default_value='/camera/color/camera_info'),
        DeclareLaunchArgument('registered_depth'),
        OpaqueFunction(function=setup),
    ])
