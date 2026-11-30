from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    args = {'depth_registration': 'false', 'enable_point_cloud': 'true',
            'enable_colored_point_cloud': 'false', 'enable_ir': 'false',
            'color_info_url': '', 'ir_info_url': ''}
    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=value) for name, value in args.items()),
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(str(Path(__file__).resolve().parents[2] / 'sensors/camera/astra/astra_pro.launch.xml')),
            launch_arguments={name: LaunchConfiguration(name) for name in args}.items(),
        ),
    ])
