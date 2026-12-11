import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('cone_drive')
    default_param_file = os.path.join(pkg_share, 'config', 'run_S_cone.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    param_file = LaunchConfiguration('param_file', default=default_param_file)

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock if true',
        ),
        DeclareLaunchArgument(
            'param_file',
            default_value=default_param_file,
            description='Path to the ROS 2 parameter YAML file',
        ),
        Node(
            package='cone_drive',
            executable='cone_drive',
            name='cone_drive',
            output='screen',
            parameters=[
                param_file,
                {'use_sim_time': use_sim_time},
            ],
        ),
    ])
