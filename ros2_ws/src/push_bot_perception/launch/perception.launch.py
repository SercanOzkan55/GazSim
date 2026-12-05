import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('push_bot_perception')
    params_file = os.path.join(pkg_share, 'config', 'perception_params.yaml')

    cube_detector = Node(
        package='push_bot_perception',
        executable='cube_detector',
        name='cube_detector',
        output='screen',
        parameters=[params_file, {'use_sim_time': True}],
    )

    return LaunchDescription([cube_detector])
