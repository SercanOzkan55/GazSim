import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    perception_share = get_package_share_directory('push_bot_perception')
    mission_share = get_package_share_directory('push_bot_mission')

    perception_params = os.path.join(perception_share, 'config', 'perception_params.yaml')
    mission_params = os.path.join(mission_share, 'config', 'mission_params.yaml')

    cube_detector = Node(
        package='push_bot_perception',
        executable='cube_detector',
        name='cube_detector',
        output='screen',
        parameters=[perception_params, {'use_sim_time': True}],
    )

    mission_node = Node(
        package='push_bot_mission',
        executable='mission_node',
        name='mission_node',
        output='screen',
        parameters=[mission_params, {'use_sim_time': True}],
    )

    return LaunchDescription([
        cube_detector,
        mission_node,
    ])
