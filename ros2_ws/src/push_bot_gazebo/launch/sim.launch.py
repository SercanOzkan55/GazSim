import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc_share = get_package_share_directory('push_bot_description')
    gz_share = get_package_share_directory('push_bot_gazebo')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')

    xacro_file = os.path.join(desc_share, 'urdf', 'push_bot.urdf.xacro')
    rviz_config = os.path.join(desc_share, 'rviz', 'push_bot.rviz')
    world_file = os.path.join(gz_share, 'worlds', 'competition_arena.sdf')
    bridge_config = os.path.join(gz_share, 'config', 'bridge.yaml')

    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Launch RViz2 alongside Gazebo Harmonic',
    )
    gz_gui_arg = DeclareLaunchArgument(
        'gz_gui',
        default_value='true',
        description='Open the Gazebo GUI; false runs the server only (headless test runs)',
    )
    # Official starting pose from Project Brief Page 3: (-2.4, -1.4), yaw = 0 (+X)
    spawn_x_arg = DeclareLaunchArgument('x', default_value='-2.4')
    spawn_y_arg = DeclareLaunchArgument('y', default_value='-1.4')
    spawn_z_arg = DeclareLaunchArgument('z', default_value='0.01')
    spawn_yaw_arg = DeclareLaunchArgument('yaw', default_value='0.0')

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file]),
        value_type=str,
    )

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': PythonExpression([
                "'-r ' + ('' if '", LaunchConfiguration('gz_gui'), "' == 'true' else '-s ') + '",
                world_file, "'",
            ]),
            'on_exit_shutdown': 'true',
        }.items(),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-name', 'push_bot',
            '-topic', 'robot_description',
            '-x', LaunchConfiguration('x'),
            '-y', LaunchConfiguration('y'),
            '-z', LaunchConfiguration('z'),
            '-Y', LaunchConfiguration('yaw'),
        ],
    )

    ros_gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        parameters=[{
            'config_file': bridge_config,
            'use_sim_time': True,
        }],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_rviz')),
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([
        use_rviz_arg,
        gz_gui_arg,
        spawn_x_arg,
        spawn_y_arg,
        spawn_z_arg,
        spawn_yaw_arg,
        gz_sim,
        robot_state_publisher,
        spawn_robot,
        ros_gz_bridge,
        rviz,
    ])
