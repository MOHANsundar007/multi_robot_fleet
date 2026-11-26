"""Spawn one namespaced TurtleBot3 Waffle and its robot_state_publisher."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """Build the launch description."""
    desc_launch = os.path.join(get_package_share_directory('fleet_description'),
                               'launch', 'robot_state_publisher.launch.py')
    namespace = LaunchConfiguration('namespace')

    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='robot1'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('color', default_value='Gazebo/Orange'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(desc_launch),
            launch_arguments={'namespace': namespace,
                              'color': LaunchConfiguration('color'),
                              'use_sim_time': LaunchConfiguration('use_sim_time')}.items(),
        ),
        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            name='spawn_entity',
            namespace=namespace,
            output='screen',
            arguments=[
                '-entity', namespace,
                '-topic', ['/', namespace, '/robot_description'],
                '-x', LaunchConfiguration('x'),
                '-y', LaunchConfiguration('y'),
                '-z', '0.01',
                '-Y', LaunchConfiguration('yaw'),
                '-timeout', '120',
            ],
        ),
    ])
