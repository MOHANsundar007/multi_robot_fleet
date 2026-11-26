"""Start a namespaced robot_state_publisher for one fleet robot."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    """Build the launch description."""
    xacro_file = os.path.join(
        get_package_share_directory('fleet_description'),
        'urdf', 'turtlebot3_waffle_fleet.urdf.xacro')
    namespace = LaunchConfiguration('namespace')
    color = LaunchConfiguration('color')
    use_sim_time = LaunchConfiguration('use_sim_time')

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' namespace:=', namespace, ' color:=', color]),
        value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='robot1'),
        DeclareLaunchArgument('color', default_value='Gazebo/Orange'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=namespace,
            output='screen',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': use_sim_time,
                'frame_prefix': [namespace, '/'],
            }],
        ),
    ])
