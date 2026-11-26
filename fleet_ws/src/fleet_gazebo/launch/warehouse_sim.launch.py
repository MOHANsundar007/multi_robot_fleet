"""Start Gazebo Classic with the warehouse world (optionally headless)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription)
from launch.conditions import UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description() -> LaunchDescription:
    """Build the launch description."""
    gazebo_ros = get_package_share_directory('gazebo_ros')
    fleet_gazebo = get_package_share_directory('fleet_gazebo')
    # package://turtlebot3_description/... meshes resolve through GAZEBO_MODEL_PATH
    tb3_share_parent = os.path.dirname(get_package_share_directory('turtlebot3_description'))

    world = LaunchConfiguration('world')
    headless = LaunchConfiguration('headless')
    verbose = LaunchConfiguration('verbose')

    return LaunchDescription([
        DeclareLaunchArgument(
            'world', default_value=os.path.join(fleet_gazebo, 'worlds', 'warehouse.world')),
        DeclareLaunchArgument('headless', default_value='false',
                              description='Run gzserver only (no GUI)'),
        DeclareLaunchArgument('verbose', default_value='false'),
        AppendEnvironmentVariable('GAZEBO_MODEL_PATH', tb3_share_parent),
        AppendEnvironmentVariable('GAZEBO_MODEL_PATH', os.path.join(fleet_gazebo, 'models')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo_ros, 'launch', 'gzserver.launch.py')),
            launch_arguments={'world': world, 'verbose': verbose,
                              'init': 'true', 'factory': 'true'}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo_ros, 'launch', 'gzclient.launch.py')),
            condition=UnlessCondition(headless),
        ),
    ])
