"""Map the warehouse with slam_toolbox using robot1.

    ros2 launch fleet_bringup mapping.launch.py
    # drive around (second terminal):
    ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/robot1/cmd_vel
    # save (third terminal) - overwrite the shipped map if you like:
    ros2 run nav2_map_server map_saver_cli -f ~/warehouse_slam --ros-args -p use_sim_time:=true
"""

import os
import sys
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fleet_rviz import write_config  # noqa: E402


def generate_launch_description() -> LaunchDescription:
    """Build the launch description."""
    gazebo_pkg = get_package_share_directory('fleet_gazebo')
    nav_pkg = get_package_share_directory('fleet_navigation')
    rviz_cfg = write_config([{'name': 'robot1', 'rviz_color': [242, 115, 25]}],
                            tempfile.mkstemp(prefix='mapping_', suffix='.rviz')[1])
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo_pkg, 'launch',
                                                       'warehouse_sim.launch.py')),
            launch_arguments={'headless': LaunchConfiguration('headless')}.items()),
        TimerAction(period=2.0, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo_pkg, 'launch',
                                                       'spawn_robot.launch.py')),
            launch_arguments={'namespace': 'robot1', 'x': '0.0', 'y': '5.6',
                              'yaw': '-1.5708'}.items())]),
        TimerAction(period=6.0, actions=[Node(
            package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
            output='screen',
            parameters=[os.path.join(nav_pkg, 'config', 'slam_toolbox.yaml'),
                        {'use_sim_time': True}])]),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
             arguments=['-d', rviz_cfg], parameters=[{'use_sim_time': True}],
             condition=UnlessCondition(LaunchConfiguration('headless'))),
    ])
