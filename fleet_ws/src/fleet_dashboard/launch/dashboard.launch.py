"""rosbridge websocket + dashboard HTTP server.  Open http://localhost:8080."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """Build the launch description."""
    http_port = LaunchConfiguration('http_port')
    ws_port = LaunchConfiguration('rosbridge_port')
    return LaunchDescription([
        DeclareLaunchArgument('http_port', default_value='8080'),
        DeclareLaunchArgument('rosbridge_port', default_value='9090'),
        Node(package='rosbridge_server', executable='rosbridge_websocket',
             name='rosbridge_websocket', output='log',
             parameters=[{'port': ws_port, 'use_sim_time': True,
                          # don't let a slow service (e.g. SubmitTask) block the bridge
                          'call_services_in_new_thread': True,
                          'default_call_service_timeout': 5.0}]),
        Node(package='fleet_dashboard', executable='dashboard_server', name='dashboard_server',
             output='screen',
             parameters=[{'port': http_port, 'rosbridge_port': ws_port}]),
    ])
