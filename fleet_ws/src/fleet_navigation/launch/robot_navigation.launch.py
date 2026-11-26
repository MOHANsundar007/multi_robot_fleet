"""Start a complete, namespaced Nav2 stack (AMCL + navigation servers) for one robot.

The parameter templates in ``config/`` are rendered per robot: tokens such as
``<NS>`` are replaced and the whole tree is nested under the namespace key, which
is how ROS 2 matches parameters to ``/robotN/<node>``. Unlike the stock
nav2_bringup launch files, ``/tf`` and ``/tf_static`` are NOT remapped into the
namespace: all robots share one TF tree with prefixed frames (robotN/odom ...).
"""

import math
import os
import tempfile
from typing import Dict, List

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def render_params(template_path: str, namespace: str, tokens: Dict[str, str]) -> str:
    """Render a parameter template for ``namespace`` and return the temp-file path."""
    with open(template_path, 'r', encoding='utf-8') as handle:
        text = handle.read()
    for key, value in tokens.items():
        text = text.replace(key, value)
    data = {namespace: yaml.safe_load(text)}
    fd, path = tempfile.mkstemp(prefix=f'{namespace}_', suffix='_' + os.path.basename(template_path))
    with os.fdopen(fd, 'w') as handle:
        yaml.safe_dump(data, handle, sort_keys=False)
    return path


def launch_setup(context: LaunchContext) -> List[Node]:
    """Create the Nav2 nodes once launch arguments are known."""
    share = get_package_share_directory('fleet_navigation')
    ns = LaunchConfiguration('namespace').perform(context)
    controller = LaunchConfiguration('controller').perform(context).lower()
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    log_level = LaunchConfiguration('log_level').perform(context)
    if controller not in ('mppi', 'dwb'):
        raise RuntimeError(f"controller must be 'mppi' or 'dwb', got '{controller}'")

    tokens = {
        '<NS>': ns,
        '<INIT_X>': str(float(LaunchConfiguration('x').perform(context))),
        '<INIT_Y>': str(float(LaunchConfiguration('y').perform(context))),
        '<INIT_YAW>': str(float(LaunchConfiguration('yaw').perform(context))),
    }
    base = render_params(os.path.join(share, 'config', 'nav2_base.yaml'), ns, tokens)
    ctrl = render_params(os.path.join(share, 'config', f'controller_{controller}.yaml'), ns, tokens)
    common = {'use_sim_time': use_sim_time}
    args = ['--ros-args', '--log-level', log_level]

    def nav_node(package: str, executable: str, name: str, extra: List[str] = ()) -> Node:
        return Node(package=package, executable=executable, name=name, namespace=ns,
                    output='screen', respawn=False, arguments=args,
                    parameters=[base, *extra, common])

    return [
        nav_node('nav2_amcl', 'amcl', 'amcl'),
        nav_node('nav2_controller', 'controller_server', 'controller_server', [ctrl]),
        nav_node('nav2_planner', 'planner_server', 'planner_server'),
        nav_node('nav2_behaviors', 'behavior_server', 'behavior_server'),
        nav_node('nav2_bt_navigator', 'bt_navigator', 'bt_navigator'),
        nav_node('nav2_lifecycle_manager', 'lifecycle_manager', 'lifecycle_manager_localization'),
        nav_node('nav2_lifecycle_manager', 'lifecycle_manager', 'lifecycle_manager_navigation'),
    ]


def generate_launch_description() -> LaunchDescription:
    """Build the launch description."""
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='robot1'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value=str(0.0 * math.pi)),
        DeclareLaunchArgument('controller', default_value='mppi', description='mppi | dwb'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('log_level', default_value='info'),
        OpaqueFunction(function=launch_setup),
    ])
