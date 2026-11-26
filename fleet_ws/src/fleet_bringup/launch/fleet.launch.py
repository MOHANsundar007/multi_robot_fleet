"""Bring up the complete multi-robot warehouse fleet with one command.

    ros2 launch fleet_bringup fleet.launch.py num_robots:=3 strategy:=hungarian
    ros2 launch fleet_bringup fleet.launch.py num_robots:=5 strategy:=auction headless:=true

Starts: Gazebo (warehouse world) -> N namespaced TurtleBot3 Waffles -> shared
map_server -> per-robot Nav2 (AMCL, planner, controller, behaviors, BT navigator)
-> robot agents -> fleet manager, peer-obstacle publisher, task generator ->
RViz (config generated for N robots) and the web dashboard (rosbridge).
"""

import os
import sys
import tempfile

import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fleet_rviz import write_config  # noqa: E402

STRATEGIES = ('greedy', 'hungarian', 'auction')


def _truthy(context: LaunchContext, name: str) -> bool:
    return LaunchConfiguration(name).perform(context).lower() in ('1', 'true', 'yes', 'on')


def launch_setup(context: LaunchContext):
    """Create all actions once the launch arguments are known."""
    bringup = get_package_share_directory('fleet_bringup')
    gazebo_pkg = get_package_share_directory('fleet_gazebo')
    nav_pkg = get_package_share_directory('fleet_navigation')

    num = int(LaunchConfiguration('num_robots').perform(context))
    strategy = LaunchConfiguration('strategy').perform(context)
    controller = LaunchConfiguration('controller').perform(context)
    cost_model = LaunchConfiguration('cost_model').perform(context)
    headless = _truthy(context, 'headless')
    nav_delay = float(LaunchConfiguration('nav_start_delay').perform(context))
    stagger = float(LaunchConfiguration('spawn_stagger').perform(context))
    layout_file = os.path.join(gazebo_pkg, 'config', 'warehouse_layout.yaml')

    with open(os.path.join(bringup, 'config', 'robots.yaml'), encoding='utf-8') as handle:
        roster = yaml.safe_load(handle)['robots']
    if not 1 <= num <= len(roster):
        raise RuntimeError(f'num_robots must be between 1 and {len(roster)} '
                           f'(add entries to config/robots.yaml for more)')
    if strategy not in STRATEGIES:
        raise RuntimeError(f'strategy must be one of {STRATEGIES}, got {strategy!r}')
    robots = roster[:num]
    names = [r['name'] for r in robots]

    actions = [LogInfo(msg=f'[fleet] {num} robots {names}, strategy={strategy}, '
                           f'controller={controller}, cost_model={cost_model}, '
                           f'headless={headless}')]

    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo_pkg, 'launch',
                                                   'warehouse_sim.launch.py')),
        launch_arguments={'headless': str(headless).lower(),
                          'world': LaunchConfiguration('world').perform(context)}.items()))

    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav_pkg, 'launch', 'map_server.launch.py')),
        launch_arguments={'map': LaunchConfiguration('map').perform(context)}.items()))

    agent_params = os.path.join(bringup, 'config', 'robot_agent.yaml')
    for i, robot in enumerate(robots):
        ns = robot['name']
        pose = {'x': str(robot['x']), 'y': str(robot['y']), 'yaw': str(robot['yaw'])}
        spawn = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo_pkg, 'launch',
                                                       'spawn_robot.launch.py')),
            launch_arguments={'namespace': ns, 'color': robot.get('gazebo_color',
                                                                  'Gazebo/Orange'),
                              **pose}.items())
        nav = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav_pkg, 'launch',
                                                       'robot_navigation.launch.py')),
            launch_arguments={'namespace': ns, 'controller': controller,
                              'log_level': LaunchConfiguration('log_level').perform(context),
                              **pose}.items())
        agent = Node(
            package='fleet_manager', executable='robot_agent', name='robot_agent',
            namespace=ns, output='screen',
            parameters=[agent_params, {'robot_id': ns, 'use_sim_time': True,
                                       'battery_initial': float(robot.get('battery', 100.0))}])
        actions.append(TimerAction(period=2.0 + i * stagger, actions=[spawn]))
        actions.append(TimerAction(period=nav_delay + i * stagger, actions=[nav, agent]))

    fleet_params = os.path.join(bringup, 'config', 'fleet_manager.yaml')
    core_delay = nav_delay + num * stagger
    actions.append(TimerAction(period=core_delay, actions=[
        Node(package='fleet_manager', executable='fleet_manager', name='fleet_manager',
             output='screen',
             parameters=[fleet_params, {
                 'robot_names': names, 'strategy': strategy, 'cost_model': cost_model,
                 'layout_file': layout_file, 'use_sim_time': True,
                 'metrics_dir': LaunchConfiguration('metrics_dir').perform(context),
                 'run_label': LaunchConfiguration('run_label').perform(context)}]),
        Node(package='fleet_manager', executable='peer_obstacle_publisher',
             name='peer_obstacle_publisher', output='screen',
             parameters=[fleet_params, {'robot_names': names, 'use_sim_time': True}]),
        Node(package='fleet_manager', executable='task_generator', name='task_generator',
             output='screen', condition=IfCondition(LaunchConfiguration('generate_tasks')),
             parameters=[fleet_params, {'layout_file': layout_file, 'use_sim_time': True}]),
    ]))

    if _truthy(context, 'use_rviz') and not headless:
        rviz_cfg = write_config(robots, tempfile.mkstemp(prefix='fleet_', suffix='.rviz')[1])
        actions.append(TimerAction(period=nav_delay, actions=[Node(
            package='rviz2', executable='rviz2', name='rviz2', output='log',
            arguments=['-d', rviz_cfg], parameters=[{'use_sim_time': True}])]))

    if _truthy(context, 'use_dashboard'):
        try:
            dash = get_package_share_directory('fleet_dashboard')
            get_package_share_directory('rosbridge_server')
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(dash, 'launch',
                                                           'dashboard.launch.py'))))
        except PackageNotFoundError as exc:
            actions.append(LogInfo(msg=f'[fleet] dashboard disabled: {exc} not installed '
                                       '(sudo apt install ros-humble-rosbridge-suite)'))
    return [GroupAction(actions)]


def generate_launch_description() -> LaunchDescription:
    """Build the launch description."""
    gazebo_pkg = get_package_share_directory('fleet_gazebo')
    nav_pkg = get_package_share_directory('fleet_navigation')
    args = [
        DeclareLaunchArgument('num_robots', default_value='3', description='1..5'),
        DeclareLaunchArgument('strategy', default_value='hungarian',
                              description='greedy | hungarian | auction'),
        DeclareLaunchArgument('cost_model', default_value='nav2',
                              description='nav2 (ComputePathToPose) | euclidean'),
        DeclareLaunchArgument('controller', default_value='mppi', description='mppi | dwb'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='gzserver only, no RViz'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('use_dashboard', default_value='true'),
        DeclareLaunchArgument('generate_tasks', default_value='true'),
        DeclareLaunchArgument('world', default_value=os.path.join(
            gazebo_pkg, 'worlds', 'warehouse.world')),
        DeclareLaunchArgument('map', default_value=os.path.join(
            nav_pkg, 'maps', 'warehouse.yaml')),
        DeclareLaunchArgument('metrics_dir', default_value='~/.ros/fleet_metrics'),
        DeclareLaunchArgument('run_label', default_value=''),
        DeclareLaunchArgument('nav_start_delay', default_value='8.0',
                              description='seconds before Nav2 starts (robots must be spawned)'),
        DeclareLaunchArgument('spawn_stagger', default_value='2.0'),
        DeclareLaunchArgument('log_level', default_value='warn',
                              description='log level of the Nav2 nodes'),
    ]
    return LaunchDescription(args + [OpaqueFunction(function=launch_setup)])
