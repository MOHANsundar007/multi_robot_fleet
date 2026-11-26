"""Setup for the fleet_manager package."""

from setuptools import find_packages, setup

PACKAGE = 'fleet_manager'

setup(
    name=PACKAGE,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{PACKAGE}']),
        (f'share/{PACKAGE}', ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Mohan',
    maintainer_email='MOHANsundar007@users.noreply.github.com',
    description='Fleet manager, robot agents, task generator and metrics for multi_robot_fleet.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'fleet_manager = fleet_manager.fleet_manager_node:main',
            'robot_agent = fleet_manager.robot_agent_node:main',
            'task_generator = fleet_manager.task_generator_node:main',
            'peer_obstacle_publisher = fleet_manager.peer_obstacle_publisher:main',
            'offline_benchmark = fleet_manager.offline_benchmark:main',
            'compare_strategies = fleet_manager.compare_strategies:main',
            'record_demo = fleet_manager.demo_recorder:record_main',
            'render_demo = fleet_manager.demo_recorder:render_main',
        ],
    },
)
