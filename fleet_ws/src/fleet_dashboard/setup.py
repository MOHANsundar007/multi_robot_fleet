"""Setup for the fleet_dashboard package."""

from glob import glob

from setuptools import find_packages, setup

PACKAGE = 'fleet_dashboard'

setup(
    name=PACKAGE,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{PACKAGE}']),
        (f'share/{PACKAGE}', ['package.xml']),
        (f'share/{PACKAGE}/web', glob('web/*')),
        (f'share/{PACKAGE}/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Mohan',
    maintainer_email='MOHANsundar007@users.noreply.github.com',
    description='Web dashboard for multi_robot_fleet.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'dashboard_server = fleet_dashboard.dashboard_server:main',
    ]},
)
