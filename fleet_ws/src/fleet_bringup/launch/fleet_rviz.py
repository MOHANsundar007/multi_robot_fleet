"""Generate an RViz2 config showing N namespaced robots (imported by the launch files)."""

from __future__ import annotations

from typing import Dict, List, Sequence

import yaml


def _topic(name: str, durability: str = 'Volatile', reliability: str = 'Reliable') -> Dict:
    return {'Depth': 5, 'Durability Policy': durability, 'History Policy': 'Keep Last',
            'Reliability Policy': reliability, 'Value': name}


def _color(rgb: Sequence[int]) -> str:
    return '; '.join(str(int(c)) for c in rgb)


def robot_displays(name: str, rgb: Sequence[int]) -> List[Dict]:
    """Return the RViz displays for one robot (model, scan, global + local plan)."""
    light = [min(255, int(c * 0.6 + 100)) for c in rgb]
    return [{
        'Class': 'rviz_common/Group', 'Name': name, 'Enabled': True, 'Displays': [
            {'Class': 'rviz_default_plugins/RobotModel', 'Name': 'Model', 'Enabled': True,
             'Alpha': 1, 'Description Source': 'Topic', 'Description File': '',
             'Description Topic': _topic(f'/{name}/robot_description', 'Transient Local'),
             'TF Prefix': name, 'Visual Enabled': True, 'Collision Enabled': False,
             'Update Interval': 0, 'Value': True},
            {'Class': 'rviz_default_plugins/LaserScan', 'Name': 'Scan', 'Enabled': True,
             'Topic': _topic(f'/{name}/scan', reliability='Best Effort'),
             'Color Transformer': 'FlatColor', 'Color': _color(light), 'Size (m)': 0.04,
             'Style': 'Points', 'Size (Pixels)': 3, 'Alpha': 1, 'Decay Time': 0,
             'Value': True},
            {'Class': 'rviz_default_plugins/Path', 'Name': 'Global plan', 'Enabled': True,
             'Topic': _topic(f'/{name}/plan'), 'Color': _color(rgb), 'Alpha': 1,
             'Line Style': 'Billboards', 'Line Width': 0.05, 'Buffer Length': 1,
             'Value': True},
            {'Class': 'rviz_default_plugins/Path', 'Name': 'Local plan', 'Enabled': False,
             'Topic': _topic(f'/{name}/local_plan'), 'Color': _color(light), 'Alpha': 1,
             'Line Style': 'Lines', 'Line Width': 0.03, 'Buffer Length': 1, 'Value': False},
            {'Class': 'rviz_default_plugins/Map', 'Name': 'Local costmap', 'Enabled': False,
             'Topic': _topic(f'/{name}/local_costmap/costmap'), 'Color Scheme': 'costmap',
             'Alpha': 0.6, 'Draw Behind': False,
             'Update Topic': _topic(f'/{name}/local_costmap/costmap_updates'),
             'Value': False},
        ]}]


def build_config(robots: Sequence[Dict]) -> Dict:
    """Return the RViz config dictionary for ``robots`` (name + rviz_color)."""
    displays: List[Dict] = [
        {'Class': 'rviz_default_plugins/Grid', 'Name': 'Grid', 'Enabled': True,
         'Cell Size': 1, 'Plane Cell Count': 24, 'Color': '160; 160; 164', 'Alpha': 0.3,
         'Reference Frame': '<Fixed Frame>', 'Value': True},
        {'Class': 'rviz_default_plugins/Map', 'Name': 'Warehouse map', 'Enabled': True,
         'Topic': _topic('/map', 'Transient Local'), 'Color Scheme': 'map', 'Alpha': 0.8,
         'Draw Behind': True, 'Update Topic': _topic('/map_updates'), 'Value': True},
        {'Class': 'rviz_default_plugins/MarkerArray', 'Name': 'Fleet markers',
         'Enabled': True, 'Topic': _topic('/fleet/markers'), 'Value': True,
         'Namespaces': {}},
    ]
    for robot in robots:
        displays += robot_displays(robot['name'], robot.get('rviz_color', [200, 200, 200]))
    return {
        'Panels': [
            {'Class': 'rviz_common/Displays', 'Name': 'Displays', 'Help Height': 0,
             'Property Tree Widget': {'Expanded': ['/Global Options1'], 'Splitter Ratio': 0.5},
             'Tree Height': 600},
            {'Class': 'rviz_common/Views', 'Name': 'Views', 'Expanded': ['/Current View1'],
             'Splitter Ratio': 0.5},
        ],
        'Visualization Manager': {
            'Class': '', 'Enabled': True, 'Name': 'root',
            'Global Options': {'Background Color': '48; 48; 48', 'Fixed Frame': 'map',
                               'Frame Rate': 30},
            'Displays': displays,
            'Tools': [{'Class': 'rviz_default_plugins/Interact', 'Hide Inactive Objects': True},
                      {'Class': 'rviz_default_plugins/MoveCamera'},
                      {'Class': 'rviz_default_plugins/Select'},
                      {'Class': 'rviz_default_plugins/Measure', 'Line color': '128; 128; 0'},
                      {'Class': 'rviz_default_plugins/PublishPoint', 'Single click': True,
                       'Topic': _topic('/clicked_point')}],
            'Transformation': {'Current': {'Class': 'rviz_default_plugins/TF'}},
            'Value': True,
            'Views': {
                'Current': {'Class': 'rviz_default_plugins/TopDownOrtho', 'Name': 'Current View',
                            'Angle': 0, 'Scale': 45, 'X': 0, 'Y': 0,
                            'Near Clip Distance': 0.01, 'Target Frame': '<Fixed Frame>',
                            'Invert Z Axis': False, 'Value': 'TopDownOrtho (rviz_default_plugins)'},
                'Saved': None},
        },
        'Window Geometry': {'Height': 900, 'Width': 1400, 'Hide Left Dock': False,
                            'Hide Right Dock': True, 'Displays': {'collapsed': False},
                            'Views': {'collapsed': True}},
    }


def write_config(robots: Sequence[Dict], path: str) -> str:
    """Write the RViz config to ``path`` and return it."""
    with open(path, 'w', encoding='utf-8') as handle:
        yaml.safe_dump(build_config(robots), handle, sort_keys=False)
    return path


if __name__ == '__main__':
    import argparse
    import os

    parser = argparse.ArgumentParser(description='Write a static fleet RViz config')
    parser.add_argument('--robots', default=os.path.join(
        os.path.dirname(__file__), '..', 'config', 'robots.yaml'))
    parser.add_argument('-n', '--num-robots', type=int, default=3)
    parser.add_argument('-o', '--out', default='fleet.rviz')
    args = parser.parse_args()
    with open(args.robots, encoding='utf-8') as fh:
        roster = yaml.safe_load(fh)['robots'][:args.num_robots]
    print(write_config(roster, args.out))
