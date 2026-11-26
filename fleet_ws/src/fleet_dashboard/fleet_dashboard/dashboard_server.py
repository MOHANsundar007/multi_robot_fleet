"""Serve the fleet web dashboard (static files + map / layout / config JSON).

Live data flows browser <-> rosbridge (ws://<host>:9090) directly; this node
only serves the page and the static warehouse description:

* ``/``            index.html, app.js, style.css
* ``/config.json`` rosbridge URL
* ``/map.json``    occupancy map (width, height, resolution, origin, base64 PGM pixels)
* ``/layout.json`` stations, docks and traffic zones from warehouse_layout.yaml
"""

from __future__ import annotations

import base64
import functools
import json
import os
import threading
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from typing import Dict, Tuple

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


def read_pgm(path: str) -> Tuple[int, int, bytes]:
    """Read a binary (P5) PGM file and return ``(width, height, pixels)``."""
    with open(path, 'rb') as handle:
        data = handle.read()
    fields = []
    idx = 0
    while len(fields) < 4:
        while data[idx:idx + 1].isspace():
            idx += 1
        if data[idx:idx + 1] == b'#':
            idx = data.index(b'\n', idx) + 1
            continue
        start = idx
        while not data[idx:idx + 1].isspace():
            idx += 1
        fields.append(data[start:idx])
    if fields[0] != b'P5':
        raise ValueError(f'{path}: only binary PGM maps are supported')
    width, height = int(fields[1]), int(fields[2])
    return width, height, data[idx + 1:idx + 1 + width * height]


def map_payload(map_yaml: str) -> Dict:
    """Return the JSON payload describing the occupancy map."""
    with open(map_yaml, 'r', encoding='utf-8') as handle:
        meta = yaml.safe_load(handle)
    width, height, pixels = read_pgm(os.path.join(os.path.dirname(map_yaml), meta['image']))
    return {'width': width, 'height': height, 'resolution': float(meta['resolution']),
            'origin': [float(v) for v in meta['origin'][:2]],
            'pixels': base64.b64encode(pixels).decode('ascii')}


def layout_payload(layout_yaml: str) -> Dict:
    """Return the JSON payload describing stations and zones."""
    with open(layout_yaml, 'r', encoding='utf-8') as handle:
        warehouse = yaml.safe_load(handle)['warehouse']
    return {'bounds': warehouse['bounds'], 'stations': warehouse['stations'],
            'zones': warehouse.get('zones', []),
            'obstacles': warehouse.get('obstacles', [])}


class _Handler(SimpleHTTPRequestHandler):
    payloads: Dict[str, bytes] = {}

    def do_GET(self) -> None:  # noqa: N802 - http.server API
        path = self.path.split('?')[0]
        if path in self.payloads:
            body = self.payloads[path]
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-cache')
            self.end_headers()
            self.wfile.write(body)
            return
        super().do_GET()

    def log_message(self, fmt: str, *args) -> None:
        """Silence per-request logging."""


class DashboardServer(Node):
    """ROS node wrapping a small threaded HTTP server."""

    def __init__(self) -> None:
        """Load parameters, prepare payloads and start serving."""
        super().__init__('dashboard_server')
        self.declare_parameter('port', 8080)
        self.declare_parameter('host', '0.0.0.0')
        self.declare_parameter('rosbridge_port', 9090)
        self.declare_parameter('rosbridge_url', '')
        self.declare_parameter('map_yaml', os.path.join(
            get_package_share_directory('fleet_navigation'), 'maps', 'warehouse.yaml'))
        self.declare_parameter('layout_file', os.path.join(
            get_package_share_directory('fleet_gazebo'), 'config', 'warehouse_layout.yaml'))
        port = int(self.get_parameter('port').value)
        host = str(self.get_parameter('host').value)
        web_root = os.path.join(get_package_share_directory('fleet_dashboard'), 'web')
        config = {'rosbridge_port': int(self.get_parameter('rosbridge_port').value),
                  'rosbridge_url': str(self.get_parameter('rosbridge_url').value)}
        _Handler.payloads = {
            '/config.json': json.dumps(config).encode(),
            '/map.json': json.dumps(map_payload(self.get_parameter('map_yaml').value)).encode(),
            '/layout.json': json.dumps(
                layout_payload(self.get_parameter('layout_file').value)).encode(),
        }
        handler = functools.partial(_Handler, directory=web_root)
        self.httpd = ThreadingHTTPServer((host, port), handler)
        self.thread = threading.Thread(target=self.httpd.serve_forever, daemon=True)
        self.thread.start()
        self.get_logger().info(f'dashboard at http://localhost:{port}  (rosbridge port '
                               f"{config['rosbridge_port']})")

    def destroy_node(self) -> None:
        """Stop the HTTP server."""
        self.httpd.shutdown()
        super().destroy_node()


def main(args=None) -> None:
    """Spin the dashboard server."""
    rclpy.init(args=args)
    node = DashboardServer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
