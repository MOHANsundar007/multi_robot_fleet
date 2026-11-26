"""Shared obstacle layer: publish every *other* robot's footprint to each robot's costmap.

The TurtleBot3 LDS-01 sits above the other waffles' chassis, so robots barely
see each other with their own lasers. This node looks up all robot poses in the
shared TF tree and publishes, for each robot ``/<robot>/fleet_peers``, a
PointCloud2 (frame ``map``) containing a filled disc for every other robot. The
local costmap marks these points; its own laser ray-tracing clears stale marks.
"""

from __future__ import annotations

import math
from typing import Dict, List, Tuple

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener


def disc_points(cx: float, cy: float, radius: float, step: float, z: float
                ) -> List[Tuple[float, float, float]]:
    """Return grid points filling a disc of ``radius`` around (cx, cy)."""
    pts = []
    n = int(math.ceil(radius / step))
    for i in range(-n, n + 1):
        for j in range(-n, n + 1):
            dx, dy = i * step, j * step
            if dx * dx + dy * dy <= radius * radius:
                pts.append((cx + dx, cy + dy, z))
    return pts


class PeerObstaclePublisher(Node):
    """Publishes peer-robot footprints for the costmap ``fleet_peers`` observation source."""

    def __init__(self) -> None:
        """Declare parameters and start the timer."""
        super().__init__('peer_obstacle_publisher')
        self.declare_parameter('robot_names', ['robot1', 'robot2', 'robot3'])
        self.declare_parameter('rate_hz', 5.0)
        self.declare_parameter('peer_radius_m', 0.22)
        self.declare_parameter('point_step_m', 0.05)
        self.declare_parameter('point_height_m', 0.1)
        self.declare_parameter('max_pose_age_s', 1.0)
        self.robots: List[str] = list(self.get_parameter('robot_names').value)
        self.radius = float(self.get_parameter('peer_radius_m').value)
        self.step = float(self.get_parameter('point_step_m').value)
        self.z = float(self.get_parameter('point_height_m').value)
        self.max_age = float(self.get_parameter('max_pose_age_s').value)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pubs = {r: self.create_publisher(PointCloud2, f'/{r}/fleet_peers', 5)
                     for r in self.robots}
        self.create_timer(1.0 / float(self.get_parameter('rate_hz').value), self._tick)

    def _poses(self) -> Dict[str, Tuple[float, float]]:
        poses = {}
        now = self.get_clock().now()
        for rid in self.robots:
            try:
                tf = self.tf_buffer.lookup_transform('map', f'{rid}/base_footprint', Time())
            except TransformException:
                continue
            age = (now - Time.from_msg(tf.header.stamp)).nanoseconds * 1e-9
            if age <= self.max_age:
                poses[rid] = (tf.transform.translation.x, tf.transform.translation.y)
        return poses

    def _tick(self) -> None:
        poses = self._poses()
        header = Header()
        header.frame_id = 'map'
        header.stamp = self.get_clock().now().to_msg()
        for rid, pub in self.pubs.items():
            pts: List[Tuple[float, float, float]] = []
            for other, (x, y) in poses.items():
                if other != rid:
                    pts.extend(disc_points(x, y, self.radius, self.step, self.z))
            pub.publish(point_cloud2.create_cloud_xyz32(header, pts))


def main(args=None) -> None:
    """Spin the publisher."""
    rclpy.init(args=args)
    node = PeerObstaclePublisher()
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
