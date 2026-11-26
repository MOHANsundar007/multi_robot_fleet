#!/usr/bin/env python3
"""Drive robot1 along a fixed route through every corridor and aisle for SLAM mapping.

Used with ``mapping.launch.py`` instead of teleoperation::

    ros2 launch fleet_bringup mapping.launch.py
    ros2 run fleet_bringup mapping_autopilot.py
    ros2 run nav2_map_server map_saver_cli -f ~/warehouse_slam --ros-args -p use_sim_time:=true

The Gazebo diff-drive plugin reports odometry in world coordinates, so the
waypoints below are world (= map) coordinates and the resulting map shares the
frame of the generated one.
"""

import math
from typing import List, Optional, Tuple

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

# Corridors: north y=5.6, south y=-5.8, west x=-7.8, east x=7.6, cross aisle x=0,
# main aisle y=0 and the four narrow aisles at y=+-2.8.
ROUTE: List[Tuple[float, float]] = [
    (-7.8, 5.6), (-7.8, -5.8), (7.6, -5.8), (7.6, 5.6), (0.0, 5.6),
    (0.0, 0.0), (-6.2, 0.0), (6.2, 0.0), (0.0, 0.0),
    (0.0, 2.8), (-5.0, 2.8), (5.0, 2.8), (0.0, 2.8),
    (0.0, -2.8), (-5.0, -2.8), (5.0, -2.8), (0.0, -2.8),
    (0.0, -5.8), (0.0, 5.6),
]


class MappingAutopilot(Node):
    """Waypoint follower with a simple turn-then-drive controller."""

    def __init__(self) -> None:
        """Create publishers, subscribers and the control timer."""
        super().__init__('mapping_autopilot')
        self.declare_parameter('namespace', 'robot1')
        self.declare_parameter('speed', 0.22)
        self.declare_parameter('turn_speed', 0.8)
        self.declare_parameter('tolerance', 0.15)
        ns = self.get_parameter('namespace').value
        self.speed = float(self.get_parameter('speed').value)
        self.turn_speed = float(self.get_parameter('turn_speed').value)
        self.tol = float(self.get_parameter('tolerance').value)
        self.pose: Optional[Tuple[float, float, float]] = None
        self.index = 0
        self.cmd = self.create_publisher(Twist, f'/{ns}/cmd_vel', 10)
        self.create_subscription(Odometry, f'/{ns}/odom', self._on_odom, 10)
        self.create_timer(0.05, self._step)
        self.get_logger().info(f'following {len(ROUTE)} waypoints')

    def _on_odom(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)

    def _step(self) -> None:
        if self.pose is None:
            return
        twist = Twist()
        if self.index >= len(ROUTE):
            self.cmd.publish(twist)
            return
        x, y, yaw = self.pose
        gx, gy = ROUTE[self.index]
        dist = math.hypot(gx - x, gy - y)
        if dist < self.tol:
            self.get_logger().info(f'waypoint {self.index + 1}/{len(ROUTE)} reached')
            self.index += 1
            if self.index == len(ROUTE):
                self.get_logger().info('route complete - save the map now')
            self.cmd.publish(twist)
            return
        err = math.atan2(gy - y, gx - x) - yaw
        err = math.atan2(math.sin(err), math.cos(err))
        if abs(err) > 0.35:
            twist.angular.z = math.copysign(self.turn_speed, err)
        else:
            twist.linear.x = min(self.speed, 0.6 * dist + 0.05)
            twist.angular.z = 2.0 * err
        self.cmd.publish(twist)


def main() -> None:
    """Run the autopilot until the route is complete or interrupted."""
    rclpy.init()
    node = MappingAutopilot()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
