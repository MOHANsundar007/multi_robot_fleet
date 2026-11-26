"""Demo task generator: submits ``batch_size`` random delivery tasks every ``period_s`` seconds."""

from __future__ import annotations

import os
import random

import rclpy
from ament_index_python.packages import get_package_share_directory
from fleet_interfaces.msg import FleetStatus
from fleet_interfaces.srv import SubmitTask
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from fleet_manager.layout import load_layout


class TaskGenerator(Node):
    """Periodically submits random pickup -> drop tasks to the fleet manager."""

    def __init__(self) -> None:
        """Declare parameters and start the timer."""
        super().__init__('task_generator')
        defaults = {
            'period_s': 180.0,
            'batch_size': 3,                      # tasks submitted per period
            'initial_delay_s': 10.0,
            'max_pending': 6,
            'max_tasks': 0,                       # 0 = unlimited
            'priority_weights': [0.5, 0.25, 0.15, 0.07, 0.03],
            'seed': 42,
            'layout_file': '',
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        layout_file = p('layout_file') or os.path.join(
            get_package_share_directory('fleet_gazebo'), 'config', 'warehouse_layout.yaml')
        layout = load_layout(layout_file)
        self.pickups = sorted(layout.pickups)
        self.drops = sorted(layout.drops)
        self.weights = list(p('priority_weights'))
        self.max_pending = int(p('max_pending'))
        self.max_tasks = int(p('max_tasks'))
        self.period = float(p('period_s'))
        self.batch_size = max(1, int(p('batch_size')))
        self.rng = random.Random(int(p('seed')))
        self.pending = 0
        self.submitted = 0
        self.client = self.create_client(SubmitTask, '/fleet/submit_task')
        self.create_subscription(FleetStatus, '/fleet/status', self._on_status, 10)
        self._start = None
        self._initial_delay = float(p('initial_delay_s'))
        self._last = None
        self.create_timer(0.5, self._tick)

    def _on_status(self, msg: FleetStatus) -> None:
        self.pending = msg.tasks_pending

    def _tick(self) -> None:
        now = self.get_clock().now().nanoseconds * 1e-9
        if self._start is None:
            self._start = now
        if now - self._start < self._initial_delay:
            return
        if self._last is not None and now - self._last < self.period:
            return
        if self.max_tasks and self.submitted >= self.max_tasks:
            return
        if self.pending >= self.max_pending or not self.client.service_is_ready():
            return
        self._last = now
        for _ in range(self.batch_size):
            if self.max_tasks and self.submitted >= self.max_tasks:
                break
            request = SubmitTask.Request()
            request.pickup_station = self.rng.choice(self.pickups)
            request.drop_station = self.rng.choice(self.drops)
            request.priority = self.rng.choices(range(1, len(self.weights) + 1), self.weights)[0]
            self.submitted += 1
            self.client.call_async(request).add_done_callback(self._on_response)

    def _on_response(self, future) -> None:
        response = future.result()
        if response is not None and response.accepted:
            self.get_logger().info(f'generated {response.task_id} ({response.message})')
        else:
            self.get_logger().warn(f'task rejected: {getattr(response, "message", "no reply")}')


def main(args=None) -> None:
    """Spin the task generator."""
    rclpy.init(args=args)
    node = TaskGenerator()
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
