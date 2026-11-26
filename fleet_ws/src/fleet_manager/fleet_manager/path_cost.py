"""Nav2 path-length cost provider for allocation (ComputePathToPose)."""

from __future__ import annotations

import math
import threading
from typing import Dict, Tuple

from nav2_msgs.action import ComputePathToPose
from rclpy.action import ActionClient
from rclpy.callback_groups import CallbackGroup
from rclpy.node import Node

from fleet_manager.allocation import RobotCandidate
from fleet_manager.geometry import Pose2D, path_length
from fleet_manager.ros_utils import pose2d_to_msg


class Nav2PathCost:
    """Callable ``cost(robot, start, goal) -> metres`` backed by each robot's planner_server.

    Requests are sent to ``/<robot>/compute_path_to_pose`` with ``use_start=True``
    so costs can also be evaluated from a future position (auction bids from a
    drop-off). Results are cached on a coarse grid for ``cache_ttl_s`` seconds.
    Falls back to Euclidean distance x ``fallback_factor`` when the planner is
    unavailable or times out; returns ``inf`` when the planner reports failure.
    """

    def __init__(self, node: Node, robot_ids, callback_group: CallbackGroup,
                 timeout_s: float = 2.0, cache_ttl_s: float = 10.0,
                 cache_resolution_m: float = 0.25, fallback_factor: float = 1.4) -> None:
        """Create one action client per robot."""
        self._node = node
        self._timeout = timeout_s
        self._ttl = cache_ttl_s
        self._res = cache_resolution_m
        self._fallback = fallback_factor
        self._cache: Dict[Tuple, Tuple[float, float]] = {}
        self._lock = threading.Lock()
        self._clients = {
            rid: ActionClient(node, ComputePathToPose, f'/{rid}/compute_path_to_pose',
                              callback_group=callback_group)
            for rid in robot_ids}
        self.calls = 0
        self.fallbacks = 0

    def _key(self, rid: str, start: Pose2D, goal: Pose2D) -> Tuple:
        r = self._res
        return (rid, round(start.x / r), round(start.y / r), round(goal.x / r), round(goal.y / r))

    def __call__(self, robot: RobotCandidate, start: Pose2D, goal: Pose2D) -> float:
        """Return the planned path length from ``start`` to ``goal`` for ``robot``."""
        now = self._node.get_clock().now().nanoseconds * 1e-9
        key = self._key(robot.robot_id, start, goal)
        with self._lock:
            hit = self._cache.get(key)
            if hit is not None and now - hit[1] < self._ttl:
                return hit[0]
        cost = self._plan(robot.robot_id, start, goal)
        with self._lock:
            self._cache[key] = (cost, now)
        return cost

    def _plan(self, rid: str, start: Pose2D, goal: Pose2D) -> float:
        client = self._clients.get(rid)
        euclid = start.distance_to(goal) * self._fallback
        if client is None or not client.server_is_ready():
            self.fallbacks += 1
            return euclid
        request = ComputePathToPose.Goal()
        stamp = self._node.get_clock().now().to_msg()
        request.start = pose2d_to_msg(start, stamp)
        request.goal = pose2d_to_msg(goal, stamp)
        request.use_start = True
        request.planner_id = ''

        done = threading.Event()
        box: Dict[str, object] = {}

        def on_result(fut) -> None:
            box['result'] = fut.result()
            done.set()

        def on_goal(fut) -> None:
            handle = fut.result()
            if handle is None or not handle.accepted:
                done.set()
                return
            handle.get_result_async().add_done_callback(on_result)

        self.calls += 1
        client.send_goal_async(request).add_done_callback(on_goal)
        if not done.wait(self._timeout) or 'result' not in box:
            self.fallbacks += 1
            return euclid
        wrapped = box['result']
        path = wrapped.result.path.poses
        if wrapped.status != 4 or not path:  # GoalStatus.STATUS_SUCCEEDED == 4
            return math.inf
        points = [(start.x, start.y)] + [(p.pose.position.x, p.pose.position.y) for p in path]
        return path_length(points)

    def invalidate(self) -> None:
        """Drop all cached costs."""
        with self._lock:
            self._cache.clear()
