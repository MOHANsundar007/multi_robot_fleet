"""Robot agent: executes ExecuteTask goals on one robot through Nav2 and reports status.

Runs inside the robot namespace (e.g. ``/robot1``):

* action server  ``execute_task``  (fleet_interfaces/ExecuteTask)
* action client  ``navigate_to_pose`` (Nav2)
* publishes      ``status``  (fleet_interfaces/RobotStatus) at ``status_rate_hz`` (2 Hz)
* services       ``traffic_hold`` (std_srvs/SetBool) - stop before a reserved zone
                 ``simulate_failure`` (std_srvs/SetBool) - inject a fault for demos
* simulated battery that drains with odometry distance and recharges at docks
"""

from __future__ import annotations

import math
import threading
import time
from typing import Optional, Tuple

import rclpy
from action_msgs.msg import GoalStatus
from fleet_interfaces.action import ExecuteTask
from fleet_interfaces.msg import RobotStatus, Task
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformException, TransformListener

from fleet_manager.battery import BatteryModel

STATE_NAMES = {RobotStatus.STATE_IDLE: 'IDLE', RobotStatus.STATE_TO_PICKUP: 'TO_PICKUP',
               RobotStatus.STATE_TO_DROP: 'TO_DROP', RobotStatus.STATE_CHARGING: 'CHARGING',
               RobotStatus.STATE_ERROR: 'ERROR', RobotStatus.STATE_LOADING: 'LOADING',
               RobotStatus.STATE_UNLOADING: 'UNLOADING',
               RobotStatus.STATE_TO_CHARGER: 'TO_CHARGER'}


class _Cancelled(Exception):
    """The fleet manager cancelled the goal."""


class _Failed(Exception):
    """The task cannot be completed by this robot."""


class RobotAgent(Node):
    """Per-robot executor of fleet tasks."""

    def __init__(self) -> None:
        """Declare parameters and create interfaces."""
        super().__init__('robot_agent')
        defaults = {
            'robot_id': '',
            'status_rate_hz': 2.0,
            'load_time_s': 3.0,
            'unload_time_s': 3.0,
            'battery_initial': 100.0,
            'battery_drain_per_meter': 0.5,
            'battery_idle_drain_per_s': 0.005,
            'charge_rate_per_s': 2.0,
            'charge_full_threshold': 95.0,
            'nav_retries': 2,
            'nav_server_timeout_s': 30.0,
            'error_cooldown_s': 5.0,
            'map_frame': 'map',
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.robot_id: str = p('robot_id') or self.get_namespace().strip('/') or 'robot1'
        self.base_frame = f'{self.robot_id}/base_footprint'
        self.map_frame: str = p('map_frame')
        self.load_time_s = float(p('load_time_s'))
        self.unload_time_s = float(p('unload_time_s'))
        self.charge_full = float(p('charge_full_threshold'))
        self.nav_retries = int(p('nav_retries'))
        self.nav_timeout = float(p('nav_server_timeout_s'))
        self.error_cooldown = float(p('error_cooldown_s'))
        self.battery = BatteryModel(level=float(p('battery_initial')),
                                    drain_per_meter=float(p('battery_drain_per_meter')),
                                    idle_drain_per_s=float(p('battery_idle_drain_per_s')),
                                    charge_rate_per_s=float(p('charge_rate_per_s')))

        self._lock = threading.Lock()
        self.state = RobotStatus.STATE_IDLE
        self.current_task = ''
        self.on_hold = False
        self.fault_injected = False
        self.busy = False
        self.distance = 0.0
        self._last_odom: Optional[Tuple[float, float]] = None
        self._error_since: Optional[float] = None
        self._last_status_t: Optional[float] = None
        self._nav_feedback_remaining = 0.0

        self._cb = ReentrantCallbackGroup()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.status_pub = self.create_publisher(RobotStatus, 'status', 10)
        self.create_subscription(Odometry, 'odom', self._on_odom, 20, callback_group=self._cb)
        self.create_service(SetBool, 'traffic_hold', self._on_hold, callback_group=self._cb)
        self.create_service(SetBool, 'simulate_failure', self._on_fault, callback_group=self._cb)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose',
                                       callback_group=self._cb)
        self.server = ActionServer(
            self, ExecuteTask, 'execute_task', execute_callback=self._execute,
            goal_callback=self._on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=self._cb)
        self.create_timer(1.0 / float(p('status_rate_hz')), self._publish_status,
                          callback_group=self._cb)
        self.get_logger().info(f'robot_agent ready for {self.robot_id} '
                               f'(battery {self.battery.level:.0f}%)')

    # ------------------------------------------------------------------ helpers
    def now(self) -> float:
        """Return the current ROS time in seconds."""
        return self.get_clock().now().nanoseconds * 1e-9

    def _set_state(self, state: int) -> None:
        if state != self.state:
            self.get_logger().info(f'{STATE_NAMES[self.state]} -> {STATE_NAMES[state]}')
        self.state = state

    def _lookup_pose(self) -> Optional[PoseStamped]:
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except TransformException:
            return None
        pose = PoseStamped()
        pose.header = tf.header
        pose.pose.position.x = tf.transform.translation.x
        pose.pose.position.y = tf.transform.translation.y
        pose.pose.orientation = tf.transform.rotation
        return pose

    def _sleep(self, seconds: float) -> None:
        """Sleep in wall time (short, used for polling)."""
        time.sleep(seconds)

    # ---------------------------------------------------------------- callbacks
    def _on_odom(self, msg: Odometry) -> None:
        pos = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        with self._lock:
            if self._last_odom is not None:
                step = math.hypot(pos[0] - self._last_odom[0], pos[1] - self._last_odom[1])
                if 1e-4 < step < 1.0:  # ignore jitter and teleports
                    self.distance += step
                    self.battery.drive(step)
            self._last_odom = pos

    def _on_hold(self, request: SetBool.Request, response: SetBool.Response):
        if request.data != self.on_hold:
            self.get_logger().info('traffic: HOLD' if request.data else 'traffic: GO')
        self.on_hold = request.data
        response.success = True
        return response

    def _on_fault(self, request: SetBool.Request, response: SetBool.Response):
        self.fault_injected = request.data
        if request.data:
            self.get_logger().error('simulated failure injected')
            self._set_state(RobotStatus.STATE_ERROR)
        else:
            self.get_logger().info('simulated failure cleared')
            self._error_since = self.now() - self.error_cooldown
        response.success = True
        return response

    def _on_goal(self, goal: ExecuteTask.Goal) -> GoalResponse:
        task = goal.task
        if self.busy or self.fault_injected or self.state == RobotStatus.STATE_ERROR:
            self.get_logger().warn(f'rejecting {task.id}: busy or in error')
            return GoalResponse.REJECT
        if self.battery.depleted:
            return GoalResponse.REJECT
        self.busy = True
        return GoalResponse.ACCEPT

    def _publish_status(self) -> None:
        now = self.now()
        with self._lock:
            dt = 0.0 if self._last_status_t is None else max(0.0, now - self._last_status_t)
            self._last_status_t = now
            if self.state == RobotStatus.STATE_CHARGING:
                self.battery.charge(dt)
            else:
                self.battery.idle(dt)
        if self.state == RobotStatus.STATE_ERROR and not self.busy and not self.fault_injected \
                and not self.battery.depleted and self._error_since is not None \
                and now - self._error_since >= self.error_cooldown:
            self._set_state(RobotStatus.STATE_IDLE)
        msg = RobotStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.robot_id = self.robot_id
        pose = self._lookup_pose()
        msg.localized = pose is not None
        if pose is not None:
            msg.pose = pose
        msg.pose.header.frame_id = self.map_frame
        msg.battery = float(self.battery.level)
        msg.state = self.state
        msg.current_task = self.current_task
        msg.distance_traveled = float(self.distance)
        msg.on_hold = self.on_hold
        self.status_pub.publish(msg)

    # ---------------------------------------------------------------- execution
    def _check(self, goal_handle) -> None:
        if goal_handle.is_cancel_requested:
            raise _Cancelled()
        if self.fault_injected:
            raise _Failed('simulated failure')
        if self.battery.depleted:
            raise _Failed('battery depleted')

    def _wait_future(self, future, goal_handle, timeout: float):
        """Wait for an rclpy future while honouring cancellation."""
        deadline = time.monotonic() + timeout
        while not future.done():
            self._check(goal_handle)
            if time.monotonic() > deadline:
                raise _Failed('timeout waiting for Nav2')
            self._sleep(0.05)
        return future.result()

    def _navigate(self, goal_handle, target: PoseStamped, state: int) -> None:
        """Drive to ``target`` with Nav2, pausing for traffic holds and retrying failures."""
        self._set_state(state)
        if not self.nav_client.wait_for_server(timeout_sec=self.nav_timeout):
            raise _Failed('navigate_to_pose server unavailable')
        failures = 0
        while True:
            self._check(goal_handle)
            if self.on_hold:
                self._sleep(0.1)
                continue
            nav_goal = NavigateToPose.Goal()
            nav_goal.pose = target
            nav_goal.pose.header.frame_id = self.map_frame
            nav_goal.pose.header.stamp = self.get_clock().now().to_msg()
            handle = self._wait_future(
                self.nav_client.send_goal_async(nav_goal, feedback_callback=self._on_nav_feedback(
                    goal_handle)), goal_handle, 10.0)
            if handle is None or not handle.accepted:
                failures += 1
            else:
                result_future = handle.get_result_async()
                held = False
                try:
                    while not result_future.done():
                        self._check(goal_handle)
                        if self.on_hold:
                            held = True
                            break
                        self._sleep(0.05)
                except (_Cancelled, _Failed):
                    handle.cancel_goal_async()
                    raise
                if held:
                    self._wait_future(handle.cancel_goal_async(), goal_handle, 5.0)
                    continue
                status = result_future.result().status
                if status == GoalStatus.STATUS_SUCCEEDED:
                    return
                failures += 1
                self.get_logger().warn(f'Nav2 goal ended with status {status} '
                                       f'({failures}/{self.nav_retries + 1})')
            if failures > self.nav_retries:
                raise _Failed('navigation failed')
            self._sleep(1.0)

    def _on_nav_feedback(self, goal_handle):
        def callback(msg) -> None:
            self._nav_feedback_remaining = msg.feedback.distance_remaining
            fb = ExecuteTask.Feedback()
            fb.state = self.state
            fb.distance_remaining = float(msg.feedback.distance_remaining)
            fb.progress = float({RobotStatus.STATE_TO_PICKUP: 0.1,
                                 RobotStatus.STATE_TO_DROP: 0.6}.get(self.state, 0.0))
            goal_handle.publish_feedback(fb)
        return callback

    def _dwell(self, goal_handle, seconds: float, state: int) -> None:
        """Stay at a station for ``seconds`` of sim time (loading / unloading)."""
        self._set_state(state)
        start = self.now()
        while self.now() - start < seconds:
            self._check(goal_handle)
            self._sleep(0.05)

    def _charge(self, goal_handle) -> None:
        self._set_state(RobotStatus.STATE_CHARGING)
        while self.battery.level < self.charge_full:
            self._check(goal_handle)
            self._sleep(0.2)

    def _execute(self, goal_handle) -> ExecuteTask.Result:
        task: Task = goal_handle.request.task
        self.current_task = task.id
        start_t, start_d = self.now(), self.distance
        result = ExecuteTask.Result()
        outcome = 'failed'
        self.get_logger().info(f'executing {task.id} ({task.pickup_station} -> '
                               f'{task.drop_station})' if task.task_type == Task.TYPE_DELIVERY
                               else f'executing {task.id} (charge at {task.pickup_station})')
        try:
            if task.task_type == Task.TYPE_CHARGE:
                self._navigate(goal_handle, task.pickup_pose, RobotStatus.STATE_TO_CHARGER)
                self._charge(goal_handle)
                result.message = f'charged to {self.battery.level:.0f}%'
            else:
                self._navigate(goal_handle, task.pickup_pose, RobotStatus.STATE_TO_PICKUP)
                self._dwell(goal_handle, self.load_time_s, RobotStatus.STATE_LOADING)
                self._navigate(goal_handle, task.drop_pose, RobotStatus.STATE_TO_DROP)
                self._dwell(goal_handle, self.unload_time_s, RobotStatus.STATE_UNLOADING)
                result.message = 'delivered'
            outcome = 'succeeded'
        except _Cancelled:
            result.message = 'cancelled'
            outcome = 'cancelled'
        except _Failed as exc:
            result.message = str(exc)
        result.success = outcome == 'succeeded'
        result.distance = float(self.distance - start_d)
        result.duration = float(self.now() - start_t)
        self.current_task = ''
        if outcome == 'failed':
            self._error_since = self.now()
            self._set_state(RobotStatus.STATE_ERROR)
            self.get_logger().error(f'{task.id} failed: {result.message}')
        else:
            self._set_state(RobotStatus.STATE_IDLE)
        self.busy = False
        if outcome == 'succeeded':
            goal_handle.succeed()
        elif outcome == 'cancelled':
            goal_handle.canceled()
        else:
            goal_handle.abort()
        return result


def main(args=None) -> None:
    """Spin the robot agent."""
    rclpy.init(args=args)
    node = RobotAgent()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
