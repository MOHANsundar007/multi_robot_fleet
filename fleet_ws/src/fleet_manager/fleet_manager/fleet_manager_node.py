"""Central fleet manager: task queue, allocation, re-allocation, charging and traffic control.

Interfaces
----------
Services   /fleet/submit_task (SubmitTask), /fleet/cancel_task (CancelTask)
Topics out /fleet/status (FleetStatus), /fleet/tasks (TaskList), /fleet/markers (MarkerArray)
Topics in  /<robot>/status (RobotStatus), /<robot>/plan (nav_msgs/Path)
Actions    /<robot>/execute_task (ExecuteTask client), /<robot>/compute_path_to_pose (Nav2)
Services   /<robot>/traffic_hold (std_srvs/SetBool client)
"""

from __future__ import annotations

import os
import threading
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional

import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time as TimeMsg
from fleet_interfaces.action import ExecuteTask
from fleet_interfaces.msg import FleetStatus, RobotStatus, Task, TaskList
from fleet_interfaces.srv import CancelTask, SubmitTask
from geometry_msgs.msg import Point
from nav_msgs.msg import Path
from rcl_interfaces.msg import SetParametersResult
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_srvs.srv import SetBool
from visualization_msgs.msg import Marker, MarkerArray

from fleet_manager.allocation import (STRATEGIES, AllocationConfig, RobotCandidate,
                                      TaskCandidate, allocate, euclidean_cost, needs_charge)
from fleet_manager.geometry import Pose2D
from fleet_manager.layout import WarehouseLayout, load_layout
from fleet_manager.metrics import MetricsLogger, TaskRecordRow
from fleet_manager.ros_utils import pose2d_to_msg, pose_msg_to_2d
from fleet_manager.task_queue import TaskQueue
from fleet_manager.traffic import TrafficAgent, TrafficController

STATUS_NAMES = {Task.STATUS_PENDING: 'pending', Task.STATUS_ASSIGNED: 'assigned',
                Task.STATUS_IN_PROGRESS: 'in_progress', Task.STATUS_COMPLETED: 'completed',
                Task.STATUS_FAILED: 'failed', Task.STATUS_CANCELLED: 'cancelled'}
MOVING_STATES = (RobotStatus.STATE_TO_PICKUP, RobotStatus.STATE_TO_DROP,
                 RobotStatus.STATE_TO_CHARGER)
ROBOT_COLORS = [(0.95, 0.45, 0.10), (0.15, 0.55, 0.95), (0.20, 0.75, 0.30),
                (0.85, 0.20, 0.75), (0.95, 0.85, 0.10), (0.30, 0.90, 0.90)]


@dataclass
class TaskRecord:
    """Manager-side bookkeeping for one task."""

    task_id: str
    task_type: int
    pickup: Pose2D
    drop: Pose2D
    pickup_station: str
    drop_station: str
    priority: int
    created_s: float
    created_stamp: TimeMsg
    status: int = Task.STATUS_PENDING
    robot_id: str = ''
    assigned_s: float = 0.0
    started_s: float = 0.0
    finished_s: float = 0.0
    retries: int = 0
    attempt: int = 0
    distance_m: float = 0.0
    dock: str = ''

    def to_msg(self) -> Task:
        """Convert to a fleet_interfaces/Task message."""
        msg = Task()
        msg.id = self.task_id
        msg.task_type = self.task_type
        msg.pickup_pose = pose2d_to_msg(self.pickup, self.created_stamp)
        msg.drop_pose = pose2d_to_msg(self.drop, self.created_stamp)
        msg.pickup_station = self.pickup_station
        msg.drop_station = self.drop_station
        msg.priority = self.priority
        msg.status = self.status
        msg.assigned_robot = self.robot_id
        msg.created_at = self.created_stamp
        msg.retries = self.retries
        return msg


@dataclass
class ActiveGoal:
    """An ExecuteTask goal that has been sent to a robot."""

    task_id: str
    attempt: int
    handle: object = None


@dataclass
class RobotRecord:
    """Manager-side bookkeeping for one robot."""

    robot_id: str
    status: Optional[RobotStatus] = None
    last_seen_s: float = -1.0
    failed: bool = False
    active: Optional[ActiveGoal] = None
    queued_task: Optional[str] = None
    path: List = field(default_factory=list)
    hold_cmd: Optional[bool] = None
    hold_sent_s: float = 0.0
    last_tick_s: float = -1.0

    @property
    def pose(self) -> Pose2D:
        """Return the last reported pose."""
        return pose_msg_to_2d(self.status.pose.pose) if self.status else Pose2D(0.0, 0.0)


class FleetManager(Node):
    """ROS 2 node implementing the fleet manager."""

    def __init__(self) -> None:
        """Declare parameters, load the layout and create all interfaces."""
        super().__init__('fleet_manager')
        self._declare_parameters()
        p = self._param
        self.robot_ids: List[str] = list(p('robot_names'))
        self.strategy: str = p('strategy')
        if self.strategy not in STRATEGIES:
            raise ValueError(f'strategy must be one of {STRATEGIES}')
        layout_file = p('layout_file') or os.path.join(
            get_package_share_directory('fleet_gazebo'), 'config', 'warehouse_layout.yaml')
        self.layout: WarehouseLayout = load_layout(layout_file)

        self._lock = threading.RLock()
        self.tasks: Dict[str, TaskRecord] = {}
        self.queue = TaskQueue()
        self.robots: Dict[str, RobotRecord] = {r: RobotRecord(r) for r in self.robot_ids}
        self.dock_owner: Dict[str, Optional[str]] = {d: None for d in self.layout.docks}
        self._task_counter = 0
        self._charge_counter = 0
        self._start_s: Optional[float] = None

        self.alloc_config = AllocationConfig(
            priority_weight=p('priority_weight'), age_weight=p('age_weight'),
            max_tasks_per_round=p('max_tasks_per_round'),
            battery_bid_weight=p('battery_bid_weight'),
            allow_busy_bidders=p('allow_busy_bidders'),
            battery_per_meter=p('battery_drain_per_meter'),
            battery_reserve=p('battery_reserve'),
            dock_distance_fn=self._nearest_dock_distance)
        self.traffic = TrafficController(self.layout.zones, lookahead_m=p('traffic_lookahead_m'),
                                         max_hold_s=p('traffic_max_hold_s'))

        run_name = p('run_label') or f"{self.strategy}_{len(self.robot_ids)}r_" \
            f"{time.strftime('%Y%m%d_%H%M%S')}"
        self.metrics = MetricsLogger(os.path.join(os.path.expanduser(p('metrics_dir')), run_name),
                                     self.strategy, self.robot_ids)

        # Callback groups: allocation blocks on planner futures served by `self._io`.
        self._io = ReentrantCallbackGroup()
        self._alloc_group = MutuallyExclusiveCallbackGroup()
        self._ctrl_group = MutuallyExclusiveCallbackGroup()

        if p('cost_model') == 'nav2':
            from fleet_manager.path_cost import Nav2PathCost
            self.cost_fn = Nav2PathCost(self, self.robot_ids, self._io,
                                        timeout_s=p('path_cost_timeout_s'),
                                        cache_ttl_s=p('path_cost_cache_ttl_s'))
        else:
            self.cost_fn = euclidean_cost

        self._exec_clients = {r: ActionClient(self, ExecuteTask, f'/{r}/execute_task',
                                              callback_group=self._io) for r in self.robot_ids}
        self._hold_clients = {r: self.create_client(SetBool, f'/{r}/traffic_hold',
                                                    callback_group=self._io)
                              for r in self.robot_ids}
        sensor_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        for rid in self.robot_ids:
            self.create_subscription(RobotStatus, f'/{rid}/status',
                                     lambda m, r=rid: self._on_status(r, m), 10,
                                     callback_group=self._io)
            self.create_subscription(Path, f'/{rid}/plan',
                                     lambda m, r=rid: self._on_plan(r, m), sensor_qos,
                                     callback_group=self._io)

        self.status_pub = self.create_publisher(FleetStatus, '/fleet/status', 10)
        self.tasks_pub = self.create_publisher(TaskList, '/fleet/tasks', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/fleet/markers', 10)
        self.create_service(SubmitTask, '/fleet/submit_task', self._on_submit,
                            callback_group=self._io)
        self.create_service(CancelTask, '/fleet/cancel_task', self._on_cancel,
                            callback_group=self._io)

        self.create_timer(p('allocation_period_s'), self._allocation_tick,
                          callback_group=self._alloc_group)
        self.create_timer(p('supervision_period_s'), self._supervision_tick,
                          callback_group=self._ctrl_group)
        if p('traffic_enabled'):
            self.create_timer(p('traffic_period_s'), self._traffic_tick,
                              callback_group=self._ctrl_group)
        self.create_timer(p('publish_period_s'), self._publish_tick, callback_group=self._io)
        self.create_timer(p('metrics_flush_period_s'), self._flush_metrics,
                          callback_group=self._io)
        self.add_on_set_parameters_callback(self._on_param_change)
        self.get_logger().info(
            f"fleet_manager up: robots={self.robot_ids} strategy={self.strategy} "
            f"cost_model={p('cost_model')} metrics={self.metrics.run_dir}")

    # ================================================================ parameters
    def _declare_parameters(self) -> None:
        defaults = {
            'robot_names': ['robot1', 'robot2', 'robot3'],
            'strategy': 'hungarian',
            'cost_model': 'nav2',
            'layout_file': '',
            'allocation_period_s': 2.0,
            'supervision_period_s': 1.0,
            'traffic_period_s': 0.5,
            'publish_period_s': 1.0,
            'robot_timeout_s': 10.0,
            'task_timeout_s': 300.0,
            'max_retries': 3,
            'low_battery_threshold': 20.0,
            'critical_battery_threshold': 5.0,
            'battery_drain_per_meter': 0.5,
            'battery_reserve': 10.0,
            'priority_weight': 4.0,
            'age_weight': 0.02,
            'max_tasks_per_round': 8,
            'battery_bid_weight': 0.05,
            'allow_busy_bidders': True,
            'path_cost_timeout_s': 2.0,
            'path_cost_cache_ttl_s': 15.0,
            'traffic_enabled': True,
            'traffic_lookahead_m': 1.2,
            'traffic_max_hold_s': 45.0,
            'traffic_hold_resend_s': 2.0,
            'charging_priority': 6.0,
            'metrics_dir': '~/.ros/fleet_metrics',
            'metrics_flush_period_s': 10.0,
            'run_label': '',
            'finished_history': 30,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

    def _param(self, name: str):
        return self.get_parameter(name).value

    def _on_param_change(self, params) -> SetParametersResult:
        for param in params:
            if param.name == 'strategy':
                if param.value not in STRATEGIES:
                    return SetParametersResult(successful=False,
                                               reason=f'strategy must be one of {STRATEGIES}')
                self.strategy = param.value
                self.get_logger().info(f'allocation strategy -> {param.value}')
        return SetParametersResult(successful=True)

    # ===================================================================== utils
    def now(self) -> float:
        """Return the current ROS (sim) time in seconds."""
        return self.get_clock().now().nanoseconds * 1e-9

    def _elapsed(self) -> float:
        if self._start_s is None:
            return 0.0
        return self.now() - self._start_s

    def _nearest_dock_distance(self, pose: Pose2D) -> float:
        return min((pose.distance_to(d) for d in self.layout.docks.values()), default=0.0)

    def _robot_available(self, robot: RobotRecord, now: float) -> bool:
        st = robot.status
        return (st is not None and not robot.failed and robot.active is None
                and robot.queued_task is None and st.localized
                and st.state == RobotStatus.STATE_IDLE
                and st.battery >= self._param('low_battery_threshold')
                and now - robot.last_seen_s < self._param('robot_timeout_s'))

    def _owns(self, robot: RobotRecord, task: Optional[TaskRecord]) -> bool:
        """Return True if ``robot`` is executing the *current* attempt of delivery ``task``."""
        return (task is not None and robot.active is not None
                and task.task_type == Task.TYPE_DELIVERY and task.robot_id == robot.robot_id
                and task.attempt == robot.active.attempt)

    def _robot_alive(self, robot: RobotRecord, now: float) -> bool:
        return (robot.status is not None and not robot.failed
                and now - robot.last_seen_s < self._param('robot_timeout_s'))

    # ================================================================ callbacks
    def _on_status(self, rid: str, msg: RobotStatus) -> None:
        with self._lock:
            robot = self.robots[rid]
            robot.status = msg
            robot.last_seen_s = self.now()
            if self._start_s is None:
                self._start_s = robot.last_seen_s
            self.metrics.set_distance(rid, msg.distance_traveled)

    def _on_plan(self, rid: str, msg: Path) -> None:
        with self._lock:
            self.robots[rid].path = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

    def _on_submit(self, request: SubmitTask.Request, response: SubmitTask.Response):
        try:
            if request.pickup_station or request.drop_station:
                pickup = self.layout.pickups[request.pickup_station]
                drop = self.layout.drops[request.drop_station]
            else:
                pickup = pose_msg_to_2d(request.pickup_pose.pose)
                drop = pose_msg_to_2d(request.drop_pose.pose)
                for pose in (pickup, drop):
                    if not self.layout.bounds.contains(pose.x, pose.y):
                        raise KeyError(f'pose ({pose.x:.1f}, {pose.y:.1f}) outside warehouse')
        except KeyError as exc:
            response.accepted = False
            response.message = f'rejected: {exc}'
            return response
        with self._lock:
            self._task_counter += 1
            task_id = f'T{self._task_counter:04d}'
            record = TaskRecord(
                task_id=task_id, task_type=Task.TYPE_DELIVERY, pickup=pickup, drop=drop,
                pickup_station=request.pickup_station or 'custom',
                drop_station=request.drop_station or 'custom',
                priority=int(min(5, max(1, request.priority or 1))),
                created_s=self.now(), created_stamp=self.get_clock().now().to_msg())
            self.tasks[task_id] = record
            self.queue.push(task_id, record.priority)
        response.accepted = True
        response.task_id = task_id
        response.message = f'queued with priority {record.priority}'
        self.get_logger().info(f'task {task_id} {record.pickup_station}->{record.drop_station} '
                               f'p{record.priority} queued')
        return response

    def _on_cancel(self, request: CancelTask.Request, response: CancelTask.Response):
        with self._lock:
            task = self.tasks.get(request.task_id)
            if task is None or task.task_type != Task.TYPE_DELIVERY:
                response.success, response.message = False, 'unknown task'
                return response
            if task.status in (Task.STATUS_COMPLETED, Task.STATUS_FAILED, Task.STATUS_CANCELLED):
                response.success, response.message = False, f'already {STATUS_NAMES[task.status]}'
                return response
            self.queue.remove(task.task_id)
            for robot in self.robots.values():
                if robot.queued_task == task.task_id:
                    robot.queued_task = None
                if robot.active and robot.active.task_id == task.task_id and robot.active.handle:
                    robot.active.handle.cancel_goal_async()
            self._finish(task, Task.STATUS_CANCELLED)
        response.success, response.message = True, 'cancelled'
        return response

    # ================================================================ allocation
    def _allocation_tick(self) -> None:
        now = self.now()
        with self._lock:
            pending = [t for t in (self.tasks[i] for i in self.queue.ordered())]
            if not pending:
                return
            candidates: List[RobotCandidate] = []
            for robot in self.robots.values():
                if self._robot_available(robot, now):
                    candidates.append(RobotCandidate(robot.robot_id, robot.pose,
                                                     robot.status.battery, idle=True))
                elif (self.strategy == 'auction' and self._robot_alive(robot, now)
                      and robot.active is not None and robot.queued_task is None):
                    task = self.tasks.get(robot.active.task_id)
                    if task is None or task.task_type != Task.TYPE_DELIVERY:
                        continue
                    pose = robot.pose
                    remaining = (task.drop.distance_to(pose)
                                 if robot.status.state != RobotStatus.STATE_TO_PICKUP
                                 else pose.distance_to(task.pickup) + task.pickup.distance_to(
                                     task.drop))
                    candidates.append(RobotCandidate(robot.robot_id, pose, robot.status.battery,
                                                     idle=False, available_pose=task.drop,
                                                     remaining_cost=remaining))
            tasks = [TaskCandidate(t.task_id, t.pickup, t.drop, t.priority, now - t.created_s)
                     for t in pending]
            strategy = self.strategy
        if not any(c.idle for c in candidates) and strategy != 'auction':
            return
        if not candidates:
            return

        # Planner calls happen outside the lock (they block on other callbacks).
        assignments = allocate(strategy, candidates, tasks, self.cost_fn, self.alloc_config)

        with self._lock:
            for a in assignments:
                task = self.tasks[a.task_id]
                robot = self.robots[a.robot_id]
                if task.status != Task.STATUS_PENDING or a.task_id not in self.queue:
                    continue
                self.queue.remove(a.task_id)
                task.status = Task.STATUS_ASSIGNED
                task.robot_id = a.robot_id
                task.assigned_s = self.now()
                if a.queued:
                    if robot.queued_task is not None or robot.active is None:
                        self.queue.push(task.task_id, task.priority)
                        task.status, task.robot_id = Task.STATUS_PENDING, ''
                        continue
                    robot.queued_task = task.task_id
                    self.get_logger().info(f'[{strategy}] {task.task_id} queued on '
                                           f'{a.robot_id} (bid {a.cost:.1f} m)')
                else:
                    if not self._robot_available(robot, self.now()):
                        self.queue.push(task.task_id, task.priority)
                        task.status, task.robot_id = Task.STATUS_PENDING, ''
                        continue
                    self.get_logger().info(f'[{strategy}] {task.task_id} -> {a.robot_id} '
                                           f'(cost {a.cost:.1f} m)')
                    self._dispatch(robot, task)

    def _dispatch(self, robot: RobotRecord, task: TaskRecord) -> None:
        """Send an ExecuteTask goal (caller holds the lock)."""
        client = self._exec_clients[robot.robot_id]
        task.attempt += 1
        task.status = Task.STATUS_ASSIGNED
        task.robot_id = robot.robot_id
        if task.assigned_s <= 0.0:
            task.assigned_s = self.now()
        attempt = task.attempt
        robot.active = ActiveGoal(task.task_id, attempt)
        if not client.server_is_ready():
            robot.active = None
            self._requeue(task, 'execute_task server not ready')
            return
        goal = ExecuteTask.Goal()
        goal.task = task.to_msg()
        future = client.send_goal_async(goal)
        future.add_done_callback(
            lambda f, r=robot.robot_id, t=task.task_id, a=attempt:
            self._on_goal_response(r, t, a, f))

    def _on_goal_response(self, rid: str, task_id: str, attempt: int, future) -> None:
        with self._lock:
            robot = self.robots[rid]
            task = self.tasks[task_id]
            handle = future.result()
            if handle is None or not handle.accepted:
                if robot.active and robot.active.attempt == attempt and \
                        robot.active.task_id == task_id:
                    robot.active = None
                if task.attempt == attempt:
                    self._requeue(task, f'{rid} rejected goal')
                return
            if robot.active and robot.active.task_id == task_id:
                robot.active.handle = handle
            if task.attempt == attempt and task.status == Task.STATUS_ASSIGNED:
                task.status = Task.STATUS_IN_PROGRESS
                task.started_s = self.now()
        handle.get_result_async().add_done_callback(
            lambda f: self._on_result(rid, task_id, attempt, f))

    def _on_result(self, rid: str, task_id: str, attempt: int, future) -> None:
        wrapped = future.result()
        result = wrapped.result
        with self._lock:
            robot = self.robots[rid]
            if robot.active and robot.active.task_id == task_id and \
                    robot.active.attempt == attempt:
                robot.active = None
            task = self.tasks[task_id]
            task.distance_m += result.distance
            if task.task_type == Task.TYPE_CHARGE:
                self.dock_owner[task.dock] = None
                if wrapped.status == GoalStatus.STATUS_SUCCEEDED and result.success:
                    self.metrics.add_charge(rid)
                    self._finish(task, Task.STATUS_COMPLETED, log=False)
                else:
                    self._finish(task, Task.STATUS_FAILED, log=False)
                self.get_logger().info(f'{rid} charging finished: {result.message}')
                return
            if task.attempt != attempt or task.status == Task.STATUS_CANCELLED:
                return  # stale (timed out / re-allocated) or cancelled by the user
            if wrapped.status == GoalStatus.STATUS_SUCCEEDED and result.success:
                self._finish(task, Task.STATUS_COMPLETED)
                self.get_logger().info(f'{task_id} completed by {rid} in '
                                       f'{task.finished_s - task.created_s:.1f}s')
            else:
                self._requeue(task, f'{rid} failed: {result.message or wrapped.status}')

    def _requeue(self, task: TaskRecord, reason: str) -> None:
        """Put a delivery task back into the queue or mark it failed (lock held)."""
        if task.status in (Task.STATUS_COMPLETED, Task.STATUS_FAILED, Task.STATUS_CANCELLED):
            return
        task.retries += 1
        task.attempt += 1  # invalidate callbacks of the previous attempt
        for robot in self.robots.values():
            if robot.queued_task == task.task_id:
                robot.queued_task = None
        if task.retries > self._param('max_retries'):
            self.get_logger().warn(f'{task.task_id} failed permanently: {reason}')
            self._finish(task, Task.STATUS_FAILED)
            return
        self.get_logger().warn(f'{task.task_id} re-allocating (retry {task.retries}): {reason}')
        task.status = Task.STATUS_PENDING
        task.robot_id = ''
        task.started_s = 0.0
        self.queue.push(task.task_id, task.priority)

    def _finish(self, task: TaskRecord, status: int, log: bool = True) -> None:
        task.status = status
        task.finished_s = self.now()
        if log:
            self.metrics.log_task(TaskRecordRow(
                task.task_id, self.strategy, task.priority, task.robot_id, task.pickup_station,
                task.drop_station, STATUS_NAMES[status], round(task.created_s, 3),
                round(task.assigned_s, 3), round(task.started_s, 3), round(task.finished_s, 3),
                round(task.distance_m, 2), task.retries))

    # =============================================================== supervision
    def _supervision_tick(self) -> None:
        now = self.now()
        timeout = self._param('robot_timeout_s')
        low = self._param('low_battery_threshold')
        critical = self._param('critical_battery_threshold')
        with self._lock:
            pending = [TaskCandidate(t.task_id, t.pickup, t.drop, t.priority)
                       for t in (self.tasks[i] for i in self.queue.ordered())]
            for robot in self.robots.values():
                st = robot.status
                # --- time accounting for metrics ---
                if st is not None and robot.last_tick_s >= 0.0 and self._start_s is not None:
                    dt = now - robot.last_tick_s
                    if robot.failed or st.state == RobotStatus.STATE_ERROR:
                        cat = 'error'
                    elif st.state in (RobotStatus.STATE_CHARGING, RobotStatus.STATE_TO_CHARGER):
                        cat = 'charging'
                    elif st.state == RobotStatus.STATE_IDLE and robot.active is None:
                        cat = 'idle'
                    else:
                        cat = 'busy'
                    self.metrics.add_time(robot.robot_id, cat, dt)
                robot.last_tick_s = now
                if st is None:
                    continue

                # --- failure detection & re-allocation ---
                lost = now - robot.last_seen_s > timeout
                errored = st.state == RobotStatus.STATE_ERROR
                if (lost or errored) and not robot.failed:
                    robot.failed = True
                    self.get_logger().error(
                        f"{robot.robot_id} {'lost (no status)' if lost else 'reported ERROR'}"
                        ' - re-allocating its work')
                    self._release_robot_work(robot, 'robot failure')
                elif robot.failed and not lost and not errored:
                    robot.failed = False
                    robot.active = None
                    self.get_logger().info(f'{robot.robot_id} recovered')

                # --- task timeout ---
                if robot.active is not None:
                    task = self.tasks.get(robot.active.task_id)
                    if (self._owns(robot, task) and task.status == Task.STATUS_IN_PROGRESS
                            and now - task.started_s > self._param('task_timeout_s')):
                        if robot.active.handle is not None:
                            robot.active.handle.cancel_goal_async()
                        self._requeue(task, f'timeout on {robot.robot_id}')

                # --- critical battery while working: abort and go charge ---
                if (robot.active is not None and not robot.failed and st.battery < critical):
                    task = self.tasks.get(robot.active.task_id)
                    if self._owns(robot, task):
                        if robot.active.handle is not None:
                            robot.active.handle.cancel_goal_async()
                        self._requeue(task, f'{robot.robot_id} battery critical')

                # --- dispatch a task queued by the auction ---
                if robot.queued_task is not None and self._robot_alive(robot, now) \
                        and robot.active is None and st.state == RobotStatus.STATE_IDLE:
                    task = self.tasks[robot.queued_task]
                    robot.queued_task = None
                    if st.battery < low:
                        self._requeue(task, f'{robot.robot_id} battery low before start')
                    elif task.status == Task.STATUS_ASSIGNED:
                        self._dispatch(robot, task)

                # --- low battery (or cannot afford any pending task): go charge ---
                if (self._robot_alive(robot, now) and robot.active is None and st.localized
                        and robot.queued_task is None and st.state == RobotStatus.STATE_IDLE
                        and needs_charge(RobotCandidate(robot.robot_id, robot.pose, st.battery),
                                         pending, self.alloc_config, low)):
                    self._send_to_charger(robot)

    def _release_robot_work(self, robot: RobotRecord, reason: str) -> None:
        if robot.active is not None:
            task = self.tasks.get(robot.active.task_id)
            if robot.active.handle is not None:
                robot.active.handle.cancel_goal_async()
            if task is not None:
                if self._owns(robot, task):
                    self._requeue(task, f'{reason} ({robot.robot_id})')
                elif task.task_type == Task.TYPE_CHARGE:
                    self.dock_owner[task.dock] = None
                    self._finish(task, Task.STATUS_FAILED, log=False)
            robot.active = None
        if robot.queued_task is not None:
            task = self.tasks[robot.queued_task]
            robot.queued_task = None
            self._requeue(task, f'{reason} ({robot.robot_id})')

    def _send_to_charger(self, robot: RobotRecord) -> None:
        free = [(robot.pose.distance_to(pose), name) for name, pose in self.layout.docks.items()
                if self.dock_owner[name] is None]
        if not free:
            return
        _, dock = min(free)
        self.dock_owner[dock] = robot.robot_id
        self._charge_counter += 1
        pose = self.layout.docks[dock]
        task = TaskRecord(
            task_id=f'CHG{self._charge_counter:03d}_{robot.robot_id}', task_type=Task.TYPE_CHARGE,
            pickup=pose, drop=pose, pickup_station=dock, drop_station=dock, priority=5,
            created_s=self.now(), created_stamp=self.get_clock().now().to_msg(), dock=dock)
        self.tasks[task.task_id] = task
        self.get_logger().info(f'{robot.robot_id} battery {robot.status.battery:.0f}% '
                               f'-> charging dock {dock}')
        self._dispatch(robot, task)

    # =================================================================== traffic
    def _traffic_tick(self) -> None:
        now = self.now()
        with self._lock:
            agents = []
            for robot in self.robots.values():
                st = robot.status
                if st is None or not self._robot_alive(robot, now):
                    continue
                pose = robot.pose
                priority = 0.0
                if robot.active is not None:
                    task = self.tasks.get(robot.active.task_id)
                    if task is not None:
                        priority = (self._param('charging_priority')
                                    if task.task_type == Task.TYPE_CHARGE else task.priority)
                moving = st.state in MOVING_STATES
                agents.append(TrafficAgent(robot.robot_id, pose.x, pose.y,
                                           robot.path if moving else (), priority, moving))
            holds, events = self.traffic.update(agents, now)
            for ev in events:
                self.metrics.log_conflict(ev.stamp - (self._start_s or 0.0), ev.kind,
                                          ev.robot_id, ev.zone, list(ev.other_robots))
                self.get_logger().info(f'traffic {ev.kind}: {ev.robot_id} @ {ev.zone} '
                                       f'(holders {list(ev.other_robots)})')
            resend = self._param('traffic_hold_resend_s')
            for rid, hold in holds.items():
                robot = self.robots[rid]
                reported = robot.status.on_hold if robot.status else None
                stale = reported != hold and now - robot.hold_sent_s > resend
                if robot.hold_cmd != hold or stale:
                    client = self._hold_clients[rid]
                    if client.service_is_ready():
                        client.call_async(SetBool.Request(data=hold))
                        robot.hold_cmd = hold
                        robot.hold_sent_s = now

    # ================================================================ publishing
    def _publish_tick(self) -> None:
        stamp = self.get_clock().now().to_msg()
        with self._lock:
            fleet = FleetStatus()
            fleet.header.stamp = stamp
            fleet.header.frame_id = 'map'
            fleet.strategy = self.strategy
            fleet.robots = [r.status for r in self.robots.values() if r.status is not None]
            deliveries = [t for t in self.tasks.values() if t.task_type == Task.TYPE_DELIVERY]
            fleet.tasks_pending = sum(1 for t in deliveries if t.status == Task.STATUS_PENDING)
            fleet.tasks_active = sum(1 for t in deliveries if t.status in (
                Task.STATUS_ASSIGNED, Task.STATUS_IN_PROGRESS))
            fleet.tasks_completed = self.metrics.completed
            fleet.tasks_failed = self.metrics.failed
            fleet.conflicts = self.traffic.conflicts
            self.status_pub.publish(fleet)

            open_tasks = [t for t in deliveries if t.status <= Task.STATUS_IN_PROGRESS]
            done = sorted((t for t in deliveries if t.status > Task.STATUS_IN_PROGRESS),
                          key=lambda t: t.finished_s)[-int(self._param('finished_history')):]
            msg = TaskList()
            msg.header.stamp = stamp
            msg.tasks = [t.to_msg() for t in sorted(open_tasks, key=lambda t: (-t.priority,
                                                                               t.created_s))]
            msg.tasks += [t.to_msg() for t in reversed(done)]
            self.tasks_pub.publish(msg)
            self.marker_pub.publish(self._markers(stamp, open_tasks))

    def _markers(self, stamp, open_tasks: List[TaskRecord]) -> MarkerArray:
        markers = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)
        mid = 0

        def mk(ns: str, mtype: int, rgba, scale) -> Marker:
            nonlocal mid
            mid += 1
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = stamp
            m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
            m.color.r, m.color.g, m.color.b, m.color.a = rgba
            m.scale.x, m.scale.y, m.scale.z = scale
            m.pose.orientation.w = 1.0
            return m

        for table, rgba, ns in ((self.layout.pickups, (0.1, 0.9, 0.1, 0.8), 'pickup'),
                                (self.layout.drops, (0.1, 0.35, 1.0, 0.8), 'drop'),
                                (self.layout.docks, (1.0, 0.85, 0.0, 0.8), 'dock')):
            for name, pose in table.items():
                cube = mk(ns, Marker.CUBE, rgba, (0.5, 0.5, 0.05))
                cube.pose.position.x, cube.pose.position.y = pose.x, pose.y
                markers.markers.append(cube)
                text = mk(ns + '_label', Marker.TEXT_VIEW_FACING, (1.0, 1.0, 1.0, 1.0),
                          (0.0, 0.0, 0.35))
                text.pose.position.x, text.pose.position.y, text.pose.position.z = \
                    pose.x, pose.y, 0.4
                text.text = name
                markers.markers.append(text)

        reservations = self.traffic.reservations()
        for zone in self.layout.zones:
            busy = bool(reservations.get(zone.name))
            m = mk('zones', Marker.CUBE, (0.9, 0.2, 0.2, 0.25) if busy else (0.6, 0.6, 0.6, 0.12),
                   (zone.rect.xmax - zone.rect.xmin, zone.rect.ymax - zone.rect.ymin, 0.02))
            m.pose.position.x = (zone.rect.xmax + zone.rect.xmin) / 2
            m.pose.position.y = (zone.rect.ymax + zone.rect.ymin) / 2
            markers.markers.append(m)

        for task in open_tasks:
            ball = mk('pending_tasks', Marker.SPHERE, (0.1, 0.9, 0.1, 0.9), (0.18, 0.18, 0.18))
            ball.pose.position.x, ball.pose.position.y, ball.pose.position.z = \
                task.pickup.x, task.pickup.y, 0.3 + 0.1 * task.priority
            markers.markers.append(ball)
            if task.robot_id and task.robot_id in self.robots:
                robot = self.robots[task.robot_id]
                idx = self.robot_ids.index(task.robot_id) % len(ROBOT_COLORS)
                line = mk('active_tasks', Marker.LINE_STRIP, (*ROBOT_COLORS[idx], 0.9),
                          (0.04, 0.0, 0.0))
                pts = [robot.pose, task.pickup, task.drop]
                if robot.status and robot.status.state == RobotStatus.STATE_TO_DROP:
                    pts = [robot.pose, task.drop]
                line.points = [Point(x=p.x, y=p.y, z=0.08) for p in pts]
                markers.markers.append(line)
                drop = mk('drop_target', Marker.CYLINDER, (0.1, 0.35, 1.0, 0.9), (0.3, 0.3, 0.1))
                drop.pose.position.x, drop.pose.position.y = task.drop.x, task.drop.y
                markers.markers.append(drop)

        for i, robot in enumerate(self.robots.values()):
            if robot.status is None:
                continue
            pose = robot.pose
            label = mk('robot_labels', Marker.TEXT_VIEW_FACING, (*ROBOT_COLORS[i % 6], 1.0),
                       (0.0, 0.0, 0.3))
            label.pose.position.x, label.pose.position.y, label.pose.position.z = \
                pose.x, pose.y, 0.6
            label.text = f'{robot.robot_id} {robot.status.battery:.0f}%' + \
                (' HOLD' if robot.status.on_hold else '')
            markers.markers.append(label)
        return markers

    def _flush_metrics(self) -> None:
        extra = {'cost_model': self._param('cost_model')}
        if hasattr(self.cost_fn, 'calls'):
            extra.update(planner_calls=self.cost_fn.calls,
                         planner_fallbacks=self.cost_fn.fallbacks)
        self.metrics.flush(self._elapsed(), extra)


def main(args=None) -> None:
    """Run the fleet manager with a multi-threaded executor."""
    rclpy.init(args=args)
    node = FleetManager()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node._flush_metrics()
        node.get_logger().info(f'metrics written to {node.metrics.run_dir}')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
