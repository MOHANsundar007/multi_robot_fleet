"""Task allocation strategies (pure Python, unit-tested, no ROS dependency).

Three strategies share one interface::

    assignments = allocate(strategy, robots, tasks, cost_fn, config)

* ``greedy``    - tasks in priority order, each takes the cheapest free robot.
* ``hungarian`` - optimal one-to-one assignment of free robots to the top-K
                  tasks (``scipy.optimize.linear_sum_assignment``) on a
                  priority-adjusted cost matrix.
* ``auction``   - sequential single-item auction. Free *and* busy robots bid;
                  a busy robot bids its remaining work plus the trip from its
                  current drop-off, so a robot about to finish nearby can win
                  over an idle one far away (the task is queued on it).

``cost_fn(robot, start, goal)`` returns the travel cost in metres. In the ROS
node it is the length of the Nav2 ``ComputePathToPose`` plan; ``math.inf``
means unreachable.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Sequence

import numpy as np
from scipy.optimize import linear_sum_assignment

from fleet_manager.geometry import Pose2D

STRATEGIES = ('greedy', 'hungarian', 'auction')
INFEASIBLE = 1.0e9


@dataclass
class RobotCandidate:
    """A robot that can take part in allocation."""

    robot_id: str
    pose: Pose2D
    battery: float
    idle: bool = True
    # Busy robots (auction only): where they will be free and how much work is left.
    available_pose: Optional[Pose2D] = None
    remaining_cost: float = 0.0


@dataclass
class TaskCandidate:
    """A pending task."""

    task_id: str
    pickup: Pose2D
    drop: Pose2D
    priority: int = 1
    age_s: float = 0.0


@dataclass(frozen=True)
class Assignment:
    """Result of allocation: ``robot_id`` should execute ``task_id``."""

    robot_id: str
    task_id: str
    cost: float
    queued: bool = False   # True when given to a busy robot (auction)


@dataclass
class AllocationConfig:
    """Tunable allocation weights (loaded from ROS parameters)."""

    priority_weight: float = 4.0       # metres of detour one priority level is worth
    age_weight: float = 0.02           # metres per second a task has waited
    max_tasks_per_round: int = 8       # top-K tasks considered by Hungarian
    battery_bid_weight: float = 0.05   # auction: metres per % of missing battery
    allow_busy_bidders: bool = True    # auction: busy robots may win queued tasks
    # Energy model used for feasibility checks.
    battery_per_meter: float = 0.5     # % per metre
    battery_reserve: float = 10.0      # % that must remain after task + trip to a dock
    dock_distance_fn: Optional[Callable[[Pose2D], float]] = field(default=None, repr=False)


CostFn = Callable[[RobotCandidate, Pose2D, Pose2D], float]


def task_order(tasks: Sequence[TaskCandidate]) -> List[TaskCandidate]:
    """Sort tasks by descending priority, then by age (oldest first)."""
    return sorted(tasks, key=lambda t: (-t.priority, -t.age_s, t.task_id))


def is_feasible(robot: RobotCandidate, task: TaskCandidate, cost_to_pickup: float,
                config: AllocationConfig, start_battery: Optional[float] = None) -> bool:
    """Return True if ``robot`` can finish ``task`` and still reach a dock."""
    if not math.isfinite(cost_to_pickup):
        return False
    battery = robot.battery if start_battery is None else start_battery
    carry = task.pickup.distance_to(task.drop) * 1.3  # rough detour factor
    to_dock = config.dock_distance_fn(task.drop) * 1.3 if config.dock_distance_fn else 0.0
    energy = (cost_to_pickup + carry + to_dock) * config.battery_per_meter
    return battery - energy >= config.battery_reserve


def needs_charge(robot: RobotCandidate, tasks: Sequence[TaskCandidate],
                 config: AllocationConfig, low_threshold: float,
                 detour_factor: float = 1.3) -> bool:
    """Return True if an idle robot should go to a dock.

    Either the battery is below ``low_threshold`` or there are pending tasks but
    the robot cannot afford any of them (estimated with a Euclidean detour
    factor) - without this rule such a robot would idle forever above the
    threshold while tasks wait.
    """
    if robot.battery < low_threshold:
        return True
    if not tasks:
        return False
    return not any(is_feasible(robot, t, robot.pose.distance_to(t.pickup) * detour_factor, config)
                   for t in tasks)


def _start_pose(robot: RobotCandidate) -> Pose2D:
    if not robot.idle and robot.available_pose is not None:
        return robot.available_pose
    return robot.pose


def greedy_allocate(robots: Sequence[RobotCandidate], tasks: Sequence[TaskCandidate],
                    cost_fn: CostFn, config: AllocationConfig) -> List[Assignment]:
    """Assign each task (highest priority first) to the nearest free robot."""
    free = [r for r in robots if r.idle]
    result: List[Assignment] = []
    for task in task_order(tasks):
        if not free:
            break
        best: Optional[RobotCandidate] = None
        best_cost = math.inf
        for robot in free:
            cost = cost_fn(robot, robot.pose, task.pickup)
            if cost < best_cost and is_feasible(robot, task, cost, config):
                best, best_cost = robot, cost
        if best is not None:
            result.append(Assignment(best.robot_id, task.task_id, best_cost))
            free.remove(best)
    return result


def build_cost_matrix(robots: Sequence[RobotCandidate], tasks: Sequence[TaskCandidate],
                      cost_fn: CostFn, config: AllocationConfig) -> np.ndarray:
    """Return the priority-adjusted (robots x tasks) cost matrix used by Hungarian."""
    matrix = np.full((len(robots), len(tasks)), INFEASIBLE, dtype=float)
    for i, robot in enumerate(robots):
        for j, task in enumerate(tasks):
            cost = cost_fn(robot, robot.pose, task.pickup)
            if is_feasible(robot, task, cost, config):
                matrix[i, j] = (cost - config.priority_weight * task.priority
                                - config.age_weight * task.age_s)
    return matrix


def hungarian_allocate(robots: Sequence[RobotCandidate], tasks: Sequence[TaskCandidate],
                       cost_fn: CostFn, config: AllocationConfig) -> List[Assignment]:
    """Globally optimal assignment of free robots to the top-K tasks."""
    free = [r for r in robots if r.idle]
    considered = task_order(tasks)[:max(1, config.max_tasks_per_round)]
    if not free or not considered:
        return []
    matrix = build_cost_matrix(free, considered, cost_fn, config)
    rows, cols = linear_sum_assignment(matrix)
    result = []
    for i, j in zip(rows, cols):
        if matrix[i, j] >= INFEASIBLE / 2:
            continue
        raw = cost_fn(free[i], free[i].pose, considered[j].pickup)
        result.append(Assignment(free[i].robot_id, considered[j].task_id, raw))
    return result


def auction_allocate(robots: Sequence[RobotCandidate], tasks: Sequence[TaskCandidate],
                     cost_fn: CostFn, config: AllocationConfig) -> List[Assignment]:
    """Sequential single-item auction; every robot wins at most one task per round."""
    bidders = [r for r in robots if r.idle or (config.allow_busy_bidders
                                               and r.available_pose is not None)]
    result: List[Assignment] = []
    for task in task_order(tasks):
        if not bidders:
            break
        best: Optional[RobotCandidate] = None
        best_bid = math.inf
        best_travel = math.inf
        for robot in bidders:
            start = _start_pose(robot)
            travel = cost_fn(robot, start, task.pickup)
            # A busy robot spends battery on its current job first.
            battery = robot.battery - robot.remaining_cost * config.battery_per_meter
            if not is_feasible(robot, task, travel, config, start_battery=battery):
                continue
            bid = (robot.remaining_cost + travel
                   + config.battery_bid_weight * (100.0 - robot.battery))
            if bid < best_bid or (bid == best_bid and best is not None
                                  and robot.robot_id < best.robot_id):
                best, best_bid, best_travel = robot, bid, travel
        if best is not None:
            result.append(Assignment(best.robot_id, task.task_id, best_travel,
                                     queued=not best.idle))
            bidders.remove(best)
    return result


_DISPATCH: Dict[str, Callable[..., List[Assignment]]] = {
    'greedy': greedy_allocate,
    'hungarian': hungarian_allocate,
    'auction': auction_allocate,
}


def allocate(strategy: str, robots: Sequence[RobotCandidate], tasks: Sequence[TaskCandidate],
             cost_fn: CostFn, config: Optional[AllocationConfig] = None) -> List[Assignment]:
    """Run the named allocation strategy."""
    try:
        func = _DISPATCH[strategy]
    except KeyError as exc:
        raise ValueError(f'unknown strategy {strategy!r}; choose from {STRATEGIES}') from exc
    return func(robots, tasks, cost_fn, config or AllocationConfig())


def euclidean_cost(_robot: RobotCandidate, start: Pose2D, goal: Pose2D) -> float:
    """Straight-line cost (fallback when no planner is available)."""
    return start.distance_to(goal)
