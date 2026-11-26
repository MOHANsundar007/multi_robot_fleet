"""Fast offline benchmark of the allocation strategies (no Gazebo needed).

A kinematic discrete-time simulation that reuses the *same* allocation,
battery, traffic-reservation and metrics code as the ROS nodes. Travel costs
are A* path lengths on the warehouse occupancy map (the offline analogue of
Nav2's ComputePathToPose), robots follow those paths at constant speed, and the
task stream is identical (seeded) for every strategy.

It writes run directories in the same format as the ROS fleet_manager, so
``compare_strategies`` can plot either kind of run::

    ros2 run fleet_manager offline_benchmark --robots 3 --duration 1800 --seeds 1 2 3
    ros2 run fleet_manager compare_strategies --root ~/.ros/fleet_benchmark --out results
"""

from __future__ import annotations

import argparse
import heapq
import json
import math
import os
import random
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import yaml

from fleet_manager.allocation import (STRATEGIES, AllocationConfig, RobotCandidate,
                                      TaskCandidate, allocate, needs_charge)
from fleet_manager.battery import BatteryModel
from fleet_manager.geometry import Pose2D, path_length
from fleet_manager.layout import WarehouseLayout, load_layout
from fleet_manager.metrics import MetricsLogger, TaskRecordRow
from fleet_manager.traffic import TrafficAgent, TrafficController

Cell = Tuple[int, int]


class GridPlanner:
    """8-connected A* on an inflated, down-sampled occupancy grid."""

    def __init__(self, map_yaml: str, resolution: float = 0.1, inflation_m: float = 0.3) -> None:
        """Load a map_server style map and prepare the planning grid."""
        with open(map_yaml, 'r', encoding='utf-8') as handle:
            meta = yaml.safe_load(handle)
        image = os.path.join(os.path.dirname(map_yaml), meta['image'])
        width, height, pixels = _read_pgm(image)
        src_res = float(meta['resolution'])
        self.ox, self.oy = float(meta['origin'][0]), float(meta['origin'][1])
        self.res = resolution
        factor = max(1, int(round(resolution / src_res)))
        self.w, self.h = width // factor, height // factor
        occupied = [[False] * self.w for _ in range(self.h)]
        free_thresh = 254 * (1.0 - float(meta.get('free_thresh', 0.25)))
        for j in range(self.h):
            for i in range(self.w):
                blocked = False
                for dj in range(factor):
                    row = height - 1 - (j * factor + dj)
                    for di in range(factor):
                        if pixels[row * width + i * factor + di] < free_thresh:
                            blocked = True
                            break
                    if blocked:
                        break
                occupied[j][i] = blocked
        r = int(math.ceil(inflation_m / resolution))
        self.blocked = [[False] * self.w for _ in range(self.h)]
        for j in range(self.h):
            for i in range(self.w):
                if occupied[j][i]:
                    for dj in range(-r, r + 1):
                        for di in range(-r, r + 1):
                            if di * di + dj * dj <= r * r and 0 <= j + dj < self.h \
                                    and 0 <= i + di < self.w:
                                self.blocked[j + dj][i + di] = True
        self._cache: Dict[Tuple[Cell, Cell], Optional[List[Tuple[float, float]]]] = {}

    def to_cell(self, x: float, y: float) -> Cell:
        """World -> grid cell."""
        return int((x - self.ox) / self.res), int((y - self.oy) / self.res)

    def to_world(self, c: Cell) -> Tuple[float, float]:
        """Grid cell -> world (cell centre)."""
        return self.ox + (c[0] + 0.5) * self.res, self.oy + (c[1] + 0.5) * self.res

    def _free(self, c: Cell) -> bool:
        return 0 <= c[0] < self.w and 0 <= c[1] < self.h and not self.blocked[c[1]][c[0]]

    def _nearest_free(self, c: Cell) -> Optional[Cell]:
        if self._free(c):
            return c
        for radius in range(1, 8):
            for di in range(-radius, radius + 1):
                for dj in range(-radius, radius + 1):
                    cand = (c[0] + di, c[1] + dj)
                    if self._free(cand):
                        return cand
        return None

    def plan(self, start: Pose2D, goal: Pose2D) -> Optional[List[Tuple[float, float]]]:
        """Return a world-frame path or None if unreachable."""
        s = self._nearest_free(self.to_cell(start.x, start.y))
        g = self._nearest_free(self.to_cell(goal.x, goal.y))
        if s is None or g is None:
            return None
        key = (s, g)
        if key not in self._cache:
            cells = self._astar(s, g)
            self._cache[key] = None if cells is None else [self.to_world(c) for c in cells]
        path = self._cache[key]
        if path is None:
            return None
        return [(start.x, start.y)] + path[1:-1] + [(goal.x, goal.y)]

    def cost(self, start: Pose2D, goal: Pose2D) -> float:
        """Return the path length or inf."""
        path = self.plan(start, goal)
        return math.inf if path is None else path_length(path)

    def _astar(self, s: Cell, g: Cell) -> Optional[List[Cell]]:
        steps = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
                 (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)),
                 (-1, 1, math.sqrt(2)), (-1, -1, math.sqrt(2))]
        open_set = [(0.0, s)]
        came: Dict[Cell, Cell] = {}
        best = {s: 0.0}
        while open_set:
            _, cur = heapq.heappop(open_set)
            if cur == g:
                out = [cur]
                while cur in came:
                    cur = came[cur]
                    out.append(cur)
                return out[::-1]
            base = best[cur]
            for dx, dy, w in steps:
                nxt = (cur[0] + dx, cur[1] + dy)
                if not self._free(nxt):
                    continue
                cand = base + w
                if cand < best.get(nxt, math.inf):
                    best[nxt] = cand
                    came[nxt] = cur
                    h = math.hypot(g[0] - nxt[0], g[1] - nxt[1])
                    heapq.heappush(open_set, (cand + h, nxt))
        return None


def _read_pgm(path: str) -> Tuple[int, int, bytes]:
    with open(path, 'rb') as handle:
        data = handle.read()
    tokens: List[bytes] = []
    idx = 0
    while len(tokens) < 4:
        while data[idx:idx + 1].isspace():
            idx += 1
        if data[idx:idx + 1] == b'#':
            idx = data.index(b'\n', idx) + 1
            continue
        start = idx
        while not data[idx:idx + 1].isspace():
            idx += 1
        tokens.append(data[start:idx])
    if tokens[0] != b'P5':
        raise ValueError('only binary PGM (P5) maps are supported')
    width, height = int(tokens[1]), int(tokens[2])
    return width, height, data[idx + 1: idx + 1 + width * height]


@dataclass
class SimTask:
    """Task in the offline simulation."""

    task_id: str
    pickup_name: str
    drop_name: str
    pickup: Pose2D
    drop: Pose2D
    priority: int
    created: float
    assigned: float = 0.0
    started: float = 0.0
    robot: str = ''
    distance: float = 0.0


@dataclass
class SimRobot:
    """Robot in the offline simulation."""

    robot_id: str
    pose: Pose2D
    battery: BatteryModel
    state: str = 'IDLE'
    task: Optional[SimTask] = None
    queued: Optional[SimTask] = None
    path: List[Tuple[float, float]] = field(default_factory=list)
    dwell_until: float = 0.0
    dock: str = ''
    distance: float = 0.0
    held: bool = False


@dataclass
class BenchmarkConfig:
    """Parameters of one offline run (defaults mirror fleet_bringup/config/*.yaml)."""

    strategy: str = 'hungarian'
    num_robots: int = 3
    duration_s: float = 1800.0
    dt: float = 0.5
    task_period_s: float = 180.0
    task_batch: int = 3
    max_pending: int = 8
    seed: int = 1
    speed: float = 0.2
    load_time_s: float = 3.0
    unload_time_s: float = 3.0
    allocation_period_s: float = 2.0
    low_battery: float = 20.0
    charge_full: float = 95.0
    drain_per_meter: float = 0.5
    charge_rate: float = 2.0
    priority_weights: Sequence[float] = (0.5, 0.25, 0.15, 0.07, 0.03)
    spawn: Sequence[Tuple[float, float, float]] = (
        (-3.0, 5.6, -1.5708), (0.0, 5.6, -1.5708), (3.0, 5.6, -1.5708),
        (-6.5, -6.2, 0.0), (6.5, -6.2, 3.1416))
    initial_battery: Sequence[float] = (100.0, 85.0, 70.0, 95.0, 60.0)


def run(layout: WarehouseLayout, planner: GridPlanner, cfg: BenchmarkConfig,
        out_dir: str) -> dict:
    """Simulate one strategy and return the summary dictionary."""
    rng = random.Random(cfg.seed)
    robots = [SimRobot(f'robot{i + 1}', Pose2D(*cfg.spawn[i]),
                       BatteryModel(cfg.initial_battery[i % len(cfg.initial_battery)],
                                    cfg.drain_per_meter, 0.005, cfg.charge_rate))
              for i in range(cfg.num_robots)]
    metrics = MetricsLogger(out_dir, cfg.strategy, [r.robot_id for r in robots])
    traffic = TrafficController(layout.zones)
    docks: Dict[str, Optional[str]] = {d: None for d in layout.docks}
    config = AllocationConfig(battery_per_meter=cfg.drain_per_meter,
                              dock_distance_fn=lambda p: min(p.distance_to(d)
                                                             for d in layout.docks.values()))
    pending: Dict[str, SimTask] = {}
    counter = 0
    next_task_t = 10.0
    next_alloc_t = 0.0
    pickups, drops = sorted(layout.pickups), sorted(layout.drops)

    def cost_fn(_robot: RobotCandidate, start: Pose2D, goal: Pose2D) -> float:
        return planner.cost(start, goal)

    def go(robot: SimRobot, target: Pose2D, state: str) -> None:
        robot.path = planner.plan(robot.pose, target) or [(target.x, target.y)]
        robot.state = state

    def start_task(robot: SimRobot, task: SimTask, t: float) -> None:
        robot.task, task.robot, task.started = task, robot.robot_id, t
        go(robot, task.pickup, 'TO_PICKUP')

    t = 0.0
    while t < cfg.duration_s:
        # ---- task generation (same seeded stream for every strategy) ----
        if t >= next_task_t:
            next_task_t += cfg.task_period_s
            for _ in range(cfg.task_batch):
                # Always draw, so the random stream stays aligned across strategies.
                pn, dn = rng.choice(pickups), rng.choice(drops)
                prio = rng.choices(range(1, 6), cfg.priority_weights)[0]
                if len(pending) < cfg.max_pending:
                    counter += 1
                    tid = f'T{counter:04d}'
                    pending[tid] = SimTask(tid, pn, dn, layout.pickups[pn], layout.drops[dn],
                                           prio, t)

        # ---- allocation ----
        if t >= next_alloc_t and pending:
            next_alloc_t = t + cfg.allocation_period_s
            cands = []
            for r in robots:
                if r.state == 'IDLE' and r.queued is None and r.battery.level >= cfg.low_battery:
                    cands.append(RobotCandidate(r.robot_id, r.pose, r.battery.level, True))
                elif (cfg.strategy == 'auction' and r.task is not None and r.queued is None
                      and r.state in ('TO_PICKUP', 'LOADING', 'TO_DROP', 'UNLOADING')):
                    rem = path_length([(r.pose.x, r.pose.y)] + r.path)
                    if r.state in ('TO_PICKUP', 'LOADING'):
                        rem += r.task.pickup.distance_to(r.task.drop) * 1.2
                    cands.append(RobotCandidate(r.robot_id, r.pose, r.battery.level, False,
                                                available_pose=r.task.drop, remaining_cost=rem))
            tasks = [TaskCandidate(k.task_id, k.pickup, k.drop, k.priority, t - k.created)
                     for k in pending.values()]
            by_id = {r.robot_id: r for r in robots}
            for a in allocate(cfg.strategy, cands, tasks, cost_fn, config):
                task = pending.pop(a.task_id)
                task.assigned = t
                robot = by_id[a.robot_id]
                if a.queued:
                    robot.queued = task
                else:
                    start_task(robot, task, t)

        # ---- traffic ----
        agents = [TrafficAgent(r.robot_id, r.pose.x, r.pose.y, r.path,
                               (r.task.priority if r.task else 6.0),
                               r.state in ('TO_PICKUP', 'TO_DROP', 'TO_CHARGER'))
                  for r in robots]
        holds, events = traffic.update(agents, t)
        for ev in events:
            metrics.log_conflict(ev.stamp, ev.kind, ev.robot_id, ev.zone, list(ev.other_robots))

        # ---- robot dynamics ----
        for r in robots:
            r.held = holds.get(r.robot_id, False)
            category = {'IDLE': 'idle', 'CHARGING': 'charging',
                        'TO_CHARGER': 'charging'}.get(r.state, 'busy')
            metrics.add_time(r.robot_id, category, cfg.dt)
            if r.state in ('TO_PICKUP', 'TO_DROP', 'TO_CHARGER') and not r.held:
                budget = cfg.speed * cfg.dt
                while budget > 1e-9 and r.path:
                    tx, ty = r.path[0]
                    d = math.hypot(tx - r.pose.x, ty - r.pose.y)
                    if d <= budget:
                        r.pose = Pose2D(tx, ty, math.atan2(ty - r.pose.y, tx - r.pose.x))
                        r.path.pop(0)
                        budget -= d
                        moved = d
                    else:
                        f = budget / d
                        r.pose = Pose2D(r.pose.x + f * (tx - r.pose.x),
                                        r.pose.y + f * (ty - r.pose.y),
                                        math.atan2(ty - r.pose.y, tx - r.pose.x))
                        moved, budget = budget, 0.0
                    r.distance += moved
                    r.battery.drive(moved)
                    if r.task:
                        r.task.distance += moved
                if not r.path:
                    if r.state == 'TO_PICKUP':
                        r.state, r.dwell_until = 'LOADING', t + cfg.load_time_s
                    elif r.state == 'TO_DROP':
                        r.state, r.dwell_until = 'UNLOADING', t + cfg.unload_time_s
                    else:
                        r.state = 'CHARGING'
                        metrics.add_charge(r.robot_id)
            elif r.state == 'LOADING' and t >= r.dwell_until:
                go(r, r.task.drop, 'TO_DROP')
            elif r.state == 'UNLOADING' and t >= r.dwell_until:
                k = r.task
                metrics.log_task(TaskRecordRow(k.task_id, cfg.strategy, k.priority, r.robot_id,
                                               k.pickup_name, k.drop_name, 'completed',
                                               k.created, k.assigned, k.started, t + cfg.dt,
                                               round(k.distance, 2), 0))
                r.task, r.state = None, 'IDLE'
            elif r.state == 'CHARGING':
                r.battery.charge(cfg.dt)
                if r.battery.level >= cfg.charge_full:
                    docks[r.dock], r.dock, r.state = None, '', 'IDLE'
            elif r.state == 'IDLE':
                r.battery.idle(cfg.dt)
                if r.queued is not None:
                    task, r.queued = r.queued, None
                    if r.battery.level < cfg.low_battery:
                        pending[task.task_id] = task
                    else:
                        start_task(r, task, t)
                elif needs_charge(RobotCandidate(r.robot_id, r.pose, r.battery.level),
                                  [TaskCandidate(k.task_id, k.pickup, k.drop, k.priority)
                                   for k in pending.values()], config, cfg.low_battery):
                    free = [(r.pose.distance_to(p), n) for n, p in layout.docks.items()
                            if docks[n] is None]
                    if free:
                        _, dock = min(free)
                        docks[dock], r.dock = r.robot_id, dock
                        go(r, layout.docks[dock], 'TO_CHARGER')
        t += cfg.dt

    for r in robots:
        metrics.set_distance(r.robot_id, r.distance)
    metrics.flush(cfg.duration_s, {'mode': 'offline', 'seed': cfg.seed,
                                   'tasks_unfinished': len(pending) + sum(
                                       1 for r in robots if r.task is not None)})
    with open(os.path.join(out_dir, 'summary.json'), 'r', encoding='utf-8') as handle:
        return json.load(handle)


def _default_paths() -> Tuple[str, str]:
    try:
        from ament_index_python.packages import get_package_share_directory
        layout = os.path.join(get_package_share_directory('fleet_gazebo'), 'config',
                              'warehouse_layout.yaml')
        map_yaml = os.path.join(get_package_share_directory('fleet_navigation'), 'maps',
                                'warehouse.yaml')
        return layout, map_yaml
    except Exception:  # noqa: BLE001 - running from a source checkout without ROS
        src = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
        return (os.path.join(src, 'fleet_gazebo', 'config', 'warehouse_layout.yaml'),
                os.path.join(src, 'fleet_navigation', 'maps', 'warehouse.yaml'))


def main(argv: Optional[Sequence[str]] = None) -> None:
    """CLI entry point."""
    layout_default, map_default = _default_paths()
    parser = argparse.ArgumentParser(description='Offline comparison of allocation strategies')
    parser.add_argument('--layout', default=layout_default)
    parser.add_argument('--map', default=map_default)
    parser.add_argument('--robots', type=int, default=3)
    parser.add_argument('--duration', type=float, default=1800.0, help='simulated seconds')
    parser.add_argument('--task-period', type=float, default=180.0)
    parser.add_argument('--task-batch', type=int, default=3, help='tasks released per period')
    parser.add_argument('--seeds', type=int, nargs='+', default=[1, 2, 3])
    parser.add_argument('--strategies', nargs='+', default=list(STRATEGIES))
    parser.add_argument('--out', default=os.path.expanduser('~/.ros/fleet_benchmark'))
    args = parser.parse_args(argv)

    layout = load_layout(args.layout)
    planner = GridPlanner(args.map)
    for seed in args.seeds:
        for strategy in args.strategies:
            cfg = BenchmarkConfig(strategy=strategy, num_robots=args.robots,
                                  duration_s=args.duration, task_period_s=args.task_period,
                                  task_batch=args.task_batch,
                                  seed=seed)
            out = os.path.join(args.out, f'{strategy}_{args.robots}r_seed{seed}')
            s = run(layout, planner, cfg, out)
            print(f"{strategy:9s} seed={seed} completed={s['tasks_completed']:3d} "
                  f"mean_time={s['mean_completion_time_s']}s dist={s['total_distance_m']}m "
                  f"conflicts={s['conflicts']}")
    print(f'runs written to {args.out}')


if __name__ == '__main__':
    main()
