"""CSV metrics logging for fleet runs (shared by the ROS node and the offline benchmark).

A run directory contains::

    summary.json     strategy, robots, duration and headline numbers
    tasks.csv        one row per finished (completed / failed / cancelled) task
    robots.csv       per-robot idle / busy / charging time, distance, tasks
    conflicts.csv    traffic events (yield, deadlock, timeout)
"""

from __future__ import annotations

import csv
import json
import os
import threading
import time
from dataclasses import asdict, dataclass, field
from typing import Dict, List, Optional

TASK_FIELDS = ['task_id', 'strategy', 'priority', 'robot_id', 'pickup', 'drop', 'status',
               'created_s', 'assigned_s', 'started_s', 'finished_s', 'wait_time_s',
               'execution_time_s', 'completion_time_s', 'distance_m', 'retries']
ROBOT_FIELDS = ['robot_id', 'idle_time_s', 'busy_time_s', 'charging_time_s', 'error_time_s',
                'distance_m', 'tasks_completed', 'charges']
CONFLICT_FIELDS = ['stamp_s', 'kind', 'robot_id', 'zone', 'other_robots']


@dataclass
class RobotStats:
    """Accumulated per-robot statistics."""

    robot_id: str
    idle_time_s: float = 0.0
    busy_time_s: float = 0.0
    charging_time_s: float = 0.0
    error_time_s: float = 0.0
    distance_m: float = 0.0
    tasks_completed: int = 0
    charges: int = 0


@dataclass
class TaskRecordRow:
    """One finished task."""

    task_id: str
    strategy: str
    priority: int
    robot_id: str
    pickup: str
    drop: str
    status: str
    created_s: float
    assigned_s: float
    started_s: float
    finished_s: float
    distance_m: float
    retries: int
    wait_time_s: float = field(init=False)
    execution_time_s: float = field(init=False)
    completion_time_s: float = field(init=False)

    def __post_init__(self) -> None:
        """Derive the timing columns."""
        start = self.started_s if self.started_s > 0 else self.finished_s
        self.wait_time_s = round(max(0.0, start - self.created_s), 3)
        self.execution_time_s = round(max(0.0, self.finished_s - start), 3)
        self.completion_time_s = round(max(0.0, self.finished_s - self.created_s), 3)


class MetricsLogger:
    """Thread-safe CSV writer for one run."""

    def __init__(self, run_dir: str, strategy: str, robot_ids: List[str]) -> None:
        """Create the run directory and the CSV headers."""
        self.run_dir = os.path.expanduser(run_dir)
        os.makedirs(self.run_dir, exist_ok=True)
        self.strategy = strategy
        self.robots: Dict[str, RobotStats] = {r: RobotStats(r) for r in robot_ids}
        self._lock = threading.Lock()
        self._wall_start = time.time()
        self.completed = 0
        self.failed = 0
        self.cancelled = 0
        self.conflicts = 0
        self.completion_times: List[float] = []
        self._task_path = os.path.join(self.run_dir, 'tasks.csv')
        self._conf_path = os.path.join(self.run_dir, 'conflicts.csv')
        for path, fields in ((self._task_path, TASK_FIELDS), (self._conf_path, CONFLICT_FIELDS)):
            with open(path, 'w', newline='', encoding='utf-8') as handle:
                csv.writer(handle).writerow(fields)

    def log_task(self, row: TaskRecordRow) -> None:
        """Append a finished task."""
        with self._lock:
            if row.status == 'completed':
                self.completed += 1
                self.completion_times.append(row.completion_time_s)
                if row.robot_id in self.robots:
                    self.robots[row.robot_id].tasks_completed += 1
            elif row.status == 'failed':
                self.failed += 1
            else:
                self.cancelled += 1
            data = asdict(row)
            with open(self._task_path, 'a', newline='', encoding='utf-8') as handle:
                csv.DictWriter(handle, TASK_FIELDS).writerow({k: data[k] for k in TASK_FIELDS})

    def log_conflict(self, stamp_s: float, kind: str, robot_id: str, zone: str,
                     others: List[str]) -> None:
        """Append a traffic event."""
        with self._lock:
            if kind == 'yield':
                self.conflicts += 1
            with open(self._conf_path, 'a', newline='', encoding='utf-8') as handle:
                csv.writer(handle).writerow([round(stamp_s, 3), kind, robot_id, zone,
                                             ' '.join(others)])

    def add_time(self, robot_id: str, category: str, seconds: float) -> None:
        """Accumulate ``seconds`` into idle / busy / charging / error time."""
        with self._lock:
            stats = self.robots.setdefault(robot_id, RobotStats(robot_id))
            attr = f'{category}_time_s'
            setattr(stats, attr, getattr(stats, attr) + max(0.0, seconds))

    def set_distance(self, robot_id: str, meters: float) -> None:
        """Record the total distance a robot has driven."""
        with self._lock:
            self.robots.setdefault(robot_id, RobotStats(robot_id)).distance_m = meters

    def add_charge(self, robot_id: str) -> None:
        """Count a charging session."""
        with self._lock:
            self.robots.setdefault(robot_id, RobotStats(robot_id)).charges += 1

    def flush(self, sim_duration_s: float, extra: Optional[dict] = None) -> None:
        """Rewrite robots.csv and summary.json."""
        with self._lock:
            with open(os.path.join(self.run_dir, 'robots.csv'), 'w', newline='',
                      encoding='utf-8') as handle:
                writer = csv.DictWriter(handle, ROBOT_FIELDS)
                writer.writeheader()
                for stats in self.robots.values():
                    row = asdict(stats)
                    writer.writerow({k: (round(v, 3) if isinstance(v, float) else v)
                                     for k, v in row.items()})
            times = sorted(self.completion_times)
            total_distance = sum(s.distance_m for s in self.robots.values())
            total_idle = sum(s.idle_time_s for s in self.robots.values())
            summary = {
                'strategy': self.strategy,
                'num_robots': len(self.robots),
                'sim_duration_s': round(sim_duration_s, 1),
                'wall_duration_s': round(time.time() - self._wall_start, 1),
                'tasks_completed': self.completed,
                'tasks_failed': self.failed,
                'tasks_cancelled': self.cancelled,
                'throughput_per_min': round(60.0 * self.completed / sim_duration_s, 3)
                if sim_duration_s > 0 else 0.0,
                'mean_completion_time_s': round(sum(times) / len(times), 2) if times else None,
                'median_completion_time_s': round(times[len(times) // 2], 2) if times else None,
                'total_distance_m': round(total_distance, 2),
                'distance_per_task_m': round(total_distance / self.completed, 2)
                if self.completed else None,
                'mean_idle_time_s': round(total_idle / max(1, len(self.robots)), 2),
                'conflicts': self.conflicts,
            }
            if extra:
                summary.update(extra)
            with open(os.path.join(self.run_dir, 'summary.json'), 'w', encoding='utf-8') as handle:
                json.dump(summary, handle, indent=2)
