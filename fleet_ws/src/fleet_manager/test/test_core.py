"""Tests for the task queue, battery model, layout and metrics."""

import csv
import json
import os

import pytest

from fleet_manager.battery import BatteryModel
from fleet_manager.geometry import Pose2D, lookahead_points, path_length, quaternion_to_yaw, \
    yaw_to_quaternion
from fleet_manager.layout import parse_layout
from fleet_manager.metrics import MetricsLogger, TaskRecordRow
from fleet_manager.task_queue import TaskQueue


def test_queue_priority_and_fifo():
    q = TaskQueue()
    q.push('a', 1)
    q.push('b', 3)
    q.push('c', 3)
    q.push('d', 2)
    assert q.ordered() == ['b', 'c', 'd', 'a']
    assert q.pop() == 'b'
    assert q.remove('d') and not q.remove('d')
    assert list(q) == ['c', 'a'] and len(q) == 2 and 'a' in q


def test_queue_reprioritise_and_empty_pop():
    q = TaskQueue()
    q.push('a', 1)
    q.push('b', 2)
    q.push('a', 5)
    assert q.pop() == 'a' and q.pop() == 'b'
    with pytest.raises(IndexError):
        q.pop()


def test_battery_model():
    b = BatteryModel(level=50.0, drain_per_meter=1.0, idle_drain_per_s=0.1, charge_rate_per_s=5.0)
    b.drive(10.0)
    assert b.level == pytest.approx(40.0)
    b.idle(10.0)
    assert b.level == pytest.approx(39.0)
    assert b.range_m(reserve=9.0) == pytest.approx(30.0)
    b.charge(100.0)
    assert b.level == 100.0
    b.drive(1000.0)
    assert b.level == 0.0 and b.depleted


def test_geometry_helpers():
    for yaw in (-2.5, 0.0, 1.2, 3.0):
        assert quaternion_to_yaw(*yaw_to_quaternion(yaw)) == pytest.approx(yaw)
    pts = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (3.0, 0.0)]
    assert path_length(pts) == pytest.approx(3.0)
    assert list(lookahead_points(pts, 0.9, 0.0, 1.5)) == [(1.0, 0.0), (2.0, 0.0)]
    assert Pose2D(0, 0).distance_to(Pose2D(3, 4)) == pytest.approx(5.0)


def test_layout_parsing_from_repository_file():
    here = os.path.dirname(os.path.abspath(__file__))
    path = os.path.join(here, '..', '..', 'fleet_gazebo', 'config', 'warehouse_layout.yaml')
    if not os.path.isfile(path):
        pytest.skip('layout file not available in this checkout')
    import yaml
    with open(path, encoding='utf-8') as handle:
        layout = parse_layout(yaml.safe_load(handle))
    assert len(layout.pickups) == 6 and len(layout.drops) == 4 and len(layout.docks) == 3
    assert layout.bounds.xmax - layout.bounds.xmin == pytest.approx(20.0)
    assert layout.bounds.ymax - layout.bounds.ymin == pytest.approx(15.0)
    for pose in [*layout.pickups.values(), *layout.drops.values(), *layout.docks.values()]:
        assert layout.bounds.contains(pose.x, pose.y)
        assert not any(z.rect.contains(pose.x, pose.y) for z in layout.zones)
    assert layout.station('D2') == layout.drops['D2']


def test_metrics_logger(tmp_path):
    m = MetricsLogger(str(tmp_path / 'run'), 'greedy', ['robot1', 'robot2'])
    m.log_task(TaskRecordRow('T1', 'greedy', 2, 'robot1', 'P1', 'D1', 'completed',
                             0.0, 1.0, 2.0, 32.0, 12.5, 0))
    m.log_task(TaskRecordRow('T2', 'greedy', 1, 'robot2', 'P2', 'D2', 'failed',
                             0.0, 1.0, 2.0, 50.0, 3.0, 3))
    m.log_conflict(5.0, 'yield', 'robot2', 'aisle_SW', ['robot1'])
    m.add_time('robot1', 'idle', 10.0)
    m.add_time('robot2', 'idle', 20.0)
    m.set_distance('robot1', 12.5)
    m.flush(60.0)
    summary = json.loads((tmp_path / 'run' / 'summary.json').read_text())
    assert summary['tasks_completed'] == 1 and summary['tasks_failed'] == 1
    assert summary['mean_completion_time_s'] == pytest.approx(32.0)
    assert summary['throughput_per_min'] == pytest.approx(1.0)
    assert summary['conflicts'] == 1 and summary['mean_idle_time_s'] == pytest.approx(15.0)
    with open(tmp_path / 'run' / 'tasks.csv', newline='') as handle:
        rows = list(csv.DictReader(handle))
    assert rows[0]['wait_time_s'] == '2.0' and rows[0]['execution_time_s'] == '30.0'
