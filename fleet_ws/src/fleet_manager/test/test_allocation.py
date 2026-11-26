"""Unit tests for the allocation strategies."""

import math

import pytest

from fleet_manager.allocation import (AllocationConfig, RobotCandidate, TaskCandidate,
                                      allocate, auction_allocate, build_cost_matrix,
                                      euclidean_cost, greedy_allocate, hungarian_allocate,
                                      is_feasible, needs_charge, task_order)
from fleet_manager.geometry import Pose2D


def robot(rid, x, y, battery=100.0, idle=True, **kw):
    return RobotCandidate(rid, Pose2D(x, y), battery, idle=idle, **kw)


def task(tid, px, py, dx=0.0, dy=0.0, priority=1, age=0.0):
    return TaskCandidate(tid, Pose2D(px, py), Pose2D(dx, dy), priority, age)


CFG = AllocationConfig(priority_weight=0.0, age_weight=0.0, battery_per_meter=0.0)


def as_map(assignments):
    return {a.robot_id: a.task_id for a in assignments}


def test_task_order_priority_then_age():
    tasks = [task('a', 0, 0, priority=1, age=50), task('b', 0, 0, priority=3),
             task('c', 0, 0, priority=1, age=90)]
    assert [t.task_id for t in task_order(tasks)] == ['b', 'c', 'a']


def test_greedy_picks_nearest_robot():
    robots = [robot('r1', 0, 0), robot('r2', 10, 0)]
    result = greedy_allocate(robots, [task('t1', 9, 0)], euclidean_cost, CFG)
    assert as_map(result) == {'r2': 't1'}
    assert result[0].cost == pytest.approx(1.0)


def test_greedy_is_myopic_and_hungarian_is_optimal():
    # Classic counter-example: greedy serves t1 with r2 (cost 1) and leaves r1
    # to travel 9 m to t2, total 10. The optimum is 2 + 2 = 4.
    robots = [robot('r1', 0, 0), robot('r2', 3, 0)]
    tasks = [task('t1', 2, 0, priority=2), task('t2', 5, 0, priority=1)]
    g = greedy_allocate(robots, tasks, euclidean_cost, CFG)
    h = hungarian_allocate(robots, tasks, euclidean_cost, CFG)
    assert as_map(g) == {'r2': 't1', 'r1': 't2'}
    assert as_map(h) == {'r1': 't1', 'r2': 't2'}
    assert sum(a.cost for a in h) == pytest.approx(4.0)
    assert sum(a.cost for a in g) > sum(a.cost for a in h)


def test_hungarian_more_tasks_than_robots_prefers_priority():
    cfg = AllocationConfig(priority_weight=10.0, age_weight=0.0, battery_per_meter=0.0)
    robots = [robot('r1', 0, 0)]
    tasks = [task('near_low', 1, 0, priority=1), task('far_high', 5, 0, priority=5)]
    assert as_map(hungarian_allocate(robots, tasks, euclidean_cost, cfg)) == {'r1': 'far_high'}
    # without the priority weight, the nearest task wins
    assert as_map(hungarian_allocate(robots, tasks, euclidean_cost, CFG)) == {'r1': 'near_low'}


def test_hungarian_more_robots_than_tasks():
    robots = [robot('r1', 0, 0), robot('r2', 4, 0), robot('r3', 8, 0)]
    result = hungarian_allocate(robots, [task('t1', 7, 0)], euclidean_cost, CFG)
    assert as_map(result) == {'r3': 't1'}


def test_hungarian_respects_top_k():
    cfg = AllocationConfig(priority_weight=0.0, age_weight=0.0, battery_per_meter=0.0,
                           max_tasks_per_round=1)
    robots = [robot('r1', 0, 0), robot('r2', 10, 0)]
    tasks = [task('t1', 1, 0, priority=5), task('t2', 9, 0, priority=1)]
    assert as_map(hungarian_allocate(robots, tasks, euclidean_cost, cfg)) == {'r1': 't1'}


def test_cost_matrix_marks_unreachable_as_infeasible():
    def cost(r, s, g):
        return math.inf if r.robot_id == 'r2' else s.distance_to(g)
    m = build_cost_matrix([robot('r1', 0, 0), robot('r2', 1, 0)], [task('t', 2, 0)], cost, CFG)
    assert m[0, 0] == pytest.approx(2.0)
    assert m[1, 0] >= 1e8


def test_unreachable_tasks_are_never_assigned():
    def cost(_r, _s, _g):
        return math.inf
    robots = [robot('r1', 0, 0)]
    tasks = [task('t1', 1, 0)]
    for strategy in ('greedy', 'hungarian', 'auction'):
        assert allocate(strategy, robots, tasks, cost, CFG) == []


def test_busy_robots_ignored_by_greedy_and_hungarian():
    robots = [robot('busy', 0, 0, idle=False, available_pose=Pose2D(0, 0)), robot('idle', 9, 0)]
    tasks = [task('t1', 0.5, 0)]
    assert as_map(greedy_allocate(robots, tasks, euclidean_cost, CFG)) == {'idle': 't1'}
    assert as_map(hungarian_allocate(robots, tasks, euclidean_cost, CFG)) == {'idle': 't1'}


def test_auction_busy_robot_finishing_nearby_wins_and_is_queued():
    robots = [robot('busy', 1, 0, idle=False, available_pose=Pose2D(0, 0), remaining_cost=2.0),
              robot('idle', 20, 0)]
    result = auction_allocate(robots, [task('t1', 1, 0)], euclidean_cost, CFG)
    assert len(result) == 1
    assert result[0].robot_id == 'busy' and result[0].queued


def test_auction_without_busy_bidders_behaves_like_greedy():
    cfg = AllocationConfig(priority_weight=0.0, age_weight=0.0, battery_per_meter=0.0,
                           battery_bid_weight=0.0, allow_busy_bidders=False)
    robots = [robot('busy', 1, 0, idle=False, available_pose=Pose2D(0, 0)), robot('idle', 5, 0)]
    result = auction_allocate(robots, [task('t1', 1, 0)], euclidean_cost, cfg)
    assert as_map(result) == {'idle': 't1'} and not result[0].queued


def test_auction_battery_penalty_breaks_ties():
    cfg = AllocationConfig(priority_weight=0.0, age_weight=0.0, battery_per_meter=0.0,
                           battery_bid_weight=0.1)
    robots = [robot('low', -1, 0, battery=40.0), robot('full', 1, 0, battery=100.0)]
    assert as_map(auction_allocate(robots, [task('t1', 0, 0)], euclidean_cost, cfg)) == \
        {'full': 't1'}


def test_each_robot_gets_at_most_one_task():
    robots = [robot('r1', 0, 0), robot('r2', 1, 0)]
    tasks = [task(f't{i}', i, 0) for i in range(5)]
    for strategy in ('greedy', 'hungarian', 'auction'):
        result = allocate(strategy, robots, tasks, euclidean_cost, CFG)
        assert len(result) == 2
        assert len({a.robot_id for a in result}) == 2
        assert len({a.task_id for a in result}) == 2


def test_battery_feasibility():
    cfg = AllocationConfig(battery_per_meter=1.0, battery_reserve=10.0,
                           dock_distance_fn=lambda p: 0.0)
    t = task('t', 10, 0, dx=10, dy=0)        # carry distance 0
    assert is_feasible(robot('r', 0, 0, battery=25.0), t, 10.0, cfg)      # 25 - 10 >= 10
    assert not is_feasible(robot('r', 0, 0, battery=15.0), t, 10.0, cfg)  # 15 - 10 < 10
    assert not is_feasible(robot('r', 0, 0), t, math.inf, cfg)


def test_low_battery_robot_skipped():
    cfg = AllocationConfig(priority_weight=0.0, battery_per_meter=1.0, battery_reserve=10.0)
    robots = [robot('weak', 0, 0, battery=10.5), robot('strong', 5, 0, battery=100.0)]
    for strategy in ('greedy', 'hungarian', 'auction'):
        assert as_map(allocate(strategy, robots, [task('t', 1, 0, 1, 0)],
                               euclidean_cost, cfg)) == {'strong': 't'}


def test_needs_charge():
    cfg = AllocationConfig(battery_per_meter=1.0, battery_reserve=10.0)
    tasks = [task('t', 20, 0, 20, 0)]
    assert needs_charge(robot('r', 0, 0, battery=15.0), [], cfg, 20.0)
    assert not needs_charge(robot('r', 0, 0, battery=90.0), tasks, cfg, 20.0)
    assert needs_charge(robot('r', 0, 0, battery=30.0), tasks, cfg, 20.0)  # can't afford 26 m
    assert not needs_charge(robot('r', 0, 0, battery=30.0), [], cfg, 20.0)


def test_unknown_strategy_raises():
    with pytest.raises(ValueError):
        allocate('random', [], [], euclidean_cost)
