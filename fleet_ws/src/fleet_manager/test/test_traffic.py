"""Unit tests for zone reservation traffic control."""

from fleet_manager.geometry import Rect
from fleet_manager.layout import Zone
from fleet_manager.traffic import TrafficAgent, TrafficController

ZONE = Zone('aisle', Rect(0.0, 4.0, -0.5, 0.5), capacity=1)


def line(x0, x1, step=0.1):
    n = int(round(abs(x1 - x0) / step))
    sign = 1 if x1 >= x0 else -1
    return [(x0 + sign * i * step, 0.0) for i in range(n + 1)]


def test_single_robot_passes():
    tc = TrafficController([ZONE], lookahead_m=1.0)
    holds, events = tc.update([TrafficAgent('a', -0.8, 0.0, line(-0.8, 5.0))], 0.0)
    assert holds == {'a': False} and not events
    assert tc.reservations()['aisle'] == ['a']


def test_robot_inside_blocks_oncoming_robot():
    tc = TrafficController([ZONE], lookahead_m=1.0)
    agents = [TrafficAgent('inside', 2.0, 0.0, line(2.0, 5.0), priority=1),
              TrafficAgent('oncoming', 4.6, 0.0, line(4.6, -1.0), priority=5)]
    holds, events = tc.update(agents, 0.0)
    # even a higher-priority robot must wait for the one already inside
    assert holds == {'inside': False, 'oncoming': True}
    assert [e.kind for e in events] == ['yield'] and tc.conflicts == 1
    # conflicts are counted once per yield, not once per tick
    tc.update(agents, 0.5)
    assert tc.conflicts == 1


def test_priority_decides_simultaneous_requests():
    tc = TrafficController([ZONE], lookahead_m=1.0)
    agents = [TrafficAgent('low', -0.6, 0.0, line(-0.6, 5.0), priority=1),
              TrafficAgent('high', 4.6, 0.0, line(4.6, -1.0), priority=3)]
    holds, _ = tc.update(agents, 0.0)
    assert holds == {'low': True, 'high': False}


def test_waiting_robot_goes_after_zone_clears():
    tc = TrafficController([ZONE], lookahead_m=1.0)
    waiting = TrafficAgent('w', -0.6, 0.0, line(-0.6, 5.0))
    holds, _ = tc.update([TrafficAgent('x', 2.0, 0.0, line(2.0, 6.0)), waiting], 0.0)
    assert holds['w']
    holds, _ = tc.update([TrafficAgent('x', 5.5, 0.0, line(5.5, 6.0)), waiting], 1.0)
    assert holds == {'x': False, 'w': False}


def test_stationary_robots_do_not_request():
    tc = TrafficController([ZONE], lookahead_m=1.0)
    holds, _ = tc.update([TrafficAgent('idle', -0.6, 0.0, line(-0.6, 5.0), moving=False)], 0.0)
    assert holds == {'idle': False}
    assert tc.reservations()['aisle'] == []


def test_hold_timeout_releases_robot():
    tc = TrafficController([ZONE], lookahead_m=1.0, max_hold_s=10.0)
    agents = [TrafficAgent('parked', 2.0, 0.0, line(2.0, 2.0), moving=False),
              TrafficAgent('w', -0.6, 0.0, line(-0.6, 5.0))]
    assert tc.update(agents, 0.0)[0]['w']
    assert tc.update(agents, 5.0)[0]['w']
    holds, events = tc.update(agents, 11.0)
    assert not holds['w'] and events[-1].kind == 'timeout'


def test_deadlock_cycle_released_by_priority():
    z1 = Zone('z1', Rect(0.0, 2.0, -0.5, 0.5))
    z2 = Zone('z2', Rect(2.5, 4.5, -0.5, 0.5))
    tc = TrafficController([z1, z2], lookahead_m=1.5, max_hold_s=1e9)
    agents = [TrafficAgent('a', 1.8, 0.0, line(1.8, 5.0), priority=1),   # in z1, wants z2
              TrafficAgent('b', 2.7, 0.0, line(2.7, -1.0), priority=4)]  # in z2, wants z1
    holds, events = tc.update(agents, 0.0)
    assert holds == {'a': True, 'b': False}
    assert any(e.kind == 'deadlock' and e.robot_id == 'b' for e in events)
