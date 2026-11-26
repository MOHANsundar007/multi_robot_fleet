"""Zone-reservation traffic control with priority-based yielding (no ROS dependency).

Narrow aisles are modelled as *reservation zones* with a capacity (usually 1).
Every control tick the controller receives, for each robot, its position, the
remaining global plan and an effective priority, and decides which robots must
**hold** (stop before the zone) so that no zone is over-subscribed:

1. A robot physically inside a zone always holds a reservation for it.
2. A moving robot whose plan enters a zone within ``lookahead_m`` *requests* it.
3. Free capacity goes to requesters in order of (priority desc, waiting time
   desc, id). Losers yield; each new yield is counted as a conflict.
4. Deadlock handling: a wait-for graph (robot -> robots holding the zone it
   waits for) is checked for cycles; in a cycle the highest-priority robot is
   released. A robot that has been holding longer than ``max_hold_s`` is also
   released so the local planner can resolve the situation.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Set, Tuple

from fleet_manager.geometry import lookahead_points
from fleet_manager.layout import Zone


@dataclass
class TrafficAgent:
    """Per-robot input to the traffic controller."""

    robot_id: str
    x: float
    y: float
    path: Sequence[Tuple[float, float]] = ()
    priority: float = 1.0
    moving: bool = True        # False for idle / charging / loading robots


@dataclass
class TrafficEvent:
    """Something worth logging (conflict, deadlock resolution, timeout release)."""

    stamp: float
    kind: str                  # 'yield' | 'deadlock' | 'timeout'
    robot_id: str
    zone: str
    other_robots: Tuple[str, ...] = ()


@dataclass
class _Reservation:
    holders: Set[str] = field(default_factory=set)


class TrafficController:
    """Decides which robots must hold before entering a reservation zone."""

    def __init__(self, zones: Sequence[Zone], lookahead_m: float = 1.2,
                 entry_margin_m: float = 0.1, max_hold_s: float = 45.0) -> None:
        """Create a controller for ``zones``."""
        self.zones: Dict[str, Zone] = {z.name: z for z in zones}
        self.lookahead_m = lookahead_m
        self.entry_margin_m = entry_margin_m
        self.max_hold_s = max_hold_s
        self._res: Dict[str, _Reservation] = {z: _Reservation() for z in self.zones}
        self._hold_since: Dict[str, float] = {}
        self._released: Dict[str, str] = {}     # robot -> zone it was force-released into
        self.holding: Dict[str, Optional[str]] = {}
        self.conflicts = 0

    # ------------------------------------------------------------------ helpers
    def zone_at(self, x: float, y: float) -> Optional[str]:
        """Return the zone containing (x, y), if any."""
        for name, zone in self.zones.items():
            if zone.rect.contains(x, y):
                return name
        return None

    def requested_zone(self, agent: TrafficAgent, current: Optional[str]) -> Optional[str]:
        """Return the first zone (other than ``current``) the plan enters within lookahead."""
        if not agent.moving:
            return None
        for px, py in lookahead_points(agent.path, agent.x, agent.y, self.lookahead_m):
            for name, zone in self.zones.items():
                if name != current and zone.rect.contains(px, py, self.entry_margin_m):
                    return name
        return None

    def reservations(self) -> Dict[str, List[str]]:
        """Return the current holders of every zone."""
        return {z: sorted(r.holders) for z, r in self._res.items()}

    # --------------------------------------------------------------- main step
    def update(self, agents: Sequence[TrafficAgent], now: float
               ) -> Tuple[Dict[str, bool], List[TrafficEvent]]:
        """Run one control tick; return ``({robot_id: hold}, events)``."""
        events: List[TrafficEvent] = []
        by_id = {a.robot_id: a for a in agents}
        inside = {a.robot_id: self.zone_at(a.x, a.y) for a in agents}

        # 1. Rebuild reservations: keep only holders that are still inside, or
        #    that were granted earlier and still want the zone.
        wants: Dict[str, Optional[str]] = {
            a.robot_id: self.requested_zone(a, inside[a.robot_id]) for a in agents}
        for zname, res in self._res.items():
            res.holders = {r for r in res.holders
                           if r in by_id and (inside[r] == zname or wants[r] == zname)}
        for rid, zname in inside.items():
            if zname is not None:
                self._res[zname].holders.add(rid)
        for rid in list(self._released):
            if rid not in by_id or (inside[rid] != self._released[rid]
                                    and wants[rid] != self._released[rid]):
                del self._released[rid]

        # 2. Grant requests in priority order.
        hold: Dict[str, bool] = {a.robot_id: False for a in agents}
        waiting_for: Dict[str, str] = {}
        requests: Dict[str, List[str]] = {}
        for rid, zname in wants.items():
            if zname is not None and rid not in self._res[zname].holders:
                requests.setdefault(zname, []).append(rid)

        for zname, rids in requests.items():
            res = self._res[zname]
            rids.sort(key=lambda r: (-by_id[r].priority,
                                     self._hold_since.get(r, now), r))
            for rid in rids:
                free = len(res.holders) < self.zones[zname].capacity
                if self._released.get(rid) == zname or free:
                    res.holders.add(rid)
                else:
                    hold[rid] = True
                    waiting_for[rid] = zname

        # 3. Deadlock detection on the wait-for graph.
        for cycle in self._find_cycles(waiting_for):
            winner = max(cycle, key=lambda r: (by_id[r].priority, r))
            zname = waiting_for[winner]
            hold[winner] = False
            self._released[winner] = zname
            self._res[zname].holders.add(winner)
            events.append(TrafficEvent(now, 'deadlock', winner, zname,
                                       tuple(r for r in cycle if r != winner)))

        # 4. Bookkeeping, conflict counting and hold timeouts.
        for rid, is_held in hold.items():
            if is_held:
                start = self._hold_since.setdefault(rid, now)
                zname = waiting_for[rid]
                if self.holding.get(rid) != zname:
                    self.conflicts += 1
                    events.append(TrafficEvent(now, 'yield', rid, zname,
                                               tuple(sorted(self._res[zname].holders))))
                if now - start > self.max_hold_s:
                    hold[rid] = False
                    self._released[rid] = zname
                    self._res[zname].holders.add(rid)
                    events.append(TrafficEvent(now, 'timeout', rid, zname,
                                               tuple(sorted(self._res[zname].holders - {rid}))))
            if not hold[rid]:
                self._hold_since.pop(rid, None)
            self.holding[rid] = waiting_for.get(rid) if hold[rid] else None
        return hold, events

    def _find_cycles(self, waiting_for: Dict[str, str]) -> List[List[str]]:
        """Return cycles in the graph robot -> holders of the zone it waits for."""
        graph = {r: sorted(self._res[z].holders - {r}) for r, z in waiting_for.items()}
        cycles: List[List[str]] = []
        seen: Set[str] = set()
        for start in graph:
            if start in seen:
                continue
            stack: List[Tuple[str, List[str]]] = [(start, [start])]
            while stack:
                node, trail = stack.pop()
                for nxt in graph.get(node, []):
                    if nxt == start:
                        cyc = sorted(trail)
                        if cyc not in cycles:
                            cycles.append(cyc)
                    elif nxt not in trail and nxt in graph:
                        stack.append((nxt, trail + [nxt]))
            seen.add(start)
        return cycles
