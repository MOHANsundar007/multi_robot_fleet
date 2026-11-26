"""Load stations, charging docks and traffic zones from warehouse_layout.yaml."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List

import yaml

from fleet_manager.geometry import Pose2D, Rect


@dataclass(frozen=True)
class Zone:
    """Traffic reservation zone."""

    name: str
    rect: Rect
    capacity: int = 1


@dataclass
class WarehouseLayout:
    """Parsed warehouse layout."""

    pickups: Dict[str, Pose2D] = field(default_factory=dict)
    drops: Dict[str, Pose2D] = field(default_factory=dict)
    docks: Dict[str, Pose2D] = field(default_factory=dict)
    zones: List[Zone] = field(default_factory=list)
    bounds: Rect = Rect(-10.0, 10.0, -7.5, 7.5)

    def station(self, name: str) -> Pose2D:
        """Return the pose of a pickup / drop / dock station by name."""
        for table in (self.pickups, self.drops, self.docks):
            if name in table:
                return table[name]
        raise KeyError(f'unknown station {name!r}')


def _poses(items: List[dict]) -> Dict[str, Pose2D]:
    return {s['name']: Pose2D(float(s['x']), float(s['y']), float(s.get('yaw', 0.0)))
            for s in items}


def parse_layout(data: dict) -> WarehouseLayout:
    """Build a :class:`WarehouseLayout` from the YAML dictionary."""
    w = data['warehouse']
    st = w['stations']
    b = w['bounds']
    zones = [Zone(z['name'], Rect(float(z['xmin']), float(z['xmax']),
                                  float(z['ymin']), float(z['ymax'])),
                  int(z.get('capacity', 1)))
             for z in w.get('zones', [])]
    return WarehouseLayout(
        pickups=_poses(st['pickup']), drops=_poses(st['drop']),
        docks=_poses(st['charging']), zones=zones,
        bounds=Rect(float(b['xmin']), float(b['xmax']), float(b['ymin']), float(b['ymax'])))


def load_layout(path: str) -> WarehouseLayout:
    """Load a layout YAML file."""
    with open(path, 'r', encoding='utf-8') as handle:
        return parse_layout(yaml.safe_load(handle))
