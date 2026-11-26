"""Small 2-D geometry helpers shared by the fleet nodes (no ROS dependency)."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable, Sequence, Tuple


@dataclass(frozen=True)
class Pose2D:
    """Planar pose in the map frame."""

    x: float
    y: float
    yaw: float = 0.0

    def distance_to(self, other: 'Pose2D') -> float:
        """Return the Euclidean distance to ``other``."""
        return math.hypot(self.x - other.x, self.y - other.y)


@dataclass(frozen=True)
class Rect:
    """Axis-aligned rectangle."""

    xmin: float
    xmax: float
    ymin: float
    ymax: float

    def contains(self, x: float, y: float, margin: float = 0.0) -> bool:
        """Return True if (x, y) lies inside the rectangle grown by ``margin``."""
        return (self.xmin - margin <= x <= self.xmax + margin
                and self.ymin - margin <= y <= self.ymax + margin)


def yaw_to_quaternion(yaw: float) -> Tuple[float, float, float, float]:
    """Convert a yaw angle into an (x, y, z, w) quaternion."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Extract the yaw angle from an (x, y, z, w) quaternion."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def path_length(points: Sequence[Tuple[float, float]]) -> float:
    """Return the length of a polyline."""
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))


def nearest_index(points: Sequence[Tuple[float, float]], x: float, y: float) -> int:
    """Return the index of the polyline vertex closest to (x, y)."""
    best, best_d = 0, math.inf
    for i, (px, py) in enumerate(points):
        d = (px - x) ** 2 + (py - y) ** 2
        if d < best_d:
            best, best_d = i, d
    return best


def lookahead_points(points: Sequence[Tuple[float, float]], x: float, y: float,
                     distance: float) -> Iterable[Tuple[float, float]]:
    """Yield path vertices from the one nearest (x, y) up to ``distance`` metres ahead."""
    if not points:
        return
    i = nearest_index(points, x, y)
    travelled = 0.0
    prev = (x, y)
    for p in points[i:]:
        travelled += math.hypot(p[0] - prev[0], p[1] - prev[1])
        if travelled > distance:
            return
        yield p
        prev = p
