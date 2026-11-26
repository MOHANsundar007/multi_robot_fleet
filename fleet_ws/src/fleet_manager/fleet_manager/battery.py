"""Simulated battery: drains with distance (plus a small idle drain) and recharges at docks."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass
class BatteryModel:
    """Battery state of charge in percent."""

    level: float = 100.0
    drain_per_meter: float = 0.5
    idle_drain_per_s: float = 0.005
    charge_rate_per_s: float = 2.0

    def drive(self, meters: float) -> None:
        """Consume energy for ``meters`` of travel."""
        self.level = max(0.0, self.level - abs(meters) * self.drain_per_meter)

    def idle(self, seconds: float) -> None:
        """Consume standby energy for ``seconds``."""
        self.level = max(0.0, self.level - max(0.0, seconds) * self.idle_drain_per_s)

    def charge(self, seconds: float) -> None:
        """Recharge for ``seconds`` at the dock."""
        self.level = min(100.0, self.level + max(0.0, seconds) * self.charge_rate_per_s)

    @property
    def depleted(self) -> bool:
        """Return True when the battery is empty."""
        return self.level <= 0.0

    def range_m(self, reserve: float = 0.0) -> float:
        """Return how many metres can still be driven before ``reserve`` % is reached."""
        if self.drain_per_meter <= 0.0:
            return float('inf')
        return max(0.0, (self.level - reserve) / self.drain_per_meter)
