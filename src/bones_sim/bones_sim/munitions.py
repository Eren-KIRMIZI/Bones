"""Munitions, magazine and kamikaze attack state for Bones.

The flight controller owns wall-clock timing and vehicle motion; this module
owns the magazine rules, fire cooldown/reload scheduling and the kamikaze
lifecycle so the rules stay unit-testable without ROS or Gazebo.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable, Sequence

IDLE = "IDLE"
FLYING = "FLYING"
DETONATED = "DETONATED"
CANCELLED = "CANCELLED"

Target = Sequence[float]


@dataclass
class MunitionState:
    """Magazine and kamikaze state shared by the flight controller."""

    capacity: int = 6
    ammo: int = 6
    cooldown_s: float = 0.8
    reload_s: float = 2.0
    cooldown_until: float = 0.0
    reload_until: float = 0.0
    shot_seq: int = 0
    shots_fired: int = 0
    last_shot_target: tuple[float, float, float] | None = None
    kamikaze_active: bool = False
    kamikaze_target: tuple[float, float, float] | None = None
    kamikaze_started: float | None = None
    kamikaze_state: str = IDLE
    detonated_at: float | None = None

    def __post_init__(self) -> None:
        self.capacity = max(1, int(self.capacity))
        self.ammo = max(0, min(self.capacity, int(self.ammo)))

    def ready_for_fire(self, now: float) -> bool:
        return (
            self.ammo > 0
            and now >= self.cooldown_until
            and now >= self.reload_until
        )

    def fire(self, now: float, target: Target | None = None) -> bool:
        """Consume one round; returns False when empty, cooling down or reloading."""
        if not self.ready_for_fire(now):
            return False
        self.ammo -= 1
        self.shots_fired += 1
        self.shot_seq += 1
        if target is not None:
            self.last_shot_target = (float(target[0]), float(target[1]), float(target[2]))
        self.cooldown_until = now + self.cooldown_s
        return True

    def begin_reload(self, now: float) -> bool:
        if self.ammo >= self.capacity:
            return False
        if self.reload_until > now:
            return False
        self.reload_until = now + self.reload_s
        return True

    def complete_reload(self, now: float) -> bool:
        if self.reload_until <= 0.0 or now < self.reload_until:
            return False
        self.ammo = self.capacity
        self.reload_until = 0.0
        return True

    def start_kamikaze(self, now: float, target: Target) -> bool:
        if target is None:
            return False
        self.kamikaze_target = (float(target[0]), float(target[1]), float(target[2]))
        self.kamikaze_started = now
        self.kamikaze_active = True
        self.kamikaze_state = FLYING
        self.detonated_at = None
        return True

    def cancel_kamikaze(self, now: float) -> bool:
        if not self.kamikaze_active:
            return False
        self.kamikaze_active = False
        self.kamikaze_state = CANCELLED
        self.kamikaze_target = None
        self.kamikaze_started = None
        return True

    def detonate(self, now: float) -> bool:
        if not self.kamikaze_active:
            return False
        self.kamikaze_active = False
        self.kamikaze_state = DETONATED
        self.detonated_at = now
        return True

    def kamikaze_due(
        self,
        pos: Sequence[float],
        target: Target | None,
        now: float,
        timeout: float = 20.0,
        radius: float = 1.0,
        altitude: float = 1.2,
    ) -> bool:
        """True when the kamikaze should detonate (arrival or timeout)."""
        if not self.kamikaze_active:
            return False
        if self.kamikaze_started is None:
            return True
        if now - self.kamikaze_started >= timeout:
            return True
        if target is None:
            return True
        dx = float(pos[0]) - float(target[0])
        dy = float(pos[1]) - float(target[1])
        dz = float(pos[2]) - float(target[2])
        return math.hypot(dx, dy) <= radius and abs(dz) <= altitude

    def status_dict(self, now: float) -> dict:
        return {
            "ammo": self.ammo,
            "capacity": self.capacity,
            "shots_fired": self.shots_fired,
            "shot_seq": self.shot_seq,
            "cooldown_s": round(max(0.0, self.cooldown_until - now), 2),
            "reloading": self.reload_until > now,
            "last_shot_target": list(self.last_shot_target) if self.last_shot_target else None,
            "kamikaze_active": self.kamikaze_active,
            "kamikaze_state": self.kamikaze_state,
            "kamikaze_target": list(self.kamikaze_target) if self.kamikaze_target else None,
            "kamikaze_elapsed_s": (
                round(max(0.0, now - self.kamikaze_started), 1)
                if self.kamikaze_active and self.kamikaze_started is not None
                else 0.0
            ),
            "detonated": self.kamikaze_state == DETONATED,
        }


def as_target(value: Iterable[float] | None) -> tuple[float, float, float] | None:
    """Normalize a 2/3-item sequence to a world-frame target tuple."""
    if value is None:
        return None
    vals = list(value)
    if len(vals) < 2:
        return None
    x, y = float(vals[0]), float(vals[1])
    z = float(vals[2]) if len(vals) > 2 else 0.0
    return (x, y, z)