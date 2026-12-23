"""Cruise speed per NAVIGATE (payload.maxSpeedMps): the robot's configured speed from the backend's robot settings.

Pure logic (no ROS): what speed the path follower should cruise at for this goal. Operator decision 2026-12-06: Admins
and Technicians may set any speed up to the fleet ceiling (0.40 m/s, the backend refuses more and this code caps it
again); no value from the backend = the tuned speed Nav2 started with (FollowPath.desired_linear_vel, 0.28 m/s on
RBT-001, 0.35 m/s on RBT-002), exactly as before the setting existed. A robot may declare a lower ceiling (cruise_speed_max_mps; RBT-002 0.30 m/s =
70 % of its 8 V motors on a 12 V pack, operator 2026-12-06), which caps the tuned speed as well. The velocity smoother's linear max is 0.40 so it
does not cut a configured speed. The ROS side (cruise_speed_ros.py) sets the parameter only when the speed changes.
"""

from __future__ import annotations

from typing import Callable, Mapping, Optional

SAME = 1e-3
CEILING_MPS = 0.40


def capped_speeds(tuned: Mapping[str, float], cruise: float) -> dict[str, float]:
    """The docking controllers (reverse out of a bay, straight run in, final align) keep their own slower tuned speed
    but never drive faster than the cruise speed set for the robot: min(own tuned, cruise). Operator 2026-12-16: the
    speed set on the web must hold on every stage, now that endpoints with a heading make the robot dock more often
    (FollowPathReverse ran at 0.20 m/s with the robot set to 0.10)."""
    return {name: min(float(value), float(cruise)) for name, value in tuned.items() if value > 0}


class CruiseSpeed:
    def __init__(self, apply: Callable[[float], bool], log: Optional[Callable[[str], None]] = None,
                 ceiling: float = CEILING_MPS) -> None:
        self._apply = apply
        self._ceiling = float(ceiling)
        self._log = log or (lambda _msg: None)
        self._tuned: Optional[float] = None
        self._current: Optional[float] = None
        self._pending: Optional[float] = None
        self._pending_set = False

    @property
    def tuned(self) -> Optional[float]:
        return self._tuned

    @property
    def current(self) -> Optional[float]:
        return self._current

    def set_tuned(self, speed: float) -> None:
        """The speed Nav2 was started with (read once from the controller). A request that came before is applied now."""
        if speed <= 0:
            return
        self._tuned = self._current = float(speed)
        if self._pending_set:
            self._pending_set = False
            self.on_navigate(self._pending)

    def decide(self, requested: Optional[float]) -> Optional[float]:
        """The speed to cruise at, or None while the tuned speed is not known yet."""
        if self._tuned is None:
            return None
        if requested is None or requested <= 0:
            return min(self._tuned, self._ceiling)   # a robot with a lower ceiling (RBT-002: 70 % motor) is cut too
        return min(float(requested), self._ceiling)

    def on_navigate(self, requested: Optional[float]) -> Optional[float]:
        """Called before every Nav2 goal. Returns the speed set, or None when nothing had to change."""
        want = self.decide(requested)
        if want is None:
            self._pending, self._pending_set = requested, True
            return None
        if self._current is not None and abs(want - self._current) < SAME:
            return None
        if not self._apply(want):        # the controller could not be reached: try again on the next goal
            return None
        self._log(f"[CruiseSpeed] {self._current} -> {want} m/s (requested {requested}, tuned {self._tuned})")
        self._current = want
        return want
