"""Scan-fit localization check: does the lidar scan, laid on the map at the AMCL pose, end on the map's walls?

Lab V030 2026-12-01: RBT-001's AMCL pose was 0.4-0.65 m and ~180 deg off for minutes (it stood in PARKING-A facing
north-west, AMCL said EAST-N facing south-east). The gateway kept reporting LOCALIZED (covariance was small), the
Host planned and granted on that pose, and the other robot was let into the space RBT-001 really stood in. Laid on the
map at the AMCL pose its scan ended near a wall for 0.6-1.7 % of the beams; at the true pose for 99.8 %.

A robot whose scan has not fitted the map for ``bad_checks`` checks in a row is not localized any more (UNKNOWN: the
Host stops granting, the gate holds it) until the scan fits again or an operator / AUTO_LOCALIZE gives a new pose.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Optional, Protocol, Sequence


class DistanceField(Protocol):
    def distance_at(self, x: float, y: float) -> float: ...


def fit_ratio(
    field_: DistanceField,
    x: float,
    y: float,
    yaw: float,
    points: Sequence[tuple[float, float]],
    near_m: float = 0.10,
) -> Optional[float]:
    """Share of beam ends (base frame points) within ``near_m`` of a wall with the robot at (x, y, yaw); None: no beams."""
    if not points:
        return None
    c, s = math.cos(yaw), math.sin(yaw)
    hits = 0
    for bx, by in points:
        if field_.distance_at(x + c * bx - s * by, y + s * bx + c * by) <= near_m:
            hits += 1
    return hits / len(points)


@dataclass
class ScanFitMonitor:
    """Turns per-check fit ratios into a verdict. A person or the other robot hides a few walls, never most of them."""

    min_ratio: float = 0.35
    bad_checks: int = 5
    good_checks: int = 2
    min_beams: int = 40
    _bad: int = 0
    _good: int = 0
    lost: bool = False
    last_ratio: Optional[float] = None
    history: list = field(default_factory=list)

    def reset(self) -> None:
        """A new operator pose: judge it afresh."""
        self._bad = self._good = 0
        self.lost = False
        self.last_ratio = None

    def observe(self, ratio: Optional[float], beams: int) -> Optional[str]:
        """Feeds one check; returns 'LOST' / 'OK' when the verdict changes, else None."""
        if ratio is None or beams < self.min_beams:
            return None  # too little to judge (scan missing, lidar blocked): keep the verdict
        self.last_ratio = ratio
        if ratio < self.min_ratio:
            self._bad += 1
            self._good = 0
            if not self.lost and self._bad >= self.bad_checks:
                self.lost = True
                return "LOST"
        else:
            self._good += 1
            self._bad = 0
            if self.lost and self._good >= self.good_checks:
                self.lost = False
                return "OK"
        return None
