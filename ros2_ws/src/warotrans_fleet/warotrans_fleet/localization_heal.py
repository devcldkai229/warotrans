"""Self-heal of a stationary robot's AMCL pose from its own scan (gateway, 1 Hz with the scan-fit check).

Lab V030 2026-12-01 H3: RBT-002 stood at EP-QUALITY-INSPECTION; repeated no-motion updates left AMCL's yaw std at
0.64 rad (limit 0.5). The gateway reported UNKNOWN, the gate held the robot, and AMCL, which only updates when the robot
moves, never converged again: the robot stood there for good. Its scan fitted the map 0.99 at a pose 6 cm / 5 deg
from AMCL's.

When the AMCL pose is not trusted (covariance too high, or the scan does not fit there) and the robot stands still,
the scan is matched around the AMCL pose with the AUTO_LOCALIZE matcher (whole-map ambiguity check included). Only a
confident match whose scan fits the map well is published as the new initial pose.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from typing import Optional, Sequence

from warotrans_fleet.scan_fit_check import fit_ratio
from warotrans_fleet.scan_match_localizer import Candidate, LikelihoodField, MatchSettings, match

HEAL_MIN_FIT = 0.85
# Accepted although the matcher calls it AMBIGUOUS when the only rival is a pose a heal could never take (turned round,
# or farther than HEAL_MAX_SHIFT_M) and the scan fits this well (lab V032 2026-12-02 H12: RBT-002 in ROOM-B, AMCL
# drifted 0.29 m while standing, the true pose fitted 0.976, every heal "no confident match": the room is symmetric).
HEAL_MIN_FIT_LOCAL = 0.90
HEAL_MAX_SHIFT_M = 0.30
HEAL_MAX_TURN_RAD = 0.35  # the matcher searches every heading; a heal never turns the robot round
STILL_LINEAR_MPS = 0.01
STILL_ANGULAR_RADPS = 0.02


@dataclass
class HealGate:
    """When the gateway may try a heal: never before an operator pose (it only corrects a pose someone gave), only on
    an untrusted AMCL pose of a robot that has stood still for ``still_sec``, at most every ``cooldown_sec`` and
    ``max_attempts`` times per ``window_sec`` (a heal that keeps failing needs a human)."""

    still_sec: float = 3.0
    cooldown_sec: float = 15.0
    max_attempts: int = 4
    window_sec: float = 300.0
    _still_since: Optional[float] = None
    _attempts: deque = field(default_factory=deque)

    def observe_motion(self, now: float, linear: float, angular: float) -> None:
        if abs(linear) <= STILL_LINEAR_MPS and abs(angular) <= STILL_ANGULAR_RADPS:
            if self._still_since is None:
                self._still_since = now
        else:
            self._still_since = None

    def still(self, now: float) -> bool:
        return self._still_since is not None and now - self._still_since >= self.still_sec

    def due(self, now: float, *, untrusted: bool, operator_pose: bool, busy: bool = False) -> bool:
        if not untrusted or not operator_pose or busy or not self.still(now):
            return False
        while self._attempts and now - self._attempts[0] > self.window_sec:
            self._attempts.popleft()
        if self._attempts and now - self._attempts[-1] < self.cooldown_sec:
            return False
        return len(self._attempts) < self.max_attempts

    def attempted(self, now: float) -> None:
        self._attempts.append(now)


def untrusted_reason(readiness_reason: Optional[str], scan_fit_lost: bool) -> Optional[str]:
    """Why a heal is worth a try, or None. NO_OPERATOR_INITIAL_POSE / NO_AMCL_POSE are not: nothing to correct yet."""
    if readiness_reason and readiness_reason.startswith("AMCL_COVARIANCE_HIGH"):
        return readiness_reason
    if scan_fit_lost:
        return "SCAN_FIT_LOST"
    return None


def healed_pose(
    field_: LikelihoodField,
    points: Sequence[tuple[float, float]],
    x: float,
    y: float,
    yaw: float,
    settings: Optional[MatchSettings] = None,
) -> Optional[tuple[float, float, float, float]]:
    """(x, y, yaw, fit) to re-seed AMCL with, or None when the scan does not settle it beyond doubt."""
    s = settings or MatchSettings()
    result = match(field_, points, [Candidate(x, y, yaw, None, "LAST_POSE")], s)

    def within(h) -> bool:
        return (math.hypot(h.x - x, h.y - y) <= HEAL_MAX_SHIFT_M
                and abs(math.atan2(math.sin(h.yaw - yaw), math.cos(h.yaw - yaw))) <= HEAL_MAX_TURN_RAD)

    hypotheses = [h for h in (result.best, result.runner_up, *result.suggestions) if h is not None]
    reachable = sorted((h for h in hypotheses if within(h)), key=lambda h: h.score, reverse=True)
    if not reachable:
        return None
    best = reachable[0]
    fit = fit_ratio(field_, best.x, best.y, best.yaw, points)
    if fit is None or fit < HEAL_MIN_FIT:
        return None
    if not (result.confident and result.best is best):
        # Its rivals are poses a heal would never take (turned round, far away): still this one, when the scan fits
        # it very well and no other reachable pose fits about as well.
        close_rival = any(h.score > best.score - s.min_margin
                          and (math.hypot(h.x - best.x, h.y - best.y) > s.same_place_m
                               or abs(math.atan2(math.sin(h.yaw - best.yaw), math.cos(h.yaw - best.yaw))) > s.same_place_yaw_rad)
                          for h in reachable[1:])
        if fit < HEAL_MIN_FIT_LOCAL or close_rival:
            return None
    return best.x, best.y, best.yaw, fit
