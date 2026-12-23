"""Signal tower (green / yellow / red) on Pi GPIO, driven from what the gateway already knows.

Colours (operator 2026-12-15, replaces the 2026-12-14 rules):

GREEN, normal operation
- solid:      driving a MOVE (carrying, going to a stop) at normal speed.
- slow blink: idle and ready for a Job (localized, linked to the Host, not held).

YELLOW, caution / waiting
- solid:      slowing down (below ``slow_below_mps``), waiting for a zone / giving way to another robot (traffic hold),
              or paused by an operator.
- slow blink: waiting for a person: the Host says the Job waits for people at this stop (load, unload, inspect, plug
              the charger). A button still armed for a step the Host has closed does not count.

RED, fault / emergency
- solid:      a fault that needs a look: the Job needs recovery (Host), not localized, no link to the Host, the traffic
              authority is gone (LINK_DOWN / AUTHORITY_SILENT / STALE_EPOCH), the navigation failed, or the robot is
              driving yet has not moved for ``stuck_after_sec`` without a traffic reason (blocked abnormally).
- fast blink: emergency stop (operator STOP holds all motion) or a serious fault (drive fault).

Priority: RED fast > RED > YELLOW slow > YELLOW > GREEN > GREEN slow. GREEN/YELLOW changes from the speed reading need
``dwell_sec`` of the same reading so one slow odometry sample does not flicker the tower. This is an indicator only: it
never gates motion and is not a safety light.
"""

from __future__ import annotations

import logging
from dataclasses import dataclass
from typing import Callable, Mapping, Optional

GREEN = "GREEN"
YELLOW = "YELLOW"
RED = "RED"
OFF = "OFF"

SOLID = "SOLID"
SLOW = "SLOW"
FAST = "FAST"

#: Host hints (RobotIndicatorMessage.State).
HINT_WAITING_FOR_PEOPLE = "WAITING_FOR_PEOPLE"
HINT_FAULT = "FAULT"

_LOG = logging.getLogger(__name__)


@dataclass(frozen=True)
class Signal:
    color: str
    pattern: str = SOLID

    def lit(self, now: float, slow_period: float = 1.0, fast_period: float = 0.3) -> str:
        """The lamp to light at ``now``: blinking lamps are on for the first half of each period."""
        if self.color == OFF or self.pattern == SOLID:
            return self.color
        period = slow_period if self.pattern == SLOW else fast_period
        return self.color if (now % period) < period / 2 else OFF


OFF_SIGNAL = Signal(OFF)


@dataclass(frozen=True)
class LightInputs:
    driving: bool  # a MOVE / STEP_BACK is running
    speed_mps: float  # |linear velocity| from odometry
    turn_radps: float = 0.0  # |angular velocity|: a robot turning in place is not stuck
    waiting_for_robot: bool = False  # traffic holds the robot behind another robot's space (normal wait)
    traffic_fault: bool = False  # traffic holds the robot because the authority / link is gone
    waiting_for_person: bool = False  # HUMAN_INTERACTION armed on this robot's button
    host_hint: Optional[str] = None  # WAITING_FOR_PEOPLE / FAULT from the Host, already TTL-checked
    emergency_stop: bool = False  # operator STOP holds all motion
    paused: bool = False  # operator PAUSE holds all motion
    serious_fault: bool = False  # drive fault (Fault Injection Lab PR-01 or a real one)
    localized: bool = True
    mapping: bool = False  # building a map: no localization expected
    link_up: bool = True  # MQTT link to the Host
    nav_failed: bool = False  # the last navigation failed (shown while the gateway reports FAILED)


class SignalLightLogic:
    def __init__(self, *, slow_below_mps: float = 0.15, dwell_sec: float = 0.5, stuck_after_sec: float = 10.0,
                 still_below_mps: float = 0.02, still_below_radps: float = 0.05) -> None:
        self.slow_below = max(0.0, float(slow_below_mps))
        self.dwell = max(0.0, float(dwell_sec))
        self.stuck_after = max(1.0, float(stuck_after_sec))
        self.still_below = max(0.0, float(still_below_mps))
        self.still_below_turn = max(0.0, float(still_below_radps))
        self.signal = OFF_SIGNAL
        self._candidate: Optional[Signal] = None
        self._candidate_since = 0.0
        self._still_since: Optional[float] = None

    @property
    def color(self) -> str:
        return self.signal.color

    def _stuck(self, i: LightInputs, now: float) -> bool:
        still = abs(i.speed_mps) < self.still_below and abs(i.turn_radps) < self.still_below_turn
        if not i.driving or not still or i.waiting_for_robot or i.traffic_fault:
            self._still_since = None
            return False
        if self._still_since is None:
            self._still_since = now
        return now - self._still_since >= self.stuck_after

    def target(self, i: LightInputs, now: float = 0.0) -> Signal:
        stuck = self._stuck(i, now)
        if i.emergency_stop or i.serious_fault:
            return Signal(RED, FAST)
        if (i.host_hint == HINT_FAULT or i.traffic_fault or i.nav_failed or not i.link_up
                or (not i.localized and not i.mapping) or stuck):
            return Signal(RED)
        # The Host's hint is the truth (renewed every 5 s, gone 15 s after the step ends): an armed button alone stayed
        # armed after a step confirmed by phone / web, and an idle robot blinked yellow for nothing (lab 2026-12-17).
        if i.host_hint == HINT_WAITING_FOR_PEOPLE and (i.waiting_for_person or not i.driving):
            return Signal(YELLOW, SLOW)
        if i.paused:
            return Signal(YELLOW)
        if i.driving:
            if i.waiting_for_robot or abs(i.speed_mps) < self.slow_below:
                return Signal(YELLOW)
            return Signal(GREEN)
        return Signal(GREEN, SLOW)

    def update(self, i: LightInputs, now: float) -> Signal:
        want = self.target(i, now)
        if want == self.signal:
            self._candidate = None
            return self.signal
        # Only the speed reading (driving GREEN <-> YELLOW) waits for the dwell; every other change shows at once.
        speed_only = (self.signal in (Signal(GREEN), Signal(YELLOW)) and want in (Signal(GREEN), Signal(YELLOW))
                      and i.driving and not i.waiting_for_robot and not i.paused)
        if not speed_only:
            self._set(want)
            return self.signal
        if self._candidate != want:
            self._candidate, self._candidate_since = want, now
        elif now - self._candidate_since >= self.dwell:
            self._set(want)
        return self.signal

    def _set(self, signal: Signal) -> None:
        self.signal = signal
        self._candidate = None


class HostHint:
    """The Host's last indicator hint, valid until its TTL runs out (a silent Host never leaves the tower stuck)."""

    def __init__(self, monotonic: Callable[[], float]) -> None:
        self._now = monotonic
        self._state: Optional[str] = None
        self._until = 0.0

    def update(self, state: Optional[str], ttl_sec: float) -> None:
        state = state if state in (HINT_WAITING_FOR_PEOPLE, HINT_FAULT) else None
        self._state = state
        self._until = self._now() + max(0.0, min(float(ttl_sec or 0.0), 120.0))

    @property
    def state(self) -> Optional[str]:
        return self._state if self._state is not None and self._now() < self._until else None


class LgpioSignalTower:
    """Three output pins on a gpiochip (Pi 5: gpiochip 4). ``active_high`` False = the lamp lights on a low pin."""

    def __init__(
        self,
        *,
        gpiochip: int,
        pins: Mapping[str, int],
        active_high: bool = True,
        log: Optional[logging.Logger] = None,
        lgpio_module=None,
    ) -> None:
        self._log = log or _LOG
        self._pins = {c: int(p) for c, p in pins.items() if int(p) >= 0}
        self._on = 1 if active_high else 0
        self._off = 1 - self._on
        self._handle = None
        self._lgpio = lgpio_module
        self.shown: Optional[str] = None
        try:
            if self._lgpio is None:
                import lgpio  # type: ignore

                self._lgpio = lgpio
            self._handle = self._lgpio.gpiochip_open(int(gpiochip))
            for pin in self._pins.values():
                self._lgpio.gpio_claim_output(self._handle, pin, self._off)
            self._log.info(f"SIGNAL_LIGHT claimed gpiochip={gpiochip} pins={self._pins} active_high={active_high}")
        except Exception as exc:  # hardware / missing lib: no light, never no gateway
            self._handle = None
            self._log.warning(f"SIGNAL_LIGHT disabled: {exc}")

    @property
    def available(self) -> bool:
        return self._handle is not None

    def show(self, color: str) -> None:
        if not self.available or color == self.shown:
            return
        try:
            for name, pin in self._pins.items():
                self._lgpio.gpio_write(self._handle, pin, self._on if name == color else self._off)
            self.shown = color
        except Exception as exc:  # pragma: no cover - hardware
            self._log.warning(f"SIGNAL_LIGHT write failed: {exc}")

    def close(self) -> None:
        if self._handle is None:
            return
        try:
            for pin in self._pins.values():
                self._lgpio.gpio_write(self._handle, pin, self._off)
            self._lgpio.gpiochip_close(self._handle)
        except Exception:
            pass
        self._handle = None


class SignalLightController:
    """Glue: read the inputs, decide, drive the tower. ``tick`` runs on a ROS timer (10 Hz for the fast blink)."""

    def __init__(
        self,
        logic: SignalLightLogic,
        tower: LgpioSignalTower,
        read_inputs: Callable[[], LightInputs],
        monotonic: Callable[[], float],
    ) -> None:
        self.logic, self.tower, self._read, self._now = logic, tower, read_inputs, monotonic

    def tick(self) -> None:
        now = self._now()
        self.tower.show(self.logic.update(self._read(), now).lit(now))
