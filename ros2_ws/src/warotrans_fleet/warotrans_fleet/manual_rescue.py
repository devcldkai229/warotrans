"""MANUAL_RESCUE from the backend: a person drives the robot out of a deadlock the fleet could not part (2026-12-14).

On: the robot cancels its MOVE, refuses NAVIGATE / STEP_BACK / LOCALIZE, and takes manual drive (MQTT ``teleop``) with
Drive Assist forced on (the LiDAR corridor stops it short of anything), the cmd_vel authority gate held open for it, the
same way a map-building session does. A STOP still wins over it (the motion hold closes the gate). Off, or after
``maxSeconds`` (the robot ends it by itself if the backend never does): back under traffic control, teleop off again
when the robot runs with ``teleop_enabled: false``. Nothing about the Job, its cargo or custody changes on the robot.
"""

from __future__ import annotations

import threading
import time
from typing import Callable, Optional

from warotrans_fleet.command_contract import OUTCOME_SUCCEEDED, CommandEnvelope
from warotrans_fleet.command_router import AckDecision, CommandSession, LogSink

MANUAL_RESCUE = "MANUAL_RESCUE"
REASON_MANUAL_RESCUE_ACTIVE = "MANUAL_RESCUE_ACTIVE"
MIN_SECONDS = 30.0
MAX_SECONDS = 1800.0
DEFAULT_SECONDS = 900.0


class ManualRescue:
    """Whether manual rescue is on, until when. Thread-safe."""

    def __init__(self, clock: Callable[[], float] = time.monotonic) -> None:
        self._clock = clock
        self._lock = threading.Lock()
        self._until: Optional[float] = None
        self._reason: Optional[str] = None

    @property
    def active(self) -> bool:
        with self._lock:
            return self._until is not None and self._clock() < self._until

    @property
    def expired(self) -> bool:
        """It was on and ran out by itself (the caller then ends it, once)."""
        with self._lock:
            return self._until is not None and self._clock() >= self._until

    @property
    def reason(self) -> Optional[str]:
        with self._lock:
            return self._reason

    def start(self, seconds: float, reason: Optional[str]) -> None:
        seconds = max(MIN_SECONDS, min(MAX_SECONDS, float(seconds)))
        with self._lock:
            self._until = self._clock() + seconds
            self._reason = reason

    def stop(self) -> bool:
        with self._lock:
            was = self._until is not None
            self._until = None
            self._reason = None
            return was


class ManualRescueCommandHandler:
    command_type = MANUAL_RESCUE

    def __init__(
        self,
        rescue: ManualRescue,
        halt: Callable[[], Optional[str]],
        on_changed: Callable[[bool], None],
        log: LogSink,
    ) -> None:
        self._rescue = rescue
        self._halt = halt
        self._on_changed = on_changed
        self._log = log

    def handle(self, command: CommandEnvelope, session: CommandSession) -> AckDecision:
        active = bool(command.payload.get("active"))
        reason = command.payload.get("reason")
        reason = str(reason)[:200] if reason else None
        try:
            seconds = float(command.payload.get("maxSeconds") or DEFAULT_SECONDS)
        except (TypeError, ValueError):
            seconds = DEFAULT_SECONDS

        def _after_ack() -> None:
            cancelled = None
            if active:
                # The goal goes first, then manual drive opens.
                cancelled = self._halt()
                self._rescue.start(seconds, reason)
            else:
                self._rescue.stop()
            self._on_changed(active)
            self._log.warning(
                f"[ManualRescue] {'ON' if active else 'OFF'} reason={reason!r} maxSeconds={seconds:.0f} "
                f"cancelledCommandId={cancelled}"
            )
            session.complete(OUTCOME_SUCCEEDED, result={"active": active, "cancelledCommandId": cancelled})

        return AckDecision.accept(after_ack=_after_ack)
