"""STOP / RESUME / LOCALIZE commands from the backend (RB-03, operator re-localize).

STOP holds every motion until RESUME: the hold forces authority_ok to false, so cmd_vel_authority_gate drops every
velocity whatever produces it, and the active MOVE is cancelled. A software hold is not an emergency stop.
LOCALIZE publishes /initialpose at a pose the backend took from a map endpoint; refused while a MOVE is running,
because moving the robot's belief under a running goal sends it somewhere else.
"""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass
from typing import Callable, Optional

from warotrans_fleet.command_contract import (
    OUTCOME_FAILED,
    OUTCOME_SUCCEEDED,
    REASON_BUSY,
    REASON_INVALID_PAYLOAD,
    REASON_NOT_LOCALIZED,
    CommandEnvelope,
    CommandRejected,
    parse_navigate_target,
)
from warotrans_fleet.command_router import AckDecision, CommandSession, LogSink

STOP = "STOP"
RESUME = "RESUME"
LOCALIZE = "LOCALIZE"

MODE_STOP = "STOP"
MODE_PAUSE = "PAUSE"


@dataclass
class _HoldState:
    held: bool = False
    mode: Optional[str] = None
    reason: Optional[str] = None


class MotionHold:
    """Whether the robot holds all motion. Thread-safe; read by the authority publisher at 20 Hz."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._state = _HoldState()

    @property
    def held(self) -> bool:
        with self._lock:
            return self._state.held

    @property
    def mode(self) -> Optional[str]:
        with self._lock:
            return self._state.mode if self._state.held else None

    def engage(self, mode: str, reason: Optional[str]) -> None:
        with self._lock:
            self._state = _HoldState(True, mode, reason)

    def release(self) -> None:
        with self._lock:
            self._state = _HoldState()


class StopCommandHandler:
    command_type = STOP

    def __init__(
        self,
        hold: MotionHold,
        halt: Callable[[], Optional[str]],
        on_hold_changed: Callable[[bool], None],
        log: LogSink,
    ) -> None:
        self._hold = hold
        self._halt = halt
        self._on_hold_changed = on_hold_changed
        self._log = log

    def handle(self, command: CommandEnvelope, session: CommandSession) -> AckDecision:
        mode = str(command.payload.get("mode") or MODE_STOP).upper()
        if mode not in (MODE_STOP, MODE_PAUSE):
            mode = MODE_STOP
        reason = command.payload.get("reason")
        reason = str(reason)[:200] if reason else None

        def _after_ack() -> None:
            # Hold first: from this instant the gate drops velocities, even before Nav2 has cancelled its goal.
            self._hold.engage(mode, reason)
            self._on_hold_changed(True)
            cancelled = self._halt()
            self._log.warning(
                f"[MotionHold] engaged mode={mode} reason={reason!r} cancelledCommandId={cancelled}"
            )
            session.complete(OUTCOME_SUCCEEDED, result={"mode": mode, "cancelledCommandId": cancelled})

        return AckDecision.accept(after_ack=_after_ack)


class ResumeCommandHandler:
    command_type = RESUME

    def __init__(self, hold: MotionHold, on_hold_changed: Callable[[bool], None], log: LogSink) -> None:
        self._hold = hold
        self._on_hold_changed = on_hold_changed
        self._log = log

    def handle(self, command: CommandEnvelope, session: CommandSession) -> AckDecision:
        def _after_ack() -> None:
            was = self._hold.held
            self._hold.release()
            self._on_hold_changed(False)
            self._log.info(f"[MotionHold] released (was held={was})")
            session.complete(OUTCOME_SUCCEEDED, result={"wasHeld": was})

        return AckDecision.accept(after_ack=_after_ack)


class LocalizeCommandHandler:
    command_type = LOCALIZE

    def __init__(
        self,
        publish_initial_pose: Callable[[float, float, float], None],
        busy: Callable[[], bool],
        log: LogSink,
        map_frame: str = "map",
    ) -> None:
        self._publish = publish_initial_pose
        self._busy = busy
        self._log = log
        self._map_frame = map_frame

    def handle(self, command: CommandEnvelope, session: CommandSession) -> AckDecision:
        if self._busy():
            raise CommandRejected(REASON_BUSY, "a MOVE is running; stop or cancel it before re-localizing")
        target = parse_navigate_target(command.payload, map_frame=self._map_frame)

        def _after_ack() -> None:
            self._publish(target.x, target.y, target.yaw)
            self._log.info(
                f"[Localize] initial pose published x={target.x:.3f} y={target.y:.3f} yaw={target.yaw:.4f} "
                f"endpoint={command.payload.get('endpointCode')}"
            )
            session.complete(OUTCOME_SUCCEEDED, result={"x": target.x, "y": target.y, "yaw": target.yaw})

        return AckDecision.accept(after_ack=_after_ack)


STEP_BACK = "STEP_BACK"
STEP_BACK_MIN_M = 0.05
STEP_BACK_MAX_M = 0.50
# One guarded BackUp at a time: recovery_guard (max_backup_m 0.12) and the gateway's traffic check
# (recovery_backup_check_m 0.12) each authorize this much; a longer step back is several of them in a row.
STEP_BACK_PIECE_M = 0.10
# The turn in place after backing off (turnRad, + = left), away from the other robot (lab 2026-11-29).
STEP_BACK_MAX_TURN_RAD = 1.2
# Backing on after the turn (thenBackM), at the new heading: a sideways shift out of the other robot's way (lab
# 2026-11-30: backing straight off and turning in place left the robot on the line the other one had to drive along).
STEP_BACK_MAX_THEN_M = 0.40


def step_back_poses(
    pose: tuple[float, float, float], distance: float, spacing: float = 0.05, turn: float = 0.0, then_back: float = 0.0
) -> list[tuple[float, float, float]]:
    """The straight reverse line from ``pose`` (the robot keeps its heading), as plan poses for the traffic proposal; with
    a ``turn`` the last pose is repeated with the heading it turns to (a turn in place covers the same cells), and with
    ``then_back`` the reverse line on from there at that heading."""
    x, y, yaw = pose
    n = max(1, math.ceil(distance / spacing))
    poses = [(x - distance * k / n * math.cos(yaw), y - distance * k / n * math.sin(yaw), yaw) for k in range(n + 1)]
    if abs(turn) > 1e-3:
        ex, ey, _ = poses[-1]
        turned = math.atan2(math.sin(yaw + turn), math.cos(yaw + turn))
        poses.append((ex, ey, turned))
        if then_back > 1e-3:
            m = max(1, math.ceil(then_back / spacing))
            poses.extend((ex - then_back * k / m * math.cos(turned), ey - then_back * k / m * math.sin(turned), turned)
                         for k in range(1, m + 1))
    return poses


class StepBackCommandHandler:
    """STEP_BACK (lab 2026-11-28): back straight off ``distanceM`` along the heading, to part two robots stopped too close.

    The robot proposes the reverse line to traffic under this command, waits for the grant, then backs off in pieces of
    ``STEP_BACK_PIECE_M`` through the guarded BackUp: each piece is checked against the floor behind (LiDAR) and the
    grant, and the gate keeps checking while it moves. It stops at the first refusal and reports how far it got.
    Refused while the robot holds motion (STOP), runs a MOVE, or has no localized pose.
    """

    command_type = STEP_BACK

    def __init__(
        self,
        *,
        held: Callable[[], bool],
        busy: Callable[[], bool],
        pose: Callable[[], Optional[tuple[float, float, float]]],
        propose: Callable[[list, str], None],
        grant_ready: Callable[[str], bool],
        backup: Callable[[float, float], Optional[str]],
        finish: Callable[[str], None],
        log: LogSink,
        spin: Optional[Callable[[float], Optional[str]]] = None,
        grant_timeout_sec: float = 15.0,
        sleep: Callable[[float], None] = time.sleep,
        monotonic: Callable[[], float] = time.monotonic,
        run_async: Optional[Callable[[Callable[[], None]], None]] = None,
    ) -> None:
        self._held = held
        self._busy = busy
        self._pose = pose
        self._propose = propose
        self._grant_ready = grant_ready
        self._backup = backup
        self._spin = spin
        self._finish = finish
        self._log = log
        self._grant_timeout = grant_timeout_sec
        self._sleep = sleep
        self._monotonic = monotonic
        self._run_async = run_async or (lambda fn: threading.Thread(target=fn, name="step-back", daemon=True).start())
        self.active: Optional[str] = None

    def handle(self, command: CommandEnvelope, session: CommandSession) -> AckDecision:
        if self._held():
            raise CommandRejected(REASON_BUSY, "motion is held (STOP); resume first")
        if self._busy() or self.active is not None:
            raise CommandRejected(REASON_BUSY, "a MOVE or a step back is running")
        try:
            distance = float(command.payload.get("distanceM"))
            speed = float(command.payload.get("speedMps") or 0.08)
            turn = float(command.payload.get("turnRad") or 0.0)
            then_back = float(command.payload.get("thenBackM") or 0.0)
        except (TypeError, ValueError):
            raise CommandRejected(REASON_INVALID_PAYLOAD, "distanceM required") from None
        if not (abs(turn) <= STEP_BACK_MAX_TURN_RAD):
            raise CommandRejected(REASON_INVALID_PAYLOAD, f"turnRad <= {STEP_BACK_MAX_TURN_RAD}")
        if not (0.0 <= then_back <= STEP_BACK_MAX_THEN_M):
            raise CommandRejected(REASON_INVALID_PAYLOAD, f"thenBackM 0-{STEP_BACK_MAX_THEN_M}")
        if self._spin is None:
            turn = 0.0  # no guarded spin on this robot: back straight only
        if abs(turn) <= 1e-3:
            then_back = 0.0
        if not (STEP_BACK_MIN_M <= distance <= STEP_BACK_MAX_M) or not (0.0 < speed <= 0.15):
            raise CommandRejected(REASON_INVALID_PAYLOAD, f"distanceM {STEP_BACK_MIN_M}-{STEP_BACK_MAX_M}, speedMps <= 0.15")
        pose = self._pose()
        if pose is None:
            raise CommandRejected(REASON_NOT_LOCALIZED, "no localized pose")
        command_id = command.command_id
        self.active = command_id

        def _run() -> None:
            done, stopped_by, turned, turn_stopped_by, after = 0.0, None, 0.0, None, 0.0
            try:
                self._propose(step_back_poses(pose, distance, turn=turn, then_back=then_back), command_id)
                deadline = self._monotonic() + self._grant_timeout
                while not self._grant_ready(command_id):
                    if self._held():
                        stopped_by = "MOTION_HELD"
                        break
                    if self._monotonic() > deadline:
                        stopped_by = "TRAFFIC_NOT_GRANTED"
                        break
                    self._sleep(0.1)
                while stopped_by is None and done < distance - 1e-3:
                    if self._held():
                        stopped_by = "MOTION_HELD"
                        break
                    piece = min(STEP_BACK_PIECE_M, distance - done)
                    stopped_by = self._backup(piece, speed)
                    if stopped_by is None:
                        done += piece
                # Then turn away from the other robot (guarded spin: floor around it, traffic grant), so the next plan
                # leaves the line the two met on. A refused turn still counts as a step back.
                if stopped_by is None and done > 0.0 and abs(turn) > 1e-3 and self._spin is not None and not self._held():
                    turn_stopped_by = self._spin(turn)
                    if turn_stopped_by is None:
                        turned = turn
                # Then back on at the new heading: sideways out of the other robot's way. Refused: it stays turned.
                while turn_stopped_by is None and abs(turned) > 1e-3 and after < then_back - 1e-3 and not self._held():
                    piece = min(STEP_BACK_PIECE_M, then_back - after)
                    if self._backup(piece, speed) is not None:
                        break
                    after += piece
            except Exception as exc:  # noqa: BLE001 - reported, never left running
                stopped_by = f"INTERNAL_ERROR:{exc!r}"[:120]
            finally:
                self._finish(command_id)
                self.active = None
            result = {"distanceM": round(done, 3), "requestedM": distance, "stoppedBy": stopped_by}
            if abs(turn) > 1e-3:
                result.update({"turnedRad": round(turned, 3), "requestedTurnRad": turn, "turnStoppedBy": turn_stopped_by})
            if then_back > 1e-3:
                result.update({"thenBackM": round(after, 3), "requestedThenBackM": then_back})
            if done > 0.0:
                self._log.info(
                    f"[StepBack] {command_id} backed {done:.2f}/{distance:.2f} m stoppedBy={stopped_by}"
                    f" turned {turned:+.2f}/{turn:+.2f} rad turnStoppedBy={turn_stopped_by} then {after:.2f}/{then_back:.2f} m"
                )
                session.complete(OUTCOME_SUCCEEDED, result=result)
            else:
                self._log.warning(f"[StepBack] {command_id} did not move: {stopped_by}")
                session.complete(OUTCOME_FAILED, error_code=stopped_by or "NOT_MOVED", result=result)

        return AckDecision.accept(after_ack=lambda: self._run_async(_run))
