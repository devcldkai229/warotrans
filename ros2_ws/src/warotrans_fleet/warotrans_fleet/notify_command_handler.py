"""NOTIFY command: play one catalog voice announcement (voice_announcement.py).

Accept/reject is decided at once on the executor thread; the device write and the clip wait run on the player's own
thread, so heartbeat, telemetry, grants and the command watchdog never wait for audio. NOTIFY never moves the robot
and is refused while it drives (the Host sends it only after the MOVE ended).

Answers (the Host turns everything except a completed playback into a SKIPPED step with a warning):
- SUCCEEDED, completionEvidence ESTIMATED_COMPLETED: written to the module and its measured clip length waited out.
- FAILED VOICE_UNAVAILABLE / VOICE_CATALOG_MISMATCH: not provisioned / wrong catalog, nothing played.
- FAILED VOICE_WRITE_FAILED (NOT_TRIGGERED) / VOICE_IO_TIMEOUT (UNKNOWN) / VOICE_ALREADY_TRIGGERED (UNKNOWN).
- rejected BUSY: the robot is driving, or another announcement is still playing.
"""

from __future__ import annotations

from typing import Any, Callable, Mapping

from warotrans_fleet.command_contract import (
    OUTCOME_FAILED,
    OUTCOME_SUCCEEDED,
    REASON_BUSY,
    REASON_INVALID_PAYLOAD,
    CommandEnvelope,
    CommandRejected,
)
from warotrans_fleet.command_router import AckDecision, CommandSession, LogSink
from warotrans_fleet.voice_announcement import CATALOG, EVIDENCE_NOT_TRIGGERED, PlayOutcome, VoicePlayer

NOTIFY = "NOTIFY"

MIN_TIMEOUT_MS = 1_000
MAX_TIMEOUT_MS = 60_000


class NotifyCommandHandler:
    command_type = NOTIFY

    def __init__(self, player: VoicePlayer, *, busy: Callable[[], bool], log: LogSink) -> None:
        self._player = player
        self._busy = busy
        self._log = log

    def handle(self, command: CommandEnvelope, session: CommandSession) -> AckDecision:
        payload: Mapping[str, Any] = command.payload or {}
        purpose = str(payload.get("purpose") or "").strip().upper()
        if purpose not in CATALOG:
            raise CommandRejected(REASON_INVALID_PAYLOAD, f"unknown NOTIFY purpose {purpose!r}")
        catalog_version = str(payload.get("catalogVersion") or "").strip()
        try:
            timeout_ms = int(payload.get("timeoutMs") or 15_000)
        except (TypeError, ValueError):
            raise CommandRejected(REASON_INVALID_PAYLOAD, "timeoutMs must be an integer") from None
        timeout_ms = max(MIN_TIMEOUT_MS, min(MAX_TIMEOUT_MS, timeout_ms))
        if self._busy():
            raise CommandRejected(REASON_BUSY, "the robot is moving; NOTIFY plays only while it stands still")

        unavailable = self._player.unavailable_reason(purpose, catalog_version)
        if unavailable is not None:
            code, why = unavailable
            self._log.warning(f"[Notify] {purpose} not played: {code} {why}")
            result = {
                "purpose": purpose,
                "provider": self._player.provider,
                "playbackStatus": EVIDENCE_NOT_TRIGGERED,
                "completionEvidence": EVIDENCE_NOT_TRIGGERED,
                "reason": why,
            }
            return AckDecision.accept(after_ack=lambda: session.complete(
                OUTCOME_FAILED, error_code=code, error_message=why, result=result))

        if not self._player.try_reserve():
            raise CommandRejected(REASON_BUSY, "another announcement is still playing")

        command_id = command.command_id

        def _done(outcome: PlayOutcome) -> None:
            if outcome.succeeded:
                self._log.info(f"[Notify] {purpose} played ({outcome.result.get('durationMs')} ms, {self._player.provider})")
                session.complete(OUTCOME_SUCCEEDED, result=outcome.result)
            else:
                self._log.warning(f"[Notify] {purpose} not played: {outcome.error_code} {outcome.result.get('reason')}")
                session.complete(OUTCOME_FAILED, error_code=outcome.error_code,
                                 error_message=str(outcome.result.get("reason") or "")[:300], result=outcome.result)

        return AckDecision.accept(after_ack=lambda: self._player.play(command_id, purpose, timeout_ms, _done))
