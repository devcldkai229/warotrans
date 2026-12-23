"""Voice announcements for NOTIFY: fixed catalog, per-robot manifest, receipts and one serialized player.

The Host picks a *purpose*; the robot plays the clip the manifest maps it to. Text never travels as audio: the
clips are provisioned on the voice module, and the manifest records which frame plays which clip and how long the
measured clip lasts. A manifest entry left null means "not provisioned": that purpose answers VOICE_UNAVAILABLE.

Safety of the advisory: a purpose is played at most once per command id, even across a gateway restart (receipts
are written *before* the device write, so a crash mid-write is reported UNKNOWN and never replayed). One device
operation at a time; a write that does not return in time marks the device stuck until the process restarts.
"""

from __future__ import annotations

import json
import os
import threading
import time
from collections import OrderedDict
from dataclasses import dataclass, field
from typing import Any, Callable, Mapping, Optional

from warotrans_fleet.voice_drivers import VoiceDriver

CATALOG_VERSION = "1"
LOCALE = "en-US"

#: The V1 catalog (must match the Host's NotifyPurposeCatalog word for word).
CATALOG: Mapping[str, str] = {
    "PICKUP": "I have arrived at the pickup point. Please load the containers onto the robot.",
    "DROPOFF": "I have arrived at the delivery point. Please unload the containers from the robot.",
    "QUALITY_INSPECTION": "I have arrived at the quality inspection point.",
    "JOB_COMPLETED": "I have completed the job.",
}

# Result vocabulary (Host reads completionEvidence; anything but the two *_COMPLETED is a skip with a warning).
EVIDENCE_DEVICE_CONFIRMED = "DEVICE_CONFIRMED_COMPLETED"
EVIDENCE_ESTIMATED = "ESTIMATED_COMPLETED"
EVIDENCE_NOT_TRIGGERED = "NOT_TRIGGERED"
EVIDENCE_UNKNOWN = "UNKNOWN"

ERROR_VOICE_UNAVAILABLE = "VOICE_UNAVAILABLE"
ERROR_VOICE_WRITE_FAILED = "VOICE_WRITE_FAILED"
ERROR_VOICE_IO_TIMEOUT = "VOICE_IO_TIMEOUT"
ERROR_VOICE_ALREADY_TRIGGERED = "VOICE_ALREADY_TRIGGERED"
ERROR_VOICE_PLAYBACK_TIMEOUT = "VOICE_PLAYBACK_TIMEOUT"
ERROR_CATALOG_MISMATCH = "VOICE_CATALOG_MISMATCH"


@dataclass(frozen=True)
class Phrase:
    frame: tuple[int, ...]
    duration_ms: int


@dataclass(frozen=True)
class VoiceManifest:
    catalog_version: str
    provider: str
    phrases: Mapping[str, Phrase] = field(default_factory=dict)
    i2c_bus: int = 1
    i2c_address: int = 0x34
    i2c_register: int = 0x6E
    serial_port: str = ""
    serial_baud: int = 0

    def phrase(self, purpose: str) -> Optional[Phrase]:
        return self.phrases.get(purpose)

    @property
    def provisioned(self) -> list[str]:
        return [p for p in CATALOG if p in self.phrases]


def parse_manifest(data: Mapping[str, Any]) -> VoiceManifest:
    """Builds a manifest; a purpose whose frame or duration is null/missing is simply not provisioned."""
    i2c = data.get("i2c") or {}
    ser = data.get("serial") or {}
    phrases: dict[str, Phrase] = {}
    for purpose, entry in (data.get("phrases") or {}).items():
        if purpose not in CATALOG:
            raise ValueError(f"manifest purpose {purpose!r} is not in catalog v{CATALOG_VERSION}")
        entry = entry or {}
        frame = entry.get("frame")
        duration = entry.get("durationMs")
        if frame is None or duration is None:
            continue
        frame_t = tuple(int(b) for b in frame)
        if not frame_t or any(not 0 <= b <= 0xFF for b in frame_t):
            raise ValueError(f"manifest {purpose}: frame must be 1+ bytes 0..255")
        if not 100 <= int(duration) <= 60_000:
            raise ValueError(f"manifest {purpose}: durationMs must be 100..60000")
        phrases[purpose] = Phrase(frame_t, int(duration))
    frames = [p.frame for p in phrases.values()]
    if len(set(frames)) != len(frames):
        raise ValueError("manifest: two purposes share one frame")
    return VoiceManifest(
        catalog_version=str(data.get("catalogVersion") or ""),
        provider=str(data.get("provider") or "").upper(),
        phrases=phrases,
        i2c_bus=int(i2c.get("bus", 1)),
        i2c_address=int(i2c.get("address", 0x34)),
        i2c_register=int(i2c.get("register", 0x6E)),
        serial_port=str(ser.get("port") or ""),
        serial_baud=int(ser.get("baud") or 0),
    )


def load_manifest(path: str) -> VoiceManifest:
    import yaml

    with open(os.path.expanduser(path), encoding="utf-8") as fh:
        return parse_manifest(yaml.safe_load(fh) or {})


class ReceiptStore:
    """commandId → state, kept in a small JSON file so a redelivered command after a restart is never replayed."""

    def __init__(self, path: Optional[str], *, capacity: int = 200) -> None:
        self._path = os.path.expanduser(path) if path else None
        self._capacity = max(10, int(capacity))
        self._lock = threading.Lock()
        self._items: "OrderedDict[str, dict[str, Any]]" = OrderedDict()
        if self._path and os.path.exists(self._path):
            try:
                with open(self._path, encoding="utf-8") as fh:
                    for key, value in (json.load(fh) or {}).items():
                        self._items[str(key)] = dict(value)
            except (OSError, ValueError):
                self._items.clear()  # a damaged file is not a reason to stop the gateway

    def get(self, command_id: str) -> Optional[dict[str, Any]]:
        with self._lock:
            item = self._items.get(command_id)
            return dict(item) if item is not None else None

    def put(self, command_id: str, **values: Any) -> None:
        with self._lock:
            item = self._items.pop(command_id, {})
            item.update(values)
            self._items[command_id] = item
            while len(self._items) > self._capacity:
                self._items.popitem(last=False)
            self._save()

    def _save(self) -> None:
        if not self._path:
            return
        os.makedirs(os.path.dirname(self._path) or ".", exist_ok=True)
        tmp = self._path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as fh:
            json.dump(self._items, fh)
            fh.flush()
            os.fsync(fh.fileno())
        os.replace(tmp, self._path)


@dataclass(frozen=True)
class PlayOutcome:
    succeeded: bool
    error_code: Optional[str]
    result: dict[str, Any]


class VoicePlayer:
    """Plays one purpose at a time on its own thread; reports through a callback (never on the caller's thread)."""

    def __init__(
        self,
        driver: Optional[VoiceDriver],
        manifest: Optional[VoiceManifest],
        receipts: ReceiptStore,
        *,
        io_timeout_sec: float = 2.0,
        sleep: Callable[[float], None] = time.sleep,
        monotonic: Callable[[], float] = time.monotonic,
        start_thread: Optional[Callable[[Callable[[], None]], None]] = None,
    ) -> None:
        self._driver = driver
        self._manifest = manifest
        self._receipts = receipts
        self._io_timeout = float(io_timeout_sec)
        self._sleep = sleep
        self._monotonic = monotonic
        self._start = start_thread or _daemon
        self._lock = threading.Lock()
        self._busy = False
        self._stuck = False

    @property
    def provider(self) -> str:
        return self._driver.provider if self._driver is not None else "NONE"

    def unavailable_reason(self, purpose: str, catalog_version: str) -> Optional[tuple[str, str]]:
        """(error code, why) when this purpose cannot be played here; None when it can."""
        if self._driver is None or self._manifest is None:
            return ERROR_VOICE_UNAVAILABLE, "no voice module configured"
        if self._stuck:
            return ERROR_VOICE_UNAVAILABLE, "voice module did not answer earlier; restart the gateway"
        if catalog_version != CATALOG_VERSION or self._manifest.catalog_version != CATALOG_VERSION:
            return ERROR_CATALOG_MISMATCH, (
                f"catalog v{catalog_version} asked, robot v{CATALOG_VERSION}, manifest v{self._manifest.catalog_version}"
            )
        if self._manifest.phrase(purpose) is None:
            return ERROR_VOICE_UNAVAILABLE, f"{purpose} is not provisioned on this robot's voice module"
        return None

    @property
    def busy(self) -> bool:
        with self._lock:
            return self._busy

    def try_reserve(self) -> bool:
        with self._lock:
            if self._busy:
                return False
            self._busy = True
            return True

    def play(self, command_id: str, purpose: str, timeout_ms: int, done: Callable[[PlayOutcome], None]) -> None:
        """Runs on a worker thread; the caller must have reserved the player (try_reserve)."""
        self._start(lambda: self._run(command_id, purpose, timeout_ms, done))

    # ------------------------------------------------------------------ worker

    def _run(self, command_id: str, purpose: str, timeout_ms: int, done: Callable[[PlayOutcome], None]) -> None:
        try:
            outcome = self._play(command_id, purpose, timeout_ms)
        except Exception as exc:  # noqa: BLE001 - an advisory must always answer
            outcome = self._fail(purpose, ERROR_VOICE_WRITE_FAILED, EVIDENCE_UNKNOWN, f"{type(exc).__name__}: {exc}")
        finally:
            with self._lock:
                self._busy = False
        done(outcome)

    def _play(self, command_id: str, purpose: str, timeout_ms: int) -> PlayOutcome:
        previous = self._receipts.get(command_id)
        if previous is not None:
            # Seen before (redelivered after a restart): the clip may already have played. Never play it again.
            return self._fail(purpose, ERROR_VOICE_ALREADY_TRIGGERED, EVIDENCE_UNKNOWN,
                              f"command already {previous.get('state', 'seen')}")
        assert self._driver is not None and self._manifest is not None
        phrase = self._manifest.phrase(purpose)
        assert phrase is not None

        self._receipts.put(command_id, state="TRIGGERING", purpose=purpose, at=time.time())
        error: list[BaseException] = []
        finished = threading.Event()

        def _write() -> None:
            try:
                self._driver.trigger(phrase.frame)
            except BaseException as exc:  # noqa: BLE001
                error.append(exc)
            finally:
                finished.set()

        writer = threading.Thread(target=_write, name="voice-io", daemon=True)
        writer.start()
        if not finished.wait(self._io_timeout):
            # The kernel did not return: whether the module got the frame is unknown. Do not touch it again.
            self._stuck = True
            self._receipts.put(command_id, state="UNKNOWN")
            return self._fail(purpose, ERROR_VOICE_IO_TIMEOUT, EVIDENCE_UNKNOWN,
                              f"device write did not return within {self._io_timeout:.1f} s")
        if error:
            self._receipts.put(command_id, state="FAILED")
            # A refused write (NACK / no device) did not reach the module: nothing was played.
            return self._fail(purpose, ERROR_VOICE_WRITE_FAILED, EVIDENCE_NOT_TRIGGERED,
                              f"{type(error[0]).__name__}: {error[0]}")

        self._receipts.put(command_id, state="TRIGGERED")
        started = self._monotonic()
        budget_s = max(0.0, int(timeout_ms) / 1000.0)
        wait_s = phrase.duration_ms / 1000.0
        if wait_s > budget_s:
            self._sleep(budget_s)
            return self._fail(purpose, ERROR_VOICE_PLAYBACK_TIMEOUT, EVIDENCE_UNKNOWN,
                              f"clip lasts {phrase.duration_ms} ms, command allows {timeout_ms} ms")
        self._sleep(wait_s)
        elapsed_ms = int(round((self._monotonic() - started) * 1000))
        self._receipts.put(command_id, state="COMPLETED")
        return PlayOutcome(True, None, {
            "purpose": purpose,
            "provider": self.provider,
            "playbackStatus": EVIDENCE_ESTIMATED,
            "completionEvidence": EVIDENCE_ESTIMATED,
            "catalogVersion": CATALOG_VERSION,
            "durationMs": elapsed_ms,
        })

    def _fail(self, purpose: str, code: str, evidence: str, reason: str) -> PlayOutcome:
        return PlayOutcome(False, code, {
            "purpose": purpose,
            "provider": self.provider,
            "playbackStatus": evidence,
            "completionEvidence": evidence,
            "catalogVersion": CATALOG_VERSION,
            "reason": reason[:300],
        })


def _daemon(fn: Callable[[], None]) -> None:
    threading.Thread(target=fn, name="voice-player", daemon=True).start()
