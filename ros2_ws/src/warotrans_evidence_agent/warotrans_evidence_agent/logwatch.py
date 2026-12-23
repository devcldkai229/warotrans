"""Robot logs for investigations: a WARN+ stream and a black box (pure Python, no ROS: unit-tested).

- Stream: every WARN/ERROR/FATAL line of /rosout becomes a `robot.log` event. The same line repeated (numbers
  ignored) within REPEAT_WINDOW_S is folded into one event with a count, and at most MAX_EVENTS_PER_MIN go out per
  minute, so a node spamming warnings cannot flood the Pi, the uplink or the Recorder.
- Black box: the last BLACKBOX_SECONDS of all lines (INFO and up) stay in memory. A trigger — an ERROR/FATAL line,
  a Nav2 abort, a silent sensor, the gate closed while holding a grant — snapshots them into a `robot.blackbox`
  event (at most one per BLACKBOX_COOLDOWN_S), so the minutes before a fault are on record even when nobody asked.
- Key lines: a few INFO lines that decide an investigation go out as events of their own. Nav2 only ever says "goal
  CANCELED"; the gateway's line says who cancelled it and why (a new path wanted, the grant lost, an operator).
- All are also written to a daily JSONL file on the robot, kept RETENTION_DAYS days: what happened between trips
  (no Recorder run open) is not lost and can be collected later.
"""

from __future__ import annotations

import json
import os
import re
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Optional

DEBUG, INFO, WARN, ERROR, FATAL = 10, 20, 30, 40, 50
LEVEL_NAME = {DEBUG: "DEBUG", INFO: "INFO", WARN: "WARNING", ERROR: "ERROR", FATAL: "FATAL"}
REPEAT_WINDOW_S = 30.0
MAX_EVENTS_PER_MIN = 30
BLACKBOX_SECONDS = 120.0
BLACKBOX_MAX_LINES = 150
BLACKBOX_COOLDOWN_S = 60.0
LINE_CHARS = 240
BLACKBOX_MAX_CHARS = 14_000             # the Recorder keeps payloads up to 16 384 characters (else "truncated")
RETENTION_DAYS = 7
SELF_NODES = ("evidence_agent",)        # never log our own warnings back (a loop)
CANCEL_LINE = re.compile(r"^\[Nav2CancelRequested\] commandId=(\S+) reason=([A-Z_]+)")
HOLD_LINE = re.compile(r"^\[HoldReplan\] commandId=(\S+) (held .*)")
_NUM = re.compile(r"[-+]?\d+(?:\.\d+)?")


@dataclass
class LogLine:
    at: float                            # wall clock (s)
    level: int
    name: str
    msg: str

    def text(self) -> str:
        stamp = time.strftime("%H:%M:%S", time.gmtime(self.at)) + f".{int(self.at % 1 * 1000):03d}"
        return f"{stamp} {LEVEL_NAME.get(self.level, self.level)} [{self.name}] {self.msg[:LINE_CHARS]}"


@dataclass
class _Repeat:
    first: float
    last: float
    count: int
    line: LogLine


@dataclass
class LogWatch:
    ring: deque = field(default_factory=lambda: deque(maxlen=2000))
    _repeats: dict = field(default_factory=dict)
    _sent: deque = field(default_factory=deque)          # wall times of stream events sent in the last minute
    _last_blackbox: float = -1e18
    suppressed: int = 0
    _hold: tuple = ("", "")              # the last [HoldReplan] line: (command, why)

    def offer(self, line: LogLine) -> list[dict]:
        """One /rosout line. Returns the events to send now (stream and/or black box)."""
        if line.name.endswith(SELF_NODES) or line.level < INFO:
            return []
        self.ring.append(line)
        while self.ring and line.at - self.ring[0].at > BLACKBOX_SECONDS:
            self.ring.popleft()
        out: list[dict] = []
        if line.level == INFO and line.msg.startswith("["):
            ev = self._key_line(line)
            if ev is not None:
                out.append(ev)
        if line.level >= WARN:
            ev = self._stream(line)
            if ev is not None:
                out.append(ev)
        if line.level >= ERROR:
            bb = self.blackbox(f"{LEVEL_NAME[line.level]} [{line.name}] {line.msg[:120]}", line.at)
            if bb is not None:
                out.append(bb)
        return out

    def _key_line(self, line: LogLine) -> Optional[dict]:
        held = HOLD_LINE.match(line.msg)
        if held is not None:
            self._hold = (held.group(1), held.group(2)[:160])
            return None
        m = CANCEL_LINE.match(line.msg)
        if m is None:
            return None
        command, reason = m.group(1), m.group(2)
        payload = {"commandId": command, "reason": reason, "requestedBy": line.name}
        if reason == "REPLAN" and self._hold[0] == command:
            payload["detail"] = self._hold[1]
            self._hold = ("", "")
        why = f" ({payload['detail']})" if "detail" in payload else ""
        return {"eventType": "nav2.cancel.requested", "category": "NAVIGATION", "severity": "INFO", "at": line.at,
                "payload": payload, "message": f"{line.name} asked Nav2 to cancel the goal: {reason}{why}"}

    def _stream(self, line: LogLine) -> Optional[dict]:
        key = (line.name, _NUM.sub("#", line.msg)[:200])
        rep = self._repeats.get(key)
        if rep is not None and line.at - rep.first <= REPEAT_WINDOW_S:
            rep.count += 1
            rep.last = line.at
            return None
        self._repeats[key] = _Repeat(line.at, line.at, 1, line)
        if len(self._repeats) > 500:
            self._repeats = {k: v for k, v in self._repeats.items() if line.at - v.last <= REPEAT_WINDOW_S}
        prev_count = rep.count if rep is not None else 0
        while self._sent and line.at - self._sent[0] > 60.0:
            self._sent.popleft()
        if len(self._sent) >= MAX_EVENTS_PER_MIN:
            self.suppressed += 1
            return None
        self._sent.append(line.at)
        payload = {"logger": line.name, "level": LEVEL_NAME.get(line.level), "text": line.msg[:1000]}
        if prev_count > 1:
            payload["previousRepeats"] = prev_count       # the same line came that many times in the last window
        if self.suppressed:
            payload["suppressedBefore"] = self.suppressed
            self.suppressed = 0
        return {"eventType": "robot.log", "category": "SYSTEM",
                "severity": "ERROR" if line.level >= ERROR else "WARNING", "at": line.at, "payload": payload,
                "message": f"[{line.name}] {line.msg[:300]}"}

    def blackbox(self, trigger: str, now: float) -> Optional[dict]:
        """Snapshot of the last BLACKBOX_SECONDS, at most once per BLACKBOX_COOLDOWN_S."""
        if now - self._last_blackbox < BLACKBOX_COOLDOWN_S:
            return None
        self._last_blackbox = now
        lines = [x.text() for x in self.ring if now - x.at <= BLACKBOX_SECONDS][-BLACKBOX_MAX_LINES:]
        while lines and sum(len(x) + 8 for x in lines) > BLACKBOX_MAX_CHARS:    # newest lines matter most
            lines.pop(0)
        tail = "\n".join(lines[-30:])
        return {"eventType": "robot.blackbox", "category": "SYSTEM", "severity": "WARNING", "at": now,
                "payload": {"trigger": trigger, "seconds": BLACKBOX_SECONDS, "lines": lines},
                "message": f"black box ({trigger[:100]}), last lines:\n{tail[-3000:]}"}


class DailyLog:
    """Append-only JSONL per UTC day under `directory`; files older than RETENTION_DAYS are deleted."""

    def __init__(self, directory: str, retention_days: int = RETENTION_DAYS) -> None:
        self.directory = directory
        self.retention_s = retention_days * 86400
        os.makedirs(directory, exist_ok=True)
        self._pruned_day = ""

    def write(self, event: dict) -> None:
        day = time.strftime("%Y-%m-%d", time.gmtime(event.get("at") or time.time()))
        try:
            with open(os.path.join(self.directory, f"{day}.jsonl"), "a", encoding="utf-8") as f:
                f.write(json.dumps(event, ensure_ascii=False) + "\n")
        except OSError:
            return
        if day != self._pruned_day:
            self._pruned_day = day
            self.prune()

    def prune(self, now: Optional[float] = None) -> int:
        now = now or time.time()
        removed = 0
        for name in os.listdir(self.directory):
            path = os.path.join(self.directory, name)
            if name.endswith(".jsonl") and now - os.path.getmtime(path) > self.retention_s:
                try:
                    os.remove(path)
                    removed += 1
                except OSError:
                    pass
        return removed
