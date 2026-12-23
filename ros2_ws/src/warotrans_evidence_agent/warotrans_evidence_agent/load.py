"""How busy the Pi is, for investigations (pure Python, /proc only: no ROS, unit-tested).

An overloaded Pi shows up as unrelated complaints of several nodes (EKF "failed to meet update rate", the controller
missing its rate, a late authority): without a measurement nobody can tell that from a real fault of one of them.
One sample every SAMPLE_S; an event only when the Pi becomes overloaded (with the busiest processes) and when it is
back to normal. One plain reading goes out with every clock anchor, so "the CPU was fine" can be shown too.
"""

from __future__ import annotations

import os
from dataclasses import dataclass, field
from typing import Optional

SAMPLE_S = 5.0
HIGH_PERCENT = 92.0
NORMAL_PERCENT = 80.0
CONFIRM_SAMPLES = 2                      # this many samples in a row: a short burst (a job starting) is not overload
TOP_PROCESSES = 4


def _read(path: str) -> str:
    try:
        with open(path, encoding="utf-8", errors="replace") as f:
            return f.read()
    except OSError:
        return ""


def cpu_times(text: str) -> Optional[tuple[int, int]]:
    """(busy, total) jiffies from the first line of /proc/stat."""
    head = text.split("\n", 1)[0].split()
    if len(head) < 6 or head[0] != "cpu":
        return None
    v = [int(x) for x in head[1:9]]
    total = sum(v)
    return total - v[3] - v[4], total    # idle + iowait are not busy


def process_times(root: str = "/proc") -> dict[int, tuple[str, int]]:
    """pid → (name, cpu jiffies). Read only while the Pi looks overloaded: it opens one file per process."""
    out: dict[int, tuple[str, int]] = {}
    try:
        pids = [p for p in os.listdir(root) if p.isdigit()]
    except OSError:
        return out
    for pid in pids:
        text = _read(f"{root}/{pid}/stat")
        end = text.rfind(")")
        rest = text[end + 2:].split()
        if end < 0 or len(rest) < 13:
            continue
        args = _read(f"{root}/{pid}/cmdline").split("\0")
        out[int(pid)] = (process_name(text[text.find("(") + 1:end], args), int(rest[11]) + int(rest[12]))
    return out


def process_name(comm: str, args: list[str]) -> str:
    """A ROS node run by Python is "python3" in the kernel: the script's name says which node it is."""
    for a in args[1:4]:
        if a and not a.startswith("-") and comm.startswith("python"):
            return os.path.basename(a)[:40]
    return comm[:40]


@dataclass
class LoadWatch:
    root: str = "/proc"
    thermal: str = "/sys/class/thermal/thermal_zone0/temp"
    _last: Optional[tuple[int, int]] = None
    _procs: dict = field(default_factory=dict)
    _high: int = 0
    _normal: int = 0
    _since: Optional[float] = None       # monotonic time the overload started; None = not overloaded
    _peak: float = 0.0
    reading: dict = field(default_factory=dict)

    def sample(self, now: float) -> Optional[dict]:
        """One sample. Returns {"overload": bool, …} when the state changed, else None."""
        cur = cpu_times(_read(f"{self.root}/stat"))
        if cur is None:
            return None
        last, self._last = self._last, cur
        if last is None or cur[1] <= last[1]:
            return None
        cpu = round(100.0 * (cur[0] - last[0]) / (cur[1] - last[1]), 1)
        self.reading = {"cpuPercent": cpu, **self._context()}
        if self._since is None:
            self._high = self._high + 1 if cpu >= HIGH_PERCENT else 0
            if self._high == 0:
                self._procs = {}
                return None
            before, self._procs = self._procs, process_times(self.root)
            self._peak = max(self._peak, cpu) if self._high > 1 else cpu
            if self._high < CONFIRM_SAMPLES:
                return None
            self._since, self._normal = now, 0
            return {"overload": True, **self.reading, "top": self._top(before)}
        self._peak = max(self._peak, cpu)
        self._normal = self._normal + 1 if cpu < NORMAL_PERCENT else 0
        if self._normal < CONFIRM_SAMPLES:
            return None
        lasted, self._since, self._high, self._procs = now - self._since, None, 0, {}
        return {"overload": False, **self.reading, "peakPercent": self._peak, "lastedS": round(lasted, 1)}

    def _context(self) -> dict:
        out: dict = {}
        load = _read(f"{self.root}/loadavg").split()
        if load:
            out["load1"] = float(load[0])
        temp = _read(self.thermal).strip()
        if temp.lstrip("-").isdigit():
            out["tempC"] = round(int(temp) / 1000, 1)
        out["cores"] = os.cpu_count()
        return out

    def _top(self, before: dict) -> list[dict]:
        used = [(name, t - before[pid][1]) for pid, (name, t) in self._procs.items() if pid in before]
        hz = os.sysconf("SC_CLK_TCK") if hasattr(os, "sysconf") else 100
        rows = sorted((u for u in used if u[1] > 0), key=lambda u: -u[1])[:TOP_PROCESSES]
        return [{"process": name, "cpuPercentOfOneCore": round(100.0 * d / hz / SAMPLE_S)} for name, d in rows]
