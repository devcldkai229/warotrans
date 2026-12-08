"""Cloud Live Camera relay on the robot (design §10): outbound only, and only while someone watches.

The robot asks the Recorder (its own Evidence credential, HTTPS) whether a viewer holds a lease. Nobody: it asks again
later and sends nothing. Somebody: it takes the latest JPEG of the existing camera node (``/snapshot.jpg`` on
localhost: no second camera process, no new encoder) at most ``maxFps`` times a second and POSTs it. A frame larger
than ``maxFrameBytes`` is dropped (lower the camera quality instead), a stale frame is never re-sent, and
``409 no_viewer`` ends the burst at once. No camera port has to be reachable from outside the robot.
"""

from __future__ import annotations

import threading
import time
import urllib.request
from typing import Callable, Optional

from .recorder_api import ApiError, RecorderApi

#: Ceiling on the robot side whatever the Recorder says (Pi CPU and uplink; navigation comes first).
MAX_FPS_CEILING = 3.0
IDLE_POLL_S = 2.0
IDLE_POLL_MAX_S = 10.0
ERROR_BACKOFF_MAX_S = 60.0


def local_snapshot(url: str = "http://127.0.0.1:8081/snapshot.jpg", timeout: float = 2.0) -> Optional[bytes]:
    """The camera node's latest frame, or None when it has none (camera starting, not installed)."""
    try:
        with urllib.request.urlopen(url, timeout=timeout) as resp:
            if resp.status != 200:
                return None
            return resp.read()
    except OSError:
        return None


def iso_now(wall: Callable[[], float] = time.time) -> str:
    t = wall()
    return time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(t)) + f".{int((t % 1) * 1000):03d}Z"


class LiveRelay:
    def __init__(self, api: RecorderApi, snapshot: Callable[[], Optional[bytes]], logger=None,
                 sleep: Callable[[float], None] = time.sleep, monotonic: Callable[[], float] = time.monotonic,
                 wall: Callable[[], float] = time.time) -> None:
        self.api, self.snapshot, self.log = api, snapshot, logger
        self._sleep, self._mono, self._wall = sleep, monotonic, wall
        self.frames_sent = 0
        self.frames_dropped = 0
        self.last_error = ""
        self._warned_size = False

    def _warn(self, text: str) -> None:
        self.last_error = text
        if self.log:
            self.log.warning(text)

    def step(self) -> float:
        """One decision: returns how long to wait before the next step."""
        try:
            demand = self.api.live_demand()
        except ApiError as exc:
            self._warn(f"live camera: demand unavailable ({exc.status})")
            return min(ERROR_BACKOFF_MAX_S, IDLE_POLL_S * 4)
        poll = max(1.0, float(demand.get("pollSeconds") or IDLE_POLL_S))
        if not demand.get("wanted"):
            return min(IDLE_POLL_MAX_S, poll)
        fps = min(MAX_FPS_CEILING, max(0.2, float(demand.get("maxFps") or 1.0)))
        max_bytes = int(demand.get("maxFrameBytes") or 200 * 1024)
        self.burst(fps, max_bytes, seconds=max(poll * 2, 4.0))
        return 0.0

    def burst(self, fps: float, max_bytes: int, seconds: float) -> None:
        """Sends frames for up to ``seconds`` (then the demand is asked again)."""
        interval = 1.0 / fps
        end = self._mono() + seconds
        last: Optional[bytes] = None
        while self._mono() < end:
            started = self._mono()
            frame = self.snapshot()
            if frame is None or frame == last:
                self._sleep(interval)
                continue
            if len(frame) > max_bytes:
                self.frames_dropped += 1
                if not self._warned_size:
                    self._warn(f"live camera: frame {len(frame)} B > {max_bytes} B dropped (lower the camera quality)")
                    self._warned_size = True
                self._sleep(interval)
                continue
            try:
                self.api.live_frame(frame, iso_now(self._wall))
                self.frames_sent += 1
                last = frame
            except ApiError as exc:
                if exc.code == "no_viewer" or exc.status == 409:
                    return
                if exc.status == 429:
                    self._sleep(interval)
                    continue
                self._warn(f"live camera: frame refused ({exc.status})")
                return
            self._sleep(max(0.0, interval - (self._mono() - started)))

    def run(self, stop: threading.Event) -> None:
        while not stop.is_set():
            wait = self.step()
            if wait > 0:
                stop.wait(wait)
