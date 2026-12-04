"""Keeps the Nav2 costmap filter servers (keep-out, speed) active.

Lab V032 2026-12-02 (RBT-002, load ~14 on the Pi): after a stack restart lifecycle_manager_costmap_filters hung at
"Configuring speed_filter_mask_server" and never retried. Every filter server stayed unconfigured / inactive, the
global costmap logged "KeepoutFilter: Filter mask was not received", and Nav2 planned straight through the keep-out
strip; only the Host's keep-out check (KEEPOUT_VIOLATION, 80 times) stopped the robot from driving it.

After a start-up grace the guard asks each server for its lifecycle state every period: unconfigured -> configure,
inactive -> activate. Pure decision logic here (``next_transition``); the ROS service plumbing in ``CostmapFilterGuard``.
"""

from __future__ import annotations

import time
from typing import Any, Callable, Optional, Sequence

# lifecycle_msgs/msg/State and Transition ids
STATE_UNCONFIGURED = 1
STATE_INACTIVE = 2
STATE_ACTIVE = 3
TRANSITION_CONFIGURE = 1
TRANSITION_ACTIVATE = 3

DEFAULT_NODES = (
    "keepout_filter_mask_server",
    "keepout_costmap_filter_info_server",
    "keepout_planning_filter_mask_server",
    "keepout_planning_costmap_filter_info_server",
    "speed_filter_mask_server",
    "speed_costmap_filter_info_server",
)


def next_transition(state_id: int) -> Optional[int]:
    """The transition that brings a filter server towards active, or None (active, or a state to leave alone)."""
    if state_id == STATE_UNCONFIGURED:
        return TRANSITION_CONFIGURE
    if state_id == STATE_INACTIVE:
        return TRANSITION_ACTIVATE
    return None


class CostmapFilterGuard:
    def __init__(self, node: Any, names: Sequence[str] = DEFAULT_NODES, *, period_sec: float = 10.0,
                 grace_sec: float = 60.0, log: Optional[Any] = None,
                 clock: Callable[[], float] = time.monotonic) -> None:
        from lifecycle_msgs.srv import ChangeState, GetState

        self._node = node
        self._log = log or node.get_logger()
        self._clock = clock
        self._started = clock()
        self._grace = grace_sec
        self._busy: set[str] = set()
        self._get = {n: node.create_client(GetState, f"/{n}/get_state") for n in names}
        self._change = {n: node.create_client(ChangeState, f"/{n}/change_state") for n in names}
        self._GetState, self._ChangeState = GetState, ChangeState
        node.create_timer(period_sec, self.tick)

    def tick(self) -> None:
        if self._clock() - self._started < self._grace:
            return  # the lifecycle manager is still bringing them up
        for name, client in self._get.items():
            if name in self._busy or not client.service_is_ready():
                continue  # node not running on this robot (or still answering): nothing to do
            self._busy.add(name)
            future = client.call_async(self._GetState.Request())
            future.add_done_callback(lambda f, n=name: self._on_state(n, f))

    def _on_state(self, name: str, future: Any) -> None:
        try:
            state = future.result().current_state
            transition = next_transition(int(state.id))
            if transition is None:
                self._busy.discard(name)
                return
            self._log.warning(
                f"[CostmapFilterGuard] {name} is {state.label}: "
                f"{'configuring' if transition == TRANSITION_CONFIGURE else 'activating'} it (its lifecycle manager left it there)")
            req = self._ChangeState.Request()
            req.transition.id = transition
            done = self._change[name].call_async(req)
            done.add_done_callback(lambda f, n=name: self._on_changed(n, f))
        except Exception as exc:  # noqa: BLE001 - a guard that fails must never take the gateway down
            self._busy.discard(name)
            self._log.warning(f"[CostmapFilterGuard] {name}: {type(exc).__name__}: {exc}")

    def _on_changed(self, name: str, future: Any) -> None:
        self._busy.discard(name)
        try:
            ok = bool(future.result().success)
        except Exception:  # noqa: BLE001
            ok = False
        self._log.info(f"[CostmapFilterGuard] {name}: transition {'done' if ok else 'FAILED'}")
