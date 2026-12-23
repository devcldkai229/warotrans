"""Deterministic, motor-less robot client for the traffic E2E harness.

It runs the robot gateway's own logic — CommandRouter/MoveCommandHandler (ACK/RESULT contract), SemanticTrafficClient
(plan proposal, grant checks, reservation containment, verified exits) and AuthorityGateLogic (cmd_vel gate) —
against the real backend over the real broker, on its own topic prefix and robot code. Nothing here drives hardware:
"Nav2" is a straight-line planner and the pose advances along it only while the gate forwards velocity.

Recorded for assertions: every gate decision, every pose step taken (and whether the gate allowed it), every
authority message received.
"""

from __future__ import annotations

import logging
import math
import os
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Optional

FLEET = Path(__file__).resolve().parents[2] / "ros2_ws" / "src" / "warotrans_fleet"
sys.path.insert(0, str(FLEET))

from warotrans_fleet.cmd_vel_authority_gate import AuthorityGateLogic  # noqa: E402
from warotrans_fleet.command_stack import build_command_stack  # noqa: E402
from warotrans_fleet.mqtt_publisher import ReconnectingMqttPublisher, default_paho_factory  # noqa: E402
from warotrans_fleet.navigator import (  # noqa: E402
    STATUS_ABORTED,
    STATUS_CANCELED,
    STATUS_SUCCEEDED,
    GoalCallbacks,
    GoalTicket,
    NavFeedback,
    NavGoal,
    NavResult,
)
from warotrans_fleet.payload_builder import build_heartbeat, build_telemetry  # noqa: E402
from warotrans_fleet.semantic_traffic_client import SemanticTrafficClient  # noqa: E402
from warotrans_fleet.sequence import SequenceClock  # noqa: E402

log = logging.getLogger("sim_robot")


@dataclass
class Step:
    t: float
    x: float
    y: float
    gate_open: bool


# Nav2's local planner (RPP use_collision_detection) on the local costmap, where the fleet layer marks the other robot's
# body (+2 cm) LETHAL: it does not drive into another robot, it stands and waits (lab 2026-11-30: two robots nose to nose
# in a yard stood until the NAVIGATE timed out). WARO_E2E_NAV_COLLISION=0 turns it off (the older, gate-only sim).
NAV_COLLISION = os.environ.get("WARO_E2E_NAV_COLLISION", "1") != "0"
NAV_LOOKAHEAD_M = 0.20
# Fault Injection Lab PR-01 (/api/lab, Lab:Enabled): the robot breaks down until the injection is stopped or its TTL ends.
# It stands still, reports this error code (the Host gives a faulted robot no work) and every NAVIGATE aborts, as Nav2
# does on a dead drive. Nothing else changes: it stays online and localized, its cargo stays on it.
BREAKDOWN_SCENARIO = "PR-01"
BREAKDOWN_ERROR = "ROBOT_DRIVE_FAULT"
NAV_STOP_GAP_M = 0.03


def body_corners(x: float, y: float, yaw: float, half_l: float, half_w: float, offset: float = 0.0) -> list[tuple[float, float]]:
    c, s = math.cos(yaw), math.sin(yaw)
    cx, cy = x + offset * c, y + offset * s
    return [(cx + c * lx - s * ly, cy + s * lx + c * ly)
            for lx, ly in ((half_l, half_w), (-half_l, half_w), (-half_l, -half_w), (half_l, -half_w))]


def _seg_dist(px: float, py: float, ax: float, ay: float, bx: float, by: float) -> float:
    vx, vy = bx - ax, by - ay
    ln = vx * vx + vy * vy
    t = 0.0 if ln <= 0 else max(0.0, min(1.0, ((px - ax) * vx + (py - ay) * vy) / ln))
    return math.hypot(px - (ax + t * vx), py - (ay + t * vy))


def body_gap(a: list[tuple[float, float]], b: list[tuple[float, float]]) -> float:
    """Smallest distance between two rectangles (0 when they touch or overlap)."""
    def separated() -> bool:
        for poly in (a, b):
            for i in range(4):
                (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % 4]
                nx, ny = y2 - y1, x1 - x2
                pa = [nx * x + ny * y for x, y in a]
                pb = [nx * x + ny * y for x, y in b]
                if max(pa) < min(pb) or max(pb) < min(pa):
                    return True
        return False
    if not separated():
        return 0.0
    best = 1e9
    for i in range(4):
        for j in range(4):
            best = min(best, _seg_dist(*a[i], *b[j], *b[(j + 1) % 4]), _seg_dist(*b[j], *a[i], *a[(i + 1) % 4]))
    return best


class StraightLineNav:
    """NavigatorPort: plans a straight line; the robot's pose only advances while its gate is open."""

    def __init__(self, robot: "SimRobot") -> None:
        self._robot = robot
        self.goal: Optional[NavGoal] = None
        self.callbacks: Optional[GoalCallbacks] = None
        self.path: list[tuple[float, float, float]] = []
        self.blocked_since: Optional[float] = None
        # A replan through this point (what Nav2 does around a new obstacle); None = straight to the goal.
        self.detour: Optional[tuple[float, float]] = None
        # Real planner output for this goal (fixture): followed point by point, never replanned to a straight line.
        self.route: list[tuple[float, float, float]] = []
        self.route_goal: Optional[NavGoal] = None  # the goal self.route was planned for
        self.lock = threading.Lock()

    def is_ready(self) -> bool:
        return True

    def send_goal(self, goal: NavGoal, ticket: GoalTicket, callbacks: GoalCallbacks) -> None:
        with self.lock:
            ticket.handle = object()
            self.goal, self.callbacks = goal, callbacks
            self.path = self._plan(goal)
            self.blocked_since = None
        callbacks.on_response(True, None)
        self._robot.publish_plan()
        if self._robot.broken:
            self._robot.abort_soon()  # a dead drive: Nav2 takes the goal, the controller fails at once

    def cancel_goal(self, ticket: GoalTicket, on_response) -> None:
        on_response(True, "ERROR_NONE")
        self._finish(STATUS_CANCELED)

    def _plan(self, goal: NavGoal) -> list[tuple[float, float, float]]:
        if self._robot.path_provider is not None:
            # A new goal is planned afresh (as Nav2 does); the same goal keeps its route and is trimmed below.
            if not self.route or self.route_goal is not goal:
                self.route = self._robot.path_provider(self._robot.x, self._robot.y, goal) or []
                self.route_goal = goal
            if self.route:
                # From the route point nearest to the robot on: a real replan starts at the robot's pose.
                i = min(range(len(self.route)), key=lambda k: math.hypot(self.route[k][0] - self._robot.x,
                                                                         self.route[k][1] - self._robot.y))
                self.route = self.route[i:]
                return [(self._robot.x, self._robot.y, self.route[0][2])] + self.route
        points = [(self._robot.x, self._robot.y)]
        if self.detour is not None:
            points.append(self.detour)
        points.append((goal.x, goal.y))
        path: list[tuple[float, float, float]] = []
        for (x0, y0), (x1, y1) in zip(points, points[1:]):
            yaw = math.atan2(y1 - y0, x1 - x0)
            n = max(2, int(math.hypot(x1 - x0, y1 - y0) / 0.1) + 1)
            path.extend((x0 + (x1 - x0) * i / (n - 1), y0 + (y1 - y0) * i / (n - 1), yaw) for i in range(n))
        return path

    def replan(self) -> None:
        with self.lock:
            if self.goal is not None:
                self.path = self._plan(self.goal)

    def _finish(self, status: int) -> None:
        with self.lock:
            cb, self.callbacks, self.goal, self.path = self.callbacks, None, None, []
        if cb is not None:
            cb.on_result(NavResult(status=status, error_code=None, error_message=None))

    def step(self, dt: float, gate_open: bool, speed: float) -> None:
        with self.lock:
            if self.goal is None or self.callbacks is None:
                return
            goal, cb = self.goal, self.callbacks
        remaining = math.hypot(goal.x - self._robot.x, goal.y - self._robot.y)
        if self.detour is not None and math.hypot(self.detour[0] - self._robot.x, self.detour[1] - self._robot.y) < 0.02:
            self.detour = None
        tx, ty = self.detour if self.detour is not None else (goal.x, goal.y)
        if self.route:
            while len(self.route) > 1 and math.hypot(self.route[0][0] - self._robot.x, self.route[0][1] - self._robot.y) < 0.02:
                self.route.pop(0)
            tx, ty = self.route[0][0], self.route[0][1]
        leg = math.hypot(tx - self._robot.x, ty - self._robot.y)
        if remaining < 0.02 and self.detour is None:
            # Like Nav2's goal checker: it turns to the goal's yaw before it succeeds (gate permitting). Parked at the
            # heading it arrived with, a robot facing west at EP-PARKING-B had its nose in ZONE-EAST-S (sim only).
            goal_yaw = getattr(goal, "yaw", None)
            if goal_yaw is not None and math.isfinite(goal_yaw) and abs(math.remainder(goal_yaw - self._robot.yaw, math.tau)) > 0.05:
                if not gate_open:
                    return
                step = math.remainder(goal_yaw - self._robot.yaw, math.tau)
                self._robot.yaw += max(-1.0 * dt, min(1.0 * dt, step))
                return
            self.route = []
            self._finish(STATUS_SUCCEEDED)
            return
        if leg < 1e-6:
            return
        if not gate_open:
            self.blocked_since = self.blocked_since or time.monotonic()
            # Nav2's progress checker: no movement for movement_time_allowance → abort.
            if time.monotonic() - self.blocked_since > self._robot.progress_timeout_sec:
                self.blocked_since = None
                self._finish(STATUS_ABORTED)
            return
        self.blocked_since = None
        d = min(leg, speed * dt)
        ux, uy = (tx - self._robot.x) / leg, (ty - self._robot.y) / leg
        if self._robot.robot_in_the_way(ux, uy, forward=True):
            self._robot.nav_blocked_ticks += 1
            return  # Nav2 stands behind the other robot (no progress, no abort: "waiting behind a robot")
        self._robot.move_by(ux * d, uy * d)
        cb.on_feedback(NavFeedback(distance_remaining=remaining, number_of_recoveries=0))


class _SimAutoLocalizeHandler:
    """AUTO_LOCALIZE of the sim robot: the gateway's contract (busy -> rejected, else ACK then RESULT), a sure match."""

    from warotrans_fleet.auto_localize import AUTO_LOCALIZE as command_type  # noqa: E402

    def __init__(self, robot: "SimRobot") -> None:
        self._robot = robot

    def handle(self, command, session):
        from warotrans_fleet.auto_localize import METHOD_CANDIDATE
        from warotrans_fleet.command_contract import OUTCOME_FAILED, OUTCOME_SUCCEEDED, REASON_BUSY, CommandRejected
        from warotrans_fleet.command_router import AckDecision

        r = self._robot
        if r.stack.move.active_command_id is not None or r.step_back.active:
            raise CommandRejected(REASON_BUSY, "a MOVE is running; stop or cancel it before localizing")

        def _work() -> None:
            time.sleep(0.3)
            r.auto_localizes += 1
            if not r.localized:
                session.complete(OUTCOME_FAILED, error_code="LOCALIZATION_NO_MATCH", result={"method": "NONE"})
                return
            session.complete(OUTCOME_SUCCEEDED, error_code=None, result={
                "method": METHOD_CANDIDATE, "reason": "sim", "score": 1.0,
                "x": round(r.x, 3), "y": round(r.y, 3), "yaw": round(r.yaw, 4)})

        return AckDecision.accept(after_ack=lambda: threading.Thread(target=_work, name="sim-auto-localize", daemon=True).start())


class SimRobot:
    #: Every sim robot of this process (the fleet layer of each robot sees the others).
    REGISTRY: list["SimRobot"] = []

    def corners(self, x: Optional[float] = None, y: Optional[float] = None, yaw: Optional[float] = None) -> list[tuple[float, float]]:
        return body_corners(self.x if x is None else x, self.y if y is None else y, self.yaw if yaw is None else yaw,
                            self.half_l, self.half_w, self.offset)

    def robot_in_the_way(self, ux: float, uy: float, forward: bool) -> bool:
        """Nav2 / the guarded BackUp would not drive on: another robot's body within NAV_STOP_GAP_M of where this body is
        NAV_LOOKAHEAD_M on, and closer than now."""
        if not NAV_COLLISION:
            return False
        yaw = math.atan2(uy, ux) if forward else self.yaw
        ahead = self.corners(self.x + ux * NAV_LOOKAHEAD_M, self.y + uy * NAV_LOOKAHEAD_M, yaw)
        now = self.corners()
        for other in SimRobot.REGISTRY:
            if other is self or other._stop.is_set() or not other.localized:
                continue
            theirs = other.corners()
            g_next = body_gap(ahead, theirs)
            if g_next < NAV_STOP_GAP_M and g_next < body_gap(now, theirs) - 1e-4:
                return True
        return False

    def __init__(
        self,
        *,
        code: str,
        x: float,
        y: float,
        fingerprint: str,
        zones: list[dict[str, Any]],
        prefix: str,
        map_code: str,
        host: str = "127.0.0.1",
        port: int = 1883,
        speed: float = 0.4,
        progress_timeout_sec: float = 20.0,
        path_provider=None,
    ) -> None:
        self.path_provider = path_provider
        self.code, self.x, self.y, self.yaw = code, x, y, 0.0
        # Bodies as in the RealRobot profile: R2 = RBT-002 (0.27 x 0.24), any other = RBT-001 (0.32 x 0.26, +5 cm).
        if code.endswith("-R2"):
            self.half_l, self.half_w, self.offset = 0.135, 0.12, 0.0
        else:
            self.half_l, self.half_w, self.offset = 0.16, 0.13, 0.05
        self.nav_blocked_ticks = 0
        self.breakdown: Optional[tuple[str, float]] = None  # (injectionId, monotonic end) of a PR-01 lab fault
        SimRobot.REGISTRY.append(self)
        self.prefix, self.map_code = prefix.rstrip("/"), map_code
        self.speed, self.progress_timeout_sec = speed, progress_timeout_sec
        self.seq = SequenceClock()
        self.localized = True
        self.heartbeat_enabled = True
        self.steps: list[Step] = []
        self.gate_log: list[tuple[float, bool, str]] = []
        self.authority_msgs: list[dict[str, Any]] = []
        self.acks: list[dict[str, Any]] = []
        self.results: list[dict[str, Any]] = []
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._gate = AuthorityGateLogic(max_age_sec=0.3)
        self._tick_ok = False
        self._link_was_up = False
        self._last_replan = 0.0

        self.mqtt = ReconnectingMqttPublisher(
            host=host,
            port=port,
            client_id=f"e2e-sim-{code}",
            client_factory=default_paho_factory,
            subscribe_topic=[self.topic("command"), f"{self.prefix}/traffic/epoch", self.topic("lab")],
            on_message=self._on_message,
            cut_passthrough_topic=self.topic("lab"),
        )
        self.client = SemanticTrafficClient(
            robot_code=code,
            topic_prefix=self.prefix,
            fingerprint=fingerprint,
            publish_json=lambda t, b: self.mqtt.publish(t, b, qos=1),
            set_authority_ok=lambda ok: self._gate.on_authority_ok(ok, time.monotonic()),
            zones=zones,
        )
        self.nav = StraightLineNav(self)
        # RB-03 STOP / RESUME, as the gateway registers them (control_command_handlers): a held robot refuses to move.
        from warotrans_fleet.control_command_handlers import MotionHold, ResumeCommandHandler, StopCommandHandler

        self.motion_hold = MotionHold()
        self.stack = build_command_stack(
            robot_code=code,
            publisher=self,
            navigator=self.nav,
            localization_provider=lambda: "LOCALIZED" if self.localized else "NOT_LOCALIZED",
            log=logging.getLogger(f"sim.{code}"),
            robot_map_version_code=map_code,
            traffic_mode="semantic_active",
            traffic_hold_active=lambda: self.client.held_for_traffic(),
            traffic_wait_active=lambda: self.client.waiting_behind_traffic(),
            # Like the real gateway: real travel counts as progress, not only a shrinking straight-line distance (a
            # detour away from the goal is not a blocked robot).
            arrival_pose=lambda: (self.x, self.y, self.yaw) if self.localized else None,
            motion_hold_active=lambda: self.motion_hold.held,
            # Like the gateway (2026-11-29): the backend says per goal whether the heading counts (headingRequired).
            ignore_goal_yaw=True,
        )
        hold_log = logging.getLogger(f"sim.{code}.hold")
        # Like the real gateway's LabController (PR-01): a broken-down robot refuses every drive it is sent.
        self.stack.router.interceptor = self._lab_intercept
        self.stack.router.register(StopCommandHandler(self.motion_hold, self.stack.move.halt, self._on_motion_hold_changed, hold_log))
        self.stack.router.register(ResumeCommandHandler(self.motion_hold, self._on_motion_hold_changed, hold_log))
        # STEP_BACK as the gateway registers it; the guarded BackUp is a straight reverse in _tick while the gate is open.
        from warotrans_fleet.control_command_handlers import StepBackCommandHandler

        self._reverse_left = 0.0
        self._reverse_done = threading.Event()
        self.step_backs: list[float] = []
        self.step_back_turns: list[float] = []
        self.step_back = StepBackCommandHandler(
            held=lambda: self.motion_hold.held,
            busy=lambda: self.stack.move.active_command_id is not None,
            pose=lambda: (self.x, self.y, self.yaw) if self.localized else None,
            propose=lambda poses, cid: self.client.on_plan(poses, goal=poses[-1], command_id=cid),
            grant_ready=lambda cid: self.client.grant is not None and self.client.grant.command_id == cid
            and self.client.is_grant_valid(),
            backup=self._sim_backup,
            finish=lambda cid: self.client.on_command_finished(cid),
            log=hold_log,
            spin=self._sim_spin,
        )
        self.stack.router.register(self.step_back)
        # AUTO_LOCALIZE as the gateway registers it (auto_localize.py): the Host asks for it after a Host or robot start
        # before it gives the robot work (dispatch 2026-11-30, LocalizationVerification). The sim knows where it stands, so
        # its scan always matches: same ACK / RESULT contract, the true pose as the match.
        self.auto_localizes = 0
        self.stack.router.register(_SimAutoLocalizeHandler(self))
        # LOCALIZE as the gateway registers it (operator re-localize; payload recovery "carried by hand to EP-PARKING-A"):
        # the real robot publishes /initialpose there. A sim robot has no belief apart from its pose, and the Host only
        # sends it once people put the robot there, so the pose jumps (= carry_to). Home sim 2026-12-04: without it the
        # LOCALIZE was refused UNSUPPORTED_COMMAND and the carried robot's body stayed in the middle of the lane.
        from warotrans_fleet.control_command_handlers import LocalizeCommandHandler

        self.localizes: list[tuple[float, float, float]] = []

        def _localize(x: float, y: float, yaw: float) -> None:
            self.carry_to(x, y)
            self.yaw = yaw
            self.localized = True
            self.localizes.append((x, y, yaw))

        self.stack.router.register(LocalizeCommandHandler(
            _localize, busy=lambda: self.stack.move.active_command_id is not None, log=hold_log))
        self._threads: list[threading.Thread] = []

    # ------------------------------------------------------------------ lifecycle

    def topic(self, leaf: str) -> str:
        return f"{self.prefix}/robots/{self.code}/{leaf}"

    def start(self) -> None:
        self.mqtt.start()
        for target, period in ((self._heartbeat, 1.0), (self._telemetry, 0.2), (self._tick, 0.05)):
            t = threading.Thread(target=self._loop, args=(target, period), daemon=True, name=f"{self.code}-{target.__name__}")
            t.start()
            self._threads.append(t)

    def stop(self) -> None:
        self._stop.set()
        self.mqtt.stop()

    def disconnect(self) -> None:
        """Robot vanishes from the network (no heartbeat, no MQTT)."""
        self.heartbeat_enabled = False
        self.mqtt.stop()

    def reconnect(self) -> None:
        self.heartbeat_enabled = True
        self.mqtt.start()

    def _loop(self, fn, period: float) -> None:
        while not self._stop.wait(period):
            try:
                fn()
            except Exception:  # noqa: BLE001
                log.exception("%s %s failed", self.code, fn.__name__)

    # ------------------------------------------------------------------ CommandEventPublisher (router → MQTT)

    def publish_ack(self, payload: dict[str, Any]) -> None:
        self.acks.append(payload)
        self.mqtt.publish(self.topic("command_ack"), payload, qos=1)

    def publish_result(self, payload: dict[str, Any]) -> None:
        self.results.append(payload)
        self.mqtt.publish(self.topic("command_result"), payload, qos=1)

    # ------------------------------------------------------------------ downlink

    # ------------------------------------------------------------------ Fault Injection Lab (PR-01, IOT-01)

    @property
    def broken(self) -> bool:
        return self.breakdown is not None and time.monotonic() < self.breakdown[1]

    def abort_soon(self) -> None:
        """The running goal aborts, as Nav2 reports it a moment later (never inside the call that sent it)."""
        def _abort() -> None:
            with self._lock:
                if self.nav.callbacks is not None and self.broken:
                    self.nav._finish(STATUS_ABORTED)
        threading.Timer(0.3, _abort).start()

    def _lab_intercept(self, command, session):
        from warotrans_fleet.command_router import AckDecision
        from warotrans_fleet.control_command_handlers import STEP_BACK
        from warotrans_fleet.command_contract import NAVIGATE_TO_POSE

        if command.command_type in (NAVIGATE_TO_POSE, STEP_BACK) and self.broken:
            log.warning("%s LAB %s refuses %s %s", self.code, BREAKDOWN_SCENARIO, command.command_type, command.command_id)
            return AckDecision.reject(BREAKDOWN_ERROR, "robot broken down (Fault Injection Lab PR-01)")
        return None

    def _on_lab(self, body: dict[str, Any]) -> None:
        if body.get("scenarioId") == "IOT-01":  # no network until cleared or the TTL ends, as the real gateway
            ttl = min(max(float(body.get("ttlSeconds") or 0), 1.0), 900.0)
            self.mqtt.cut_until(time.monotonic() + ttl if body.get("action") == "inject" else 0.0)
            log.warning("%s LAB IOT-01 %s", self.code, body.get("action"))
            return
        if body.get("scenarioId") != BREAKDOWN_SCENARIO:
            return  # the other lab faults are the real gateway's (lab_faults.py)
        injection = str(body.get("injectionId") or "")
        if body.get("action") == "inject":
            ttl = min(max(float(body.get("ttlSeconds") or 0), 1.0), 3600.0)
            self.breakdown = (injection, time.monotonic() + ttl)
            log.warning("%s LAB %s: broken down for %.0f s", self.code, BREAKDOWN_SCENARIO, ttl)
            # As the real gateway (lab_controller.py): its running MOVE ends FAILED ROBOT_DRIVE_FAULT (Nav2's goal is
            # cancelled first); the gate stays shut while it lasts (_tick).
            threading.Thread(target=self.stack.move.drive_fault,
                             args=(BREAKDOWN_ERROR, "drive fault (Fault Injection Lab PR-01)"), daemon=True).start()
        elif body.get("action") == "clear" and self.breakdown is not None and self.breakdown[0] == injection:
            self.breakdown = None
            log.warning("%s LAB %s cleared: drives again", self.code, BREAKDOWN_SCENARIO)

    def _on_message(self, topic: str, body: dict[str, Any]) -> None:
        with self._lock:
            if topic.endswith("/lab"):
                self._on_lab(body)
                return
            if topic.endswith("/traffic/epoch"):
                before = self.client.known_epoch
                self.client.on_epoch(body)
                if self.client.known_epoch != before:
                    self.publish_authority_state()
                return
            ack = self.client.handle_authority_command(body)
            if ack is not None:
                self.authority_msgs.append({"type": str(body.get("type")).upper(), **(body.get("payload") or {})})
                self.mqtt.publish(self.topic("command_ack"), ack, qos=1)
                return
            self.stack.router.handle_message(body)

    # ------------------------------------------------------------------ uplink

    def replan_through(self, point: Optional[tuple[float, float]]) -> None:
        """Nav2 replans now, through ``point`` (None: straight to the goal again)."""
        with self._lock:
            self.nav.detour = point
            self.nav.replan()
            self.publish_plan()

    def _on_motion_hold_changed(self, held: bool) -> None:
        if held:  # like the gateway: close the gate at once; RESUME reopens it only with a grant
            self._gate.on_authority_ok(False, time.monotonic())

    def publish_plan(self) -> None:
        with self._lock:
            if self.nav.path:
                self.client.on_plan(self.nav.path, goal=self.nav.path[-1], command_id=self.stack.move.active_command_id)

    def publish_authority_state(self) -> None:
        body = {"schemaVersion": 1, "robotCode": self.code, "bootId": self.seq.boot_id, **self.client.state_report(),
                **({"poseX": self.x, "poseY": self.y, "localizationOk": True} if self.localized
                   else {"localizationOk": False})}
        self.mqtt.publish(self.topic("authority_state"), body, qos=1)

    def _heartbeat(self) -> None:
        if self.heartbeat_enabled:
            self.mqtt.publish(self.topic("heartbeat"), build_heartbeat(
                robot_code=self.code, boot_id=self.seq.boot_id, sequence=self.seq.next_heartbeat()))

    def _telemetry(self) -> None:
        if not self.heartbeat_enabled:
            return
        pose = {"x": self.x, "y": self.y, "yaw": self.yaw} if self.localized else None
        self.mqtt.publish(self.topic("telemetry"), build_telemetry(
            robot_code=self.code, boot_id=self.seq.boot_id, sequence=self.seq.next_telemetry(),
            map_version_code=self.map_code, pose=pose, battery_percent=90.0,
            navigation_status=self.stack.move.navigation_status,
            localization_status="LOCALIZED" if self.localized else "NOT_LOCALIZED",
            linear_velocity=0.0, angular_velocity=0.0, current_command_id=self.stack.move.active_command_id,
            motion_hold=self.motion_hold.held, error_code=BREAKDOWN_ERROR if self.broken else None))

    def _tick(self) -> None:
        with self._lock:
            self.stack.router.tick()
            connected = self.mqtt.is_connected
            self.client.on_link(connected)
            if connected and not self._link_was_up:
                # Like the gateway: (re)connected → report what this robot holds so the backend can reconcile.
                self.publish_authority_state()
            self._link_was_up = connected
            if connected and self.client.state_report_due():
                self.publish_authority_state()
            active = self.stack.move.active_command_id
            if self.step_back.active is not None:
                active = self.step_back.active  # STEP_BACK runs under its own command and grant
            if self.client.command_id is not None and active != self.client.command_id:
                self.client.on_command_finished(self.client.command_id)
            if active is not None and self.nav.path and time.monotonic() - self._last_replan >= 1.0:
                # Nav2 replans ~1 Hz (from the current pose); identical paths are debounced by the client.
                self._last_replan = time.monotonic()
                self.nav.replan()
                self.publish_plan()
            pose = (self.x, self.y, self.yaw) if self.localized else None
            if self.client.localization_regained(pose is not None) and connected:
                self.publish_authority_state()
            ok = self.client.tick(pose)
            self.gate_log.append((time.monotonic(), ok, self.client.last_block_reason))
            if self.breakdown is not None and not self.broken:
                self.breakdown = None  # the TTL ended: it drives again, as the gateway's faults end by themselves
            gate_open = self._gate.decide(time.monotonic()).forward and not self.motion_hold.held and not self.broken
            self._tick_ok = ok
            if self._reverse_left > 0.0:
                if gate_open and not self.robot_in_the_way(-math.cos(self.yaw), -math.sin(self.yaw), forward=False):
                    d = min(self._reverse_left, 0.08 * 0.05)
                    self.x -= d * math.cos(self.yaw)
                    self.y -= d * math.sin(self.yaw)
                    self._reverse_left -= d
                    self.steps.append(Step(time.monotonic(), self.x, self.y, self._tick_ok))
                    if self._reverse_left <= 1e-6:
                        self._reverse_left = 0.0
                        self._reverse_done.set()
            else:
                self.nav.step(0.05, gate_open, self.speed)
            if self.client.grant is not None and self.localized:
                cleared = self.client.resources_cleared_at(self.x, self.y)
                if cleared:
                    self.client.publish_cleared_resources(cleared, x=self.x, y=self.y, yaw=self.yaw, localization_ok=True)

    def _sim_backup(self, distance: float, speed: float) -> Optional[str]:
        """Guarded BackUp stand-in: the gateway's traffic check, then a straight reverse (gate-checked in _tick)."""
        reason = self.client.recovery_block_reason((self.x, self.y, self.yaw), "backup", min(distance, 0.12))
        if reason is not None:
            return reason
        self._reverse_done.clear()
        with self._lock:
            self._reverse_left = distance
        if not self._reverse_done.wait(distance / 0.08 + 6.0):
            with self._lock:
                self._reverse_left = 0.0
            return "BACKUP_TIMEOUT"
        self.step_backs.append(distance)
        return None

    def _sim_spin(self, angle: float) -> Optional[str]:
        """Guarded Spin stand-in: the gateway's traffic check, then the turn in place at once."""
        reason = self.client.recovery_block_reason((self.x, self.y, self.yaw), "spin", 0.0)
        if reason is not None:
            return reason
        if NAV_COLLISION:
            # The guarded spin checks the floor around it (lidar): no turn that swings the body into another robot.
            for k in range(1, 7):
                turned = self.corners(yaw=self.yaw + angle * k / 6)
                if any(o is not self and not o._stop.is_set() and body_gap(turned, o.corners()) < 0.02 for o in SimRobot.REGISTRY):
                    return "SPIN_BLOCKED_BY_ROBOT"
        with self._lock:
            self.yaw = math.atan2(math.sin(self.yaw + angle), math.cos(self.yaw + angle))
        self.step_back_turns.append(angle)
        return None

    def move_by(self, dx: float, dy: float) -> None:
        self.x += dx
        self.y += dy
        if dx or dy:
            self.yaw = math.atan2(dy, dx)
        self.steps.append(Step(time.monotonic(), self.x, self.y, self._tick_ok))

    def carry_to(self, x: float, y: float) -> None:
        """People carried the (failed, held) robot here: its pose jumps, and no drive step is recorded (it did not move
        under its own power, so the "never move without authority" check does not apply)."""
        self.x, self.y = x, y

    # ------------------------------------------------------------------ assertions helpers

    def moved_while_gate_closed(self) -> bool:
        """True if the pose ever advanced in a tick whose traffic decision was 'blocked' (must never happen)."""
        return any(not s.gate_open for s in self.steps)
