"""Stage-3 semantic_active traffic client: propose the Nav2 plan, move only inside what the Backend reserved.

The robot may move only while ALL of these hold (checked every tick, fail closed):

* a grant for the current backend NAVIGATE exists and was not revoked;
* its epoch is not older than the newest coordinator epoch announced (retained ``traffic/epoch``) — after a backend
  restart the old coordinator's reservations are gone;
* an EXTEND/RENEW arrived within ``authority_loss_timeout_sec`` (robot monotonic clock: independent of clock skew)
  and the backend ``expiresAt`` has not passed;
* the MQTT link is up;
* the footprint at the robot's real pose (any heading, plus ``stop_margin_m``) lies inside the granted cells/zones —
  and, while a newer plan revision waits for its grant, inside the part of the old grant the new path still uses.

There is no time-based grace across a replan: a path the backend has not granted never widens where the robot may
go. The cell/zone geometry is identical to the backend's ``SemanticReservation`` (shared test vectors).
"""

from __future__ import annotations

import hashlib
import json
import math
import time
import uuid
from dataclasses import dataclass, field
from datetime import datetime, timezone
from typing import Any, Callable, Iterable, Optional, Sequence

Pose = tuple[float, float, float]


@dataclass(frozen=True)
class SemanticGeometry:
    """Geometry the backend computed a grant with (``authority.geometry``)."""

    cell_size: float
    horizon: float
    sample_step: float
    reserve_radius: float
    footprint_radius: float
    # Above 0: straight stretches reserve a rectangle this wide per side, and the gate checks the body at its heading.
    lane_half_width: float = 0.0
    footprint_half_length: float = 0.0
    footprint_half_width: float = 0.0
    # Body centre ahead of the pose (turning centre): RBT-001 0.05 m. The body rectangle is checked there.
    footprint_center_offset: float = 0.0

    @staticmethod
    def from_payload(raw: Any) -> Optional["SemanticGeometry"]:
        if not isinstance(raw, dict):
            return None
        try:
            geom = SemanticGeometry(
                cell_size=float(raw["cellSizeMeters"]),
                horizon=float(raw["horizonMeters"]),
                sample_step=float(raw["sampleStepMeters"]),
                reserve_radius=float(raw["reserveRadiusMeters"]),
                footprint_radius=float(raw["footprintRadiusMeters"]),
                lane_half_width=float(raw.get("laneHalfWidthMeters") or 0.0),
                footprint_half_length=float(raw.get("footprintHalfLengthMeters") or 0.0),
                footprint_half_width=float(raw.get("footprintHalfWidthMeters") or 0.0),
                footprint_center_offset=float(raw.get("footprintCenterOffsetMeters") or 0.0),
            )
        except (KeyError, TypeError, ValueError):
            return None
        if min(geom.cell_size, geom.horizon, geom.sample_step, geom.reserve_radius, geom.footprint_radius) <= 0:
            return None
        if geom.lane_half_width > 0 and min(geom.footprint_half_length, geom.footprint_half_width) <= 0:
            return None  # cannot check the body at its heading: fail closed, as for any unusable geometry
        return geom


@dataclass
class SemanticGrant:
    authority_id: str
    epoch: int
    seq: int
    fingerprint: str
    plan_revision: int
    plan_hash: str
    command_id: str
    resource_ids: frozenset[str]
    geometry: SemanticGeometry
    expires_at: float  # wall-clock epoch seconds (backend clock)
    last_heard_mono: float


@dataclass
class SemanticTrafficClient:
    robot_code: str
    topic_prefix: str
    fingerprint: str
    publish_json: Callable[[str, dict[str, Any]], None]
    set_authority_ok: Callable[[bool], None]
    zones: list[dict[str, Any]] = field(default_factory=list)
    now: Callable[[], float] = time.time
    monotonic: Callable[[], float] = time.monotonic
    authority_loss_timeout_sec: float = 3.0
    # Extra radius checked around the footprint: distance the robot covers while the gate closes and it brakes.
    stop_margin_m: float = 0.05
    # With lane rectangles the body is checked at its heading: braking runs along it, sideways only drift remains.
    side_margin_m: float = 0.02
    # Margin used before a resource is reported left (backend re-checks with its own localization margin).
    # 0.05 → 0.12 after the 2026-11-10 lab: AMCL corrections of 0.16-0.28 m put the pose back into cells released
    # with 0.05 to spare, and the gate held the robot ~20 s each time. Releasing later costs the follower a few cm.
    exit_margin_m: float = 0.12
    # Cells this close to the goal (beyond the footprint) stay held until the command ends: the final turn and the
    # arrival refine happen there, and a correction at the goal must not lock the robot out of its own spot.
    goal_hold_margin_m: float = 0.15
    # Pose noise at the cell boundary must not publish RESOURCES_CLEARED: require continuous exit this long.
    clear_confirm_sec: float = 0.4
    propose_retry_sec: float = 2.0

    plan_revision: int = 0
    plan_hash: str = ""
    plan_poses: list[Pose] = field(default_factory=list)
    command_id: Optional[str] = None
    grant: Optional[SemanticGrant] = None
    known_epoch: int = 0
    link_up: bool = True
    last_block_reason: str = "NO_GRANT"
    entered_resources: set[str] = field(default_factory=set)
    # Reported RESOURCES_CLEARED since the last grant: the backend may already have given them to another robot, even
    # though the grant still lists them. Only moving backwards (recovery) or a replan can bring the robot back to one.
    released_resources: set[str] = field(default_factory=set)
    _progress_seq: int = 0
    _last_propose_mono: float = -1e9
    _last_blocked_mono: float = -1e9
    #: Since when the gate holds the robot without a break (None while it may drive).
    _held_since_mono: Optional[float] = None
    #: Held this long with a grant (end of what it holds), the robot proposes its plan again.
    held_repropose_sec: float = 2.0
    _last_state_report_mono: float = -1e9
    _was_localized: bool = False
    # Last pose the gate saw (x, y, yaw): the real heading at the start of the next plan.
    _last_pose: Optional[Pose] = None
    _allowed_cache: Optional[tuple[tuple[int, str, str], frozenset[str]]] = None
    # resource_id → mono when footprint first left it (cleared only after clear_confirm_sec).
    _pending_clear: dict[str, float] = field(default_factory=dict)

    # ------------------------------------------------------------------ downlink: plan / command lifecycle

    def on_plan(
        self,
        poses: Sequence[Pose],
        *,
        goal: Optional[Pose] = None,
        command_id: Optional[str] = None,
        job_step_id: Optional[str] = None,
        job_id: Optional[str] = None,
    ) -> None:
        """Nav2 published a plan. Proposed only for a backend NAVIGATE; a new path bumps planRevision."""
        if len(poses) < 2:
            return
        if not command_id:
            # Only motion the backend commanded is ever authorized (no grant for RViz / CLI goals).
            self.command_id = None
            self.plan_poses = []
            return
        if command_id != self.command_id:
            self.command_id = command_id
            self.plan_hash = ""
            self._drop_grant("NEW_COMMAND")
        poses = self._with_real_start_heading(poses)
        path_hash = plan_hash(poses)
        if path_hash == self.plan_hash:
            # Same path: Nav2 may re-echo /plan; do not spam while a grant for this revision still exists.
            # Lost EXTEND / silent grant is retried from tick via _maybe_repropose (force=True).
            if self.grant is not None and self.grant.plan_revision == self.plan_revision:
                return
            if self.monotonic() - self._last_propose_mono < self.propose_retry_sec:
                return
        else:
            self.plan_revision += 1
            self.plan_hash = path_hash
            self.plan_poses = [tuple(map(float, p)) for p in poses]  # type: ignore[misc]
            self._allowed_cache = None
        self._publish_plan_proposal(goal=goal, command_id=command_id, job_step_id=job_step_id, job_id=job_id)

    def _with_real_start_heading(self, poses: Sequence[Pose]) -> list:
        """Nav2's /plan carries the path's own heading at its start, not the robot's. Standing at the start but facing
        another way, the robot turns on the spot first: with the path heading the backend reserved a lane rectangle
        there, the turning body left it (OUTSIDE_RESERVATION) and the robot never moved (MAP-ONE-V015 sim, 2026-11-23,
        a robot at EP-INBOUND facing 0.67 rad with a plan starting at -1.57 rad). The real heading (to 0.1 rad, so the
        plan hash does not change with every reading) makes the backend reserve the turning circle there."""
        out = [tuple(map(float, p)) for p in poses]
        last = self._last_pose
        if last is None or not out:
            return out
        x0, y0, yaw0 = out[0]
        if math.hypot(x0 - float(last[0]), y0 - float(last[1])) > 0.15:
            return out
        real = float(last[2])
        if _angle_between(real, yaw0) <= _STRAIGHT_MAX_TURN_RAD:
            return out
        # Where it really stands too (to 2 cm, so the hash does not change with every reading): the plan's start is the
        # turning centre moved to the chassis centre along the PATH heading; facing the other way that is up to 10 cm
        # off the chassis centre the gate checks, and the turning circle granted there left the robot's own turn outside
        # the permit (lab V030 2026-12-01 H5: RBT-001 held for good at PARKING-A, OUTSIDE_RESERVATION).
        out[0] = (round(float(last[0]) / 0.02) * 0.02, round(float(last[1]) / 0.02) * 0.02, round(real, 1))
        return out

    def _publish_plan_proposal(
        self,
        *,
        goal: Optional[Pose],
        command_id: Optional[str],
        job_step_id: Optional[str] = None,
        job_id: Optional[str] = None,
    ) -> None:
        self._last_propose_mono = self.monotonic()
        poses = self.plan_poses
        payload = {
            "schemaVersion": 1,
            "messageId": str(uuid.uuid4()),
            "robotCode": self.robot_code,
            "semanticMapFingerprint": self.fingerprint,
            "planRevision": self.plan_revision,
            "planHash": self.plan_hash,
            "commandId": command_id,
            "jobStepId": job_step_id,
            "jobId": job_id,
            "poses": [{"x": p[0], "y": p[1], "yaw": p[2]} for p in poses],
            "goal": None if goal is None else {"x": goal[0], "y": goal[1], "yaw": goal[2]},
            "sentAt": _utc_now_iso(),
        }
        self.publish_json(f"{self.topic_prefix.rstrip('/')}/robots/{self.robot_code}/traffic_plan", payload)

    def on_command_finished(self, command_id: Optional[str] = None) -> None:
        """The NAVIGATE ended (result / cancel): its grant authorizes nothing any more."""
        if command_id is None or command_id == self.command_id:
            self.command_id = None
            self.plan_poses = []
            self.plan_hash = ""
            self._drop_grant("COMMAND_FINISHED")

    # ------------------------------------------------------------------ downlink: authority

    def on_authority_payload(self, authority: dict[str, Any], *, target_command_id: Optional[str] = None) -> bool:
        """EXTEND_AUTHORITY for the current plan. Returns True when accepted (motion still checked per tick)."""
        reason = self._reject_reason(authority, target_command_id)
        if reason is not None:
            self.last_block_reason = reason
            return False
        geometry = SemanticGeometry.from_payload(authority.get("geometry"))
        assert geometry is not None  # checked in _reject_reason
        self.grant = SemanticGrant(
            authority_id=str(authority.get("authorityId")),
            epoch=int(authority.get("epoch") or 0),
            seq=int(authority.get("seq") or 0),
            fingerprint=str(authority.get("semanticMapFingerprint") or ""),
            plan_revision=int(authority.get("planRevision") or 0),
            plan_hash=str(authority.get("planHash") or ""),
            command_id=str(target_command_id or self.command_id or ""),
            resource_ids=frozenset(str(x) for x in (authority.get("resourceIds") or [])),
            geometry=geometry,
            expires_at=_parse_expires_at(authority.get("expiresAt")),
            last_heard_mono=self.monotonic(),
        )
        self.known_epoch = max(self.known_epoch, self.grant.epoch)
        self.entered_resources &= set(self.grant.resource_ids)
        # This grant is the backend's current word: what it lists again is held again.
        self.released_resources -= set(self.grant.resource_ids)
        self._progress_seq = max(self._progress_seq, self.grant.seq)
        self._allowed_cache = None
        return True

    def _reject_reason(self, authority: dict[str, Any], target_command_id: Optional[str]) -> Optional[str]:
        fp = str(authority.get("semanticMapFingerprint") or "")
        if not fp or fp != self.fingerprint:
            return "FINGERPRINT_MISMATCH"
        if not self.command_id or (target_command_id and target_command_id != self.command_id):
            return "NOT_CURRENT_COMMAND"
        rev = int(authority.get("planRevision") or 0)
        if rev <= 0 or rev != self.plan_revision:
            return "STALE_PLAN_REVISION"
        if str(authority.get("planHash") or "") != self.plan_hash:
            return "PLAN_HASH_MISMATCH"
        epoch = int(authority.get("epoch") or 0)
        if epoch < self.known_epoch:
            return "STALE_EPOCH"
        authority_id = str(authority.get("authorityId") or "")
        if not authority_id:
            return "NO_AUTHORITY_ID"
        seq = int(authority.get("seq") or 0)
        g = self.grant
        if g is not None and (epoch < g.epoch or (authority_id == g.authority_id and seq <= g.seq)):
            return "DUPLICATE_OR_OLDER"
        if SemanticGeometry.from_payload(authority.get("geometry")) is None:
            return "NO_GEOMETRY"
        if _parse_expires_at(authority.get("expiresAt")) <= self.now():
            return "EXPIRED_ON_ARRIVAL"
        return None

    def on_renew(self, payload: dict[str, Any]) -> bool:
        g = self.grant
        if g is None:
            return False
        if str(payload.get("authorityId") or "") != g.authority_id or int(payload.get("epoch") or 0) != g.epoch:
            return False
        seq = int(payload.get("seq") or 0)
        if seq <= g.seq:
            return False  # duplicate / reordered renew
        expires = _parse_expires_at(payload.get("expiresAt"))
        if expires <= self.now():
            return False
        g.seq = seq
        g.expires_at = expires
        g.last_heard_mono = self.monotonic()
        return True

    def on_revoke(self, payload: Optional[dict[str, Any]] = None) -> None:
        """REVOKE_AUTHORITY stops the robot now. A revoke naming another (older) authority is ignored."""
        authority_id = str((payload or {}).get("authorityId") or "")
        if self.grant is not None and authority_id and authority_id != self.grant.authority_id:
            return
        self._drop_grant("REVOKED")
        self._set_ok(False)

    def handle_authority_command(self, body: dict[str, Any]) -> Optional[dict[str, Any]]:
        """EXTEND / RENEW / REVOKE_AUTHORITY envelope → apply it and return the command_ack to publish.

        None for any other command type (NAVIGATE / CANCEL go to the command router). The ACK is terminal for the
        backend; a rejected one carries the reason (audit of refused grants).
        """
        cmd_type = str(body.get("type") or "").upper()
        if cmd_type not in ("EXTEND_AUTHORITY", "RENEW_AUTHORITY", "REVOKE_AUTHORITY"):
            return None
        payload = body.get("payload") or {}
        if isinstance(payload, str):
            try:
                payload = json.loads(payload)
            except json.JSONDecodeError:
                payload = {}
        if not isinstance(payload, dict):
            payload = {}
        reason: Optional[str] = None
        if cmd_type == "EXTEND_AUTHORITY":
            target = str(payload.get("targetCommandId") or "") or None
            if not self.on_authority_payload(payload, target_command_id=target):
                reason = self.last_block_reason
        elif cmd_type == "RENEW_AUTHORITY":
            if not self.on_renew(payload):
                reason = "RENEW_NOT_APPLIED"
        else:
            self.on_revoke(payload)
        return {
            "schemaVersion": 1,
            "messageId": str(uuid.uuid4()),
            "commandId": body.get("commandId"),
            "robotCode": self.robot_code,
            "accepted": reason is None,
            "reasonCode": reason,
            "reasonMessage": None,
            "jobAssignmentId": body.get("jobAssignmentId"),
            "jobStepId": body.get("jobStepId"),
            "sentAt": _utc_now_iso(),
        }

    def on_epoch(self, payload: dict[str, Any]) -> None:
        """Retained ``traffic/epoch``: a newer coordinator voids every grant of an older one."""
        epoch = int(payload.get("epoch") or 0)
        if epoch <= self.known_epoch:
            return
        self.known_epoch = epoch
        if self.grant is not None and self.grant.epoch < epoch:
            self._drop_grant("NEW_EPOCH")
            self._set_ok(False)
        # Re-propose at once so the new coordinator can grant the current plan.
        self._last_propose_mono = -1e9

    def on_link(self, connected: bool) -> None:
        self.link_up = bool(connected)
        if not connected:
            self._set_ok(False)

    # ------------------------------------------------------------------ gate

    def is_grant_valid(self) -> bool:
        return self._grant_block_reason() is None

    def _grant_block_reason(self) -> Optional[str]:
        g = self.grant
        if g is None:
            return self.last_block_reason if self.last_block_reason else "NO_GRANT"
        if not self.link_up:
            return "LINK_DOWN"
        if g.epoch < self.known_epoch:
            return "STALE_EPOCH"
        if self.monotonic() - g.last_heard_mono > self.authority_loss_timeout_sec:
            return "AUTHORITY_SILENT"
        if self.now() >= g.expires_at:
            return "EXPIRED"
        return None

    def allowed_resources(self) -> frozenset[str]:
        """Grant resources the robot may use now: all of them for the granted plan; for a newer plan still
        awaiting its grant, only those the new path also needs (the rest may already be released)."""
        g = self.grant
        if g is None:
            return frozenset()
        if g.plan_revision == self.plan_revision:
            return g.resource_ids
        key = (self.plan_revision, g.authority_id, self.plan_hash)
        if self._allowed_cache is None or self._allowed_cache[0] != key:
            needed = collect_resources(self.plan_poses, self.zones, g.geometry)
            self._allowed_cache = (key, g.resource_ids & needed)
        return self._allowed_cache[1]

    def motion_block_reason(self, pose: Optional[Pose]) -> Optional[str]:
        reason = self._grant_block_reason()
        if reason is not None:
            return reason
        if pose is None:
            return "POSE_UNKNOWN"
        g = self.grant
        assert g is not None
        allowed = self.allowed_resources()
        if not self._body_resources(pose, g.geometry) <= allowed:
            return "OUTSIDE_RESERVATION"
        # Bare footprint, no margin: a released cell was left with exit_margin_m to spare, so localization jitter at
        # the boundary does not latch the gate shut; actually driving back into it does.
        if self.released_resources and (
            footprint_resources(pose[0], pose[1], g.geometry.footprint_radius, self.zones, g.geometry.cell_size, g.geometry)
            & self.released_resources
        ):
            return "IN_RELEASED_RESOURCE"
        return None

    def recovery_block_reason(self, pose: Optional[Pose], kind: str, distance_m: float = 0.0) -> Optional[str]:
        """Why a recovery manoeuvre may not start now (None: it stays inside the grant all the way).

        ``spin``: the footprint radius already covers every heading, so a valid position is enough.
        ``backup``: every pose along the straight reverse line, with ``stop_margin_m``, must be inside the grant and
        out of what this robot already released. The gate keeps checking each tick while the manoeuvre runs.
        """
        reason = self.motion_block_reason(pose)
        if reason is not None:
            return reason
        if kind == "spin":
            # Any heading, so the full disc, whatever the gate checks while driving straight.
            g = self.grant
            assert pose is not None and g is not None
            radius = g.geometry.footprint_radius + max(0.0, self.stop_margin_m)
            if not footprint_resources(pose[0], pose[1], radius, self.zones, g.geometry.cell_size, g.geometry) <= self.allowed_resources():
                return "SPIN_OUTSIDE_RESERVATION"
            return None
        if kind != "backup" or distance_m < 0.0:
            return "UNKNOWN_RECOVERY"
        assert pose is not None and self.grant is not None
        g = self.grant
        allowed = self.allowed_resources() - self.released_resources
        steps = max(1, math.ceil(distance_m / 0.02))
        for i in range(1, steps + 1):
            d = distance_m * i / steps
            x, y = pose[0] - d * math.cos(pose[2]), pose[1] - d * math.sin(pose[2])
            if not self._body_resources((x, y, pose[2]), g.geometry) <= allowed:
                return "REVERSE_OUTSIDE_RESERVATION"
        return None

    def _body_resources(self, pose: Pose, geometry: SemanticGeometry) -> frozenset[str]:
        """What the robot touches now, with its stopping margin: at any heading, or at its heading with lane rectangles."""
        radius = geometry.footprint_radius + max(0.0, self.stop_margin_m)
        if geometry.lane_half_width <= 0:
            return footprint_resources(pose[0], pose[1], radius, self.zones, geometry.cell_size, geometry)
        out: set[str] = set()
        off = geometry.footprint_center_offset
        rect_cells(
            pose[0] + off * math.cos(pose[2]), pose[1] + off * math.sin(pose[2]), pose[2],
            geometry.footprint_half_length + max(0.0, self.stop_margin_m),
            geometry.footprint_half_width + max(0.0, self.side_margin_m),
            geometry.cell_size, out,
        )
        # Zones: the half length + margin, as footprint_resources and the backend (ZoneReserveRadiusMeters, 0.2425 m
        # with ZoneMargin 0.05) do. The any-heading circle (0.2875 m) counted RBT-2 at x = 1.47 on lane LTR as inside
        # ZONE-SINGLE-CENTER (0.26 m away), a zone its grant rightly did not hold: OUTSIDE_RESERVATION, it never moved
        # again (MAP-ONE-V015 sim, 2026-11-23).
        zone_radius = min(radius, max(geometry.footprint_half_length, geometry.footprint_half_width) + max(0.0, self.stop_margin_m))
        for code, ring in _zone_rings(self.zones):
            if disc_hits_ring(pose[0], pose[1], zone_radius, ring):
                out.add(f"zone:{code}")
        return frozenset(out)

    def tick(self, pose: Optional[Pose]) -> bool:
        """≥20 Hz: publish authority_ok for cmd_vel_authority_gate. Returns the decision."""
        if pose is not None:
            self._last_pose = pose
        reason = self.motion_block_reason(pose)
        if reason is not None:
            self.last_block_reason = reason
            self._last_blocked_mono = self.monotonic()
            if self._held_since_mono is None:
                self._held_since_mono = self.monotonic()
            # No grant (the EXTEND was lost, or it was revoked) or a lapsed one: propose again so the backend can answer.
            # The reason text of a missing grant is whatever dropped it last, so it cannot be matched by name. The
            # backend ignores a proposal for a NAVIGATE that is no longer open, so this cannot revive a finished command.
            if self.link_up and (self.grant is None or reason in ("EXPIRED", "AUTHORITY_SILENT")):
                self._maybe_repropose()
            elif self.link_up and reason == "IN_RELEASED_RESOURCE" and pose is not None:
                self._maybe_reanchor(pose)
            elif self.link_up and self.monotonic() - self._held_since_mono >= self.held_repropose_sec:
                # Held WITH a grant (at the end of what it holds: OUTSIDE_RESERVATION): ask again. It used to wait only
                # for the backend to promote it on a release, and a wait behind another robot's body never saw one:
                # the robot stood still until its command timed out (audit 2026-11-24, A2).
                self._maybe_repropose()
        else:
            self._held_since_mono = None
        self._set_ok(reason is None)
        return reason is None

    def _maybe_repropose(self) -> None:
        if self.monotonic() - self._last_propose_mono < self.propose_retry_sec:
            return
        if not self.plan_poses or not self.command_id:
            return
        goal = self.plan_poses[-1]
        self._publish_plan_proposal(goal=goal, command_id=self.command_id)

    def _maybe_reanchor(self, pose: Pose) -> None:
        """The pose is back in a cell this robot released (a localization correction, not a drive back): propose the
        rest of the plan from where the robot now is, as a new revision. The backend grants the cells under it only if
        they are still free, so another robot that took them keeps them; the same revision would only get the old
        grant again. Without this the gate stayed shut until Nav2 failed (20 s), recovered and replanned."""
        if self.monotonic() - self._last_propose_mono < self.propose_retry_sec:
            return
        poses = self.plan_poses
        if len(poses) < 2 or not self.command_id:
            return
        nearest = min(range(len(poses)), key=lambda i: (poses[i][0] - pose[0]) ** 2 + (poses[i][1] - pose[1]) ** 2)
        rest = poses[nearest:] if nearest < len(poses) - 1 else poses[-1:]
        anchored = [(float(pose[0]), float(pose[1]), float(pose[2]))] + [tuple(map(float, p)) for p in rest]
        self.plan_revision += 1
        self.plan_hash = plan_hash(anchored)
        self.plan_poses = anchored  # type: ignore[assignment]
        self._allowed_cache = None
        self._publish_plan_proposal(goal=anchored[-1], command_id=self.command_id)

    def on_plan_reject(self, reason: Optional[str], *, waiting: Optional[str] = None, blocker: Optional[str] = None) -> None:
        """Downlink from backend when a traffic_plan was not granted — log-facing state only."""
        text = reason or "PLAN_REJECTED"
        if waiting:
            text = f"{text}/{waiting}"
        if blocker:
            text = f"{text} blocker={blocker}"
        self.last_block_reason = text

    def localization_regained(self, localized: bool) -> bool:
        """True once on not-localized → localized. The gateway reports its state at boot, before the operator has set
        a pose; a backend holding occupancy for this robot quarantines it then, and only a later report with the
        localized pose can lift that."""
        regained = localized and not self._was_localized
        self._was_localized = localized
        return regained

    def state_report_due(self, period_sec: float = 5.0) -> bool:
        """Executing a command without a working grant: the backend may hold this robot quarantined until it reports
        in, or have closed the command (a single report at reconnect can be lost), so repeat it. True at most once per
        period."""
        if self.command_id is None or self.is_grant_valid():
            return False
        if self.monotonic() - self._last_state_report_mono < period_sec:
            return False
        self._last_state_report_mono = self.monotonic()
        return True

    def held_for_traffic(self, window_sec: float = 5.0) -> bool:
        """The gate held the robot during the current command within the last ``window_sec``."""
        return self.command_id is not None and self.monotonic() - self._last_blocked_mono <= window_sec

    #: Holds that are not a wait behind another robot: the link or the backend's authority is gone. Time held for these
    #: still counts against the command's timeout. A wait-for cycle (DEADLOCK_RISK) does not: the backend resolves it
    #: (one robot gives way) and does not count it either (RobotCommandTimeoutMonitorHostedService.TrafficWaiters).
    FAULT_BLOCK_PREFIXES = ("LINK_DOWN", "AUTHORITY_SILENT", "STALE_EPOCH")

    def waiting_behind_traffic(self, window_sec: float = 5.0) -> bool:
        """Held for traffic, and the reason is another robot's space (queue, capacity, outside the granted part)."""
        reason = str(self.last_block_reason or "")
        return self.held_for_traffic(window_sec) and not reason.startswith(self.FAULT_BLOCK_PREFIXES)

    # ------------------------------------------------------------------ uplink: verified exits

    def resources_cleared_at(self, x: float, y: float) -> list[str]:
        """Granted resources the footprint entered and has now left (plus margin). Never reports ahead-only ones.

        A single noisy pose sample must not clear: the footprint must stay outside for ``clear_confirm_sec``.
        """
        g = self.grant
        if g is None:
            self._pending_clear.clear()
            return []
        under = footprint_resources(
            x, y, g.geometry.footprint_radius + max(0.0, self.exit_margin_m), self.zones, g.geometry.cell_size, g.geometry
        ) & g.resource_ids
        self.entered_resources |= under
        candidates = self.entered_resources - under
        # The path may come back: a turn near a shelf re-enters the cell it just left. Releasing that one would close
        # the gate on the robot's own path once it gets there, until Nav2 gives up and replans.
        if candidates:
            candidates = candidates - self._needed_by_path_ahead(x, y, g.geometry)
        if candidates and self.plan_poses:
            gx, gy = self.plan_poses[-1][0], self.plan_poses[-1][1]
            candidates = candidates - footprint_resources(
                gx, gy, g.geometry.footprint_radius + max(0.0, self.goal_hold_margin_m), self.zones, g.geometry.cell_size, g.geometry
            )
        now = self.monotonic()
        # Footprint returned → cancel any pending clear for those cells.
        for rid in list(self._pending_clear):
            if rid in under or rid not in candidates:
                del self._pending_clear[rid]
        for rid in candidates:
            if rid not in self._pending_clear:
                self._pending_clear[rid] = now
        confirm = max(0.0, self.clear_confirm_sec)
        cleared = sorted(
            rid for rid, since in self._pending_clear.items() if now - since + 1e-9 >= confirm
        )
        for rid in cleared:
            self._pending_clear.pop(rid, None)
            self.entered_resources.discard(rid)
        self.released_resources |= set(cleared)
        return cleared

    def _needed_by_path_ahead(self, x: float, y: float, geometry: SemanticGeometry) -> frozenset[str]:
        """Resources the footprint touches on what is left of the current plan (from the pose nearest the robot)."""
        poses = self.plan_poses
        if len(poses) < 2:
            return frozenset()
        nearest = min(range(len(poses)), key=lambda i: (poses[i][0] - x) ** 2 + (poses[i][1] - y) ** 2)
        radius = geometry.footprint_radius + max(0.0, self.stop_margin_m)
        out: set[str] = set()
        for px, py in sample_path(poses[nearest:], geometry.sample_step, geometry.horizon):
            out |= footprint_resources(px, py, radius, self.zones, geometry.cell_size, geometry)
        return frozenset(out)

    def publish_cleared_resources(self, cleared: list[str], *, x: float, y: float, yaw: float, localization_ok: bool) -> None:
        if not cleared or self.grant is None:
            return
        self._progress_seq += 1
        payload = {
            "schemaVersion": 1,
            "messageId": str(uuid.uuid4()),
            "robotCode": self.robot_code,
            "event": "RESOURCES_CLEARED",
            "authorityId": self.grant.authority_id,
            "epoch": self.grant.epoch,
            "seq": self._progress_seq,
            "progressSeq": self._progress_seq,
            "commandId": self.command_id,
            "poseX": x,
            "poseY": y,
            "poseYaw": yaw,
            "localizationOk": bool(localization_ok),
            "clearedResourceIds": list(cleared),
            "sentAt": _utc_now_iso(),
        }
        self.publish_json(f"{self.topic_prefix.rstrip('/')}/robots/{self.robot_code}/traffic_progress", payload)

    def state_report(self) -> dict[str, Any]:
        """authority_state body: what this robot holds and whether it is executing."""
        g = self.grant
        return {
            "state": "EXECUTING" if self.command_id else "IDLE",
            "activeAuthorityId": g.authority_id if g else None,
            "activeCommandId": self.command_id,
            "lastEpoch": g.epoch if g else self.known_epoch,
            "lastSeq": g.seq if g else 0,
            "grantedEdgeIds": [],
        }

    # ------------------------------------------------------------------ internals

    def _drop_grant(self, reason: str) -> None:
        self.grant = None
        self.entered_resources.clear()
        self.released_resources.clear()
        self._pending_clear.clear()
        self._allowed_cache = None
        self.last_block_reason = reason

    def _set_ok(self, ok: bool) -> None:
        self.set_authority_ok(bool(ok))


# ---------------------------------------------------------------------- geometry (mirror of SemanticReservation.cs)


def cell_id(ix: int, iy: int) -> str:
    return f"cell:{ix}:{iy}"


def disc_cells(x: float, y: float, radius: float, cell_size: float, into: set[str]) -> None:
    ix0 = math.floor((x - radius) / cell_size)
    ix1 = math.floor((x + radius) / cell_size)
    iy0 = math.floor((y - radius) / cell_size)
    iy1 = math.floor((y + radius) / cell_size)
    for ix in range(ix0, ix1 + 1):
        for iy in range(iy0, iy1 + 1):
            dx = max(max(ix * cell_size - x, 0.0), x - (ix + 1) * cell_size)
            dy = max(max(iy * cell_size - y, 0.0), y - (iy + 1) * cell_size)
            if dx * dx + dy * dy <= radius * radius:
                into.add(cell_id(ix, iy))


def point_in_ring(x: float, y: float, ring: Sequence[Sequence[float]]) -> bool:
    n = len(ring)
    if n < 3:
        return False
    inside = False
    j = n - 1
    for i in range(n):
        xi, yi = float(ring[i][0]), float(ring[i][1])
        xj, yj = float(ring[j][0]), float(ring[j][1])
        if ((yi > y) != (yj > y)) and (x < (xj - xi) * (y - yi) / ((yj - yi) if (yj - yi) != 0 else 1e-15) + xi):
            inside = not inside
        j = i
    return inside


def point_to_segment_distance(px: float, py: float, ax: float, ay: float, bx: float, by: float) -> float:
    vx, vy = bx - ax, by - ay
    c2 = vx * vx + vy * vy
    t = 0.0 if c2 <= 0 else min(max((vx * (px - ax) + vy * (py - ay)) / c2, 0.0), 1.0)
    ex = px - (ax + t * vx)
    ey = py - (ay + t * vy)
    return math.sqrt(ex * ex + ey * ey)


def disc_hits_ring(x: float, y: float, radius: float, ring: Sequence[Sequence[float]]) -> bool:
    if point_in_ring(x, y, ring):
        return True
    n = len(ring)
    j = n - 1
    for i in range(n):
        if point_to_segment_distance(x, y, float(ring[j][0]), float(ring[j][1]), float(ring[i][0]), float(ring[i][1])) <= radius:
            return True
        j = i
    return False


def _zone_rings(zones: Iterable[dict[str, Any]]) -> Iterable[tuple[str, list]]:
    for z in zones:
        code = str(z.get("code") or "")
        if not code:
            continue
        for ring in z.get("rings") or []:
            if len(ring) >= 3:
                yield code, ring


def sample_path(poses: Sequence[Sequence[float]], step: float, horizon: float) -> list[tuple[float, float]]:
    if not poses:
        return []
    samples = [(float(poses[0][0]), float(poses[0][1]))]
    traveled = 0.0
    i = 1
    while i < len(poses) and traveled <= horizon:
        ax, ay = float(poses[i - 1][0]), float(poses[i - 1][1])
        bx, by = float(poses[i][0]), float(poses[i][1])
        length = math.sqrt((bx - ax) * (bx - ax) + (by - ay) * (by - ay))
        i += 1
        if length <= 0:
            continue
        n = math.ceil(length / step)
        for k in range(1, n + 1):
            t = k / n
            samples.append((ax + (bx - ax) * t, ay + (by - ay) * t))
        traveled += length
    return samples


def collect_resources(poses: Sequence[Sequence[float]], zones: list[dict[str, Any]], geometry: SemanticGeometry) -> frozenset[str]:
    """Same zones/cells the backend reserves for this path (first ``horizon`` metres)."""
    out: set[str] = set()
    rings = list(_zone_rings(zones))
    samples = sample_path(poses, geometry.sample_step, max(geometry.cell_size, geometry.horizon))
    reached_end = bool(samples) and samples[-1][0] == float(poses[-1][0]) and samples[-1][1] == float(poses[-1][1])
    full_tolerance = max(0.0, geometry.reserve_radius - geometry.footprint_radius - geometry.sample_step / 2.0)
    traveled = 0.0
    for i, (x, y) in enumerate(samples):
        if i > 0:
            traveled += math.hypot(x - samples[i - 1][0], y - samples[i - 1][1])
        # Mirror of SemanticReservation.ToleranceAt: the sideways room grows from START_TOLERANCE_M at the start.
        radius = geometry.footprint_radius + min(full_tolerance, START_TOLERANCE_M + TOLERANCE_GROWTH_PER_M * traveled) + geometry.sample_step / 2.0
        for code, ring in rings:
            if disc_hits_ring(x, y, geometry.reserve_radius, ring):
                out.add(f"zone:{code}")
        heading = _straight_heading_at(geometry, samples, i, poses, reached_end) if geometry.lane_half_width > 0 else None
        if heading is None:
            disc_cells(x, y, radius, geometry.cell_size, out)
        else:
            # Lengthwise as much room as the disc gives: the body with its braking margin stays inside at the plan's
            # start, where the robot stands, and at its end.
            along = radius - geometry.footprint_radius + geometry.footprint_half_length
            rect_cells(x, y, heading, along, geometry.lane_half_width, geometry.cell_size, out)
    return frozenset(out)


_STRAIGHT_WINDOW_M = 0.25
# Mirror of SemanticReservation.StartToleranceMeters: path tolerance reserved where the plan starts.
START_TOLERANCE_M = 0.05
TOLERANCE_GROWTH_PER_M = 0.5
# Mirror of SemanticReservation.EndDiscMeters: full disc near the plan's goal (docking spins).
_END_DISC_M = 0.45
_STRAIGHT_MAX_TURN_RAD = 15.0 * math.pi / 180.0


def _angle_between(a: float, b: float) -> float:
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


def _straight_heading_at(
    geometry: SemanticGeometry,
    samples: list[tuple[float, float]],
    i: int,
    poses: Sequence[Sequence[float]],
    reached_end: bool,
) -> Optional[float]:
    """Mirror of StraightHeadingAt: None where the robot may turn on the spot and needs the full disc."""
    n = len(samples)
    if n < 2:
        return None
    sx, sy = samples[i]
    if reached_end and math.hypot(sx - float(poses[-1][0]), sy - float(poses[-1][1])) <= _END_DISC_M:
        return None
    k = math.ceil(_STRAIGHT_WINDOW_M / geometry.sample_step)
    before, after, here = samples[max(0, i - k)], samples[min(n - 1, i + k)], samples[i]
    incoming = math.atan2(here[1] - before[1], here[0] - before[0]) if i > 0 else None
    outgoing = math.atan2(after[1] - here[1], after[0] - here[0]) if i < n - 1 else None
    if incoming is not None and outgoing is not None and _angle_between(incoming, outgoing) > _STRAIGHT_MAX_TURN_RAD:
        return None
    heading = outgoing if outgoing is not None else incoming
    assert heading is not None
    if i <= k and _angle_between(float(poses[0][2]), heading) > _STRAIGHT_MAX_TURN_RAD:
        return None
    if reached_end and i >= n - 1 - k and _angle_between(float(poses[-1][2]), heading) > _STRAIGHT_MAX_TURN_RAD:
        return None
    return heading


def rect_cells(x: float, y: float, heading: float, half_length: float, half_width: float, cell_size: float,
               into: set[str]) -> None:
    """Every grid cell an oriented rectangle overlaps. Mirror of SemanticReservation.RectCells."""
    c, s = math.cos(heading), math.sin(heading)
    extent_x = abs(c) * half_length + abs(s) * half_width
    extent_y = abs(s) * half_length + abs(c) * half_width
    cell_along = cell_size / 2.0 * (abs(c) + abs(s))
    for ix in range(math.floor((x - extent_x) / cell_size), math.floor((x + extent_x) / cell_size) + 1):
        for iy in range(math.floor((y - extent_y) / cell_size), math.floor((y + extent_y) / cell_size) + 1):
            dx = (ix + 0.5) * cell_size - x
            dy = (iy + 0.5) * cell_size - y
            if abs(dx * c + dy * s) <= half_length + cell_along and abs(-dx * s + dy * c) <= half_width + cell_along:
                into.add(cell_id(ix, iy))


def footprint_resources(x: float, y: float, radius: float, zones: list[dict[str, Any]], cell_size: float,
                        geometry: Optional["SemanticGeometry"] = None) -> frozenset[str]:
    """Cells the robot (any heading) touches at (x, y), and the zones its body reaches.

    Zones use the half length (not the any-heading circle) plus the same margin, as the backend does
    (SemanticReservation.ZoneReserveRadiusMeters): a robot parked 0.245 m below ZONE-SINGLE-CENTER (MAP-ONE-V013
    EP-PARKING-B) is not in that zone, and holding it there blocked the other robot (2026-11-22).
    """
    out: set[str] = set()
    disc_cells(x, y, radius, cell_size, out)
    zone_radius = radius
    if geometry is not None and min(geometry.footprint_half_length, geometry.footprint_half_width) > 0:
        zone_radius = min(radius, radius - geometry.footprint_radius
                          + max(geometry.footprint_half_length, geometry.footprint_half_width))
    for code, ring in _zone_rings(zones):
        if disc_hits_ring(x, y, zone_radius, ring):
            out.add(f"zone:{code}")
    return frozenset(out)


def plan_hash(poses: Sequence[Sequence[float]]) -> str:
    """Quantized to ~10 cm / ~6 deg so Nav2 micro-replans do not churn planRevision."""
    pts = [[round(float(p[0]), 1), round(float(p[1]), 1), round(float(p[2]), 1)] for p in poses]
    raw = json.dumps(pts, separators=(",", ":"), ensure_ascii=True)
    return hashlib.sha1(raw.encode("utf-8")).hexdigest()


def _utc_now_iso() -> str:
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z"


def _parse_expires_at(expires: Any) -> float:
    """Backend ``expiresAt`` (ISO-8601). Missing / unparseable → already expired (fail closed)."""
    if isinstance(expires, str) and expires:
        try:
            text = expires.strip()
            if text.endswith("Z"):
                text = text[:-1] + "+00:00"
            # .NET writes 7 fractional digits; fromisoformat (3.10) accepts at most 6.
            if "." in text:
                head, _, rest = text.partition(".")
                digits = "".join(ch for ch in rest if ch.isdigit())
                tz = rest[len(digits):]
                text = f"{head}.{digits[:6]}{tz}"
            dt = datetime.fromisoformat(text)
            if dt.tzinfo is None:
                dt = dt.replace(tzinfo=timezone.utc)
            return dt.timestamp()
        except ValueError:
            pass
    return 0.0
