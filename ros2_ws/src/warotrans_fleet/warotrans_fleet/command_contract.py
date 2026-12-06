"""MQTT command contract (ADR 0005 / warotrans-system docs/mqtt-robot-contracts.md).

Pure Python — không import ROS để unit test chạy không cần rclpy.
"""

from __future__ import annotations

import math
import re
from dataclasses import dataclass, field
from datetime import datetime, timedelta, timezone
from typing import TYPE_CHECKING, Any, Mapping, Optional

if TYPE_CHECKING:
    from warotrans_fleet.route_grant import RouteGrant

SCHEMA_VERSION = 1

# Command types. NAVIGATE_TO_POSE / CANCEL giữ nguyên; ba loại *_AUTHORITY chỉ dùng khi
# traffic_mode=active (ADR 0009/0010) — router legacy không register handler cho chúng.
NAVIGATE_TO_POSE = "NAVIGATE_TO_POSE"
CANCEL = "CANCEL"
EXTEND_AUTHORITY = "EXTEND_AUTHORITY"
RENEW_AUTHORITY = "RENEW_AUTHORITY"
REVOKE_AUTHORITY = "REVOKE_AUTHORITY"

# REVOKE_AUTHORITY payload.mode
REVOKE_MODE_STOP_NOW = "STOP_NOW"
REVOKE_MODE_STOP_AT_SAFE_STOP = "STOP_AT_SAFE_STOP"

# CommandResult.outcome — backend validator chỉ nhận đúng ba giá trị này.
OUTCOME_SUCCEEDED = "SUCCEEDED"
OUTCOME_FAILED = "FAILED"
OUTCOME_CANCELED = "CANCELED"

# ACK reasonCode. Hai mã đầu giữ tên theo contract hiện có (backend có thể đã dùng).
REASON_NOT_LOCALIZED = "NOT_LOCALIZED"  # prompt: LOCALIZATION_LOST
REASON_BUSY = "BUSY"  # prompt: ROBOT_BUSY
REASON_UNKNOWN_TARGET = "UNKNOWN_TARGET"
REASON_INVALID_PAYLOAD = "INVALID_PAYLOAD"
REASON_NAV2_UNAVAILABLE = "NAV2_UNAVAILABLE"
REASON_ALREADY_ACCEPTED = "ALREADY_ACCEPTED"
REASON_WRONG_ROBOT = "WRONG_ROBOT"
REASON_UNSUPPORTED_COMMAND = "UNSUPPORTED_COMMAND"
REASON_MAP_MISMATCH = "MAP_MISMATCH"
REASON_INTERNAL_ERROR = "INTERNAL_ERROR"
REASON_ROUTE_REQUIRED = "ROUTE_REQUIRED"
REASON_ROUTE_NOT_AUTHORIZED = "ROUTE_NOT_AUTHORIZED"
REASON_ROUTE_GRAPH_MISMATCH = "ROUTE_GRAPH_MISMATCH"
# TRN-03: envelope.expiresAt đã qua (command đến muộn, vd. broker giao lại sau khi mất kết nối) — không thực thi.
REASON_COMMAND_EXPIRED = "COMMAND_EXPIRED"
# TRN-03: CANCEL mang jobAssignmentId khác MOVE đang chạy — không hủy nhầm nhiệm vụ mới.
REASON_JOB_MISMATCH = "JOB_MISMATCH"

# Command types bị từ chối khi đã quá expiresAt. STOP / RESUME / *_AUTHORITY không bao giờ hết hạn:
# STOP là lệnh an toàn (dừng muộn vẫn an toàn hơn không dừng), authority có expiresAt riêng trong payload.
LOCALIZE = "LOCALIZE"
EXPIRING_COMMAND_TYPES = frozenset({NAVIGATE_TO_POSE, CANCEL, LOCALIZE})

# Active Mode (segment motion authority) — trùng AuthorityReasonCodes ở backend
# (WaroTrans.BuildingBlocks/Mqtt/Messages/RobotCommandMessage.cs).
REASON_AUTHORITY_REQUIRED = "AUTHORITY_REQUIRED"
REASON_AUTHORITY_STALE_EPOCH = "AUTHORITY_STALE_EPOCH"
REASON_AUTHORITY_STALE_SEQ = "AUTHORITY_STALE_SEQ"
REASON_AUTHORITY_DUPLICATE = "AUTHORITY_DUPLICATE"
REASON_AUTHORITY_EXPIRED = "AUTHORITY_EXPIRED"
REASON_AUTHORITY_MISMATCH = "AUTHORITY_MISMATCH"  # authorityId/targetCommandId không khớp authority đang giữ
REASON_AUTHORITY_LOST = "AUTHORITY_LOST"
REASON_MAP_VERSION_MISMATCH = "MAP_VERSION_MISMATCH"
REASON_PATH_HASH_MISMATCH = "PATH_HASH_MISMATCH"
REASON_CORRIDOR_VIOLATION = "CORRIDOR_VIOLATION"
REASON_LOCALIZATION_LOST = "LOCALIZATION_LOST"
REASON_CONTROLLER_FAILED = "CONTROLLER_FAILED"
REASON_SAFETY_STOP = "SAFETY_STOP"

# Mã fault/errorCode dùng trong traffic_progress FAULT và CommandResult khi Active Mode.
ERROR_AUTHORITY_LOST = REASON_AUTHORITY_LOST
ERROR_AUTHORITY_EXPIRED = REASON_AUTHORITY_EXPIRED
ERROR_LOCALIZATION_LOST = REASON_LOCALIZATION_LOST
ERROR_CONTROLLER_FAILED = REASON_CONTROLLER_FAILED
ERROR_SAFETY_STOP = REASON_SAFETY_STOP

# traffic_progress.event (TrafficProgressEvents ở backend).
PROGRESS_STARTED = "STARTED"
PROGRESS_EDGE_ENTERED = "EDGE_ENTERED"
PROGRESS_EDGE_EXITED = "EDGE_EXITED"
PROGRESS_SAFE_STOP_REACHED = "SAFE_STOP_REACHED"
PROGRESS_STOPPED_AWAITING_AUTHORITY = "STOPPED_AWAITING_AUTHORITY"
PROGRESS_FAULT = "FAULT"

# CommandResult.errorCode.
ERROR_GOAL_REJECTED = "GOAL_REJECTED"
ERROR_NAVIGATION_FAILED = "NAVIGATION_FAILED"
ERROR_NAVIGATION_TIMEOUT = "NAVIGATION_TIMEOUT"  # outcome=FAILED (không có outcome TIMEOUT)
ERROR_NAVIGATION_CANCELED = "NAVIGATION_CANCELED"
ERROR_NAVIGATION_BLOCKED = "NAVIGATION_BLOCKED"  # obstacle / no path; job should PAUSE (resumeable)
ERROR_NAV2_UNAVAILABLE = "NAV2_UNAVAILABLE"
ERROR_NAV2_CANCEL_UNCONFIRMED = "NAV2_CANCEL_UNCONFIRMED"
ERROR_CANCEL_REJECTED = "CANCEL_REJECTED"
ERROR_CANCEL_INEFFECTIVE = "CANCEL_INEFFECTIVE"
ERROR_INTERNAL_ERROR = "INTERNAL_ERROR"
ERROR_CORRIDOR_VIOLATION = "CORRIDOR_VIOLATION"
ERROR_GRANT_LOSS = "GRANT_LOSS"


class CommandRejected(Exception):
    """Command không hợp lệ / không thể nhận — router chuyển thành ACK accepted=false."""

    def __init__(self, reason_code: str, message: str) -> None:
        super().__init__(f"{reason_code}: {message}")
        self.reason_code = reason_code
        self.message = message


@dataclass(frozen=True)
class CommandEnvelope:
    schema_version: int
    message_id: str
    command_id: str
    robot_code: str
    command_type: str
    issued_at: Optional[str]
    job_assignment_id: Optional[str]
    job_step_id: Optional[str]
    payload: Mapping[str, Any] = field(default_factory=dict)
    # TRN-03: hạn chót backend đặt cho command (UTC). None = không hết hạn (backend cũ không gửi).
    expires_at: Optional[datetime] = None


@dataclass(frozen=True)
class NavigateTarget:
    frame_id: str
    x: float
    y: float
    yaw: float
    timeout_sec: Optional[float]
    map_version_code: Optional[str]
    route: Optional["RouteGrant"] = None
    # payload.positionTolerance (m): the target Endpoint's allowed distance. An arrival within it is accepted (no
    # arrival re-drive, no docking run in / align). None = the gateway's configured defaults.
    position_tolerance: Optional[float] = None
    # payload.headingRequired (2026-11-29): True = the robot must stand on the endpoint's heading (parking, charger,
    # queue point); False = only the position counts (shelves, INBOUND, OUTBOUND). None = backend did not say (old
    # backend): the gateway's ignore_goal_yaw setting decides.
    heading_required: Optional[bool] = None
    # payload.maxSpeedMps (m/s): the cruise speed set for this robot in the backend (at most 0.40). None = the robot's
    # tuned speed (cruise_speed.py).
    max_speed: Optional[float] = None


def extract_command_id(body: Any) -> Optional[str]:
    if not isinstance(body, Mapping):
        return None
    value = body.get("commandId")
    if isinstance(value, str) and value.strip():
        return value.strip()
    return None


def _optional_str(body: Mapping[str, Any], key: str) -> Optional[str]:
    value = body.get(key)
    if value is None:
        return None
    if not isinstance(value, str):
        raise CommandRejected(REASON_INVALID_PAYLOAD, f"'{key}' must be a string or null")
    return value or None


def parse_timestamp(value: str) -> datetime:
    """ISO-8601 như backend gửi ('...Z' hoặc '+00:00'). Không có múi giờ thì coi là UTC."""
    text = value.strip()
    if text.endswith(("Z", "z")):
        text = text[:-1] + "+00:00"
    # Python < 3.11 chỉ nhận tối đa 6 chữ số phần lẻ giây; .NET gửi 7.
    match = re.match(r"^(.*?\.)(\d+)(.*)$", text)
    if match:
        text = f"{match.group(1)}{match.group(2)[:6].ljust(6, '0')}{match.group(3)}"
    parsed = datetime.fromisoformat(text)
    return parsed if parsed.tzinfo is not None else parsed.replace(tzinfo=timezone.utc)


def is_expired(command: CommandEnvelope, now: datetime, *, skew_sec: float = 2.0) -> bool:
    """True khi command thuộc loại có hạn, mang expiresAt và đã quá hạn (cho phép lệch đồng hồ skew_sec; < 0 = tắt)."""
    if skew_sec < 0 or command.expires_at is None or command.command_type not in EXPIRING_COMMAND_TYPES:
        return False
    return now > command.expires_at + timedelta(seconds=skew_sec)


def parse_envelope(body: Any, *, expected_robot_code: str) -> CommandEnvelope:
    """Validate envelope chung cho mọi command type. Payload cụ thể do handler validate."""
    if not isinstance(body, Mapping):
        raise CommandRejected(REASON_INVALID_PAYLOAD, "command body must be a JSON object")

    command_id = extract_command_id(body)
    if command_id is None:
        raise CommandRejected(REASON_INVALID_PAYLOAD, "'commandId' is required")

    schema_version = body.get("schemaVersion")
    if schema_version != SCHEMA_VERSION or isinstance(schema_version, bool):
        raise CommandRejected(
            REASON_INVALID_PAYLOAD,
            f"'schemaVersion' must be {SCHEMA_VERSION}, got {schema_version!r}",
        )

    robot_code = body.get("robotCode")
    if not isinstance(robot_code, str) or not robot_code:
        raise CommandRejected(REASON_INVALID_PAYLOAD, "'robotCode' is required")
    if robot_code != expected_robot_code:
        raise CommandRejected(
            REASON_WRONG_ROBOT,
            f"command addressed to '{robot_code}' but this robot is '{expected_robot_code}'",
        )

    command_type = body.get("type")
    if not isinstance(command_type, str) or not command_type:
        raise CommandRejected(REASON_INVALID_PAYLOAD, "'type' is required")

    payload = body.get("payload")
    if not isinstance(payload, Mapping):
        raise CommandRejected(REASON_INVALID_PAYLOAD, "'payload' must be a JSON object")

    expires_at: Optional[datetime] = None
    raw_expires = _optional_str(body, "expiresAt")
    if raw_expires is not None:
        try:
            expires_at = parse_timestamp(raw_expires)
        except ValueError:
            raise CommandRejected(REASON_INVALID_PAYLOAD, f"'expiresAt' is not an ISO-8601 time: {raw_expires!r}") from None

    return CommandEnvelope(
        schema_version=SCHEMA_VERSION,
        message_id=str(body.get("messageId") or ""),
        command_id=command_id,
        robot_code=robot_code,
        command_type=command_type,
        issued_at=_optional_str(body, "issuedAt"),
        job_assignment_id=_optional_str(body, "jobAssignmentId"),
        job_step_id=_optional_str(body, "jobStepId"),
        payload=dict(payload),
        expires_at=expires_at,
    )


def _finite_number(payload: Mapping[str, Any], key: str) -> float:
    if key not in payload:
        raise CommandRejected(REASON_INVALID_PAYLOAD, f"'payload.{key}' is required")
    value = payload[key]
    # bool là subclass của int trong Python — không chấp nhận true/false làm tọa độ.
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise CommandRejected(REASON_INVALID_PAYLOAD, f"'payload.{key}' must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise CommandRejected(REASON_INVALID_PAYLOAD, f"'payload.{key}' must be finite")
    return number


def parse_navigate_target(payload: Mapping[str, Any], *, map_frame: str) -> NavigateTarget:
    frame_id = payload.get("frameId", map_frame)
    if not isinstance(frame_id, str) or not frame_id:
        raise CommandRejected(REASON_INVALID_PAYLOAD, "'payload.frameId' must be a non-empty string")
    if frame_id != map_frame:
        raise CommandRejected(
            REASON_INVALID_PAYLOAD,
            f"'payload.frameId' must be '{map_frame}' (robot localizes in that frame), got '{frame_id}'",
        )

    x = _finite_number(payload, "x")
    y = _finite_number(payload, "y")
    yaw = _finite_number(payload, "yaw")

    timeout_sec: Optional[float] = None
    if payload.get("timeoutSeconds") is not None:
        timeout_sec = _finite_number(payload, "timeoutSeconds")
        if timeout_sec <= 0:
            raise CommandRejected(REASON_INVALID_PAYLOAD, "'payload.timeoutSeconds' must be > 0")

    position_tolerance: Optional[float] = None
    if payload.get("positionTolerance") is not None:
        position_tolerance = _finite_number(payload, "positionTolerance")
        if position_tolerance <= 0:
            raise CommandRejected(REASON_INVALID_PAYLOAD, "'payload.positionTolerance' must be > 0")

    max_speed: Optional[float] = None
    if payload.get("maxSpeedMps") is not None:
        max_speed = _finite_number(payload, "maxSpeedMps")
        if max_speed <= 0:
            raise CommandRejected(REASON_INVALID_PAYLOAD, "'payload.maxSpeedMps' must be > 0")

    map_version_code = payload.get("mapVersionCode")
    if map_version_code is not None and not isinstance(map_version_code, str):
        raise CommandRejected(REASON_INVALID_PAYLOAD, "'payload.mapVersionCode' must be a string")

    from warotrans_fleet.route_grant import parse_route_grant

    route = parse_route_grant(payload)

    return NavigateTarget(
        frame_id=frame_id,
        x=x,
        y=y,
        yaw=yaw,
        timeout_sec=timeout_sec,
        map_version_code=map_version_code or None,
        route=route,
        position_tolerance=position_tolerance,
        heading_required=payload.get("headingRequired") if isinstance(payload.get("headingRequired"), bool) else None,
        max_speed=max_speed,
    )


def parse_cancel_target(payload: Mapping[str, Any]) -> str:
    target = payload.get("targetCommandId")
    if not isinstance(target, str) or not target.strip():
        raise CommandRejected(REASON_INVALID_PAYLOAD, "'payload.targetCommandId' is required")
    return target.strip()
