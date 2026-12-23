"""Wiring CommandRouter + handlers (dùng chung cho node và test để không lệch cấu hình).

Step type tương lai (CHECK / WAIT / HUMAN_INTERACTION) nếu có phần chạy trên robot:
viết handler mới theo CommandHandler protocol và register ở đây.
HUMAN_INTERACTION chủ yếu thuộc Backend + Staff App, không bắt buộc có handler trên robot.
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from typing import Callable, Optional

from warotrans_fleet.command_router import CommandEventPublisher, CommandRouter, LogSink
from warotrans_fleet.move_command_handler import CancelCommandHandler, MoveCommandHandler
from warotrans_fleet.navigator import NavigatorPort
from warotrans_fleet.route_enforcer import RouteEnforcer

if False:  # TYPE_CHECKING without importing typing.TYPE_CHECKING for py39-ish
    from warotrans_fleet.traffic_client import TrafficClient


@dataclass
class CommandStack:
    router: CommandRouter
    move: MoveCommandHandler


def build_command_stack(
    *,
    robot_code: str,
    publisher: CommandEventPublisher,
    navigator: NavigatorPort,
    localization_provider: Callable[[], str],
    log: LogSink,
    clock: Callable[[], float] = time.monotonic,
    map_frame: str = "map",
    robot_map_version_code: Optional[str] = None,
    default_timeout_sec: Optional[float] = None,
    goal_response_timeout_sec: float = 10.0,
    cancel_confirm_timeout_sec: float = 10.0,
    terminal_status_hold_sec: float = 3.0,
    ledger_capacity: int = 500,
    command_expiry_skew_sec: float = 2.0,
    external_goal_active: Callable[[], bool] = lambda: False,
    route_enforcer: Optional[RouteEnforcer] = None,
    traffic_mode: str = "legacy",
    traffic_client: Optional[object] = None,
    expected_graph_hash: Optional[str] = None,
    traffic_hold_active: Callable[[], bool] = lambda: False,
    traffic_wait_active: Callable[[], bool] = lambda: False,
    obstacle_wait_sec: float = 8.0,  # lab 2026-11-29: report a blocked way sooner (was 15)
    hold_replan_sec: float = 6.0,
    arrival_settle_sec: float = 0.0,
    arrival_pose: Callable[[], Optional[tuple[float, float, float]]] = lambda: None,
    motion_hold_active: Callable[[], bool] = lambda: False,
    manual_rescue_active: Callable[[], bool] = lambda: False,
    localization_refresh: Callable[[], None] = lambda: None,
    arrival_refine_xy_m: float = 0.05,
    arrival_refine_yaw_rad: float = 0.087,
    arrival_max_refines: int = 0,
    goal_base_offset: Callable[[], float] = lambda: 0.0,
    ignore_goal_yaw: bool = False,
) -> CommandStack:
    lock = threading.RLock()
    router = CommandRouter(
        robot_code=robot_code,
        publisher=publisher,
        log=log,
        lock=lock,
        ledger_capacity=ledger_capacity,
        expiry_skew_sec=command_expiry_skew_sec,
    )
    move = MoveCommandHandler(
        navigator=navigator,
        localization_provider=localization_provider,
        log=log,
        lock=lock,
        clock=clock,
        map_frame=map_frame,
        robot_map_version_code=robot_map_version_code,
        default_timeout_sec=default_timeout_sec,
        goal_response_timeout_sec=goal_response_timeout_sec,
        cancel_confirm_timeout_sec=cancel_confirm_timeout_sec,
        terminal_status_hold_sec=terminal_status_hold_sec,
        external_goal_active=external_goal_active,
        route_enforcer=route_enforcer,
        traffic_mode=traffic_mode,
        traffic_client=traffic_client,  # type: ignore[arg-type]
        expected_graph_hash=expected_graph_hash,
        traffic_hold_active=traffic_hold_active,
        traffic_wait_active=traffic_wait_active,
        obstacle_wait_sec=obstacle_wait_sec,
        hold_replan_sec=hold_replan_sec,
        arrival_settle_sec=arrival_settle_sec,
        arrival_pose=arrival_pose,
        motion_hold_active=motion_hold_active,
        manual_rescue_active=manual_rescue_active,
        localization_refresh=localization_refresh,
        arrival_refine_xy_m=arrival_refine_xy_m,
        arrival_refine_yaw_rad=arrival_refine_yaw_rad,
        arrival_max_refines=arrival_max_refines,
        goal_base_offset=goal_base_offset,
        ignore_goal_yaw=ignore_goal_yaw,
    )
    router.register(move)
    router.register(CancelCommandHandler(move))
    if traffic_mode == "active" and traffic_client is not None:
        from warotrans_fleet.authority_command_handler import (
            ExtendAuthorityHandler,
            RenewAuthorityHandler,
            RevokeAuthorityHandler,
        )

        router.register(ExtendAuthorityHandler(traffic_client, expected_graph_hash=expected_graph_hash))  # type: ignore[arg-type]
        router.register(RenewAuthorityHandler(traffic_client))  # type: ignore[arg-type]
        router.register(RevokeAuthorityHandler(traffic_client))  # type: ignore[arg-type]
    return CommandStack(router=router, move=move)
