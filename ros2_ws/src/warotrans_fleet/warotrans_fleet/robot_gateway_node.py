"""ROS2 ↔ MQTT Robot Gateway: heartbeat/telemetry uplink + command downlink.

Threading:
- MQTT network thread (paho) chỉ parse JSON rồi đẩy vào inbox + trigger guard condition.
  Không gọi rclpy / Nav2 từ thread đó, không block.
- ROS executor thread: CommandRouter, MoveCommandHandler, Nav2 action futures, command tick.
- Wall-clock daemon threads: heartbeat + telemetry (fleet liveness). SingleThreadedExecutor
  can stall while waiting on ComputeRoute/DynamicEdges; ROS timers (even SYSTEM_TIME) then
  miss Host HeartbeatTimeoutSeconds. Wall threads keep MQTT uplink alive independently.
"""

from __future__ import annotations

import json
import math
import os
import queue
import threading
import time
from datetime import datetime, timezone
from typing import Any, Optional

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from warotrans_fleet import navigation_state as nav_state
from warotrans_fleet.command_stack import build_command_stack
from warotrans_fleet.confirm_button import ButtonEdgeDetector, LgpioButtonInput
from warotrans_fleet.drive_assist import Footprint, Gaps, corridor_gaps, scan_to_base_points
from warotrans_fleet.interaction_contract import (
    HANDOVER_STOP_CAPABILITY,
    InteractionContractError,
    parse_interaction_request,
    parse_interaction_result,
)
from warotrans_fleet.interaction_controller import InteractionController
from warotrans_fleet.amcl_readiness import AmclReadiness
from warotrans_fleet.battery_telemetry import battery_fields
from warotrans_fleet.localization_hysteresis import LocalizationHysteresis
from warotrans_fleet.localization_jump import LocalizationJumpDetector
from warotrans_fleet.mqtt_publisher import MqttTlsConfig, ReconnectingMqttPublisher, default_paho_factory, with_tls
from warotrans_fleet.nav2_status_tracker import Nav2StatusTracker
from warotrans_fleet.navigator import NavigatorPort, UnavailableNavigator
from warotrans_fleet.route_grant import load_graph_hash
from warotrans_fleet.payload_builder import build_heartbeat, build_telemetry
from warotrans_fleet.sequence import SequenceClock
from warotrans_fleet.teleop import TeleopController
from warotrans_fleet.transforms import quaternion_to_yaw
from warotrans_msgs.msg import BatteryEstimate


def _env_or(param_value: str, env_name: str) -> str:
    env = os.environ.get(env_name)
    return env if env is not None and env != "" else param_value


class _MqttCommandEvents:
    """CommandEventPublisher → MQTT QoS1 trên command_ack / command_result."""

    def __init__(self, node: "RobotGatewayNode") -> None:
        self._node = node

    def publish_ack(self, payload: dict[str, Any]) -> None:
        self._publish(self._node.topic("command_ack"), payload)

    def publish_result(self, payload: dict[str, Any]) -> None:
        self._publish(self._node.topic("command_result"), payload)

    def _publish(self, topic: str, payload: dict[str, Any]) -> None:
        if not self._node.mqtt.publish(topic, payload, qos=1):
            self._node.get_logger().error(
                f"[MqttPublishDropped] topic={topic} commandId={payload.get('commandId')} (outbound queue full)"
            )


class RobotGatewayNode(Node):
    def __init__(self) -> None:
        super().__init__("robot_gateway")

        self.declare_parameter("robot_code", "RBT-001")
        self.declare_parameter("mqtt_host", "localhost")
        self.declare_parameter("mqtt_port", 1883)
        self.declare_parameter("mqtt_client_id", "warotrans-robot-gateway")
        # AWS IoT Core: TLS on 8883 with the robot's thing certificate; the client id is then the thing name
        # (= robot_code), the only id its IoT policy accepts. Env: WARO_MQTT_TLS / _CA_FILE / _CERT_FILE / _KEY_FILE.
        self.declare_parameter("mqtt_tls", False)
        self.declare_parameter("mqtt_ca_file", "")
        self.declare_parameter("mqtt_cert_file", "")
        self.declare_parameter("mqtt_key_file", "")
        self.declare_parameter("topic_prefix", "warotrans/v1")
        # Live Nav2 costmap for the admin map overlay (view only; nothing acts on it). "" disables a layer.
        self.declare_parameter("costmap_uplink", True)
        # The OTHER robots (backend fleet/poses) as PointCloud2 for warotrans_fleet_layer and the collision monitor.
        self.declare_parameter("fleet_obstacles", True)
        self.declare_parameter("fleet_obstacles_topic", "/fleet_obstacles")
        self.declare_parameter("fleet_obstacles_hz", 5.0)
        self.declare_parameter("fleet_obstacles_margin_m", 0.02)
        self.declare_parameter("global_costmap_topic", "/global_costmap/costmap")
        self.declare_parameter("local_costmap_topic", "/local_costmap/costmap")
        self.declare_parameter("map_version_code", "")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("amcl_pose_topic", "/amcl_pose")
        # Arrival refine (move_command_handler): AMCL updates in place while the robot settles; a goal missed by more
        # than these limits is driven again, at most arrival_max_refines times (0 = measure and report only).
        self.declare_parameter("amcl_nomotion_service", "/request_nomotion_update")
        self.declare_parameter("arrival_max_refines", 0)
        self.declare_parameter("arrival_refine_xy_m", 0.05)
        self.declare_parameter("arrival_refine_yaw_rad", 0.087)
        # Lab 2026-11-29 (operator): endpoints have no heading. True = the robot only has to reach the position (goal
        # yaw = its travel heading, no docking run in / align, no heading re-drive). False = the old docking behaviour.
        self.declare_parameter("ignore_goal_yaw", True)
        # Nav2 drives nav2_base_frame (the turning centre); endpoints are for base_frame (the chassis centre). Goals
        # are moved back and proposed plans forward by the x offset between them: < 0 reads it from TF, else fixed.
        self.declare_parameter("nav2_base_frame", "base_footprint")
        self.declare_parameter("goal_base_offset_m", -1.0)
        # Docking (docking.py): where the footprint cannot turn at the endpoint, turn on the bay axis and drive straight
        # in / out. Footprint = Nav2 footprint around nav2_base_frame; the map is the bundle's (fleet.launch.py).
        self.declare_parameter("docking_enabled", True)
        self.declare_parameter("docking_map_yaml", "")
        self.declare_parameter("docking_footprint", "[[0.21, 0.13], [0.21, -0.13], [-0.11, -0.13], [-0.11, 0.13]]")
        self.declare_parameter("docking_padding", 0.03)
        self.declare_parameter("docking_max_dist", 0.9)
        self.declare_parameter("docking_min_run_in_m", 0.0)
        # Getting unstuck: re-plan and dock again after a failed run in / align / exit, or after Nav2 gave up this
        # close to the endpoint (it could not turn there).
        self.declare_parameter("docking_max_redocks", 2)
        # On the endpoint when this close: no run in / align. Same as Nav2's goal checker (2026-11-13: 0.10 m, 0.15 rad).
        self.declare_parameter("docking_arrive_xy_m", 0.10)
        self.declare_parameter("docking_align_yaw_rad", 0.15)
        self.declare_parameter("docking_redock_radius_m", 0.6)
        self.declare_parameter("docking_approach_lateral_m", 0.04)
        self.declare_parameter("docking_approach_yaw_rad", 0.05)
        self.declare_parameter("docking_max_approach_retries", 2)
        self.declare_parameter("follow_path_action", "follow_path")
        self.declare_parameter("navigate_action", "navigate_to_pose")
        self.declare_parameter("heartbeat_hz", 1.0)
        self.declare_parameter("telemetry_hz", 5.0)
        self.declare_parameter("max_transform_age_sec", 0.5)
        # Consecutive stale TF samples before publishing LOST (telemetry_hz=5 → ~0.6s).
        self.declare_parameter("localization_stale_limit", 3)
        # Real robot: LOCALIZED also needs an operator /initialpose since start + bounded AMCL covariance
        # (amcl_readiness.py). Off for simulation, which spawns at a known pose.
        self.declare_parameter("require_amcl_converged", False)
        self.declare_parameter("initial_pose_topic", "/initialpose")
        self.declare_parameter("amcl_max_xy_std_m", 0.5)
        self.declare_parameter("amcl_max_yaw_std_rad", 0.5)
        # AUTO_LOCALIZE (auto_localize.py): scan matching against the map, global localization only when allowed.
        # localizer: amcl | slam_toolbox (slam_toolbox localization mode: no global localization, no spin).
        self.declare_parameter("auto_localize_enabled", True)
        self.declare_parameter("localizer", "amcl")
        # Relative names: /map, /scan … on the robot, /<ns>/map … for a namespaced simulated robot.
        self.declare_parameter("auto_localize_map_topic", "map")
        self.declare_parameter("auto_localize_scan_topic", "scan")
        self.declare_parameter("global_localization_service", "reinitialize_global_localization")
        # The turn on the spot drives this topic; empty = cmd_vel_topic (like manual drive). The simulation drives
        # cmd_vel_safe through the authority gate, so it points this at the gate's output instead.
        self.declare_parameter("auto_localize_cmd_vel_topic", "")
        self.declare_parameter("auto_localize_spin_speed", 0.35)
        self.declare_parameter("auto_localize_converge_timeout_sec", 10.0)
        # Scan-fit check (scan_fit_check.py): the scan laid on the map at the AMCL pose must end on walls, else the robot is
        # reported UNKNOWN after scan_fit_bad_checks checks (1 Hz) in a row. Needs auto_localize_enabled (map + scan).
        self.declare_parameter("scan_fit_check_enabled", True)
        self.declare_parameter("scan_fit_min_ratio", 0.35)
        self.declare_parameter("scan_fit_bad_checks", 5)
        # Self-heal (localization_heal.py): an untrusted AMCL pose (covariance high or scan-fit lost) of a robot standing
        # still is matched against the map around that pose; only a confident match within 0.30 m re-seeds AMCL.
        # Never before an operator pose. Lab V030 2026-12-01: AMCL at QI drifted to yaw std 0.64 and never recovered.
        # Costmap filter guard (costmap_filter_guard.py): keep-out / speed filter servers left unconfigured or inactive by
        # a hung lifecycle manager are brought up (lab V032 2026-12-02: RBT-002 planned through the keep-out strip).
        self.declare_parameter("costmap_filter_guard_enabled", True)
        # Cruise speed from the backend's robot settings (NAVIGATE payload.maxSpeedMps), applied to the path follower's
        # dynamic parameter; capped at cruise_speed_max_mps; none set = the tuned value it started with (cruise_speed.py).
        self.declare_parameter("cruise_speed_enabled", True)
        self.declare_parameter("cruise_speed_max_mps", 0.40)
        self.declare_parameter("cruise_speed_controller_node", "controller_server")
        self.declare_parameter("cruise_speed_parameter", "FollowPath.desired_linear_vel")
        # Docking controllers capped by the cruise speed (min of their own tuned speed and the robot's speed setting);
        # comma separated, "" = only the cruise parameter. Operator 2026-12-16: the web speed must hold on every stage.
        self.declare_parameter(
            "cruise_speed_capped_parameters",
            "FollowPathReverse.desired_linear_vel,FollowPathDock.desired_linear_vel,FollowPathAlign.desired_linear_vel")
        self.declare_parameter("localization_heal_enabled", True)
        self.declare_parameter("localization_heal_still_sec", 3.0)
        self.declare_parameter("localization_heal_cooldown_sec", 15.0)
        # Map building from the web (mapping_session.py): START_MAPPING / STOP_MAPPING. While a session runs, manual
        # drive is allowed even with teleop_enabled false (forced Drive Assist), and the authority gate is held open
        # for it (a STOP still wins). slam_toolbox publishes on mapping_map_topic, never on the operational /map.
        self.declare_parameter("mapping_enabled", True)
        self.declare_parameter("mapping_map_topic", "/mapping/map")
        # Lifecycle manager of map_server + AMCL (warotrans_localization); "" = nothing to pause.
        self.declare_parameter("mapping_localization_manager", "lifecycle_manager_localization")
        self.declare_parameter("mapping_slam_params_file", "")  # "" = warotrans_slam/config/slam_toolbox.yaml
        self.declare_parameter("mapping_local_dir", "~/maps/mapping_sessions")
        self.declare_parameter("mapping_first_map_timeout_sec", 30.0)
        # SYSTEM_ACTION (system_actions.py): restart one stack, or reboot / power off the robot computer, from the console.
        # Off by default (a simulated robot has no stack to restart); the real-robot config lists what this robot runs.
        self.declare_parameter("system_actions", "")
        self.declare_parameter("system_nav_lifecycle_manager", "lifecycle_manager_navigation")
        self.declare_parameter("system_localization_lifecycle_manager", "lifecycle_manager_localization")
        self.declare_parameter("system_camera_restart_cmd", "~/warotrans_tools/pi_run_semantic.sh restart-camera")
        self.declare_parameter("system_stack_restart_cmd", "~/warotrans_tools/pi_run_semantic.sh restart")
        self.declare_parameter("system_reboot_cmd", "sudo -n /usr/sbin/reboot")
        self.declare_parameter("system_shutdown_cmd", "sudo -n /usr/sbin/poweroff")
        self.declare_parameter("system_action_log", "~/wt_logs/system_actions.log")
        # NOTIFY voice announcements (voice_announcement.py). "" = no module: every NOTIFY answers VOICE_UNAVAILABLE
        # (the Host skips the step with a warning). "wonder_echo" = Hiwonder WonderEcho on I2C,
        # "wonder_echo_serial" = the same module through its USB-C serial port (needs a firmware that takes play
        # commands on that UART; port + baud in the manifest), "vc02_serial" = Ai-Thinker VC-02 kit on its USB
        # serial (RBT-001), "mock" = log only.
        # voice_manifest: per-robot file mapping each purpose to its provisioned clip; "pkg:<package>/<path>" is
        # resolved in that package's share directory. Null entries = not provisioned (that purpose is unavailable).
        self.declare_parameter("voice_provider", "")
        self.declare_parameter("voice_manifest", "")
        self.declare_parameter("voice_receipts_file", "~/.local/state/warotrans/voice_receipts.json")
        self.declare_parameter("voice_io_timeout_sec", 2.0)
        self.declare_parameter("mapping_preview_period_sec", 1.0)
        self.declare_parameter("mapping_map_every_sec", 2.0)
        # MOVE command
        self.declare_parameter("default_navigate_timeout_sec", 0.0)  # 0 = không timeout nếu command không gửi
        self.declare_parameter("goal_response_timeout_sec", 10.0)
        self.declare_parameter("cancel_confirm_timeout_sec", 10.0)
        self.declare_parameter("terminal_status_hold_sec", 3.0)
        self.declare_parameter("command_tick_hz", 5.0)
        self.declare_parameter("command_ledger_size", 500)
        # TRN-03: NAVIGATE / CANCEL / LOCALIZE có expiresAt đã qua quá số giây này thì bị từ chối (COMMAND_EXPIRED).
        # < 0 tắt kiểm tra (đồng hồ robot chưa đồng bộ).
        self.declare_parameter("command_expiry_skew_sec", 2.0)
        # Battery: warotrans_hardware battery_monitor_node (voltage-only SOC) → /battery/estimate.
        # No fresh VOLTAGE_ONLY estimate → batteryPercent null + UNAVAILABLE (never 0).
        self.declare_parameter("battery_estimate_topic", "/battery/estimate")
        self.declare_parameter("battery_estimate_stale_sec", 3.0)
        # Simulation only: a fixed value (0..100, mode SIMULATED) so backend CHECK.BATTERY_MIN can be
        # exercised. < 0 = disabled (real robot, and the sim when battery_sim feeds the real estimator).
        self.declare_parameter("simulated_battery_percent", -1.0)
        # Manual drive (MQTT `teleop` topic → /cmd_vel). Limits default to the real robot's provisional
        # motor limits (calibration.yaml); the simulation overrides them.
        self.declare_parameter("teleop_enabled", True)
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("teleop_max_linear", 0.10)
        self.declare_parameter("teleop_max_angular", 0.45)
        self.declare_parameter("teleop_deadman_sec", 0.5)
        self.declare_parameter("teleop_max_message_age_sec", 0.0)  # 0 = off (robot clock may not be synced)
        # Drive Assist (teleop `assist`): lidar corridor as wide as the chassis (geometry.yaml 0.32 x 0.26 m).
        self.declare_parameter("assist_scan_topic", "/scan")
        self.declare_parameter("assist_half_length", 0.16)
        self.declare_parameter("assist_half_width", 0.13)
        self.declare_parameter("assist_stop_gap", 0.15)
        self.declare_parameter("assist_slow_gap", 0.6)
        self.declare_parameter("assist_max_scan_age_sec", 0.5)
        # HUMAN_CONFIRM button (not E-stop): BCM12 ↔ GND, active-low pull-up.
        self.declare_parameter("human_confirm_enabled", False)
        self.declare_parameter("human_confirm_gpiochip", 4)
        self.declare_parameter("human_confirm_gpio_pin", 12)
        self.declare_parameter("human_confirm_active_low", True)
        self.declare_parameter("human_confirm_debounce_ms", 50)
        self.declare_parameter("human_confirm_min_interval_ms", 300)
        self.declare_parameter("human_confirm_resend_sec", 5.0)
        # Signal tower (signal_light.py, operator 2026-12-15): GREEN solid driving / slow blink idle and ready; YELLOW
        # solid slowing, waiting for a zone or paused / slow blink waiting for a person; RED solid fault or blocked /
        # fast blink emergency stop or drive fault. BCM pin numbers on gpiochip 4 (Pi 5); -1 = no lamp.
        self.declare_parameter("signal_light_enabled", False)
        self.declare_parameter("signal_light_gpiochip", 4)
        self.declare_parameter("signal_light_green_pin", -1)
        self.declare_parameter("signal_light_yellow_pin", -1)
        self.declare_parameter("signal_light_red_pin", -1)
        self.declare_parameter("signal_light_active_high", True)
        self.declare_parameter("signal_light_slow_below_mps", 0.15)
        self.declare_parameter("signal_light_hz", 10.0)
        # Driving yet not moving (and no traffic reason) this long = blocked abnormally (RED).
        self.declare_parameter("signal_light_stuck_after_sec", 10.0)
        # GPIO poll rate of the confirm button. 100 Hz cost ~10 % of a Pi 5 core in this single-threaded Python node
        # (RBT-001, 2026-12-14); 40 Hz (25 ms) still confirms any press held >= debounce_ms + 2 polls (~100 ms).
        self.declare_parameter("human_confirm_poll_hz", 40.0)
        # Route-grant enforcement (traffic coordinator). Off by default; enabled when
        # route_enforcement:=true OR route_graph path is non-empty.
        self.declare_parameter("route_enforcement", False)
        self.declare_parameter("route_graph", "")
        self.declare_parameter("route_graph_hash", "")
        self.declare_parameter("route_corridor_buffer_m", 0.35)
        self.declare_parameter("grant_loss_timeout_sec", 3.0)
        self.declare_parameter("adjust_edges_service", "route_server/DynamicEdgesScorer/adjust_edges")
        self.declare_parameter("compute_route_action", "compute_route")
        # Traffic mode: "legacy" (RouteEnforcer + NAVIGATE route grant, mặc định) hoặc "active"
        # (segment motion authority — TrafficClient). Chỉ là param; legacy giữ nguyên hành vi cũ.
        self.declare_parameter("traffic_mode", "legacy")
        # Fault Injection Lab (test robots only): obey the backend's lab topic. Env LAB_ENABLED overrides.
        self.declare_parameter("lab_enabled", False)
        self.declare_parameter("authority_loss_timeout_sec", 3.0)
        self.declare_parameter("enable_authority_gate", False)  # gate is a separate launch node
        self.declare_parameter("authority_state_path", "")  # "" = file tạm mặc định của AuthorityStore
        # Stage-3 semantic_active
        self.declare_parameter("semantic_map_fingerprint", "")
        self.declare_parameter("plan_topic", "plan")
        # Reverse line checked before authorizing a recovery BackUp; recovery_guard refuses anything longer.
        self.declare_parameter("recovery_backup_check_m", 0.12)
        self.declare_parameter("authority_ok_topic", "traffic/authority_ok")
        self.declare_parameter("single_occupancy_json", "")
        self.declare_parameter("keepout_json", "")
        self.declare_parameter("no_stop_json", "")
        self.declare_parameter("lanes_json", "")

        self._robot_code = _env_or(self._str_param("robot_code"), "WARO_ROBOT_CODE")
        self._mqtt_host = _env_or(self._str_param("mqtt_host"), "WARO_MQTT_HOST")
        mqtt_port_param = int(self.get_parameter("mqtt_port").get_parameter_value().integer_value)
        port_env = os.environ.get("WARO_MQTT_PORT")
        self._mqtt_port = int(port_env) if port_env else mqtt_port_param
        self._topic_prefix = self._str_param("topic_prefix").strip().rstrip("/")
        self._map_version_code = _env_or(self._str_param("map_version_code"), "WARO_MAP_VERSION_CODE") or None
        self._map_frame = self._str_param("map_frame")
        # RB-03: created before anything can publish authority_ok, which reads it.
        from warotrans_fleet.control_command_handlers import MotionHold

        self._motion_hold = MotionHold()
        # MANUAL_RESCUE (manual_rescue.py): a person drives the robot out of a deadlock; teleop + gate open meanwhile.
        from warotrans_fleet.manual_rescue import ManualRescue

        self._manual_rescue = ManualRescue()
        self._base_frame = self._str_param("base_frame")
        self._max_transform_age = self._float_param("max_transform_age_sec")
        simulated_battery = self._float_param("simulated_battery_percent")
        self._simulated_battery = min(simulated_battery, 100.0) if simulated_battery >= 0.0 else None
        self._battery_stale_sec = self._float_param("battery_estimate_stale_sec")
        self._battery_estimate: Optional[BatteryEstimate] = None
        self._battery_estimate_at: Optional[float] = None  # time.monotonic() of receipt
        self._battery_measured_at: Optional[str] = None
        # Unique per process — reused client_id after unclean kill causes broker
        # session takeover (endless disconnect / zero grants / gate stuck closed).
        base_client_id = self._str_param("mqtt_client_id").strip() or "warotrans-robot-gateway"
        client_id = f"{base_client_id}-{os.getpid()}"
        self._mqtt_tls = self._mqtt_tls_config()

        default_timeout = self._float_param("default_navigate_timeout_sec")
        goal_response_timeout = self._float_param("goal_response_timeout_sec")
        cancel_confirm_timeout = self._float_param("cancel_confirm_timeout_sec")
        terminal_hold = self._float_param("terminal_status_hold_sec")
        tick_hz = self._float_param("command_tick_hz")
        ledger_size = int(self.get_parameter("command_ledger_size").get_parameter_value().integer_value)
        if default_timeout < 0 or goal_response_timeout <= 0 or cancel_confirm_timeout <= 0:
            raise ValueError("navigate timeouts must be > 0 (default_navigate_timeout_sec may be 0 = disabled)")
        if terminal_hold < 0 or tick_hz <= 0 or ledger_size < 1:
            raise ValueError("terminal_status_hold_sec >= 0, command_tick_hz > 0, command_ledger_size >= 1")

        self._seq = SequenceClock()
        self._nav_tracker = Nav2StatusTracker()
        stale_limit = int(self.get_parameter("localization_stale_limit").get_parameter_value().integer_value)
        if stale_limit < 1:
            raise ValueError("localization_stale_limit must be >= 1")
        self._loc_hysteresis = LocalizationHysteresis(stale_limit=stale_limit)
        self._last_localization = "UNKNOWN"
        self._last_pose_age_sec: Optional[float] = None
        self._lin_vel = 0.0
        self._ang_vel = 0.0

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        odom_topic = self._str_param("odom_topic")
        amcl_topic = self._str_param("amcl_pose_topic")
        self.create_subscription(Odometry, odom_topic, self._on_odom, 10)
        self.create_subscription(
            BatteryEstimate, self._str_param("battery_estimate_topic"), self._on_battery_estimate, 10
        )
        self._amcl_readiness: Optional[AmclReadiness] = None
        self._amcl_block_reason: Optional[str] = None
        if bool(self.get_parameter("require_amcl_converged").get_parameter_value().bool_value):
            self._amcl_readiness = AmclReadiness(
                max_xy_std_m=self._float_param("amcl_max_xy_std_m"),
                max_yaw_std_rad=self._float_param("amcl_max_yaw_std_rad"),
            )
        # After a mapping session the old pose means nothing: not LOCALIZED until a new /initialpose.
        self._relocalize_required = False
        self._mapping = None
        self.create_subscription(
            PoseWithCovarianceStamped,
            self._str_param("initial_pose_topic"),
            self._on_initial_pose,
            10,
        )
        # amcl publishes amcl_pose reliable + transient_local; sensor-data QoS is best-effort and still matches.
        self.create_subscription(
            PoseWithCovarianceStamped,
            amcl_topic,
            self._on_amcl_pose,
            qos_profile_sensor_data,
        )

        self._traffic_mode = self._str_param("traffic_mode").strip().lower()
        if self._traffic_mode not in ("legacy", "active", "semantic_active"):
            raise ValueError(
                f"traffic_mode must be 'legacy'|'active'|'semantic_active', got {self._traffic_mode!r}"
            )
        self._authority_loss_timeout = self._float_param("authority_loss_timeout_sec")
        if self._authority_loss_timeout <= 0:
            raise ValueError("authority_loss_timeout_sec must be > 0")
        self._enable_authority_gate = bool(self.get_parameter("enable_authority_gate").get_parameter_value().bool_value)
        self._traffic_client = None
        self._semantic_client = None

        navigator = self._setup_nav2()
        route_enforcer = None if self._traffic_mode == "semantic_active" else self._setup_route_enforcer()

        self._teleop_enabled = bool(self.get_parameter("teleop_enabled").get_parameter_value().bool_value)
        self._mapping_enabled = bool(self.get_parameter("mapping_enabled").get_parameter_value().bool_value)
        human_env = os.environ.get("WARO_HUMAN_CONFIRM_ENABLED", "").strip().lower()
        if human_env in ("1", "true", "yes", "on"):
            self._human_confirm_enabled = True
        elif human_env in ("0", "false", "no", "off"):
            self._human_confirm_enabled = False
        else:
            self._human_confirm_enabled = bool(
                self.get_parameter("human_confirm_enabled").get_parameter_value().bool_value
            )
        pin_env = os.environ.get("WARO_HUMAN_CONFIRM_GPIO_PIN")
        self._human_confirm_pin = (
            int(pin_env)
            if pin_env
            else int(self.get_parameter("human_confirm_gpio_pin").get_parameter_value().integer_value)
        )

        lab_env = os.environ.get("LAB_ENABLED", "").strip().lower()
        self._lab_enabled = lab_env in ("1", "true", "yes", "on") if lab_env else bool(
            self.get_parameter("lab_enabled").get_parameter_value().bool_value
        )
        self._lab = None
        subscribe_topics = ([self.topic("lab")] if self._lab_enabled else []) + [
            self.topic("command"),
            self.topic("interaction_request"),
            self.topic("interaction_result"),
            self._fleet_poses_topic(),
        ] + ([self.topic("teleop")] if self._teleop_enabled or self._mapping_enabled else []) + (
            [self._epoch_topic(), self.topic("traffic_plan_reject")]
            if self._traffic_mode == "semantic_active"
            else []
        )
        self.mqtt = ReconnectingMqttPublisher(
            host=self._mqtt_host,
            port=self._mqtt_port,
            # TLS (IoT Core): the thing name. A restart after an unclean kill then takes the old session over,
            # which is what it needs; two gateways never run on one robot.
            client_id=self._robot_code if self._mqtt_tls else f"{client_id}-{self._robot_code}",
            client_factory=(
                default_paho_factory if self._mqtt_tls is None else with_tls(default_paho_factory, self._mqtt_tls)
            ),
            subscribe_topic=subscribe_topics,
            on_message=self._on_mqtt_message,
            cut_passthrough_topic=self.topic("lab") if self._lab_enabled else None,
        )

        self._setup_fleet_obstacles()

        self._costmap_uplink = None
        if bool(self.get_parameter("costmap_uplink").get_parameter_value().bool_value):
            from warotrans_fleet.costmap_uplink import CostmapUplink

            self._costmap_uplink = CostmapUplink(
                self, self._robot_code, lambda leaf, body: self.mqtt.publish(self.topic(leaf), body, qos=0),
                global_topic=self._str_param("global_costmap_topic"), local_topic=self._str_param("local_costmap_topic"))

        if self._traffic_mode == "active":
            self._traffic_client = self._setup_traffic_client()
            # Boot sync: backend reconciles occupancy from what this robot still holds (queued until connected).
            self._publish_authority_state()
        elif self._traffic_mode == "semantic_active":
            self._semantic_client = self._setup_semantic_traffic_client()

        self._commands = build_command_stack(
            robot_code=self._robot_code,
            publisher=_MqttCommandEvents(self),
            navigator=navigator,
            localization_provider=lambda: self._last_localization,
            log=self.get_logger(),
            map_frame=self._map_frame,
            robot_map_version_code=self._map_version_code,
            default_timeout_sec=default_timeout or None,
            goal_response_timeout_sec=goal_response_timeout,
            cancel_confirm_timeout_sec=cancel_confirm_timeout,
            terminal_status_hold_sec=terminal_hold,
            ledger_capacity=ledger_size,
            command_expiry_skew_sec=self._float_param("command_expiry_skew_sec"),
            external_goal_active=lambda: self._nav_tracker.has_active_goal,
            route_enforcer=route_enforcer,
            traffic_mode=self._traffic_mode,
            traffic_client=self._traffic_client,
            # Param, else the hash the backend embedded in the route graph file the robot loaded (audit G1).
            expected_graph_hash=load_graph_hash(
                explicit=self._str_param("route_graph_hash"),
                graph_path=self._str_param("route_graph").strip() or None,
            ),
            traffic_hold_active=lambda: self._semantic_client is not None and self._semantic_client.held_for_traffic(),
            traffic_wait_active=lambda: self._semantic_client is not None and self._semantic_client.waiting_behind_traffic(),
            arrival_pose=self._traffic_pose,
            arrival_settle_sec=1.0,
            motion_hold_active=lambda: self._motion_hold.held,
            manual_rescue_active=lambda: self._rescue_drivable(),
            localization_refresh=self._request_amcl_nomotion_update,
            arrival_refine_xy_m=self._float_param("arrival_refine_xy_m"),
            arrival_refine_yaw_rad=self._float_param("arrival_refine_yaw_rad"),
            arrival_max_refines=int(self.get_parameter("arrival_max_refines").value),
            goal_base_offset=self._goal_base_offset,
            ignore_goal_yaw=bool(self.get_parameter("ignore_goal_yaw").value),
        )
        self._commands.move.fleet_robot_ahead = self._fleet_robot_ahead
        if bool(self.get_parameter("cruise_speed_enabled").value):
            from warotrans_fleet.cruise_speed_ros import CruiseSpeedRos

            self._cruise_speed = CruiseSpeedRos(self, str(self.get_parameter("cruise_speed_controller_node").value),
                                                str(self.get_parameter("cruise_speed_parameter").value),
                                                ceiling=self._float_param("cruise_speed_max_mps"),
                                                capped=[name.strip() for name in str(
                                                    self.get_parameter("cruise_speed_capped_parameters").value).split(",")
                                                    if name.strip()])
            self._commands.move.cruise_speed = self._cruise_speed.on_navigate
        self._register_control_commands()

        self._teleop: Optional[TeleopController] = None
        if self._teleop_enabled or self._mapping_enabled:
            self._cmd_vel_pub = self.create_publisher(Twist, self._str_param("cmd_vel_topic"), 10)
            self._footprint = Footprint(
                half_length=self._float_param("assist_half_length"),
                half_width=self._float_param("assist_half_width"),
            )
            self._scan_max_age = self._float_param("assist_max_scan_age_sec")
            self._scan_latest: Optional[tuple[LaserScan, float]] = None
            self._gaps: Optional[Gaps] = None
            self._gaps_scan: Optional[LaserScan] = None  # the scan self._gaps was worked out from
            self._laser_mount: dict[str, tuple[float, float, float]] = {}
            self.create_subscription(LaserScan, self._str_param("assist_scan_topic"), self._on_scan, qos_profile_sensor_data)
            self._teleop = TeleopController(
                robot_code=self._robot_code,
                publish_twist=self._publish_cmd_vel,
                monotonic=time.monotonic,
                navigation_busy=lambda: (
                    self._commands.move.active_command_id is not None or self._nav_tracker.has_active_goal
                ),
                max_linear=self._float_param("teleop_max_linear"),
                max_angular=self._float_param("teleop_max_angular"),
                deadman_sec=self._float_param("teleop_deadman_sec"),
                max_message_age_sec=self._float_param("teleop_max_message_age_sec"),
                log=self.get_logger(),
                gaps_provider=self._fresh_gaps,
                assist_stop_gap=self._float_param("assist_stop_gap"),
                assist_slow_gap=self._float_param("assist_slow_gap"),
            )
            self.create_timer(0.1, self._teleop.tick)

        self._interaction = InteractionController(
            robot_code=self._robot_code,
            boot_id=self._seq.boot_id,
            next_sequence=self._seq.next_interaction,
            publish_confirm=self._publish_interaction_confirm,
            log_info=lambda m: self.get_logger().info(m),
            log_warn=lambda m: self.get_logger().warning(m),
            resend_interval_sec=self._float_param("human_confirm_resend_sec"),
        )
        self._button_input: Optional[LgpioButtonInput] = None
        self._button_detector: Optional[ButtonEdgeDetector] = None
        if self._human_confirm_enabled:
            self._button_input = LgpioButtonInput(
                gpiochip=int(self.get_parameter("human_confirm_gpiochip").get_parameter_value().integer_value),
                pin=self._human_confirm_pin,
                log=self.get_logger(),
            )
            self._button_detector = ButtonEdgeDetector(
                active_low=bool(self.get_parameter("human_confirm_active_low").get_parameter_value().bool_value),
                debounce_ms=int(self.get_parameter("human_confirm_debounce_ms").get_parameter_value().integer_value),
                min_interval_ms=int(
                    self.get_parameter("human_confirm_min_interval_ms").get_parameter_value().integer_value
                ),
            )
            poll_hz = min(200.0, max(20.0, self._float_param("human_confirm_poll_hz")))
            self.get_logger().info(
                f"HUMAN_CONFIRM_BUTTON enabled BCM={self._human_confirm_pin} poll={poll_hz:.0f} Hz "
                f"(available={self._button_input.available})"
            )
        else:
            self.get_logger().info("HUMAN_CONFIRM_BUTTON disabled (human_confirm_enabled=false)")

        # Inbox: MQTT thread → executor thread (commands, teleop, interaction, in arrival order).
        self._inbox: "queue.SimpleQueue[tuple[str, dict[str, Any]]]" = queue.SimpleQueue()
        self._inbox_signal = self.create_guard_condition(self._drain_inbox)
        if self._button_input is not None and self._button_input.available:
            threading.Thread(
                target=self._poll_button, args=(1.0 / poll_hz,), name="human_confirm_button", daemon=True
            ).start()
        self.create_timer(1.0 / tick_hz, self._on_command_tick)

        # Local observers (the evidence agent records while a backend command runs) learn what runs right now.
        from std_msgs.msg import String as _String
        self._active_command_pub = self.create_publisher(_String, "/fleet/active_command", 10)
        self._active_command_last: Optional[str] = None
        self._active_command_sent_at = 0.0

        def _publish_active_command() -> None:
            data = json.dumps(self._commands.move.active_command_context)
            now = time.monotonic()
            if data != self._active_command_last or now - self._active_command_sent_at >= 5.0:
                self._active_command_pub.publish(_String(data=data))
                self._active_command_last, self._active_command_sent_at = data, now

        self.create_timer(0.5, _publish_active_command)

        if self._lab_enabled:
            from warotrans_fleet.lab_controller import LabController

            self._lab = LabController(self, mqtt=self.mqtt, router=self._commands.router, move=self._commands.move,
                                      semantic_client=lambda: self._semantic_client,
                                      on_breakdown=self._on_lab_breakdown)

        self.mqtt.start()

        hb_hz = max(0.1, self._float_param("heartbeat_hz"))
        tel_hz = max(0.1, self._float_param("telemetry_hz"))
        # Wall-clock threads: independent of ROS executor stalls and /clock under use_sim_time.
        self._fleet_uplink_stop = threading.Event()
        self._heartbeat_thread = threading.Thread(
            target=self._fleet_uplink_loop,
            name="fleet-heartbeat",
            args=(1.0 / hb_hz, self._on_heartbeat_timer, "heartbeat"),
            daemon=True,
        )
        self._telemetry_thread = threading.Thread(
            target=self._fleet_uplink_loop,
            name="fleet-telemetry",
            args=(1.0 / tel_hz, self._on_telemetry_timer, "telemetry"),
            daemon=True,
        )
        self._heartbeat_thread.start()
        self._telemetry_thread.start()

        self.get_logger().info(
            f"Robot gateway started robot_code={self._robot_code} "
            f"mqtt={self._mqtt_host}:{self._mqtt_port} "
            f"frames={self._map_frame}->{self._base_frame} bootId={self._seq.boot_id} "
            f"subscribe={subscribe_topics} commands={list(self._commands.router.supported_types)} "
            f"mapVersion={self._map_version_code}"
        )

    # ------------------------------------------------------------------ setup helpers

    def _mqtt_tls_config(self) -> Optional[MqttTlsConfig]:
        env = os.environ.get("WARO_MQTT_TLS", "").strip().lower()
        if env:
            enabled = env in ("1", "true", "yes")
        else:
            enabled = bool(self.get_parameter("mqtt_tls").get_parameter_value().bool_value)
        if not enabled:
            return None
        return MqttTlsConfig(
            cert_file=_env_or(self._str_param("mqtt_cert_file"), "WARO_MQTT_CERT_FILE"),
            key_file=_env_or(self._str_param("mqtt_key_file"), "WARO_MQTT_KEY_FILE"),
            ca_file=_env_or(self._str_param("mqtt_ca_file"), "WARO_MQTT_CA_FILE"),
        )

    def _str_param(self, name: str) -> str:
        return self.get_parameter(name).get_parameter_value().string_value

    def _request_amcl_nomotion_update(self) -> None:
        """Asks AMCL for a filter update without motion (std_srvs/Empty); fire and forget."""
        client = getattr(self, "_amcl_nomotion_client", None)
        if client is None:
            from std_srvs.srv import Empty

            client = self.create_client(Empty, self._str_param("amcl_nomotion_service"))
            self._amcl_nomotion_client = client
            self._amcl_nomotion_request = Empty.Request()
        if not client.service_is_ready():
            self.get_logger().warning(
                f"[LocalizationRefreshSkipped] {self._str_param('amcl_nomotion_service')} not available"
            )
            return
        client.call_async(self._amcl_nomotion_request)

    def _float_param(self, name: str) -> float:
        return float(self.get_parameter(name).get_parameter_value().double_value)

    def _setup_nav2(self) -> NavigatorPort:
        action_name = self._str_param("navigate_action")
        try:
            from action_msgs.msg import GoalStatusArray

            from warotrans_fleet.nav2_navigator import Nav2ActionNavigator
        except ImportError as exc:
            self.get_logger().error(f"Nav2 unavailable ({exc}); NAVIGATE_TO_POSE will be rejected NAV2_UNAVAILABLE")
            return UnavailableNavigator()

        navigator = Nav2ActionNavigator(self, action_name)
        self.create_subscription(GoalStatusArray, f"{action_name}/_action/status", self._on_goal_status, 10)
        self.get_logger().info(f"Nav2 ActionClient on {action_name}")
        return self._wrap_docking(navigator)

    def _wrap_docking(self, navigator: NavigatorPort) -> NavigatorPort:
        """Bays too small to turn in: turn where there is room on the bay axis, then drive straight in or out."""
        if not bool(self.get_parameter("docking_enabled").value):
            return navigator
        map_yaml = self._str_param("docking_map_yaml").strip()
        if not map_yaml or not os.path.isfile(map_yaml):
            self.get_logger().warning(f"[Docking] disabled: no map ({map_yaml or 'docking_map_yaml empty'})")
            return navigator
        try:
            import json as _json

            from warotrans_fleet.docking import DockingGeometry, OccupancyMap
            from warotrans_fleet.docking_navigator import DockingNavigator
            from warotrans_fleet.nav2_navigator import Nav2FollowPathClient

            footprint = [tuple(map(float, p)) for p in _json.loads(self._str_param("docking_footprint"))]
            geometry = DockingGeometry(
                OccupancyMap.load(map_yaml), footprint, padding=self._float_param("docking_padding"),
                max_dist=self._float_param("docking_max_dist"),
                min_run_in=self._float_param("docking_min_run_in_m"),
            )
            follow = Nav2FollowPathClient(self, self._str_param("follow_path_action"))
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"[Docking] disabled: {type(exc).__name__}: {exc}")
            return navigator
        self.get_logger().info(f"[Docking] enabled: map={map_yaml} footprint={footprint}")
        return DockingNavigator(
            inner=navigator, follow=follow, geometry=geometry, pose_provider=self._nav2_base_pose,
            propose_path=self._propose_docking_path, log=lambda text: self.get_logger().info(text),
            max_redocks=int(self.get_parameter("docking_max_redocks").value),
            arrive_xy_m=self._float_param("docking_arrive_xy_m"),
            align_yaw_rad=self._float_param("docking_align_yaw_rad"),
            redock_radius_m=self._float_param("docking_redock_radius_m"),
            approach_lateral_m=self._float_param("docking_approach_lateral_m"),
            approach_yaw_rad=self._float_param("docking_approach_yaw_rad"),
            max_approach_retries=int(self.get_parameter("docking_max_approach_retries").value),
        )

    def _nav2_base_pose(self) -> Optional[tuple[float, float, float]]:
        """Pose of the frame Nav2 drives (the turning centre) in the map frame."""
        frame = self._str_param("nav2_base_frame").strip() or self._base_frame
        try:
            t = self._tf_buffer.lookup_transform(self._map_frame, frame, Time()).transform
        except Exception:  # noqa: BLE001
            return None
        q = t.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return float(t.translation.x), float(t.translation.y), yaw

    def _propose_docking_path(self, poses) -> None:
        """A docking FollowPath publishes no /plan: propose its straight path like Nav2's plan (chassis-centre poses)."""
        client = self._semantic_client
        if client is None or not hasattr(client, "on_plan"):
            return
        offset = self._goal_base_offset()
        shifted = [(x + offset * math.cos(yaw), y + offset * math.sin(yaw), yaw) for x, y, yaw in poses]
        client.on_plan(shifted, goal=shifted[-1], command_id=self._commands.move.active_command_id)

    def _setup_route_enforcer(self):
        from warotrans_fleet.route_enforcer import RouteEnforcer, RouteEnforcerConfig

        enforcement = bool(self.get_parameter("route_enforcement").get_parameter_value().bool_value)
        graph_path = self._str_param("route_graph").strip()
        if not enforcement and not graph_path:
            return None

        from warotrans_fleet.nav2_route_client import try_create_nav2_route_client

        port = try_create_nav2_route_client(
            self,
            adjust_edges_service=self._str_param("adjust_edges_service"),
            compute_route_action=self._str_param("compute_route_action"),
        )
        if port is None:
            self.get_logger().warning(
                "route enforcement requested but nav2_msgs unavailable; NAVIGATE with route will fail"
            )

        config = RouteEnforcerConfig(
            enabled=enforcement or bool(graph_path),
            graph_path=graph_path,
            graph_hash=self._str_param("route_graph_hash"),
            corridor_buffer_m=self._float_param("route_corridor_buffer_m"),
            grant_loss_timeout_sec=self._float_param("grant_loss_timeout_sec"),
        )
        enforcer = RouteEnforcer(
            config=config,
            graph_port=port,
            pose_provider=self._route_pose_xy,
            mqtt_connected=lambda: self.mqtt.is_connected,
            log=lambda m: self.get_logger().info(m),
        )
        self.get_logger().info(
            f"Route enforcement ON graph={graph_path or '(none)'} "
            f"hash_param={self._str_param('route_graph_hash') or '(auto/sidecar)'} "
            f"corridor_buffer={config.corridor_buffer_m}m"
        )
        return enforcer

    def _setup_traffic_client(self):
        """Active Mode: TrafficClient + Nav2 FollowPath segment executor + SafetySupervisor."""
        from warotrans_fleet.authority_store import AuthorityStore
        from warotrans_fleet.nav2_route_client import try_create_nav2_route_client
        from warotrans_fleet.route_grant import load_graph_edges
        from warotrans_fleet.safety_supervisor import SafetySupervisor
        from warotrans_fleet.segment_executor import UnavailableSegmentExecutor
        from warotrans_fleet.traffic_client import TrafficClient

        graph_path = self._str_param("route_graph").strip()
        all_edge_ids: list[int] = []
        graph_edges = []
        if graph_path:
            graph_edges = load_graph_edges(graph_path)
            all_edge_ids = [e.edge_id for e in graph_edges]
        port = try_create_nav2_route_client(
            self,
            adjust_edges_service=self._str_param("adjust_edges_service"),
            compute_route_action=self._str_param("compute_route_action"),
            blocking_adjust=False,
        )
        try:
            from warotrans_fleet.nav2_segment_executor import Nav2SegmentExecutor

            executor = Nav2SegmentExecutor(
                node=self,
                route_port=port,
                follow_path_action=self._str_param("follow_path_action") or "follow_path",
                authority_ok_fn=lambda: bool(
                    getattr(self, "_traffic_client", None) is not None
                    and self._traffic_client.authority_valid()
                ),
                log=lambda m: self.get_logger().info(m),
            )
            if graph_edges:
                executor.set_edge_polylines(
                    {
                        e.edge_id: list(e.points)
                        if e.points
                        else [(e.x0, e.y0), (e.x1, e.y1)]
                        for e in graph_edges
                    }
                )
            self.get_logger().info(
                f"Active Mode: Nav2SegmentExecutor ready edges={len(graph_edges)} graph={graph_path or '(none)'}"
            )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"Nav2SegmentExecutor unavailable ({exc!r}); using fail-safe rejector")
            executor = UnavailableSegmentExecutor()

        state_path = self._str_param("authority_state_path").strip() or None
        store = AuthorityStore(state_path)
        client = TrafficClient(
            store=store,
            route_port=port,
            executor=executor,
            progress_publisher=self._publish_traffic_progress,
            pose_provider=self._traffic_pose,
            all_edge_ids=all_edge_ids,
            log=lambda m: self.get_logger().info(m),
            localization_ok=lambda: self._last_localization == "LOCALIZED",
            frame_id=self._map_frame,
            edge_endpoints={e.edge_id: ((e.x0, e.y0), (e.x1, e.y1)) for e in graph_edges},
            require_graph_hash=True,
        )
        self._authority_store = store
        from warotrans_fleet.safety_supervisor import SafetyConfig

        pose_max_age = float(self._max_transform_age)
        scan_max_age = float(getattr(self, "_scan_max_age", pose_max_age) or pose_max_age)
        self._safety_supervisor = SafetySupervisor(
            config=SafetyConfig(
                authority_loss_timeout_sec=float(self._authority_loss_timeout),
                pose_max_age_sec=max(0.5, pose_max_age),
                scan_max_age_sec=max(0.5, scan_max_age),
                # Sim WSL often pauses briefly on TF/scan jitter; don't escalate to FAULT.
                pause_fault_timeout_sec=30.0,
            ),
            authority_provider=lambda: store.active,
            motion_expected=lambda: client.state == "EXECUTING",
            pose_provider=lambda: (p[:2] if (p := self._traffic_pose()) else None),
            pose_age_provider=self._safety_pose_age,
            scan_age_provider=self._safety_scan_age,
            localization_ok_provider=lambda: self._last_localization == "LOCALIZED",
            last_authority_at_provider=lambda: getattr(client, "last_authority_at", None),
            on_fault=lambda code, detail: client.fault(code, detail),
            on_authority_ok=self._publish_authority_ok,
        )
        self.create_timer(0.05, self._on_safety_supervisor_tick)
        self.get_logger().info(
            f"traffic_mode=active: TrafficClient+SafetySupervisor ready "
            f"authority_loss_timeout={self._authority_loss_timeout}s "
            f"enable_authority_gate={self._enable_authority_gate}"
        )
        return client

    def _handle_semantic_authority_command(self, body: dict[str, Any]) -> bool:
        """EXTEND/RENEW/REVOKE for semantic_active: applied by the traffic client and ACKed (terminal for the
        backend; a refused grant is ACKed with its reason). Returns True if handled; NAVIGATE goes to the router."""
        client = self._semantic_client
        if client is None:
            return False
        ack = client.handle_authority_command(body)
        if ack is None:
            return False
        if not ack["accepted"] and str(body.get("type")).upper() != "RENEW_AUTHORITY":
            self.get_logger().warning(
                f"semantic {body.get('type')} refused ({ack['reasonCode']}) command={body.get('commandId')} "
                f"current_rev={client.plan_revision}"
            )
        if not self.mqtt.publish(self.topic("command_ack"), ack, qos=1):
            self.get_logger().warning("command_ack queue full; authority ACK dropped")
        return True

    def _fleet_poses_topic(self) -> str:
        return f"{self._topic_prefix.rstrip('/')}/fleet/poses"

    def _setup_fleet_obstacles(self) -> None:
        """Other robots → PointCloud2 (map frame) at fleet_obstacles_hz; empty cloud when there are none, so the
        layer and the collision monitor forget a robot that left or went offline."""
        from sensor_msgs.msg import PointCloud2, PointField

        from warotrans_fleet.fleet_obstacles import FleetObstaclesState, fleet_points, pointcloud2_fields_xyz

        self._fleet_obstacles = FleetObstaclesState(self._robot_code, time.monotonic)
        if not bool(self.get_parameter("fleet_obstacles").get_parameter_value().bool_value):
            return
        pub = self.create_publisher(PointCloud2, self._str_param("fleet_obstacles_topic"), qos_profile_sensor_data)
        margin = float(self.get_parameter("fleet_obstacles_margin_m").get_parameter_value().double_value)
        fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate("xyz")]

        def _publish() -> None:
            data, width = pointcloud2_fields_xyz(fleet_points(self._fleet_obstacles.current(), margin=margin))
            msg = PointCloud2()
            msg.header.frame_id = "map"
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.height, msg.width = 1, width
            msg.fields = fields
            msg.is_bigendian = False
            msg.point_step, msg.row_step = 12, 12 * width
            msg.data = data
            msg.is_dense = True
            pub.publish(msg)

        hz = max(1.0, float(self.get_parameter("fleet_obstacles_hz").get_parameter_value().double_value))
        self.create_timer(1.0 / hz, _publish)

    def _epoch_topic(self) -> str:
        return f"{self._topic_prefix.rstrip('/')}/traffic/epoch"

    def _register_control_commands(self) -> None:
        """STOP / RESUME / LOCALIZE / AUTO_LOCALIZE from the backend (RB-03, operator re-localize, auto-localize)."""
        from warotrans_fleet.control_command_handlers import (
            LocalizeCommandHandler,
            ResumeCommandHandler,
            StopCommandHandler,
        )

        router = self._commands.router
        router.register(
            StopCommandHandler(self._motion_hold, self._commands.move.halt, self._on_motion_hold_changed, self.get_logger())
        )
        router.register(ResumeCommandHandler(self._motion_hold, self._on_motion_hold_changed, self.get_logger()))
        from warotrans_fleet.manual_rescue import ManualRescueCommandHandler

        router.register(
            ManualRescueCommandHandler(
                self._manual_rescue, self._commands.move.halt, self._on_manual_rescue_changed, self.get_logger()
            )
        )
        if self._enable_authority_gate:
            # The gate needs a fresh authority_ok (max age ~0.3 s) to pass manual drive during a rescue or while
            # mapping; wall clock, because a sim-time timer falls behind that under a slow Gazebo. One timer for both:
            # every wake-up of the Python executor costs more than the work done in it.
            from rclpy.clock import Clock, ClockType

            self.create_timer(0.05, self._manual_drive_gate_tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        router.register(
            LocalizeCommandHandler(
                self._publish_initial_pose,
                busy=lambda: self._motion_busy() or self._mapping_active() or self._rescue_drivable(),
                log=self.get_logger(),
                map_frame=self._map_frame,
            )
        )
        if bool(self.get_parameter("auto_localize_enabled").get_parameter_value().bool_value):
            self._register_auto_localize(router)
            if bool(self.get_parameter("scan_fit_check_enabled").get_parameter_value().bool_value):
                self._setup_scan_fit_check()
        if self._mapping_enabled:
            self._register_mapping(router)
        if bool(self.get_parameter("costmap_filter_guard_enabled").get_parameter_value().bool_value):
            try:
                from warotrans_fleet.costmap_filter_guard import CostmapFilterGuard

                self._filter_guard = CostmapFilterGuard(self)
                self.get_logger().info("COSTMAP_FILTER guard ready (keep-out / speed servers kept active)")
            except Exception as exc:  # noqa: BLE001 - never block the gateway start over it
                self.get_logger().warning(f"[CostmapFilterGuard] not started: {type(exc).__name__}: {exc}")
        self._register_system_actions(router)
        self._register_notify(router)
        self._setup_signal_light()
        if self._semantic_client is not None:
            self._register_step_back(router)

    def _register_step_back(self, router) -> None:
        """STEP_BACK (Zones traffic): back straight off inside a grant for the reverse line, through the guarded BackUp."""
        from nav2_msgs.action import BackUp
        from rclpy.action import ActionClient

        from warotrans_fleet.control_command_handlers import StepBackCommandHandler

        self._step_back_client = ActionClient(self, BackUp, "guarded_backup")
        from nav2_msgs.action import Spin

        self._step_back_spin_client = ActionClient(self, Spin, "guarded_spin")

        def propose(poses, command_id: str) -> None:
            client = self._semantic_client
            if client is not None:
                client.on_plan(poses, goal=poses[-1], command_id=command_id)

        def grant_ready(command_id: str) -> bool:
            client = self._semantic_client
            grant = None if client is None else client.grant
            return grant is not None and grant.command_id == command_id and client.is_grant_valid()

        def finish(command_id: str) -> None:
            client = self._semantic_client
            if client is not None:
                client.on_command_finished(command_id)

        self._step_back = StepBackCommandHandler(
            held=lambda: self._motion_hold.held,
            busy=lambda: self._motion_busy() or self._mapping_active() or self._rescue_drivable(),
            pose=self._traffic_pose,
            propose=propose,
            grant_ready=grant_ready,
            backup=self._guarded_backup_blocking,
            finish=finish,
            log=self.get_logger(),
            spin=self._guarded_spin_blocking,
        )
        router.register(self._step_back)
        self.get_logger().info("STEP_BACK ready (guarded_backup, pieces of 0.10 m; then guarded_spin away)")

    def _guarded_backup_blocking(self, distance: float, speed: float) -> Optional[str]:
        """One guarded BackUp from a worker thread (the executor keeps spinning): None when it succeeded, else why not."""
        import threading as _threading

        from builtin_interfaces.msg import Duration
        from nav2_msgs.action import BackUp

        client = self._step_back_client
        if not client.wait_for_server(timeout_sec=2.0):
            return "GUARDED_BACKUP_UNAVAILABLE"
        goal = BackUp.Goal()
        goal.target.x = float(distance)
        goal.speed = float(speed)
        allowance = distance / max(speed, 0.01) + 4.0
        goal.time_allowance = Duration(sec=int(allowance), nanosec=0)

        def wait(future, timeout: float) -> bool:
            event = _threading.Event()
            future.add_done_callback(lambda _f: event.set())
            return event.wait(timeout) and future.done()

        sent = client.send_goal_async(goal)
        if not wait(sent, 3.0):
            return "GUARDED_BACKUP_NO_ANSWER"
        handle = sent.result()
        if handle is None or not handle.accepted:
            return "GUARDED_BACKUP_REFUSED"
        done = handle.get_result_async()
        if not wait(done, allowance + 3.0):
            handle.cancel_goal_async()
            return "GUARDED_BACKUP_TIMEOUT"
        status = done.result().status
        return None if status == 4 else f"GUARDED_BACKUP_STATUS_{status}"

    def _guarded_spin_blocking(self, angle: float) -> Optional[str]:
        """One guarded Spin (turn in place by ``angle`` rad, + = left) from a worker thread: None when done, else why not."""
        import threading as _threading

        from builtin_interfaces.msg import Duration
        from nav2_msgs.action import Spin

        client = self._step_back_spin_client
        if not client.wait_for_server(timeout_sec=2.0):
            return "GUARDED_SPIN_UNAVAILABLE"
        goal = Spin.Goal()
        goal.target_yaw = float(angle)
        allowance = abs(angle) / 0.3 + 4.0
        goal.time_allowance = Duration(sec=int(allowance), nanosec=0)

        def wait(future, timeout: float) -> bool:
            event = _threading.Event()
            future.add_done_callback(lambda _f: event.set())
            return event.wait(timeout) and future.done()

        sent = client.send_goal_async(goal)
        if not wait(sent, 3.0):
            return "GUARDED_SPIN_NO_ANSWER"
        handle = sent.result()
        if handle is None or not handle.accepted:
            return "GUARDED_SPIN_REFUSED"
        done = handle.get_result_async()
        if not wait(done, allowance + 3.0):
            handle.cancel_goal_async()
            return "GUARDED_SPIN_TIMEOUT"
        status = done.result().status
        return None if status == 4 else f"GUARDED_SPIN_STATUS_{status}"

    def _register_system_actions(self, router) -> None:
        from warotrans_fleet.system_actions import SystemActionHandler, parse_action_list
        from warotrans_fleet.system_actions_ros import build_actions

        enabled = parse_action_list(self._str_param("system_actions"))
        if not enabled:
            return
        actions = build_actions(
            self,
            enabled=enabled,
            nav_manager=self._str_param("system_nav_lifecycle_manager"),
            localization_manager=self._str_param("system_localization_lifecycle_manager"),
            camera_cmd=self._str_param("system_camera_restart_cmd"),
            stack_cmd=self._str_param("system_stack_restart_cmd"),
            reboot_cmd=self._str_param("system_reboot_cmd"),
            shutdown_cmd=self._str_param("system_shutdown_cmd"),
            current_pose=self._traffic_pose,
            publish_initial_pose=self._publish_initial_pose,
            log_file=self._str_param("system_action_log"),
            log=self.get_logger(),
        )
        handler = SystemActionHandler(
            actions,
            motion_held=lambda: self._motion_hold.held,
            busy=lambda: self._motion_busy() or self._mapping_active(),
            log=self.get_logger(),
        )
        router.register(handler)
        self._system_actions = handler
        self.get_logger().info(f"SYSTEM_ACTION ready: {handler.announced}")

    def _setup_signal_light(self) -> None:
        from warotrans_fleet.signal_light import HostHint

        # Kept even without a tower: an INDICATOR from the Host is then simply not shown.
        self._host_hint = HostHint(time.monotonic)
        self._signal_tower = None
        if not bool(self.get_parameter("signal_light_enabled").get_parameter_value().bool_value):
            return
        from warotrans_fleet.signal_light import (
            GREEN, RED, YELLOW, LgpioSignalTower, LightInputs, SignalLightController, SignalLightLogic,
        )
        from warotrans_fleet.control_command_handlers import MODE_PAUSE, MODE_STOP

        def _int(name: str) -> int:
            return int(self.get_parameter(name).get_parameter_value().integer_value)

        tower = LgpioSignalTower(
            gpiochip=_int("signal_light_gpiochip"),
            pins={GREEN: _int("signal_light_green_pin"), YELLOW: _int("signal_light_yellow_pin"),
                  RED: _int("signal_light_red_pin")},
            active_high=bool(self.get_parameter("signal_light_active_high").get_parameter_value().bool_value),
            log=self.get_logger(),
        )
        if not tower.available:
            return
        self._signal_tower = tower

        def _inputs() -> LightInputs:
            client = self._semantic_client
            held = client is not None and client.held_for_traffic()
            traffic_fault = held and str(client.last_block_reason or "").startswith(client.FAULT_BLOCK_PREFIXES)
            hold_mode = self._motion_hold.mode
            return LightInputs(
                driving=self._motion_busy(),
                speed_mps=self._lin_vel,
                turn_radps=self._ang_vel,
                waiting_for_robot=client is not None and client.waiting_behind_traffic(),
                traffic_fault=traffic_fault,
                waiting_for_person=self._interaction.interaction_armed,
                host_hint=self._host_hint.state,
                emergency_stop=hold_mode == MODE_STOP,
                paused=hold_mode == MODE_PAUSE,
                serious_fault=self._lab_broken_down(),
                localized=self._last_localization == "LOCALIZED",
                mapping=self._mapping_active(),
                link_up=bool(self.mqtt.is_connected),
                nav_failed=self._navigation_status() == nav_state.FAILED,
            )

        controller = SignalLightController(
            SignalLightLogic(slow_below_mps=self._float_param("signal_light_slow_below_mps"),
                             stuck_after_sec=self._float_param("signal_light_stuck_after_sec")),
            tower, _inputs, time.monotonic)

        def _tick() -> None:
            try:
                controller.tick()
            except Exception as exc:  # noqa: BLE001 - an indicator must never break the gateway
                self.get_logger().warning(f"[SignalLight] {type(exc).__name__}: {exc}")

        hz = min(20.0, max(1.0, self._float_param("signal_light_hz")))
        self.create_timer(1.0 / hz, _tick)

    def _register_notify(self, router) -> None:
        """NOTIFY is always answered (an old/unprovisioned robot says VOICE_UNAVAILABLE, never UNSUPPORTED)."""
        from warotrans_fleet.notify_command_handler import NotifyCommandHandler
        from warotrans_fleet.voice_announcement import ReceiptStore, VoicePlayer, load_manifest
        from warotrans_fleet.voice_drivers import (
            PROVIDER_VC02, MockVoiceDriver, SerialVoiceDriver, WonderEchoI2cDriver,
        )

        provider = self._str_param("voice_provider").strip().lower()
        manifest = None
        driver = None
        if provider:
            try:
                manifest = load_manifest(_resolve_pkg_path(self._str_param("voice_manifest")))
                if provider == "wonder_echo":
                    driver = WonderEchoI2cDriver(
                        bus=manifest.i2c_bus, address=manifest.i2c_address, register=manifest.i2c_register)
                elif provider == "wonder_echo_serial":
                    if manifest.serial_port and manifest.serial_baud > 0:
                        driver = SerialVoiceDriver(port=manifest.serial_port, baud=manifest.serial_baud)
                    else:
                        self.get_logger().info("[Notify] serial port/baud not set in the manifest: voice off")
                elif provider == "vc02_serial":
                    if manifest.serial_port and manifest.serial_baud > 0:
                        driver = SerialVoiceDriver(
                            port=manifest.serial_port, baud=manifest.serial_baud, provider=PROVIDER_VC02)
                    else:
                        self.get_logger().info("[Notify] serial port/baud not set in the manifest: voice off")
                elif provider == "mock":
                    driver = MockVoiceDriver()
                else:
                    self.get_logger().warning(f"[Notify] unknown voice_provider {provider!r}: voice disabled")
            except Exception as exc:  # noqa: BLE001 - a bad manifest disables voice, never the gateway
                self.get_logger().error(f"[Notify] voice disabled: {type(exc).__name__}: {exc}")
                manifest, driver = None, None
        player = VoicePlayer(
            driver,
            manifest,
            ReceiptStore(self._str_param("voice_receipts_file")),
            io_timeout_sec=self._float_param("voice_io_timeout_sec"),
        )
        router.register(NotifyCommandHandler(player, busy=self._motion_busy, log=self.get_logger()))
        provisioned = manifest.provisioned if manifest is not None and driver is not None else []
        self.get_logger().info(
            f"NOTIFY ready: provider={player.provider} provisioned={provisioned or 'none (answers VOICE_UNAVAILABLE)'}")

    def _register_auto_localize(self, router) -> None:
        from warotrans_fleet.auto_localize import AutoLocalizeCommandHandler
        from warotrans_fleet.auto_localize_ros import AutoLocalizeRos

        scan_topic = self._str_param("auto_localize_scan_topic").strip() or self._str_param("assist_scan_topic")
        teleop = bool(self.get_parameter("teleop_enabled").get_parameter_value().bool_value)
        spin_topic = self._str_param("auto_localize_cmd_vel_topic").strip()
        publish_spin = None
        if spin_topic:
            spin_pub = self.create_publisher(Twist, spin_topic, 10)

            def publish_spin(lin: float, ang: float) -> None:
                msg = Twist()
                msg.linear.x = float(lin)
                msg.angular.z = float(ang)
                spin_pub.publish(msg)
        elif teleop:
            publish_spin = lambda lin, ang: self._publish_cmd_vel(lin, ang)  # noqa: E731
        ros = AutoLocalizeRos(
            self,
            tf_buffer=self._tf_buffer,
            map_frame=self._map_frame,
            base_frame=self._base_frame,
            readiness=self._amcl_readiness,
            # The spin drives /cmd_vel like manual drive does, never while a STOP holds.
            publish_cmd_vel=publish_spin,
            motion_held=lambda: self._motion_hold.held,
            localizer=self._str_param("localizer"),
            map_topic=self._str_param("auto_localize_map_topic"),
            scan_topic=scan_topic,
            global_service=self._str_param("global_localization_service"),
            spin_speed_rad_s=self._float_param("auto_localize_spin_speed"),
        )
        self._auto_localize_ros = ros
        self._auto_localize_handler = AutoLocalizeCommandHandler(
                busy=lambda: self._motion_busy() or self._mapping_active(),
                get_points=ros.get_points,
                get_field=ros.get_field,
                publish_initial_pose=self._publish_initial_pose,
                wait_converged=ros.wait_converged,
                log=self.get_logger(),
                global_localize=ros.global_localize if ros.can_spin else None,
                current_pose=ros.current_pose,
                converge_timeout_sec=self._float_param("auto_localize_converge_timeout_sec"),
        )
        router.register(self._auto_localize_handler)
        self.get_logger().info(f"AUTO_LOCALIZE ready: localizer={ros.localizer} scan={scan_topic} spin={ros.can_spin}")

    def _setup_scan_fit_check(self) -> None:
        from warotrans_fleet.scan_fit_check import ScanFitMonitor

        self._scan_fit = ScanFitMonitor(
            min_ratio=self._float_param("scan_fit_min_ratio"),
            bad_checks=int(self.get_parameter("scan_fit_bad_checks").value),
        )
        self._heal_gate = None
        self._heal_running = False
        if bool(self.get_parameter("localization_heal_enabled").get_parameter_value().bool_value):
            from warotrans_fleet.localization_heal import HealGate

            self._heal_gate = HealGate(
                still_sec=self._float_param("localization_heal_still_sec"),
                cooldown_sec=self._float_param("localization_heal_cooldown_sec"),
            )
            self._initial_pose_publisher()  # matched with AMCL long before a heal publishes on it
        self.create_timer(1.0, self._check_scan_fit)
        self.get_logger().info(
            f"SCAN_FIT check ready: min_ratio={self._scan_fit.min_ratio} bad_checks={self._scan_fit.bad_checks} "
            f"heal={'on' if self._heal_gate is not None else 'off'}")

    def _check_scan_fit(self) -> None:
        """1 Hz: does the latest scan, laid on the map at the current map->base pose, end on walls (scan_fit_check.py)."""
        from warotrans_fleet.scan_fit_check import fit_ratio

        monitor = getattr(self, "_scan_fit", None)
        ros = getattr(self, "_auto_localize_ros", None)
        if monitor is None or ros is None or self._mapping_active():
            return
        gate = getattr(self, "_heal_gate", None)
        if gate is not None:
            gate.observe_motion(time.monotonic(), self._lin_vel, self._ang_vel)
        try:
            field_ = ros.get_field()
            points = ros.latest_points(max_age_sec=1.0)
            if field_ is None or points is None:
                return
            tf = self._tf_buffer.lookup_transform(self._map_frame, self._base_frame, Time(), timeout=Duration(seconds=0.05))
            t, q = tf.transform.translation, tf.transform.rotation
            x, y, yaw = float(t.x), float(t.y), quaternion_to_yaw(q.x, q.y, q.z, q.w)
            ratio = fit_ratio(field_, x, y, yaw, points)
            verdict = monitor.observe(ratio, len(points))
        except Exception as exc:  # noqa: BLE001 - a check that cannot run must never take the gateway down
            self.get_logger().debug(f"[ScanFit] skipped: {type(exc).__name__}: {exc}")
            return
        if verdict == "LOST":
            self.get_logger().error(
                f"[ScanFit] LOST: the scan does not fit the map at x={x:.3f} y={y:.3f} yaw={yaw:.3f} "
                f"(ratio {ratio:.2f} < {monitor.min_ratio} for {monitor.bad_checks} s): not LOCALIZED until a new pose")
        elif verdict == "OK":
            self.get_logger().info(f"[ScanFit] OK again: ratio {ratio:.2f} at x={x:.3f} y={y:.3f} yaw={yaw:.3f}")
        self._maybe_heal(field_, points, x, y, yaw)

    def _maybe_heal(self, field_, points, x: float, y: float, yaw: float) -> None:
        """Start a heal (worker thread) when the gate allows one (localization_heal.HealGate)."""
        from warotrans_fleet.localization_heal import untrusted_reason

        gate = getattr(self, "_heal_gate", None)
        if gate is None or self._heal_running or self._amcl_readiness is None:
            return
        why = untrusted_reason(self._amcl_readiness.blocking_reason(), self._scan_fit.lost)
        auto = getattr(self, "_auto_localize_handler", None)
        busy = (auto is not None and auto.running) or self._relocalize_required or self._mapping_active()
        now = time.monotonic()
        if why is None or not gate.due(now, untrusted=True, operator_pose=self._amcl_readiness.operator_pose, busy=busy):
            return
        gate.attempted(now)
        self._heal_running = True
        threading.Thread(
            target=self._heal_worker, args=(field_, list(points), x, y, yaw, why), name="localization-heal", daemon=True,
        ).start()

    def _heal_worker(self, field_, points, x: float, y: float, yaw: float, why: str) -> None:
        from warotrans_fleet.localization_heal import healed_pose

        log = self.get_logger()
        try:
            started = time.monotonic()
            got = healed_pose(field_, points, x, y, yaw)
            took = time.monotonic() - started
            if got is None:
                log.warning(
                    f"[LocalizationHeal] {why}: no confident match near x={x:.3f} y={y:.3f} yaw={yaw:.3f} "
                    f"({took:.1f} s): an operator pose is needed")
                return
            gate = self._heal_gate
            now_pose = self._auto_localize_ros.current_pose()
            if gate is None or not gate.still(time.monotonic()) or now_pose is None or (
                    math.hypot(now_pose[0] - x, now_pose[1] - y) > 0.02
                    or abs(math.atan2(math.sin(now_pose[2] - yaw), math.cos(now_pose[2] - yaw))) > 0.03):
                log.info(f"[LocalizationHeal] {why}: the robot or its pose moved during the match: discarded")
                return
            hx, hy, hyaw, fit = got
            dyaw = math.atan2(math.sin(hyaw - yaw), math.cos(hyaw - yaw))
            log.warning(
                f"[LocalizationHeal] {why}: AMCL x={x:.3f} y={y:.3f} yaw={yaw:.3f} -> x={hx:.3f} y={hy:.3f} "
                f"yaw={hyaw:.3f} (shift {math.hypot(hx - x, hy - y):.3f} m, {dyaw:+.3f} rad, fit {fit:.2f}, "
                f"{took:.1f} s): AMCL re-seeded")
            self._publish_initial_pose(hx, hy, hyaw)
        except Exception as exc:  # noqa: BLE001 - a heal that fails must never take the gateway down
            log.error(f"[LocalizationHeal] failed: {type(exc).__name__}: {exc}")
        finally:
            self._heal_running = False

    def _register_mapping(self, router) -> None:
        from warotrans_fleet.mapping_ros import MappingRos
        from warotrans_fleet.mapping_session import MappingController, StartMappingHandler, StopMappingHandler

        use_sim_time = bool(self.get_parameter("use_sim_time").get_parameter_value().bool_value)
        ros = MappingRos(
            self,
            tf_buffer=self._tf_buffer,
            map_frame=self._map_frame,
            base_frame=self._base_frame,
            map_topic=self._str_param("mapping_map_topic"),
            localization_manager=self._str_param("mapping_localization_manager"),
            slam_params_file=self._str_param("mapping_slam_params_file"),
            use_sim_time=use_sim_time,
            local_dir=self._str_param("mapping_local_dir"),
        )
        self._mapping = MappingController(
            pause_localization=ros.pause_localization,
            resume_localization=ros.resume_localization,
            start_slam=ros.start_slam,
            stop_slam=ros.stop_slam,
            latest_map=ros.latest_map,
            current_pose=ros.current_pose,
            publish_preview=lambda body: self.mqtt.publish(self.topic("mapping"), body, qos=0),
            publish_upload=lambda body: self.mqtt.publish(self.topic("mapping_upload"), body, qos=1),
            on_finished=self._on_mapping_finished,
            log=self.get_logger(),
            save_local=ros.save_local,
            save_posegraph=ros.save_posegraph,
            first_map_timeout_sec=self._float_param("mapping_first_map_timeout_sec"),
            ensure_slam_active=ros.ensure_slam_active,
            preview_period_sec=self._float_param("mapping_preview_period_sec"),
            map_every_sec=self._float_param("mapping_map_every_sec"),
        )
        router.register(StartMappingHandler(self._mapping, busy=self._mapping_start_busy))
        router.register(StopMappingHandler(self._mapping))
        self.get_logger().info(
            f"MAPPING ready: map_topic={self._str_param('mapping_map_topic')} "
            f"localization_manager={self._str_param('mapping_localization_manager') or '-'} sim_time={use_sim_time}"
        )

    def _motion_busy(self) -> bool:
        step_back = getattr(self, "_step_back", None)
        return (
            self._commands.move.active_command_id is not None
            or self._nav_tracker.has_active_goal
            or (step_back is not None and step_back.active is not None)
        )

    def _mapping_active(self) -> bool:
        return self._mapping is not None and self._mapping.active

    def _mapping_drivable(self) -> bool:
        return self._mapping is not None and self._mapping.drivable

    def _mapping_start_busy(self) -> bool:
        auto = getattr(self, "_auto_localize_handler", None)
        return self._motion_busy() or (auto is not None and auto.running)

    def _rescue_drivable(self) -> bool:
        rescue = getattr(self, "_manual_rescue", None)
        return rescue is not None and rescue.active

    def _manual_drive_gate_tick(self) -> None:
        self._manual_rescue_tick()
        self._mapping_gate_tick()

    def _manual_rescue_tick(self) -> None:
        rescue = getattr(self, "_manual_rescue", None)
        if rescue is None:
            return
        if rescue.expired:
            # Never ended by the backend: the robot ends it by itself, back under traffic control.
            rescue.stop()
            self.get_logger().warning("[ManualRescue] OFF (maxSeconds reached without MANUAL_RESCUE off)")
            self._on_manual_rescue_changed(False)
        elif rescue.active:
            self._publish_authority_ok(True)

    def _on_manual_rescue_changed(self, active: bool) -> None:
        if active:
            if self._enable_authority_gate:
                self._publish_authority_ok(True)
            return
        if self._teleop is not None:
            self._teleop.stop()
        if self._enable_authority_gate:
            self._publish_authority_ok(False)

    def _mapping_gate_tick(self) -> None:
        if self._mapping_drivable():
            self._publish_authority_ok(True)

    def _on_mapping_finished(self) -> None:
        # Worker thread. The robot drove away from its old pose: require a new one before any MOVE.
        self._relocalize_required = True
        if self._amcl_readiness is not None:
            self._amcl_readiness.reset()
        if self._teleop is not None and not self._teleop_enabled:
            self._teleop.stop()
        if self._enable_authority_gate:
            self._publish_authority_ok(False)

    def _handle_teleop(self, body: dict) -> None:
        assert self._teleop is not None
        if self._rescue_drivable():
            # Manual rescue (out of a deadlock): always with Drive Assist, whatever teleop_enabled says.
            self._teleop.handle({**body, "assist": True})
        elif self._teleop_enabled:
            self._teleop.handle(body)
        elif self._mapping_drivable():
            # Manual drive outside traffic control only to build a map, always with Drive Assist.
            self._teleop.handle({**body, "assist": True})

    def _lab_broken_down(self) -> bool:
        """Fault Injection Lab PR-01 is on (only with LAB_ENABLED): the robot must not drive."""
        lab = getattr(self, "_lab", None)
        return lab is not None and lab.broken_down()

    def _on_lab_breakdown(self, broken: bool) -> None:
        # Shut the gate at once (as STOP does); when repaired the traffic client opens it again on its next tick, only
        # with a grant to drive on.
        if broken:
            self._publish_authority_ok(False)

    def _on_motion_hold_changed(self, held: bool) -> None:
        # Close the gate at once on STOP; on RESUME the traffic client opens it again on its next tick, only if
        # there is a grant to drive on.
        if held:
            self._publish_authority_ok(False)

    def _publish_initial_pose(self, x: float, y: float, yaw: float) -> None:
        import math

        from geometry_msgs.msg import PoseWithCovarianceStamped

        pub = self._initial_pose_publisher()
        # x, y is the chassis centre (base_frame: Host endpoints, telemetry, scan matching); AMCL takes /initialpose as
        # its own base_frame_id, the turning centre (nav2_base_frame). RBT-001: 0.05 m apart along the heading.
        offset = self._goal_base_offset()
        x, y = x - offset * math.cos(yaw), y - offset * math.sin(yaw)
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self._map_frame
        # Stamp 0 = "latest": AMCL refuses a stamp ahead of its TF ("extrapolation into the future").
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        covariance = [0.0] * 36
        covariance[0] = 0.05
        covariance[7] = 0.05
        covariance[35] = 0.03
        msg.pose.covariance = covariance
        pub.publish(msg)

    def _initial_pose_publisher(self):
        from geometry_msgs.msg import PoseWithCovarianceStamped

        pub = getattr(self, "_initial_pose_pub", None)
        if pub is None:
            pub = self.create_publisher(PoseWithCovarianceStamped, self._str_param("initial_pose_topic"), 10)
            self._initial_pose_pub = pub
        return pub

    def _publish_authority_ok(self, ok: bool) -> None:
        from std_msgs.msg import Bool, String

        # Map building, manual rescue: manual drive has the gate (the robot is out of traffic until it ends).
        if self._mapping_drivable() or self._rescue_drivable():
            ok = True
        # RB-03: a STOP hold wins over any grant: the gate drops every velocity until RESUME.
        if self._motion_hold.held:
            ok = False
        # Fault Injection Lab PR-01: a broken-down robot drives nowhere, not even to map.
        broken = self._lab_broken_down()
        if broken:
            ok = False

        pub = getattr(self, "_authority_ok_pub", None)
        if pub is None:
            topic = self._str_param("authority_ok_topic").strip() or "traffic/authority_ok"
            self._authority_ok_pub = self.create_publisher(Bool, topic, 10)
            pub = self._authority_ok_pub
            reason_topic = topic.replace("authority_ok", "last_block_reason")
            if reason_topic == topic:
                reason_topic = "traffic/last_block_reason"
            self._last_block_reason_pub = self.create_publisher(String, reason_topic, 10)
            self._last_authority_ok: Optional[bool] = None
            self._last_logged_block_reason: Optional[str] = None

        reason = "OK"
        if not ok and broken:
            reason = "LAB_DRIVE_FAULT"
        elif not ok and self._motion_hold.held:
            reason = f"MOTION_HOLD_{self._motion_hold.mode or 'STOP'}"
        elif not ok:
            semantic = getattr(self, "_semantic_client", None)
            if semantic is not None and getattr(semantic, "last_block_reason", None):
                reason = str(semantic.last_block_reason)
            elif self._amcl_block_reason:
                reason = str(self._amcl_block_reason)
            else:
                reason = "NO_GRANT"

        prev = getattr(self, "_last_authority_ok", None)
        if prev is None or bool(prev) != bool(ok):
            self.get_logger().info(
                f"[AuthorityGate] authority_ok={bool(ok)} last_block_reason={reason}"
            )
            self._last_authority_ok = bool(ok)
            self._last_logged_block_reason = reason
        elif not ok and reason != self._last_logged_block_reason:
            self.get_logger().info(f"[AuthorityGate] last_block_reason={reason}")
            self._last_logged_block_reason = reason

        # On change, and once a second for a late listener (the evidence agent); the gate itself reads only the Bool.
        text, now = reason if not ok else "OK", time.monotonic()
        last_text, last_at = getattr(self, "_block_reason_sent", (None, 0.0))
        if text != last_text or now - last_at >= 1.0:
            rmsg = String()
            rmsg.data = text
            self._last_block_reason_pub.publish(rmsg)
            self._block_reason_sent = (text, now)

        msg = Bool()
        msg.data = bool(ok)
        pub.publish(msg)

    def _setup_semantic_traffic_client(self):
        import json
        from pathlib import Path

        from nav_msgs.msg import Path as NavPath

        from warotrans_fleet.semantic_traffic_client import SemanticTrafficClient

        fp = self._str_param("semantic_map_fingerprint").strip()
        if not fp:
            # SemanticTrafficClient skips the map check for an empty fingerprint, so any grant would open the
            # gate. Refuse to start rather than run semantic_active unbound to a map.
            raise ValueError(
                "traffic_mode=semantic_active requires semantic_map_fingerprint "
                "(fleet.launch.py semantic_manifest:=<bundle>/semantic_manifest.json)"
            )
        zones: list = []
        so_path = self._str_param("single_occupancy_json").strip()
        if so_path and Path(so_path).is_file():
            zones = list(json.loads(Path(so_path).read_text(encoding="utf-8")).get("zones") or [])
        elif so_path:
            raise ValueError(f"single_occupancy_json not found: {so_path} (zones are needed to stay inside grants)")

        client = SemanticTrafficClient(
            robot_code=self._robot_code,
            topic_prefix=self._topic_prefix,
            fingerprint=fp,
            publish_json=lambda topic, body: self.mqtt.publish(topic, body, qos=1),
            set_authority_ok=self._publish_authority_ok,
            zones=zones,
            authority_loss_timeout_sec=float(self._authority_loss_timeout),
        )

        def _on_plan(msg: NavPath) -> None:
            poses = []
            for p in msg.poses:
                q = p.pose.orientation
                siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
                cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
                yaw = math.atan2(siny_cosp, cosy_cosp)
                poses.append((float(p.pose.position.x), float(p.pose.position.y), float(yaw)))
            # The plan is for the turning centre; the backend reserves for the chassis centre (the reported pose).
            offset = self._goal_base_offset()
            if offset:
                poses = [(x + offset * math.cos(yaw), y + offset * math.sin(yaw), yaw) for x, y, yaw in poses]
            goal = poses[-1] if poses else None
            # Only plans of the backend NAVIGATE being executed are proposed (no command: never granted).
            client.on_plan(poses, goal=goal, command_id=self._commands.move.active_command_id)
            try:
                # A heading-free goal takes the heading this path arrives with (no half turn on the goal).
                self._commands.move.on_nav2_plan(poses)
            except Exception as exc:  # noqa: BLE001 - never lose the traffic proposal over it
                self.get_logger().warning(f"[GoalYawFollowsPlan] skipped: {type(exc).__name__}: {exc}")

        link_was_up = [False]

        def _semantic_tick() -> None:
            # 20 Hz authority_ok liveness for cmd_vel_authority_gate (max_age ~0.3 s).
            connected = self.mqtt.is_connected
            client.on_link(connected)
            if connected and not link_was_up[0]:
                # (Re)connected: tell the backend what this robot holds. If it closed the running command meanwhile,
                # it answers with a CANCEL: only the backend knows, a timer here would also cancel commands still open.
                self._publish_authority_state()
            link_was_up[0] = connected
            if connected and client.state_report_due():
                self._publish_authority_state()
            active = self._commands.move.active_command_id
            step_back = getattr(self, "_step_back", None)
            if step_back is not None and step_back.active is not None:
                active = step_back.active  # STEP_BACK runs under its own command and grant
            if client.command_id is not None and active != client.command_id:
                client.on_command_finished(client.command_id)
            pose = self._traffic_pose()
            if client.localization_regained(pose is not None) and connected:
                self._publish_authority_state()
            client.tick(pose)
            if pose is None or client.grant is None:
                return
            x, y, yaw = pose
            cleared = client.resources_cleared_at(x, y)
            if cleared:
                client.publish_cleared_resources(cleared, x=x, y=y, yaw=yaw, localization_ok=True)
        plan_topic = self._str_param("plan_topic").strip() or "plan"
        self.create_subscription(NavPath, plan_topic, _on_plan, 10)
        self.create_timer(0.05, _semantic_tick)
        self._setup_recovery_authorization(client)
        self._publish_authority_ok(False)
        self.get_logger().info(
            f"traffic_mode=semantic_active fingerprint={fp[:12]} plan_topic={plan_topic} "
            f"zones={len(zones)} gate={self._enable_authority_gate} authority_ok_hz=20"
        )
        return client

    def _setup_recovery_authorization(self, client) -> None:
        """Answers recovery_guard: may a recovery start inside the current grant? Same pose as the gate uses."""
        from std_srvs.srv import Trigger

        backup_m = float(self.get_parameter("recovery_backup_check_m").value)

        def answer(kind: str, distance: float):
            def callback(_request, response):
                reason = client.recovery_block_reason(self._traffic_pose(), kind, distance)
                response.success = reason is None
                response.message = reason or ""
                return response

            return callback

        self.create_service(Trigger, "traffic/authorize_backup", answer("backup", backup_m))
        self.create_service(Trigger, "traffic/authorize_spin", answer("spin", 0.0))

    def _on_safety_supervisor_tick(self) -> None:
        supervisor = getattr(self, "_safety_supervisor", None)
        if supervisor is None:
            return
        try:
            supervisor.tick()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(f"SafetySupervisor tick failed: {exc!r}")
            self._publish_authority_ok(False)
        client = self._traffic_client
        if client is not None and client.state == "FAULTED" and not client.synced:
            # Sau FAULT: báo authority_state để backend reconcile, rồi cho phép authority seq cao hơn.
            if self._publish_authority_state():
                client.mark_synced()

    def _publish_authority_state(self) -> bool:
        import uuid

        semantic = getattr(self, "_semantic_client", None)
        client = self._traffic_client
        if client is None and semantic is None:
            return False
        report = client.authority_state_report() if client is not None else semantic.state_report()
        if semantic is not None:
            pose = self._traffic_pose()
            report.update(
                {"poseX": pose[0], "poseY": pose[1], "localizationOk": True}
                if pose is not None
                else {"localizationOk": False}
            )
        body = {
            "schemaVersion": 1,
            "messageId": str(uuid.uuid4()),
            "robotCode": self._robot_code,
            "bootId": self._seq.boot_id,
            **report,
            "sentAt": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z",
        }
        if not self.mqtt.publish(self.topic("authority_state"), body, qos=1):
            self.get_logger().warning("authority_state queue full; message dropped")
            return False
        self.get_logger().info(f"authority_state published state={body.get('state')} lastSeq={body.get('lastSeq')}")
        return True

    def _goal_base_offset(self) -> float:
        """x of base_frame in nav2_base_frame (m): fixed by goal_base_offset_m >= 0, else read once from TF."""
        fixed = float(self.get_parameter("goal_base_offset_m").value)
        if fixed >= 0.0:
            return fixed
        cached = getattr(self, "_goal_base_offset_cache", None)
        if cached is not None:
            return cached
        nav2_frame = self._str_param("nav2_base_frame").strip()
        if not nav2_frame or nav2_frame == self._base_frame:
            self._goal_base_offset_cache = 0.0
            return 0.0
        try:
            tf = self._tf_buffer.lookup_transform(nav2_frame, self._base_frame, Time()).transform
        except Exception:  # noqa: BLE001  (TF not up yet: no offset this time, try again next call)
            return 0.0
        self._goal_base_offset_cache = float(tf.translation.x)
        self.get_logger().info(
            f"[GoalBaseOffset] {nav2_frame}->{self._base_frame} x={self._goal_base_offset_cache:.3f} m"
        )
        return self._goal_base_offset_cache

    def _fleet_robot_ahead(self) -> bool:
        """Another fleet robot stands close in front: the MOVE is waiting for it, not blocked (obstacle window)."""
        from warotrans_fleet.fleet_obstacles import robot_ahead

        fleet = getattr(self, "_fleet_obstacles", None)
        if fleet is None:
            return False
        others = fleet.current()
        return bool(others) and robot_ahead(others, self._traffic_pose())

    def _traffic_pose(self) -> Optional[tuple[float, float, float]]:
        pose, status = self._lookup_map_pose()
        if status != "LOCALIZED" or pose is None:
            return None
        return float(pose["x"]), float(pose["y"]), float(pose["yaw"])

    def _publish_traffic_progress(self, payload: dict[str, Any]) -> None:
        import uuid

        body = {
            "schemaVersion": 1,
            "messageId": str(uuid.uuid4()),
            "robotCode": self._robot_code,
            "bootId": self._seq.boot_id,
            **payload,
        }
        if not self.mqtt.publish(self.topic("traffic_progress"), body, qos=1):
            self.get_logger().warning("traffic_progress queue full; message dropped")

    def _route_pose_xy(self) -> Optional[tuple[float, float]]:
        pose, status = self._lookup_map_pose()
        if status != "LOCALIZED" or pose is None:
            return None
        return float(pose["x"]), float(pose["y"])

    def topic(self, leaf: str) -> str:
        return f"{self._topic_prefix}/robots/{self._robot_code}/{leaf}"

    def destroy_node(self) -> bool:
        stop = getattr(self, "_fleet_uplink_stop", None)
        if stop is not None:
            stop.set()
        if self._mapping is not None:
            self._mapping.shutdown()
        if self._teleop is not None:
            self._teleop.stop()
        if self._button_input is not None:
            self._button_input.close()
        if getattr(self, "_signal_tower", None) is not None:
            self._signal_tower.close()
        self.mqtt.stop()
        return super().destroy_node()

    def _fleet_uplink_loop(self, period_sec: float, tick, label: str) -> None:
        """Wall-clock uplink; survives SingleThreadedExecutor stalls during Nav2 waits."""
        period = max(0.05, float(period_sec))
        while not self._fleet_uplink_stop.wait(period):
            try:
                tick()
            except Exception as exc:  # noqa: BLE001 — keep loop alive
                try:
                    self.get_logger().warning(f"fleet {label} tick failed: {exc!r}")
                except Exception:  # noqa: BLE001
                    pass

    # ------------------------------------------------------------------ command / teleop / interaction downlink

    def _publish_interaction_confirm(self, payload: dict[str, Any]) -> None:
        if not self.mqtt.publish(self.topic("interaction_confirm"), payload, qos=1):
            self.get_logger().warning("interaction_confirm queue full; message dropped")

    def _poll_button(self, period_sec: float) -> None:
        """Own thread: only the pin and its debounce. A press is handled on the executor like everything else."""
        while True:
            level = self._button_input.read_level()
            if level is not None and self._button_detector.sample(level, int(time.monotonic() * 1000)):
                self._inbox.put(("button", {}))
                self._inbox_signal.trigger()
            time.sleep(period_sec)

    def _on_command_tick(self) -> None:
        self._commands.router.tick()
        if self._button_input is not None and self._button_input.available:
            self._interaction.tick(time.monotonic())  # re-sends an unanswered confirm

    def _on_mqtt_message(self, topic: str, body: dict) -> None:
        # MQTT network thread: chỉ enqueue, không xử lý.
        if topic == self._fleet_poses_topic():
            # Latest wins; read by the publisher timer (a list swap, no inbox needed).
            fleet = getattr(self, "_fleet_obstacles", None)
            if fleet is not None:
                fleet.on_message(body)
            return
        if topic == self.topic("command"):
            self._inbox.put(("command", body))
        elif self._lab_enabled and topic == self.topic("lab"):
            self._inbox.put(("lab", body))
        elif topic == self.topic("teleop") and self._teleop is not None:
            self._inbox.put(("teleop", body))
        elif topic == self.topic("interaction_request"):
            self._inbox.put(("interaction_request", body))
        elif topic == self.topic("interaction_result"):
            self._inbox.put(("interaction_result", body))
        elif self._traffic_mode == "semantic_active" and topic == self._epoch_topic():
            self._inbox.put(("epoch", body))
        elif self._traffic_mode == "semantic_active" and topic == self.topic("traffic_plan_reject"):
            self._inbox.put(("plan_reject", body))
        else:
            return
        self._inbox_signal.trigger()

    def _drain_inbox(self) -> None:
        while True:
            try:
                kind, body = self._inbox.get_nowait()
            except queue.Empty:
                return
            if kind == "command":
                if self._traffic_mode == "semantic_active" and self._handle_semantic_authority_command(body):
                    continue
                self._commands.router.handle_message(body)
            elif kind == "button":
                self._interaction.set_monotonic(time.monotonic())
                self._interaction.on_button_press()
            elif kind == "lab" and self._lab is not None:
                self._lab.on_message(body)
            elif kind == "teleop" and self._teleop is not None:
                self._handle_teleop(body)
            elif kind == "interaction_request":
                self._handle_interaction_request(body)
            elif kind == "interaction_result":
                self._handle_interaction_result(body)
            elif kind == "epoch" and self._semantic_client is not None:
                before = self._semantic_client.known_epoch
                self._semantic_client.on_epoch(body)
                if self._semantic_client.known_epoch != before:
                    self.get_logger().warning(
                        f"traffic epoch {before} -> {self._semantic_client.known_epoch}: older grants void"
                    )
                    # The new coordinator rebuilds occupancy from what this robot reports.
                    self._publish_authority_state()
            elif kind == "plan_reject" and self._semantic_client is not None:
                reason = body.get("reason")
                waiting = body.get("waitingReason")
                blocker = body.get("blocker")
                self._semantic_client.on_plan_reject(reason, waiting=waiting, blocker=blocker)
                self.get_logger().warning(
                    f"[TrafficPlanRejected] rev={body.get('planRevision')} reason={reason} "
                    f"wait={waiting} blocker={blocker}"
                )

    def _handle_interaction_request(self, body: dict) -> None:
        if isinstance(body, dict) and body.get("kind") == "INDICATOR":
            # Signal tower hint from the Host (RobotIndicatorMessage), not a button arm.
            if str(body.get("robotCode") or "") == self._robot_code:
                self._host_hint.update(body.get("state"), body.get("ttlSeconds") or 0)
            return
        try:
            req = parse_interaction_request(body, local_robot_code=self._robot_code)
        except InteractionContractError as exc:
            self.get_logger().warning(f"interaction_request rejected: {exc}")
            return
        self._interaction.handle_request(req)

    def _handle_interaction_result(self, body: dict) -> None:
        try:
            result = parse_interaction_result(body, local_robot_code=self._robot_code)
        except InteractionContractError as exc:
            self.get_logger().warning(f"interaction_result rejected: {exc}")
            return
        self._interaction.handle_result(result)

    def _on_scan(self, msg: LaserScan) -> None:
        # Kept as it is: the gaps are worked out when manual drive asks for them, not for every scan.
        self._scan_latest = (msg, time.monotonic())

    def _scan_gaps(self, msg: LaserScan) -> Optional[Gaps]:
        frame = msg.header.frame_id
        mount = self._laser_mount.get(frame)
        if mount is None:
            # Static mount (geometry.yaml: laser yaw +pi/2): look it up once per frame id.
            try:
                tf = self._tf_buffer.lookup_transform(self._base_frame, frame, Time()).transform
            except TransformException:
                return None
            q = tf.rotation
            mount = (float(tf.translation.x), float(tf.translation.y), quaternion_to_yaw(q.x, q.y, q.z, q.w))
            self._laser_mount[frame] = mount
        points = scan_to_base_points(
            msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max, *mount
        )
        return corridor_gaps(points, self._footprint)

    def _fresh_gaps(self) -> Optional[Gaps]:
        if self._scan_latest is None or time.monotonic() - self._scan_latest[1] > self._scan_max_age:
            return None  # assist cannot see → no linear motion
        scan = self._scan_latest[0]
        if self._gaps is None or self._gaps_scan is not scan:
            self._gaps, self._gaps_scan = self._scan_gaps(scan), scan
        return self._gaps

    def _publish_cmd_vel(self, linear: float, angular: float) -> None:
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self._cmd_vel_pub.publish(msg)

    # ------------------------------------------------------------------ ROS inputs

    def _on_odom(self, msg: Odometry) -> None:
        self._lin_vel = float(msg.twist.twist.linear.x)
        self._ang_vel = float(msg.twist.twist.angular.z)

    def _on_amcl_pose(self, msg: PoseWithCovarianceStamped) -> None:
        if self._amcl_readiness is not None:
            self._amcl_readiness.on_amcl_pose(list(msg.pose.covariance))

    def _on_initial_pose(self, _msg: PoseWithCovarianceStamped) -> None:
        if self._relocalize_required and not self._mapping_active():
            self._relocalize_required = False
            self.get_logger().info("pose given after map building: localization may be reported again")
        if self._amcl_readiness is not None:
            self._amcl_readiness.on_initial_pose()
            self.get_logger().info("operator initial pose received (/initialpose)")
        if getattr(self, "_scan_fit", None) is not None:
            self._scan_fit.reset()

    def _on_goal_status(self, msg) -> None:
        self._nav_tracker.update_from_status_list([int(s.status) for s in msg.status_list])

    # ------------------------------------------------------------------ uplink

    def _on_heartbeat_timer(self) -> None:
        seq = self._seq.next_heartbeat()
        system_actions = getattr(self, "_system_actions", None)
        capabilities = list(system_actions.announced) if system_actions is not None else None
        if getattr(self, "_human_confirm_enabled", False):
            # A physical button: one press confirms every container of a handover stop the phone has scanned.
            capabilities = (capabilities or []) + [HANDOVER_STOP_CAPABILITY]
        payload = build_heartbeat(
            robot_code=self._robot_code,
            boot_id=self._seq.boot_id,
            sequence=seq,
            capabilities=capabilities,
        )
        self.mqtt.publish(self.topic("heartbeat"), payload)

    def _safety_pose_age(self) -> Optional[float]:
        """Refresh map→base TF then return age (seconds); None if transform missing."""
        self._traffic_pose()
        return self._last_pose_age_sec

    def _safety_scan_age(self) -> Optional[float]:
        """Age of last LaserScan used by drive-assist; 0 when scan not subscribed (Active FollowPath)."""
        gaps_at = getattr(self, "_gaps_at", None)
        if gaps_at is None or gaps_at <= 0.0:
            return 0.0
        return max(0.0, time.monotonic() - float(gaps_at))

    def _lookup_map_pose(self) -> tuple[Optional[dict[str, float]], str]:
        try:
            when = Time()
            transform = self._tf_buffer.lookup_transform(
                self._map_frame,
                self._base_frame,
                when,
                timeout=Duration(seconds=0.05),
            )
            stamp = transform.header.stamp
            age = (self.get_clock().now() - Time.from_msg(stamp)).nanoseconds / 1e9
            self._last_pose_age_sec = float(age)
            # Negative age = clock jump back; treat as stale (not LOCALIZED).
            if age < 0.0 or age > self._max_transform_age:
                return self._loc_hysteresis.on_stale()

            t = transform.transform.translation
            q = transform.transform.rotation
            yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
            pose = {"x": float(t.x), "y": float(t.y), "yaw": float(yaw)}
            if self._mapping_active() or self._relocalize_required:
                # Mapping: the pose is in the map being built. After it: an old pose. Neither is LOCALIZED.
                return pose, "UNKNOWN"
            if self._amcl_readiness is not None:
                reason = self._amcl_readiness.blocking_reason()
                if reason != self._amcl_block_reason:
                    self._amcl_block_reason = reason
                    self.get_logger().info(f"AMCL readiness: {reason or 'OK'}")
                if reason is not None:
                    # Fresh TF of an unconfirmed pose: report the pose, never LOCALIZED (MOVE is rejected).
                    return pose, "UNKNOWN"
            scan_fit = getattr(self, "_scan_fit", None)
            if scan_fit is not None and scan_fit.lost:
                # The scan does not fit the map at this pose (scan_fit_check.py): never LOCALIZED, nothing is granted.
                return pose, "UNKNOWN"
            self._log_localization_jump(pose)
            return self._loc_hysteresis.on_good(pose)
        except TransformException:
            self._last_pose_age_sec = None
            return self._loc_hysteresis.on_stale()

    def _log_localization_jump(self, pose: dict[str, float]) -> None:
        detector = getattr(self, "_jump_detector", None)
        if detector is None:
            detector = self._jump_detector = LocalizationJumpDetector()
        jump = detector.observe(pose["x"], pose["y"], pose["yaw"])
        if jump is not None:
            self.get_logger().warning(
                f"[LocalizationJump] {jump.text()} at x={pose['x']:.3f} y={pose['y']:.3f} yaw={pose['yaw']:.3f} "
                f"count={detector.count} command={self._commands.move.active_command_id if hasattr(self, '_commands') else None}"
            )

    def _navigation_status(self) -> str:
        status = self._commands.move.navigation_status
        if status == nav_state.IDLE and self._nav_tracker.has_active_goal:
            # Goal không do fleet gửi (RViz / CLI) — vẫn phản ánh robot đang chạy.
            return nav_state.NAVIGATING
        return status

    def _on_battery_estimate(self, msg: BatteryEstimate) -> None:
        self._battery_estimate = msg
        self._battery_estimate_at = time.monotonic()
        self._battery_measured_at = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z"

    def _battery_fields(self) -> dict:
        age = None if self._battery_estimate_at is None else time.monotonic() - self._battery_estimate_at
        return battery_fields(
            simulated_percent=self._simulated_battery,
            estimate=self._battery_estimate,
            estimate_age_s=age,
            stale_after_s=self._battery_stale_sec,
            measured_at=self._battery_measured_at,
        )

    def _on_telemetry_timer(self) -> None:
        pose, localization_status = self._lookup_map_pose()
        self._last_localization = localization_status
        if localization_status != "LOCALIZED":
            pose = None

        seq = self._seq.next_telemetry()
        payload = build_telemetry(
            robot_code=self._robot_code,
            boot_id=self._seq.boot_id,
            sequence=seq,
            map_version_code="MAPPING" if self._mapping_active() else self._map_version_code,
            pose=pose,
            battery_percent=None,
            navigation_status=self._navigation_status(),
            localization_status=localization_status,
            linear_velocity=self._lin_vel,
            angular_velocity=self._ang_vel,
            current_command_id=self._commands.move.active_command_id,
            error_code="ROBOT_DRIVE_FAULT" if self._lab_broken_down() else None,
            motion_hold=self._motion_hold.held,
            battery=self._battery_fields(),
        )
        self.mqtt.publish(self.topic("telemetry"), payload)


def _resolve_pkg_path(value: str) -> str:
    """``pkg:<package>/<relative path>`` → that file in the package's share directory; anything else as given."""
    text = (value or "").strip()
    if not text.startswith("pkg:"):
        return text
    package, _, rel = text[4:].partition("/")
    from ament_index_python.packages import get_package_share_directory

    return os.path.join(get_package_share_directory(package), rel)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RobotGatewayNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        # Jazzy tự shutdown context khi nhận SIGINT — shutdown lần hai sẽ raise RCLError.
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

