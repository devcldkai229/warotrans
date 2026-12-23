"""Guard in front of Nav2's BackUp and Spin: a recovery starts only with clearance and a valid traffic grant.

The behavior tree calls ``guarded_backup`` / ``guarded_spin`` instead of ``backup`` / ``spin``. This node answers those
actions: it refuses (goal ABORTED, the robot never gets a command) or forwards the goal unchanged to Nav2.

Why Nav2's own check is not enough: BackUp and Spin look only at the local costmap, whose obstacle layer ignores scan
returns closer than ``obstacle_min_range``, and they know nothing about traffic. The guard looks at the live scan with
the same padded footprint and point threshold as the collision monitor, and asks the gateway about the grant.

This only decides whether to START. While the manoeuvre runs every command still passes the collision monitor and the
authority gate. Not seen by anything here: objects below the LiDAR plane (~17.5 cm) and thin objects inside its 0.15 m
blind zone.

The logic is pure Python; the node exists only when rclpy can be imported.
"""

from __future__ import annotations

import json
import math
import time
from dataclasses import dataclass
from typing import Callable, Iterable, Optional, Sequence

Point = Sequence[float]


@dataclass(frozen=True)
class GuardConfig:
    half_length: float = 0.16  # geometry.yaml chassis
    half_width: float = 0.13
    # Chassis centre ahead of base_footprint (the turning centre). RBT-001: 0.05 (geometry.yaml base_footprint_to_base_link
    # x): a box centred on the turning centre was 5 cm too long behind it and refused BackUp near walls (audit C3).
    center_x: float = 0.0
    padding: float = 0.02  # costmap footprint_padding: the collision monitor's polygon includes it
    min_points: int = 4  # collision monitor FootprintApproach.min_points
    scan_max_age_sec: float = 0.5
    max_backup_m: float = 0.12  # what the gateway authorizes: see robot_gateway recovery_backup_check_m
    backup_margin_m: float = 0.03
    spin_step_rad: float = math.radians(3.0)


def _extent(cfg: GuardConfig) -> tuple[float, float, float]:
    """(front, rear, half width) of the padded body from the turning centre: front ahead of it, rear behind it."""
    hl, hw = cfg.half_length + cfg.padding, cfg.half_width + cfg.padding
    return cfg.center_x + hl, hl - cfg.center_x, hw


def _inside(cfg: GuardConfig, x: float, y: float) -> bool:
    front, rear, hw = _extent(cfg)
    return -rear <= x <= front and abs(y) <= hw


def count_in_footprint(cfg: GuardConfig, points: Iterable[Point]) -> int:
    return sum(1 for p in points if _inside(cfg, p[0], p[1]))


def backup_blocking_points(cfg: GuardConfig, points: Iterable[Point], distance: float) -> int:
    """Points in the way of reversing ``distance`` metres: the rear half of the padded footprint plus what it sweeps.

    Points ahead of the centre are left out: reversing moves away from them. If they are inside the polygon the
    collision monitor still decides, command by command, so this can never move the robot past the monitor.
    """
    _, rear, hw = _extent(cfg)
    rear_limit = -rear - max(0.0, distance) - cfg.backup_margin_m
    return sum(1 for p in points if rear_limit <= p[0] < 0.0 and abs(p[1]) <= hw)


def spin_blocking_points(cfg: GuardConfig, points: Iterable[Point], angle: float) -> int:
    """Points the padded footprint sweeps turning by ``angle`` (+ = left, - = right). Points are base frame."""
    front, rear, hw = _extent(cfg)
    reach = math.hypot(max(front, rear), hw)
    steps = max(1, math.ceil(abs(angle) / cfg.spin_step_rad))
    rotations = [(math.cos(angle * i / steps), math.sin(angle * i / steps)) for i in range(0, steps + 1)]
    n = 0
    for p in points:
        x, y = p[0], p[1]
        if x * x + y * y > reach * reach:
            continue  # cannot be reached at any heading
        # Turning the body by +a moves a world point by -a in the body frame.
        if any(_inside(cfg, c * x + s * y, -s * x + c * y) for c, s in rotations):
            n += 1
    return n


def clearance_block_reason(
    cfg: GuardConfig,
    kind: str,
    amount: float,
    points: Optional[Sequence[Point]],
    scan_age_sec: Optional[float],
    pose_known: bool,
) -> Optional[str]:
    """None when the sensors say this manoeuvre has room. Missing or old data is a refusal, never a pass."""
    if not pose_known:
        return "POSE_UNKNOWN"
    if points is None or scan_age_sec is None or scan_age_sec != scan_age_sec:
        return "NO_SCAN"
    if scan_age_sec < 0.0 or scan_age_sec > cfg.scan_max_age_sec:
        return "SCAN_STALE"
    if not math.isfinite(amount):
        return "INVALID_REQUEST"
    if kind == "backup":
        if amount <= 0.0 or amount > cfg.max_backup_m:
            return "BACKUP_DISTANCE_NOT_AUTHORIZED"
        return "REAR_NOT_CLEAR" if backup_blocking_points(cfg, points, amount) >= cfg.min_points else None
    if kind == "spin":
        # A turn sweeps all four corners, so anything already inside the polygon blocks it.
        if count_in_footprint(cfg, points) >= cfg.min_points:
            return "OBSTACLE_IN_FOOTPRINT"
        return "SPIN_NOT_CLEAR" if spin_blocking_points(cfg, points, amount) >= cfg.min_points else None
    return "INVALID_REQUEST"


def scan_points(
    ranges: Sequence[float], range_min: float, range_max: float, angle_min: float, angle_increment: float,
    x: float, y: float, yaw: float,
) -> list[tuple[float, float]]:
    """Scan returns as base-frame points; (x, y, yaw) is the scanner in the base frame."""
    points = []
    for i, r in enumerate(ranges):
        if math.isfinite(r) and range_min <= r <= range_max:
            a = angle_min + i * angle_increment + yaw
            points.append((x + r * math.cos(a), y + r * math.sin(a)))
    return points


def wait_until(
    done: Callable[[], bool], timeout_sec: float, poll_sec: float = 0.02,
    clock: Callable[[], float] = time.monotonic, sleep: Callable[[float], None] = time.sleep,
) -> bool:
    """True once done(), False after timeout_sec.

    A plain sleep, on purpose: the former ROS rates and awaited futures needed a free executor thread to wake them, and
    with several manoeuvres pending at once the node was left at 100 % of a core with authorizations timing out
    (RBT-001, 2026-12-19).
    """
    deadline = clock() + timeout_sec
    while not done():
        if clock() >= deadline:
            return False
        sleep(poll_sec)
    return True


def decision_record(kind: str, amount: float, reason: Optional[str]) -> str:
    return json.dumps({"kind": kind, "amount": round(amount, 3), "allowed": reason is None, "reason": reason})


# ----------------------------------------------------------------------------- ROS node (optional)

try:  # pragma: no cover - only with ROS
    import rclpy
    from nav2_msgs.action import BackUp, Spin
    from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from tf2_ros import Buffer, TransformListener

    _HAS_RCLPY = True
except ImportError:  # pragma: no cover
    _HAS_RCLPY = False


ACCEPT_TIMEOUT_SEC = 2.0
MANOEUVRE_TIMEOUT_SEC = 30.0  # Nav2's own time allowance (10 s) ends a manoeuvre long before this
CANCEL_TIMEOUT_SEC = 3.0

if _HAS_RCLPY:  # pragma: no cover - needs rclpy; the decisions are tested through the functions above

    class RecoveryGuard(Node):
        def __init__(self) -> None:
            super().__init__("recovery_guard")
            self.declare_parameter("require_traffic_authorization", True)
            self.declare_parameter("traffic_timeout_sec", 0.5)
            self.declare_parameter("scan_topic", "/scan")
            self.declare_parameter("base_frame", "base_footprint")
            self.declare_parameter("global_frame", "map")
            self._require_traffic = bool(self.get_parameter("require_traffic_authorization").value)
            self._traffic_timeout = float(self.get_parameter("traffic_timeout_sec").value)
            self._base = str(self.get_parameter("base_frame").value)
            self._global = str(self.get_parameter("global_frame").value)
            # Body size per robot (RBT-002 is 0.30 x 0.264 m): defaults are RBT-001's, overlays set the others.
            defaults = GuardConfig()
            for name in ("half_length", "half_width", "padding", "max_backup_m", "center_x"):
                self.declare_parameter(name, float(getattr(defaults, name)))
            self._cfg = GuardConfig(
                half_length=float(self.get_parameter("half_length").value),
                half_width=float(self.get_parameter("half_width").value),
                padding=float(self.get_parameter("padding").value),
                max_backup_m=float(self.get_parameter("max_backup_m").value),
                center_x=float(self.get_parameter("center_x").value),
            )
            self.get_logger().info(
                f"footprint half {self._cfg.half_length:.3f} x {self._cfg.half_width:.3f} m, padding {self._cfg.padding:.3f} m,"
                f" centre {self._cfg.center_x:+.3f} m ahead of {self._base}"
            )
            self._group = ReentrantCallbackGroup()
            self._tf = Buffer()
            self._listener = TransformListener(self._tf, self)
            self._scan: Optional[tuple[float, LaserScan]] = None
            self.create_subscription(
                LaserScan, str(self.get_parameter("scan_topic").value), self._on_scan, qos_profile_sensor_data,
                callback_group=self._group,
            )
            self._decisions = self.create_publisher(String, "recovery_guard/decision", 10)
            self._authorize = {
                "backup": self.create_client(Trigger, "traffic/authorize_backup", callback_group=self._group),
                "spin": self.create_client(Trigger, "traffic/authorize_spin", callback_group=self._group),
            }
            self._downstream = {
                "backup": ActionClient(self, BackUp, "backup", callback_group=self._group),
                "spin": ActionClient(self, Spin, "spin", callback_group=self._group),
            }
            for name, action, kind in (("guarded_backup", BackUp, "backup"), ("guarded_spin", Spin, "spin")):
                ActionServer(
                    self, action, name, execute_callback=self._executor_for(kind, action),
                    goal_callback=lambda _goal: GoalResponse.ACCEPT,
                    cancel_callback=lambda _handle: CancelResponse.ACCEPT,
                    callback_group=self._group,
                )
            self.get_logger().info(f"recovery guard up (traffic authorization required: {self._require_traffic})")

        def _on_scan(self, msg: "LaserScan") -> None:
            # Kept raw: points are only needed when a recovery is asked for, not ten times a second.
            self._scan = (self._now(), msg)

        def _now(self) -> float:
            return self.get_clock().now().nanoseconds / 1e9

        def _points(self, msg: "LaserScan") -> Optional[list[tuple[float, float]]]:
            try:
                tr = self._tf.lookup_transform(self._base, msg.header.frame_id, rclpy.time.Time())
            except Exception:  # noqa: BLE001 - no transform: no usable scan, which refuses recovery
                return None
            q, t = tr.transform.rotation, tr.transform.translation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            return scan_points(msg.ranges, msg.range_min, msg.range_max, msg.angle_min, msg.angle_increment, t.x, t.y, yaw)

        def _clearance_reason(self, kind: str, amount: float) -> Optional[str]:
            pose_known = self._tf.can_transform(self._global, self._base, rclpy.time.Time())
            scan = self._scan
            age = None if scan is None else self._now() - scan[0]
            return clearance_block_reason(self._cfg, kind, amount, None if scan is None else self._points(scan[1]), age, pose_known)

        def _traffic_reason(self, kind: str) -> Optional[str]:
            if not self._require_traffic:
                return None
            client = self._authorize[kind]
            if not client.service_is_ready():
                return "TRAFFIC_AUTHORIZATION_UNAVAILABLE"
            future = client.call_async(Trigger.Request())
            if not wait_until(future.done, self._traffic_timeout):
                client.remove_pending_request(future)
                return "TRAFFIC_AUTHORIZATION_TIMEOUT"
            response = future.result()
            if response is None:
                return "TRAFFIC_AUTHORIZATION_UNAVAILABLE"
            return None if response.success else (response.message or "TRAFFIC_REFUSED")

        def _publish(self, kind: str, amount: float, reason: Optional[str]) -> None:
            text = decision_record(kind, amount, reason)
            self._decisions.publish(String(data=text))
            if reason is None:
                self.get_logger().info(f"recovery allowed: {text}")
            else:
                self.get_logger().warning(f"recovery refused, robot not commanded: {text}")

        def _executor_for(self, kind: str, action):
            def execute(goal_handle):
                amount = goal_handle.request.target.x if kind == "backup" else goal_handle.request.target_yaw
                reason = self._clearance_reason(kind, float(amount))
                if reason is None:
                    reason = self._traffic_reason(kind)
                self._publish(kind, float(amount), reason)
                result = action.Result()
                if reason is not None:
                    result.error_code = action.Result.COLLISION_AHEAD if "CLEAR" in reason or "FOOTPRINT" in reason else action.Result.UNKNOWN
                    goal_handle.abort()
                    return result
                return self._forward(kind, action, goal_handle)
            return execute

        def _forward(self, kind: str, action, goal_handle):
            client = self._downstream[kind]
            result = action.Result()
            result.error_code = action.Result.UNKNOWN
            if not client.server_is_ready():
                goal_handle.abort()
                return result
            sent = client.send_goal_async(goal_handle.request)
            if not wait_until(sent.done, ACCEPT_TIMEOUT_SEC):
                # Accepted after we gave up: nobody would watch it, so it is cancelled as soon as the answer comes.
                sent.add_done_callback(lambda f: f.result().cancel_goal_async() if f.result() and f.result().accepted else None)
                self.get_logger().warning(f"{kind}: Nav2 did not answer within {ACCEPT_TIMEOUT_SEC:.0f} s, given up")
                goal_handle.abort()
                return result
            inner = sent.result()
            if inner is None or not inner.accepted:
                goal_handle.abort()
                return result
            done = inner.get_result_async()
            finished = wait_until(lambda: done.done() or goal_handle.is_cancel_requested, MANOEUVRE_TIMEOUT_SEC, 0.05)
            if not done.done():
                inner.cancel_goal_async()
                if not wait_until(done.done, CANCEL_TIMEOUT_SEC, 0.05):
                    self.get_logger().warning(f"{kind}: Nav2 sent no result after the cancel")
                    goal_handle.canceled() if goal_handle.is_cancel_requested else goal_handle.abort()
                    return result
                if not finished:
                    self.get_logger().warning(f"{kind}: longer than {MANOEUVRE_TIMEOUT_SEC:.0f} s, cancelled")
            wrapped = done.result()
            if wrapped.status == 4:  # SUCCEEDED
                goal_handle.succeed()
            elif goal_handle.is_cancel_requested:
                goal_handle.canceled()
            else:
                goal_handle.abort()
            return wrapped.result

    def main(args=None) -> None:
        rclpy.init(args=args)
        node = RecoveryGuard()
        executor = MultiThreadedExecutor(num_threads=8)  # running manoeuvres wait in their thread
        executor.add_node(node)
        try:
            executor.spin()
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
            rclpy.try_shutdown()

else:  # pragma: no cover

    def main(args=None) -> None:
        raise RuntimeError("rclpy not available; recovery_guard node needs a ROS 2 environment")


if __name__ == "__main__":
    main()
