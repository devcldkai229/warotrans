"""ROS 2 node of the evidence agent (one per robot, beside the gateway and the camera).

Inputs
  /fleet/active_command          std_msgs/String JSON (gateway): the backend command running now, or null
  /evidence/camera_segments      std_msgs/String JSON (camera): a closed AVI segment
  /evidence/camera_status        std_msgs/String JSON (camera): recording state, fps, last error
  TF map -> base_link            the path actually driven (5 Hz moving, 1 Hz still)
  /odom                          measured velocities
  /plan                          Nav2's global plan (every replan kept)
  /navigate_to_pose/_action/status  goal outcomes as events
  /scan                          only its liveness: sensor.stale / sensor.recovered events while a run is open
  /lab/faults                    Fault Injection Lab (test robots): clock offset to add to the reported clock
  /traffic/authority_ok + /traffic/last_block_reason   the gate: gate events (change, and every 10 s while closed)
  /rosout                        robot logs: WARN+ as robot.log events (folded, rate limited) and a black box of the
                                 last 2 min on a fault (robot.blackbox); also kept 7 days in <spool>/logs/*.jsonl
Output
  /evidence/recording_control    std_msgs/String JSON to the camera

Uploading never blocks navigation: it runs in its own thread, rate limited, and stops nothing if the network is down
(the spool keeps everything). The robot's credential comes from the environment (WARO_EVIDENCE_TOKEN) or a file, never
from a parameter file in a repository.
"""

from __future__ import annotations

import dataclasses
import json
import math
import os
import threading
import time
from typing import Optional

from .agent_core import AgentCore, CameraProfile
from .load import SAMPLE_S as LOAD_SAMPLE_S, LoadWatch
from .logwatch import DailyLog, LogLine, LogWatch
from .recorder_api import ApiError, RecorderApi
from .sampling import GateWatch, SilenceWatch, nav_goal_payload, read_clock_quality
from .live_relay import LiveRelay, local_snapshot
from .spool import Spool
from .uploader import Uploader


# Gate closures that mean "something is wrong" (not "waiting for traffic"): worth the minutes of logs before them.
BLACKBOX_GATE_REASONS = {"LINK_DOWN", "AUTHORITY_SILENT", "POSE_UNKNOWN", "OUTSIDE_RESERVATION", "SCAN_STALE",
                         "NO_SCAN", "STALE_EPOCH", "SAFETY", "ESTOP"}

# Longest wait between retries of the run poll / upload pass while the Recorder fails or is unreachable.
BACKOFF_MAX_S = 30.0


def _boot_id() -> str:
    try:
        with open("/proc/sys/kernel/random/boot_id", encoding="ascii") as f:
            return f.read().strip()
    except OSError:
        import uuid
        return str(uuid.uuid4())


def _spin(node) -> None:
    """The event-driven executor: the default one rebuilds its wait set for each of the ~150 messages a second, which is
    most of this node's CPU (measured: 6.4 % -> 2.6 % for the same traffic). WARO_EVIDENCE_EXECUTOR=default goes back."""
    import rclpy

    if os.environ.get("WARO_EVIDENCE_EXECUTOR", "events") != "default":
        try:
            from rclpy.experimental import EventsExecutor
        except ImportError:
            node.get_logger().warning("evidence: this rclpy has no EventsExecutor, using the default one")
        else:
            executor = EventsExecutor()
            executor.add_node(node)
            executor.spin()
            return
    rclpy.spin(node)


def main(args=None) -> None:
    import rclpy
    from action_msgs.msg import GoalStatus, GoalStatusArray
    from nav_msgs.msg import Odometry, Path
    from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.serialization import deserialize_message
    from rclpy.qos import QoSProfile, QoSReliabilityPolicy
    from rclpy.time import Time
    from rcl_interfaces.msg import Log
    from std_msgs.msg import Bool, String
    from tf2_ros import Buffer, TransformListener

    class EvidenceAgentNode(Node):
        def __init__(self) -> None:
            super().__init__("evidence_agent")
            d = self.declare_parameter
            d("recorder_url", "http://192.168.137.1:5095")
            d("robot_code", os.environ.get("WARO_ROBOT_CODE", ""))
            d("token_file", "")
            d("spool_dir", os.path.expanduser("~/warotrans_evidence"))
            d("quota_gb", 20.0)
            d("upload_rate_limit_mbytes_per_s", 2.0)  # MB/s (a 30 s 720p segment is ~36 MB)
            d("delete_uploaded", True)
            d("map_frame", "map")
            d("base_frame", "base_link")
            d("map_version_code", "")
            d("camera_id", "front")
            d("camera_model", "Raspberry Pi Camera Module 3")
            d("nominal_fov_degrees", 0.0)
            d("width", 1280)
            d("height", 720)
            d("framerate", 15)
            # Deployment identity (design §8.2): a PROD robot keeps its spool apart from DEV, per deployment generation,
            # so recordings of one deployment are never bound to the runs of another. Empty environment: the old
            # single spool (development, and the backlog that predates this).
            d("environment", os.environ.get("WARO_ENVIRONMENT", ""))
            d("deployment_generation", os.environ.get("WARO_DEPLOYMENT_GENERATION", "g1"))
            d("orphan_after_hours", 24.0)
            # Cloud Live Camera (design §10): outbound JPEG relay while a viewer holds a lease.
            d("live_enabled", os.environ.get("WARO_LIVE_CAMERA", "true").lower() == "true")
            d("live_snapshot_url", "http://127.0.0.1:8081/snapshot.jpg")
            g = lambda n: self.get_parameter(n).value  # noqa: E731

            token = os.environ.get("WARO_EVIDENCE_TOKEN", "")
            if not token and g("token_file"):
                with open(os.path.expanduser(str(g("token_file"))), encoding="utf-8") as f:
                    token = f.read().strip()
            code = str(g("robot_code")) or os.environ.get("ROBOT_CODE", "")
            if not token or not code:
                self.get_logger().error("evidence: no robot code or token (WARO_EVIDENCE_TOKEN): recording stays local only")
            self.api = RecorderApi(str(g("recorder_url")), code, token)
            spool_dir = os.path.expanduser(str(g("spool_dir")))
            environment = str(g("environment")).strip()
            generation = str(g("deployment_generation")).strip() or "g1"
            if environment:
                spool_dir = os.path.join(spool_dir, environment, generation)
            self.spool = Spool(os.path.join(spool_dir, "evidence.db"))
            if environment:
                self.spool.ensure_identity(environment, generation, code)
            fov = float(g("nominal_fov_degrees"))
            profile = CameraProfile(str(g("camera_id")), str(g("camera_model")), fov if fov > 0 else None,
                                    int(g("width")), int(g("height")), int(g("framerate")))
            self._control = self.create_publisher(String, "/evidence/recording_control",
                                                  QoSProfile(depth=10, reliability=QoSReliabilityPolicy.RELIABLE))
            self.core = AgentCore(self.spool, spool_dir, profile, _boot_id(),
                                  lambda c: self._control.publish(String(data=json.dumps(c))),
                                  quota_bytes=int(float(g("quota_gb")) * 1024 ** 3),
                                  map_version=str(g("map_version_code")) or None, logger=self.get_logger())
            self.uploader = Uploader(self.spool, self.api, self.get_logger(),
                                     rate_limit_bps=float(g("upload_rate_limit_mbytes_per_s")) * 1_000_000,
                                     delete_uploaded=bool(g("delete_uploaded")),
                                     orphan_after_s=float(g("orphan_after_hours")) * 3600.0)
            self._lock = threading.Lock()  # the core is fed from the executor and the poll thread
            self._map_frame, self._base_frame = str(g("map_frame")), str(g("base_frame"))
            self._v: Optional[float] = None
            self._w: Optional[float] = None
            self._camera_error = ""
            self._nav_status: dict[bytes, int] = {}

            self.tf = Buffer()
            self._tf_listener = TransformListener(self.tf, self)
            reliable = QoSProfile(depth=50, reliability=QoSReliabilityPolicy.RELIABLE)
            self.create_subscription(String, "/fleet/active_command", self._on_command, 10)
            self.create_subscription(String, "/evidence/camera_segments", self._on_segment, reliable)
            self.create_subscription(String, "/evidence/camera_status", self._on_camera_status, 5)
            # Raw: 50 messages a second arrive, five are read (with a pose sample).
            self._odom_type = Odometry
            self._odom_raw: Optional[bytes] = None
            self.create_subscription(Odometry, "/odom", self._on_odom, 1, raw=True)
            self.create_subscription(Path, "/plan", self._on_plan, 5)
            self.create_subscription(GoalStatusArray, "/navigate_to_pose/_action/status", self._on_nav_status, 10)
            self._scan_watch = SilenceWatch("lidar", limit_s=5.0)
            self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data, raw=True)  # only heard
            self._lab_clock_offset_ms = 0.0
            self._gate_watch = GateWatch(10.0)
            self._gate_open: Optional[bool] = None
            self._gate_reason: Optional[str] = None
            self.create_subscription(Bool, "/traffic/authority_ok", self._on_gate_ok, 10)
            self.create_subscription(String, "/traffic/last_block_reason", self._on_gate_reason, 10)
            self.create_subscription(String, "/lab/faults", self._on_lab_faults,
                                     QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                                                durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self._logs = LogWatch()
            self._load = LoadWatch()
            self._daily = DailyLog(os.path.join(spool_dir, "logs"))
            self.create_subscription(Log, "/rosout", self._on_rosout,
                                     QoSProfile(depth=200, reliability=QoSReliabilityPolicy.RELIABLE))
            self.create_timer(0.2, self._sample_pose)
            self.create_timer(1.0, self._tick)
            self.create_timer(60.0, self._anchor)
            self.create_timer(LOAD_SAMPLE_S, self._sample_load)
            self._goal_status = GoalStatus
            self._time = Time
            self._stop = threading.Event()
            threading.Thread(target=self._poll_run, name="evidence_run_poll", daemon=True).start()
            # Two threads: a video file stuck in the Wi-Fi must not hold back the path, the events and the registrations.
            threading.Thread(target=self._repeat, args=(self.uploader.sync, "sync"), name="evidence_sync", daemon=True).start()
            threading.Thread(target=self._repeat, args=(self.uploader.upload_pass, "upload"), name="evidence_upload",
                             daemon=True).start()
            if bool(g("live_enabled")) and token and code:
                snapshot_url = str(g("live_snapshot_url"))
                self.live = LiveRelay(self.api, lambda: local_snapshot(snapshot_url), self.get_logger())
                threading.Thread(target=self.live.run, args=(self._stop,), name="evidence_live", daemon=True).start()
            self._anchor()
            self.get_logger().info(f"evidence agent for {code} -> {g('recorder_url')}, spool {spool_dir}")

        # ---------------------------------------------------------------- callbacks
        def _on_command(self, msg) -> None:
            try:
                command = json.loads(msg.data)
            except ValueError:
                return
            with self._lock:
                self.core.on_active_command(command if isinstance(command, dict) else None)

        def _on_segment(self, msg) -> None:
            try:
                info = json.loads(msg.data)
            except ValueError:
                return
            with self._lock:
                self.core.on_camera_segment(info)

        def _on_camera_status(self, msg) -> None:
            try:
                status = json.loads(msg.data)
            except ValueError:
                return
            error = status.get("lastError") or ""
            if error and error != self._camera_error:
                with self._lock:
                    self.core.add_event("camera.error", "CAMERA", "WARNING", status, message=f"Camera: {error[:200]}")
            self._camera_error = error

        def _on_rosout(self, msg) -> None:
            at = msg.stamp.sec + msg.stamp.nanosec / 1e9 if msg.stamp.sec else time.time()
            self._emit(self._logs.offer(LogLine(at, int(msg.level), str(msg.name), str(msg.msg))))

        def _blackbox(self, trigger: str) -> None:
            ev = self._logs.blackbox(trigger, time.time())
            if ev is not None:
                self._emit([ev])

        def _emit(self, events: list) -> None:
            """Robot log events: always to the 7-day file on the robot, to the Recorder while a run is open."""
            for ev in events:
                self._daily.write(ev)
                with self._lock:
                    self.core.add_event(ev["eventType"], ev["category"], ev["severity"], ev["payload"],
                                        message=ev["message"], at=ev.get("at"))

        def _sample_load(self) -> None:
            change = self._load.sample(time.monotonic())
            if change is None:
                return
            over = change.pop("overload")
            if over:
                top = ", ".join(f"{p['process']} {p['cpuPercentOfOneCore']} %" for p in change["top"])
                message = f"CPU overloaded: {change['cpuPercent']} % busy, load {change.get('load1')} (busiest: {top})"
            else:
                message = f"CPU back to normal after {change['lastedS']} s (peak {change['peakPercent']} %)"
            with self._lock:
                self.core.add_event("system.overload" if over else "system.load-normal", "SYSTEM",
                                    "WARNING" if over else "INFO", change, message=message)

        def _on_scan(self, _msg) -> None:
            back = self._scan_watch.heard(time.monotonic())
            if back is not None:
                with self._lock:
                    self.core.add_event("sensor.recovered", "HARDWARE", "INFO", back,
                                        message=f"lidar publishing again after {back['silentS']} s")

        def _on_gate_ok(self, msg) -> None:
            self._gate_open = bool(msg.data)

        def _on_gate_reason(self, msg) -> None:
            self._gate_reason = str(msg.data)

        def _on_lab_faults(self, msg) -> None:
            try:
                offset_ms = float(json.loads(msg.data).get("clockOffsetSec") or 0.0) * 1000.0
            except (ValueError, AttributeError, TypeError):
                return
            if offset_ms != self._lab_clock_offset_ms:
                self._lab_clock_offset_ms = offset_ms
                self._anchor()  # the reported clock moves now, as a stepped clock would

        def _on_odom(self, raw: bytes) -> None:
            self._odom_raw = raw

        def _read_speed(self) -> None:
            raw, self._odom_raw = self._odom_raw, None
            if raw is not None:
                twist = deserialize_message(raw, self._odom_type).twist.twist
                self._v, self._w = twist.linear.x, twist.angular.z

        def _on_plan(self, msg) -> None:
            points = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
            with self._lock:
                self.core.on_plan(points)

        def _on_nav_status(self, msg) -> None:
            names = {4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED"}
            for st in msg.status_list:
                gid = bytes(st.goal_info.goal_id.uuid)
                if self._nav_status.get(gid) == st.status:
                    continue
                self._nav_status[gid] = st.status
                if st.status in names:
                    severity = {4: "INFO", 5: "WARNING", 6: "ERROR"}[st.status]
                    with self._lock:
                        payload = nav_goal_payload(gid.hex(), self.core.state.command)
                        self.core.add_event(f"nav2.goal.{names[st.status].lower()}", "NAVIGATION", severity,
                                            payload, message=f"Nav2 goal {names[st.status]}")
                        self.core.on_pose(*self._pose(), force=True)
                    if st.status == 6:
                        self._blackbox("Nav2 goal ABORTED")
            if len(self._nav_status) > 200:
                self._nav_status.clear()

        def _pose(self) -> tuple:
            self._read_speed()
            try:
                t = self.tf.lookup_transform(self._map_frame, self._base_frame, self._time())
            except Exception:  # noqa: BLE001 - no transform: an invalid sample (a gap)
                return (math.nan, math.nan, math.nan, self._v, self._w, 1e9, False)
            q = t.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            stamp = Time.from_msg(t.header.stamp)
            age = (self.get_clock().now() - stamp).nanoseconds / 1e9 if stamp.nanoseconds else 0.0
            return (t.transform.translation.x, t.transform.translation.y, yaw, self._v, self._w, max(0.0, age), True)

        def _sample_pose(self) -> None:
            with self._lock:
                self.core.on_pose(*self._pose())

        def _tick(self) -> None:
            stale = self._scan_watch.check(time.monotonic())
            gate = self._gate_watch.sample(self._gate_open, self._gate_reason, time.monotonic())
            if stale is not None:
                self._blackbox(f"{stale.get('sensor', 'sensor')} silent")
            if gate is not None and not gate["open"] and str(gate.get("reason", "")).split(":")[0] in BLACKBOX_GATE_REASONS:
                self._blackbox(f"gate closed: {gate.get('reason')}")
            with self._lock:
                if gate is not None:
                    self.core.add_event("gate", "TRAFFIC", "INFO" if gate["open"] else "WARNING", gate,
                                        message=f"gate {'open' if gate['open'] else 'closed: ' + gate['reason']}")
                if stale is not None:
                    self.core.add_event("sensor.stale", "HARDWARE", "ERROR", stale,
                                        message=f"lidar silent for {stale['silentS']} s")
                self.core.tick()

        def _anchor(self) -> None:
            quality = read_clock_quality()
            if self._lab_clock_offset_ms:
                quality = dataclasses.replace(quality, offset_ms=(quality.offset_ms or 0.0) + self._lab_clock_offset_ms)
            with self._lock:
                self.core.add_clock_anchor(time.monotonic_ns(), quality)
                # The same reading as a journal event while a trip runs (investigations read events, not anchors).
                self.core.add_event("clock.anchor", "SYSTEM", "INFO",
                                    {"offsetMs": quality.offset_ms, "errorBoundMs": quality.error_bound_ms,
                                     "synchronized": quality.synchronized, "source": quality.source,
                                     "load": self._load.reading or None},
                                    message=f"robot clock offset {quality.offset_ms} ms ({quality.source})")

        # ---------------------------------------------------------------- background
        def _poll_run(self) -> None:
            """The Recorder's open run every 2 s, on its own thread: an upload pass can take tens of seconds (a 30 s
            segment at the 2 MB/s limit is ~18 s), and a run not seen for RUN_FRESH_S counts as closed, which used to stop
            the recording while the robot stood at a stop (lab 2026-11-21)."""
            delay = 2.0
            while not self._stop.is_set():
                try:
                    run = self.api.active_run()
                    with self._lock:
                        self.core.on_active_run(run)
                    delay = 2.0
                except ApiError:
                    # offline: recording follows the gateway's commands, the run binds later. Keep the 2 s cadence:
                    # a run not seen for AgentCore.RUN_FRESH_S (10 s) counts as closed, so backing off here would
                    # stop the recording after a short network blip.
                    delay = 2.0
                except Exception as exc:  # noqa: BLE001 - never let the poll thread die
                    # A malformed answer (e.g. a dead endpoint returning non-JSON): back off, log once.
                    if delay == 2.0:  # log the first failure of a streak, not every retry
                        self.get_logger().warning(f"evidence: active-run poll failed: {exc} (backing off)")
                    delay = min(delay * 2.0, BACKOFF_MAX_S)
                self._stop.wait(delay)

        def _repeat(self, work, what: str) -> None:
            """Backs off (1 s doubling to BACKOFF_MAX_S) while the backend fails: a dead Recorder made both threads
            retry every 1-2 s for hours and log each failure (RBT-001, 2026-12-14)."""
            delay = 1.0
            while not self._stop.is_set():
                try:
                    work()
                    delay = 1.0
                except Exception as exc:  # noqa: BLE001 - never let the upload thread die
                    if delay == 1.0:
                        self.get_logger().warning(f"evidence: {what} pass failed: {exc} (backing off)")
                    delay = min(delay * 2.0, BACKOFF_MAX_S)
                self._stop.wait(delay)

        def destroy_node(self) -> bool:
            self._stop.set()
            with self._lock:
                self.core.shutdown()
            return super().destroy_node()

    rclpy.init(args=args)
    node = None
    try:
        node = EvidenceAgentNode()
        _spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
