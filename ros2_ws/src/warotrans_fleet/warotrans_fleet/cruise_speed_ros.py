"""ROS side of cruise_speed.CruiseSpeed: reads the controller's tuned speed once and sets it per NAVIGATE.

The controller parameter (default FollowPath.desired_linear_vel, Regulated Pure Pursuit) is dynamic, so the change takes
effect on the running controller; the costmap speed filter (SPEED zones) still caps it on top. The docking controllers
(capped: FollowPathReverse / FollowPathDock / FollowPathAlign) are set to min(their own tuned speed, the cruise speed) in
the same call, so the robot's speed setting also holds when it backs out of, runs into or aligns on an endpoint. Every call is
asynchronous and must run on the node's executor thread; a failed call is logged and never stops a goal.
"""

from __future__ import annotations

from typing import Any, Sequence

from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.node import Node

from warotrans_fleet.cruise_speed import CEILING_MPS, CruiseSpeed, capped_speeds


class CruiseSpeedRos:
    def __init__(self, node: Node, controller_node: str = "controller_server",
                 parameter: str = "FollowPath.desired_linear_vel", ceiling: float = CEILING_MPS,
                 capped: Sequence[str] = ()) -> None:
        self._node, self._log, self._parameter = node, node.get_logger(), parameter
        self._capped_names = [name for name in capped if name and name != parameter]
        self._capped_tuned: dict[str, float] = {}
        base = "/" + controller_node.strip("/")
        self._get = node.create_client(GetParameters, f"{base}/get_parameters")
        self._set = node.create_client(SetParameters, f"{base}/set_parameters")
        self.logic = CruiseSpeed(self._apply, lambda msg: self._log.info(msg), ceiling=ceiling)
        self._asked = False

    def on_navigate(self, requested: float | None) -> None:
        if self.logic.tuned is None:
            self._read_tuned()
        self.logic.on_navigate(requested)

    def _read_tuned(self) -> None:
        if self._asked or not self._get.service_is_ready():
            return
        self._asked = True
        req = GetParameters.Request()
        req.names = [self._parameter, *self._capped_names]

        def _done(future: Any) -> None:
            try:
                values = future.result().values
                # The capped controllers first: set_tuned may apply a pending speed right away.
                for name, value in zip(self._capped_names, values[1:]):
                    if value.type == ParameterType.PARAMETER_DOUBLE:
                        self._capped_tuned[name] = float(value.double_value)
                    else:
                        self._log.warning(f"[CruiseSpeed] {name} not found on the controller; it keeps its own speed")
                if self._capped_tuned:
                    self._log.info(f"[CruiseSpeed] capped by the cruise speed: {self._capped_tuned}")
                if values and values[0].type == ParameterType.PARAMETER_DOUBLE:
                    self.logic.set_tuned(float(values[0].double_value))
                    self._log.info(f"[CruiseSpeed] tuned {self._parameter} = {values[0].double_value} m/s")
                else:
                    self._log.warning(f"[CruiseSpeed] {self._parameter} not found on the controller; speed not set")
            except Exception as exc:  # noqa: BLE001 - never let a parameter read kill the executor
                self._asked = False
                self._log.warning(f"[CruiseSpeed] reading {self._parameter} failed: {exc}")

        self._get.call_async(req).add_done_callback(_done)

    def _apply(self, speed: float) -> bool:
        if not self._set.service_is_ready():
            self._log.warning("[CruiseSpeed] controller set_parameters not ready; speed not set")
            return False
        req = SetParameters.Request()
        wanted = {self._parameter: float(speed), **capped_speeds(self._capped_tuned, speed)}
        req.parameters = [Parameter(name=name,
                                    value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=value))
                          for name, value in wanted.items()]

        def _done(future: Any) -> None:
            try:
                for (name, value), result in zip(wanted.items(), future.result().results):
                    if not result.successful:
                        self._log.warning(f"[CruiseSpeed] controller refused {name}={value}: {result.reason}")
            except Exception as exc:  # noqa: BLE001
                self._log.warning(f"[CruiseSpeed] setting {self._parameter} failed: {exc}")

        self._set.call_async(req).add_done_callback(_done)
        return True
