"""ROS side of cruise_speed.CruiseSpeed: reads the controller's tuned speed once and sets it per NAVIGATE.

The controller parameter (default FollowPath.desired_linear_vel, Regulated Pure Pursuit) is dynamic, so the change takes
effect on the running controller; the costmap speed filter (SPEED zones) still caps it on top. Every call is
asynchronous and must run on the node's executor thread; a failed call is logged and never stops a goal.
"""

from __future__ import annotations

from typing import Any

from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.node import Node

from warotrans_fleet.cruise_speed import CEILING_MPS, CruiseSpeed


class CruiseSpeedRos:
    def __init__(self, node: Node, controller_node: str = "controller_server",
                 parameter: str = "FollowPath.desired_linear_vel", ceiling: float = CEILING_MPS) -> None:
        self._node, self._log, self._parameter = node, node.get_logger(), parameter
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
        req.names = [self._parameter]

        def _done(future: Any) -> None:
            try:
                values = future.result().values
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
        req.parameters = [Parameter(name=self._parameter,
                                    value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(speed)))]

        def _done(future: Any) -> None:
            try:
                result = future.result().results[0]
                if not result.successful:
                    self._log.warning(f"[CruiseSpeed] controller refused {self._parameter}={speed}: {result.reason}")
            except Exception as exc:  # noqa: BLE001
                self._log.warning(f"[CruiseSpeed] setting {self._parameter} failed: {exc}")

        self._set.call_async(req).add_done_callback(_done)
        return True
