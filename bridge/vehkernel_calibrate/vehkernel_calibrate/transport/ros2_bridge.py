# SPDX-License-Identifier: GPL-3.0-or-later
"""ROS2 Bridge transport talking to vehkernel_bridge services and topics."""

from __future__ import annotations

import os
import time
from typing import Any

import rclpy
from geometry_msgs.msg import TwistStamped
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, ListParameters, SetParameters
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState, MagneticField
from std_srvs.srv import SetBool
from vehkernel_msgs.msg import ManualControlInput, ParameterStatus, VehicleStatus
from vehkernel_msgs.srv import ActuatorPulse, SetMode

from .base import TELEMETRY_TOPICS, TelemetryCallback


class Ros2BridgeTransport:
    """McuTransport backed by vehkernel_bridge's ROS2 services and topics."""

    def __init__(self, node_name: str | None = None, bridge_prefix: str = "/bridge"):
        self._node_name = node_name or f"vk_calibrate_transport_{os.getpid()}"
        self._bridge_prefix = bridge_prefix.rstrip("/")
        self._owns_rclpy = False
        self._node: Any = None
        self._executor: SingleThreadedExecutor | None = None
        self._list_client: Any = None
        self._get_client: Any = None
        self._set_client: Any = None
        self._mode_client: Any = None
        self._arm_client: Any = None
        self._pulse_client: Any = None
        self._cmd_vel_pub: Any = None
        self._param_types: dict[str, int] = {}
        self._callbacks: dict[str, list[TelemetryCallback]] = {t: [] for t in TELEMETRY_TOPICS}
        self._param_status_seq = 0
        self._dirty_seq: int | None = None
        self._last_param_status: ParameterStatus | None = None

    def connect(self, timeout_s: float = 10.0) -> None:
        if not rclpy.ok():
            rclpy.init()
            self._owns_rclpy = True

        self._node = rclpy.create_node(self._node_name)
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)

        self._list_client = self._node.create_client(ListParameters, f"{self._bridge_prefix}/list_parameters")
        self._get_client = self._node.create_client(GetParameters, f"{self._bridge_prefix}/get_parameters")
        self._set_client = self._node.create_client(SetParameters, f"{self._bridge_prefix}/set_parameters")
        self._mode_client = self._node.create_client(SetMode, "/vehkernel/set_mode")
        self._arm_client = self._node.create_client(SetBool, "/vehkernel/arm")
        self._pulse_client = self._node.create_client(ActuatorPulse, "/vehkernel/actuator_pulse")
        self._cmd_vel_pub = self._node.create_publisher(TwistStamped, "/cmd_vel", 10)

        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._node.create_subscription(
            Imu, "/imu/data", lambda m: self._dispatch("imu", m), qos_profile_sensor_data
        )
        self._node.create_subscription(
            MagneticField, "/vehkernel/mag", lambda m: self._dispatch("mag", m), qos_profile_sensor_data
        )
        self._node.create_subscription(
            JointState,
            "/vehkernel/wheel_encoders",
            lambda m: self._dispatch("wheel_encoders", m),
            qos_profile_sensor_data,
        )
        self._node.create_subscription(
            ManualControlInput,
            "/vehkernel/manual_control_input",
            lambda m: self._dispatch("manual_control_input", m),
            qos_profile_sensor_data,
        )
        self._node.create_subscription(
            ParameterStatus,
            "/vehkernel/parameter_status",
            self._on_param_status,
            reliable,
        )
        self._node.create_subscription(
            VehicleStatus,
            "/vehkernel/vehicle_status",
            lambda m: self._dispatch("vehicle_status", m),
            reliable,
        )

        if not self._list_client.wait_for_service(timeout_sec=timeout_s):
            self.close()
            raise TimeoutError(f"{self._bridge_prefix}/list_parameters not available after {timeout_s} s")

        # Wait until Bridge completes its MCU Link handshake and declares MCU parameters.
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            self._executor.spin_once(timeout_sec=0.05)
            if self._last_param_status is not None:
                listed = self._call(self._list_client, ListParameters.Request(), timeout_s=2.0)
                if "SENS_BOARD_ROT" in listed.result.names or "CAL_GYR_FP" in listed.result.names:
                    return
        self.close()
        raise TimeoutError(f"Bridge MCU handshake did not complete after {timeout_s} s")

    def close(self) -> None:
        if self._executor is not None and self._node is not None:
            self._executor.remove_node(self._node)
        if self._node is not None:
            self._node.destroy_node()
            self._node = None
        self._executor = None
        if self._owns_rclpy and rclpy.ok():
            rclpy.shutdown()
            self._owns_rclpy = False

    def _on_param_status(self, msg: ParameterStatus) -> None:
        self._param_status_seq += 1
        self._last_param_status = msg
        self._dispatch("parameter_status", msg)

    def _dispatch(self, topic: str, msg: Any) -> None:
        for cb in self._callbacks[topic]:
            cb(msg)

    def subscribe_telemetry(self, topic: str, callback: TelemetryCallback) -> None:
        if topic not in self._callbacks:
            raise ValueError(f"Unsupported telemetry topic: {topic}")
        self._callbacks[topic].append(callback)

    def subscribe_topic(self, topic_name: str, msg_type: Any, callback: TelemetryCallback) -> Any:
        """Subscribes to an arbitrary ROS2 topic on the transport's node."""
        if self._node is None:
            raise RuntimeError("Ros2BridgeTransport is not connected")
        return self._node.create_subscription(msg_type, topic_name, callback, qos_profile_sensor_data)

    def poll(self, timeout_s: float = 0.05) -> None:
        if self._executor is None:
            raise RuntimeError("Ros2BridgeTransport is not connected")
        self._executor.spin_once(timeout_sec=timeout_s)

    def _call(self, client: Any, request: Any, timeout_s: float = 5.0) -> Any:
        if self._executor is None:
            raise RuntimeError("Ros2BridgeTransport is not connected")
        if not client.wait_for_service(timeout_sec=timeout_s):
            raise TimeoutError(f"Service {client.srv_name} not available")
        future = client.call_async(request)
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            self._executor.spin_once(timeout_sec=0.02)
            if future.done():
                return future.result()
        raise TimeoutError(f"Service {client.srv_name} timed out after {timeout_s} s")

    @staticmethod
    def _decode_param_value(pv: ParameterValue) -> int | float:
        if pv.type == ParameterType.PARAMETER_INTEGER:
            return int(pv.integer_value)
        if pv.type == ParameterType.PARAMETER_DOUBLE:
            return float(pv.double_value)
        raise TypeError(f"Unsupported ROS2 parameter type: {pv.type}")

    def list_params(self) -> dict[str, int | float]:
        listed = self._call(self._list_client, ListParameters.Request())
        names = [n for n in listed.result.names if not n.startswith("qos_overrides.")]
        if not names:
            return {}
        req = GetParameters.Request()
        req.names = names
        got = self._call(self._get_client, req)
        result: dict[str, int | float] = {}
        for name, pv in zip(names, got.values):
            if pv.type in (ParameterType.PARAMETER_INTEGER, ParameterType.PARAMETER_DOUBLE):
                self._param_types[name] = pv.type
                result[name] = self._decode_param_value(pv)
        return result

    def get_param(self, name: str) -> int | float:
        req = GetParameters.Request()
        req.names = [name]
        got = self._call(self._get_client, req)
        if not got.values or got.values[0].type == ParameterType.PARAMETER_NOT_SET:
            raise KeyError(f"Parameter '{name}' not found on Bridge")
        pv = got.values[0]
        self._param_types[name] = pv.type
        return self._decode_param_value(pv)

    def set_param(self, name: str, value: int | float) -> None:
        if name not in self._param_types:
            self.get_param(name)
        ptype = self._param_types[name]
        pv = ParameterValue(type=ptype)
        if ptype == ParameterType.PARAMETER_INTEGER:
            pv.integer_value = int(value)
        elif ptype == ParameterType.PARAMETER_DOUBLE:
            pv.double_value = float(value)
        else:
            raise TypeError(f"Unsupported ROS2 parameter type {ptype} for '{name}'")

        req = SetParameters.Request()
        req.parameters = [Parameter(name=name, value=pv)]
        resp = self._call(self._set_client, req)
        if not resp.results or not resp.results[0].successful:
            reason = resp.results[0].reason if resp.results else "no result"
            raise ValueError(f"Bridge rejected '{name}={value}': {reason}")
        self._dirty_seq = self._param_status_seq

    def wait_flash_saved(self, timeout_s: float = 5.0) -> bool:
        target_seq = self._dirty_seq if self._dirty_seq is not None else 0
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if (
                self._param_status_seq > target_seq
                and self._last_param_status is not None
                and not self._last_param_status.failed
                and self._last_param_status.unsaved == 0
            ):
                self._dirty_seq = None
                return True
            self.poll(min(0.05, max(0.005, deadline - time.monotonic())))
        return False

    def set_mode(self, mode_name: str) -> None:
        req = SetMode.Request(mode_name=str(mode_name))
        resp = self._call(self._mode_client, req, timeout_s=5.0)
        if not resp.accepted:
            raise RuntimeError(f"Mode '{mode_name}' refused: {resp.reason}")

    def arm(self, armed: bool) -> None:
        req = SetBool.Request(data=bool(armed))
        resp = self._call(self._arm_client, req, timeout_s=5.0)
        if not resp.success:
            raise RuntimeError(f"Arm({armed}) refused: {resp.message}")

    def send_actuator_pulse(self, output_index: int, duty: float, duration_ms: int) -> None:
        req = ActuatorPulse.Request(
            output_index=int(output_index),
            duty=float(duty),
            duration_ms=int(duration_ms),
        )
        resp = self._call(self._pulse_client, req, timeout_s=5.0)
        if not resp.accepted:
            raise RuntimeError(f"ActuatorPulse refused: {resp.message}")

    def send_body_velocity(self, vx: float, yaw_rate: float) -> None:
        if self._node is None or self._cmd_vel_pub is None:
            raise RuntimeError("Ros2BridgeTransport is not connected")
        msg = TwistStamped()
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.twist.linear.x = float(vx)
        msg.twist.angular.z = -float(yaw_rate)
        self._cmd_vel_pub.publish(msg)
