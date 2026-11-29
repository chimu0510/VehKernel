# SPDX-License-Identifier: GPL-3.0-or-later
"""Direct Link transport over vklink (UDP or serial, zero ROS2 dependencies)."""

from __future__ import annotations

import os
import sys
import time
from pathlib import Path
from typing import Any

from .base import TELEMETRY_TOPICS, TelemetryCallback


def _ensure_vklink_on_path() -> None:
    try:
        import vklink  # noqa: F401
        return
    except ImportError:
        pass
    env_path = os.environ.get("VK_TOOLS_LINK")
    if env_path and Path(env_path).is_dir():
        sys.path.insert(0, env_path)
        return
    # Walk up from this file to find tools/link
    for parent in Path(__file__).resolve().parents:
        candidate = parent / "tools" / "link"
        if (candidate / "vklink").is_dir():
            sys.path.insert(0, str(candidate))
            return


def _resolve_msg_dir(msg_dir: str | Path | None) -> Path:
    if msg_dir is not None:
        return Path(msg_dir)
    env_dir = os.environ.get("VK_MSG_PYTHON_DIR")
    if env_dir:
        return Path(env_dir)
    for parent in Path(__file__).resolve().parents:
        build_dir = parent / "build"
        if build_dir.is_dir():
            for vkmsg in sorted(build_dir.glob("*/generated/schema/python/vkmsg.py")):
                return vkmsg.parent
    raise FileNotFoundError(
        "Could not locate generated vkmsg.py; pass msg_dir or set VK_MSG_PYTHON_DIR"
    )


_LINK_TO_CANONICAL_TOPIC = {
    "imu_sample": "imu",
    "magnetometer_sample": "mag",
    "wheel_encoders": "wheel_encoders",
    "manual_control_input": "manual_control_input",
    "parameter_status": "parameter_status",
    "vehicle_status": "vehicle_status",
}


class DirectLinkTransport:
    """McuTransport backed by tools/link/vklink over UDP or serial."""

    def __init__(
        self,
        *,
        udp_host: str = "127.0.0.1",
        udp_port: int = 14550,
        serial_port: str | None = None,
        serial_baud: int = 921600,
        msg_dir: str | Path | None = None,
    ):
        self._udp_host = udp_host
        self._udp_port = udp_port
        self._serial_port = serial_port
        self._serial_baud = serial_baud
        self._msg_dir = msg_dir

        self._connection: Any = None
        self._monitor: Any = None
        self._param_types: dict[str, Any] = {}
        self._callbacks: dict[str, list[TelemetryCallback]] = {t: [] for t in TELEMETRY_TOPICS}
        self._param_status_seq = 0
        self._dirty_seq: int | None = None
        self._last_param_status: Any = None
        self._pulse_seq = 0

    def connect(self, timeout_s: float = 10.0) -> None:
        _ensure_vklink_on_path()
        from vklink.monitor import (  # noqa: PLC0415
            LinkMonitor,
            SerialConnection,
            UdpConnection,
            load_messages,
        )

        messages = load_messages(_resolve_msg_dir(self._msg_dir))
        if self._serial_port is not None:
            self._connection = SerialConnection(self._serial_port, self._serial_baud)
        else:
            self._connection = UdpConnection(self._udp_host, self._udp_port)

        self._monitor = LinkMonitor(self._connection, messages)
        self._monitor.listeners.append(self._on_link_message)
        if not self._monitor.handshake(timeout_s):
            self.close()
            raise TimeoutError(f"vklink handshake timed out after {timeout_s} s")

    def close(self) -> None:
        if self._connection is not None:
            self._connection.close()
            self._connection = None
        self._monitor = None

    def _on_link_message(self, topic_name: str, _instance: int, message: Any) -> None:
        canonical = _LINK_TO_CANONICAL_TOPIC.get(topic_name)
        if canonical is None:
            return
        if canonical == "parameter_status":
            self._param_status_seq += 1
            self._last_param_status = message
        for cb in self._callbacks[canonical]:
            cb(message)

    def subscribe_telemetry(self, topic: str, callback: TelemetryCallback) -> None:
        if topic not in self._callbacks:
            raise ValueError(f"Unsupported telemetry topic: {topic}")
        self._callbacks[topic].append(callback)

    def poll(self, timeout_s: float = 0.05) -> None:
        if self._monitor is None:
            raise RuntimeError("DirectLinkTransport is not connected")
        self._monitor.poll(timeout_s)

    def list_params(self) -> dict[str, int | float]:
        if self._monitor is None:
            raise RuntimeError("DirectLinkTransport is not connected")
        params = self._monitor.list_params(timeout_s=5.0)
        if params is None:
            raise TimeoutError("Timed out listing MCU parameters over vklink")
        result: dict[str, int | float] = {}
        for p in params:
            self._param_types[p.name] = p.type
            result[p.name] = p.value
        return result

    def get_param(self, name: str) -> int | float:
        if self._monitor is None:
            raise RuntimeError("DirectLinkTransport is not connected")
        from vklink.session import ParamReject  # noqa: PLC0415

        reply = self._monitor.get_param(name, timeout_s=3.0)
        if reply is None:
            raise TimeoutError(f"Timed out getting parameter '{name}'")
        if isinstance(reply, ParamReject):
            raise KeyError(f"Parameter '{name}' rejected: {reply.reason_text}")
        self._param_types[reply.name] = reply.type
        return reply.value

    def set_param(self, name: str, value: int | float) -> None:
        if self._monitor is None:
            raise RuntimeError("DirectLinkTransport is not connected")
        from vklink.session import ParamReject, ParamType  # noqa: PLC0415

        if name not in self._param_types:
            self.get_param(name)
        ptype = self._param_types[name]
        cast_val: int | float = int(value) if ptype == ParamType.INT32 else float(value)
        reply = self._monitor.set_param(name, ptype, cast_val, timeout_s=3.0)
        if reply is None:
            raise TimeoutError(f"Timed out setting parameter '{name}'")
        if isinstance(reply, ParamReject):
            raise ValueError(f"MCU rejected '{name}={value}': {reply.reason_text}")
        self._dirty_seq = self._param_status_seq

    def wait_flash_saved(self, timeout_s: float = 5.0) -> bool:
        if self._monitor is None:
            raise RuntimeError("DirectLinkTransport is not connected")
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
        if self._monitor is None:
            raise RuntimeError("DirectLinkTransport is not connected")
        from vklink.enums import Mode  # noqa: PLC0415

        key = mode_name.strip().upper()
        if key not in Mode.__members__:
            raise ValueError(f"Unknown mode '{mode_name}'")
        reply = self._monitor.request_mode(int(Mode[key]), 3.0)
        if reply is None:
            raise TimeoutError(f"Timed out requesting mode '{mode_name}'")
        if reply.refused:
            raise RuntimeError(f"Mode '{mode_name}' refused: {reply.reason_text}")

    def arm(self, armed: bool) -> None:
        if self._monitor is None:
            raise RuntimeError("DirectLinkTransport is not connected")
        reply = self._monitor.request_arming(bool(armed), 3.0)
        if reply is None:
            raise TimeoutError(f"Timed out requesting arm={armed}")
        if reply.refused:
            raise RuntimeError(f"Arm({armed}) refused: {reply.reason_text}")

    def send_actuator_pulse(self, output_index: int, duty: float, duration_ms: int) -> None:
        if self._monitor is None:
            raise RuntimeError("DirectLinkTransport is not connected")
        self._pulse_seq = (self._pulse_seq % 65535) + 1
        pulse_cls = self._monitor.messages.BY_NAME["actuator_pulse"]
        self._monitor.send_topic(
            "actuator_pulse",
            pulse_cls(
                output_index=int(output_index),
                duty=float(duty),
                duration_ms=int(duration_ms),
                sequence=self._pulse_seq,
            ),
        )

    def send_body_velocity(self, vx: float, yaw_rate: float) -> None:
        if self._monitor is None:
            raise RuntimeError("DirectLinkTransport is not connected")
        sp_cls = self._monitor.messages.BY_NAME["body_velocity_setpoint"]
        self._monitor.send_topic(
            "body_velocity_setpoint",
            sp_cls(vx=float(vx), vy=0.0, yaw_rate=float(yaw_rate)),
        )
