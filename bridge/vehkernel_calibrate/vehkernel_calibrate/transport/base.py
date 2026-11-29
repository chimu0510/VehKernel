# SPDX-License-Identifier: GPL-3.0-or-later
"""Abstract MCU transport protocol for vehkernel_calibrate (ADR-0030, spec 0019)."""

from __future__ import annotations

from collections.abc import Callable
from typing import Any, Protocol

TelemetryCallback = Callable[[Any], None]

TELEMETRY_TOPICS = (
    "imu",
    "mag",
    "wheel_encoders",
    "manual_control_input",
    "parameter_status",
    "vehicle_status",
)


class McuTransport(Protocol):
    """Protocol shared by DirectLinkTransport and Ros2BridgeTransport."""

    def connect(self, timeout_s: float = 10.0) -> None: ...

    def close(self) -> None: ...

    def list_params(self) -> dict[str, int | float]: ...

    def get_param(self, name: str) -> int | float: ...

    def set_param(self, name: str, value: int | float) -> None: ...

    def subscribe_telemetry(self, topic: str, callback: TelemetryCallback) -> None: ...

    def poll(self, timeout_s: float = 0.05) -> None: ...

    def wait_flash_saved(self, timeout_s: float = 5.0) -> bool: ...

    def set_mode(self, mode_name: str) -> None: ...

    def arm(self, armed: bool) -> None: ...

    def send_actuator_pulse(self, output_index: int, duty: float, duration_ms: int) -> None: ...

    def send_body_velocity(self, vx: float, yaw_rate: float) -> None: ...
