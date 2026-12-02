# SPDX-License-Identifier: GPL-3.0-or-later
"""Pure-Python elevator ride detector using vertical IMU acceleration and odometry gating."""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum


class ElevatorState(str, Enum):
    """Current elevator ride state."""

    IDLE = "idle"
    RIDING_UP = "riding_up"
    RIDING_DOWN = "riding_down"


class ElevatorEvent(str, Enum):
    """Discrete transition events emitted by ``ElevatorDetector.update``."""

    NONE = "none"
    ENTER_ELEVATOR = "enter_elevator"
    EXIT_ELEVATOR_UP = "exit_elevator_up"
    EXIT_ELEVATOR_DOWN = "exit_elevator_down"


@dataclass(frozen=True)
class ElevatorConfig:
    """Configuration thresholds for ``ElevatorDetector``."""

    max_linear_speed: float = 0.05
    max_angular_speed: float = 0.10
    baseline_tau_s: float = 2.0
    baseline_update_gate: float = 0.15
    lpf_cutoff_hz: float = 1.5
    accel_threshold: float = 0.35
    min_pulse_duration: float = 0.5
    min_decel_duration: float = 0.3
    settle_threshold: float = 0.12
    settle_duration: float = 1.5
    max_ride_duration: float = 45.0
    cooldown_duration: float = 2.0
    max_dt_s: float = 0.5


class ElevatorDetector:
    """Detect vertical elevator rides from IMU Z acceleration and planar odometry speed."""

    def __init__(self, config: ElevatorConfig | None = None) -> None:
        self._config = config if config is not None else ElevatorConfig()
        self._state = ElevatorState.IDLE
        self._baseline: float | None = None
        self._filtered_accel: float = 0.0
        self._prev_timestamp_s: float | None = None

        self._pulse_duration: float = 0.0
        self._pulse_sign: int = 0
        self._ride_start_s: float = 0.0
        self._decel_duration: float = 0.0
        self._decel_seen: bool = False
        self._settle_duration: float = 0.0
        self._cooldown_until_s: float = -math.inf

    @property
    def state(self) -> ElevatorState:
        """Return the current elevator state."""
        return self._state

    @property
    def baseline(self) -> float | None:
        """Return the estimated stationary gravity baseline (m/s^2), or None before initialization."""
        return self._baseline

    @property
    def filtered_accel(self) -> float:
        """Return the low-pass filtered net vertical acceleration (m/s^2)."""
        return self._filtered_accel

    def _reset_pending_ride_markers(self) -> None:
        """Clear intermediate pulse, deceleration, and settle accumulators."""
        self._pulse_duration = 0.0
        self._pulse_sign = 0
        self._decel_duration = 0.0
        self._decel_seen = False
        self._settle_duration = 0.0

    def _reset_to_idle(self, timestamp_s: float) -> None:
        """Transition back to IDLE and arm the post-exit cooldown window."""
        self._state = ElevatorState.IDLE
        self._reset_pending_ride_markers()
        self._cooldown_until_s = timestamp_s + self._config.cooldown_duration

    def _is_stationary(self, linear_speed: float, angular_speed: float) -> bool:
        """Return True when robot planar and yaw speeds are within stationary limits."""
        return (
            abs(linear_speed) <= self._config.max_linear_speed
            and abs(angular_speed) <= self._config.max_angular_speed
        )

    def update(
        self,
        timestamp_s: float,
        accel_z: float,
        linear_speed: float,
        angular_speed: float,
    ) -> ElevatorEvent:
        """Process one IMU sample with current odometry speeds and return any transition event."""
        if not (
            math.isfinite(timestamp_s)
            and math.isfinite(accel_z)
            and math.isfinite(linear_speed)
            and math.isfinite(angular_speed)
        ):
            return ElevatorEvent.NONE

        stationary = self._is_stationary(linear_speed, angular_speed)

        if self._prev_timestamp_s is None:
            self._prev_timestamp_s = timestamp_s
            if stationary and self._baseline is None:
                self._baseline = accel_z
                self._filtered_accel = 0.0
            return ElevatorEvent.NONE

        dt = timestamp_s - self._prev_timestamp_s
        if dt <= 0.0:
            if dt < 0.0:
                self._prev_timestamp_s = timestamp_s
                self._filtered_accel = 0.0
                self._reset_pending_ride_markers()
            return ElevatorEvent.NONE

        self._prev_timestamp_s = timestamp_s

        if self._baseline is None:
            if stationary:
                self._baseline = accel_z
                self._filtered_accel = 0.0
            return ElevatorEvent.NONE

        if dt > self._config.max_dt_s:
            self._filtered_accel = 0.0
            self._reset_pending_ride_markers()
            if (
                self._state != ElevatorState.IDLE
                and (timestamp_s - self._ride_start_s) >= self._config.max_ride_duration
            ):
                self._reset_to_idle(timestamp_s)
            return ElevatorEvent.NONE

        if (
            self._state == ElevatorState.IDLE
            and stationary
            and abs(accel_z - self._baseline) < self._config.baseline_update_gate
        ):
            alpha_b = dt / (self._config.baseline_tau_s + dt)
            self._baseline += alpha_b * (accel_z - self._baseline)

        a_net = accel_z - self._baseline
        rc = 1.0 / (2.0 * math.pi * self._config.lpf_cutoff_hz)
        alpha_f = dt / (rc + dt)
        self._filtered_accel += alpha_f * (a_net - self._filtered_accel)
        a_filt = self._filtered_accel

        if self._state == ElevatorState.IDLE:
            return self._update_idle(timestamp_s, dt, a_filt, stationary)

        return self._update_riding(timestamp_s, dt, a_filt)

    def _update_idle(
        self,
        timestamp_s: float,
        dt: float,
        a_filt: float,
        stationary: bool,
    ) -> ElevatorEvent:
        """Handle IDLE state: gate on cooldown/stationarity and detect sustained start pulse."""
        if timestamp_s < self._cooldown_until_s or not stationary:
            self._pulse_duration = 0.0
            self._pulse_sign = 0
            return ElevatorEvent.NONE

        if abs(a_filt) >= self._config.accel_threshold:
            sign = 1 if a_filt > 0.0 else -1
            if sign == self._pulse_sign:
                self._pulse_duration += dt
            else:
                self._pulse_sign = sign
                self._pulse_duration = dt

            if self._pulse_duration >= self._config.min_pulse_duration:
                self._state = ElevatorState.RIDING_UP if sign > 0 else ElevatorState.RIDING_DOWN
                self._ride_start_s = timestamp_s
                self._reset_pending_ride_markers()
                return ElevatorEvent.ENTER_ELEVATOR
        else:
            self._pulse_duration = 0.0
            self._pulse_sign = 0

        return ElevatorEvent.NONE

    def _update_riding(self, timestamp_s: float, dt: float, a_filt: float) -> ElevatorEvent:
        """Handle RIDING_UP / RIDING_DOWN: detect deceleration pulse followed by quiet settle."""
        if (timestamp_s - self._ride_start_s) >= self._config.max_ride_duration:
            self._reset_to_idle(timestamp_s)
            return ElevatorEvent.NONE

        ride_sign = 1 if self._state == ElevatorState.RIDING_UP else -1

        if not self._decel_seen:
            if ride_sign * a_filt <= -self._config.accel_threshold:
                self._decel_duration += dt
                if self._decel_duration >= self._config.min_decel_duration:
                    self._decel_seen = True
                    self._settle_duration = 0.0
            else:
                self._decel_duration = 0.0
            return ElevatorEvent.NONE

        if abs(a_filt) < self._config.settle_threshold:
            self._settle_duration += dt
            if self._settle_duration >= self._config.settle_duration:
                exit_event = (
                    ElevatorEvent.EXIT_ELEVATOR_UP
                    if self._state == ElevatorState.RIDING_UP
                    else ElevatorEvent.EXIT_ELEVATOR_DOWN
                )
                self._reset_to_idle(timestamp_s)
                return exit_event
        else:
            self._settle_duration = 0.0

        return ElevatorEvent.NONE
