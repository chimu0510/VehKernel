# SPDX-License-Identifier: GPL-3.0-or-later
"""Unit tests for the pure-Python elevator ride detector."""

from __future__ import annotations

import math
import random
import sys
from pathlib import Path

import pytest

_PKG_ROOT = Path(__file__).resolve().parent.parent
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from vehkernel_bringup.elevator_detector import (  # noqa: E402
    ElevatorConfig,
    ElevatorDetector,
    ElevatorEvent,
    ElevatorState,
)


def _feed_segment(
    detector: ElevatorDetector,
    start_t: float,
    duration_s: float,
    dt: float,
    accel_fn,
    linear_speed: float = 0.0,
    angular_speed: float = 0.0,
) -> tuple[float, list[ElevatorEvent]]:
    """Feed samples for ``duration_s`` at ``dt`` step and return (next_t, non-NONE events)."""
    steps = int(round(duration_s / dt))
    events: list[ElevatorEvent] = []
    t = start_t
    for i in range(steps):
        ev = detector.update(t, accel_fn(i, t), linear_speed, angular_speed)
        if ev != ElevatorEvent.NONE:
            events.append(ev)
        t += dt
    return t, events


def test_stationary_noise_60s_zero_false_triggers() -> None:
    """Live-robot-like 200 Hz stationary noise (9.7321 +/- 0.0178 m/s^2) never triggers."""
    rng = random.Random(42)
    detector = ElevatorDetector()
    dt = 1.0 / 200.0
    _, events = _feed_segment(
        detector,
        start_t=0.0,
        duration_s=60.0,
        dt=dt,
        accel_fn=lambda _i, _t: rng.gauss(9.7321, 0.0178),
    )
    assert events == []
    assert detector.state == ElevatorState.IDLE
    assert detector.baseline is not None
    assert detector.baseline == pytest.approx(9.7321, abs=0.02)


@pytest.mark.parametrize("gravity", [9.73, 9.81, 9.90])
def test_static_gravity_offset_adaptation(gravity: float) -> None:
    """Detector adapts to different static gravity biases without false triggers."""
    rng = random.Random(123)
    detector = ElevatorDetector()
    dt = 0.01
    _, events = _feed_segment(
        detector,
        start_t=0.0,
        duration_s=10.0,
        dt=dt,
        accel_fn=lambda _i, _t: gravity + rng.gauss(0.0, 0.015),
    )
    assert events == []
    assert detector.state == ElevatorState.IDLE
    assert detector.baseline == pytest.approx(gravity, abs=0.02)


def test_driving_over_bumps_rejected() -> None:
    """Large vertical bumps while driving (or rotating) are rejected while IDLE."""
    detector = ElevatorDetector()
    dt = 0.01
    # Initialize stationary baseline first.
    t, events = _feed_segment(detector, 0.0, 1.0, dt, lambda _i, _t: 9.73)
    assert events == []

    # Drive at 0.4 m/s over a strong 1.2 m/s^2 bump for 1.0 s -> rejected.
    t, events = _feed_segment(
        detector,
        t,
        1.0,
        dt,
        lambda _i, _t: 9.73 + 1.2,
        linear_speed=0.4,
    )
    assert events == []
    assert detector.state == ElevatorState.IDLE

    # Rotate in place above max_angular_speed over a bump -> rejected.
    t, events = _feed_segment(
        detector,
        t,
        1.0,
        dt,
        lambda _i, _t: 9.73 - 1.2,
        linear_speed=0.0,
        angular_speed=0.25,
    )
    assert events == []
    assert detector.state == ElevatorState.IDLE


def test_moving_mid_pulse_resets_pending_start() -> None:
    """If the robot starts moving mid-pulse before min_pulse_duration, pending start resets."""
    detector = ElevatorDetector()
    dt = 0.01
    t, _ = _feed_segment(detector, 0.0, 1.0, dt, lambda _i, _t: 9.73)

    # 0.35 s stationary pulse (below 0.5 s min_pulse_duration).
    t, events = _feed_segment(detector, t, 0.35, dt, lambda _i, _t: 9.73 + 0.9, linear_speed=0.0)
    assert events == []

    # Robot starts moving for 0.1 s -> resets pending pulse.
    t, events = _feed_segment(detector, t, 0.10, dt, lambda _i, _t: 9.73 + 0.9, linear_speed=0.2)
    assert events == []

    # Another 0.35 s stationary pulse should still not trigger because accumulator was reset.
    t, events = _feed_segment(detector, t, 0.35, dt, lambda _i, _t: 9.73 + 0.9, linear_speed=0.0)
    assert events == []
    assert detector.state == ElevatorState.IDLE


def test_elevator_ride_down_3f_to_1f() -> None:
    """3F->1F ride: negative start pulse, cruise, positive stop pulse, quiet settle."""
    rng = random.Random(7)
    detector = ElevatorDetector()
    dt = 0.005
    gravity = 9.7321

    # Stationary waiting outside/inside elevator.
    t, events = _feed_segment(detector, 0.0, 2.0, dt, lambda _i, _t: rng.gauss(gravity, 0.015))
    assert events == []

    # Negative acceleration pulse (-0.85 m/s^2 for 0.9 s).
    t, events = _feed_segment(detector, t, 0.9, dt, lambda _i, _t: gravity - 0.85 + rng.gauss(0.0, 0.015))
    assert events == [ElevatorEvent.ENTER_ELEVATOR]
    assert detector.state == ElevatorState.RIDING_DOWN

    # Constant-velocity cruise for 4.0 s.
    t, events = _feed_segment(detector, t, 4.0, dt, lambda _i, _t: rng.gauss(gravity, 0.015))
    assert events == []
    assert detector.state == ElevatorState.RIDING_DOWN

    # Positive deceleration pulse (+0.85 m/s^2 for 0.8 s).
    t, events = _feed_segment(detector, t, 0.8, dt, lambda _i, _t: gravity + 0.85 + rng.gauss(0.0, 0.015))
    assert events == []
    assert detector.state == ElevatorState.RIDING_DOWN

    # Quiet settle for 2.0 s -> EXIT_ELEVATOR_DOWN.
    t, events = _feed_segment(detector, t, 2.0, dt, lambda _i, _t: rng.gauss(gravity, 0.015))
    assert events == [ElevatorEvent.EXIT_ELEVATOR_DOWN]
    assert detector.state == ElevatorState.IDLE


def test_elevator_ride_up_1f_to_3f() -> None:
    """1F->3F ride: positive start pulse, cruise, negative stop pulse, quiet settle."""
    rng = random.Random(99)
    detector = ElevatorDetector()
    dt = 0.005
    gravity = 9.7321

    t, events = _feed_segment(detector, 0.0, 2.0, dt, lambda _i, _t: rng.gauss(gravity, 0.015))
    assert events == []

    t, events = _feed_segment(detector, t, 0.9, dt, lambda _i, _t: gravity + 0.85 + rng.gauss(0.0, 0.015))
    assert events == [ElevatorEvent.ENTER_ELEVATOR]
    assert detector.state == ElevatorState.RIDING_UP

    t, events = _feed_segment(detector, t, 4.0, dt, lambda _i, _t: rng.gauss(gravity, 0.015))
    assert events == []
    assert detector.state == ElevatorState.RIDING_UP

    t, events = _feed_segment(detector, t, 0.8, dt, lambda _i, _t: gravity - 0.85 + rng.gauss(0.0, 0.015))
    assert events == []
    assert detector.state == ElevatorState.RIDING_UP

    t, events = _feed_segment(detector, t, 2.0, dt, lambda _i, _t: rng.gauss(gravity, 0.015))
    assert events == [ElevatorEvent.EXIT_ELEVATOR_UP]
    assert detector.state == ElevatorState.IDLE


def test_safety_timeout_returns_to_idle() -> None:
    """Exceeding max_ride_duration without exit resets state to IDLE cleanly."""
    config = ElevatorConfig(max_ride_duration=10.0)
    detector = ElevatorDetector(config=config)
    dt = 0.01
    gravity = 9.73

    t, _ = _feed_segment(detector, 0.0, 1.0, dt, lambda _i, _t: gravity)
    t, events = _feed_segment(detector, t, 1.0, dt, lambda _i, _t: gravity + 0.8)
    assert events == [ElevatorEvent.ENTER_ELEVATOR]
    assert detector.state == ElevatorState.RIDING_UP

    # Cruise past max_ride_duration with no deceleration pulse.
    t, events = _feed_segment(detector, t, 11.0, dt, lambda _i, _t: gravity)
    assert events == []
    assert detector.state == ElevatorState.IDLE


def test_cooldown_prevents_double_trigger() -> None:
    """Cooldown window after exit ignores immediate pulses, then allows subsequent rides."""
    config = ElevatorConfig(cooldown_duration=2.0)
    detector = ElevatorDetector(config=config)
    dt = 0.01
    gravity = 9.73

    # Complete one upward ride.
    t, _ = _feed_segment(detector, 0.0, 1.0, dt, lambda _i, _t: gravity)
    t, events = _feed_segment(detector, t, 0.9, dt, lambda _i, _t: gravity + 0.8)
    assert events == [ElevatorEvent.ENTER_ELEVATOR]
    t, _ = _feed_segment(detector, t, 1.0, dt, lambda _i, _t: gravity)
    t, _ = _feed_segment(detector, t, 0.8, dt, lambda _i, _t: gravity - 0.8)
    t, events = _feed_segment(detector, t, 2.0, dt, lambda _i, _t: gravity)
    assert events == [ElevatorEvent.EXIT_ELEVATOR_UP]
    assert detector.state == ElevatorState.IDLE

    # Immediate pulse during 2.0 s cooldown must be ignored.
    t, events = _feed_segment(detector, t, 1.0, dt, lambda _i, _t: gravity + 0.9)
    assert events == []
    assert detector.state == ElevatorState.IDLE

    # Let cooldown finish and settle filter, then a new ride triggers normally.
    t, events = _feed_segment(detector, t, 2.0, dt, lambda _i, _t: gravity)
    assert events == []
    t, events = _feed_segment(detector, t, 0.9, dt, lambda _i, _t: gravity - 0.85)
    assert events == [ElevatorEvent.ENTER_ELEVATOR]
    assert detector.state == ElevatorState.RIDING_DOWN


def test_timestamp_discontinuity_and_non_finite_handling() -> None:
    """Duplicate, backward, large-gap timestamps and non-finite inputs do not corrupt state."""
    detector = ElevatorDetector()
    dt = 0.01
    gravity = 9.73

    t, _ = _feed_segment(detector, 0.0, 1.0, dt, lambda _i, _t: gravity)

    # Non-finite values are ignored safely.
    assert detector.update(t, math.nan, 0.0, 0.0) == ElevatorEvent.NONE
    assert detector.update(t, gravity, math.inf, 0.0) == ElevatorEvent.NONE
    assert detector.update(math.nan, gravity, 0.0, 0.0) == ElevatorEvent.NONE

    # Duplicate and backward timestamps are ignored safely.
    assert detector.update(t - dt, gravity + 1.5, 0.0, 0.0) == ElevatorEvent.NONE
    assert detector.update(t - 0.5, gravity + 1.5, 0.0, 0.0) == ElevatorEvent.NONE
    assert detector.state == ElevatorState.IDLE

    # Large timestamp gap (> max_dt_s=0.5) resets filter and does not false-trigger.
    assert detector.update(t + 5.0, gravity + 1.5, 0.0, 0.0) == ElevatorEvent.NONE
    assert detector.filtered_accel == 0.0
    assert detector.state == ElevatorState.IDLE

    # Resuming normal cadence at the new timestamp works cleanly.
    _, events = _feed_segment(detector, t + 5.01, 1.0, dt, lambda _i, _t: gravity)
    assert events == []
    assert detector.state == ElevatorState.IDLE
