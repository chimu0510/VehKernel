# SPDX-License-Identifier: GPL-3.0-or-later
"""Pure-Python remote-control stick calibration solver (ADR-0030, spec 0019).

Standard library only (zero ROS2 or numpy imports).
Produces RC{1..4}_{MIN,TRIM,MAX,REV}, RC_MAP_VX, and RC_MAP_YAW matching
modules/remote_control/input/params.toml.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

Sticks4 = tuple[float, float, float, float]

DEFAULT_MIN_CENTRE_SAMPLES = 5
DEFAULT_MAX_CENTRE_STD = 0.05
DEFAULT_MIN_SWEEP_SPAN = 0.5
DEFAULT_MIN_DEFLECTION = 0.25


class RcCalibrationError(ValueError):
    """Raised when RC stick samples fail validation or calibration gates."""

    def __init__(self, code: str, message: str) -> None:
        self.code = code
        super().__init__(message)


@dataclass(frozen=True)
class RcFitResult:
    """Validated calibration result for all 4 RC stick axes and mappings."""

    mins: Sticks4
    trims: Sticks4
    maxs: Sticks4
    revs: tuple[int, int, int, int]
    map_vx: int
    map_yaw: int

    def to_params(self) -> dict[str, int | float]:
        """Returns MCU RC* parameter dictionary."""
        params: dict[str, int | float] = {}
        for idx in range(4):
            axis_num = idx + 1
            params[f"RC{axis_num}_MIN"] = self.mins[idx]
            params[f"RC{axis_num}_TRIM"] = self.trims[idx]
            params[f"RC{axis_num}_MAX"] = self.maxs[idx]
            params[f"RC{axis_num}_REV"] = self.revs[idx]
        params["RC_MAP_VX"] = self.map_vx
        params["RC_MAP_YAW"] = self.map_yaw
        return params


def _clamp_stick(value: float) -> float:
    return max(-1.0, min(1.0, float(value)))


def solve_rc_centre(
    samples: Sequence[Sticks4],
    *,
    min_samples: int = DEFAULT_MIN_CENTRE_SAMPLES,
    max_std: float = DEFAULT_MAX_CENTRE_STD,
) -> Sticks4:
    """Stage 1: computes RC{1..4}_TRIM from centered stick samples and checks stillness."""
    if len(samples) < min_samples:
        raise RcCalibrationError(
            "insufficient_centre_samples",
            f"Need at least {min_samples} centre samples, got {len(samples)}",
        )

    n = len(samples)
    means: list[float] = []
    for axis in range(4):
        vals = [float(s[axis]) for s in samples]
        mean = sum(vals) / n
        var = sum((v - mean) ** 2 for v in vals) / n
        std = math.sqrt(var)
        if std > max_std:
            raise RcCalibrationError(
                "sticks_not_still",
                f"Axis {axis + 1} is not still during centre check (std={std:.4f} > {max_std:.4f})",
            )
        means.append(_clamp_stick(mean))

    return (means[0], means[1], means[2], means[3])


def solve_rc_sweep(
    samples: Sequence[Sticks4],
    trims: Sticks4,
    *,
    min_span: float = DEFAULT_MIN_SWEEP_SPAN,
) -> tuple[Sticks4, Sticks4]:
    """Stage 2: tracks full min/max travel across all 4 axes and checks travel span."""
    if not samples:
        raise RcCalibrationError("insufficient_sweep_samples", "No sweep samples recorded")

    mins = [trims[i] for i in range(4)]
    maxs = [trims[i] for i in range(4)]

    for s in samples:
        for axis in range(4):
            v = _clamp_stick(s[axis])
            if v < mins[axis]:
                mins[axis] = v
            if v > maxs[axis]:
                maxs[axis] = v

    for axis in range(4):
        span = maxs[axis] - mins[axis]
        if span < min_span:
            raise RcCalibrationError(
                "insufficient_stick_travel",
                f"Axis {axis + 1} travel span {span:.3f} is below minimum {min_span:.3f}; "
                "ensure all 4 axes are swept end-to-end",
            )

    return (
        (mins[0], mins[1], mins[2], mins[3]),
        (maxs[0], maxs[1], maxs[2], maxs[3]),
    )


def _detect_dominant_axis(
    samples: Sequence[Sticks4],
    trims: Sticks4,
    *,
    motion_label: str,
    min_deflection: float,
) -> tuple[int, int]:
    """Detects dominant 1-based axis index and polarity (0=NORMAL, 1=REVERSED)."""
    if not samples:
        raise RcCalibrationError(
            "insufficient_mapping_samples",
            f"No samples recorded for '{motion_label}' stick motion",
        )

    n = len(samples)
    best_axis = -1
    best_signed_delta = 0.0
    best_abs_delta = 0.0

    for axis in range(4):
        mean_delta = sum(float(s[axis]) - trims[axis] for s in samples) / n
        abs_d = abs(mean_delta)
        if abs_d > best_abs_delta:
            best_abs_delta = abs_d
            best_signed_delta = mean_delta
            best_axis = axis

    if best_abs_delta < min_deflection or best_axis < 0:
        raise RcCalibrationError(
            "deflection_too_small",
            f"Deflection {best_abs_delta:.3f} for '{motion_label}' is below minimum {min_deflection:.3f}",
        )

    rev = 0 if best_signed_delta >= 0.0 else 1
    return best_axis + 1, rev


def solve_rc_mapping(
    forward_samples: Sequence[Sticks4],
    right_samples: Sequence[Sticks4],
    trims: Sticks4,
    *,
    min_deflection: float = DEFAULT_MIN_DEFLECTION,
) -> tuple[int, int, tuple[int, int, int, int]]:
    """Stage 3: detects RC_MAP_VX, RC_MAP_YAW, and per-axis RC{1..4}_REV."""
    map_vx, rev_vx = _detect_dominant_axis(
        forward_samples,
        trims,
        motion_label="push forward",
        min_deflection=min_deflection,
    )
    map_yaw, rev_yaw = _detect_dominant_axis(
        right_samples,
        trims,
        motion_label="push right",
        min_deflection=min_deflection,
    )

    if map_vx == map_yaw:
        raise RcCalibrationError(
            "axis_mapping_collision",
            f"Forward and yaw motions both mapped to axis {map_vx}; move distinct stick axes",
        )

    revs = [0, 0, 0, 0]
    revs[map_vx - 1] = rev_vx
    revs[map_yaw - 1] = rev_yaw
    return map_vx, map_yaw, (revs[0], revs[1], revs[2], revs[3])


def solve_rc_calibration(
    centre_samples: Sequence[Sticks4],
    sweep_samples: Sequence[Sticks4],
    forward_samples: Sequence[Sticks4],
    right_samples: Sequence[Sticks4],
    *,
    min_centre_samples: int = DEFAULT_MIN_CENTRE_SAMPLES,
    max_centre_std: float = DEFAULT_MAX_CENTRE_STD,
    min_sweep_span: float = DEFAULT_MIN_SWEEP_SPAN,
    min_deflection: float = DEFAULT_MIN_DEFLECTION,
) -> RcFitResult:
    """Runs all three RC calibration stages and returns validated parameters."""
    trims = solve_rc_centre(
        centre_samples,
        min_samples=min_centre_samples,
        max_std=max_centre_std,
    )
    mins, maxs = solve_rc_sweep(
        sweep_samples,
        trims,
        min_span=min_sweep_span,
    )
    map_vx, map_yaw, revs = solve_rc_mapping(
        forward_samples,
        right_samples,
        trims,
        min_deflection=min_deflection,
    )
    return RcFitResult(
        mins=mins,
        trims=trims,
        maxs=maxs,
        revs=revs,
        map_vx=map_vx,
        map_yaw=map_yaw,
    )
