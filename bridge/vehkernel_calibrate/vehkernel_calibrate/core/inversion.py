# SPDX-License-Identifier: GPL-3.0-or-later
"""Host-side calibration frame-chain inversion (ADR-0030, spec 0019).

Matches drivers/cal/include/vk/cal/frame_chain.hpp and
lib/estimation/math/include/vk/estimation/math/quaternion.hpp:

  board_raw -> y_cal = S * (y_raw - b) -> apply_trim(y_cal) -> body_sample

Inverting on the host recovers board_raw without clearing CAL_* on the MCU:

  body_sample -> invert_trim(body_sample) -> y_raw = y_cal / S + b
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass

Vector3 = tuple[float, float, float]
Quaternion = tuple[float, float, float, float]


@dataclass(frozen=True)
class AxisCalibration:
    """Per-axis offset and scale in the board frame."""

    offset: Vector3 = (0.0, 0.0, 0.0)
    scale: Vector3 = (1.0, 1.0, 1.0)


@dataclass(frozen=True)
class TrimDeg:
    """Fine board-to-body trim angles in degrees (aerospace ZYX Euler)."""

    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0


def quaternion_from_euler(roll_rad: float, pitch_rad: float, yaw_rad: float) -> Quaternion:
    """Aerospace ZYX Euler (yaw, pitch, roll) to unit quaternion (w, x, y, z)."""
    cr = math.cos(roll_rad * 0.5)
    sr = math.sin(roll_rad * 0.5)
    cp = math.cos(pitch_rad * 0.5)
    sp = math.sin(pitch_rad * 0.5)
    cy = math.cos(yaw_rad * 0.5)
    sy = math.sin(yaw_rad * 0.5)
    return (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )


def rotate_vector(q: Quaternion, v: Vector3) -> Vector3:
    """Rotates 3-vector v by unit quaternion q = (w, x, y, z): q * v * q*."""
    w, qx, qy, qz = q
    vx, vy, vz = v
    # t = 2 * cross(u, v)
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    # v + w * t + cross(u, t)
    return (
        vx + w * tx + (qy * tz - qz * ty),
        vy + w * ty + (qz * tx - qx * tz),
        vz + w * tz + (qx * ty - qy * tx),
    )


def _trim_quaternion(trim: TrimDeg) -> Quaternion:
    deg_to_rad = math.pi / 180.0
    return quaternion_from_euler(
        trim.roll * deg_to_rad,
        trim.pitch * deg_to_rad,
        trim.yaw * deg_to_rad,
    )


def apply_trim(board_calibrated: Vector3, trim: TrimDeg) -> Vector3:
    """Applies the fine trim rotation from board frame to body frame."""
    if trim.roll == 0.0 and trim.pitch == 0.0 and trim.yaw == 0.0:
        return board_calibrated
    return rotate_vector(_trim_quaternion(trim), board_calibrated)


def invert_trim(body_sample: Vector3, trim: TrimDeg) -> Vector3:
    """Inverts the fine trim rotation from body frame back to calibrated board frame."""
    if trim.roll == 0.0 and trim.pitch == 0.0 and trim.yaw == 0.0:
        return body_sample
    w, x, y, z = _trim_quaternion(trim)
    return rotate_vector((w, -x, -y, -z), body_sample)


def to_body_frame(board_raw: Vector3, axis: AxisCalibration, trim: TrimDeg) -> Vector3:
    """Forward frame chain: board_raw -> S * (board_raw - b) -> trim -> body."""
    calibrated = (
        (board_raw[0] - axis.offset[0]) * axis.scale[0],
        (board_raw[1] - axis.offset[1]) * axis.scale[1],
        (board_raw[2] - axis.offset[2]) * axis.scale[2],
    )
    return apply_trim(calibrated, trim)


def to_board_raw(body_sample: Vector3, axis: AxisCalibration, trim: TrimDeg) -> Vector3:
    """Inverse frame chain: body_sample -> inv(trim) -> y / S + b -> board_raw."""
    for i, s in enumerate(axis.scale):
        if s == 0.0:
            raise ValueError(f"Cannot invert calibration with zero scale on axis {i}")
    calibrated = invert_trim(body_sample, trim)
    return (
        calibrated[0] / axis.scale[0] + axis.offset[0],
        calibrated[1] / axis.scale[1] + axis.offset[1],
        calibrated[2] / axis.scale[2] + axis.offset[2],
    )


def axis_calibration_from_params(
    params: Mapping[str, int | float],
    prefix: str,
    has_scale: bool = True,
) -> AxisCalibration:
    """Builds AxisCalibration from MCU parameter dict (e.g., prefix='CAL_ACC', 'CAL_GYR', 'CAL_MAG')."""
    offset = (
        float(params.get(f"{prefix}_XOFF", 0.0)),
        float(params.get(f"{prefix}_YOFF", 0.0)),
        float(params.get(f"{prefix}_ZOFF", 0.0)),
    )
    if has_scale:
        scale = (
            float(params.get(f"{prefix}_XSCALE", 1.0)),
            float(params.get(f"{prefix}_YSCALE", 1.0)),
            float(params.get(f"{prefix}_ZSCALE", 1.0)),
        )
    else:
        scale = (1.0, 1.0, 1.0)
    return AxisCalibration(offset=offset, scale=scale)


def trim_from_params(params: Mapping[str, int | float]) -> TrimDeg:
    """Builds TrimDeg from SENS_TRIM_{ROLL,PITCH,YAW} in MCU parameter dict."""
    return TrimDeg(
        roll=float(params.get("SENS_TRIM_ROLL", 0.0)),
        pitch=float(params.get("SENS_TRIM_PITCH", 0.0)),
        yaw=float(params.get("SENS_TRIM_YAW", 0.0)),
    )
