# SPDX-License-Identifier: GPL-3.0-or-later
"""Seam A pure-Python tests for host-side frame-chain inversion."""

from __future__ import annotations

import pytest

from vehkernel_calibrate.core.inversion import (
    AxisCalibration,
    TrimDeg,
    axis_calibration_from_params,
    to_board_raw,
    to_body_frame,
    trim_from_params,
)


@pytest.mark.parametrize(
    ("board_raw", "axis", "trim"),
    [
        ((0.0, 0.0, -9.81), AxisCalibration(), TrimDeg()),
        (
            (0.15, -0.22, -9.75),
            AxisCalibration(offset=(0.125, -0.0625, -0.3125), scale=(0.995, 1.005, 1.01)),
            TrimDeg(roll=-0.5, pitch=0.3, yaw=1.25),
        ),
        (
            (-3.4, 5.1, 2.8),
            AxisCalibration(offset=(-1.2, 0.8, 0.4), scale=(0.85, 1.15, 0.92)),
            TrimDeg(roll=4.5, pitch=-3.2, yaw=9.8),
        ),
    ],
)
def test_frame_chain_inversion_round_trip(
    board_raw: tuple[float, float, float],
    axis: AxisCalibration,
    trim: TrimDeg,
) -> None:
    body = to_body_frame(board_raw, axis, trim)
    recovered = to_board_raw(body, axis, trim)
    assert recovered == pytest.approx(board_raw, abs=1e-12)


def test_zero_scale_raises() -> None:
    with pytest.raises(ValueError, match="zero scale"):
        to_board_raw((0.0, 0.0, 0.0), AxisCalibration(scale=(1.0, 0.0, 1.0)), TrimDeg())


def test_helpers_extract_params() -> None:
    params = {
        "CAL_ACC_XOFF": 0.1,
        "CAL_ACC_YOFF": -0.2,
        "CAL_ACC_ZOFF": 0.3,
        "CAL_ACC_XSCALE": 0.99,
        "CAL_ACC_YSCALE": 1.01,
        "CAL_ACC_ZSCALE": 1.02,
        "SENS_TRIM_ROLL": 1.5,
        "SENS_TRIM_PITCH": -0.5,
        "SENS_TRIM_YAW": 2.0,
    }
    axis = axis_calibration_from_params(params, "CAL_ACC", has_scale=True)
    trim = trim_from_params(params)
    assert axis == AxisCalibration(offset=(0.1, -0.2, 0.3), scale=(0.99, 1.01, 1.02))
    assert trim == TrimDeg(roll=1.5, pitch=-0.5, yaw=2.0)
