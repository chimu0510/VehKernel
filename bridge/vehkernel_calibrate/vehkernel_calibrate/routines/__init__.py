# SPDX-License-Identifier: GPL-3.0-or-later
"""Calibration routine implementations for vehkernel_calibrate (ADR-0030, spec 0019)."""

from __future__ import annotations

from vehkernel_calibrate.core.session import CalibrationSession
from vehkernel_calibrate.routines.extrinsics import register_extrinsic_routines
from vehkernel_calibrate.routines.imu import register_imu_routines
from vehkernel_calibrate.routines.mag_rc import register_mag_rc_routines
from vehkernel_calibrate.routines.motor import register_motor_routines


def register_default_routines(session: CalibrationSession) -> None:
    """Registers all built-in L1-L3 calibration routines on the given session."""
    register_imu_routines(session)
    register_mag_rc_routines(session)
    register_motor_routines(session)
    register_extrinsic_routines(session)


__all__ = [
    "register_default_routines",
    "register_extrinsic_routines",
    "register_imu_routines",
    "register_mag_rc_routines",
    "register_motor_routines",
]
