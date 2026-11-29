# SPDX-License-Identifier: GPL-3.0-or-later
"""Seam A pure-Python tests for CalibrationDag (zero ROS2 imports)."""

from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path

import pytest

from vehkernel_calibrate.core.dag import CalibrationDag, StepLockedError, StepState
from vehkernel_calibrate.core.fingerprint import compute_all_mcu_fingerprints


def _default_mcu_params() -> dict[str, int | float]:
    return {
        "SENS_BOARD_ROT": 0,
        "FRAME_TYPE": 0,
        "WHL_RADIUS": 0.05,
        "WHL_TRACK": 0.20,
        "CAL_GYR_XOFF": 0.0,
        "CAL_GYR_YOFF": 0.0,
        "CAL_GYR_ZOFF": 0.0,
        "CAL_GYR_FP": 0,
        "CAL_ACC_XOFF": 0.0,
        "CAL_ACC_YOFF": 0.0,
        "CAL_ACC_ZOFF": 0.0,
        "CAL_ACC_XSCALE": 1.0,
        "CAL_ACC_YSCALE": 1.0,
        "CAL_ACC_ZSCALE": 1.0,
        "CAL_ACC_FP": 0,
        "CAL_MAG_XOFF": 0.0,
        "CAL_MAG_YOFF": 0.0,
        "CAL_MAG_ZOFF": 0.0,
        "CAL_MAG_XSCALE": 1.0,
        "CAL_MAG_YSCALE": 1.0,
        "CAL_MAG_ZSCALE": 1.0,
        "CAL_MAG_FP": 0,
        "SENS_TRIM_ROLL": 0.0,
        "SENS_TRIM_PITCH": 0.0,
        "SENS_TRIM_YAW": 0.0,
        "CAL_TRIM_FP": 0,
        "WHL_LEFT_OUT": 1,
        "WHL_RIGHT_OUT": 2,
        "WHL_REAR_L_OUT": 3,
        "WHL_REAR_R_OUT": 4,
        "MOT1_REV": 0,
        "MOT2_REV": 0,
        "MOT3_REV": 0,
        "MOT4_REV": 0,
        "MOT1_ENC_REV": 0,
        "MOT2_ENC_REV": 0,
        "MOT3_ENC_REV": 0,
        "MOT4_ENC_REV": 0,
        "MOT1_ENC_CH": 1,
        "MOT2_ENC_CH": 2,
        "MOT3_ENC_CH": 3,
        "MOT4_ENC_CH": 4,
        "CAL_MOT_FP": 0,
        "RC1_MIN": -1.0,
        "RC1_TRIM": 0.0,
        "RC1_MAX": 1.0,
        "RC1_REV": 0,
        "RC2_MIN": -1.0,
        "RC2_TRIM": 0.0,
        "RC2_MAX": 1.0,
        "RC2_REV": 0,
        "RC3_MIN": -1.0,
        "RC3_TRIM": 0.0,
        "RC3_MAX": 1.0,
        "RC3_REV": 0,
        "RC4_MIN": -1.0,
        "RC4_TRIM": 0.0,
        "RC4_MAX": 1.0,
        "RC4_REV": 0,
        "RC_MAP_VX": 2,
        "RC_MAP_YAW": 3,
        "CAL_RC_FP": 0,
    }


def test_no_ros2_imports_in_core() -> None:
    pkg_root = str(Path(__file__).resolve().parents[1])
    env = {**os.environ, "PYTHONPATH": pkg_root, "PYTHONDONTWRITEBYTECODE": "1"}
    subprocess.run(
        [
            sys.executable,
            "-c",
            "import sys, vehkernel_calibrate.core; assert 'rclpy' not in sys.modules",
        ],
        env=env,
        check=True,
    )


def test_initial_states_and_hard_lock() -> None:
    dag = CalibrationDag()
    assert dag.state("board_orientation") == StepState.READY
    assert dag.state("frame_geometry") == StepState.READY
    assert dag.state("radio_rc") == StepState.READY
    assert dag.state("gyro_bias") == StepState.LOCKED
    assert dag.state("accel_6face") == StepState.LOCKED
    assert dag.state("board_alignment") == StepState.LOCKED
    assert dag.state("motor_id") == StepState.LOCKED
    assert dag.state("rgbd_tilt_height") == StepState.LOCKED
    assert dag.state("lidar_orientation") == StepState.LOCKED
    assert dag.state("rgbd_yaw") == StepState.LOCKED

    with pytest.raises(StepLockedError) as exc_info:
        dag.check_can_start("motor_id")
    assert "board_alignment" in exc_info.value.missing_upstreams
    assert "board_alignment" in str(exc_info.value)


def test_board_alignment_is_required_for_motor_id() -> None:
    dag = CalibrationDag()
    dag.mark_valid("board_orientation")
    dag.mark_valid("frame_geometry")
    dag.mark_valid("gyro_bias", fingerprint=101)
    dag.mark_valid("accel_6face", fingerprint=202)

    assert dag.state("board_alignment") == StepState.READY
    assert dag.state("motor_id") == StepState.LOCKED
    assert dag.missing_upstreams("motor_id") == ["board_alignment"]

    dag.mark_valid("board_alignment", fingerprint=303)
    assert dag.state("motor_id") == StepState.READY


def test_cascading_stale_invalidation() -> None:
    dag = CalibrationDag()
    dag.mark_valid("board_orientation", fingerprint=1)
    dag.mark_valid("frame_geometry", fingerprint=2)
    dag.mark_valid("gyro_bias", fingerprint=10)
    dag.mark_valid("accel_6face", fingerprint=20)
    dag.mark_valid("mag_3d", fingerprint=30)
    dag.mark_valid("board_alignment", fingerprint=40)
    dag.mark_valid("motor_id", fingerprint=50)
    dag.mark_valid("rgbd_tilt_height", fingerprint=60)
    dag.mark_valid("lidar_orientation", fingerprint=70)
    dag.mark_valid("rgbd_yaw", fingerprint=80)

    staled = dag.mark_valid("accel_6face", fingerprint=21)
    assert set(staled) == {
        "board_alignment",
        "motor_id",
        "rgbd_tilt_height",
        "lidar_orientation",
        "rgbd_yaw",
    }
    for sid in staled:
        assert dag.state(sid) == StepState.STALE
    assert dag.state("gyro_bias") == StepState.VALID
    assert dag.state("mag_3d") == StepState.VALID


def test_sync_from_mcu_params_detects_tampered_board_rot() -> None:
    params = _default_mcu_params()
    fps = compute_all_mcu_fingerprints(params)
    params.update(fps)

    dag = CalibrationDag()
    dag.sync_from_mcu_params(params)
    for sid in ("gyro_bias", "accel_6face", "mag_3d", "board_alignment", "motor_id", "radio_rc"):
        assert dag.state(sid) == StepState.VALID

    # Simulate changing SENS_BOARD_ROT outside the wizard
    params["SENS_BOARD_ROT"] = 2
    dag.sync_from_mcu_params(params)
    assert dag.state("gyro_bias") == StepState.STALE
    assert dag.state("accel_6face") == StepState.STALE
    assert dag.state("mag_3d") == StepState.STALE
    assert dag.state("board_alignment") == StepState.STALE
    assert dag.state("motor_id") == StepState.STALE
    assert dag.state("radio_rc") == StepState.VALID
