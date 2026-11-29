# SPDX-License-Identifier: GPL-3.0-or-later
"""Seam A pure-Python unit tests for IMU calibration math and routines (zero ROS2)."""

from __future__ import annotations

import math
import random
from dataclasses import dataclass
from typing import Any

import pytest

from vehkernel_calibrate.core.dag import StepState
from vehkernel_calibrate.core.inversion import (
    AxisCalibration,
    TrimDeg,
    apply_trim,
    quaternion_from_euler,
    rotate_vector,
    to_body_frame,
)
from vehkernel_calibrate.core.math_imu import (
    STANDARD_GRAVITY,
    CalibrationMathError,
    solve_accel_6face,
    solve_board_alignment,
    solve_gyro_bias,
)
from vehkernel_calibrate.core.session import (
    CalibrationSession,
    CommitResult,
    ConfirmPrompt,
    Error,
    PreviewResult,
    PromptUser,
    StartStep,
)
from vehkernel_calibrate.routines.imu import register_imu_routines


def _expected_body_accel(roll_deg: float, pitch_deg: float, g: float = STANDARD_GRAVITY) -> tuple[float, float, float]:
    r = math.radians(roll_deg)
    p = math.radians(pitch_deg)
    return (
        g * math.sin(p),
        -g * math.sin(r) * math.cos(p),
        -g * math.cos(r) * math.cos(p),
    )


def _board_accel_with_tilt(
    pose_roll_deg: float,
    pose_pitch_deg: float,
    tilt_roll_deg: float,
    tilt_pitch_deg: float,
    tilt_yaw_deg: float,
) -> tuple[float, float, float]:
    a_body = _expected_body_accel(pose_roll_deg, pose_pitch_deg)
    q_b2b = quaternion_from_euler(
        math.radians(tilt_roll_deg),
        math.radians(tilt_pitch_deg),
        math.radians(tilt_yaw_deg),
    )
    w, x, y, z = q_b2b
    return rotate_vector((w, -x, -y, -z), a_body)


# --- Gyroscope Bias Tests ---


def test_gyro_bias_synthetic_noisy_recovery() -> None:
    rng = random.Random(42)
    true_bias = (0.025, -0.018, 0.011)
    gyro = [
        (
            true_bias[0] + rng.uniform(-0.005, 0.005),
            true_bias[1] + rng.uniform(-0.005, 0.005),
            true_bias[2] + rng.uniform(-0.005, 0.005),
        )
        for _ in range(60)
    ]
    accel = [
        (
            rng.uniform(-0.05, 0.05),
            rng.uniform(-0.05, 0.05),
            -STANDARD_GRAVITY + rng.uniform(-0.05, 0.05),
        )
        for _ in range(60)
    ]
    res = solve_gyro_bias(gyro, accel)
    for i in range(3):
        assert abs(res.offset[i] - true_bias[i]) < 0.002
    assert res.bias_norm < 0.15
    assert res.post_cal_residual < 0.005


def test_gyro_bias_rejects_motion_and_large_bias() -> None:
    still_accel = [(0.0, 0.0, -STANDARD_GRAVITY)] * 20

    # Motion spike on gyro
    moving_gyro = [(0.001, 0.0, 0.0)] * 19 + [(0.2, 0.0, 0.0)]
    with pytest.raises(CalibrationMathError) as exc_motion:
        solve_gyro_bias(moving_gyro, still_accel)
    assert exc_motion.value.code == "not_stationary"

    # Motion on accel
    moving_accel = [(0.0, 0.0, -STANDARD_GRAVITY)] * 10 + [(0.0, 0.0, -STANDARD_GRAVITY + 2.0)] * 10
    with pytest.raises(CalibrationMathError) as exc_acc:
        solve_gyro_bias([(0.01, 0.0, 0.0)] * 20, moving_accel)
    assert exc_acc.value.code == "not_stationary"

    # Bias norm >= 0.15 rad/s
    with pytest.raises(CalibrationMathError) as exc_big:
        solve_gyro_bias([(0.16, 0.0, 0.0)] * 20, still_accel)
    assert exc_big.value.code == "bias_out_of_range"

    # Post-cal residual >= 0.005 rad/s (high noise but under std gate with small N)
    noisy_gyro = [(0.016 if i % 2 == 0 else -0.016, 0.0, 0.0) for i in range(10)]
    with pytest.raises(CalibrationMathError) as exc_res:
        solve_gyro_bias(noisy_gyro, [(0.0, 0.0, -STANDARD_GRAVITY)] * 10)
    assert exc_res.value.code == "residual_too_high"


# --- Accelerometer 6-Face & Reduced-Pose Tests ---


def test_accel_6face_synthetic_noisy_recovery() -> None:
    rng = random.Random(7)
    true_off = (0.30, -0.20, 0.40)
    true_raw_scale = (1.02, 0.98, 1.01)  # y_raw = y_true * raw_scale + off -> S_cal = 1 / raw_scale
    orientations = [
        (0.0, 0.0),
        (180.0, 0.0),
        (0.0, -90.0),
        (0.0, 90.0),
        (90.0, 0.0),
        (-90.0, 0.0),
    ]
    poses = []
    for r, p in orientations:
        a_true = _expected_body_accel(r, p)
        face = [
            (
                a_true[0] * true_raw_scale[0] + true_off[0] + rng.uniform(-0.04, 0.04),
                a_true[1] * true_raw_scale[1] + true_off[1] + rng.uniform(-0.04, 0.04),
                a_true[2] * true_raw_scale[2] + true_off[2] + rng.uniform(-0.04, 0.04),
            )
            for _ in range(30)
        ]
        poses.append(face)

    res = solve_accel_6face(poses)
    assert not res.reduced_mode
    assert res.max_residual < 0.15
    for i in range(3):
        assert abs(res.offset[i] - true_off[i]) < 0.03
        assert abs(res.scale[i] - (1.0 / true_raw_scale[i])) < 0.005


def test_accel_6face_issue_187_c50c_fixture() -> None:
    # Real C50C V1.1 Set 1 means from #187
    set1 = {
        "level": (-0.024, 0.132, -10.209),
        "back": (-0.284, -0.014, 9.602),
        "nose_down": (-9.914, -0.034, -0.347),
        "nose_up": (9.704, 0.003, -0.279),
        "right": (-0.146, -9.791, -0.312),
        "left": (-0.188, 9.829, -0.374),
    }
    res = solve_accel_6face(set1)
    assert not res.reduced_mode
    assert res.max_residual < 0.15
    assert abs(res.offset[0] - (-0.105)) < 0.01
    assert abs(res.offset[1] - 0.019) < 0.01
    assert abs(res.offset[2] - (-0.304)) < 0.01
    assert abs(res.scale[0] - 1.000) < 0.005
    assert abs(res.scale[1] - 1.000) < 0.005
    assert abs(res.scale[2] - 0.990) < 0.005


def test_accel_reduced_pose_accepts_good_and_refuses_bad_sets() -> None:
    off = (0.25, -0.15, 0.30)

    def make_pose(r: float, p: float) -> tuple[float, float, float]:
        a = _expected_body_accel(r, p)
        return (a[0] + off[0], a[1] + off[1], a[2] + off[2])

    # Good 3-pose orthogonal set: level, right, nose_down
    good_3 = [make_pose(0.0, 0.0), make_pose(90.0, 0.0), make_pose(0.0, -90.0)]
    res = solve_accel_6face(good_3)
    assert res.reduced_mode
    assert res.scale == (1.0, 1.0, 1.0)
    assert res.worst_sensitivity is not None and res.worst_sensitivity < 1.5
    for i in range(3):
        assert abs(res.offset[i] - off[i]) < 1e-4

    # Bad 3-pose set 1: level + two shallow 10 deg tilts
    shallow_3 = [make_pose(0.0, 0.0), make_pose(10.0, 0.0), make_pose(0.0, -10.0)]
    with pytest.raises(CalibrationMathError) as exc_shallow:
        solve_accel_6face(shallow_3)
    assert exc_shallow.value.code == "poor_conditioning"
    assert "add a" in str(exc_shallow.value)

    # Bad 3-pose set 2: missing Y axis coverage (level, nose_down, nose_up)
    missing_y = [make_pose(0.0, 0.0), make_pose(0.0, -90.0), make_pose(0.0, 90.0)]
    with pytest.raises(CalibrationMathError) as exc_missing_y:
        solve_accel_6face(missing_y)
    assert exc_missing_y.value.code == "poor_conditioning"
    assert "left or right (Y axis)" in str(exc_missing_y.value)


# --- Board Alignment Tests ---


def test_board_alignment_triad_and_level_only() -> None:
    true_tilt = (2.5, -3.0, 4.0)
    level = _board_accel_with_tilt(0.0, 0.0, *true_tilt)
    nose_down = _board_accel_with_tilt(0.0, -45.0, *true_tilt)

    res = solve_board_alignment(level, nose_down, current_board_rot=0)
    assert not res.level_only
    assert abs(res.trim_roll_deg - true_tilt[0]) < 0.05
    assert abs(res.trim_pitch_deg - true_tilt[1]) < 0.05
    assert abs(res.trim_yaw_deg - true_tilt[2]) < 0.05
    assert res.nose_down_pitch_deg is not None and res.nose_down_pitch_deg > 40.0

    # Level-only mode keeps yaw at 0.0 and recovers roll and pitch
    res_lvl = solve_board_alignment(level, current_board_rot=0, level_only=True)
    assert res_lvl.level_only
    assert abs(res_lvl.trim_roll_deg - true_tilt[0]) < 0.2
    assert abs(res_lvl.trim_pitch_deg - true_tilt[1]) < 0.2
    assert res_lvl.trim_yaw_deg == 0.0


def test_board_alignment_refusals() -> None:
    # 1. Wrong SENS_BOARD_ROT: physical board is YAW_90 + 1 deg, but SENS_BOARD_ROT=0 (NONE)
    level_y90 = _board_accel_with_tilt(0.0, 0.0, 0.0, 0.0, 91.0)
    nd_y90 = _board_accel_with_tilt(0.0, -45.0, 0.0, 0.0, 91.0)
    with pytest.raises(CalibrationMathError) as exc_rot:
        solve_board_alignment(level_y90, nd_y90, current_board_rot=0)
    assert exc_rot.value.code == "wrong_board_rotation"
    assert "YAW_90" in str(exc_rot.value)

    # 2. Remainder > +/-10 deg (20 deg yaw is closest to NONE=0, since YAW_45 is 25 deg away)
    level_20 = _board_accel_with_tilt(0.0, 0.0, 0.0, 0.0, 20.0)
    nd_20 = _board_accel_with_tilt(0.0, -45.0, 0.0, 0.0, 20.0)
    with pytest.raises(CalibrationMathError) as exc_trim:
        solve_board_alignment(level_20, nd_20, current_board_rot=0)
    assert exc_trim.value.code == "trim_out_of_range"

    # 3. Nose-down tilt < 30 deg
    level_ok = _board_accel_with_tilt(0.0, 0.0, 1.0, -1.0, 2.0)
    nd_shallow = _board_accel_with_tilt(0.0, -20.0, 1.0, -1.0, 2.0)
    with pytest.raises(CalibrationMathError) as exc_pitch:
        solve_board_alignment(level_ok, nd_shallow, current_board_rot=0)
    assert exc_pitch.value.code == "insufficient_pitch_tilt"


# --- Routine & Host Inversion Integration Test (Mock Transport) ---


@dataclass
class _FakeImuMsg:
    accel: tuple[float, float, float]
    gyro: tuple[float, float, float]
    device_instance: int = 0


class _FakeImuTransport:
    def __init__(self, initial_params: dict[str, int | float]) -> None:
        self.params: dict[str, int | float] = dict(initial_params)
        self.writes_log: list[tuple[str, int | float]] = []
        self._imu_cbs: list[Any] = []
        self.current_body_accel = (0.0, 0.0, -STANDARD_GRAVITY)
        self.current_body_gyro = (0.0, 0.0, 0.0)

    def list_params(self) -> dict[str, int | float]:
        return dict(self.params)

    def get_param(self, name: str) -> int | float:
        return self.params[name]

    def set_param(self, name: str, value: int | float) -> None:
        self.params[name] = value
        self.writes_log.append((name, value))

    def subscribe_telemetry(self, topic: str, callback: Any) -> None:
        if topic == "imu":
            self._imu_cbs.append(callback)

    def poll(self, timeout_s: float = 0.05) -> None:
        msg = _FakeImuMsg(accel=self.current_body_accel, gyro=self.current_body_gyro)
        for cb in self._imu_cbs:
            cb(msg)

    def wait_flash_saved(self, timeout_s: float = 5.0) -> bool:
        return True


def test_imu_routines_host_inversion_and_commit() -> None:
    # Start with non-zero prior calibration on the MCU; routines must invert it without clearing MCU!
    prior_gyr = AxisCalibration(offset=(0.01, -0.01, 0.02), scale=(1.0, 1.0, 1.0))
    prior_acc = AxisCalibration(offset=(0.1, 0.1, -0.1), scale=(1.02, 0.98, 1.0))
    prior_trim = TrimDeg(roll=1.0, pitch=-1.0, yaw=2.0)

    true_gyr_raw = (0.04, -0.02, 0.03)
    init_params: dict[str, int | float] = {
        "SENS_BOARD_ROT": 0,
        "CAL_GYR_XOFF": prior_gyr.offset[0],
        "CAL_GYR_YOFF": prior_gyr.offset[1],
        "CAL_GYR_ZOFF": prior_gyr.offset[2],
        "CAL_GYR_FP": 0,
        "CAL_ACC_XOFF": prior_acc.offset[0],
        "CAL_ACC_YOFF": prior_acc.offset[1],
        "CAL_ACC_ZOFF": prior_acc.offset[2],
        "CAL_ACC_XSCALE": prior_acc.scale[0],
        "CAL_ACC_YSCALE": prior_acc.scale[1],
        "CAL_ACC_ZSCALE": prior_acc.scale[2],
        "CAL_ACC_FP": 0,
        "SENS_TRIM_ROLL": prior_trim.roll,
        "SENS_TRIM_PITCH": prior_trim.pitch,
        "SENS_TRIM_YAW": prior_trim.yaw,
        "CAL_TRIM_FP": 0,
    }
    transport = _FakeImuTransport(init_params)
    transport.current_body_gyro = to_body_frame(true_gyr_raw, prior_gyr, prior_trim)
    transport.current_body_accel = to_body_frame((0.0, 0.0, -STANDARD_GRAVITY), prior_acc, prior_trim)

    session = CalibrationSession(transport)  # type: ignore[arg-type]
    register_imu_routines(session)
    session.sync()

    # 1. gyro_bias: must recover true_gyr_raw without touching MCU before CommitResult
    ev = session.dispatch(StartStep("gyro_bias", options={"sample_count": 20, "settle_s": 0.0}))
    assert any(isinstance(e, PreviewResult) for e in ev)
    assert transport.writes_log == []
    session.dispatch(CommitResult("gyro_bias"))
    assert session.dag.state("gyro_bias") == StepState.VALID
    assert abs(float(transport.params["CAL_GYR_XOFF"]) - true_gyr_raw[0]) < 1e-6
    assert abs(float(transport.params["CAL_GYR_YOFF"]) - true_gyr_raw[1]) < 1e-6
    assert abs(float(transport.params["CAL_GYR_ZOFF"]) - true_gyr_raw[2]) < 1e-6
    assert int(transport.params["CAL_GYR_FP"]) != 0

    # 2. accel_6face (with 6 poses simulated through prior_acc + prior_trim)
    true_acc_off = (0.20, -0.30, 0.25)
    true_acc_scale = (0.99, 1.01, 0.98)
    face_angles = {
        "level": (0.0, 0.0),
        "back": (180.0, 0.0),
        "nose_down": (0.0, -90.0),
        "nose_up": (0.0, 90.0),
        "right": (90.0, 0.0),
        "left": (-90.0, 0.0),
    }
    ev_acc = session.dispatch(StartStep("accel_6face", options={"samples_per_pose": 5, "settle_s": 0.0}))
    assert isinstance(ev_acc[0], PromptUser)
    prompt = ev_acc[0]
    for pose_name in ("level", "back", "nose_down", "nose_up", "right", "left"):
        r, p = face_angles[pose_name]
        a_true = _expected_body_accel(r, p)
        a_board_raw = (
            a_true[0] / true_acc_scale[0] + true_acc_off[0],
            a_true[1] / true_acc_scale[1] + true_acc_off[1],
            a_true[2] / true_acc_scale[2] + true_acc_off[2],
        )
        transport.current_body_accel = to_body_frame(a_board_raw, prior_acc, prior_trim)
        step_evs = session.dispatch(ConfirmPrompt("accel_6face", prompt.prompt_id, "ok"))
        prompts = [e for e in step_evs if isinstance(e, PromptUser)]
        if prompts:
            prompt = prompts[0]
        else:
            assert any(isinstance(e, PreviewResult) for e in step_evs)
    session.dispatch(CommitResult("accel_6face"))
    assert session.dag.state("accel_6face") == StepState.VALID
    assert abs(float(transport.params["CAL_ACC_XOFF"]) - true_acc_off[0]) < 1e-3
    assert abs(float(transport.params["CAL_ACC_ZSCALE"]) - true_acc_scale[2]) < 1e-3
    assert int(transport.params["CAL_ACC_FP"]) != 0

    # 3. board_alignment: simulate calibrated board accel with a new tilt, passed through prior_trim
    new_tilt = (2.0, -2.5, 3.5)
    transport.current_body_accel = apply_trim(_board_accel_with_tilt(0.0, 0.0, *new_tilt), prior_trim)
    e_ba1 = session.dispatch(StartStep("board_alignment", options={"samples_per_pose": 5, "settle_s": 0.0}))
    assert isinstance(e_ba1[0], PromptUser)
    e_ba2 = session.dispatch(ConfirmPrompt("board_alignment", e_ba1[0].prompt_id, "ok"))
    p_nd = [e for e in e_ba2 if isinstance(e, PromptUser)][0]
    transport.current_body_accel = apply_trim(_board_accel_with_tilt(0.0, -45.0, *new_tilt), prior_trim)
    e_ba3 = session.dispatch(ConfirmPrompt("board_alignment", p_nd.prompt_id, "ok"))
    assert not any(isinstance(e, Error) for e in e_ba3)
    assert any(isinstance(e, PreviewResult) for e in e_ba3)
    session.dispatch(CommitResult("board_alignment"))
    assert session.dag.state("board_alignment") == StepState.VALID
    assert abs(float(transport.params["SENS_TRIM_ROLL"]) - new_tilt[0]) < 0.05
    assert abs(float(transport.params["SENS_TRIM_PITCH"]) - new_tilt[1]) < 0.05
    assert abs(float(transport.params["SENS_TRIM_YAW"]) - new_tilt[2]) < 0.05
    assert int(transport.params["CAL_TRIM_FP"]) != 0


def test_extract_imu_sample_converts_ros2_flu_to_frd() -> None:
    from types import SimpleNamespace

    from vehkernel_calibrate.routines.imu import _extract_imu_sample

    ros_msg = SimpleNamespace(
        linear_acceleration=SimpleNamespace(x=0.1, y=-0.2, z=9.80665),
        angular_velocity=SimpleNamespace(x=0.01, y=-0.02, z=-0.03),
    )
    parsed = _extract_imu_sample(ros_msg)
    assert parsed is not None
    accel, gyro = parsed
    assert accel == pytest.approx((0.1, 0.2, -9.80665))
    assert gyro == pytest.approx((0.01, 0.02, 0.03))
