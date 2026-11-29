# SPDX-License-Identifier: GPL-3.0-or-later
"""Seam A pure-Python unit tests for motor_id math and routines (zero ROS2)."""

from __future__ import annotations

import random
from dataclasses import dataclass
from typing import Any

import pytest

from vehkernel_calibrate.core.dag import StepState
from vehkernel_calibrate.core.fingerprint import compute_all_mcu_fingerprints
from vehkernel_calibrate.core.math_motor import (
    FRAME_DIFF_2WD,
    FRAME_SKID_4WD,
    MotorIdError,
    OutputIdentification,
    PulseWindowSample,
    estimate_stationary_baseline,
    integrate_pulse,
    select_active_encoder,
    solve_bench_output,
    solve_motor_assignment,
    solve_single_output_pulse,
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
from vehkernel_calibrate.routines.motor import register_motor_routines


def _make_baseline(bias_ax: float = 0.02, bias_wz: float = -0.01) -> Any:
    rng = random.Random(123)
    samples = [
        (bias_ax + rng.uniform(-0.01, 0.01), bias_wz + rng.uniform(-0.003, 0.003))
        for _ in range(40)
    ]
    return estimate_stationary_baseline(samples)


def _make_pulse_samples(
    ax_amp: float,
    wz_amp: float,
    *,
    bias_ax: float = 0.02,
    bias_wz: float = -0.01,
    active_s: float = 0.25,
    total_s: float = 0.35,
    dt: float = 0.01,
) -> list[PulseWindowSample]:
    out: list[PulseWindowSample] = []
    n = int(round(total_s / dt))
    for i in range(n + 1):
        t = i * dt
        # During active drive [0, active_s]: forward acceleration; during coastdown: slight decel.
        ax = bias_ax + (ax_amp if t <= active_s else -0.3 * ax_amp)
        wz = bias_wz + (wz_amp if t <= active_s else 0.3 * wz_amp)
        out.append(PulseWindowSample(t_s=t, ax=ax, wz=wz))
    return out


# --- Math Solver Unit Tests ---


@pytest.mark.parametrize(
    ("expected_side", "expected_spin", "ax_amp", "wz_amp", "expected_mot_rev"),
    [
        ("left", 1, 1.5, 0.8, 0),
        ("left", -1, -1.5, -0.8, 1),
        ("right", 1, 1.5, -0.8, 0),
        ("right", -1, -1.5, 0.8, 1),
    ],
)
def test_all_four_quadrants(
    expected_side: str,
    expected_spin: int,
    ax_amp: float,
    wz_amp: float,
    expected_mot_rev: int,
) -> None:
    baseline = _make_baseline()
    fwd_samples = _make_pulse_samples(ax_amp, wz_amp)
    rev_samples = _make_pulse_samples(-ax_amp, -wz_amp)

    fwd_obs = integrate_pulse(fwd_samples, baseline, 0.8 * expected_spin, active_duration_s=0.25)
    rev_obs = integrate_pulse(rev_samples, baseline, -0.8 * expected_spin, active_duration_s=0.25)

    ident = solve_single_output_pulse(1, fwd_obs, rev_obs, prev_enc_rev=0)
    assert ident.side == expected_side
    assert ident.spin == expected_spin
    assert ident.mot_rev == expected_mot_rev
    assert ident.mot_enc_rev == 0
    assert ident.confidence > 3.0


@pytest.mark.parametrize(
    ("prev_enc_rev", "fwd_enc_sign", "expected_new_enc_rev"),
    [
        (0, -1, 1),  # fresh calibration, encoder inverted -> flip to 1
        (0, 1, 0),   # fresh calibration, encoder aligned -> keep 0
        (1, 1, 1),   # re-calibration with MOTn_ENC_REV=1 already aligned -> keep 1 (idempotent)
        (1, -1, 0),  # re-calibration with MOTn_ENC_REV=1 still inverted -> flip back to 0
    ],
)
def test_encoder_polarity_idempotent(
    prev_enc_rev: int,
    fwd_enc_sign: int,
    expected_new_enc_rev: int,
) -> None:
    baseline = _make_baseline()
    # Left wheel physical forward (ax > 0, wz > 0 -> spin = +1)
    fwd = integrate_pulse(_make_pulse_samples(1.4, 0.7), baseline, 0.6 * fwd_enc_sign, active_duration_s=0.25)
    rev = integrate_pulse(_make_pulse_samples(-1.4, -0.7), baseline, -0.6 * fwd_enc_sign, active_duration_s=0.25)

    ident = solve_single_output_pulse(2, fwd, rev, prev_enc_rev=prev_enc_rev)
    assert ident.mot_enc_rev == expected_new_enc_rev


def test_lidar_translation_corroboration_and_disagreement() -> None:
    rng = random.Random(7)
    noisy_stat = [(0.5 * rng.uniform(-1, 1), 0.002 * rng.uniform(-1, 1)) for _ in range(30)]
    baseline = estimate_stationary_baseline(noisy_stat)

    # Weak IMU dv_x due to high ax noise, but strong LiDAR translation +0.025 m corroborates forward spin.
    fwd = integrate_pulse(
        _make_pulse_samples(0.3, 0.8, bias_ax=0.0, bias_wz=0.0),
        baseline,
        0.5,
        active_duration_s=0.25,
        lidar_dx=0.025,
    )
    rev = integrate_pulse(
        _make_pulse_samples(-0.3, -0.8, bias_ax=0.0, bias_wz=0.0),
        baseline,
        -0.5,
        active_duration_s=0.25,
        lidar_dx=-0.025,
    )
    ident = solve_single_output_pulse(1, fwd, rev)
    assert ident.side == "left"
    assert ident.spin == 1

    # LiDAR disagrees with IMU dv_x -> pulse_disagreement
    bad_fwd = integrate_pulse(
        _make_pulse_samples(1.2, 0.8, bias_ax=0.0, bias_wz=0.0),
        baseline,
        0.5,
        active_duration_s=0.25,
        lidar_dx=-0.03,
    )
    with pytest.raises(MotorIdError) as exc:
        solve_single_output_pulse(1, bad_fwd, rev)
    assert exc.value.code == "pulse_disagreement"


def test_rejections_low_confidence_disagreement_and_dead_encoder() -> None:
    baseline = _make_baseline()
    good_fwd = integrate_pulse(_make_pulse_samples(1.5, 0.8), baseline, 0.7, active_duration_s=0.25)
    good_rev = integrate_pulse(_make_pulse_samples(-1.5, -0.8), baseline, -0.7, active_duration_s=0.25)

    # Low confidence (near-zero motion)
    weak = integrate_pulse(_make_pulse_samples(0.001, 0.0005), baseline, 0.7, active_duration_s=0.25)
    with pytest.raises(MotorIdError) as exc_low:
        solve_single_output_pulse(1, weak, good_rev)
    assert exc_low.value.code == "low_confidence"

    # Dead encoder
    dead_enc = integrate_pulse(_make_pulse_samples(1.5, 0.8), baseline, 0.002, active_duration_s=0.25)
    with pytest.raises(MotorIdError) as exc_enc:
        solve_single_output_pulse(1, dead_enc, good_rev)
    assert exc_enc.value.code == "no_encoder_motion"

    # Forward/return side disagreement (return looks like right wheel instead of left)
    wrong_side_rev = integrate_pulse(_make_pulse_samples(-1.5, 0.8), baseline, -0.7, active_duration_s=0.25)
    with pytest.raises(MotorIdError) as exc_side:
        solve_single_output_pulse(1, good_fwd, wrong_side_rev)
    assert exc_side.value.code == "pulse_disagreement"

    # Forward/return encoder sign did not flip
    same_sign_rev = integrate_pulse(_make_pulse_samples(-1.5, -0.8), baseline, 0.7, active_duration_s=0.25)
    with pytest.raises(MotorIdError) as exc_esig:
        solve_single_output_pulse(1, good_fwd, same_sign_rev)
    assert exc_esig.value.code == "pulse_disagreement"


def test_4wd_assignment_and_invalid_side_counts() -> None:
    idents_4wd = [
        OutputIdentification(1, "left", 1, 0, 0, 10.0, 0.3, 0.2, 0.5),
        OutputIdentification(2, "right", -1, 1, 1, 10.0, -0.3, 0.2, -0.5),
        OutputIdentification(3, "left", 1, 0, 0, 10.0, 0.3, 0.2, 0.5),
        OutputIdentification(4, "right", 1, 0, 0, 10.0, 0.3, -0.2, 0.5),
    ]
    proposed = solve_motor_assignment(FRAME_SKID_4WD, idents_4wd, front_left=3, front_right=4)
    assert proposed["WHL_LEFT_OUT"] == 3
    assert proposed["WHL_REAR_L_OUT"] == 1
    assert proposed["WHL_RIGHT_OUT"] == 4
    assert proposed["WHL_REAR_R_OUT"] == 2
    assert proposed["MOT2_REV"] == 1
    assert proposed["MOT2_ENC_REV"] == 1

    # Invalid 2WD with two left wheels
    two_lefts = [
        OutputIdentification(1, "left", 1, 0, 0, 10.0, 0.3, 0.2, 0.5),
        OutputIdentification(2, "left", 1, 0, 0, 10.0, 0.3, 0.2, 0.5),
    ]
    with pytest.raises(MotorIdError) as exc:
        solve_motor_assignment(FRAME_DIFF_2WD, two_lefts)
    assert exc.value.code == "invalid_assignment"


def test_bench_solver() -> None:
    ident = solve_bench_output(1, "right", -1, enc_delta=0.45, prev_enc_rev=0)
    assert ident.mot_rev == 1
    assert ident.mot_enc_rev == 1  # spin=-1 but enc_delta=+0.45 -> inverted

    with pytest.raises(MotorIdError) as exc:
        solve_bench_output(1, "left", 1, enc_delta=0.001)
    assert exc.value.code == "no_encoder_motion"


# --- Mock Transport + CalibrationSession Tests ---


@dataclass
class _FakeImuMsg:
    accel: tuple[float, float, float]
    gyro: tuple[float, float, float]
    device_instance: int = 0


@dataclass
class _FakeEncoderMsg:
    angle: tuple[float, float, float, float]


@dataclass
class _FakeStatusMsg:
    armed: bool


class _MockMotorTransport:
    def __init__(
        self,
        *,
        frame_type: int = FRAME_DIFF_2WD,
        swapped_2wd: bool = False,
        reversed_motors: set[int] | None = None,
        reversed_encoders: set[int] | None = None,
        encoder_wiring: dict[int, int] | None = None,
        weak_imu: bool = False,
        mag_valid: bool = False,
    ) -> None:
        self.params: dict[str, int | float] = {
            "SENS_BOARD_ROT": 0,
            "FRAME_TYPE": frame_type,
            "WHL_RADIUS": 0.08,
            "WHL_TRACK": 0.30,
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
            "CAL_GYR_XOFF": 0.0,
            "CAL_GYR_YOFF": 0.0,
            "CAL_GYR_ZOFF": 0.0,
            "CAL_ACC_XOFF": 0.0,
            "CAL_ACC_YOFF": 0.0,
            "CAL_ACC_ZOFF": 0.0,
            "CAL_ACC_XSCALE": 1.0,
            "CAL_ACC_YSCALE": 1.0,
            "CAL_ACC_ZSCALE": 1.0,
            "CAL_MAG_XOFF": 0.0,
            "CAL_MAG_YOFF": 0.0,
            "CAL_MAG_ZOFF": 0.0,
            "CAL_MAG_XSCALE": 1.0,
            "CAL_MAG_YSCALE": 1.0,
            "CAL_MAG_ZSCALE": 1.0,
            "SENS_TRIM_ROLL": 0.0,
            "SENS_TRIM_PITCH": 0.0,
            "SENS_TRIM_YAW": 0.0,
            "RC1_MIN": 1000.0,
            "RC1_TRIM": 1500.0,
            "RC1_MAX": 2000.0,
            "RC1_REV": 0,
            "RC2_MIN": 1000.0,
            "RC2_TRIM": 1500.0,
            "RC2_MAX": 2000.0,
            "RC2_REV": 0,
            "RC3_MIN": 1000.0,
            "RC3_TRIM": 1500.0,
            "RC3_MAX": 2000.0,
            "RC3_REV": 0,
            "RC4_MIN": 1000.0,
            "RC4_TRIM": 1500.0,
            "RC4_MAX": 2000.0,
            "RC4_REV": 0,
            "RC_MAP_VX": 2,
            "RC_MAP_YAW": 1,
        }
        fps = compute_all_mcu_fingerprints(self.params)
        self.params["CAL_GYR_FP"] = fps["CAL_GYR_FP"]
        self.params["CAL_ACC_FP"] = fps["CAL_ACC_FP"]
        self.params["CAL_TRIM_FP"] = fps["CAL_TRIM_FP"]
        self.params["CAL_MAG_FP"] = fps["CAL_MAG_FP"] if mag_valid else 0
        self.params["CAL_MOT_FP"] = 0
        self.params["CAL_RC_FP"] = 0

        self.swapped_2wd = swapped_2wd
        self.reversed_motors = reversed_motors or set()
        self.reversed_encoders = reversed_encoders or set()
        self.encoder_wiring = encoder_wiring or {}
        self.weak_imu = weak_imu
        self.mode = "STANDBY"
        self.armed = False
        self.arm_history: list[bool] = []
        self.callbacks: dict[str, list[Any]] = {
            "imu": [],
            "wheel_encoders": [],
            "vehicle_status": [],
        }
        self.hw_angles = [0.0, 0.0, 0.0, 0.0]
        self._active_ax = 0.0
        self._active_wz = 0.0

    def list_params(self) -> dict[str, int | float]:
        return dict(self.params)

    def get_param(self, name: str) -> int | float:
        return self.params[name]

    def set_param(self, name: str, value: int | float) -> None:
        self.params[name] = value

    def wait_flash_saved(self, timeout_s: float = 5.0) -> bool:
        return True

    def subscribe_telemetry(self, topic: str, callback: Any) -> None:
        self.callbacks.setdefault(topic, []).append(callback)

    def set_mode(self, mode_name: str) -> None:
        self.mode = mode_name

    def arm(self, armed: bool) -> None:
        self.armed = armed
        if not armed:
            self._active_ax = 0.0
            self._active_wz = 0.0
        self.arm_history.append(armed)
        for cb in self.callbacks["vehicle_status"]:
            cb(_FakeStatusMsg(armed=armed))

    def send_actuator_pulse(self, output_index: int, duty: float, duration_ms: int) -> None:
        assert self.mode == "TEST"
        assert self.armed
        # Determine physical side
        if self.swapped_2wd:
            side = "right" if output_index == 1 else "left"
        else:
            side = "left" if output_index in (1, 3) else "right"
        motor_sign = -1.0 if output_index in self.reversed_motors else 1.0
        duty_sign = 1.0 if duty >= 0 else -1.0
        phys_spin = duty_sign * motor_sign

        hw_enc_ch = self.encoder_wiring.get(output_index, output_index)
        enc_sign = -1.0 if hw_enc_ch in self.reversed_encoders else 1.0
        self.hw_angles[hw_enc_ch - 1] += 0.6 * phys_spin * enc_sign

        if self.weak_imu:
            self._active_ax = 0.0
            self._active_wz = 0.0
        else:
            self._active_ax = 1.6 * phys_spin
            self._active_wz = (0.9 * phys_spin) if side == "left" else (-0.9 * phys_spin)

    def send_body_velocity(self, vx: float, yaw_rate: float) -> None:
        pass

    def poll(self, timeout_s: float = 0.05) -> None:
        mapped = []
        for slot in range(4):
            ch = int(self.params.get(f"MOT{slot + 1}_ENC_CH", slot + 1))
            rev = -1.0 if int(self.params.get(f"MOT{slot + 1}_ENC_REV", 0)) else 1.0
            mapped.append(self.hw_angles[ch - 1] * rev)
        for cb in self.callbacks["wheel_encoders"]:
            cb(_FakeEncoderMsg(angle=tuple(mapped)))
        for cb in self.callbacks["imu"]:
            cb(_FakeImuMsg(accel=(self._active_ax, 0.0, -9.80665), gyro=(0.0, 0.0, self._active_wz)))


def test_session_bench_mode_and_mag_warning() -> None:
    transport = _MockMotorTransport(reversed_motors={2}, reversed_encoders={1}, mag_valid=False)
    session = CalibrationSession(transport)
    register_motor_routines(session)
    session.sync()

    # Start without mode option -> interactive mode selection prompt + mag_3d warning
    e1 = session.dispatch(StartStep("motor_id", options={"duration_ms": 50, "coastdown_s": 0.02}))
    prompts = [e for e in e1 if isinstance(e, PromptUser)]
    assert len(prompts) == 1
    assert prompts[0].prompt_id == "select_mode"
    assert "mag_3d" in prompts[0].message

    # Choose bench mode -> pulses output 1
    e2 = session.dispatch(ConfirmPrompt("motor_id", prompts[0].prompt_id, "bench"))
    p2 = [e for e in e2 if isinstance(e, PromptUser)][0]
    assert p2.prompt_id == "bench_confirm_1"
    # Output 1 is left forward, encoder 1 was reversed -> MOT1_ENC_REV=1
    e3 = session.dispatch(ConfirmPrompt("motor_id", p2.prompt_id, "left_fwd"))
    p3 = [e for e in e3 if isinstance(e, PromptUser)][0]
    assert p3.prompt_id == "bench_confirm_2"

    # Output 2 is right reverse (motor 2 reversed), encoder 2 aligned -> MOT2_REV=1, MOT2_ENC_REV=0
    e4 = session.dispatch(ConfirmPrompt("motor_id", p3.prompt_id, "right_rev"))
    previews = [e for e in e4 if isinstance(e, PreviewResult)]
    assert len(previews) == 1
    assert previews[0].proposed_params == {
        "WHL_LEFT_OUT": 1,
        "WHL_RIGHT_OUT": 2,
        "MOT1_REV": 0,
        "MOT1_ENC_REV": 1,
        "MOT1_ENC_CH": 1,
        "MOT2_REV": 1,
        "MOT2_ENC_REV": 0,
        "MOT2_ENC_CH": 2,
    }
    # Zero MCU writes before CommitResult
    assert transport.params["CAL_MOT_FP"] == 0
    assert transport.params["MOT1_ENC_REV"] == 0

    e5 = session.dispatch(CommitResult("motor_id"))
    assert not any(isinstance(e, Error) for e in e5)
    assert session.dag.state("motor_id") == StepState.VALID
    assert transport.params["MOT1_ENC_REV"] == 1
    assert transport.params["MOT2_REV"] == 1
    assert transport.params["CAL_MOT_FP"] != 0
    assert transport.arm_history[-1] is False


def test_session_floor_fallback_to_bench_on_low_confidence() -> None:
    transport = _MockMotorTransport(weak_imu=True, mag_valid=True)
    session = CalibrationSession(transport)
    register_motor_routines(session)
    session.sync()

    evs = session.dispatch(
        StartStep(
            "motor_id",
            options={
                "mode": "floor",
                "duration_ms": 50,
                "coastdown_s": 0.02,
                "inter_gap_s": 0.0,
                "baseline_samples": 10,
            },
        )
    )
    prompts = [e for e in evs if isinstance(e, PromptUser)]
    assert len(prompts) == 1
    assert prompts[0].prompt_id == "fallback_bench"
    assert transport.armed is False

    # Switch to bench mode cleanly
    evs2 = session.dispatch(ConfirmPrompt("motor_id", prompts[0].prompt_id, "bench"))
    assert any(isinstance(e, PromptUser) and e.prompt_id == "bench_confirm_1" for e in evs2)


def test_select_active_encoder_and_duplicate_rejection() -> None:
    # Output 1 causes encoder slot 1 (hw ch 2) to move forward/back while slot 0 barely drifts.
    sel = select_active_encoder(
        1,
        fwd_deltas=[-0.05, 0.85, 0.0, 0.0],
        rev_deltas=[-0.03, -0.82, 0.0, 0.0],
        initial_enc_channels=[1, 2, 3, 4],
        initial_enc_revs=[0, 1, 0, 0],
    )
    assert sel.hw_channel == 2
    assert sel.prev_enc_rev == 1
    assert sel.fwd_delta == pytest.approx(0.85)
    assert sel.rev_delta == pytest.approx(-0.82)

    dup = [
        OutputIdentification(1, "left", 1, 0, 0, 10.0, 0.3, 0.2, 0.5, mot_enc_ch=2),
        OutputIdentification(2, "right", 1, 0, 0, 10.0, 0.3, -0.2, 0.5, mot_enc_ch=2),
    ]
    with pytest.raises(MotorIdError) as exc:
        solve_motor_assignment(FRAME_DIFF_2WD, dup)
    assert exc.value.code == "duplicate_encoder_channel"


def test_session_floor_cross_wired_encoders_and_idempotent_recal() -> None:
    # Physical setup: output 1 drives RIGHT wheel with hardware encoder 2 (reversed),
    # output 2 drives LEFT wheel with hardware encoder 1 (normal).
    transport = _MockMotorTransport(
        swapped_2wd=True,
        reversed_motors={1},
        reversed_encoders={2},
        encoder_wiring={1: 2, 2: 1},
        mag_valid=True,
    )
    session = CalibrationSession(transport)
    register_motor_routines(session)
    session.sync()

    opts = {
        "mode": "floor",
        "duration_ms": 50,
        "coastdown_s": 0.02,
        "inter_gap_s": 0.0,
        "baseline_samples": 10,
    }
    evs = session.dispatch(StartStep("motor_id", options=opts))
    previews = [e for e in evs if isinstance(e, PreviewResult)]
    assert len(previews) == 1
    expected = {
        "WHL_LEFT_OUT": 2,
        "WHL_RIGHT_OUT": 1,
        "MOT1_REV": 1,
        "MOT1_ENC_REV": 1,
        "MOT1_ENC_CH": 2,
        "MOT2_REV": 0,
        "MOT2_ENC_REV": 0,
        "MOT2_ENC_CH": 1,
    }
    assert previews[0].proposed_params == expected
    session.dispatch(CommitResult("motor_id"))
    assert transport.params["MOT1_ENC_CH"] == 2
    assert transport.params["MOT2_ENC_CH"] == 1
    assert transport.params["MOT1_ENC_REV"] == 1
    assert transport.params["MOT2_ENC_REV"] == 0

    # Re-running motor_id with MOT1_ENC_CH=2, MOT2_ENC_CH=1 active must be 100% idempotent.
    evs2 = session.dispatch(StartStep("motor_id", options=opts))
    previews2 = [e for e in evs2 if isinstance(e, PreviewResult)]
    assert len(previews2) == 1
    assert previews2[0].proposed_params == expected
