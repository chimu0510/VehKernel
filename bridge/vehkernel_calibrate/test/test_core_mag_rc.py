# SPDX-License-Identifier: GPL-3.0-or-later
"""Seam A pure-Python tests for math_mag, math_rc, and mag_rc routines (zero ROS2)."""

from __future__ import annotations

import math
import random
from types import SimpleNamespace

import pytest

from vehkernel_calibrate.core.dag import StepState
from vehkernel_calibrate.core.fingerprint import compute_all_mcu_fingerprints
from vehkernel_calibrate.core.inversion import AxisCalibration, TrimDeg, to_body_frame
from vehkernel_calibrate.core.math_mag import (
    MagCalibrationError,
    OctantCoverageTracker,
    solve_mag_3d,
)
from vehkernel_calibrate.core.math_rc import (
    RcCalibrationError,
    solve_rc_calibration,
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
from vehkernel_calibrate.routines.mag_rc import register_mag_rc_routines


def _synthetic_ellipsoid_samples(
    *,
    offset: tuple[float, float, float] = (15.0, -12.0, 8.0),
    distort_scale: tuple[float, float, float] = (1.12, 0.90, 1.04),
    field_ut: float = 42.4,
    noise_ut: float = 0.2,
    n_samples: int = 240,
    seed: int = 42,
) -> list[tuple[float, float, float]]:
    rng = random.Random(seed)
    samples: list[tuple[float, float, float]] = []
    # Fibonacci sphere distribution across all 8 octants
    golden = (1.0 + math.sqrt(5.0)) / 2.0
    for i in range(n_samples):
        z_unit = 1.0 - 2.0 * (i + 0.5) / n_samples
        r_xy = math.sqrt(max(0.0, 1.0 - z_unit * z_unit))
        phi = 2.0 * math.pi * i / golden
        x_unit = r_xy * math.cos(phi)
        y_unit = r_xy * math.sin(phi)

        rx = field_ut * x_unit * distort_scale[0] + offset[0] + rng.gauss(0.0, noise_ut)
        ry = field_ut * y_unit * distort_scale[1] + offset[1] + rng.gauss(0.0, noise_ut)
        rz = field_ut * z_unit * distort_scale[2] + offset[2] + rng.gauss(0.0, noise_ut)
        samples.append((rx, ry, rz))
    return samples


def test_octant_tracker_handles_hard_iron_offset() -> None:
    samples = _synthetic_ellipsoid_samples(offset=(120.0, -85.0, 50.0), noise_ut=0.0)
    tracker = OctantCoverageTracker(min_samples_per_octant=5)
    tracker.add_samples(samples)
    status = tracker.status()
    assert status.covered_count == 8
    assert status.progress == pytest.approx(1.0)
    assert all(c >= 5 for c in status.counts)


def test_mag_3d_recovers_offset_and_scale_with_noise() -> None:
    offset = (18.5, -14.0, 9.2)
    distort = (1.12, 0.88, 1.05)
    samples = _synthetic_ellipsoid_samples(offset=offset, distort_scale=distort, noise_ut=0.25)

    fit = solve_mag_3d(samples)
    assert fit.octant_status.covered_count == 8
    assert fit.offset[0] == pytest.approx(offset[0], abs=0.5)
    assert fit.offset[1] == pytest.approx(offset[1], abs=0.5)
    assert fit.offset[2] == pytest.approx(offset[2], abs=0.5)

    # Expected normalized calibration scales: mean(distort) / distort_i
    mean_d = sum(distort) / 3.0
    for got, d in zip(fit.scale, distort):
        assert got == pytest.approx(mean_d / d, rel=0.02)

    assert fit.rms_error_fraction < 0.05
    assert 20.0 <= fit.mean_radius_ut <= 70.0


def test_mag_3d_refuses_insufficient_octants() -> None:
    # A flat horizontal circle only spans 4 octants (all samples share z ~ 8.0)
    partial = [
        (15.0 + 40.0 * math.cos(2.0 * math.pi * i / 80.0), -12.0 + 40.0 * math.sin(2.0 * math.pi * i / 80.0), 8.0)
        for i in range(80)
    ]
    with pytest.raises(MagCalibrationError) as exc_info:
        solve_mag_3d(partial)
    assert exc_info.value.code == "insufficient_octant_coverage"


def test_mag_3d_refuses_bad_fit_residual() -> None:
    samples = _synthetic_ellipsoid_samples(noise_ut=6.0, seed=7)
    with pytest.raises(MagCalibrationError) as exc_info:
        solve_mag_3d(samples)
    assert exc_info.value.code in ("fit_residual_too_high", "non_ellipsoid", "degenerate_ellipsoid")


def test_mag_3d_refuses_out_of_range_field() -> None:
    too_weak = _synthetic_ellipsoid_samples(field_ut=10.0, noise_ut=0.05)
    with pytest.raises(MagCalibrationError) as exc_low:
        solve_mag_3d(too_weak)
    assert exc_low.value.code == "field_magnitude_out_of_range"

    too_strong = _synthetic_ellipsoid_samples(field_ut=95.0, noise_ut=0.1)
    with pytest.raises(MagCalibrationError) as exc_high:
        solve_mag_3d(too_strong)
    assert exc_high.value.code == "field_magnitude_out_of_range"


def test_rc_solver_recovers_trims_asymmetric_bounds_swapped_and_reversed_axes() -> None:
    trims = (0.04, -0.06, 0.02, -0.03)
    centre = [
        (trims[0] + 0.005, trims[1] - 0.004, trims[2] + 0.002, trims[3] - 0.003),
        (trims[0] - 0.005, trims[1] + 0.004, trims[2] - 0.002, trims[3] + 0.003),
        trims,
        trims,
        trims,
    ]
    mins = (-0.82, -0.95, -0.78, -0.90)
    maxs = (0.91, 0.74, 0.88, 0.85)
    sweep = [mins, maxs, trims]

    # Swap: forward -> axis 4 (reversed), right -> axis 1 (normal)
    forward = [
        (trims[0], trims[1], trims[2], -0.80),
        (trims[0], trims[1], trims[2], -0.85),
    ]
    right = [
        (0.82, trims[1], trims[2], trims[3]),
        (0.86, trims[1], trims[2], trims[3]),
    ]

    fit = solve_rc_calibration(centre, sweep, forward, right)
    assert fit.trims == pytest.approx(trims, abs=1e-6)
    assert fit.mins == pytest.approx(mins, abs=1e-6)
    assert fit.maxs == pytest.approx(maxs, abs=1e-6)
    assert fit.map_vx == 4
    assert fit.map_yaw == 1
    assert fit.revs == (0, 0, 0, 1)


def test_rc_solver_refuses_same_axis_collision() -> None:
    trims = (0.0, 0.0, 0.0, 0.0)
    centre = [trims] * 6
    sweep = [(-1.0, -1.0, -1.0, -1.0), (1.0, 1.0, 1.0, 1.0)]
    forward = [(0.0, 0.8, 0.0, 0.0)] * 3
    right = [(0.0, -0.8, 0.0, 0.0)] * 3

    with pytest.raises(RcCalibrationError) as exc_info:
        solve_rc_calibration(centre, sweep, forward, right)
    assert exc_info.value.code == "axis_mapping_collision"


def test_rc_solver_refuses_small_deflection() -> None:
    trims = (0.0, 0.0, 0.0, 0.0)
    centre = [trims] * 6
    sweep = [(-1.0, -1.0, -1.0, -1.0), (1.0, 1.0, 1.0, 1.0)]
    forward = [(0.0, 0.1, 0.0, 0.0)] * 3
    right = [(0.0, 0.0, 0.8, 0.0)] * 3

    with pytest.raises(RcCalibrationError) as exc_info:
        solve_rc_calibration(centre, sweep, forward, right)
    assert exc_info.value.code == "deflection_too_small"


class _MockTransport:
    def __init__(self, params: dict[str, int | float]) -> None:
        self.params = dict(params)
        self.callbacks: dict[str, list] = {"mag": [], "manual_control_input": []}
        self.writes: list[tuple[str, int | float]] = []

    def list_params(self) -> dict[str, int | float]:
        return dict(self.params)

    def get_param(self, name: str) -> int | float:
        return self.params[name]

    def set_param(self, name: str, value: int | float) -> None:
        self.params[name] = value
        self.writes.append((name, value))

    def subscribe_telemetry(self, topic: str, callback) -> None:
        self.callbacks.setdefault(topic, []).append(callback)

    def poll(self, timeout_s: float = 0.05) -> None:
        return None

    def wait_flash_saved(self, timeout_s: float = 5.0) -> bool:
        return True

    def emit(self, topic: str, msg: object) -> None:
        for cb in self.callbacks.get(topic, []):
            cb(msg)


def _base_mcu_params() -> dict[str, int | float]:
    params: dict[str, int | float] = {
        "SENS_BOARD_ROT": 0,
        "FRAME_TYPE": 0,
        "WHL_RADIUS": 0.05,
        "WHL_TRACK": 0.30,
        "SENS_TRIM_ROLL": 1.5,
        "SENS_TRIM_PITCH": -1.0,
        "SENS_TRIM_YAW": 2.0,
        "CAL_MAG_XOFF": 4.0,
        "CAL_MAG_YOFF": -3.0,
        "CAL_MAG_ZOFF": 2.0,
        "CAL_MAG_XSCALE": 1.05,
        "CAL_MAG_YSCALE": 0.95,
        "CAL_MAG_ZSCALE": 1.02,
        "CAL_GYR_XOFF": 0.0,
        "CAL_GYR_YOFF": 0.0,
        "CAL_GYR_ZOFF": 0.0,
        "CAL_ACC_XOFF": 0.0,
        "CAL_ACC_YOFF": 0.0,
        "CAL_ACC_ZOFF": 0.0,
        "CAL_ACC_XSCALE": 1.0,
        "CAL_ACC_YSCALE": 1.0,
        "CAL_ACC_ZSCALE": 1.0,
        "WHL_LEFT_OUT": 1,
        "WHL_RIGHT_OUT": 2,
        "WHL_REAR_L_OUT": 0,
        "WHL_REAR_R_OUT": 0,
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
        "CAL_GYR_FP": 0,
        "CAL_ACC_FP": 0,
        "CAL_TRIM_FP": 0,
        "CAL_MAG_FP": 0,
        "CAL_MOT_FP": 0,
        "CAL_RC_FP": 0,
    }
    return params


def test_mag_3d_routine_inverts_existing_cal_and_commits() -> None:
    params = _base_mcu_params()
    transport = _MockTransport(params)
    session = CalibrationSession(transport)
    register_mag_rc_routines(session)
    session.sync()

    true_offset = (12.0, -8.0, 5.0)
    true_distort = (1.10, 0.92, 1.00)
    raw_samples = _synthetic_ellipsoid_samples(offset=true_offset, distort_scale=true_distort, noise_ut=0.1)

    old_cal = AxisCalibration(
        offset=(params["CAL_MAG_XOFF"], params["CAL_MAG_YOFF"], params["CAL_MAG_ZOFF"]),
        scale=(params["CAL_MAG_XSCALE"], params["CAL_MAG_YSCALE"], params["CAL_MAG_ZSCALE"]),
    )
    old_trim = TrimDeg(
        roll=params["SENS_TRIM_ROLL"],
        pitch=params["SENS_TRIM_PITCH"],
        yaw=params["SENS_TRIM_YAW"],
    )

    events = session.dispatch(StartStep("mag_3d", options={"collect_duration_s": 0.0}))
    assert isinstance(events[0], PromptUser)

    # MCU must not be written before CommitResult
    assert transport.writes == []

    for raw in raw_samples:
        body = to_body_frame(raw, old_cal, old_trim)
        transport.emit("mag", SimpleNamespace(field=body))

    events2 = session.dispatch(ConfirmPrompt("mag_3d", events[0].prompt_id, "ok"))
    previews = [e for e in events2 if isinstance(e, PreviewResult)]
    assert len(previews) == 1
    assert transport.writes == []

    session.dispatch(CommitResult("mag_3d"))
    assert session.dag.state("mag_3d") == StepState.VALID
    assert transport.params["CAL_MAG_XOFF"] == pytest.approx(true_offset[0], abs=0.4)
    assert transport.params["CAL_MAG_YOFF"] == pytest.approx(true_offset[1], abs=0.4)
    assert transport.params["CAL_MAG_ZOFF"] == pytest.approx(true_offset[2], abs=0.4)
    expected_fp = compute_all_mcu_fingerprints(transport.params)["CAL_MAG_FP"]
    assert transport.params["CAL_MAG_FP"] == expected_fp


def test_radio_rc_routine_runs_all_stages_and_commits() -> None:
    params = _base_mcu_params()
    transport = _MockTransport(params)
    session = CalibrationSession(transport)
    register_mag_rc_routines(session)
    session.sync()

    opts = {
        "centre_duration_s": 0.0,
        "sweep_duration_s": 0.0,
        "map_duration_s": 0.0,
    }
    e1 = session.dispatch(StartStep("radio_rc", options=opts))
    assert isinstance(e1[0], PromptUser)
    assert e1[0].prompt_id == "rc_centre"

    for _ in range(6):
        transport.emit("manual_control_input", SimpleNamespace(connected=True, sticks=(0.02, -0.03, 0.01, 0.0)))
    e2 = session.dispatch(ConfirmPrompt("radio_rc", "rc_centre", "ok"))
    assert any(isinstance(e, PromptUser) and e.prompt_id == "rc_sweep" for e in e2)

    transport.emit("manual_control_input", SimpleNamespace(connected=True, sticks=(-0.9, -0.95, -0.85, -0.8)))
    transport.emit("manual_control_input", SimpleNamespace(connected=True, sticks=(0.9, 0.85, 0.95, 0.8)))
    e3 = session.dispatch(ConfirmPrompt("radio_rc", "rc_sweep", "ok"))
    assert any(isinstance(e, PromptUser) and e.prompt_id == "rc_forward" for e in e3)

    transport.emit("manual_control_input", SimpleNamespace(connected=True, sticks=(0.02, -0.85, 0.01, 0.0)))
    e4 = session.dispatch(ConfirmPrompt("radio_rc", "rc_forward", "ok"))
    assert any(isinstance(e, PromptUser) and e.prompt_id == "rc_right" for e in e4)

    transport.emit("manual_control_input", SimpleNamespace(connected=True, sticks=(0.02, -0.03, 0.88, 0.0)))
    e5 = session.dispatch(ConfirmPrompt("radio_rc", "rc_right", "ok"))
    assert any(isinstance(e, PreviewResult) for e in e5)
    assert not any(isinstance(e, Error) for e in e5)
    assert transport.writes == []

    session.dispatch(CommitResult("radio_rc"))
    assert session.dag.state("radio_rc") == StepState.VALID
    assert transport.params["RC_MAP_VX"] == 2
    assert transport.params["RC2_REV"] == 1
    assert transport.params["RC_MAP_YAW"] == 3
    assert transport.params["RC3_REV"] == 0
    expected_fp = compute_all_mcu_fingerprints(transport.params)["CAL_RC_FP"]
    assert transport.params["CAL_RC_FP"] == expected_fp


def test_rc_solver_ignores_transition_leftover_on_previous_axis() -> None:
    trims = (0.0, 0.0, 0.0, 0.0)
    centre = [trims] * 6
    sweep = [(-1.0, -1.0, -1.0, -1.0), (1.0, 1.0, 1.0, 1.0)]
    forward = [(0.0, 1.0, 0.0, 0.0)] * 10
    # Leftover +1.0 on ch2 right after confirming forward must not tie-break over held +1.0 on ch3.
    right = [(0.0, 1.0, 0.0, 0.0)] * 3 + [(0.0, 0.0, 1.0, 0.0)] * 12

    fit = solve_rc_calibration(centre, sweep, forward, right)
    assert fit.map_vx == 2
    assert fit.map_yaw == 3
    assert fit.revs == (0, 0, 0, 0)


def test_radio_rc_routine_uses_tail_samples_for_mapping() -> None:
    params = _base_mcu_params()
    transport = _MockTransport(params)
    session = CalibrationSession(transport)
    register_mag_rc_routines(session)
    session.sync()

    opts = {
        "centre_duration_s": 0.0,
        "sweep_duration_s": 0.0,
        "map_duration_s": 0.0,
    }
    session.dispatch(StartStep("radio_rc", options=opts))

    for _ in range(6):
        transport.emit("manual_control_input", SimpleNamespace(connected=True, sticks=(0.0, 0.0, 0.0, 0.0)))
    session.dispatch(ConfirmPrompt("radio_rc", "rc_centre", "ok"))

    transport.emit("manual_control_input", SimpleNamespace(connected=True, sticks=(-1.0, -1.0, -1.0, -1.0)))
    transport.emit("manual_control_input", SimpleNamespace(connected=True, sticks=(1.0, 1.0, 1.0, 1.0)))
    session.dispatch(ConfirmPrompt("radio_rc", "rc_sweep", "ok"))

    for _ in range(20):
        transport.emit("manual_control_input", SimpleNamespace(connected=True, sticks=(0.0, 1.0, 0.0, 0.0)))
    session.dispatch(ConfirmPrompt("radio_rc", "rc_forward", "ok"))

    # Even with many leftover ch2=+1.0 frames before the user switches to ch3=+1.0, tail slicing selects ch3.
    for _ in range(30):
        transport.emit("manual_control_input", SimpleNamespace(connected=True, sticks=(0.0, 1.0, 0.0, 0.0)))
    for _ in range(15):
        transport.emit("manual_control_input", SimpleNamespace(connected=True, sticks=(0.0, 0.0, 1.0, 0.0)))
    events = session.dispatch(ConfirmPrompt("radio_rc", "rc_right", "ok"))
    assert not any(isinstance(e, Error) for e in events)
    previews = [e for e in events if isinstance(e, PreviewResult)]
    assert len(previews) == 1
    assert previews[0].proposed_params["RC_MAP_VX"] == 2
    assert previews[0].proposed_params["RC_MAP_YAW"] == 3
    assert previews[0].proposed_params["RC2_REV"] == 0
    assert previews[0].proposed_params["RC3_REV"] == 0


def test_extract_mag_field_converts_ros2_flu_tesla_to_frd_ut() -> None:
    from vehkernel_calibrate.routines.mag_rc import _extract_mag_field

    ros_msg = SimpleNamespace(
        magnetic_field=SimpleNamespace(x=25.0e-6, y=-10.0e-6, z=-40.0e-6),
    )
    field = _extract_mag_field(ros_msg)
    assert field == pytest.approx((25.0, 10.0, 40.0))
