# SPDX-License-Identifier: GPL-3.0-or-later
"""Pure-Python motor identification math solvers (ADR-0030, spec 0019).

Standard library only (zero ROS2 or numpy imports).
All IMU quantities are in MCU body FRD (x forward, y right, z down).
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

FRAME_DIFF_2WD = 0
FRAME_SKID_4WD = 1

DEFAULT_MIN_CONFIDENCE = 3.0
DEFAULT_MIN_ENC_DELTA = 0.05
DEFAULT_MIN_LIDAR_DX = 0.005


class MotorIdError(ValueError):
    """Structured error raised when motor identification fails a physical or SNR check."""

    def __init__(self, code: str, message: str) -> None:
        self.code = code
        super().__init__(message)


@dataclass(frozen=True)
class StationaryBaseline:
    """Stationary IMU accelerometer-X and gyro-Z bias and noise estimates (FRD)."""

    bias_ax: float
    bias_wz: float
    sigma_ax: float
    sigma_wz: float
    sample_count: int


@dataclass(frozen=True)
class PulseWindowSample:
    """Single timestamped IMU sample during an actuator pulse window (FRD)."""

    t_s: float
    ax: float
    wz: float


@dataclass(frozen=True)
class PulseObservation:
    """Integrated physical response and SNR confidence for one actuator pulse."""

    dv_x: float
    delta_yaw: float
    enc_delta: float
    snr_ax: float
    snr_wz: float
    confidence: float
    lidar_dx: float | None = None


@dataclass(frozen=True)
class OutputIdentification:
    """Identified wheel side, forward spin polarity, and encoder binding for one output."""

    output_index: int
    side: str
    spin: int
    mot_rev: int
    mot_enc_rev: int
    confidence: float
    dv_x: float
    delta_yaw: float
    enc_delta: float
    mot_enc_ch: int | None = None


@dataclass(frozen=True)
class SelectedEncoder:
    """Encoder channel detected from motion during a motor output pulse."""

    slot_index: int
    hw_channel: int
    prev_enc_rev: int
    fwd_delta: float
    rev_delta: float | None = None


def select_active_encoder(
    output_index: int,
    fwd_deltas: Sequence[float],
    *,
    rev_deltas: Sequence[float] | None = None,
    initial_enc_channels: Sequence[int] | None = None,
    initial_enc_revs: Sequence[int] | None = None,
    min_enc_delta: float = DEFAULT_MIN_ENC_DELTA,
) -> SelectedEncoder:
    """Selects the hardware encoder channel that moved most during an output pulse.

    Reads all available wheel_encoders slots so motor outputs can be dynamically
    bound to their physical encoder channel even when motor and encoder cables
    are wired to different board indices.
    """
    n = len(fwd_deltas)
    if n == 0:
        raise MotorIdError("no_encoder_motion", f"Output {output_index}: no encoder telemetry available")
    if rev_deltas is not None and len(rev_deltas) != n:
        raise MotorIdError("no_encoder_motion", f"Output {output_index}: mismatched encoder slot counts")

    channels = (
        [int(c) for c in initial_enc_channels]
        if initial_enc_channels is not None
        else [i + 1 for i in range(n)]
    )
    revs = (
        [int(r) for r in initial_enc_revs]
        if initial_enc_revs is not None
        else [0 for _ in range(n)]
    )

    if rev_deltas is None:
        best_slot = max(range(n), key=lambda i: abs(fwd_deltas[i]))
        best_fwd = float(fwd_deltas[best_slot])
        if abs(best_fwd) < min_enc_delta:
            raise MotorIdError(
                "no_encoder_motion",
                f"Output {output_index}: largest encoder delta {best_fwd:.4f} rad "
                f"(ch {channels[best_slot]}) below threshold {min_enc_delta:.4f} rad",
            )
        return SelectedEncoder(
            slot_index=best_slot,
            hw_channel=channels[best_slot],
            prev_enc_rev=revs[best_slot],
            fwd_delta=best_fwd,
            rev_delta=None,
        )

    # Prefer channels that actually reversed direction on the return pulse; fall
    # back to the largest-motion channel so the caller reports a clear disagreement.
    reversing_slots = [
        i
        for i in range(n)
        if abs(fwd_deltas[i]) >= min_enc_delta
        and abs(rev_deltas[i]) >= min_enc_delta
        and fwd_deltas[i] * rev_deltas[i] < 0.0
    ]
    candidates = reversing_slots if reversing_slots else list(range(n))
    best_slot = max(candidates, key=lambda i: abs(fwd_deltas[i]) + abs(rev_deltas[i]))
    best_fwd = float(fwd_deltas[best_slot])
    best_rev = float(rev_deltas[best_slot])
    if abs(best_fwd) < min_enc_delta or abs(best_rev) < min_enc_delta:
        raise MotorIdError(
            "no_encoder_motion",
            f"Output {output_index}: encoder delta too small on ch {channels[best_slot]} "
            f"(fwd={best_fwd:.4f}, rev={best_rev:.4f}, min={min_enc_delta:.4f})",
        )
    return SelectedEncoder(
        slot_index=best_slot,
        hw_channel=channels[best_slot],
        prev_enc_rev=revs[best_slot],
        fwd_delta=best_fwd,
        rev_delta=best_rev,
    )


def estimate_stationary_baseline(
    samples: Sequence[tuple[float, float]],
    *,
    min_samples: int = 5,
) -> StationaryBaseline:
    """Estimates stationary (ax, wz) bias and noise std in FRD."""
    n = len(samples)
    if n < min_samples:
        raise MotorIdError(
            "insufficient_samples",
            f"Need at least {min_samples} stationary samples, got {n}",
        )
    mean_ax = sum(ax for ax, _ in samples) / n
    mean_wz = sum(wz for _, wz in samples) / n
    var_ax = sum((ax - mean_ax) ** 2 for ax, _ in samples) / max(1, n - 1)
    var_wz = sum((wz - mean_wz) ** 2 for _, wz in samples) / max(1, n - 1)
    return StationaryBaseline(
        bias_ax=mean_ax,
        bias_wz=mean_wz,
        sigma_ax=max(1e-4, math.sqrt(var_ax)),
        sigma_wz=max(1e-4, math.sqrt(var_wz)),
        sample_count=n,
    )


def _trapezoid(times: Sequence[float], values: Sequence[float]) -> float:
    total = 0.0
    for i in range(1, len(times)):
        dt = times[i] - times[i - 1]
        if dt > 0.0:
            total += 0.5 * (values[i - 1] + values[i]) * dt
    return total


def integrate_pulse(
    samples: Sequence[PulseWindowSample],
    baseline: StationaryBaseline,
    enc_delta: float,
    *,
    active_duration_s: float | None = None,
    lidar_dx: float | None = None,
) -> PulseObservation:
    """Integrates a_x over the active drive window and omega_z over the pulse window."""
    if len(samples) < 2:
        raise MotorIdError(
            "insufficient_samples",
            f"Need at least 2 samples in pulse window, got {len(samples)}",
        )
    ordered = sorted(samples, key=lambda s: s.t_s)
    t0 = ordered[0].t_s
    t_end = ordered[-1].t_s
    total_t = t_end - t0
    if total_t <= 0.0:
        raise MotorIdError("insufficient_samples", "Pulse window duration must be positive")

    if active_duration_s is not None and active_duration_s > 0.0:
        drive_cutoff = t0 + active_duration_s
        drive_samples = [s for s in ordered if s.t_s <= drive_cutoff]
        if len(drive_samples) < 2:
            drive_samples = ordered
    else:
        drive_samples = ordered

    drive_times = [s.t_s for s in drive_samples]
    drive_ax = [s.ax - baseline.bias_ax for s in drive_samples]
    dv_x = _trapezoid(drive_times, drive_ax)
    drive_t = max(1e-4, drive_times[-1] - drive_times[0])

    all_times = [s.t_s for s in ordered]
    all_wz = [s.wz - baseline.bias_wz for s in ordered]
    delta_yaw = _trapezoid(all_times, all_wz)

    # Integral noise std scales as sigma * T / sqrt(N).
    ax_noise = baseline.sigma_ax * drive_t / math.sqrt(len(drive_samples))
    wz_noise = baseline.sigma_wz * total_t / math.sqrt(len(ordered))
    snr_ax = abs(dv_x) / max(1e-6, ax_noise)
    snr_wz = abs(delta_yaw) / max(1e-6, wz_noise)

    confidence = min(snr_ax, snr_wz)
    if lidar_dx is not None and abs(lidar_dx) >= DEFAULT_MIN_LIDAR_DX:
        if dv_x != 0.0 and lidar_dx * dv_x < 0.0:
            confidence = 0.0
        else:
            lidar_snr = abs(lidar_dx) / DEFAULT_MIN_LIDAR_DX * DEFAULT_MIN_CONFIDENCE
            confidence = max(confidence, min(lidar_snr, snr_wz))

    return PulseObservation(
        dv_x=dv_x,
        delta_yaw=delta_yaw,
        enc_delta=float(enc_delta),
        snr_ax=snr_ax,
        snr_wz=snr_wz,
        confidence=confidence,
        lidar_dx=lidar_dx,
    )


def _infer_quadrant(obs: PulseObservation) -> tuple[str, int]:
    if obs.dv_x == 0.0 or obs.delta_yaw == 0.0:
        raise MotorIdError("low_confidence", "Zero dv_x or delta_yaw during pulse")
    spin = 1 if obs.dv_x > 0.0 else -1
    side = "left" if (spin * obs.delta_yaw > 0.0) else "right"
    return side, spin


def solve_single_output_pulse(
    output_index: int,
    fwd: PulseObservation,
    rev: PulseObservation,
    *,
    prev_enc_rev: int = 0,
    mot_enc_ch: int | None = None,
    min_confidence: float = DEFAULT_MIN_CONFIDENCE,
    min_enc_delta: float = DEFAULT_MIN_ENC_DELTA,
) -> OutputIdentification:
    """Identifies side, MOTn_REV, and idempotent MOTn_ENC_REV from forward+return pulses."""
    if fwd.lidar_dx is not None and abs(fwd.lidar_dx) >= DEFAULT_MIN_LIDAR_DX and fwd.lidar_dx * fwd.dv_x < 0.0:
        raise MotorIdError(
            "pulse_disagreement",
            f"Output {output_index}: LiDAR translation ({fwd.lidar_dx:.4f} m) "
            f"disagrees with IMU dv_x ({fwd.dv_x:.4f} m/s)",
        )
    if rev.lidar_dx is not None and abs(rev.lidar_dx) >= DEFAULT_MIN_LIDAR_DX and rev.lidar_dx * rev.dv_x < 0.0:
        raise MotorIdError(
            "pulse_disagreement",
            f"Output {output_index}: LiDAR return translation ({rev.lidar_dx:.4f} m) "
            f"disagrees with IMU dv_x ({rev.dv_x:.4f} m/s)",
        )

    if fwd.confidence < min_confidence or rev.confidence < min_confidence:
        raise MotorIdError(
            "low_confidence",
            f"Output {output_index}: pulse confidence too low "
            f"(fwd={fwd.confidence:.2f}, rev={rev.confidence:.2f}, min={min_confidence:.2f})",
        )

    if abs(fwd.enc_delta) < min_enc_delta or abs(rev.enc_delta) < min_enc_delta:
        raise MotorIdError(
            "no_encoder_motion",
            f"Output {output_index}: encoder delta too small "
            f"(fwd={fwd.enc_delta:.4f}, rev={rev.enc_delta:.4f}, min={min_enc_delta:.4f})",
        )

    fwd_side, fwd_spin = _infer_quadrant(fwd)
    rev_side, rev_spin = _infer_quadrant(rev)

    if rev_side != fwd_side or rev_spin != -fwd_spin:
        raise MotorIdError(
            "pulse_disagreement",
            f"Output {output_index}: forward ({fwd_side}, spin={fwd_spin}) "
            f"and return ({rev_side}, spin={rev_spin}) pulses disagree",
        )

    if fwd.enc_delta * rev.enc_delta >= 0.0:
        raise MotorIdError(
            "pulse_disagreement",
            f"Output {output_index}: encoder delta did not reverse on return pulse "
            f"(fwd={fwd.enc_delta:.4f}, rev={rev.enc_delta:.4f})",
        )

    mot_rev = 0 if fwd_spin == 1 else 1
    need_flip = (fwd.enc_delta * fwd_spin) < 0.0
    mot_enc_rev = int(prev_enc_rev) ^ (1 if need_flip else 0)

    return OutputIdentification(
        output_index=output_index,
        side=fwd_side,
        spin=fwd_spin,
        mot_rev=mot_rev,
        mot_enc_rev=mot_enc_rev,
        confidence=min(fwd.confidence, rev.confidence),
        dv_x=fwd.dv_x,
        delta_yaw=fwd.delta_yaw,
        enc_delta=fwd.enc_delta,
        mot_enc_ch=mot_enc_ch if mot_enc_ch is not None else output_index,
    )


def solve_bench_output(
    output_index: int,
    operator_side: str,
    operator_spin: int,
    enc_delta: float,
    *,
    prev_enc_rev: int = 0,
    mot_enc_ch: int | None = None,
    min_enc_delta: float = DEFAULT_MIN_ENC_DELTA,
) -> OutputIdentification:
    """Solves MOTn_REV, MOTn_ENC_REV, and MOTn_ENC_CH in Bench Calibration."""
    side = operator_side.strip().lower()
    if side not in ("left", "right"):
        raise MotorIdError("invalid_assignment", f"Invalid side '{operator_side}'; expected 'left' or 'right'")
    if operator_spin not in (1, -1):
        raise MotorIdError("invalid_assignment", f"Invalid spin {operator_spin}; expected +1 or -1")
    if abs(enc_delta) < min_enc_delta:
        raise MotorIdError(
            "no_encoder_motion",
            f"Output {output_index}: encoder delta {enc_delta:.4f} rad below threshold {min_enc_delta:.4f} rad",
        )

    mot_rev = 0 if operator_spin == 1 else 1
    need_flip = (enc_delta * operator_spin) < 0.0
    mot_enc_rev = int(prev_enc_rev) ^ (1 if need_flip else 0)
    return OutputIdentification(
        output_index=output_index,
        side=side,
        spin=operator_spin,
        mot_rev=mot_rev,
        mot_enc_rev=mot_enc_rev,
        confidence=1.0,
        dv_x=0.0,
        delta_yaw=0.0,
        enc_delta=float(enc_delta),
        mot_enc_ch=mot_enc_ch if mot_enc_ch is not None else output_index,
    )


def solve_motor_assignment(
    frame_type: int,
    outputs: Sequence[OutputIdentification],
    *,
    front_left: int | None = None,
    front_right: int | None = None,
) -> dict[str, int]:
    """Maps identified outputs to WHL_*_OUT, MOTn_REV, MOTn_ENC_REV, and MOTn_ENC_CH."""
    if frame_type not in (FRAME_DIFF_2WD, FRAME_SKID_4WD):
        raise MotorIdError("invalid_frame_type", f"Unsupported FRAME_TYPE={frame_type}")

    lefts = sorted(o.output_index for o in outputs if o.side == "left")
    rights = sorted(o.output_index for o in outputs if o.side == "right")
    expected_per_side = 1 if frame_type == FRAME_DIFF_2WD else 2

    if len(lefts) != expected_per_side or len(rights) != expected_per_side:
        raise MotorIdError(
            "invalid_assignment",
            f"FRAME_TYPE={frame_type} requires {expected_per_side} left and {expected_per_side} right outputs, "
            f"got left={lefts}, right={rights}",
        )

    seen_enc_channels: dict[int, int] = {}
    for ident in outputs:
        enc_ch = ident.mot_enc_ch if ident.mot_enc_ch is not None else ident.output_index
        if enc_ch in seen_enc_channels:
            raise MotorIdError(
                "duplicate_encoder_channel",
                f"Outputs {seen_enc_channels[enc_ch]} and {ident.output_index} both bound to "
                f"encoder channel {enc_ch}",
            )
        seen_enc_channels[enc_ch] = ident.output_index

    proposed: dict[str, int] = {}
    if frame_type == FRAME_DIFF_2WD:
        proposed["WHL_LEFT_OUT"] = lefts[0]
        proposed["WHL_RIGHT_OUT"] = rights[0]
    else:
        fl = front_left if front_left is not None else lefts[0]
        fr = front_right if front_right is not None else rights[0]
        if fl not in lefts:
            raise MotorIdError("invalid_assignment", f"front_left={fl} not in identified left outputs {lefts}")
        if fr not in rights:
            raise MotorIdError("invalid_assignment", f"front_right={fr} not in identified right outputs {rights}")
        rl = next(idx for idx in lefts if idx != fl)
        rr = next(idx for idx in rights if idx != fr)
        proposed["WHL_LEFT_OUT"] = fl
        proposed["WHL_RIGHT_OUT"] = fr
        proposed["WHL_REAR_L_OUT"] = rl
        proposed["WHL_REAR_R_OUT"] = rr

    for ident in outputs:
        enc_ch = ident.mot_enc_ch if ident.mot_enc_ch is not None else ident.output_index
        proposed[f"MOT{ident.output_index}_REV"] = ident.mot_rev
        proposed[f"MOT{ident.output_index}_ENC_REV"] = ident.mot_enc_rev
        proposed[f"MOT{ident.output_index}_ENC_CH"] = enc_ch

    return proposed
