# SPDX-License-Identifier: GPL-3.0-or-later
"""Motor identification calibration routine (`motor_id`, ADR-0030, spec 0019).

Supports dual-mode operation:
- Floor Auto-Identification (`mode="floor"`): open-loop forward+return pulses on
  a flat floor using body FRD IMU + wheel encoders.
- Bench Calibration (`mode="bench"`): wheels lifted off the ground; operator
  confirms side and spin direction while encoder presence and polarity are
  verified automatically.
"""

from __future__ import annotations

import time
from collections.abc import Mapping
from typing import Any

from ..core.dag import CalibrationDag, StepState
from ..core.math_motor import (
    DEFAULT_MIN_CONFIDENCE,
    DEFAULT_MIN_ENC_DELTA,
    FRAME_DIFF_2WD,
    FRAME_SKID_4WD,
    MotorIdError,
    OutputIdentification,
    PulseWindowSample,
    StationaryBaseline,
    estimate_stationary_baseline,
    integrate_pulse,
    select_active_encoder,
    solve_bench_output,
    solve_motor_assignment,
    solve_single_output_pulse,
)
from ..core.session import (
    CalibrationSession,
    Error,
    PreviewResult,
    ProgressUpdate,
    PromptUser,
    SessionEvent,
    StepContext,
)
from ..transport.base import McuTransport


def _extract_imu_ax_wz(msg: Any) -> tuple[float, float] | None:
    """Extracts (a_x, omega_z) in MCU body FRD from vkmsg or ROS2 sensor_msgs/Imu."""
    if hasattr(msg, "device_instance") and int(msg.device_instance) != 0:
        return None
    if hasattr(msg, "accel") and hasattr(msg, "gyro"):
        return float(msg.accel[0]), float(msg.gyro[2])
    if hasattr(msg, "linear_acceleration") and hasattr(msg, "angular_velocity"):
        # ROS2 sensor_msgs/Imu is FLU; negate z to convert angular_velocity.z to FRD.
        return float(msg.linear_acceleration.x), -float(msg.angular_velocity.z)
    return None


def _extract_encoder_angles(msg: Any) -> tuple[float, ...] | None:
    """Extracts wheel encoder angles [rad] from vkmsg wheel_encoders or ROS2 JointState."""
    if hasattr(msg, "angle"):
        return tuple(float(v) for v in msg.angle)
    if hasattr(msg, "position"):
        return tuple(float(v) for v in msg.position)
    return None


def _is_cancel(response: str) -> bool:
    return response.strip().lower() in ("cancel", "abort", "no")


class _MotorTelemetryCollector:
    """Buffers FRD (ax, wz) IMU samples and latest wheel encoder angles."""

    def __init__(self, transport: McuTransport) -> None:
        self._transport = transport
        self._recording_imu = False
        self._t0 = 0.0
        self._imu_samples: list[PulseWindowSample] = []
        self._latest_encoders: tuple[float, ...] | None = None
        self._armed: bool | None = None
        self._subscribed = False

    def ensure_subscribed(self) -> None:
        if self._subscribed:
            return
        self._transport.subscribe_telemetry("imu", self._on_imu)
        self._transport.subscribe_telemetry("wheel_encoders", self._on_encoders)
        self._transport.subscribe_telemetry("vehicle_status", self._on_status)
        self._subscribed = True

    def _on_imu(self, msg: Any) -> None:
        if not self._recording_imu:
            return
        parsed = _extract_imu_ax_wz(msg)
        if parsed is None:
            return
        now = time.monotonic() - self._t0
        self._imu_samples.append(PulseWindowSample(t_s=now, ax=parsed[0], wz=parsed[1]))

    def _on_encoders(self, msg: Any) -> None:
        angles = _extract_encoder_angles(msg)
        if angles is not None:
            self._latest_encoders = angles

    def _on_status(self, msg: Any) -> None:
        if hasattr(msg, "armed"):
            self._armed = bool(msg.armed)

    @property
    def armed(self) -> bool | None:
        return self._armed

    def poll_for(self, duration_s: float) -> None:
        deadline = time.monotonic() + max(0.0, duration_s)
        while time.monotonic() < deadline:
            step = min(0.02, max(0.002, deadline - time.monotonic()))
            self._transport.poll(step)

    def wait_encoders(self, timeout_s: float = 2.0) -> tuple[float, ...]:
        deadline = time.monotonic() + timeout_s
        while self._latest_encoders is None and time.monotonic() < deadline:
            self._transport.poll(min(0.02, max(0.002, deadline - time.monotonic())))
        if self._latest_encoders is None:
            raise TimeoutError("Timed out waiting for wheel_encoders telemetry")
        return self._latest_encoders

    def collect_stationary(self, count: int, timeout_s: float = 5.0) -> list[tuple[float, float]]:
        self._imu_samples.clear()
        self._t0 = time.monotonic()
        self._recording_imu = True
        try:
            deadline = time.monotonic() + timeout_s
            while len(self._imu_samples) < count and time.monotonic() < deadline:
                self._transport.poll(min(0.02, max(0.002, deadline - time.monotonic())))
            return [(s.ax, s.wz) for s in self._imu_samples[:count]]
        finally:
            self._recording_imu = False

    def record_window(self, duration_s: float) -> list[PulseWindowSample]:
        self._imu_samples.clear()
        self._t0 = time.monotonic()
        self._recording_imu = True
        try:
            self.poll_for(duration_s)
            return list(self._imu_samples)
        finally:
            self._recording_imu = False


class MotorIdRunner:
    """Dual-mode `motor_id` StepRunner (Floor Auto-ID and Bench Calibration)."""

    def __init__(self, transport: McuTransport, dag: CalibrationDag | None = None) -> None:
        self._transport = transport
        self._dag = dag
        self._collector = _MotorTelemetryCollector(transport)
        self._options: dict[str, Any] = {}
        self._frame_type: int = FRAME_DIFF_2WD
        self._outputs: tuple[int, ...] = (1, 2)
        self._identifications: list[OutputIdentification] = []
        self._bench_idx: int = 0
        self._bench_enc_delta: float = 0.0
        self._bench_enc_ch: int = 1
        self._bench_prev_enc_rev: int = 0
        self._mag_warning: str = ""

    def _check_mag_recommendation(self) -> str:
        if self._dag is None:
            return ""
        if self._dag.state("mag_3d") != StepState.VALID:
            return "Warning: recommended step 'mag_3d' is not VALID; heading stability may be reduced. "
        return ""

    def _active_outputs(self, ctx: StepContext, options: Mapping[str, Any]) -> tuple[int, ...]:
        frame_type = int(ctx.initial_params.get("FRAME_TYPE", FRAME_DIFF_2WD))
        self._frame_type = frame_type
        if "outputs" in options:
            return tuple(int(o) for o in options["outputs"])
        return (1, 2) if frame_type == FRAME_DIFF_2WD else (1, 2, 3, 4)

    def on_start(self, ctx: StepContext, options: Mapping[str, Any]) -> list[SessionEvent]:
        self._collector.ensure_subscribed()
        self._options = dict(options)
        self._outputs = self._active_outputs(ctx, self._options)
        self._identifications = []
        self._bench_idx = 0
        self._bench_enc_delta = 0.0
        self._mag_warning = self._check_mag_recommendation()

        mode = self._options.get("mode")
        if mode is None:
            ctx.pending_prompt_id = "select_mode"
            return [
                PromptUser(
                    step_id=ctx.step_id,
                    prompt_id="select_mode",
                    message=(
                        f"{self._mag_warning}"
                        "Choose motor_id mode: 'floor' (auto-ID on flat clear floor) "
                        "or 'bench' (wheels lifted off ground)."
                    ),
                    options=("floor", "bench", "cancel"),
                )
            ]

        mode_str = str(mode).strip().lower()
        if mode_str == "floor":
            return self._run_floor_mode(ctx)
        if mode_str == "bench":
            return self._start_bench_mode(ctx)
        return [
            Error(
                step_id=ctx.step_id,
                code="invalid_mode",
                message=f"Unsupported motor_id mode '{mode}'; expected 'floor' or 'bench'",
            )
        ]

    def on_prompt(self, ctx: StepContext, prompt_id: str, response: str) -> list[SessionEvent]:
        if _is_cancel(response):
            ctx.pending_prompt_id = None
            return []

        resp = response.strip().lower()
        if prompt_id == "select_mode":
            ctx.pending_prompt_id = None
            if resp == "floor":
                return self._run_floor_mode(ctx)
            if resp == "bench":
                return self._start_bench_mode(ctx)
            return [Error(step_id=ctx.step_id, code="invalid_mode", message=f"Unknown mode '{response}'")]

        if prompt_id == "fallback_bench":
            ctx.pending_prompt_id = None
            if resp == "bench":
                return self._start_bench_mode(ctx)
            return []

        if prompt_id.startswith("bench_confirm_"):
            return self._handle_bench_confirm(ctx, resp)

        if prompt_id == "confirm_front_rear":
            return self._handle_front_rear_confirm(ctx, resp)

        return [Error(step_id=ctx.step_id, code="unknown_prompt", message=f"Unexpected prompt '{prompt_id}'")]

    def _run_floor_mode(self, ctx: StepContext) -> list[SessionEvent]:
        events: list[SessionEvent] = []
        if self._mag_warning:
            events.append(ProgressUpdate(step_id=ctx.step_id, progress=0.05, message=self._mag_warning.strip()))

        duty = min(0.25, max(0.05, abs(float(self._options.get("duty", 0.16)))))
        duration_ms = min(600, max(50, int(self._options.get("duration_ms", 300))))
        coastdown_s = float(self._options.get("coastdown_s", 0.25))
        inter_gap_s = float(self._options.get("inter_gap_s", 0.15))
        baseline_count = int(self._options.get("baseline_samples", 30))
        min_confidence = float(self._options.get("min_confidence", DEFAULT_MIN_CONFIDENCE))
        min_enc_delta = float(self._options.get("min_enc_delta", DEFAULT_MIN_ENC_DELTA))

        try:
            self._transport.set_mode("TEST")
            first_encs = self._collector.wait_encoders(timeout_s=2.0)
            enc_count = len(first_encs)
            initial_enc_channels = [
                int(ctx.initial_params.get(f"MOT{slot + 1}_ENC_CH", slot + 1)) for slot in range(enc_count)
            ]
            initial_enc_revs = [
                int(ctx.initial_params.get(f"MOT{slot + 1}_ENC_REV", 0)) for slot in range(enc_count)
            ]
            stat_samples = self._collector.collect_stationary(baseline_count, timeout_s=5.0)
            baseline: StationaryBaseline = estimate_stationary_baseline(stat_samples)

            self._transport.arm(True)
            identifications: list[OutputIdentification] = []
            pulse_s = duration_ms / 1000.0
            window_s = pulse_s + coastdown_s

            for i, out_idx in enumerate(self._outputs):
                if i > 0 and inter_gap_s > 0.0:
                    self._collector.poll_for(inter_gap_s)
                if self._collector.armed is False:
                    self._transport.arm(True)

                start_encs = self._collector.wait_encoders(timeout_s=1.0)
                self._transport.send_actuator_pulse(out_idx, duty, duration_ms)
                fwd_samples = self._collector.record_window(window_s)
                mid_encs = self._collector.wait_encoders(timeout_s=1.0)
                fwd_deltas = [mid_encs[j] - start_encs[j] for j in range(enc_count)]

                if self._collector.armed is False:
                    self._transport.arm(True)
                self._transport.send_actuator_pulse(out_idx, -duty, duration_ms)
                rev_samples = self._collector.record_window(window_s)
                end_encs = self._collector.wait_encoders(timeout_s=1.0)
                rev_deltas = [end_encs[j] - mid_encs[j] for j in range(enc_count)]

                selected = select_active_encoder(
                    out_idx,
                    fwd_deltas,
                    rev_deltas=rev_deltas,
                    initial_enc_channels=initial_enc_channels,
                    initial_enc_revs=initial_enc_revs,
                    min_enc_delta=min_enc_delta,
                )

                fwd_obs = integrate_pulse(
                    fwd_samples,
                    baseline,
                    selected.fwd_delta,
                    active_duration_s=pulse_s,
                )
                rev_obs = integrate_pulse(
                    rev_samples,
                    baseline,
                    selected.rev_delta if selected.rev_delta is not None else 0.0,
                    active_duration_s=pulse_s,
                )
                ident = solve_single_output_pulse(
                    out_idx,
                    fwd_obs,
                    rev_obs,
                    prev_enc_rev=selected.prev_enc_rev,
                    mot_enc_ch=selected.hw_channel,
                    min_confidence=min_confidence,
                    min_enc_delta=min_enc_delta,
                )
                identifications.append(ident)
                events.append(
                    ProgressUpdate(
                        step_id=ctx.step_id,
                        progress=0.15 + 0.75 * ((i + 1) / len(self._outputs)),
                        message=(
                            f"Output {out_idx}: side={ident.side}, MOT{out_idx}_REV={ident.mot_rev}, "
                            f"MOT{out_idx}_ENC_CH={ident.mot_enc_ch}, MOT{out_idx}_ENC_REV={ident.mot_enc_rev} "
                            f"(conf={ident.confidence:.1f})"
                        ),
                    )
                )
        except MotorIdError as exc:
            if exc.code in ("low_confidence", "pulse_disagreement"):
                ctx.pending_prompt_id = "fallback_bench"
                events.append(
                    PromptUser(
                        step_id=ctx.step_id,
                        prompt_id="fallback_bench",
                        message=(
                            f"Floor auto-ID failed ({exc}). "
                            "Lift wheels off the ground and switch to 'bench' calibration?"
                        ),
                        options=("bench", "cancel"),
                    )
                )
                return events
            return [Error(step_id=ctx.step_id, code=exc.code, message=str(exc))]
        except (TimeoutError, RuntimeError, ValueError) as exc:
            return [Error(step_id=ctx.step_id, code="transport_error", message=str(exc))]
        finally:
            try:
                self._transport.arm(False)
            except (TimeoutError, RuntimeError, ValueError, OSError):
                pass

        self._identifications = identifications
        return self._finalize_identifications(ctx, events)

    def _start_bench_mode(self, ctx: StepContext) -> list[SessionEvent]:
        self._identifications = []
        self._bench_idx = 0
        return self._pulse_next_bench_output(ctx)

    def _pulse_next_bench_output(self, ctx: StepContext) -> list[SessionEvent]:
        out_idx = self._outputs[self._bench_idx]
        duty = min(0.25, max(0.05, abs(float(self._options.get("duty", 0.16)))))
        duration_ms = min(600, max(50, int(self._options.get("duration_ms", 300))))
        window_s = duration_ms / 1000.0 + float(self._options.get("coastdown_s", 0.20))
        min_enc_delta = float(self._options.get("min_enc_delta", DEFAULT_MIN_ENC_DELTA))

        try:
            self._transport.set_mode("TEST")
            start_encs = self._collector.wait_encoders(timeout_s=2.0)
            enc_count = len(start_encs)
            initial_enc_channels = [
                int(ctx.initial_params.get(f"MOT{slot + 1}_ENC_CH", slot + 1)) for slot in range(enc_count)
            ]
            initial_enc_revs = [
                int(ctx.initial_params.get(f"MOT{slot + 1}_ENC_REV", 0)) for slot in range(enc_count)
            ]
            self._transport.arm(True)
            self._transport.send_actuator_pulse(out_idx, duty, duration_ms)
            self._collector.poll_for(window_s)
            end_encs = self._collector.wait_encoders(timeout_s=1.0)
            deltas = [end_encs[j] - start_encs[j] for j in range(enc_count)]
            try:
                selected = select_active_encoder(
                    out_idx,
                    deltas,
                    initial_enc_channels=initial_enc_channels,
                    initial_enc_revs=initial_enc_revs,
                    min_enc_delta=min_enc_delta,
                )
                self._bench_enc_delta = selected.fwd_delta
                self._bench_enc_ch = selected.hw_channel
                self._bench_prev_enc_rev = selected.prev_enc_rev
            except MotorIdError:
                best_slot = max(range(enc_count), key=lambda j: abs(deltas[j])) if enc_count else 0
                self._bench_enc_delta = deltas[best_slot] if enc_count else 0.0
                self._bench_enc_ch = initial_enc_channels[best_slot] if enc_count else out_idx
                self._bench_prev_enc_rev = initial_enc_revs[best_slot] if enc_count else 0
        except (TimeoutError, RuntimeError, ValueError) as exc:
            return [Error(step_id=ctx.step_id, code="transport_error", message=str(exc))]
        finally:
            try:
                self._transport.arm(False)
            except (TimeoutError, RuntimeError, ValueError, OSError):
                pass

        prompt_id = f"bench_confirm_{out_idx}"
        ctx.pending_prompt_id = prompt_id
        return [
            PromptUser(
                step_id=ctx.step_id,
                prompt_id=prompt_id,
                message=(
                    f"[{self._bench_idx + 1}/{len(self._outputs)}] Pulsed output {out_idx} "
                    f"(encoder ch {self._bench_enc_ch}: delta={self._bench_enc_delta:+.3f} rad). "
                    "Confirm wheel side and spin direction:"
                ),
                options=("left_fwd", "left_rev", "right_fwd", "right_rev", "cancel"),
            )
        ]

    def _handle_bench_confirm(self, ctx: StepContext, resp: str) -> list[SessionEvent]:
        mapping = {
            "left_fwd": ("left", 1),
            "left_rev": ("left", -1),
            "right_fwd": ("right", 1),
            "right_rev": ("right", -1),
        }
        if resp not in mapping:
            return [
                Error(
                    step_id=ctx.step_id,
                    code="invalid_response",
                    message=f"Invalid bench response '{resp}'; expected left_fwd/left_rev/right_fwd/right_rev",
                )
            ]
        side, spin = mapping[resp]
        out_idx = self._outputs[self._bench_idx]
        min_enc_delta = float(self._options.get("min_enc_delta", DEFAULT_MIN_ENC_DELTA))
        try:
            ident = solve_bench_output(
                out_idx,
                side,
                spin,
                self._bench_enc_delta,
                prev_enc_rev=self._bench_prev_enc_rev,
                mot_enc_ch=self._bench_enc_ch,
                min_enc_delta=min_enc_delta,
            )
        except MotorIdError as exc:
            ctx.pending_prompt_id = None
            return [Error(step_id=ctx.step_id, code=exc.code, message=str(exc))]

        self._identifications.append(ident)
        self._bench_idx += 1
        if self._bench_idx < len(self._outputs):
            return self._pulse_next_bench_output(ctx)

        ctx.pending_prompt_id = None
        return self._finalize_identifications(ctx, [])

    def _finalize_identifications(self, ctx: StepContext, events: list[SessionEvent]) -> list[SessionEvent]:
        if (
            self._frame_type == FRAME_SKID_4WD
            and self._options.get("front_left") is None
            and self._options.get("front_right") is None
        ):
            lefts = sorted(o.output_index for o in self._identifications if o.side == "left")
            rights = sorted(o.output_index for o in self._identifications if o.side == "right")
            if len(lefts) == 2 and len(rights) == 2:
                opts = tuple(f"{left_out}_{right_out}" for left_out in lefts for right_out in rights) + ("cancel",)
                ctx.pending_prompt_id = "confirm_front_rear"
                events.append(
                    PromptUser(
                        step_id=ctx.step_id,
                        prompt_id="confirm_front_rear",
                        message=(
                            f"4WD pairs identified: left={lefts}, right={rights}. "
                            "Select front pair as '<front_left>_<front_right>':"
                        ),
                        options=opts,
                    )
                )
                return events

        return self._build_preview(
            ctx,
            events,
            front_left=self._options.get("front_left"),
            front_right=self._options.get("front_right"),
        )

    def _handle_front_rear_confirm(self, ctx: StepContext, resp: str) -> list[SessionEvent]:
        parts = resp.replace(",", "_").split("_")
        if len(parts) != 2 or not all(p.isdigit() for p in parts):
            return [
                Error(
                    step_id=ctx.step_id,
                    code="invalid_response",
                    message=f"Expected '<front_left>_<front_right>', got '{resp}'",
                )
            ]
        ctx.pending_prompt_id = None
        return self._build_preview(ctx, [], front_left=int(parts[0]), front_right=int(parts[1]))

    def _build_preview(
        self,
        ctx: StepContext,
        events: list[SessionEvent],
        *,
        front_left: int | None,
        front_right: int | None,
    ) -> list[SessionEvent]:
        try:
            proposed = solve_motor_assignment(
                self._frame_type,
                self._identifications,
                front_left=front_left,
                front_right=front_right,
            )
        except MotorIdError as exc:
            return [Error(step_id=ctx.step_id, code=exc.code, message=str(exc))]

        ctx.proposed_params = proposed
        ctx.ready_to_commit = True
        events.append(ProgressUpdate(step_id=ctx.step_id, progress=1.0, message="Motor identification complete"))
        events.append(
            PreviewResult(
                step_id=ctx.step_id,
                proposed_params=dict(proposed),
                summary=f"Identified motor mapping: {proposed}",
            )
        )
        return events


def verify_closed_loop(
    transport: McuTransport,
    *,
    vx: float = 0.15,
    yaw_rate: float = 0.0,
    duration_s: float = 0.4,
    rate_hz: float = 20.0,
) -> tuple[float, float]:
    """Optional gentle closed-loop COMPANION verification helper (returns dv_x, delta_yaw)."""
    collector = _MotorTelemetryCollector(transport)
    collector.ensure_subscribed()
    stat = collector.collect_stationary(15, timeout_s=3.0)
    baseline = estimate_stationary_baseline(stat)

    transport.set_mode("COMPANION")
    transport.arm(True)
    samples: list[PulseWindowSample] = []
    period = 1.0 / max(1.0, rate_hz)
    t0 = time.monotonic()
    try:
        end = t0 + duration_s
        while time.monotonic() < end:
            transport.send_body_velocity(vx, yaw_rate)
            samples.extend(collector.record_window(min(period, max(0.005, end - time.monotonic()))))
        transport.send_body_velocity(0.0, 0.0)
    finally:
        try:
            transport.arm(False)
        except (TimeoutError, RuntimeError, ValueError, OSError):
            pass

    obs = integrate_pulse(samples, baseline, 0.0)
    return obs.dv_x, obs.delta_yaw


def register_motor_routines(session: CalibrationSession) -> None:
    """Registers the `motor_id` StepRunner on a CalibrationSession."""
    session.register_runner("motor_id", MotorIdRunner(session.transport, dag=session.dag))
