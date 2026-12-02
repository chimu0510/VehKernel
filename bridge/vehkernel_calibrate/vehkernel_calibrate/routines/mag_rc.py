# SPDX-License-Identifier: GPL-3.0-or-later
"""Guided mag_3d and radio_rc calibration routines (ADR-0030, spec 0019)."""

from __future__ import annotations

import time
from collections.abc import Mapping
from typing import Any

from ..core.inversion import (
    AxisCalibration,
    TrimDeg,
    axis_calibration_from_params,
    to_board_raw,
    trim_from_params,
)
from ..core.math_mag import (
    DEFAULT_MAX_FIELD_UT,
    DEFAULT_MAX_RMS_FRACTION,
    DEFAULT_MAX_SCALE_PASS,
    DEFAULT_MIN_FIELD_UT,
    DEFAULT_MIN_OCTANTS,
    DEFAULT_MIN_SAMPLES_PER_OCTANT,
    DEFAULT_MIN_SCALE_PASS,
    MagCalibrationError,
    OctantCoverageTracker,
    Vector3,
    solve_mag_3d,
)
from ..core.math_rc import (
    DEFAULT_MAX_CENTRE_STD,
    DEFAULT_MIN_CENTRE_SAMPLES,
    DEFAULT_MIN_DEFLECTION,
    DEFAULT_MIN_SWEEP_SPAN,
    RcCalibrationError,
    RcFitResult,
    Sticks4,
    solve_rc_centre,
    solve_rc_mapping,
    solve_rc_sweep,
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


def _extract_mag_field(msg: Any) -> Vector3 | None:
    """Extracts magnetic field in MCU body FRD [uT] from vkmsg or ROS2 MagneticField.

    vehkernel_bridge publishes sensor_msgs/MagneticField in body FLU in Tesla
    (1 uT = 1e-6 T, y and z negated); convert back to body FRD in uT.
    """
    if hasattr(msg, "field"):
        f = msg.field
        return (float(f[0]), float(f[1]), float(f[2]))
    if hasattr(msg, "magnetic_field"):
        mf = msg.magnetic_field
        return (float(mf.x) * 1.0e6, -float(mf.y) * 1.0e6, -float(mf.z) * 1.0e6)
    return None


def _extract_rc_sticks(msg: Any) -> Sticks4 | None:
    if not getattr(msg, "connected", False):
        return None
    sticks = getattr(msg, "sticks", None)
    if sticks is None or len(sticks) < 4:
        return None
    return (float(sticks[0]), float(sticks[1]), float(sticks[2]), float(sticks[3]))


def _is_cancel(response: str) -> bool:
    return response.strip().lower() in ("cancel", "abort", "no")


class Mag3dRunner:
    """StepRunner for `mag_3d`: live octant tracking + 3D ellipsoid fit."""

    def __init__(self, transport: Any) -> None:
        self._transport = transport
        self._subscribed = False
        self._recording = False
        self._initial_cal = AxisCalibration()
        self._initial_trim = TrimDeg()
        self._tracker = OctantCoverageTracker()
        self._options: dict[str, Any] = {}

    def _ensure_subscribed(self) -> None:
        if not self._subscribed:
            self._transport.subscribe_telemetry("mag", self._on_mag)
            self._subscribed = True

    def _on_mag(self, msg: Any) -> None:
        if not self._recording:
            return
        sample = _extract_mag_field(msg)
        if sample is None:
            return
        raw = to_board_raw(sample, self._initial_cal, self._initial_trim)
        self._tracker.add_sample(raw)

    def _poll_for(self, duration_s: float) -> None:
        deadline = time.monotonic() + max(0.0, duration_s)
        while time.monotonic() < deadline:
            step = min(0.05, max(0.005, deadline - time.monotonic()))
            self._transport.poll(step)

    def on_cancel(self) -> None:
        self._recording = False

    def live_status(self, _ctx: StepContext) -> str | None:
        if not self._recording:
            return None
        st = self._tracker.status()
        need = int(self._options.get("min_octants", DEFAULT_MIN_OCTANTS))
        return (
            f"octants {st.covered_count}/8 (need >= {need}), "
            f"samples={st.total_samples}, per-octant={list(st.counts)}"
        )

    def on_start(self, ctx: StepContext, options: Mapping[str, Any]) -> list[SessionEvent]:
        self._ensure_subscribed()
        self._options = dict(options)
        self._initial_cal = axis_calibration_from_params(ctx.initial_params, "CAL_MAG", has_scale=True)
        self._initial_trim = trim_from_params(ctx.initial_params)
        min_per_octant = int(self._options.get("min_samples_per_octant", DEFAULT_MIN_SAMPLES_PER_OCTANT))
        self._tracker = OctantCoverageTracker(min_samples_per_octant=min_per_octant)
        self._recording = True
        ctx.pending_prompt_id = "mag_rotate"
        return [
            PromptUser(
                step_id=ctx.step_id,
                prompt_id="mag_rotate",
                message=(
                    "Rotate the vehicle slowly through 3D orientations to cover at least "
                    "6 of 8 octants, then confirm."
                ),
                options=("ok", "cancel"),
            )
        ]

    def on_prompt(self, ctx: StepContext, prompt_id: str, response: str) -> list[SessionEvent]:
        if _is_cancel(response):
            self._recording = False
            ctx.pending_prompt_id = None
            return []

        if prompt_id != "mag_rotate":
            return [
                Error(
                    step_id=ctx.step_id,
                    code="unknown_prompt",
                    message=f"Unexpected prompt_id '{prompt_id}' for mag_3d",
                )
            ]

        collect_s = float(self._options.get("collect_duration_s", 0.3))
        if collect_s > 0.0:
            self._poll_for(collect_s)
        self._recording = False
        ctx.pending_prompt_id = None

        raw_samples = self._tracker.samples
        try:
            fit = solve_mag_3d(
                raw_samples,
                min_octants=int(self._options.get("min_octants", DEFAULT_MIN_OCTANTS)),
                min_samples_per_octant=int(
                    self._options.get("min_samples_per_octant", DEFAULT_MIN_SAMPLES_PER_OCTANT)
                ),
                max_rms_fraction=float(self._options.get("max_rms_fraction", DEFAULT_MAX_RMS_FRACTION)),
                min_scale=float(self._options.get("min_scale", DEFAULT_MIN_SCALE_PASS)),
                max_scale=float(self._options.get("max_scale", DEFAULT_MAX_SCALE_PASS)),
                min_field_ut=float(self._options.get("min_field_ut", DEFAULT_MIN_FIELD_UT)),
                max_field_ut=float(self._options.get("max_field_ut", DEFAULT_MAX_FIELD_UT)),
            )
        except MagCalibrationError as exc:
            return [Error(step_id=ctx.step_id, code=exc.code, message=str(exc))]

        ctx.proposed_params = dict(fit.to_params())
        ctx.ready_to_commit = True
        summary = (
            f"3D mag fit: octants={fit.octant_status.covered_count}/8, "
            f"B={fit.mean_radius_ut:.2f} uT, RMS={fit.rms_error_fraction * 100.0:.2f}%, "
            f"offset=({fit.offset[0]:.2f}, {fit.offset[1]:.2f}, {fit.offset[2]:.2f}) uT, "
            f"scale=({fit.scale[0]:.3f}, {fit.scale[1]:.3f}, {fit.scale[2]:.3f})"
        )
        return [
            ProgressUpdate(
                step_id=ctx.step_id,
                progress=1.0,
                message=(
                    f"Collected {fit.octant_status.total_samples} samples "
                    f"({fit.octant_status.covered_count}/8 octants)"
                ),
            ),
            PreviewResult(
                step_id=ctx.step_id,
                proposed_params=dict(ctx.proposed_params),
                summary=summary,
            ),
        ]


class RadioRcRunner:
    """StepRunner for `radio_rc`: 3-stage stick centre, sweep, and axis mapping."""

    def __init__(self, transport: Any) -> None:
        self._transport = transport
        self._subscribed = False
        self._recording = False
        self._buffer: list[Sticks4] = []
        self._options: dict[str, Any] = {}
        self._trims: Sticks4 = (0.0, 0.0, 0.0, 0.0)
        self._mins: Sticks4 = (-1.0, -1.0, -1.0, -1.0)
        self._maxs: Sticks4 = (1.0, 1.0, 1.0, 1.0)
        self._forward_samples: list[Sticks4] = []

    def _ensure_subscribed(self) -> None:
        if not self._subscribed:
            self._transport.subscribe_telemetry("manual_control_input", self._on_rc)
            self._subscribed = True

    def _on_rc(self, msg: Any) -> None:
        if not self._recording:
            return
        sticks = _extract_rc_sticks(msg)
        if sticks is not None:
            self._buffer.append(sticks)

    def _collect_stage(self, duration_s: float) -> list[Sticks4]:
        deadline = time.monotonic() + max(0.0, duration_s)
        while time.monotonic() < deadline:
            step = min(0.05, max(0.005, deadline - time.monotonic()))
            self._transport.poll(step)
        samples = list(self._buffer)
        self._buffer.clear()
        return samples

    def on_cancel(self) -> None:
        self._recording = False

    def live_status(self, ctx: StepContext) -> str | None:
        if not self._recording:
            return None
        n = len(self._buffer)
        if n == 0:
            return "waiting for connected RC input (0 samples)"
        if ctx.pending_prompt_id == "rc_sweep":
            spans = [
                max(s[i] for s in self._buffer) - min(s[i] for s in self._buffer)
                for i in range(4)
            ]
            span_txt = ", ".join(f"ch{i + 1}:{spans[i]:.2f}" for i in range(4))
            return f"samples={n}, spans=[{span_txt}]"
        last = self._buffer[-1]
        return f"samples={n}, sticks=({last[0]:+.2f}, {last[1]:+.2f}, {last[2]:+.2f}, {last[3]:+.2f})"

    def on_start(self, ctx: StepContext, options: Mapping[str, Any]) -> list[SessionEvent]:
        self._ensure_subscribed()
        self._options = dict(options)
        self._buffer.clear()
        self._forward_samples.clear()
        self._recording = True
        ctx.pending_prompt_id = "rc_centre"
        return [
            PromptUser(
                step_id=ctx.step_id,
                prompt_id="rc_centre",
                message="Center all sticks and leave them still, then confirm.",
                options=("ok", "cancel"),
            )
        ]

    def on_prompt(self, ctx: StepContext, prompt_id: str, response: str) -> list[SessionEvent]:
        if _is_cancel(response):
            self._recording = False
            ctx.pending_prompt_id = None
            return []

        if prompt_id == "rc_centre":
            samples = self._collect_stage(float(self._options.get("centre_duration_s", 0.3)))
            if len(samples) > 30:
                samples = samples[-30:]
            try:
                self._trims = solve_rc_centre(
                    samples,
                    min_samples=int(self._options.get("min_centre_samples", DEFAULT_MIN_CENTRE_SAMPLES)),
                    max_std=float(self._options.get("max_centre_std", DEFAULT_MAX_CENTRE_STD)),
                )
            except RcCalibrationError as exc:
                self._recording = False
                return [Error(step_id=ctx.step_id, code=exc.code, message=str(exc))]
            ctx.pending_prompt_id = "rc_sweep"
            return [
                ProgressUpdate(step_id=ctx.step_id, progress=0.33, message="Centre trims captured."),
                PromptUser(
                    step_id=ctx.step_id,
                    prompt_id="rc_sweep",
                    message="Sweep all 4 stick axes through their full min/max range, then confirm.",
                    options=("ok", "cancel"),
                ),
            ]

        if prompt_id == "rc_sweep":
            samples = self._collect_stage(float(self._options.get("sweep_duration_s", 0.3)))
            try:
                self._mins, self._maxs = solve_rc_sweep(
                    samples,
                    self._trims,
                    min_span=float(self._options.get("min_sweep_span", DEFAULT_MIN_SWEEP_SPAN)),
                )
            except RcCalibrationError as exc:
                self._recording = False
                return [Error(step_id=ctx.step_id, code=exc.code, message=str(exc))]
            ctx.pending_prompt_id = "rc_forward"
            return [
                ProgressUpdate(step_id=ctx.step_id, progress=0.66, message="Stick min/max bounds captured."),
                PromptUser(
                    step_id=ctx.step_id,
                    prompt_id="rc_forward",
                    message="Push the drive stick FORWARD and confirm.",
                    options=("ok", "cancel"),
                ),
            ]

        if prompt_id == "rc_forward":
            samples = self._collect_stage(float(self._options.get("map_duration_s", 0.25)))
            if len(samples) > 15:
                samples = samples[-15:]
            self._forward_samples = samples
            ctx.pending_prompt_id = "rc_right"
            return [
                ProgressUpdate(step_id=ctx.step_id, progress=0.85, message="Forward motion captured."),
                PromptUser(
                    step_id=ctx.step_id,
                    prompt_id="rc_right",
                    message="Push the steering stick RIGHT and confirm.",
                    options=("ok", "cancel"),
                ),
            ]

        if prompt_id == "rc_right":
            right_samples = self._collect_stage(float(self._options.get("map_duration_s", 0.25)))
            if len(right_samples) > 15:
                right_samples = right_samples[-15:]
            self._recording = False
            ctx.pending_prompt_id = None
            try:
                map_vx, map_yaw, revs = solve_rc_mapping(
                    self._forward_samples,
                    right_samples,
                    self._trims,
                    min_deflection=float(self._options.get("min_deflection", DEFAULT_MIN_DEFLECTION)),
                )
            except RcCalibrationError as exc:
                return [Error(step_id=ctx.step_id, code=exc.code, message=str(exc))]

            fit = RcFitResult(
                mins=self._mins,
                trims=self._trims,
                maxs=self._maxs,
                revs=revs,
                map_vx=map_vx,
                map_yaw=map_yaw,
            )
            ctx.proposed_params = dict(fit.to_params())
            ctx.ready_to_commit = True
            summary = (
                f"RC fit: RC_MAP_VX={fit.map_vx} (REV={fit.revs[fit.map_vx - 1]}), "
                f"RC_MAP_YAW={fit.map_yaw} (REV={fit.revs[fit.map_yaw - 1]})"
            )
            return [
                ProgressUpdate(step_id=ctx.step_id, progress=1.0, message="RC stick calibration complete."),
                PreviewResult(
                    step_id=ctx.step_id,
                    proposed_params=dict(ctx.proposed_params),
                    summary=summary,
                ),
            ]

        self._recording = False
        return [
            Error(
                step_id=ctx.step_id,
                code="unknown_prompt",
                message=f"Unexpected prompt_id '{prompt_id}' for radio_rc",
            )
        ]


def register_mag_rc_routines(session: CalibrationSession) -> None:
    """Registers `mag_3d` and `radio_rc` step runners on a CalibrationSession."""
    session.register_runner("mag_3d", Mag3dRunner(session.transport))
    session.register_runner("radio_rc", RadioRcRunner(session.transport))
