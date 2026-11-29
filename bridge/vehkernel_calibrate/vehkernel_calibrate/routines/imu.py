# SPDX-License-Identifier: GPL-3.0-or-later
"""IMU calibration step routines: gyro_bias, accel_6face, board_alignment (spec 0019)."""

from __future__ import annotations

import time
from collections.abc import Mapping
from typing import Any

from ..core.inversion import (
    Vector3,
    axis_calibration_from_params,
    invert_trim,
    to_board_raw,
    trim_from_params,
)
from ..core.math_imu import (
    CalibrationMathError,
    solve_accel_6face,
    solve_board_alignment,
    solve_gyro_bias,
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

DEFAULT_SIX_FACES: tuple[str, ...] = ("level", "back", "nose_down", "nose_up", "right", "left")

_POSE_INSTRUCTIONS: dict[str, str] = {
    "level": "Place vehicle level on a flat surface (top up) and hold still.",
    "back": "Place vehicle upside down (back/top down) and hold still.",
    "nose_down": "Pitch vehicle nose down (>= 30 deg, ideally 90 deg) and hold still.",
    "nose_up": "Pitch vehicle nose up (ideally 90 deg) and hold still.",
    "right": "Roll vehicle onto its right side (90 deg) and hold still.",
    "left": "Roll vehicle onto its left side (90 deg) and hold still.",
}


def _extract_imu_sample(msg: Any) -> tuple[Vector3, Vector3] | None:
    """Extracts (accel, gyro) in MCU body FRD from vkmsg imu_sample or ROS2 sensor_msgs/Imu.

    vehkernel_bridge publishes sensor_msgs/Imu in body FLU (frd_to_flu: y and z negated);
    convert back to body FRD so host-side calibration matches MCU parameter axes.
    """
    if hasattr(msg, "device_instance") and int(msg.device_instance) != 0:
        return None
    if hasattr(msg, "accel") and hasattr(msg, "gyro"):
        a = msg.accel
        g = msg.gyro
        return (float(a[0]), float(a[1]), float(a[2])), (float(g[0]), float(g[1]), float(g[2]))
    if hasattr(msg, "linear_acceleration") and hasattr(msg, "angular_velocity"):
        a = msg.linear_acceleration
        g = msg.angular_velocity
        return (float(a.x), -float(a.y), -float(a.z)), (float(g.x), -float(g.y), -float(g.z))
    return None


class _ImuCollector:
    """Collects IMU samples over an McuTransport without mutating MCU state."""

    def __init__(self, transport: McuTransport) -> None:
        self._transport = transport
        self._active = False
        self._buf: list[tuple[Vector3, Vector3]] = []
        self._transport.subscribe_telemetry("imu", self._on_imu)

    def _on_imu(self, msg: Any) -> None:
        if not self._active:
            return
        parsed = _extract_imu_sample(msg)
        if parsed is not None:
            self._buf.append(parsed)

    def collect(
        self,
        count: int,
        timeout_s: float = 5.0,
        settle_s: float = 0.05,
    ) -> list[tuple[Vector3, Vector3]]:
        if settle_s > 0.0:
            settle_end = time.monotonic() + settle_s
            while time.monotonic() < settle_end:
                self._transport.poll(min(0.02, max(0.002, settle_end - time.monotonic())))

        self._buf.clear()
        self._active = True
        try:
            deadline = time.monotonic() + timeout_s
            while len(self._buf) < count and time.monotonic() < deadline:
                self._transport.poll(min(0.05, max(0.005, deadline - time.monotonic())))
            return list(self._buf[:count])
        finally:
            self._active = False


class GyroBiasRunner:
    """Stationary gyroscope bias calibration routine (`gyro_bias`)."""

    def __init__(self, collector: _ImuCollector) -> None:
        self._collector = collector

    def on_start(self, ctx: StepContext, options: Mapping[str, Any]) -> list[SessionEvent]:
        sample_count = int(options.get("sample_count", 50))
        timeout_s = float(options.get("timeout_s", 5.0))
        settle_s = float(options.get("settle_s", 0.05))

        samples = self._collector.collect(sample_count, timeout_s=timeout_s, settle_s=settle_s)
        if len(samples) < sample_count:
            return [
                Error(
                    step_id=ctx.step_id,
                    code="telemetry_timeout",
                    message=f"Collected only {len(samples)}/{sample_count} IMU samples within {timeout_s:.1f} s",
                )
            ]

        gyr_cal = axis_calibration_from_params(ctx.initial_params, "CAL_GYR", has_scale=False)
        acc_cal = axis_calibration_from_params(ctx.initial_params, "CAL_ACC", has_scale=True)
        trim = trim_from_params(ctx.initial_params)

        board_gyro = [to_board_raw(g, gyr_cal, trim) for _, g in samples]
        board_accel = [to_board_raw(a, acc_cal, trim) for a, _ in samples]

        try:
            res = solve_gyro_bias(board_gyro, board_accel, min_samples=min(10, sample_count))
        except CalibrationMathError as exc:
            return [Error(step_id=ctx.step_id, code=exc.code, message=str(exc))]

        ctx.proposed_params = {
            "CAL_GYR_XOFF": res.offset[0],
            "CAL_GYR_YOFF": res.offset[1],
            "CAL_GYR_ZOFF": res.offset[2],
        }
        ctx.ready_to_commit = True
        return [
            ProgressUpdate(step_id=ctx.step_id, progress=1.0, message="Gyroscope bias fit complete"),
            PreviewResult(
                step_id=ctx.step_id,
                proposed_params=dict(ctx.proposed_params),
                summary=(
                    f"Gyro bias: ({res.offset[0]:.5f}, {res.offset[1]:.5f}, {res.offset[2]:.5f}) rad/s; "
                    f"norm={res.bias_norm:.5f}, residual={res.post_cal_residual:.5f} rad/s"
                ),
            ),
        ]

    def on_prompt(self, ctx: StepContext, prompt_id: str, response: str) -> list[SessionEvent]:
        return []


class Accel6FaceRunner:
    """Human-assisted 6-face (or reduced conditioned) accelerometer calibration (`accel_6face`)."""

    def __init__(self, collector: _ImuCollector) -> None:
        self._collector = collector
        self._poses: tuple[str, ...] = DEFAULT_SIX_FACES
        self._samples_per_pose: int = 30
        self._timeout_s: float = 5.0
        self._settle_s: float = 0.05
        self._pose_index: int = 0
        self._collected: dict[str, list[Vector3]] = {}

    def on_start(self, ctx: StepContext, options: Mapping[str, Any]) -> list[SessionEvent]:
        self._poses = tuple(options.get("poses", DEFAULT_SIX_FACES))
        self._samples_per_pose = int(options.get("samples_per_pose", 30))
        self._timeout_s = float(options.get("timeout_s", 5.0))
        self._settle_s = float(options.get("settle_s", 0.05))
        self._pose_index = 0
        self._collected = {}

        if len(self._poses) < 3:
            return [
                Error(
                    step_id=ctx.step_id,
                    code="insufficient_poses",
                    message=f"Need at least 3 poses, got {len(self._poses)}",
                )
            ]

        first = self._poses[0]
        prompt_id = f"pose_{first}"
        ctx.pending_prompt_id = prompt_id
        return [
            PromptUser(
                step_id=ctx.step_id,
                prompt_id=prompt_id,
                message=f"[1/{len(self._poses)} {first}] {_POSE_INSTRUCTIONS.get(first, 'Hold pose steady.')}",
                options=("ok", "cancel"),
            )
        ]

    def on_prompt(self, ctx: StepContext, prompt_id: str, response: str) -> list[SessionEvent]:
        resp = response.lower()
        if resp in ("cancel", "abort", "no"):
            ctx.pending_prompt_id = None
            return []

        if resp != "done":
            pose_name = self._poses[self._pose_index]
            samples = self._collector.collect(
                self._samples_per_pose,
                timeout_s=self._timeout_s,
                settle_s=self._settle_s,
            )
            if len(samples) < self._samples_per_pose:
                return [
                    Error(
                        step_id=ctx.step_id,
                        code="telemetry_timeout",
                        message=(
                            f"Collected only {len(samples)}/{self._samples_per_pose} IMU samples "
                            f"for pose '{pose_name}'"
                        ),
                    )
                ]
            acc_cal = axis_calibration_from_params(ctx.initial_params, "CAL_ACC", has_scale=True)
            trim = trim_from_params(ctx.initial_params)
            self._collected[pose_name] = [to_board_raw(a, acc_cal, trim) for a, _ in samples]
            self._pose_index += 1

            if self._pose_index < len(self._poses):
                next_pose = self._poses[self._pose_index]
                next_prompt = f"pose_{next_pose}"
                ctx.pending_prompt_id = next_prompt
                opts: tuple[str, ...] = ("ok", "done", "cancel") if len(self._collected) >= 3 else ("ok", "cancel")
                return [
                    ProgressUpdate(
                        step_id=ctx.step_id,
                        progress=len(self._collected) / len(self._poses),
                        message=f"Captured '{pose_name}' ({len(self._collected)}/{len(self._poses)})",
                    ),
                    PromptUser(
                        step_id=ctx.step_id,
                        prompt_id=next_prompt,
                        message=(
                            f"[{self._pose_index + 1}/{len(self._poses)} {next_pose}] "
                            f"{_POSE_INSTRUCTIONS.get(next_pose, 'Hold pose steady.')}"
                        ),
                        options=opts,
                    ),
                ]

        ctx.pending_prompt_id = None
        try:
            res = solve_accel_6face(self._collected)
        except CalibrationMathError as exc:
            return [Error(step_id=ctx.step_id, code=exc.code, message=str(exc))]

        ctx.proposed_params = {
            "CAL_ACC_XOFF": res.offset[0],
            "CAL_ACC_YOFF": res.offset[1],
            "CAL_ACC_ZOFF": res.offset[2],
            "CAL_ACC_XSCALE": res.scale[0],
            "CAL_ACC_YSCALE": res.scale[1],
            "CAL_ACC_ZSCALE": res.scale[2],
        }
        ctx.ready_to_commit = True
        mode_tag = "reduced" if res.reduced_mode else "6-face"
        return [
            ProgressUpdate(step_id=ctx.step_id, progress=1.0, message="Accelerometer fit complete"),
            PreviewResult(
                step_id=ctx.step_id,
                proposed_params=dict(ctx.proposed_params),
                summary=(
                    f"Accel ({mode_tag}, {res.pose_count} poses): "
                    f"off=({res.offset[0]:.4f}, {res.offset[1]:.4f}, {res.offset[2]:.4f}) m/s^2, "
                    f"scale=({res.scale[0]:.4f}, {res.scale[1]:.4f}, {res.scale[2]:.4f}), "
                    f"max_res={res.max_residual:.4f} m/s^2"
                ),
            ),
        ]


class BoardAlignmentRunner:
    """Human-assisted TRIAD / level-only board alignment routine (`board_alignment`)."""

    def __init__(self, collector: _ImuCollector) -> None:
        self._collector = collector
        self._level_only: bool = False
        self._samples_per_pose: int = 30
        self._timeout_s: float = 5.0
        self._settle_s: float = 0.05
        self._level_samples: list[Vector3] = []

    def on_start(self, ctx: StepContext, options: Mapping[str, Any]) -> list[SessionEvent]:
        self._level_only = bool(options.get("level_only", False))
        self._samples_per_pose = int(options.get("samples_per_pose", 30))
        self._timeout_s = float(options.get("timeout_s", 5.0))
        self._settle_s = float(options.get("settle_s", 0.05))
        self._level_samples = []

        ctx.pending_prompt_id = "pose_level"
        return [
            PromptUser(
                step_id=ctx.step_id,
                prompt_id="pose_level",
                message=f"[level] {_POSE_INSTRUCTIONS['level']}",
                options=("ok", "cancel"),
            )
        ]

    def on_prompt(self, ctx: StepContext, prompt_id: str, response: str) -> list[SessionEvent]:
        if response.lower() in ("cancel", "abort", "no"):
            ctx.pending_prompt_id = None
            return []

        samples = self._collector.collect(
            self._samples_per_pose,
            timeout_s=self._timeout_s,
            settle_s=self._settle_s,
        )
        if len(samples) < self._samples_per_pose:
            return [
                Error(
                    step_id=ctx.step_id,
                    code="telemetry_timeout",
                    message=f"Collected only {len(samples)}/{self._samples_per_pose} IMU samples for '{prompt_id}'",
                )
            ]

        trim = trim_from_params(ctx.initial_params)
        board_cal_accel = [invert_trim(a, trim) for a, _ in samples]
        current_board_rot = int(ctx.initial_params.get("SENS_BOARD_ROT", 0))

        if prompt_id == "pose_level":
            self._level_samples = board_cal_accel
            if not self._level_only:
                ctx.pending_prompt_id = "pose_nose_down"
                return [
                    ProgressUpdate(step_id=ctx.step_id, progress=0.5, message="Captured level pose"),
                    PromptUser(
                        step_id=ctx.step_id,
                        prompt_id="pose_nose_down",
                        message=f"[nose_down] {_POSE_INSTRUCTIONS['nose_down']}",
                        options=("ok", "cancel"),
                    ),
                ]
            nose_down_arg: list[Vector3] | None = None
        elif prompt_id == "pose_nose_down":
            nose_down_arg = board_cal_accel
        else:
            return [
                Error(
                    step_id=ctx.step_id,
                    code="unknown_prompt",
                    message=f"Unexpected prompt_id '{prompt_id}'",
                )
            ]

        ctx.pending_prompt_id = None
        try:
            res = solve_board_alignment(
                self._level_samples,
                nose_down_arg,
                current_board_rot=current_board_rot,
                level_only=self._level_only,
            )
        except CalibrationMathError as exc:
            return [Error(step_id=ctx.step_id, code=exc.code, message=str(exc))]

        ctx.proposed_params = {
            "SENS_TRIM_ROLL": res.trim_roll_deg,
            "SENS_TRIM_PITCH": res.trim_pitch_deg,
            "SENS_TRIM_YAW": res.trim_yaw_deg,
        }
        ctx.ready_to_commit = True
        mode_tag = "level-only" if res.level_only else "TRIAD"
        return [
            ProgressUpdate(step_id=ctx.step_id, progress=1.0, message="Board alignment complete"),
            PreviewResult(
                step_id=ctx.step_id,
                proposed_params=dict(ctx.proposed_params),
                summary=(
                    f"Board trim ({mode_tag}): roll={res.trim_roll_deg:.3f} deg, "
                    f"pitch={res.trim_pitch_deg:.3f} deg, yaw={res.trim_yaw_deg:.3f} deg"
                ),
            ),
        ]


def register_imu_routines(session: CalibrationSession) -> None:
    """Registers gyro_bias, accel_6face, and board_alignment runners on a CalibrationSession."""
    collector = _ImuCollector(session.transport)  # type: ignore[arg-type]
    session.register_runner("gyro_bias", GyroBiasRunner(collector))
    session.register_runner("accel_6face", Accel6FaceRunner(collector))
    session.register_runner("board_alignment", BoardAlignmentRunner(collector))
