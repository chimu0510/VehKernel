# SPDX-License-Identifier: GPL-3.0-or-later
"""Companion sensor extrinsic calibration routines (ADR-0030, spec 0019).

Implements:
  - `rgbd_tilt_height`: automatic RANSAC floor plane fit for camera roll, pitch, and z.
  - `lidar_orientation`: semi-auto spin (roll 0 vs 180) and straight-motion yaw solver.
  - `rgbd_yaw`: horizontal RGB-D slice alignment against 2D LiDAR.
"""

from __future__ import annotations

import math
import struct
import time
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from ..core.fingerprint import compute_all_mcu_fingerprints
from ..core.math_extrinsics import (
    LaserScan2D,
    LidarOrientationResult,
    RgbdTiltHeightResult,
    RgbdYawResult,
    solve_lidar_orientation,
    solve_rgbd_tilt_height,
    solve_rgbd_yaw,
)
from ..core.math_imu import CalibrationMathError, Vector3
from ..core.profile_io import (
    ProfileWriteError,
    compute_extrinsic_fingerprint,
    load_calibration_report,
    save_calibration_report,
    write_sensor_pose,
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


def parse_pointcloud2_xyz(msg: Any, *, max_points: int = 8000) -> list[Vector3]:
    """Parses a sensor_msgs/PointCloud2 (or duck-typed) message into (x, y, z) tuples.

    Strides large clouds directly during binary unpacking so pure-Python execution
    stays fast on 320x240+ depth clouds.
    """
    if hasattr(msg, "points") and isinstance(msg.points, (list, tuple)):
        pts = msg.points
        stride = max(1, len(pts) // max_points) if len(pts) > max_points else 1
        return [(float(p[0]), float(p[1]), float(p[2])) for p in pts[::stride]]

    offsets: dict[str, tuple[int, int]] = {}
    for f in msg.fields:
        if f.name in ("x", "y", "z"):
            offsets[f.name] = (int(f.offset), int(f.datatype))
    if not {"x", "y", "z"}.issubset(offsets):
        raise ValueError("PointCloud2 message missing x/y/z fields")

    endian = ">" if getattr(msg, "is_bigendian", False) else "<"
    type_fmt = {7: "f", 8: "d"}  # FLOAT32=7, FLOAT64=8
    fx_off, fx_dt = offsets["x"]
    fy_off, fy_dt = offsets["y"]
    fz_off, fz_dt = offsets["z"]
    if fx_dt not in type_fmt or fy_dt not in type_fmt or fz_dt not in type_fmt:
        raise ValueError("PointCloud2 x/y/z fields must be FLOAT32 or FLOAT64")

    fmt_x = endian + type_fmt[fx_dt]
    fmt_y = endian + type_fmt[fy_dt]
    fmt_z = endian + type_fmt[fz_dt]

    point_step = int(msg.point_step)
    total_pts = int(msg.width) * int(msg.height)
    if total_pts <= 0 or point_step <= 0:
        return []

    data = memoryview(msg.data)
    stride = max(1, total_pts // max_points) if total_pts > max_points else 1
    out: list[Vector3] = []
    for idx in range(0, total_pts, stride):
        base = idx * point_step
        if base + point_step > len(data):
            break
        x = struct.unpack_from(fmt_x, data, base + fx_off)[0]
        y = struct.unpack_from(fmt_y, data, base + fy_off)[0]
        z = struct.unpack_from(fmt_z, data, base + fz_off)[0]
        if math.isfinite(x) and math.isfinite(y) and math.isfinite(z):
            out.append((float(x), float(y), float(z)))
    return out


def parse_laserscan_2d(msg: Any) -> LaserScan2D:
    """Converts a sensor_msgs/LaserScan (or LaserScan2D) into LaserScan2D."""
    if isinstance(msg, LaserScan2D):
        return msg
    return LaserScan2D(
        ranges=tuple(float(r) for r in msg.ranges),
        angle_min=float(msg.angle_min),
        angle_increment=float(msg.angle_increment),
        range_min=float(msg.range_min),
        range_max=float(msg.range_max),
    )


def _extract_imu_flu(msg: Any) -> tuple[Vector3, Vector3] | None:
    """Extracts (accel, gyro) in body FLU from sensor_msgs/Imu or vkmsg imu_sample."""
    if hasattr(msg, "linear_acceleration") and hasattr(msg, "angular_velocity"):
        a = msg.linear_acceleration
        g = msg.angular_velocity
        return (float(a.x), float(a.y), float(a.z)), (float(g.x), float(g.y), float(g.z))
    if hasattr(msg, "accel") and hasattr(msg, "gyro"):
        a = msg.accel
        g = msg.gyro
        return (float(a[0]), -float(a[1]), -float(a[2])), (float(g[0]), -float(g[1]), -float(g[2]))
    return None


def _resolve_profile_and_sensor(
    options: Mapping[str, Any],
    *,
    expected_class: str,
    default_sensor: str,
) -> tuple[Path, str, float, tuple[float, float, float], tuple[float, float, float]]:
    """Resolves profile path, sensor name, base_height, and current (xyz, rpy_deg)."""
    from vehkernel_bringup.profile import ProfileError, load_profile, resolve_vehicle_profile_path

    if "profile_path" in options:
        profile_path = Path(options["profile_path"]).expanduser().resolve()
    else:
        vehicle = str(options.get("vehicle", "wheeltec-4wd-diff"))
        profile_path = resolve_vehicle_profile_path(
            vehicle,
            user_dir=options.get("user_dir"),
            shipped_dir=options.get("shipped_dir"),
        )

    sensors_dir = options.get("sensors_dir")
    localization_dir = options.get("localization_dir")
    if sensors_dir is None or localization_dir is None:
        from ..core.profile_io import _default_bringup_root

        root = _default_bringup_root()
        if root is not None:
            sensors_dir = sensors_dir or (root / "sensors")
            localization_dir = localization_dir or (root / "localization")

    if sensors_dir is not None and localization_dir is not None:
        try:
            profile = load_profile(
                profile_path, sensors_dir=Path(sensors_dir), localization_dir=Path(localization_dir)
            )
        except ProfileError as exc:
            raise ValueError(str(exc)) from exc
        requested = options.get("sensor_name")
        for s in profile.sensors:
            if requested and s.name == requested:
                return profile_path, s.name, profile.footprint.base_height, s.pose.xyz, s.pose.rpy_deg
            if not requested and s.descriptor.sensor_class == expected_class:
                return profile_path, s.name, profile.footprint.base_height, s.pose.xyz, s.pose.rpy_deg
        raise ValueError(f"No '{expected_class}' sensor found in {profile_path}")

    return (
        profile_path,
        str(options.get("sensor_name", default_sensor)),
        float(options.get("base_height_m", 0.0)),
        tuple(float(v) for v in options.get("current_xyz", (0.0, 0.0, 0.0))),  # type: ignore[return-value]
        tuple(float(v) for v in options.get("current_rpy_deg", (0.0, 0.0, 0.0))),  # type: ignore[return-value]
    )


class _ExtrinsicTelemetryCollector:
    """Collects IMU, PointCloud2, and LaserScan messages from an McuTransport."""

    def __init__(self, transport: McuTransport) -> None:
        self._transport = transport
        self._imu_buf: list[tuple[float, Vector3, Vector3]] = []
        self._imu_active = False
        self._cloud_buf: list[list[Vector3]] = []
        self._cloud_active = False
        self._scan_buf: list[LaserScan2D] = []
        self._scan_active = False
        self._subscribed_topics: set[str] = set()

        self._transport.subscribe_telemetry("imu", self._on_imu)

    def _on_imu(self, msg: Any) -> None:
        if not self._imu_active:
            return
        parsed = _extract_imu_flu(msg)
        if parsed is not None:
            self._imu_buf.append((time.monotonic(), parsed[0], parsed[1]))

    def _on_cloud(self, msg: Any) -> None:
        if not self._cloud_active:
            return
        pts = parse_pointcloud2_xyz(msg)
        if len(pts) >= 10:
            self._cloud_buf.append(pts)

    def _on_scan(self, msg: Any) -> None:
        if not self._scan_active:
            return
        self._scan_buf.append(parse_laserscan_2d(msg))

    def ensure_cloud_subscription(self, topic: str) -> None:
        if topic in self._subscribed_topics:
            return
        if hasattr(self._transport, "subscribe_topic"):
            from sensor_msgs.msg import PointCloud2

            self._transport.subscribe_topic(topic, PointCloud2, self._on_cloud)
        else:
            self._transport.subscribe_telemetry("pointcloud", self._on_cloud)
        self._subscribed_topics.add(topic)

    def ensure_scan_subscription(self, topic: str) -> None:
        if topic in self._subscribed_topics:
            return
        if hasattr(self._transport, "subscribe_topic"):
            from sensor_msgs.msg import LaserScan

            self._transport.subscribe_topic(topic, LaserScan, self._on_scan)
        else:
            self._transport.subscribe_telemetry("laserscan", self._on_scan)
        self._subscribed_topics.add(topic)

    def collect_imu(self, count: int, timeout_s: float = 3.0) -> list[tuple[float, Vector3, Vector3]]:
        self._imu_buf.clear()
        self._imu_active = True
        try:
            deadline = time.monotonic() + timeout_s
            while len(self._imu_buf) < count and time.monotonic() < deadline:
                self._transport.poll(min(0.05, max(0.005, deadline - time.monotonic())))
            return list(self._imu_buf[:count])
        finally:
            self._imu_active = False

    def collect_clouds(self, topic: str, count: int, timeout_s: float = 5.0) -> list[list[Vector3]]:
        self.ensure_cloud_subscription(topic)
        self._cloud_buf.clear()
        self._cloud_active = True
        try:
            deadline = time.monotonic() + timeout_s
            while len(self._cloud_buf) < count and time.monotonic() < deadline:
                self._transport.poll(min(0.05, max(0.005, deadline - time.monotonic())))
            return list(self._cloud_buf[:count])
        finally:
            self._cloud_active = False

    def collect_scans(self, topic: str, count: int, timeout_s: float = 5.0) -> list[LaserScan2D]:
        self.ensure_scan_subscription(topic)
        self._scan_buf.clear()
        self._scan_active = True
        try:
            deadline = time.monotonic() + timeout_s
            while len(self._scan_buf) < count and time.monotonic() < deadline:
                self._transport.poll(min(0.05, max(0.005, deadline - time.monotonic())))
            return list(self._scan_buf[:count])
        finally:
            self._scan_active = False

    def start_gyro_integration(self) -> None:
        self._imu_buf.clear()
        self._imu_active = True

    def stop_gyro_integration(self) -> float:
        self._imu_active = False
        if len(self._imu_buf) < 2:
            return 0.0
        delta_psi = 0.0
        for i in range(1, len(self._imu_buf)):
            dt = self._imu_buf[i][0] - self._imu_buf[i - 1][0]
            gz = 0.5 * (self._imu_buf[i][2][2] + self._imu_buf[i - 1][2][2])
            delta_psi += gz * dt
        return delta_psi


@dataclass
class _PendingPoseCommit:
    profile_path: Path
    sensor_name: str
    xyz: tuple[float, float, float]
    rpy_deg: tuple[float, float, float]
    quality: dict[str, Any]
    options: Mapping[str, Any]


def _commit_pose_and_report(ctx: StepContext, pending: _PendingPoseCommit) -> None:
    res = write_sensor_pose(
        pending.profile_path,
        pending.sensor_name,
        pending.xyz,
        pending.rpy_deg,
        user_dir=pending.options.get("user_dir"),
        shipped_dir=pending.options.get("shipped_dir"),
        sensors_dir=pending.options.get("sensors_dir"),
        localization_dir=pending.options.get("localization_dir"),
    )
    vehicle_name = res.profile_path.stem
    report_dir = pending.options.get("report_dir")
    existing = load_calibration_report(vehicle_name, report_dir=report_dir) or {}
    steps = dict(existing.get("steps", {}))

    mcu_fps: dict[str, int] = {}
    if "CAL_GYR_FP" in ctx.initial_params:
        try:
            mcu_fps = compute_all_mcu_fingerprints(ctx.initial_params)
        except KeyError:
            mcu_fps = {
                k: int(v) for k, v in ctx.initial_params.items() if k.startswith("CAL_") and k.endswith("_FP")
            }

    fp = compute_extrinsic_fingerprint(
        ctx.step_id,
        res.xyz,
        res.rpy_deg,
        upstream_fps=list(mcu_fps.values()),
    )
    steps[ctx.step_id] = {
        "fingerprint": fp,
        "sensor_name": res.sensor_name,
        "pose_xyz": list(res.xyz),
        "pose_rpy_deg": list(res.rpy_deg),
        **pending.quality,
    }
    save_calibration_report(
        vehicle_name,
        profile_path=res.profile_path,
        mcu_fingerprints=mcu_fps,
        steps=steps,
        report_dir=report_dir,
    )


class RgbdTiltHeightRunner:
    """Automatic RGB-D floor plane roll, pitch, and height calibration (`rgbd_tilt_height`)."""

    def __init__(self, collector: _ExtrinsicTelemetryCollector) -> None:
        self._collector = collector
        self._pending: _PendingPoseCommit | None = None

    def on_start(self, ctx: StepContext, options: Mapping[str, Any]) -> list[SessionEvent]:
        self._pending = None
        try:
            profile_path, sensor_name, base_height, cur_xyz, cur_rpy = _resolve_profile_and_sensor(
                options, expected_class="depth_camera", default_sensor="front_camera"
            )
        except (OSError, ValueError) as exc:
            return [Error(step_id=ctx.step_id, code="profile_error", message=str(exc))]

        frame_count = int(options.get("frame_count", 3))
        timeout_s = float(options.get("timeout_s", 5.0))
        cloud_topic = str(options.get("cloud_topic", f"/{sensor_name}/points"))

        imu_samples = self._collector.collect_imu(int(options.get("imu_samples", 10)), timeout_s=timeout_s)
        if imu_samples:
            ax = sum(s[1][0] for s in imu_samples) / len(imu_samples)
            ay = sum(s[1][1] for s in imu_samples) / len(imu_samples)
            az = sum(s[1][2] for s in imu_samples) / len(imu_samples)
            # ROS2 /imu/data linear_acceleration is upward specific force; downward gravity is -accel.
            gravity_body = (-ax, -ay, -az)
        else:
            gravity_body = (0.0, 0.0, -9.80665)

        clouds = self._collector.collect_clouds(cloud_topic, frame_count, timeout_s=timeout_s)
        if len(clouds) < frame_count:
            return [
                Error(
                    step_id=ctx.step_id,
                    code="telemetry_timeout",
                    message=f"Collected only {len(clouds)}/{frame_count} PointCloud2 frames on {cloud_topic}",
                )
            ]

        try:
            res: RgbdTiltHeightResult = solve_rgbd_tilt_height(
                clouds,
                base_height_m=base_height,
                gravity_body=gravity_body,
                seed=int(options.get("seed", 42)),
            )
        except CalibrationMathError as exc:
            return [Error(step_id=ctx.step_id, code=exc.code, message=str(exc))]

        new_xyz = (cur_xyz[0], cur_xyz[1], round(res.height_above_base_link_m, 4))
        new_rpy = (round(res.roll_deg, 3), round(res.pitch_deg, 3), cur_rpy[2])
        self._pending = _PendingPoseCommit(
            profile_path=profile_path,
            sensor_name=sensor_name,
            xyz=new_xyz,
            rpy_deg=new_rpy,
            quality={
                "inlier_ratio": res.inlier_ratio,
                "rms_error_m": res.rms_error_m,
                "frame_consistency_deg": res.frame_consistency_deg,
            },
            options=options,
        )
        ctx.proposed_params = {}
        ctx.ready_to_commit = True
        return [
            ProgressUpdate(step_id=ctx.step_id, progress=1.0, message="RGB-D floor plane fit complete"),
            PreviewResult(
                step_id=ctx.step_id,
                proposed_params={},
                summary=(
                    f"{sensor_name}: roll={new_rpy[0]:.3f} deg, pitch={new_rpy[1]:.3f} deg, "
                    f"z={new_xyz[2]:.4f} m (inliers={res.inlier_ratio:.1%}, rms={res.rms_error_m:.4f} m)"
                ),
            ),
        ]

    def on_prompt(self, ctx: StepContext, prompt_id: str, response: str) -> list[SessionEvent]:
        return []

    def on_commit(self, ctx: StepContext) -> None:
        if self._pending is None:
            raise ProfileWriteError("No pending RGB-D tilt/height result to commit")
        _commit_pose_and_report(ctx, self._pending)
        self._pending = None


class LidarOrientationRunner:
    """Semi-automatic 2D LiDAR roll (0 vs 180) and yaw calibration (`lidar_orientation`)."""

    def __init__(self, collector: _ExtrinsicTelemetryCollector) -> None:
        self._collector = collector
        self._pending: _PendingPoseCommit | None = None
        self._profile_path: Path | None = None
        self._sensor_name: str = "front_lidar"
        self._cur_xyz: tuple[float, float, float] = (0.0, 0.0, 0.18)
        self._cur_rpy: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._scan_topic: str = "/front_lidar/scan"
        self._timeout_s: float = 5.0
        self._options: Mapping[str, Any] = {}
        self._spin_before: LaserScan2D | None = None
        self._spin_after: LaserScan2D | None = None
        self._delta_psi_imu: float = 0.0
        self._fwd_before: LaserScan2D | None = None

    def on_start(self, ctx: StepContext, options: Mapping[str, Any]) -> list[SessionEvent]:
        self._pending = None
        self._options = options
        self._timeout_s = float(options.get("timeout_s", 5.0))
        try:
            self._profile_path, self._sensor_name, _, self._cur_xyz, self._cur_rpy = (
                _resolve_profile_and_sensor(
                    options, expected_class="lidar_2d", default_sensor="front_lidar"
                )
            )
        except (OSError, ValueError) as exc:
            return [Error(step_id=ctx.step_id, code="profile_error", message=str(exc))]

        self._scan_topic = str(options.get("scan_topic", f"/{self._sensor_name}/scan"))
        scans = self._collector.collect_scans(self._scan_topic, 1, timeout_s=self._timeout_s)
        if not scans:
            return [
                Error(
                    step_id=ctx.step_id,
                    code="telemetry_timeout",
                    message=f"No LaserScan received on {self._scan_topic}",
                )
            ]
        self._spin_before = scans[0]
        self._collector.start_gyro_integration()
        ctx.pending_prompt_id = "spin_complete"
        return [
            PromptUser(
                step_id=ctx.step_id,
                prompt_id="spin_complete",
                message="Rotate the vehicle in place (~45 deg), then confirm.",
                options=("ok", "cancel"),
            )
        ]

    def on_prompt(self, ctx: StepContext, prompt_id: str, response: str) -> list[SessionEvent]:
        if response.lower() in ("cancel", "abort", "no"):
            ctx.pending_prompt_id = None
            return []

        if prompt_id == "spin_complete":
            self._delta_psi_imu = self._collector.stop_gyro_integration()
            if "delta_psi_imu_rad" in self._options:
                self._delta_psi_imu = float(self._options["delta_psi_imu_rad"])
            scans = self._collector.collect_scans(self._scan_topic, 1, timeout_s=self._timeout_s)
            if not scans:
                return [
                    Error(
                        step_id=ctx.step_id,
                        code="telemetry_timeout",
                        message=f"No LaserScan received on {self._scan_topic} after spin",
                    )
                ]
            self._spin_after = scans[0]
            self._fwd_before = scans[0]
            ctx.pending_prompt_id = "forward_complete"
            return [
                ProgressUpdate(step_id=ctx.step_id, progress=0.5, message="Spin scan captured"),
                PromptUser(
                    step_id=ctx.step_id,
                    prompt_id="forward_complete",
                    message="Drive straight forward ~0.5 m facing a structured wall/corner, then confirm.",
                    options=("ok", "cancel"),
                ),
            ]

        if prompt_id == "forward_complete":
            scans = self._collector.collect_scans(self._scan_topic, 1, timeout_s=self._timeout_s)
            if not scans:
                return [
                    Error(
                        step_id=ctx.step_id,
                        code="telemetry_timeout",
                        message=f"No LaserScan received on {self._scan_topic} after forward motion",
                    )
                ]
            fwd_after = scans[0]
            assert self._spin_before is not None and self._spin_after is not None and self._fwd_before is not None
            try:
                res: LidarOrientationResult = solve_lidar_orientation(
                    self._spin_before,
                    self._spin_after,
                    self._delta_psi_imu,
                    self._fwd_before,
                    fwd_after,
                )
            except CalibrationMathError as exc:
                return [Error(step_id=ctx.step_id, code=exc.code, message=str(exc))]

            new_rpy = (round(res.roll_deg, 3), self._cur_rpy[1], round(res.yaw_deg, 3))
            assert self._profile_path is not None
            self._pending = _PendingPoseCommit(
                profile_path=self._profile_path,
                sensor_name=self._sensor_name,
                xyz=self._cur_xyz,
                rpy_deg=new_rpy,
                quality={
                    "inverted": res.inverted,
                    "confidence": res.confidence,
                    "yaw_consistency_deg": res.yaw_consistency_deg,
                },
                options=self._options,
            )
            ctx.pending_prompt_id = None
            ctx.proposed_params = {}
            ctx.ready_to_commit = True
            return [
                ProgressUpdate(step_id=ctx.step_id, progress=1.0, message="LiDAR orientation fit complete"),
                PreviewResult(
                    step_id=ctx.step_id,
                    proposed_params={},
                    summary=(
                        f"{self._sensor_name}: roll={new_rpy[0]:.1f} deg, yaw={new_rpy[2]:.3f} deg "
                        f"(confidence={res.confidence:.2f})"
                    ),
                ),
            ]

        return []

    def on_commit(self, ctx: StepContext) -> None:
        if self._pending is None:
            raise ProfileWriteError("No pending LiDAR orientation result to commit")
        _commit_pose_and_report(ctx, self._pending)
        self._pending = None


class RgbdYawRunner:
    """RGB-D camera yaw alignment against 2D LiDAR (`rgbd_yaw`)."""

    def __init__(self, collector: _ExtrinsicTelemetryCollector) -> None:
        self._collector = collector
        self._pending: _PendingPoseCommit | None = None

    def on_start(self, ctx: StepContext, options: Mapping[str, Any]) -> list[SessionEvent]:
        self._pending = None
        try:
            cam_profile_path, cam_name, _, cam_xyz, cam_rpy = _resolve_profile_and_sensor(
                options, expected_class="depth_camera", default_sensor="front_camera"
            )
            _, lidar_name, _, lidar_xyz, lidar_rpy = _resolve_profile_and_sensor(
                {**options, "sensor_name": options.get("lidar_sensor_name", "")}
                if options.get("lidar_sensor_name")
                else {k: v for k, v in options.items() if k != "sensor_name"},
                expected_class="lidar_2d",
                default_sensor="front_lidar",
            )
        except (OSError, ValueError) as exc:
            return [Error(step_id=ctx.step_id, code="profile_error", message=str(exc))]

        timeout_s = float(options.get("timeout_s", 5.0))
        cloud_topic = str(options.get("cloud_topic", f"/{cam_name}/points"))
        scan_topic = str(options.get("scan_topic", f"/{lidar_name}/scan"))

        clouds = self._collector.collect_clouds(cloud_topic, 1, timeout_s=timeout_s)
        if not clouds:
            return [
                Error(
                    step_id=ctx.step_id,
                    code="telemetry_timeout",
                    message=f"No PointCloud2 received on {cloud_topic}",
                )
            ]
        scans = self._collector.collect_scans(scan_topic, 1, timeout_s=timeout_s)
        if not scans:
            return [
                Error(
                    step_id=ctx.step_id,
                    code="telemetry_timeout",
                    message=f"No LaserScan received on {scan_topic}",
                )
            ]

        try:
            res: RgbdYawResult = solve_rgbd_yaw(
                clouds[0],
                scans[0],
                camera_roll_deg=cam_rpy[0],
                camera_pitch_deg=cam_rpy[1],
                camera_z_m=cam_xyz[2],
                camera_xy_m=(cam_xyz[0], cam_xyz[1]),
                lidar_xyz_m=lidar_xyz,
                lidar_rpy_deg=lidar_rpy,
            )
        except CalibrationMathError as exc:
            return [Error(step_id=ctx.step_id, code=exc.code, message=str(exc))]

        new_rpy = (cam_rpy[0], cam_rpy[1], round(res.yaw_deg, 3))
        self._pending = _PendingPoseCommit(
            profile_path=cam_profile_path,
            sensor_name=cam_name,
            xyz=cam_xyz,
            rpy_deg=new_rpy,
            quality={
                "before_residual_deg": res.before_residual_deg,
                "after_residual_deg": res.after_residual_deg,
                "confidence": res.confidence,
            },
            options=options,
        )
        ctx.proposed_params = {}
        ctx.ready_to_commit = True
        return [
            ProgressUpdate(step_id=ctx.step_id, progress=1.0, message="RGB-D yaw alignment complete"),
            PreviewResult(
                step_id=ctx.step_id,
                proposed_params={},
                summary=(
                    f"{cam_name}: yaw={new_rpy[2]:.3f} deg "
                    f"(residual {res.before_residual_deg:.2f} -> {res.after_residual_deg:.2f} deg)"
                ),
            ),
        ]

    def on_prompt(self, ctx: StepContext, prompt_id: str, response: str) -> list[SessionEvent]:
        return []

    def on_commit(self, ctx: StepContext) -> None:
        if self._pending is None:
            raise ProfileWriteError("No pending RGB-D yaw result to commit")
        _commit_pose_and_report(ctx, self._pending)
        self._pending = None


def register_extrinsic_routines(session: CalibrationSession, transport: McuTransport | None = None) -> None:
    """Registers rgbd_tilt_height, lidar_orientation, and rgbd_yaw runners on session."""
    mcu_transport = transport if transport is not None else session.transport  # type: ignore[assignment]
    collector = _ExtrinsicTelemetryCollector(mcu_transport)
    session.register_runner("rgbd_tilt_height", RgbdTiltHeightRunner(collector))
    session.register_runner("lidar_orientation", LidarOrientationRunner(collector))
    session.register_runner("rgbd_yaw", RgbdYawRunner(collector))
