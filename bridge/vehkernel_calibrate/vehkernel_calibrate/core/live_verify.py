# SPDX-License-Identifier: GPL-3.0-or-later
"""Pure-Python live preview, accuracy verification, and report core (ADR-0030).

Standard library only (zero ROS2 or numpy imports).
Powers both the zero-dependency Web UI (`vk_verify --web`) and the live
terminal dashboard (`vk_verify --cli`), reusing the exact solvers in
`math_extrinsics.py` without aborting when a scene is not yet ready.
"""

from __future__ import annotations

import datetime
import math
from collections import deque
from collections.abc import Mapping, Sequence
from dataclasses import asdict, dataclass
from typing import Any

from .math_extrinsics import (
    DEFAULT_LIDAR_MIN_CONFIDENCE,
    DEFAULT_LIDAR_MIN_GYRO_DELTA_DEG,
    DEFAULT_LIDAR_MIN_TRANSLATION_M,
    DEFAULT_RGBD_INLIER_DIST_M,
    DEFAULT_RGBD_MAX_POINTS,
    DEFAULT_RGBD_MAX_RMS_M,
    DEFAULT_RGBD_MIN_DEPTH_M,
    DEFAULT_RGBD_MIN_INLIER_RATIO,
    DEFAULT_RGBD_RANSAC_ITERS,
    DEFAULT_RGBD_SLICE_HALF_HEIGHT_M,
    DEFAULT_RGBD_YAW_MIN_CONFIDENCE,
    LaserScan2D,
    LidarOrientationResult,
    Point2D,
    _build_occupancy_lookup,
    _filter_and_subsample_floor_points,
    _fit_plane_tls,
    _ransac_floor_plane,
    _roll_pitch_from_normal,
    _rotate_rpy_deg,
    _vec_norm,
    _wrap_deg,
    _wrap_rad,
    optical_to_camera_link,
    scan_to_points_2d,
    solve_lidar_orientation,
    solve_rgbd_yaw,
)
from .math_imu import CalibrationMathError, Vector3

# Accuracy verification pass thresholds (mm / deg / %).
FLOOR_MEAN_PASS_MM = 10.0
FRONT_DELTA_X_PASS_MM = 15.0
LATERAL_DELTA_Y_PASS_MM = 15.0
ODOM_LINE_PASS_PCT = 1.0
SPIN_YAW_PASS_DEG_PER_TURN = 1.5
IMU_SPIN_TILT_PASS_DEG = 2.0

OPTIMAL_PITCH_MIN_DEG = 0.0
OPTIMAL_PITCH_MAX_DEG = 5.0
ACCEPTABLE_PITCH_MIN_DEG = -1.0
ACCEPTABLE_PITCH_MAX_DEG = 8.0


def _median(values: Sequence[float]) -> float:
    ordered = sorted(values)
    n = len(ordered)
    mid = n // 2
    if n % 2 == 1:
        return ordered[mid]
    return 0.5 * (ordered[mid - 1] + ordered[mid])


def _voxel_bin_2d(pairs: Sequence[Point2D], cell_m: float = 0.02, max_count: int = 260) -> list[list[float]]:
    """Stabilizes noisy point clouds for 2D plotting by averaging points per grid cell."""
    if not pairs:
        return []
    inv = 1.0 / cell_m
    bins: dict[tuple[int, int], list[float]] = {}
    for x, y in pairs:
        key = (int(math.floor(x * inv)), int(math.floor(y * inv)))
        acc = bins.get(key)
        if acc is None:
            bins[key] = [x, y, 1.0]
        else:
            acc[0] += x
            acc[1] += y
            acc[2] += 1.0
    # Require >= 2 points per cell when dense to drop isolated depth speckles.
    min_votes = 2 if len(pairs) >= 120 else 1
    out = [
        [round(acc[0] / acc[2], 4), round(acc[1] / acc[2], 4)]
        for acc in bins.values()
        if acc[2] >= min_votes
    ]
    if not out:
        out = [[round(acc[0] / acc[2], 4), round(acc[1] / acc[2], 4)] for acc in bins.values()]
    if len(out) > max_count:
        stride = max(1, len(out) // max_count)
        out = out[::stride][:max_count]
    return out


def _downsample_pairs(pairs: Sequence[Point2D], max_count: int) -> list[list[float]]:
    if not pairs:
        return []
    stride = max(1, len(pairs) // max_count) if len(pairs) > max_count else 1
    return [[round(p[0], 4), round(p[1], 4)] for p in pairs[::stride][:max_count]]


def transform_optical_to_base_link(
    pt_optical: Vector3,
    camera_xyz: Vector3,
    camera_rpy_deg: Vector3,
) -> Vector3:
    """Transforms one optical-frame 3D point into `base_link` (REP 103 FLU)."""
    link_pt = optical_to_camera_link(pt_optical)
    rx, ry, rz = _rotate_rpy_deg(link_pt, camera_rpy_deg[0], camera_rpy_deg[1], camera_rpy_deg[2])
    return (rx + camera_xyz[0], ry + camera_xyz[1], rz + camera_xyz[2])


def transform_lidar_to_base_link(
    scan: LaserScan2D,
    lidar_xyz: Vector3,
    lidar_rpy_deg: Vector3,
    *,
    max_points: int = 540,
) -> list[Point2D]:
    """Transforms a 2D LaserScan into `base_link` 2D `(x, y)` points."""
    raw = scan_to_points_2d(scan, max_points=max_points)
    out: list[Point2D] = []
    for lx, ly in raw:
        bx, by, _ = _rotate_rpy_deg((lx, ly, 0.0), lidar_rpy_deg[0], lidar_rpy_deg[1], lidar_rpy_deg[2])
        out.append((bx + lidar_xyz[0], by + lidar_xyz[1]))
    return out


def quaternion_to_rpy_deg(qx: float, qy: float, qz: float, qw: float) -> tuple[float, float, float]:
    """Converts a unit quaternion `(x, y, z, w)` to intrinsic ZYX `(roll, pitch, yaw)` in degrees."""
    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (qw * qy - qz * qx)
    sinp = max(-1.0, min(1.0, sinp))
    pitch = math.asin(sinp)

    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


@dataclass(frozen=True)
class FloorPreview:
    """Live RGB-D floor plane preview and quality gates."""

    has_data: bool
    ready: bool
    status_reason: str
    pitch_zone: str
    point_count: int
    inlier_count: int
    inlier_ratio: float
    rms_mm: float | None
    solved_roll_deg: float | None
    solved_pitch_deg: float | None
    solved_height_above_footprint_m: float | None
    solved_camera_z_m: float | None
    current_floor_count: int
    current_floor_mean_z_mm: float | None
    current_floor_median_z_mm: float | None
    current_near_z_mm: float | None
    current_far_z_mm: float | None
    current_pass: bool
    side_points_current: list[list[float]]
    side_points_solved: list[list[float]]

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def _classify_pitch_zone(pitch_deg: float | None) -> str:
    if pitch_deg is None:
        return "UNKNOWN"
    if OPTIMAL_PITCH_MIN_DEG <= pitch_deg <= OPTIMAL_PITCH_MAX_DEG:
        return "OPTIMAL"
    if ACCEPTABLE_PITCH_MIN_DEG <= pitch_deg <= ACCEPTABLE_PITCH_MAX_DEG:
        return "ACCEPTABLE"
    return "ADJUST"


def analyze_floor_frame(
    optical_points: Sequence[Vector3],
    *,
    camera_xyz: Vector3,
    camera_rpy_deg: Vector3,
    base_height_m: float,
    gravity_body: Vector3 = (0.0, 0.0, -9.80665),
    min_depth_m: float = DEFAULT_RGBD_MIN_DEPTH_M,
    max_depth_m: float = 2.2,
    max_points: int = DEFAULT_RGBD_MAX_POINTS,
    ransac_iterations: int = DEFAULT_RGBD_RANSAC_ITERS,
    inlier_dist_m: float = DEFAULT_RGBD_INLIER_DIST_M,
    min_inlier_ratio: float = DEFAULT_RGBD_MIN_INLIER_RATIO,
    max_rms_m: float = DEFAULT_RGBD_MAX_RMS_M,
    fast_preview: bool = False,
    seed: int = 42,
) -> FloorPreview:
    """Evaluates live RGB-D floor alignment and RANSAC tilt/height readiness without raising."""
    if not optical_points:
        return FloorPreview(
            has_data=False,
            ready=False,
            status_reason="Waiting for RGB-D point cloud...",
            pitch_zone="UNKNOWN",
            point_count=0,
            inlier_count=0,
            inlier_ratio=0.0,
            rms_mm=None,
            solved_roll_deg=None,
            solved_pitch_deg=None,
            solved_height_above_footprint_m=None,
            solved_camera_z_m=None,
            current_floor_count=0,
            current_floor_mean_z_mm=None,
            current_floor_median_z_mm=None,
            current_near_z_mm=None,
            current_far_z_mm=None,
            current_pass=False,
            side_points_current=[],
            side_points_solved=[],
        )

    eff_max_points = min(max_points, 1000) if fast_preview else max_points
    eff_iters = min(ransac_iterations, 140) if fast_preview else ransac_iterations
    plot_cap = 2400 if fast_preview else 4000

    # 1. Evaluate current TF in base_footprint (floor should sit at z = 0).
    stride = max(1, len(optical_points) // plot_cap) if len(optical_points) > plot_cap else 1
    current_side_all: list[Point2D] = []
    floor_band: list[tuple[float, float]] = []
    for pt in optical_points[::stride]:
        x, y, z = pt
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
            continue
        if z < 0.45 or z > 2.2:
            continue
        bx, by, bz = transform_optical_to_base_link(pt, camera_xyz, camera_rpy_deg)
        z_fp = bz + base_height_m
        if abs(by) <= 0.60 and -0.25 <= z_fp <= 1.20:
            current_side_all.append((bx, z_fp))
        if abs(by) <= 0.60 and -0.15 <= z_fp <= 0.08 and 0.45 <= bx <= 2.2:
            floor_band.append((bx, z_fp))

    current_floor_count = len(floor_band)
    if current_floor_count >= 10:
        zs = [p[1] for p in floor_band]
        cur_mean_mm = (sum(zs) / len(zs)) * 1000.0
        cur_med_mm = _median(zs) * 1000.0
        near = [p[1] for p in floor_band if 0.6 <= p[0] <= 1.0]
        far = [p[1] for p in floor_band if 1.4 <= p[0] <= 2.0]
        cur_near_mm = (_median(near) * 1000.0) if len(near) >= 5 else None
        cur_far_mm = (_median(far) * 1000.0) if len(far) >= 5 else None
        current_pass = current_floor_count >= 25 and abs(cur_med_mm) <= FLOOR_MEAN_PASS_MM
    else:
        cur_mean_mm = None
        cur_med_mm = None
        cur_near_mm = None
        cur_far_mm = None
        current_pass = False

    # 2. Run RANSAC floor plane fit on lower optical half (same pipeline as calibration).
    # Avoid pre_stride loss on already-subsampled clouds (<= 12000 pts) before depth/region filtering.
    if len(optical_points) <= 12000:
        link_pts: list[Vector3] = []
        for x, y, z in optical_points:
            if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
                continue
            if z < min_depth_m or z > max_depth_m or y <= 0.0:
                continue
            link_pts.append(optical_to_camera_link((x, y, z)))
        if len(link_pts) > eff_max_points:
            pt_stride = max(1, len(link_pts) // eff_max_points)
            link_pts = link_pts[::pt_stride][:eff_max_points]
    else:
        link_pts = _filter_and_subsample_floor_points(
            optical_points,
            min_depth_m=min_depth_m,
            max_depth_m=max_depth_m,
            max_points=eff_max_points,
            lower_region_only=True,
        )
    g_norm = _vec_norm(gravity_body)
    up_body = (
        (-gravity_body[0] / g_norm, -gravity_body[1] / g_norm, -gravity_body[2] / g_norm)
        if g_norm >= 1.0
        else (0.0, 0.0, 1.0)
    )

    solved_roll: float | None = None
    solved_pitch: float | None = None
    solved_height_fp: float | None = None
    solved_cam_z: float | None = None
    inlier_ratio = 0.0
    inlier_count = 0
    rms_mm: float | None = None
    ready = False
    status_reason = "No floor plane detected — point camera at clear flat floor (0.6-2.0 m)"
    solved_side_all: list[Point2D] = []

    try:
        normal, d, ratio, rms, inlier_cnt = _ransac_floor_plane(
            link_pts,
            iterations=eff_iters,
            inlier_dist_m=inlier_dist_m,
            seed=seed,
        )
        # If clutter in the upper half of the lower region caused RANSAC to miss the floor,
        # run a fast ground-biased second pass on the lowest-Z half and score against all points.
        if ratio < min_inlier_ratio and len(link_pts) >= 40:
            low_pts = sorted(link_pts, key=lambda p: p[2])[: max(30, len(link_pts) // 2)]
            try:
                n2, d2, _, _, _ = _ransac_floor_plane(
                    low_pts,
                    iterations=max(60, eff_iters // 2),
                    inlier_dist_m=inlier_dist_m,
                    seed=seed + 1,
                )
                inliers2 = [
                    p
                    for p in link_pts
                    if abs(n2[0] * p[0] + n2[1] * p[1] + n2[2] * p[2] + d2) <= inlier_dist_m
                ]
                if len(inliers2) > inlier_cnt and len(inliers2) >= 6:
                    normal, d, rms = _fit_plane_tls(inliers2)
                    inlier_cnt = len(inliers2)
                    ratio = inlier_cnt / len(link_pts)
            except CalibrationMathError:
                pass
        inlier_ratio = ratio
        inlier_count = inlier_cnt
        rms_mm = rms * 1000.0
        cand_roll, cand_pitch = _roll_pitch_from_normal(normal, up_body)

        if ratio < min_inlier_ratio:
            status_reason = (
                f"Floor inliers {ratio * 100:.1f}% < {min_inlier_ratio * 100:.0f}% "
                "— clear clutter in front (0.6-2.0 m)"
            )
        elif rms >= max_rms_m:
            status_reason = f"Floor RMS {rms_mm:.1f} mm >= {max_rms_m * 1000:.0f} mm — keep vehicle still on flat floor"
        elif d <= 0.0:
            status_reason = "Invalid fitted floor height <= 0"
        else:
            ready = True
            status_reason = "READY — floor plane locked"

        # Expose solved estimates only when a true floor plane is locked (>= min_inlier_ratio),
        # preventing random clutter planes from jumping wildly in the live UI.
        if ratio >= min_inlier_ratio and d > 0.0:
            solved_roll = cand_roll
            solved_pitch = cand_pitch
            solved_height_fp = d
            solved_cam_z = d - base_height_m

        if ready and solved_roll is not None and solved_pitch is not None and solved_cam_z is not None:
            solved_xyz = (camera_xyz[0], camera_xyz[1], solved_cam_z)
            solved_rpy = (solved_roll, solved_pitch, camera_rpy_deg[2])
            for pt in optical_points[::stride]:
                x, y, z = pt
                if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
                    continue
                if z < 0.45 or z > 2.2:
                    continue
                bx, by, bz = transform_optical_to_base_link(pt, solved_xyz, solved_rpy)
                z_fp = bz + base_height_m
                if abs(by) <= 0.60 and -0.25 <= z_fp <= 1.20:
                    solved_side_all.append((bx, z_fp))
    except CalibrationMathError as exc:
        status_reason = str(exc)

    return FloorPreview(
        has_data=True,
        ready=ready,
        status_reason=status_reason,
        pitch_zone=_classify_pitch_zone(solved_pitch),
        point_count=len(link_pts),
        inlier_count=inlier_count,
        inlier_ratio=round(inlier_ratio, 4),
        rms_mm=round(rms_mm, 2) if rms_mm is not None else None,
        solved_roll_deg=round(solved_roll, 3) if solved_roll is not None else None,
        solved_pitch_deg=round(solved_pitch, 3) if solved_pitch is not None else None,
        solved_height_above_footprint_m=round(solved_height_fp, 4) if solved_height_fp is not None else None,
        solved_camera_z_m=round(solved_cam_z, 4) if solved_cam_z is not None else None,
        current_floor_count=current_floor_count,
        current_floor_mean_z_mm=round(cur_mean_mm, 1) if cur_mean_mm is not None else None,
        current_floor_median_z_mm=round(cur_med_mm, 1) if cur_med_mm is not None else None,
        current_near_z_mm=round(cur_near_mm, 1) if cur_near_mm is not None else None,
        current_far_z_mm=round(cur_far_mm, 1) if cur_far_mm is not None else None,
        current_pass=current_pass,
        side_points_current=_voxel_bin_2d(current_side_all, cell_m=0.02, max_count=260),
        side_points_solved=_voxel_bin_2d(solved_side_all, cell_m=0.02, max_count=260),
    )


class TemporalFloorFilter:
    """Rolling-median smoother with grace-window hysteresis for live FloorPreview metrics."""

    def __init__(
        self,
        window: int = 5,
        *,
        grace_frames: int = 3,
        ready_lock_frames: int = 1,
    ) -> None:
        self._window = max(1, window)
        self._grace_frames = max(1, grace_frames)
        self._ready_lock_frames = max(1, ready_lock_frames)
        self._roll: deque[float] = deque(maxlen=self._window)
        self._pitch: deque[float] = deque(maxlen=self._window)
        self._height_fp: deque[float] = deque(maxlen=self._window)
        self._cam_z: deque[float] = deque(maxlen=self._window)
        self._inlier: deque[float] = deque(maxlen=self._window)
        self._rms: deque[float] = deque(maxlen=self._window)
        self._cur_med_z: deque[float] = deque(maxlen=self._window)
        self._cur_near_z: deque[float] = deque(maxlen=self._window)
        self._cur_far_z: deque[float] = deque(maxlen=self._window)
        self._solved_miss = 0
        self._cur_miss = 0
        self._near_miss = 0
        self._far_miss = 0
        self._ready_streak = 0
        self._unready_streak = 0
        self._latched_ready = False
        self._last_ready_reason = ""
        self._last_side_points_solved: list[list[float]] = []
        self._last_cur_has_enough = False

    def reset(self) -> None:
        for buf in (
            self._roll,
            self._pitch,
            self._height_fp,
            self._cam_z,
            self._inlier,
            self._rms,
            self._cur_med_z,
            self._cur_near_z,
            self._cur_far_z,
        ):
            buf.clear()
        self._solved_miss = 0
        self._cur_miss = 0
        self._near_miss = 0
        self._far_miss = 0
        self._ready_streak = 0
        self._unready_streak = 0
        self._latched_ready = False
        self._last_ready_reason = ""
        self._last_side_points_solved = []
        self._last_cur_has_enough = False

    def _clear_solved_buffers(self) -> None:
        self._roll.clear()
        self._pitch.clear()
        self._height_fp.clear()
        self._cam_z.clear()
        self._rms.clear()
        self._last_side_points_solved = []
        self._latched_ready = False

    def update(self, raw: FloorPreview) -> FloorPreview:
        if not raw.has_data:
            self._solved_miss += 1
            self._cur_miss += 1
            self._near_miss += 1
            self._far_miss += 1
            self._ready_streak = 0
            self._unready_streak += 1
            if self._solved_miss >= self._grace_frames:
                self._clear_solved_buffers()
                self._inlier.clear()
            if self._cur_miss >= self._grace_frames:
                self._cur_med_z.clear()
                self._last_cur_has_enough = False
            if self._near_miss >= self._grace_frames:
                self._cur_near_z.clear()
            if self._far_miss >= self._grace_frames:
                self._cur_far_z.clear()
            return raw

        self._inlier.append(raw.inlier_ratio)
        if raw.solved_roll_deg is not None and raw.solved_pitch_deg is not None:
            self._solved_miss = 0
            self._roll.append(raw.solved_roll_deg)
            self._pitch.append(raw.solved_pitch_deg)
            if raw.solved_height_above_footprint_m is not None:
                self._height_fp.append(raw.solved_height_above_footprint_m)
            if raw.solved_camera_z_m is not None:
                self._cam_z.append(raw.solved_camera_z_m)
            if raw.rms_mm is not None:
                self._rms.append(raw.rms_mm)
        else:
            self._solved_miss += 1
            if self._solved_miss >= self._grace_frames:
                self._clear_solved_buffers()

        if raw.ready:
            self._ready_streak += 1
            self._unready_streak = 0
            self._last_ready_reason = raw.status_reason
            if raw.side_points_solved:
                self._last_side_points_solved = raw.side_points_solved
            if self._ready_streak >= self._ready_lock_frames:
                self._latched_ready = True
        else:
            self._ready_streak = 0
            self._unready_streak += 1
            if self._unready_streak >= self._grace_frames:
                self._latched_ready = False

        if raw.current_floor_median_z_mm is not None:
            self._cur_miss = 0
            self._cur_med_z.append(raw.current_floor_median_z_mm)
            self._last_cur_has_enough = raw.current_floor_count >= 25
        else:
            self._cur_miss += 1
            if self._cur_miss >= self._grace_frames:
                self._cur_med_z.clear()
                self._last_cur_has_enough = False

        if raw.current_near_z_mm is not None:
            self._near_miss = 0
            self._cur_near_z.append(raw.current_near_z_mm)
        else:
            self._near_miss += 1
            if self._near_miss >= self._grace_frames:
                self._cur_near_z.clear()

        if raw.current_far_z_mm is not None:
            self._far_miss = 0
            self._cur_far_z.append(raw.current_far_z_mm)
        else:
            self._far_miss += 1
            if self._far_miss >= self._grace_frames:
                self._cur_far_z.clear()

        sm_pitch = round(_median(self._pitch), 2) if self._pitch else None
        sm_roll = round(_median(self._roll), 2) if self._roll else None
        sm_h_fp = round(_median(self._height_fp), 4) if self._height_fp else None
        sm_cam_z = round(_median(self._cam_z), 4) if self._cam_z else None
        sm_inlier = round(_median(self._inlier), 4) if self._inlier else raw.inlier_ratio
        sm_rms = round(_median(self._rms), 1) if self._rms else raw.rms_mm
        sm_cur_med = round(_median(self._cur_med_z), 1) if self._cur_med_z else None
        sm_cur_near = round(_median(self._cur_near_z), 1) if self._cur_near_z else None
        sm_cur_far = round(_median(self._cur_far_z), 1) if self._cur_far_z else None

        eff_ready = bool(self._latched_ready and sm_pitch is not None)
        eff_reason = (
            self._last_ready_reason
            if (eff_ready and not raw.ready and self._last_ready_reason)
            else raw.status_reason
        )
        eff_side_solved = (
            raw.side_points_solved
            if raw.ready
            else (self._last_side_points_solved if eff_ready else [])
        )
        cur_has_enough = (
            raw.current_floor_count >= 25
            if raw.current_floor_median_z_mm is not None
            else (self._last_cur_has_enough and self._cur_miss < self._grace_frames)
        )

        return FloorPreview(
            has_data=raw.has_data,
            ready=eff_ready,
            status_reason=eff_reason,
            pitch_zone=_classify_pitch_zone(sm_pitch),
            point_count=raw.point_count,
            inlier_count=raw.inlier_count,
            inlier_ratio=sm_inlier,
            rms_mm=sm_rms,
            solved_roll_deg=sm_roll,
            solved_pitch_deg=sm_pitch,
            solved_height_above_footprint_m=sm_h_fp,
            solved_camera_z_m=sm_cam_z,
            current_floor_count=raw.current_floor_count,
            current_floor_mean_z_mm=raw.current_floor_mean_z_mm,
            current_floor_median_z_mm=sm_cur_med,
            current_near_z_mm=sm_cur_near,
            current_far_z_mm=sm_cur_far,
            current_pass=bool(
                sm_cur_med is not None
                and abs(sm_cur_med) <= FLOOR_MEAN_PASS_MM
                and cur_has_enough
            ),
            side_points_current=raw.side_points_current,
            side_points_solved=eff_side_solved,
        )


@dataclass(frozen=True)
class AlignmentPreview:
    """Live 2D LiDAR vs RGB-D alignment, footprint clearances, and yaw calibration preview."""

    has_lidar: bool
    has_camera: bool
    lidar_front_x_m: float | None
    cam_front_x_m: float | None
    delta_x_mm: float | None
    front_pass: bool
    lidar_target_xy: list[float] | None
    cam_target_xy: list[float] | None
    delta_y_mm: float | None
    lateral_pass: bool
    footprint_clearance_mm: dict[str, float | None]
    yaw_ready: bool
    yaw_reason: str
    solved_yaw_deg: float | None
    yaw_before_residual_deg: float | None
    yaw_after_residual_deg: float | None
    yaw_confidence: float | None
    slice_point_count: int
    lidar_xy: list[list[float]]
    cam_slice_xy: list[list[float]]
    cam_slice_solved_xy: list[list[float]]
    footprint_xy: list[list[float]]

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def _nearest_spatial_cluster(
    pts: Sequence[Point2D],
    *,
    min_x: float,
    max_x: float,
    half_y: float,
    depth_band: float,
    cluster_radius_m: float = 0.12,
    max_lateral_span_m: float = 0.30,
) -> list[Point2D]:
    """Finds the closest-in-X spatial cluster of >=2 proximate points, rejecting isolated speckles."""
    cand = sorted((x, y) for x, y in pts if min_x <= x <= max_x and abs(y) <= half_y)
    n = len(cand)
    if n < 2:
        return []
    anchor: Point2D | None = None
    for i in range(n):
        px, py = cand[i]
        has_neighbor = False
        for j in range(i - 1, -1, -1):
            if px - cand[j][0] > cluster_radius_m:
                break
            if math.hypot(px - cand[j][0], py - cand[j][1]) <= cluster_radius_m:
                has_neighbor = True
                break
        if not has_neighbor:
            for j in range(i + 1, n):
                if cand[j][0] - px > cluster_radius_m:
                    break
                if math.hypot(cand[j][0] - px, cand[j][1] - py) <= cluster_radius_m:
                    has_neighbor = True
                    break
        if has_neighbor:
            anchor = (px, py)
            break
    if anchor is None:
        return []
    ax, ay = anchor
    return [
        p
        for p in cand
        if ax - 0.02 <= p[0] <= ax + depth_band and abs(p[1] - ay) <= max_lateral_span_m
    ]


def _nearest_front_x(
    pts: Sequence[Point2D],
    *,
    half_y: float = 0.15,
    min_x: float = 0.35,
    max_x: float = 2.5,
) -> float | None:
    cluster = _nearest_spatial_cluster(
        pts,
        min_x=min_x,
        max_x=max_x,
        half_y=half_y,
        depth_band=0.10,
        cluster_radius_m=0.12,
        max_lateral_span_m=half_y * 2.0,
    )
    if len(cluster) < 2:
        return None
    return _median([p[0] for p in cluster])


def _nearest_foreground_centroid(
    pts: Sequence[Point2D],
    *,
    min_x: float = 0.45,
    max_x: float = 2.2,
    half_y: float = 0.45,
    depth_band: float = 0.12,
) -> tuple[float, float] | None:
    cluster = _nearest_spatial_cluster(
        pts,
        min_x=min_x,
        max_x=max_x,
        half_y=half_y,
        depth_band=depth_band,
        cluster_radius_m=0.12,
        max_lateral_span_m=0.30,
    )
    if len(cluster) < 2:
        return None
    return (_median([p[0] for p in cluster]), _median([p[1] for p in cluster]))


def _robust_axis_edge(
    pts_side: list[Point2D],
    *,
    axis: int,
    find_min: bool,
    cluster_radius_m: float = 0.06,
    band_m: float = 0.05,
) -> float | None:
    """Returns the median of the nearest >=2-point spatial cluster along `axis`."""
    if len(pts_side) < 2:
        return None
    ordered = sorted(pts_side, key=lambda p: p[axis], reverse=not find_min)
    n = len(ordered)
    anchor_val: float | None = None
    for i in range(n):
        p0 = ordered[i]
        has_neighbor = False
        for j in range(i - 1, -1, -1):
            if abs(p0[axis] - ordered[j][axis]) > cluster_radius_m:
                break
            if math.hypot(p0[0] - ordered[j][0], p0[1] - ordered[j][1]) <= cluster_radius_m:
                has_neighbor = True
                break
        if not has_neighbor:
            for j in range(i + 1, n):
                if abs(ordered[j][axis] - p0[axis]) > cluster_radius_m:
                    break
                if math.hypot(ordered[j][0] - p0[0], ordered[j][1] - p0[1]) <= cluster_radius_m:
                    has_neighbor = True
                    break
        if has_neighbor:
            anchor_val = p0[axis]
            break
    if anchor_val is None:
        return None
    band = [p[axis] for p in ordered if abs(p[axis] - anchor_val) <= band_m]
    return _median(band) if band else anchor_val


def _compute_footprint_clearances_mm(
    lidar_pts: Sequence[Point2D],
    footprint_polygon: Sequence[Point2D],
) -> dict[str, float | None]:
    if not lidar_pts or not footprint_polygon:
        return {"front": None, "rear": None, "left": None, "right": None}
    xs_poly = [p[0] for p in footprint_polygon]
    ys_poly = [p[1] for p in footprint_polygon]
    x_min, x_max = min(xs_poly), max(xs_poly)
    y_min, y_max = min(ys_poly), max(ys_poly)

    front_pts = [(x, y) for x, y in lidar_pts if x > 0.0 and y_min <= y <= y_max]
    rear_pts = [(x, y) for x, y in lidar_pts if x < 0.0 and y_min <= y <= y_max]
    left_pts = [(x, y) for x, y in lidar_pts if y > 0.0 and x_min <= x <= x_max]
    right_pts = [(x, y) for x, y in lidar_pts if y < 0.0 and x_min <= x <= x_max]

    front_x = _robust_axis_edge(front_pts, axis=0, find_min=True)
    rear_x = _robust_axis_edge(rear_pts, axis=0, find_min=False)
    left_y = _robust_axis_edge(left_pts, axis=1, find_min=True)
    right_y = _robust_axis_edge(right_pts, axis=1, find_min=False)

    return {
        "front": round((front_x - x_max) * 1000.0, 1) if front_x is not None else None,
        "rear": round((x_min - rear_x) * 1000.0, 1) if rear_x is not None else None,
        "left": round((left_y - y_max) * 1000.0, 1) if left_y is not None else None,
        "right": round((y_min - right_y) * 1000.0, 1) if right_y is not None else None,
    }


def _fast_yaw_preview(
    lidar_pts: Sequence[Point2D],
    leveled_slice_2d: Sequence[Point2D],
    camera_xy_m: Point2D,
    *,
    search_deg: float = 20.0,
    center_deg: float = 0.0,
) -> tuple[float, float]:
    """Fast coarse-to-fine 1D yaw preview (~10 ms in pure Python) using tie centroids."""
    pts = leveled_slice_2d
    if len(pts) > 280:
        stride = max(1, len(pts) // 280)
        pts = pts[::stride][:280]

    coarse_res = 0.06
    coarse_cells = _build_occupancy_lookup(lidar_pts, resolution_m=coarse_res)
    inv_c = 1.0 / coarse_res
    best_cands: list[float] = [center_deg]
    best_score = -1.0
    n_pts = len(pts)
    n_steps = int(round(2.0 * search_deg))
    for k in range(n_steps + 1):
        cand_deg = center_deg - search_deg + k * 1.0
        rad = math.radians(cand_deg)
        c, s = math.cos(rad), math.sin(rad)
        hits = 0
        for px, py in pts:
            bx = c * px - s * py + camera_xy_m[0]
            by = s * px + c * py + camera_xy_m[1]
            if (int(math.floor(bx * inv_c)), int(math.floor(by * inv_c))) in coarse_cells:
                hits += 1
        score = hits / n_pts
        if score > best_score + 1e-9:
            best_score = score
            best_cands = [cand_deg]
        elif abs(score - best_score) <= 1e-9:
            best_cands.append(cand_deg)
    best_yaw = sum(best_cands) / len(best_cands)

    fine_res = 0.04
    fine_cells = _build_occupancy_lookup(lidar_pts, resolution_m=fine_res)
    inv_f = 1.0 / fine_res
    fine_cands: list[float] = [best_yaw]
    fine_score = -1.0
    for k in range(-15, 16):
        cand_deg = best_yaw + k * 0.2
        rad = math.radians(cand_deg)
        c, s = math.cos(rad), math.sin(rad)
        hits = 0
        for px, py in pts:
            bx = c * px - s * py + camera_xy_m[0]
            by = s * px + c * py + camera_xy_m[1]
            if (int(math.floor(bx * inv_f)), int(math.floor(by * inv_f))) in fine_cells:
                hits += 1
        score = hits / n_pts
        if score > fine_score + 1e-9:
            fine_score = score
            fine_cands = [cand_deg]
        elif abs(score - fine_score) <= 1e-9:
            fine_cands.append(cand_deg)
    return _wrap_deg(sum(fine_cands) / len(fine_cands)), fine_score


def analyze_lidar_camera_alignment(
    scan: LaserScan2D | None,
    optical_points: Sequence[Vector3],
    *,
    lidar_xyz: Vector3,
    lidar_rpy_deg: Vector3,
    camera_xyz: Vector3,
    camera_rpy_deg: Vector3,
    footprint_polygon: Sequence[Point2D],
    slice_half_height_m: float = DEFAULT_RGBD_SLICE_HALF_HEIGHT_M,
    run_yaw_solver: bool = True,
    fast_preview: bool = False,
) -> AlignmentPreview:
    """Evaluates live 2D LiDAR vs RGB-D alignment, footprint edges, and yaw calibration."""
    has_lidar = scan is not None and len(scan.ranges) > 0
    has_camera = len(optical_points) > 0
    fp_list = [[round(p[0], 4), round(p[1], 4)] for p in footprint_polygon]

    lidar_pts = (
        transform_lidar_to_base_link(scan, lidar_xyz, lidar_rpy_deg, max_points=540)
        if scan is not None
        else []
    )
    clearances = _compute_footprint_clearances_mm(lidar_pts, footprint_polygon)

    # Extract RGB-D horizontal slice around LiDAR height in current base_link and zero-yaw camera frame.
    cam_slice_pts: list[Point2D] = []
    leveled_slice_pts: list[Point2D] = []
    if has_camera:
        cap = 3200 if fast_preview else 4000
        stride = max(1, len(optical_points) // cap) if len(optical_points) > cap else 1
        c_y = math.cos(math.radians(camera_rpy_deg[2]))
        s_y = math.sin(math.radians(camera_rpy_deg[2]))
        for pt in optical_points[::stride]:
            x, y, z = pt
            if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
                continue
            if z < 0.35 or z > 3.5:
                continue
            link_pt = optical_to_camera_link(pt)
            leveled = _rotate_rpy_deg(link_pt, camera_rpy_deg[0], camera_rpy_deg[1], 0.0)
            bz = leveled[2] + camera_xyz[2]
            if abs(bz - lidar_xyz[2]) <= slice_half_height_m:
                bx = c_y * leveled[0] - s_y * leveled[1] + camera_xyz[0]
                by = s_y * leveled[0] + c_y * leveled[1] + camera_xyz[1]
                if 0.30 <= bx <= 3.5:
                    cam_slice_pts.append((bx, by))
                    leveled_slice_pts.append((leveled[0], leveled[1]))

    lidar_front_x = _nearest_front_x(lidar_pts)
    cam_front_x = _nearest_front_x(cam_slice_pts)
    delta_x_mm: float | None = None
    front_pass = False
    if lidar_front_x is not None and cam_front_x is not None:
        delta_x_mm = (cam_front_x - lidar_front_x) * 1000.0
        front_pass = abs(delta_x_mm) <= FRONT_DELTA_X_PASS_MM

    lidar_target = _nearest_foreground_centroid(lidar_pts)
    cam_target = _nearest_foreground_centroid(cam_slice_pts)
    delta_y_mm: float | None = None
    lateral_pass = False
    if lidar_target is not None and cam_target is not None:
        delta_y_mm = (cam_target[1] - lidar_target[1]) * 1000.0
        lateral_pass = abs(delta_y_mm) <= LATERAL_DELTA_Y_PASS_MM

    yaw_ready = False
    yaw_reason = "Waiting for both LiDAR scan and RGB-D cloud..."
    solved_yaw: float | None = None
    before_resid: float | None = None
    after_resid: float | None = None
    yaw_conf: float | None = None
    cam_slice_solved: list[Point2D] = []

    if has_lidar and has_camera and run_yaw_solver and scan is not None:
        if fast_preview:
            if len(leveled_slice_pts) < 15:
                yaw_reason = (
                    f"Only {len(leveled_slice_pts)} RGB-D points at LiDAR height "
                    "— face vertical walls/objects at 0.6-2.0 m"
                )
            else:
                solved_yaw, yaw_conf = _fast_yaw_preview(
                    lidar_pts,
                    leveled_slice_pts,
                    (camera_xyz[0], camera_xyz[1]),
                    center_deg=camera_rpy_deg[2],
                )
                if yaw_conf >= DEFAULT_RGBD_YAW_MIN_CONFIDENCE and len(leveled_slice_pts) >= 20:
                    yaw_ready = True
                    yaw_reason = f"READY — overlap confidence {yaw_conf * 100:.0f}%"
                else:
                    yaw_reason = (
                        f"Low overlap confidence ({yaw_conf * 100:.0f}% < "
                        f"{DEFAULT_RGBD_YAW_MIN_CONFIDENCE * 100:.0f}%) — face walls/corners at 0.8-2.0 m"
                    )
        else:
            try:
                res = solve_rgbd_yaw(
                    optical_points,
                    scan,
                    camera_roll_deg=camera_rpy_deg[0],
                    camera_pitch_deg=camera_rpy_deg[1],
                    camera_z_m=camera_xyz[2],
                    camera_xy_m=(camera_xyz[0], camera_xyz[1]),
                    lidar_xyz_m=lidar_xyz,
                    lidar_rpy_deg=lidar_rpy_deg,
                    slice_half_height_m=slice_half_height_m,
                    min_confidence=0.05,
                )
                solved_yaw = res.yaw_deg
                before_resid = res.before_residual_deg
                after_resid = res.after_residual_deg
                yaw_conf = res.confidence
                if res.confidence >= DEFAULT_RGBD_YAW_MIN_CONFIDENCE and res.slice_point_count >= 20:
                    yaw_ready = True
                    yaw_reason = f"READY — overlap confidence {res.confidence * 100:.0f}%"
                else:
                    yaw_reason = (
                        f"Low overlap confidence ({res.confidence * 100:.0f}% < "
                        f"{DEFAULT_RGBD_YAW_MIN_CONFIDENCE * 100:.0f}%) — face vertical walls/corners at 0.8-2.0 m"
                    )
            except CalibrationMathError as exc:
                yaw_reason = str(exc)

        if solved_yaw is not None and leveled_slice_pts:
            cs = math.cos(math.radians(solved_yaw))
            ss = math.sin(math.radians(solved_yaw))
            for lx, ly in leveled_slice_pts:
                cam_slice_solved.append((cs * lx - ss * ly + camera_xyz[0], ss * lx + cs * ly + camera_xyz[1]))
    elif has_lidar and not has_camera:
        yaw_reason = "Waiting for RGB-D depth cloud..."
    elif has_camera and not has_lidar:
        yaw_reason = "Waiting for 2D LiDAR scan..."

    return AlignmentPreview(
        has_lidar=has_lidar,
        has_camera=has_camera,
        lidar_front_x_m=round(lidar_front_x, 4) if lidar_front_x is not None else None,
        cam_front_x_m=round(cam_front_x, 4) if cam_front_x is not None else None,
        delta_x_mm=round(delta_x_mm, 1) if delta_x_mm is not None else None,
        front_pass=front_pass,
        lidar_target_xy=[round(lidar_target[0], 4), round(lidar_target[1], 4)] if lidar_target else None,
        cam_target_xy=[round(cam_target[0], 4), round(cam_target[1], 4)] if cam_target else None,
        delta_y_mm=round(delta_y_mm, 1) if delta_y_mm is not None else None,
        lateral_pass=lateral_pass,
        footprint_clearance_mm=clearances,
        yaw_ready=yaw_ready,
        yaw_reason=yaw_reason,
        solved_yaw_deg=round(solved_yaw, 2) if solved_yaw is not None else None,
        yaw_before_residual_deg=round(before_resid, 2) if before_resid is not None else None,
        yaw_after_residual_deg=round(after_resid, 2) if after_resid is not None else None,
        yaw_confidence=round(yaw_conf, 3) if yaw_conf is not None else None,
        slice_point_count=len(cam_slice_pts),
        lidar_xy=_downsample_pairs(lidar_pts, 360),
        cam_slice_xy=_voxel_bin_2d(cam_slice_pts, cell_m=0.02, max_count=240),
        cam_slice_solved_xy=_voxel_bin_2d(cam_slice_solved, cell_m=0.02, max_count=240),
        footprint_xy=fp_list,
    )


class TemporalAlignFilter:
    """Rolling-median smoother with grace-window hysteresis for live AlignmentPreview metrics."""

    def __init__(
        self,
        window: int = 5,
        *,
        grace_frames: int = 3,
        yaw_lock_frames: int = 1,
    ) -> None:
        self._window = max(1, window)
        self._grace_frames = max(1, grace_frames)
        self._yaw_lock_frames = max(1, yaw_lock_frames)
        self._lidar_x: deque[float] = deque(maxlen=self._window)
        self._cam_x: deque[float] = deque(maxlen=self._window)
        self._dx: deque[float] = deque(maxlen=self._window)
        self._dy: deque[float] = deque(maxlen=self._window)
        self._lidar_tx: deque[float] = deque(maxlen=self._window)
        self._lidar_ty: deque[float] = deque(maxlen=self._window)
        self._cam_tx: deque[float] = deque(maxlen=self._window)
        self._cam_ty: deque[float] = deque(maxlen=self._window)
        self._yaw: deque[float] = deque(maxlen=self._window)
        self._conf: deque[float] = deque(maxlen=self._window)
        self._fp: dict[str, deque[float]] = {
            k: deque(maxlen=self._window) for k in ("front", "rear", "left", "right")
        }
        self._miss: dict[str, int] = {
            "lidar_x": 0,
            "cam_x": 0,
            "dx": 0,
            "dy": 0,
            "lidar_t": 0,
            "cam_t": 0,
            "yaw": 0,
            "conf": 0,
            "front": 0,
            "rear": 0,
            "left": 0,
            "right": 0,
        }
        self._yaw_ready_streak = 0
        self._yaw_unready_streak = 0
        self._latched_yaw_ready = False
        self._last_yaw_ready_reason = ""

    def reset(self) -> None:
        for buf in (
            self._lidar_x,
            self._cam_x,
            self._dx,
            self._dy,
            self._lidar_tx,
            self._lidar_ty,
            self._cam_tx,
            self._cam_ty,
            self._yaw,
            self._conf,
        ):
            buf.clear()
        for buf in self._fp.values():
            buf.clear()
        for k in self._miss:
            self._miss[k] = 0
        self._yaw_ready_streak = 0
        self._yaw_unready_streak = 0
        self._latched_yaw_ready = False
        self._last_yaw_ready_reason = ""

    def _update_scalar(self, buf: deque[float], key: str, val: float | None) -> None:
        if val is not None:
            self._miss[key] = 0
            buf.append(val)
        else:
            self._miss[key] += 1
            if self._miss[key] >= self._grace_frames:
                buf.clear()

    def update(self, raw: AlignmentPreview) -> AlignmentPreview:
        self._update_scalar(self._lidar_x, "lidar_x", raw.lidar_front_x_m)
        self._update_scalar(self._cam_x, "cam_x", raw.cam_front_x_m)
        self._update_scalar(self._dx, "dx", raw.delta_x_mm)
        self._update_scalar(self._dy, "dy", raw.delta_y_mm)
        self._update_scalar(self._conf, "conf", raw.yaw_confidence)

        if raw.lidar_target_xy is not None and len(raw.lidar_target_xy) >= 2:
            self._miss["lidar_t"] = 0
            self._lidar_tx.append(raw.lidar_target_xy[0])
            self._lidar_ty.append(raw.lidar_target_xy[1])
        else:
            self._miss["lidar_t"] += 1
            if self._miss["lidar_t"] >= self._grace_frames:
                self._lidar_tx.clear()
                self._lidar_ty.clear()

        if raw.cam_target_xy is not None and len(raw.cam_target_xy) >= 2:
            self._miss["cam_t"] = 0
            self._cam_tx.append(raw.cam_target_xy[0])
            self._cam_ty.append(raw.cam_target_xy[1])
        else:
            self._miss["cam_t"] += 1
            if self._miss["cam_t"] >= self._grace_frames:
                self._cam_tx.clear()
                self._cam_ty.clear()

        # Only push solved_yaw_deg when yaw_ready (or confidence meets threshold) so low-confidence
        # garbage frames never poison the rolling median.
        yaw_valid = (
            raw.solved_yaw_deg is not None
            and (
                raw.yaw_ready
                or (raw.yaw_confidence is not None and raw.yaw_confidence >= DEFAULT_RGBD_YAW_MIN_CONFIDENCE)
            )
        )
        if yaw_valid and raw.solved_yaw_deg is not None:
            self._miss["yaw"] = 0
            self._yaw.append(raw.solved_yaw_deg)
        else:
            self._miss["yaw"] += 1
            if self._miss["yaw"] >= self._grace_frames:
                self._yaw.clear()

        if raw.yaw_ready:
            self._yaw_ready_streak += 1
            self._yaw_unready_streak = 0
            self._last_yaw_ready_reason = raw.yaw_reason
            if self._yaw_ready_streak >= self._yaw_lock_frames:
                self._latched_yaw_ready = True
        else:
            self._yaw_ready_streak = 0
            self._yaw_unready_streak += 1
            if self._yaw_unready_streak >= self._grace_frames:
                self._latched_yaw_ready = False

        for k, buf in self._fp.items():
            self._update_scalar(buf, k, raw.footprint_clearance_mm.get(k))

        sm_lidar_x = round(_median(self._lidar_x), 4) if self._lidar_x else None
        sm_cam_x = round(_median(self._cam_x), 4) if self._cam_x else None
        sm_dx = round(_median(self._dx), 1) if self._dx else None
        sm_dy = round(_median(self._dy), 1) if self._dy else None
        sm_lidar_target = (
            [round(_median(self._lidar_tx), 4), round(_median(self._lidar_ty), 4)]
            if self._lidar_tx and self._lidar_ty
            else None
        )
        sm_cam_target = (
            [round(_median(self._cam_tx), 4), round(_median(self._cam_ty), 4)]
            if self._cam_tx and self._cam_ty
            else None
        )
        sm_yaw = round(_median(self._yaw), 2) if self._yaw else None
        sm_conf = round(_median(self._conf), 3) if self._conf else None
        sm_fp = {
            k: (round(_median(buf), 1) if buf else None)
            for k, buf in self._fp.items()
        }
        eff_yaw_ready = bool(self._latched_yaw_ready and sm_yaw is not None)
        eff_yaw_reason = (
            self._last_yaw_ready_reason
            if (eff_yaw_ready and not raw.yaw_ready and self._last_yaw_ready_reason)
            else raw.yaw_reason
        )

        return AlignmentPreview(
            has_lidar=raw.has_lidar,
            has_camera=raw.has_camera,
            lidar_front_x_m=sm_lidar_x,
            cam_front_x_m=sm_cam_x,
            delta_x_mm=sm_dx,
            front_pass=bool(sm_dx is not None and abs(sm_dx) <= FRONT_DELTA_X_PASS_MM),
            lidar_target_xy=sm_lidar_target,
            cam_target_xy=sm_cam_target,
            delta_y_mm=sm_dy,
            lateral_pass=bool(sm_dy is not None and abs(sm_dy) <= LATERAL_DELTA_Y_PASS_MM),
            footprint_clearance_mm=sm_fp,
            yaw_ready=eff_yaw_ready,
            yaw_reason=eff_yaw_reason,
            solved_yaw_deg=sm_yaw,
            yaw_before_residual_deg=raw.yaw_before_residual_deg,
            yaw_after_residual_deg=raw.yaw_after_residual_deg,
            yaw_confidence=sm_conf,
            slice_point_count=raw.slice_point_count,
            lidar_xy=raw.lidar_xy,
            cam_slice_xy=raw.cam_slice_xy,
            cam_slice_solved_xy=raw.cam_slice_solved_xy,
            footprint_xy=raw.footprint_xy,
        )


class MotionTracker:
    """Tracks cumulative odometry distance, unwrapped yaw, and IMU dynamic drift."""

    def __init__(self) -> None:
        self._has_odom = False
        self._has_imu = False
        self._cur_x = 0.0
        self._cur_y = 0.0
        self._cur_yaw_rad = 0.0
        self._ref_x = 0.0
        self._ref_y = 0.0
        self._ref_yaw_rad = 0.0
        self._last_odom_x = 0.0
        self._last_odom_y = 0.0
        self._last_odom_yaw_rad = 0.0
        self._path_len_m = 0.0
        self._unwrapped_yaw_rad = 0.0

        self._imu_roll_deg = 0.0
        self._imu_pitch_deg = 0.0
        self._imu_ref_roll_deg = 0.0
        self._imu_ref_pitch_deg = 0.0
        self._max_abs_roll_drift_deg = 0.0
        self._max_abs_pitch_drift_deg = 0.0
        self._accel_x = 0.0
        self._gyro_z = 0.0
        self._max_abs_accel_x = 0.0

    def update_odom(self, x: float, y: float, yaw_rad: float) -> None:
        if not self._has_odom:
            self._has_odom = True
            self._cur_x = self._ref_x = self._last_odom_x = x
            self._cur_y = self._ref_y = self._last_odom_y = y
            self._cur_yaw_rad = self._ref_yaw_rad = self._last_odom_yaw_rad = yaw_rad
            self._path_len_m = 0.0
            self._unwrapped_yaw_rad = 0.0
            return

        step_dist = math.hypot(x - self._last_odom_x, y - self._last_odom_y)
        self._path_len_m += step_dist
        dyaw = _wrap_rad(yaw_rad - self._last_odom_yaw_rad)
        self._unwrapped_yaw_rad += dyaw
        self._cur_x = self._last_odom_x = x
        self._cur_y = self._last_odom_y = y
        self._cur_yaw_rad = self._last_odom_yaw_rad = yaw_rad

    def update_imu(self, roll_deg: float, pitch_deg: float, accel_x: float, gyro_z: float) -> None:
        if not self._has_imu:
            self._has_imu = True
            self._imu_ref_roll_deg = roll_deg
            self._imu_ref_pitch_deg = pitch_deg
        self._imu_roll_deg = roll_deg
        self._imu_pitch_deg = pitch_deg
        self._accel_x = accel_x
        self._gyro_z = gyro_z
        self._max_abs_roll_drift_deg = max(self._max_abs_roll_drift_deg, abs(roll_deg - self._imu_ref_roll_deg))
        self._max_abs_pitch_drift_deg = max(self._max_abs_pitch_drift_deg, abs(pitch_deg - self._imu_ref_pitch_deg))
        self._max_abs_accel_x = max(self._max_abs_accel_x, abs(accel_x))

    def reset_zero(self) -> None:
        """Sets the current odometry pose and IMU attitude as the zero reference."""
        self._ref_x = self._cur_x
        self._ref_y = self._cur_y
        self._ref_yaw_rad = self._cur_yaw_rad
        self._path_len_m = 0.0
        self._unwrapped_yaw_rad = 0.0
        self._imu_ref_roll_deg = self._imu_roll_deg
        self._imu_ref_pitch_deg = self._imu_pitch_deg
        self._max_abs_roll_drift_deg = 0.0
        self._max_abs_pitch_drift_deg = 0.0
        self._max_abs_accel_x = 0.0

    def snapshot(self) -> dict[str, Any]:
        dx = self._cur_x - self._ref_x
        dy = self._cur_y - self._ref_y
        c = math.cos(self._ref_yaw_rad)
        s = math.sin(self._ref_yaw_rad)
        forward_m = c * dx + s * dy
        lateral_m = -s * dx + c * dy
        straight_m = math.hypot(dx, dy)
        yaw_deg = math.degrees(self._unwrapped_yaw_rad)
        return {
            "has_odom": self._has_odom,
            "has_imu": self._has_imu,
            "straight_dist_m": round(straight_m, 4),
            "forward_dist_m": round(forward_m, 4),
            "lateral_drift_m": round(lateral_m, 4),
            "path_len_m": round(self._path_len_m, 4),
            "unwrapped_yaw_deg": round(yaw_deg, 2),
            "turns": round(yaw_deg / 360.0, 3),
            "imu_roll_deg": round(self._imu_roll_deg, 2),
            "imu_pitch_deg": round(self._imu_pitch_deg, 2),
            "imu_roll_drift_deg": round(self._imu_roll_deg - self._imu_ref_roll_deg, 2),
            "imu_pitch_drift_deg": round(self._imu_pitch_deg - self._imu_ref_pitch_deg, 2),
            "max_abs_roll_drift_deg": round(self._max_abs_roll_drift_deg, 2),
            "max_abs_pitch_drift_deg": round(self._max_abs_pitch_drift_deg, 2),
            "accel_x_mps2": round(self._accel_x, 3),
            "max_abs_accel_x_mps2": round(self._max_abs_accel_x, 3),
            "gyro_z_radps": round(self._gyro_z, 3),
            "imu_spin_tilt_pass": (
                self._max_abs_pitch_drift_deg <= IMU_SPIN_TILT_PASS_DEG
                and self._max_abs_roll_drift_deg <= IMU_SPIN_TILT_PASS_DEG
            ),
        }

    def evaluate_straight_line(self, measured_dist_m: float, current_wheel_radius_m: float) -> dict[str, Any]:
        """Evaluates wheel odometry scale error and recommends an updated WHL_RADIUS."""
        if measured_dist_m <= 0.0 or current_wheel_radius_m <= 0.0:
            raise ValueError("measured_dist_m and current_wheel_radius_m must be positive")
        snap = self.snapshot()
        odom_dist = snap["straight_dist_m"]
        if odom_dist < 0.05:
            raise ValueError("Odometry distance < 0.05 m; drive straight before evaluating")
        error_m = odom_dist - measured_dist_m
        error_pct = (error_m / measured_dist_m) * 100.0
        suggested_radius = current_wheel_radius_m * (measured_dist_m / odom_dist)
        return {
            "measured_dist_m": round(measured_dist_m, 4),
            "odom_dist_m": round(odom_dist, 4),
            "error_mm": round(error_m * 1000.0, 1),
            "error_pct": round(error_pct, 2),
            "pass": abs(error_pct) <= ODOM_LINE_PASS_PCT,
            "current_wheel_radius_m": round(current_wheel_radius_m, 5),
            "suggested_wheel_radius_m": round(suggested_radius, 5),
        }


class LidarSpinCalibrator:
    """Interactive 3-stage live state machine for 2D LiDAR roll/yaw calibration."""

    def __init__(self) -> None:
        self._stage = "idle"
        self._spin_scan_0: LaserScan2D | None = None
        self._spin_scan_1: LaserScan2D | None = None
        self._fwd_scan_1: LaserScan2D | None = None
        self._gyro_delta_rad = 0.0
        self._last_gyro_t: float | None = None
        self._last_gyro_z = 0.0
        self._result: LidarOrientationResult | None = None
        self._error: str | None = None

    def reset(self) -> None:
        self._stage = "idle"
        self._spin_scan_0 = None
        self._spin_scan_1 = None
        self._fwd_scan_1 = None
        self._gyro_delta_rad = 0.0
        self._last_gyro_t = None
        self._last_gyro_z = 0.0
        self._result = None
        self._error = None

    def feed_gyro(self, timestamp_s: float, gyro_z_radps: float) -> None:
        if self._stage != "spinning":
            return
        if self._last_gyro_t is not None:
            dt = timestamp_s - self._last_gyro_t
            if 0.0 < dt < 0.5:
                self._gyro_delta_rad += 0.5 * (gyro_z_radps + self._last_gyro_z) * dt
        self._last_gyro_t = timestamp_s
        self._last_gyro_z = gyro_z_radps

    def start_spin(self, scan: LaserScan2D) -> dict[str, Any]:
        self.reset()
        self._spin_scan_0 = scan
        self._stage = "spinning"
        return self.status()

    def finish_spin(self, scan: LaserScan2D) -> dict[str, Any]:
        if self._stage != "spinning" or self._spin_scan_0 is None:
            raise ValueError("Call start_spin first")
        if abs(math.degrees(self._gyro_delta_rad)) < DEFAULT_LIDAR_MIN_GYRO_DELTA_DEG:
            self._error = (
                f"Rotation too small ({math.degrees(self._gyro_delta_rad):.1f} deg); "
                f"rotate at least {DEFAULT_LIDAR_MIN_GYRO_DELTA_DEG:.0f} deg (recommended 20-30 deg)"
            )
            return self.status()
        self._spin_scan_1 = scan
        self._error = None
        self._stage = "driving_forward"
        return self.status()

    def finish_forward(self, scan: LaserScan2D) -> dict[str, Any]:
        if self._stage != "driving_forward" or self._spin_scan_0 is None or self._spin_scan_1 is None:
            raise ValueError("Complete spin stage first")
        self._fwd_scan_1 = scan
        try:
            self._result = solve_lidar_orientation(
                self._spin_scan_0,
                self._spin_scan_1,
                self._gyro_delta_rad,
                self._spin_scan_1,
                self._fwd_scan_1,
                min_gyro_delta_deg=DEFAULT_LIDAR_MIN_GYRO_DELTA_DEG,
                min_translation_m=DEFAULT_LIDAR_MIN_TRANSLATION_M,
                min_confidence=DEFAULT_LIDAR_MIN_CONFIDENCE,
            )
            self._error = None
            self._stage = "ready"
        except CalibrationMathError as exc:
            self._result = None
            self._error = str(exc)
        return self.status()

    @property
    def result(self) -> LidarOrientationResult | None:
        return self._result

    def status(self) -> dict[str, Any]:
        res_dict: dict[str, Any] | None = None
        if self._result is not None:
            res_dict = {
                "roll_deg": round(self._result.roll_deg, 3),
                "yaw_deg": round(self._result.yaw_deg, 3),
                "inverted": self._result.inverted,
                "delta_psi_imu_deg": round(self._result.delta_psi_imu_deg, 2),
                "delta_psi_scan_deg": round(self._result.delta_psi_scan_deg, 2),
                "confidence": round(self._result.confidence, 3),
            }
        return {
            "stage": self._stage,
            "integrated_yaw_deg": round(math.degrees(self._gyro_delta_rad), 2),
            "spin_ready": abs(math.degrees(self._gyro_delta_rad)) >= 15.0,
            "result": res_dict,
            "error": self._error,
        }


def _toml_key(key: str) -> str:
    if key and all(ch.isascii() and (ch.isalnum() or ch in "_-") for ch in key):
        return key
    return _toml_val(key)


def _toml_val(val: Any) -> str:
    if isinstance(val, bool):
        return "true" if val else "false"
    if isinstance(val, int):
        return str(val)
    if isinstance(val, float):
        return f"{val:.6g}"
    if isinstance(val, str):
        esc = val.replace("\\", "\\\\").replace('"', '\\"')
        return f'"{esc}"'
    if isinstance(val, (list, tuple)):
        return "[" + ", ".join(_toml_val(v) for v in val) + "]"
    return _toml_val(str(val))


def format_verification_report_toml(
    *,
    vehicle_name: str,
    profile_path: str,
    base_height_m: float,
    lidar_pose: Mapping[str, Any],
    camera_pose: Mapping[str, Any],
    floor: FloorPreview,
    align: AlignmentPreview,
    motion: Mapping[str, Any],
    wheel_eval: Mapping[str, Any] | None = None,
    effective_pose_source: str = "profile",
    tf_matches_profile: bool = True,
    tf_mismatch_details: Sequence[str] = (),
    pinned_stages: Mapping[str, Mapping[str, Any]] | None = None,
) -> str:
    """Formats a reproducible TOML accuracy verification report."""
    now = datetime.datetime.now(datetime.timezone.utc).isoformat()
    lines = [
        "# Vehkernel sensor extrinsic and odometry verification report (ADR-0030).",
        f"vehicle = {_toml_val(vehicle_name)}",
        f"profile_path = {_toml_val(profile_path)}",
        f"created_at = {_toml_val(now)}",
        f"effective_pose_source = {_toml_val(effective_pose_source)}",
        f"tf_matches_profile = {_toml_val(tf_matches_profile)}",
        f"base_height_m = {_toml_val(base_height_m)}",
    ]
    if tf_mismatch_details:
        lines.append(f"tf_mismatch_details = {_toml_val(list(tf_mismatch_details))}")
    lines.extend([
        "",
        "[poses.front_lidar]",
        f"xyz = {_toml_val(list(lidar_pose['xyz']))}",
        f"rpy_deg = {_toml_val(list(lidar_pose['rpy_deg']))}",
        "",
        "[poses.front_camera]",
        f"xyz = {_toml_val(list(camera_pose['xyz']))}",
        f"rpy_deg = {_toml_val(list(camera_pose['rpy_deg']))}",
        "",
        "[floor]",
        f"ready = {_toml_val(floor.ready)}",
        f"current_pass = {_toml_val(floor.current_pass)}",
        f"inlier_ratio = {_toml_val(floor.inlier_ratio)}",
    ])
    for key, val in (
        ("rms_mm", floor.rms_mm),
        ("solved_roll_deg", floor.solved_roll_deg),
        ("solved_pitch_deg", floor.solved_pitch_deg),
        ("solved_height_above_footprint_m", floor.solved_height_above_footprint_m),
        ("solved_camera_z_m", floor.solved_camera_z_m),
        ("current_floor_median_z_mm", floor.current_floor_median_z_mm),
        ("current_near_z_mm", floor.current_near_z_mm),
        ("current_far_z_mm", floor.current_far_z_mm),
    ):
        if val is not None:
            lines.append(f"{key} = {_toml_val(val)}")

    lines.extend([
        "",
        "[alignment]",
        f"front_pass = {_toml_val(align.front_pass)}",
        f"lateral_pass = {_toml_val(align.lateral_pass)}",
        f"yaw_ready = {_toml_val(align.yaw_ready)}",
        f"slice_point_count = {_toml_val(align.slice_point_count)}",
    ])
    for key, val in (
        ("lidar_front_x_m", align.lidar_front_x_m),
        ("cam_front_x_m", align.cam_front_x_m),
        ("delta_x_mm", align.delta_x_mm),
        ("delta_y_mm", align.delta_y_mm),
        ("solved_yaw_deg", align.solved_yaw_deg),
        ("yaw_confidence", align.yaw_confidence),
    ):
        if val is not None:
            lines.append(f"{key} = {_toml_val(val)}")

    lines.extend(["", "[footprint_clearance_mm]"])
    for side, val in align.footprint_clearance_mm.items():
        if val is not None:
            lines.append(f"{side} = {_toml_val(val)}")

    lines.extend(["", "[motion]"])
    for key in (
        "straight_dist_m",
        "forward_dist_m",
        "lateral_drift_m",
        "unwrapped_yaw_deg",
        "turns",
        "max_abs_roll_drift_deg",
        "max_abs_pitch_drift_deg",
        "max_abs_accel_x_mps2",
        "imu_spin_tilt_pass",
    ):
        if key in motion and motion[key] is not None:
            lines.append(f"{key} = {_toml_val(motion[key])}")

    if wheel_eval:
        lines.extend(["", "[wheel_radius_eval]"])
        for key, val in sorted(wheel_eval.items()):
            if val is not None:
                lines.append(f"{key} = {_toml_val(val)}")

    if pinned_stages:
        for stage_id in sorted(pinned_stages):
            stage_data = pinned_stages[stage_id]
            lines.append("")
            lines.append(f"[pinned.{_toml_key(str(stage_id))}]")
            for key, val in sorted(stage_data.items()):
                if val is not None and not isinstance(val, Mapping):
                    lines.append(f"{key} = {_toml_val(val)}")

    return "\n".join(lines) + "\n"


def format_verification_report_md(
    *,
    vehicle_name: str,
    profile_path: str,
    base_height_m: float,
    lidar_pose: Mapping[str, Any],
    camera_pose: Mapping[str, Any],
    floor: FloorPreview,
    align: AlignmentPreview,
    motion: Mapping[str, Any],
    wheel_eval: Mapping[str, Any] | None = None,
    effective_pose_source: str = "profile",
    tf_matches_profile: bool = True,
    tf_mismatch_details: Sequence[str] = (),
    pinned_stages: Mapping[str, Mapping[str, Any]] | None = None,
) -> str:
    """Formats a human-readable Markdown hardware verification report."""
    now = datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%d %H:%M:%S UTC")

    def _fmt(val: Any, unit: str = "") -> str:
        if val is None:
            return "N/A"
        return f"{val}{unit}"

    def _badge(ok: bool) -> str:
        return "PASS" if ok else "CHECK"

    tf_status = "matches profile" if tf_matches_profile else "MISMATCH (" + "; ".join(tf_mismatch_details) + ")"
    lines = [
        f"# Verification Report: `{vehicle_name}`",
        "",
        f"- **Timestamp**: {now}",
        f"- **Profile**: `{profile_path}` (`base_height = {base_height_m:.4f} m`)",
        f"- **Pose Source**: `{effective_pose_source}` (`/tf_static`: {tf_status})",
        f"- **front_lidar**: `xyz = {list(lidar_pose['xyz'])}`, `rpy_deg = {list(lidar_pose['rpy_deg'])}`",
        f"- **front_camera**: `xyz = {list(camera_pose['xyz'])}`, `rpy_deg = {list(camera_pose['rpy_deg'])}`",
        "",
        "## Live Snapshot Checks",
        "",
        "| Check | Measured | Threshold | Status |",
        "| :--- | :--- | :--- | :---: |",
        (
            f"| Floor Z (current TF) | median `{_fmt(floor.current_floor_median_z_mm, ' mm')}` "
            f"(near `{_fmt(floor.current_near_z_mm, ' mm')}`, far `{_fmt(floor.current_far_z_mm, ' mm')}`) "
            f"| `|z| <= 10 mm` | {_badge(floor.current_pass)} |"
        ),
        (
            f"| Floor RANSAC Fit | pitch `{_fmt(floor.solved_pitch_deg, ' deg')}`, "
            f"roll `{_fmt(floor.solved_roll_deg, ' deg')}`, RMS `{_fmt(floor.rms_mm, ' mm')}`, "
            f"inliers `{floor.inlier_ratio * 100:.1f}%` | `inliers >= 30%`, `RMS < 15 mm` | {_badge(floor.ready)} |"
        ),
        (
            f"| Front Plane Delta-X | LiDAR `{_fmt(align.lidar_front_x_m, ' m')}` vs "
            f"Cam `{_fmt(align.cam_front_x_m, ' m')}` (`dX = {_fmt(align.delta_x_mm, ' mm')}`) "
            f"| `|dX| <= 15 mm` | {_badge(align.front_pass)} |"
        ),
        (
            f"| Target Lateral Delta-Y | `dY = {_fmt(align.delta_y_mm, ' mm')}` "
            f"| `|dY| <= 15 mm` | {_badge(align.lateral_pass)} |"
        ),
        (
            f"| RGB-D Yaw Overlap | solved `{_fmt(align.solved_yaw_deg, ' deg')}`, "
            f"conf `{_fmt(align.yaw_confidence)}` | `conf >= 0.25` | {_badge(align.yaw_ready)} |"
        ),
        (
            f"| IMU Spin Tilt Drift | max pitch `{_fmt(motion.get('max_abs_pitch_drift_deg'), ' deg')}`, "
            f"max roll `{_fmt(motion.get('max_abs_roll_drift_deg'), ' deg')}`, "
            f"max `|ax|` `{_fmt(motion.get('max_abs_accel_x_mps2'), ' m/s^2')}` "
            f"| `<= 2.0 deg` | {_badge(bool(motion.get('imu_spin_tilt_pass')))} |"
        ),
        "",
        "## Footprint Edge Clearances (LiDAR relative to yellow polygon)",
        "",
        (
            f"- Front: `{_fmt(align.footprint_clearance_mm.get('front'), ' mm')}` | "
            f"Rear: `{_fmt(align.footprint_clearance_mm.get('rear'), ' mm')}` | "
            f"Left: `{_fmt(align.footprint_clearance_mm.get('left'), ' mm')}` | "
            f"Right: `{_fmt(align.footprint_clearance_mm.get('right'), ' mm')}`"
        ),
        "",
        "## Odometry Snapshot (Since Last Zero)",
        "",
        (
            f"- Straight distance: `{_fmt(motion.get('straight_dist_m'), ' m')}` "
            f"(forward `{_fmt(motion.get('forward_dist_m'), ' m')}`, "
            f"lateral `{_fmt(motion.get('lateral_drift_m'), ' m')}`)"
        ),
        f"- Unwrapped yaw: `{_fmt(motion.get('unwrapped_yaw_deg'), ' deg')}` (`{_fmt(motion.get('turns'), ' turns')}`)",
    ]
    if wheel_eval:
        lines.extend([
            "",
            "## Wheel Radius Evaluation",
            "",
            (
                f"- Tape `{wheel_eval['measured_dist_m']} m` vs Odom `{wheel_eval['odom_dist_m']} m` "
                f"-> error `{wheel_eval['error_mm']} mm` (`{wheel_eval['error_pct']}%`) "
                f"— **{_badge(bool(wheel_eval['pass']))}**"
            ),
            (
                f"- Current `WHL_RADIUS = {wheel_eval['current_wheel_radius_m']} m` "
                f"-> suggested `{wheel_eval['suggested_wheel_radius_m']} m`"
            ),
        ])
    if pinned_stages:
        lines.extend([
            "",
            "## Pinned Stage Measurements",
            "",
            "| Stage | Summary | Status |",
            "| :--- | :--- | :---: |",
        ])
        for stage_id in sorted(pinned_stages):
            st = pinned_stages[stage_id]
            summary = str(st.get("summary", ""))
            ok = st.get("pass")
            status = _badge(bool(ok)) if isinstance(ok, bool) else "INFO"
            lines.append(f"| `{stage_id}` | {summary} | {status} |")
    return "\n".join(lines) + "\n"
