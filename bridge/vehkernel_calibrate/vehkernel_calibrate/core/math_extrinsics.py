# SPDX-License-Identifier: GPL-3.0-or-later
"""Pure-Python extrinsic calibration math solvers (ADR-0030, spec 0019).

Standard library only: zero ROS2 or numpy imports.
Covers:
  - RGB-D camera tilt (roll, pitch) and mounting height via RANSAC floor plane (`solve_rgbd_tilt_height`)
  - 2D LiDAR inverted-mount (roll 0 vs 180) and mounting yaw via 2D scan matching (`solve_lidar_orientation`)
  - RGB-D camera yaw alignment against 2D LiDAR (`solve_rgbd_yaw`)
"""

from __future__ import annotations

import math
import random
from collections.abc import Sequence
from dataclasses import dataclass

from .math_imu import CalibrationMathError, Vector3

Point2D = tuple[float, float]

# Quality gate defaults (Spec 0019 / Issue #238)
DEFAULT_RGBD_MIN_DEPTH_M = 0.4
DEFAULT_RGBD_MAX_DEPTH_M = 3.5
DEFAULT_RGBD_MAX_POINTS = 4000
DEFAULT_RGBD_RANSAC_ITERS = 120
DEFAULT_RGBD_INLIER_DIST_M = 0.02
DEFAULT_RGBD_MIN_INLIER_RATIO = 0.30
DEFAULT_RGBD_MAX_RMS_M = 0.015
DEFAULT_RGBD_MAX_FRAME_CONSISTENCY_DEG = 0.5

DEFAULT_LIDAR_MIN_GYRO_DELTA_DEG = 5.0
DEFAULT_LIDAR_MIN_TRANSLATION_M = 0.15
DEFAULT_LIDAR_MAX_YAW_CONSISTENCY_DEG = 2.0
DEFAULT_LIDAR_MIN_CONFIDENCE = 0.35

DEFAULT_RGBD_YAW_SEARCH_DEG = 30.0
DEFAULT_RGBD_SLICE_HALF_HEIGHT_M = 0.12
DEFAULT_RGBD_YAW_MIN_CONFIDENCE = 0.25


@dataclass(frozen=True)
class LaserScan2D:
    """Pure-Python 2D LaserScan representation (zero ROS2 imports)."""

    ranges: tuple[float, ...]
    angle_min: float
    angle_increment: float
    range_min: float = 0.05
    range_max: float = 12.0


@dataclass(frozen=True)
class RgbdTiltHeightResult:
    """Result of RGB-D floor-plane tilt and height calibration."""

    roll_deg: float
    pitch_deg: float
    height_above_footprint_m: float
    height_above_base_link_m: float
    inlier_ratio: float
    rms_error_m: float
    frame_consistency_deg: float
    point_count: int
    inlier_count: int


@dataclass(frozen=True)
class LidarOrientationResult:
    """Result of 2D LiDAR upside-down and mounting yaw calibration."""

    roll_deg: float
    yaw_deg: float
    inverted: bool
    delta_psi_imu_deg: float
    delta_psi_scan_deg: float
    scan_translation_m: Point2D
    yaw_consistency_deg: float
    confidence: float


@dataclass(frozen=True)
class RgbdYawResult:
    """Result of RGB-D camera yaw alignment against 2D LiDAR."""

    yaw_deg: float
    before_residual_deg: float
    after_residual_deg: float
    confidence: float
    slice_point_count: int


# --- Small 3D Vector & Rotation Helpers ---


def _vec_sub(a: Vector3, b: Vector3) -> Vector3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _vec_dot(a: Vector3, b: Vector3) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _vec_cross(a: Vector3, b: Vector3) -> Vector3:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _vec_norm(v: Vector3) -> float:
    return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])


def _normalize(v: Vector3) -> Vector3:
    n = _vec_norm(v)
    if n < 1e-12:
        raise ValueError("Cannot normalize near-zero vector")
    return (v[0] / n, v[1] / n, v[2] / n)


def _wrap_deg(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


def _wrap_rad(rad: float) -> float:
    return (rad + math.pi) % (2.0 * math.pi) - math.pi


def optical_to_camera_link(pt: Vector3) -> Vector3:
    """Converts camera optical frame (x right, y down, z forward) to link frame (x fwd, y left, z up)."""
    return (pt[2], -pt[0], -pt[1])


def _rotate_rpy_deg(pt: Vector3, roll_deg: float, pitch_deg: float, yaw_deg: float) -> Vector3:
    """Applies intrinsic/extrinsic ZYX Euler rotation R_z(yaw) * R_y(pitch) * R_x(roll) to pt."""
    r = math.radians(roll_deg)
    p = math.radians(pitch_deg)
    y = math.radians(yaw_deg)
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)

    # R_x(r)
    x1 = pt[0]
    y1 = pt[1] * cr - pt[2] * sr
    z1 = pt[1] * sr + pt[2] * cr
    # R_y(p)
    x2 = x1 * cp + z1 * sp
    y2 = y1
    z2 = -x1 * sp + z1 * cp
    # R_z(y)
    return (
        x2 * cy - y2 * sy,
        x2 * sy + y2 * cy,
        z2,
    )


def _smallest_eigenvector_3x3(cov: list[list[float]]) -> Vector3:
    """Finds the eigenvector corresponding to the smallest eigenvalue of a 3x3 symmetric matrix."""
    # Jacobi eigenvalue algorithm for 3x3 symmetric matrix (exact & fast in pure Python).
    a = [[cov[i][j] for j in range(3)] for i in range(3)]
    v = [[1.0 if i == j else 0.0 for j in range(3)] for i in range(3)]

    for _ in range(30):
        # Find largest off-diagonal element.
        p, q = 0, 1
        max_val = abs(a[0][1])
        for i in range(3):
            for j in range(i + 1, 3):
                if abs(a[i][j]) > max_val:
                    max_val = abs(a[i][j])
                    p, q = i, j
        if max_val < 1e-14:
            break

        app, aqq, apq = a[p][p], a[q][q], a[p][q]
        if abs(app - aqq) < 1e-15:
            theta = math.pi / 4.0
        else:
            theta = 0.5 * math.atan2(2.0 * apq, aqq - app)
        c = math.cos(theta)
        s = math.sin(theta)

        a[p][p] = c * c * app - 2.0 * s * c * apq + s * s * aqq
        a[q][q] = s * s * app + 2.0 * s * c * apq + c * c * aqq
        a[p][q] = 0.0
        a[q][p] = 0.0

        for r in range(3):
            if r != p and r != q:
                arp, arq = a[r][p], a[r][q]
                a[r][p] = c * arp - s * arq
                a[p][r] = a[r][p]
                a[r][q] = s * arp + c * arq
                a[q][r] = a[r][q]

        for r in range(3):
            vrp, vrq = v[r][p], v[r][q]
            v[r][p] = c * vrp - s * vrq
            v[r][q] = s * vrp + c * vrq

    diag = [a[0][0], a[1][1], a[2][2]]
    min_idx = min(range(3), key=lambda idx: diag[idx])
    return _normalize((v[0][min_idx], v[1][min_idx], v[2][min_idx]))


def _fit_plane_tls(points: Sequence[Vector3]) -> tuple[Vector3, float, float]:
    """Fits plane n . p + d = 0 with ||n|| = 1, n.z >= 0; returns (n, d, rms_error)."""
    n_pts = len(points)
    cx = sum(p[0] for p in points) / n_pts
    cy = sum(p[1] for p in points) / n_pts
    cz = sum(p[2] for p in points) / n_pts

    cov = [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]]
    for x, y, z in points:
        dx, dy, dz = x - cx, y - cy, z - cz
        cov[0][0] += dx * dx
        cov[0][1] += dx * dy
        cov[0][2] += dx * dz
        cov[1][1] += dy * dy
        cov[1][2] += dy * dz
        cov[2][2] += dz * dz
    cov[1][0] = cov[0][1]
    cov[2][0] = cov[0][2]
    cov[2][1] = cov[1][2]

    normal = _smallest_eigenvector_3x3(cov)
    if normal[2] < 0.0:
        normal = (-normal[0], -normal[1], -normal[2])
    d = -(normal[0] * cx + normal[1] * cy + normal[2] * cz)

    sq_err = 0.0
    for p in points:
        err = normal[0] * p[0] + normal[1] * p[1] + normal[2] * p[2] + d
        sq_err += err * err
    rms = math.sqrt(sq_err / n_pts)
    return normal, d, rms


def _filter_and_subsample_floor_points(
    optical_points: Sequence[Vector3],
    *,
    min_depth_m: float,
    max_depth_m: float,
    max_points: int,
    lower_region_only: bool,
) -> list[Vector3]:
    """Filters optical-frame points to valid depth/lower region and strides to <= max_points."""
    # First stride raw input if huge, then filter, then cap to max_points.
    raw_n = len(optical_points)
    if raw_n == 0:
        return []
    pre_stride = max(1, raw_n // (max_points * 4))
    filtered: list[Vector3] = []
    for idx in range(0, raw_n, pre_stride):
        x, y, z = optical_points[idx]
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
            continue
        if z < min_depth_m or z > max_depth_m:
            continue
        if lower_region_only and y <= 0.0:
            continue
        filtered.append(optical_to_camera_link((x, y, z)))

    if len(filtered) > max_points:
        stride = max(1, len(filtered) // max_points)
        filtered = filtered[::stride][:max_points]
    return filtered


def _ransac_floor_plane(
    link_points: Sequence[Vector3],
    *,
    iterations: int,
    inlier_dist_m: float,
    seed: int,
) -> tuple[Vector3, float, float, float, int]:
    """Runs deterministic RANSAC plane fit on camera-link points.

    Returns (normal, d, inlier_ratio, rms_error, inlier_count).
    """
    n_pts = len(link_points)
    if n_pts < 10:
        raise CalibrationMathError(
            "insufficient_points",
            f"Need at least 10 valid floor-region points, got {n_pts}",
        )

    rng = random.Random(seed)
    best_inliers: list[int] = []
    best_count = 0

    for _ in range(iterations):
        i0, i1, i2 = rng.sample(range(n_pts), 3)
        p0, p1, p2 = link_points[i0], link_points[i1], link_points[i2]
        cross = _vec_cross(_vec_sub(p1, p0), _vec_sub(p2, p0))
        norm = _vec_norm(cross)
        if norm < 1e-6:
            continue
        nx, ny, nz = cross[0] / norm, cross[1] / norm, cross[2] / norm
        if nz < 0.0:
            nx, ny, nz = -nx, -ny, -nz
        # Reject steep walls/furniture early and require a floor plane below the camera (d > 0).
        if nz < 0.80:
            continue
        d = -(nx * p0[0] + ny * p0[1] + nz * p0[2])
        if d <= 0.02:
            continue

        inliers: list[int] = []
        for idx, pt in enumerate(link_points):
            if abs(nx * pt[0] + ny * pt[1] + nz * pt[2] + d) <= inlier_dist_m:
                inliers.append(idx)
        if len(inliers) > best_count:
            best_count = len(inliers)
            best_inliers = inliers

    if best_count < 6:
        raise CalibrationMathError(
            "floor_plane_not_found",
            f"RANSAC failed to find a horizontal floor plane (best inliers: {best_count}/{n_pts})",
        )

    inlier_pts = [link_points[i] for i in best_inliers]
    normal, d, rms = _fit_plane_tls(inlier_pts)
    inlier_ratio = best_count / n_pts
    return normal, d, inlier_ratio, rms, best_count


def _roll_pitch_from_normal(normal_link: Vector3, up_body: Vector3) -> tuple[float, float]:
    """Solves camera roll_deg and pitch_deg so R_y(pitch) * R_x(roll) * normal_link == up_body."""
    # Camera-to-level rotation (roll_c, pitch_c)
    roll_c = math.atan2(normal_link[1], normal_link[2])
    pitch_c = math.atan2(-normal_link[0], math.hypot(normal_link[1], normal_link[2]))

    # Body-to-level rotation (roll_b, pitch_b)
    roll_b = math.atan2(up_body[1], up_body[2])
    pitch_b = math.atan2(-up_body[0], math.hypot(up_body[1], up_body[2]))

    # Relative roll and pitch from camera_link to base_link
    return math.degrees(roll_c - roll_b), math.degrees(pitch_c - pitch_b)


def solve_rgbd_tilt_height(
    frames: Sequence[Sequence[Vector3]],
    *,
    base_height_m: float = 0.0,
    gravity_body: Vector3 = (0.0, 0.0, -9.80665),
    min_depth_m: float = DEFAULT_RGBD_MIN_DEPTH_M,
    max_depth_m: float = DEFAULT_RGBD_MAX_DEPTH_M,
    max_points: int = DEFAULT_RGBD_MAX_POINTS,
    lower_region_only: bool = True,
    ransac_iterations: int = DEFAULT_RGBD_RANSAC_ITERS,
    inlier_dist_m: float = DEFAULT_RGBD_INLIER_DIST_M,
    min_inlier_ratio: float = DEFAULT_RGBD_MIN_INLIER_RATIO,
    max_rms_m: float = DEFAULT_RGBD_MAX_RMS_M,
    max_frame_consistency_deg: float = DEFAULT_RGBD_MAX_FRAME_CONSISTENCY_DEG,
    seed: int = 42,
) -> RgbdTiltHeightResult:
    """Solves RGB-D camera roll, pitch, and mounting height from floor point clouds.

    Args:
        frames: One or more point clouds in camera optical frame (x right, y down, z forward).
        base_height_m: Height of ``base_link`` above ``base_footprint`` (from vehicle profile).
        gravity_body: Calibrated downward gravity vector in ``base_link`` (REP 103 FLU).
        seed: Deterministic RNG seed for RANSAC sampling.
    """
    if not frames:
        raise CalibrationMathError("no_frames", "At least one RGB-D point cloud frame is required")

    g_norm = _vec_norm(gravity_body)
    if g_norm < 1.0:
        raise CalibrationMathError("invalid_gravity", f"Gravity magnitude {g_norm:.3f} m/s^2 is too small")
    up_body = (-gravity_body[0] / g_norm, -gravity_body[1] / g_norm, -gravity_body[2] / g_norm)
    if up_body[2] <= 0.3:
        raise CalibrationMathError(
            "vehicle_not_level",
            f"Calibrated up vector {up_body} is not upright enough for floor calibration",
        )

    per_frame_results: list[tuple[float, float, float, float, float, int, int]] = []
    for idx, frame in enumerate(frames):
        link_pts = _filter_and_subsample_floor_points(
            frame,
            min_depth_m=min_depth_m,
            max_depth_m=max_depth_m,
            max_points=max_points,
            lower_region_only=lower_region_only,
        )
        normal, d, ratio, rms, inlier_cnt = _ransac_floor_plane(
            link_pts,
            iterations=ransac_iterations,
            inlier_dist_m=inlier_dist_m,
            seed=seed + idx,
        )
        if ratio < min_inlier_ratio:
            raise CalibrationMathError(
                "low_floor_inlier_ratio",
                f"Floor inlier ratio {ratio:.3f} < {min_inlier_ratio:.3f} on frame {idx}",
            )
        if rms >= max_rms_m:
            raise CalibrationMathError(
                "high_floor_rms",
                f"Floor plane RMS error {rms:.4f} m >= {max_rms_m:.4f} m on frame {idx}",
            )
        roll_deg, pitch_deg = _roll_pitch_from_normal(normal, up_body)
        per_frame_results.append((roll_deg, pitch_deg, d, ratio, rms, len(link_pts), inlier_cnt))

    mean_roll = sum(r[0] for r in per_frame_results) / len(per_frame_results)
    mean_pitch = sum(r[1] for r in per_frame_results) / len(per_frame_results)
    mean_d = sum(r[2] for r in per_frame_results) / len(per_frame_results)
    mean_ratio = sum(r[3] for r in per_frame_results) / len(per_frame_results)
    max_rms = max(r[4] for r in per_frame_results)
    total_pts = sum(r[5] for r in per_frame_results)
    total_inliers = sum(r[6] for r in per_frame_results)

    consistency_deg = 0.0
    if len(per_frame_results) >= 2:
        for r_deg, p_deg, *_ in per_frame_results:
            dev = math.hypot(r_deg - mean_roll, p_deg - mean_pitch)
            consistency_deg = max(consistency_deg, dev)
        if consistency_deg >= max_frame_consistency_deg:
            raise CalibrationMathError(
                "inconsistent_frames",
                f"Multi-frame tilt consistency {consistency_deg:.3f} deg >= {max_frame_consistency_deg:.3f} deg",
            )

    if mean_d <= 0.0:
        raise CalibrationMathError(
            "invalid_camera_height",
            f"Fitted floor distance {mean_d:.4f} m must be positive",
        )

    return RgbdTiltHeightResult(
        roll_deg=mean_roll,
        pitch_deg=mean_pitch,
        height_above_footprint_m=mean_d,
        height_above_base_link_m=mean_d - base_height_m,
        inlier_ratio=mean_ratio,
        rms_error_m=max_rms,
        frame_consistency_deg=consistency_deg,
        point_count=total_pts,
        inlier_count=total_inliers,
    )


# --- 2D Scan Matching Helpers ---


def scan_to_points_2d(scan: LaserScan2D, *, max_points: int = 720) -> list[Point2D]:
    """Converts a 2D LaserScan into finite (x, y) endpoints in the LiDAR frame."""
    pts: list[Point2D] = []
    n = len(scan.ranges)
    stride = max(1, n // max_points) if n > max_points else 1
    for i in range(0, n, stride):
        r = scan.ranges[i]
        if not math.isfinite(r) or r < scan.range_min or r > scan.range_max:
            continue
        ang = scan.angle_min + i * scan.angle_increment
        pts.append((r * math.cos(ang), r * math.sin(ang)))
    return pts


def _build_occupancy_lookup(points: Sequence[Point2D], resolution_m: float = 0.05) -> set[tuple[int, int]]:
    """Builds a dilated 3x3 cell lookup set for fast pure-Python 2D scan correlation."""
    inv = 1.0 / resolution_m
    cells: set[tuple[int, int]] = set()
    for x, y in points:
        gx = int(math.floor(x * inv))
        gy = int(math.floor(y * inv))
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                cells.add((gx + dx, gy + dy))
    return cells


def _score_scan_transform(
    ref_cells: set[tuple[int, int]],
    pts: Sequence[Point2D],
    dx: float,
    dy: float,
    dtheta_rad: float,
    resolution_m: float,
) -> float:
    """Scores fraction of transformed points falling near ref_cells."""
    if not pts:
        return 0.0
    inv = 1.0 / resolution_m
    c = math.cos(dtheta_rad)
    s = math.sin(dtheta_rad)
    hits = 0
    for px, py in pts:
        tx = c * px - s * py + dx
        ty = s * px + c * py + dy
        if (int(math.floor(tx * inv)), int(math.floor(ty * inv))) in ref_cells:
            hits += 1
    return hits / len(pts)


def match_2d_rotation(
    scan_before: Sequence[Point2D],
    scan_after: Sequence[Point2D],
    *,
    search_rad: float = math.pi / 2.0,
    resolution_m: float = 0.06,
) -> tuple[float, float]:
    """Coarse-to-fine 1D angular scan match returning (delta_psi_rad, confidence).

    delta_psi_rad is the sensor's rotation such that R(delta_psi) * scan_after aligns with scan_before.
    """
    if len(scan_before) < 10 or len(scan_after) < 10:
        raise CalibrationMathError("insufficient_scan_points", "Need at least 10 valid 2D scan points")

    ref_cells = _build_occupancy_lookup(scan_before, resolution_m=resolution_m)

    # Coarse search: 2 deg steps across [-search_rad, +search_rad]
    coarse_step = math.radians(2.0)
    steps = max(1, int(round((2.0 * search_rad) / coarse_step)))
    best_ang = 0.0
    best_score = -1.0
    for k in range(steps + 1):
        ang = -search_rad + k * coarse_step
        score = _score_scan_transform(ref_cells, scan_after, 0.0, 0.0, ang, resolution_m)
        if score > best_score:
            best_score = score
            best_ang = ang

    # Fine search: 0.25 deg steps around best_ang +/- 3 deg
    fine_ref = _build_occupancy_lookup(scan_before, resolution_m=resolution_m * 0.6)
    fine_step = math.radians(0.25)
    fine_half = math.radians(3.0)
    fine_steps = int(round((2.0 * fine_half) / fine_step))
    refined_ang = best_ang
    refined_score = -1.0
    for k in range(fine_steps + 1):
        ang = best_ang - fine_half + k * fine_step
        score = _score_scan_transform(fine_ref, scan_after, 0.0, 0.0, ang, resolution_m * 0.6)
        if score > refined_score:
            refined_score = score
            refined_ang = ang

    return _wrap_rad(refined_ang), refined_score


def match_2d_translation(
    scan_before: Sequence[Point2D],
    scan_after: Sequence[Point2D],
    *,
    max_shift_m: float = 1.2,
    coarse_step_m: float = 0.08,
    fine_step_m: float = 0.015,
    max_yaw_drift_deg: float = 8.0,
) -> tuple[Point2D, float]:
    """Coarse-to-fine 2D translation scan match returning ((dx_scan, dy_scan), confidence).

    (dx_scan, dy_scan) is the apparent environment shift in scan_after relative to scan_before:
    scan_before ~= R(dtheta)*scan_after - (dx_scan, dy_scan). Allows small heading drift
    (|dtheta| <= max_yaw_drift_deg) during manual straight-line driving so real differential
    rovers do not lose scan overlap at wall distances.
    """
    if len(scan_before) < 10 or len(scan_after) < 10:
        raise CalibrationMathError("insufficient_scan_points", "Need at least 10 valid 2D scan points")

    coarse_res = max(0.08, coarse_step_m * 1.1)
    ref_cells = _build_occupancy_lookup(scan_before, resolution_m=coarse_res)
    n_steps = int(round(max_shift_m / coarse_step_m))
    coarse_stride = max(1, len(scan_after) // 180)
    coarse_pts = scan_after[::coarse_stride]

    yaw_steps_deg = (0.0,)
    if max_yaw_drift_deg > 0.0:
        step_deg = 2.0
        half_k = max(1, int(round(max_yaw_drift_deg / step_deg)))
        yaw_steps_deg = tuple(k * step_deg for k in range(-half_k, half_k + 1))

    best_t = (0.0, 0.0)
    best_yaw_rad = 0.0
    best_score = -1.0
    for yaw_deg in yaw_steps_deg:
        yaw_rad = math.radians(yaw_deg)
        c = math.cos(yaw_rad)
        s = math.sin(yaw_rad)
        rot_pts = [(c * px - s * py, s * px + c * py) for px, py in coarse_pts]
        for ix in range(-n_steps, n_steps + 1):
            tx = ix * coarse_step_m
            for iy in range(-n_steps, n_steps + 1):
                ty = iy * coarse_step_m
                score = _score_scan_transform(ref_cells, rot_pts, -tx, -ty, 0.0, coarse_res)
                if score > best_score:
                    best_score = score
                    best_t = (tx, ty)
                    best_yaw_rad = yaw_rad

    # Fine search around (best_t, best_yaw_rad) with 2.5 cm occupancy grid + tie centroid for sub-cm accuracy.
    fine_res = max(0.0225, fine_step_m * 1.5)
    fine_ref = _build_occupancy_lookup(scan_before, resolution_m=fine_res)
    fine_steps = max(4, int(math.ceil(coarse_step_m / fine_step_m)))
    fine_yaws = (best_yaw_rad,)
    if max_yaw_drift_deg > 0.0:
        fine_yaws = tuple(best_yaw_rad + math.radians(k * 0.5) for k in range(-4, 5))

    refined_score = -1.0
    best_candidates: list[tuple[float, float, float]] = []
    for yaw_rad in fine_yaws:
        c = math.cos(yaw_rad)
        s = math.sin(yaw_rad)
        rot_pts = [(c * px - s * py, s * px + c * py) for px, py in scan_after]
        for ix in range(-fine_steps, fine_steps + 1):
            tx = best_t[0] + ix * fine_step_m
            for iy in range(-fine_steps, fine_steps + 1):
                ty = best_t[1] + iy * fine_step_m
                score = _score_scan_transform(fine_ref, rot_pts, -tx, -ty, 0.0, fine_res)
                if score > refined_score + 1e-9:
                    refined_score = score
                    best_candidates = [(tx, ty, yaw_rad)]
                elif abs(score - refined_score) <= 1e-9:
                    best_candidates.append((tx, ty, yaw_rad))

    mean_tx = sum(c[0] for c in best_candidates) / len(best_candidates)
    mean_ty = sum(c[1] for c in best_candidates) / len(best_candidates)
    mean_yaw = sum(c[2] for c in best_candidates) / len(best_candidates)
    # Report overlap confidence at 4 cm tolerance to accommodate real 2D LiDAR ray spacing.
    eval_res = 0.04
    eval_ref = _build_occupancy_lookup(scan_before, resolution_m=eval_res)
    eval_conf = _score_scan_transform(eval_ref, scan_after, -mean_tx, -mean_ty, mean_yaw, eval_res)
    return (mean_tx, mean_ty), eval_conf


def solve_lidar_orientation(
    spin_scan_before: LaserScan2D,
    spin_scan_after: LaserScan2D,
    delta_psi_imu_rad: float,
    forward_scan_before: LaserScan2D,
    forward_scan_after: LaserScan2D,
    *,
    return_scan_before: LaserScan2D | None = None,
    return_scan_after: LaserScan2D | None = None,
    min_gyro_delta_deg: float = DEFAULT_LIDAR_MIN_GYRO_DELTA_DEG,
    min_translation_m: float = DEFAULT_LIDAR_MIN_TRANSLATION_M,
    max_yaw_consistency_deg: float = DEFAULT_LIDAR_MAX_YAW_CONSISTENCY_DEG,
    min_confidence: float = DEFAULT_LIDAR_MIN_CONFIDENCE,
) -> LidarOrientationResult:
    """Solves 2D LiDAR inverted mount (roll 0 vs 180) and mounting yaw from motion.

    Args:
        spin_scan_before: Scan before in-place yaw rotation.
        spin_scan_after: Scan after in-place yaw rotation.
        delta_psi_imu_rad: Integrated calibrated IMU gyro yaw delta (CCW positive).
        forward_scan_before: Scan before straight-forward motion (~0.5 m).
        forward_scan_after: Scan after straight-forward motion.
        return_scan_before: Optional scan before straight-return motion.
        return_scan_after: Optional scan after straight-return motion.
    """
    if abs(math.degrees(delta_psi_imu_rad)) < min_gyro_delta_deg:
        raise CalibrationMathError(
            "insufficient_rotation",
            f"IMU yaw delta {math.degrees(delta_psi_imu_rad):.2f} deg < {min_gyro_delta_deg:.2f} deg",
        )

    pts_spin_0 = scan_to_points_2d(spin_scan_before)
    pts_spin_1 = scan_to_points_2d(spin_scan_after)
    search_bound = max(math.radians(45.0), min(math.pi, abs(delta_psi_imu_rad) * 1.8))
    delta_psi_scan_rad, spin_conf = match_2d_rotation(
        pts_spin_0, pts_spin_1, search_rad=search_bound
    )
    if spin_conf < min_confidence:
        raise CalibrationMathError(
            "low_scan_match_confidence",
            f"Spin scan-match confidence {spin_conf:.3f} < {min_confidence:.3f}",
        )

    inverted = (delta_psi_scan_rad * delta_psi_imu_rad) < 0.0
    roll_deg = 180.0 if inverted else 0.0

    # Straight-forward motion check
    pts_fwd_0 = scan_to_points_2d(forward_scan_before)
    pts_fwd_1 = scan_to_points_2d(forward_scan_after)
    if inverted:
        # Mirror y for roll=180 so yaw_deg is expressed in standard REP 103 base_link convention.
        pts_fwd_0 = [(x, -y) for x, y in pts_fwd_0]
        pts_fwd_1 = [(x, -y) for x, y in pts_fwd_1]

    (dx_scan, dy_scan), fwd_conf = match_2d_translation(pts_fwd_0, pts_fwd_1)
    if fwd_conf < min_confidence:
        raise CalibrationMathError(
            "low_scan_match_confidence",
            f"Forward scan-match confidence {fwd_conf:.3f} < {min_confidence:.3f}",
        )

    dist = math.hypot(dx_scan, dy_scan)
    if dist < min_translation_m:
        raise CalibrationMathError(
            "insufficient_translation",
            f"Detected scan translation {dist:.3f} m < {min_translation_m:.3f} m",
        )

    yaw_deg = _wrap_deg(math.degrees(math.atan2(dy_scan, -dx_scan)))

    consistency_deg = 0.0
    min_conf = min(spin_conf, fwd_conf)

    if return_scan_before is not None and return_scan_after is not None:
        pts_ret_0 = scan_to_points_2d(return_scan_before)
        pts_ret_1 = scan_to_points_2d(return_scan_after)
        if inverted:
            pts_ret_0 = [(x, -y) for x, y in pts_ret_0]
            pts_ret_1 = [(x, -y) for x, y in pts_ret_1]
        (rdx, rdy), ret_conf = match_2d_translation(pts_ret_0, pts_ret_1)
        min_conf = min(min_conf, ret_conf)
        if ret_conf < min_confidence:
            raise CalibrationMathError(
                "low_scan_match_confidence",
                f"Return scan-match confidence {ret_conf:.3f} < {min_confidence:.3f}",
            )
        if math.hypot(rdx, rdy) < min_translation_m:
            raise CalibrationMathError(
                "insufficient_translation",
                f"Return scan translation {math.hypot(rdx, rdy):.3f} m < {min_translation_m:.3f} m",
            )
        # Return motion moves backward along -base_x, so apparent shift is (+d, 0) in base_link.
        yaw_ret_deg = _wrap_deg(math.degrees(math.atan2(-rdy, rdx)))
        consistency_deg = abs(_wrap_deg(yaw_deg - yaw_ret_deg))
        if consistency_deg >= max_yaw_consistency_deg:
            raise CalibrationMathError(
                "inconsistent_forward_return_yaw",
                f"Forward/return LiDAR yaw difference {consistency_deg:.2f} deg >= {max_yaw_consistency_deg:.2f} deg",
            )
        yaw_deg = _wrap_deg(yaw_deg - 0.5 * _wrap_deg(yaw_deg - yaw_ret_deg))

    return LidarOrientationResult(
        roll_deg=roll_deg,
        yaw_deg=yaw_deg,
        inverted=inverted,
        delta_psi_imu_deg=math.degrees(delta_psi_imu_rad),
        delta_psi_scan_deg=math.degrees(delta_psi_scan_rad),
        scan_translation_m=(dx_scan, dy_scan),
        yaw_consistency_deg=consistency_deg,
        confidence=min_conf,
    )


def _angular_residual_deg(
    ref_cells: set[tuple[int, int]],
    pts: Sequence[Point2D],
    yaw_deg: float,
    cam_xy: Point2D,
    resolution_m: float,
) -> float:
    """Estimates local angular mismatch (deg) around yaw_deg by comparing +/-0.5 deg slopes."""
    best_offset = 0.0
    best_score = -1.0
    for step in range(-20, 21):
        cand_deg = yaw_deg + step * 0.25
        rad = math.radians(cand_deg)
        c, s = math.cos(rad), math.sin(rad)
        inv = 1.0 / resolution_m
        hits = 0
        for px, py in pts:
            bx = c * px - s * py + cam_xy[0]
            by = s * px + c * py + cam_xy[1]
            if (int(math.floor(bx * inv)), int(math.floor(by * inv))) in ref_cells:
                hits += 1
        score = hits / len(pts) if pts else 0.0
        if score > best_score:
            best_score = score
            best_offset = abs(step * 0.25)
    return best_offset


def solve_rgbd_yaw(
    rgbd_points: Sequence[Vector3],
    lidar_scan: LaserScan2D,
    *,
    camera_roll_deg: float,
    camera_pitch_deg: float,
    camera_z_m: float,
    camera_xy_m: Point2D = (0.0, 0.0),
    lidar_xyz_m: Vector3 = (0.0, 0.0, 0.18),
    lidar_rpy_deg: Vector3 = (0.0, 0.0, 0.0),
    slice_half_height_m: float = DEFAULT_RGBD_SLICE_HALF_HEIGHT_M,
    search_deg: float = DEFAULT_RGBD_YAW_SEARCH_DEG,
    min_confidence: float = DEFAULT_RGBD_YAW_MIN_CONFIDENCE,
) -> RgbdYawResult:
    """Solves RGB-D camera yaw_deg by aligning a horizontal depth slice with 2D LiDAR.

    Args:
        rgbd_points: Camera optical-frame 3D points (x right, y down, z forward).
        lidar_scan: 2D LaserScan captured at the same pose.
        camera_roll_deg: Calibrated camera roll in base_link.
        camera_pitch_deg: Calibrated camera pitch in base_link.
        camera_z_m: Calibrated camera z above base_link.
        camera_xy_m: Camera (x, y) mounting offset in base_link.
        lidar_xyz_m: LiDAR (x, y, z) mounting offset in base_link.
        lidar_rpy_deg: Calibrated LiDAR (roll, pitch, yaw) in base_link.
    """
    # Transform LiDAR scan points into base_link 2D.
    raw_lidar_2d = scan_to_points_2d(lidar_scan)
    if len(raw_lidar_2d) < 10:
        raise CalibrationMathError("insufficient_scan_points", "Need at least 10 valid LiDAR scan points")

    lidar_base_2d: list[Point2D] = []
    for lx, ly in raw_lidar_2d:
        bx, by, _ = _rotate_rpy_deg((lx, ly, 0.0), lidar_rpy_deg[0], lidar_rpy_deg[1], lidar_rpy_deg[2])
        lidar_base_2d.append((bx + lidar_xyz_m[0], by + lidar_xyz_m[1]))

    # Extract horizontal RGB-D slice at LiDAR height (with roll/pitch applied, yaw=0).
    raw_n = len(rgbd_points)
    stride = max(1, raw_n // 12000) if raw_n > 12000 else 1
    slice_2d: list[Point2D] = []
    z_target = lidar_xyz_m[2]
    for idx in range(0, raw_n, stride):
        ox, oy, oz = rgbd_points[idx]
        if not (math.isfinite(ox) and math.isfinite(oy) and math.isfinite(oz)):
            continue
        if oz < DEFAULT_RGBD_MIN_DEPTH_M or oz > 6.0:
            continue
        link_pt = optical_to_camera_link((ox, oy, oz))
        leveled = _rotate_rpy_deg(link_pt, camera_roll_deg, camera_pitch_deg, 0.0)
        z_base = leveled[2] + camera_z_m
        if abs(z_base - z_target) <= slice_half_height_m:
            slice_2d.append((leveled[0], leveled[1]))

    if len(slice_2d) > 1500:
        s_stride = max(1, len(slice_2d) // 1500)
        slice_2d = slice_2d[::s_stride]

    if len(slice_2d) < 10:
        raise CalibrationMathError(
            "insufficient_slice_points",
            f"Found only {len(slice_2d)} RGB-D points at LiDAR height {z_target:.3f} +/- {slice_half_height_m:.2f} m",
        )

    resolution_m = 0.06
    ref_cells = _build_occupancy_lookup(lidar_base_2d, resolution_m=resolution_m)

    # Coarse 1D yaw search in [-search_deg, +search_deg] at 0.5 deg steps (tie centroid avoids left-edge bias).
    coarse_step = 0.5
    n_steps = int(round((2.0 * search_deg) / coarse_step))
    best_cands: list[float] = [0.0]
    best_score = -1.0
    for k in range(n_steps + 1):
        cand_deg = -search_deg + k * coarse_step
        rad = math.radians(cand_deg)
        c, s = math.cos(rad), math.sin(rad)
        inv = 1.0 / resolution_m
        hits = 0
        for px, py in slice_2d:
            bx = c * px - s * py + camera_xy_m[0]
            by = s * px + c * py + camera_xy_m[1]
            if (int(math.floor(bx * inv)), int(math.floor(by * inv))) in ref_cells:
                hits += 1
        score = hits / len(slice_2d)
        if score > best_score + 1e-9:
            best_score = score
            best_cands = [cand_deg]
        elif abs(score - best_score) <= 1e-9:
            best_cands.append(cand_deg)
    best_yaw = sum(best_cands) / len(best_cands)

    # Fine 0.1 deg search around best_yaw +/- 3.0 deg (tie centroid for unbiased yaw on close walls).
    fine_res = 0.04
    fine_cells = _build_occupancy_lookup(lidar_base_2d, resolution_m=fine_res)
    fine_cands: list[float] = [best_yaw]
    fine_score = -1.0
    for k in range(-30, 31):
        cand_deg = best_yaw + k * 0.1
        rad = math.radians(cand_deg)
        c, s = math.cos(rad), math.sin(rad)
        inv = 1.0 / fine_res
        hits = 0
        for px, py in slice_2d:
            bx = c * px - s * py + camera_xy_m[0]
            by = s * px + c * py + camera_xy_m[1]
            if (int(math.floor(bx * inv)), int(math.floor(by * inv))) in fine_cells:
                hits += 1
        score = hits / len(slice_2d)
        if score > fine_score + 1e-9:
            fine_score = score
            fine_cands = [cand_deg]
        elif abs(score - fine_score) <= 1e-9:
            fine_cands.append(cand_deg)
    fine_yaw = sum(fine_cands) / len(fine_cands)

    if fine_score < min_confidence:
        raise CalibrationMathError(
            "low_rgbd_yaw_confidence",
            f"RGB-D/LiDAR alignment confidence {fine_score:.3f} < {min_confidence:.3f}",
        )

    before_res = _angular_residual_deg(fine_cells, slice_2d, 0.0, camera_xy_m, fine_res)
    after_res = _angular_residual_deg(fine_cells, slice_2d, fine_yaw, camera_xy_m, fine_res)

    return RgbdYawResult(
        yaw_deg=_wrap_deg(fine_yaw),
        before_residual_deg=before_res,
        after_residual_deg=after_res,
        confidence=fine_score,
        slice_point_count=len(slice_2d),
    )
