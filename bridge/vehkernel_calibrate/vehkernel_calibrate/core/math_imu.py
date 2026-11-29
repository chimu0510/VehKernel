# SPDX-License-Identifier: GPL-3.0-or-later
"""Pure-Python IMU calibration math solvers (ADR-0030, spec 0019).

Standard library only: zero ROS2 or numpy imports.
Covers:
  - Stationary gyroscope bias calibration (`solve_gyro_bias`)
  - 6-face and conditioned reduced-pose accelerometer calibration (`solve_accel_6face`)
  - TRIAD and level-only board-to-body alignment (`solve_board_alignment`)
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass

Vector3 = tuple[float, float, float]
Matrix3 = tuple[Vector3, Vector3, Vector3]

STANDARD_GRAVITY = 9.80665

# Quality gate defaults (Spec 0019 / Issue #242)
DEFAULT_GYRO_MAX_BIAS_RAD_S = 0.15
DEFAULT_GYRO_MAX_RESIDUAL_RAD_S = 0.005
DEFAULT_GYRO_MAX_STD_RAD_S = 0.02
DEFAULT_GYRO_MAX_DEV_RAD_S = 0.05
DEFAULT_ACCEL_MAX_STD_M_S2 = 0.30

DEFAULT_ACCEL_MAX_RESIDUAL_M_S2 = 0.15
DEFAULT_ACCEL_SCALE_MIN = 0.90
DEFAULT_ACCEL_SCALE_MAX = 1.10
DEFAULT_ACCEL_MAX_SENSITIVITY = 3.0

DEFAULT_ALIGN_MIN_PITCH_DEG = 30.0
DEFAULT_ALIGN_MAX_TRIM_DEG = 10.0

# Complete SENS_BOARD_ROT table matching hal/include/vk/hal/rotation.hpp and drivers/params.toml.
_H = math.sqrt(0.5)
SENS_BOARD_ROT_MATRICES: dict[int, tuple[str, Matrix3]] = {
    0: ("NONE", ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))),
    1: ("YAW_45", ((_H, -_H, 0.0), (_H, _H, 0.0), (0.0, 0.0, 1.0))),
    2: ("YAW_90", ((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0))),
    3: ("YAW_135", ((-_H, -_H, 0.0), (_H, -_H, 0.0), (0.0, 0.0, 1.0))),
    4: ("YAW_180", ((-1.0, 0.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, 1.0))),
    5: ("YAW_225", ((-_H, _H, 0.0), (-_H, -_H, 0.0), (0.0, 0.0, 1.0))),
    6: ("YAW_270", ((0.0, 1.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 0.0, 1.0))),
    7: ("YAW_315", ((_H, _H, 0.0), (-_H, _H, 0.0), (0.0, 0.0, 1.0))),
    8: ("ROLL_180", ((1.0, 0.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, -1.0))),
    9: ("ROLL_180_YAW_45", ((_H, _H, 0.0), (_H, -_H, 0.0), (0.0, 0.0, -1.0))),
    10: ("ROLL_180_YAW_90", ((0.0, 1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, -1.0))),
    11: ("ROLL_180_YAW_135", ((-_H, _H, 0.0), (_H, _H, 0.0), (0.0, 0.0, -1.0))),
    12: ("PITCH_180", ((-1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, -1.0))),
    13: ("ROLL_180_YAW_225", ((-_H, -_H, 0.0), (-_H, _H, 0.0), (0.0, 0.0, -1.0))),
    14: ("ROLL_180_YAW_270", ((0.0, -1.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 0.0, -1.0))),
    15: ("ROLL_180_YAW_315", ((_H, -_H, 0.0), (-_H, -_H, 0.0), (0.0, 0.0, -1.0))),
    16: ("ROLL_90", ((1.0, 0.0, 0.0), (0.0, 0.0, -1.0), (0.0, 1.0, 0.0))),
    20: ("ROLL_270", ((1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, -1.0, 0.0))),
    24: ("PITCH_90", ((0.0, 0.0, 1.0), (0.0, 1.0, 0.0), (-1.0, 0.0, 0.0))),
    25: ("PITCH_270", ((0.0, 0.0, -1.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0))),
}


class CalibrationMathError(ValueError):
    """Raised when IMU calibration data fails stillness, conditioning, or quality gates."""

    def __init__(self, code: str, message: str) -> None:
        self.code = code
        super().__init__(message)


# --- Vector & Matrix Helpers ---


def _vec_norm(v: Vector3) -> float:
    return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])


def _vec_dot(a: Vector3, b: Vector3) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _vec_cross(a: Vector3, b: Vector3) -> Vector3:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _vec_normalize(v: Vector3) -> Vector3:
    n = _vec_norm(v)
    if n <= 1e-12:
        raise CalibrationMathError("degenerate_vector", "Cannot normalize zero-length vector")
    return (v[0] / n, v[1] / n, v[2] / n)


def _mean_vec3(samples: Sequence[Vector3]) -> Vector3:
    if not samples:
        raise CalibrationMathError("insufficient_samples", "At least one sample is required")
    n = float(len(samples))
    sx = sum(s[0] for s in samples)
    sy = sum(s[1] for s in samples)
    sz = sum(s[2] for s in samples)
    return (sx / n, sy / n, sz / n)


def _axis_std(samples: Sequence[Vector3], mean: Vector3) -> Vector3:
    n = len(samples)
    if n < 2:
        return (0.0, 0.0, 0.0)
    vx = sum((s[0] - mean[0]) ** 2 for s in samples) / n
    vy = sum((s[1] - mean[1]) ** 2 for s in samples) / n
    vz = sum((s[2] - mean[2]) ** 2 for s in samples) / n
    return (math.sqrt(vx), math.sqrt(vy), math.sqrt(vz))


def _mat3_mul(a: Matrix3, b: Matrix3) -> Matrix3:
    rows: list[Vector3] = []
    for i in range(3):
        rows.append(
            (
                a[i][0] * b[0][0] + a[i][1] * b[1][0] + a[i][2] * b[2][0],
                a[i][0] * b[0][1] + a[i][1] * b[1][1] + a[i][2] * b[2][1],
                a[i][0] * b[0][2] + a[i][1] * b[1][2] + a[i][2] * b[2][2],
            )
        )
    return (rows[0], rows[1], rows[2])


def _mat3_transpose(m: Matrix3) -> Matrix3:
    return (
        (m[0][0], m[1][0], m[2][0]),
        (m[0][1], m[1][1], m[2][1]),
        (m[0][2], m[1][2], m[2][2]),
    )


def _rotation_angle_rad(r: Matrix3) -> float:
    trace = r[0][0] + r[1][1] + r[2][2]
    cos_a = max(-1.0, min(1.0, (trace - 1.0) * 0.5))
    return math.acos(cos_a)


def _euler_deg_from_matrix(r: Matrix3) -> tuple[float, float, float]:
    """Extracts aerospace ZYX Euler (roll, pitch, yaw) in degrees from R = Rz(yaw)*Ry(pitch)*Rx(roll)."""
    sin_p = max(-1.0, min(1.0, -r[2][0]))
    pitch = math.asin(sin_p)
    if abs(math.cos(pitch)) > 1e-6:
        roll = math.atan2(r[2][1], r[2][2])
        yaw = math.atan2(r[1][0], r[0][0])
    else:
        roll = 0.0
        yaw = math.atan2(-r[0][1], r[1][1])
    rad_to_deg = 180.0 / math.pi
    return (roll * rad_to_deg, pitch * rad_to_deg, yaw * rad_to_deg)


def _solve_linear(a: list[list[float]], b: list[float]) -> list[float]:
    """Solves A * x = b using Gaussian elimination with partial pivoting."""
    n = len(b)
    aug = [list(a[i]) + [b[i]] for i in range(n)]
    for col in range(n):
        pivot_row = max(range(col, n), key=lambda r: abs(aug[r][col]))
        if abs(aug[pivot_row][col]) < 1e-14:
            raise CalibrationMathError("singular_matrix", "Normal equations are singular")
        aug[col], aug[pivot_row] = aug[pivot_row], aug[col]
        pivot = aug[col][col]
        for j in range(col, n + 1):
            aug[col][j] /= pivot
        for row in range(n):
            if row == col:
                continue
            factor = aug[row][col]
            if factor != 0.0:
                for j in range(col, n + 1):
                    aug[row][j] -= factor * aug[col][j]
    return [aug[i][n] for i in range(n)]


def _sym3_min_eigen(a: list[list[float]]) -> tuple[float, Vector3]:
    """Computes smallest eigenvalue and unit eigenvector of a 3x3 symmetric matrix via Jacobi rotations."""
    m = [list(row) for row in a]
    v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    for _ in range(30):
        # Find largest off-diagonal element
        p, q = 0, 1
        max_off = abs(m[0][1])
        for i, j in ((0, 2), (1, 2)):
            if abs(m[i][j]) > max_off:
                max_off = abs(m[i][j])
                p, q = i, j
        if max_off < 1e-14:
            break
        diff = m[q][q] - m[p][p]
        if abs(diff) < 1e-15:
            theta = math.pi * 0.25
        else:
            theta = 0.5 * math.atan2(2.0 * m[p][q], diff)
        c = math.cos(theta)
        s = math.sin(theta)
        mpq = m[p][q]
        mpp = m[p][p]
        mqq = m[q][q]
        m[p][p] = c * c * mpp - 2.0 * s * c * mpq + s * s * mqq
        m[q][q] = s * s * mpp + 2.0 * s * c * mpq + c * c * mqq
        m[p][q] = 0.0
        m[q][p] = 0.0
        for r in range(3):
            if r != p and r != q:
                mrp = m[r][p]
                mrq = m[r][q]
                m[r][p] = c * mrp - s * mrq
                m[p][r] = m[r][p]
                m[r][q] = s * mrp + c * mrq
                m[q][r] = m[r][q]
        for r in range(3):
            vrp = v[r][p]
            vrq = v[r][q]
            v[r][p] = c * vrp - s * vrq
            v[r][q] = s * vrp + c * vrq

    eigs = [m[0][0], m[1][1], m[2][2]]
    min_idx = min(range(3), key=lambda idx: eigs[idx])
    return eigs[min_idx], (v[0][min_idx], v[1][min_idx], v[2][min_idx])


# --- 1. Gyroscope Bias Solver ---


@dataclass(frozen=True)
class GyroBiasResult:
    """Result of stationary gyroscope bias calibration in board frame."""

    offset: Vector3
    bias_norm: float
    post_cal_residual: float
    gyro_std: Vector3
    accel_std: Vector3
    sample_count: int


def solve_gyro_bias(
    gyro_samples: Sequence[Vector3],
    accel_samples: Sequence[Vector3] | None = None,
    *,
    min_samples: int = 10,
    max_gyro_std: float = DEFAULT_GYRO_MAX_STD_RAD_S,
    max_gyro_dev: float = DEFAULT_GYRO_MAX_DEV_RAD_S,
    max_accel_std: float = DEFAULT_ACCEL_MAX_STD_M_S2,
    max_bias_norm: float = DEFAULT_GYRO_MAX_BIAS_RAD_S,
    max_post_cal_residual: float = DEFAULT_GYRO_MAX_RESIDUAL_RAD_S,
) -> GyroBiasResult:
    """Fits stationary gyroscope bias `b` (board raw frame) with stillness and quality gates."""
    if len(gyro_samples) < min_samples:
        raise CalibrationMathError(
            "insufficient_samples",
            f"Need at least {min_samples} gyroscope samples, got {len(gyro_samples)}",
        )

    mean_g = _mean_vec3(gyro_samples)
    g_std = _axis_std(gyro_samples, mean_g)
    if max(g_std) > max_gyro_std:
        raise CalibrationMathError(
            "not_stationary",
            f"Gyroscope not stationary (max axis std {max(g_std):.5f} > {max_gyro_std:.5f} rad/s)",
        )

    max_dev = max(_vec_norm((s[0] - mean_g[0], s[1] - mean_g[1], s[2] - mean_g[2])) for s in gyro_samples)
    if max_dev > max_gyro_dev:
        raise CalibrationMathError(
            "not_stationary",
            f"Gyroscope motion spike detected (max deviation {max_dev:.5f} > {max_gyro_dev:.5f} rad/s)",
        )

    a_std = (0.0, 0.0, 0.0)
    if accel_samples is not None:
        if len(accel_samples) < min_samples:
            raise CalibrationMathError(
                "insufficient_samples",
                f"Need at least {min_samples} accelerometer samples for stillness check, got {len(accel_samples)}",
            )
        mean_a = _mean_vec3(accel_samples)
        a_std = _axis_std(accel_samples, mean_a)
        if max(a_std) > max_accel_std:
            raise CalibrationMathError(
                "not_stationary",
                f"Accelerometer not stationary (max axis std {max(a_std):.4f} > {max_accel_std:.4f} m/s^2)",
            )

    bias_norm = _vec_norm(mean_g)
    if bias_norm >= max_bias_norm:
        raise CalibrationMathError(
            "bias_out_of_range",
            f"Gyroscope bias norm {bias_norm:.5f} rad/s >= limit {max_bias_norm:.5f} rad/s",
        )

    # Standard error of the bias estimate: RMS post-cal residual / sqrt(N).
    rms_sq = sum(
        (s[0] - mean_g[0]) ** 2 + (s[1] - mean_g[1]) ** 2 + (s[2] - mean_g[2]) ** 2
        for s in gyro_samples
    ) / len(gyro_samples)
    post_cal_residual = math.sqrt(rms_sq / len(gyro_samples))
    if post_cal_residual >= max_post_cal_residual:
        raise CalibrationMathError(
            "residual_too_high",
            f"Post-calibration residual {post_cal_residual:.5f} rad/s >= limit {max_post_cal_residual:.5f} rad/s",
        )

    return GyroBiasResult(
        offset=mean_g,
        bias_norm=bias_norm,
        post_cal_residual=post_cal_residual,
        gyro_std=g_std,
        accel_std=a_std,
        sample_count=len(gyro_samples),
    )


# --- 2. Accelerometer 6-Face & Reduced-Pose Solver ---


@dataclass(frozen=True)
class AccelCalResult:
    """Result of 6-face or conditioned reduced-pose accelerometer calibration."""

    offset: Vector3
    scale: Vector3
    pose_residuals: tuple[float, ...]
    max_residual: float
    pose_count: int
    reduced_mode: bool
    worst_sensitivity: float | None = None


def _normalize_pose_means(
    poses: Sequence[Sequence[Vector3]] | Mapping[str, Sequence[Vector3] | Vector3],
) -> list[Vector3]:
    items: Sequence[Sequence[Vector3] | Vector3]
    if isinstance(poses, Mapping):
        items = list(poses.values())
    else:
        items = poses
    means: list[Vector3] = []
    for entry in items:
        if (
            len(entry) == 3
            and isinstance(entry[0], (int, float))
            and isinstance(entry[1], (int, float))
            and isinstance(entry[2], (int, float))
        ):
            means.append((float(entry[0]), float(entry[1]), float(entry[2])))
        else:
            means.append(_mean_vec3(entry))  # type: ignore[arg-type]
    return means


def _init_6face_params(means: Sequence[Vector3], g0: float) -> tuple[list[float], list[float]]:
    b0 = [0.0, 0.0, 0.0]
    s0 = [1.0, 1.0, 1.0]
    for axis in range(3):
        vals = [m[axis] for m in means]
        v_max = max(vals)
        v_min = min(vals)
        b0[axis] = 0.5 * (v_max + v_min)
        half_span = 0.5 * (v_max - v_min)
        if half_span > 1.0:
            s0[axis] = max(0.5, min(2.0, g0 / half_span))
    return b0, s0


def _fit_accel_lm_6face(means: Sequence[Vector3], g0: float) -> tuple[Vector3, Vector3]:
    b, s = _init_6face_params(means, g0)
    lam = 1e-3

    def eval_res_jac(bv: list[float], sv: list[float]) -> tuple[list[float], list[list[float]], float]:
        res: list[float] = []
        jac: list[list[float]] = []
        cost = 0.0
        for a in means:
            u = (sv[0] * (a[0] - bv[0]), sv[1] * (a[1] - bv[1]), sv[2] * (a[2] - bv[2]))
            n = max(1e-9, _vec_norm(u))
            r = n - g0
            res.append(r)
            cost += r * r
            jac.append(
                [
                    -(u[0] * sv[0]) / n,
                    -(u[1] * sv[1]) / n,
                    -(u[2] * sv[2]) / n,
                    (u[0] * (a[0] - bv[0])) / n,
                    (u[1] * (a[1] - bv[1])) / n,
                    (u[2] * (a[2] - bv[2])) / n,
                ]
            )
        return res, jac, cost

    res, jac, cost = eval_res_jac(b, s)
    for _ in range(50):
        jtj = [[0.0] * 6 for _ in range(6)]
        jtr = [0.0] * 6
        for k, row in enumerate(jac):
            rk = res[k]
            for i in range(6):
                jtr[i] += row[i] * rk
                for j in range(6):
                    jtj[i][j] += row[i] * row[j]
        for i in range(6):
            jtj[i][i] += lam * max(1e-6, jtj[i][i])
        try:
            delta = _solve_linear(jtj, [-v for v in jtr])
        except CalibrationMathError:
            lam *= 10.0
            continue
        b_try = [b[i] + delta[i] for i in range(3)]
        s_try = [s[i] + delta[i + 3] for i in range(3)]
        res_try, jac_try, cost_try = eval_res_jac(b_try, s_try)
        if cost_try < cost:
            b, s = b_try, s_try
            res, jac, cost = res_try, jac_try, cost_try
            lam = max(1e-9, lam * 0.3)
            if math.sqrt(sum(d * d for d in delta)) < 1e-9:
                break
        else:
            lam = min(1e6, lam * 5.0)
    return (b[0], b[1], b[2]), (s[0], s[1], s[2])


def _fit_accel_lm_offset_only(means: Sequence[Vector3], g0: float) -> tuple[Vector3, float]:
    b = [0.0, 0.0, 0.0]
    lam = 1e-3

    def eval_res_jac(bv: list[float]) -> tuple[list[float], list[list[float]], float]:
        res: list[float] = []
        jac: list[list[float]] = []
        cost = 0.0
        for a in means:
            u = (a[0] - bv[0], a[1] - bv[1], a[2] - bv[2])
            n = max(1e-9, _vec_norm(u))
            r = n - g0
            res.append(r)
            cost += r * r
            jac.append([-u[0] / n, -u[1] / n, -u[2] / n])
        return res, jac, cost

    res, jac, cost = eval_res_jac(b)
    for _ in range(50):
        jtj = [[0.0] * 3 for _ in range(3)]
        jtr = [0.0] * 3
        for k, row in enumerate(jac):
            rk = res[k]
            for i in range(3):
                jtr[i] += row[i] * rk
                for j in range(3):
                    jtj[i][j] += row[i] * row[j]
        jtj_damped = [list(r) for r in jtj]
        for i in range(3):
            jtj_damped[i][i] += lam * max(1e-6, jtj_damped[i][i])
        try:
            delta = _solve_linear(jtj_damped, [-v for v in jtr])
        except CalibrationMathError:
            lam *= 10.0
            continue
        b_try = [b[i] + delta[i] for i in range(3)]
        res_try, jac_try, cost_try = eval_res_jac(b_try)
        if cost_try < cost:
            b = b_try
            res, jac, cost = res_try, jac_try, cost_try
            lam = max(1e-9, lam * 0.3)
            if math.sqrt(sum(d * d for d in delta)) < 1e-9:
                break
        else:
            lam = min(1e6, lam * 5.0)

    # Conditioning: worst-axis offset sensitivity = 1 / sqrt(lambda_min(J^T J)).
    jtj_final = [[0.0] * 3 for _ in range(3)]
    for row in jac:
        for i in range(3):
            for j in range(3):
                jtj_final[i][j] += row[i] * row[j]
    eig_min, vec_min = _sym3_min_eigen(jtj_final)
    if eig_min <= 1e-12:
        sensitivity = float("inf")
    else:
        sensitivity = 1.0 / math.sqrt(eig_min)

    weak_axis = max(range(3), key=lambda idx: abs(vec_min[idx]))
    _ = weak_axis  # returned via helper below if needed
    return (b[0], b[1], b[2]), sensitivity


def _weak_axis_suggestion(means: Sequence[Vector3], offset: Vector3) -> tuple[int, str]:
    jtj = [[0.0] * 3 for _ in range(3)]
    for a in means:
        u = (a[0] - offset[0], a[1] - offset[1], a[2] - offset[2])
        n = max(1e-9, _vec_norm(u))
        row = (-u[0] / n, -u[1] / n, -u[2] / n)
        for i in range(3):
            for j in range(3):
                jtj[i][j] += row[i] * row[j]
    _, vec_min = _sym3_min_eigen(jtj)
    weak_axis = max(range(3), key=lambda idx: abs(vec_min[idx]))
    pose_names = ("nose_down or nose_up (X axis)", "left or right (Y axis)", "level or back (Z axis)")
    return weak_axis, pose_names[weak_axis]


def solve_accel_6face(
    poses: Sequence[Sequence[Vector3]] | Mapping[str, Sequence[Vector3] | Vector3],
    *,
    g0: float = STANDARD_GRAVITY,
    max_residual: float = DEFAULT_ACCEL_MAX_RESIDUAL_M_S2,
    scale_min: float = DEFAULT_ACCEL_SCALE_MIN,
    scale_max: float = DEFAULT_ACCEL_SCALE_MAX,
    max_sensitivity: float = DEFAULT_ACCEL_MAX_SENSITIVITY,
) -> AccelCalResult:
    """Fits accelerometer offset and scale (6+ poses) or offset-only (3-5 conditioned poses)."""
    means = _normalize_pose_means(poses)
    n_poses = len(means)
    if n_poses < 3:
        raise CalibrationMathError(
            "insufficient_poses",
            f"Need at least 3 poses for reduced calibration or 6 for full calibration, got {n_poses}",
        )

    reduced_mode = n_poses < 6
    sensitivity: float | None = None

    if reduced_mode:
        offset, sensitivity = _fit_accel_lm_offset_only(means, g0)
        scale = (1.0, 1.0, 1.0)
        if not math.isfinite(sensitivity) or sensitivity > max_sensitivity:
            _, suggestion = _weak_axis_suggestion(means, offset)
            raise CalibrationMathError(
                "poor_conditioning",
                f"Reduced pose set is badly conditioned (worst-axis sensitivity {sensitivity:.2f} > "
                f"{max_sensitivity:.2f}); add a {suggestion} pose",
            )
    else:
        offset, scale = _fit_accel_lm_6face(means, g0)
        for idx, axis_name in enumerate(("X", "Y", "Z")):
            if not (scale_min <= scale[idx] <= scale_max):
                raise CalibrationMathError(
                    "scale_out_of_range",
                    f"Fitted {axis_name} scale {scale[idx]:.4f} is outside [{scale_min:.2f}, {scale_max:.2f}]",
                )

    residuals: list[float] = []
    for a in means:
        u = (
            scale[0] * (a[0] - offset[0]),
            scale[1] * (a[1] - offset[1]),
            scale[2] * (a[2] - offset[2]),
        )
        residuals.append(abs(_vec_norm(u) - g0))

    max_res = max(residuals)
    if max_res >= max_residual:
        raise CalibrationMathError(
            "residual_too_high",
            f"Max accelerometer pose residual {max_res:.4f} m/s^2 >= limit {max_residual:.4f} m/s^2",
        )

    return AccelCalResult(
        offset=offset,
        scale=scale,
        pose_residuals=tuple(residuals),
        max_residual=max_res,
        pose_count=n_poses,
        reduced_mode=reduced_mode,
        worst_sensitivity=sensitivity,
    )


# --- 3. Board Alignment (TRIAD & Level-Only) ---


@dataclass(frozen=True)
class BoardAlignmentResult:
    """Result of board-to-body fine trim alignment."""

    trim_roll_deg: float
    trim_pitch_deg: float
    trim_yaw_deg: float
    nose_down_pitch_deg: float | None
    matched_board_rot: int
    matched_board_rot_name: str
    level_only: bool


def solve_board_alignment(
    level_samples: Sequence[Vector3] | Vector3,
    nose_down_samples: Sequence[Vector3] | Vector3 | None = None,
    *,
    current_board_rot: int = 0,
    level_only: bool = False,
    min_pitch_deg: float = DEFAULT_ALIGN_MIN_PITCH_DEG,
    max_trim_deg: float = DEFAULT_ALIGN_MAX_TRIM_DEG,
) -> BoardAlignmentResult:
    """Computes SENS_TRIM_{ROLL,PITCH,YAW} from level (+ nose-down in TRIAD mode) poses.

    Input samples must be calibrated board-frame accelerometer vectors (after inverting
    any active CAL_ACC_* and SENS_TRIM_*).
    """
    if current_board_rot not in SENS_BOARD_ROT_MATRICES:
        raise CalibrationMathError(
            "invalid_board_rot",
            f"Unknown SENS_BOARD_ROT value {current_board_rot}",
        )

    level_mean = _normalize_pose_means([level_samples])[0]
    z_b = _vec_normalize((-level_mean[0], -level_mean[1], -level_mean[2]))

    if level_only:
        roll_deg = math.degrees(math.atan2(z_b[1], z_b[2]))
        pitch_deg = math.degrees(math.atan2(-z_b[0], math.sqrt(z_b[1] * z_b[1] + z_b[2] * z_b[2])))
        yaw_deg = 0.0
        if abs(roll_deg) > max_trim_deg or abs(pitch_deg) > max_trim_deg:
            raise CalibrationMathError(
                "trim_out_of_range",
                f"Level-only trim ({roll_deg:.2f}, {pitch_deg:.2f}) deg exceeds +/-{max_trim_deg:.1f} deg; "
                "fix physical mounting or SENS_BOARD_ROT",
            )
        cur_name, _ = SENS_BOARD_ROT_MATRICES[current_board_rot]
        return BoardAlignmentResult(
            trim_roll_deg=roll_deg,
            trim_pitch_deg=pitch_deg,
            trim_yaw_deg=yaw_deg,
            nose_down_pitch_deg=None,
            matched_board_rot=current_board_rot,
            matched_board_rot_name=cur_name,
            level_only=True,
        )

    if nose_down_samples is None:
        raise CalibrationMathError(
            "missing_nose_down",
            "Full TRIAD board alignment requires a nose_down pose (or use level_only=True)",
        )

    nd_mean = _normalize_pose_means([nose_down_samples])[0]
    u = _vec_normalize((-nd_mean[0], -nd_mean[1], -nd_mean[2]))

    proj_z = _vec_dot(u, z_b)
    x_temp = (u[0] - proj_z * z_b[0], u[1] - proj_z * z_b[1], u[2] - proj_z * z_b[2])
    sin_theta = _vec_norm(x_temp)
    pitch_tilt_deg = math.degrees(math.atan2(sin_theta, proj_z))
    if pitch_tilt_deg < min_pitch_deg:
        raise CalibrationMathError(
            "insufficient_pitch_tilt",
            f"Nose-down pitch tilt {pitch_tilt_deg:.1f} deg is below {min_pitch_deg:.1f} deg; "
            "side-lean amplifies into yaw error (~delta_phi / sin(theta))",
        )

    x_b = _vec_normalize(x_temp)
    y_b = _vec_normalize(_vec_cross(z_b, x_b))
    # Rows of R_board_to_body are the body axes expressed in the board frame.
    r_board_to_body: Matrix3 = (x_b, y_b, z_b)

    # Check if a different SENS_BOARD_ROT gives a strictly smaller residual rotation.
    _, r_cur = SENS_BOARD_ROT_MATRICES[current_board_rot]
    r_total = _mat3_mul(r_board_to_body, r_cur)
    cur_angle = _rotation_angle_rad(r_board_to_body)

    best_rot = current_board_rot
    best_name, _ = SENS_BOARD_ROT_MATRICES[current_board_rot]
    best_angle = cur_angle

    for rot_val, (rot_name, r_cand) in SENS_BOARD_ROT_MATRICES.items():
        r_rem = _mat3_mul(r_total, _mat3_transpose(r_cand))
        angle = _rotation_angle_rad(r_rem)
        if angle + 1e-4 < best_angle:
            best_angle = angle
            best_rot = rot_val
            best_name = rot_name

    if best_rot != current_board_rot:
        raise CalibrationMathError(
            "wrong_board_rotation",
            f"SENS_BOARD_ROT={best_name} ({best_rot}) gives a smaller residual "
            f"({math.degrees(best_angle):.2f} deg vs {math.degrees(cur_angle):.2f} deg); "
            f"set SENS_BOARD_ROT={best_name} and recalibrate IMU",
        )

    roll_deg, pitch_deg, yaw_deg = _euler_deg_from_matrix(r_board_to_body)
    if abs(roll_deg) > max_trim_deg or abs(pitch_deg) > max_trim_deg or abs(yaw_deg) > max_trim_deg:
        raise CalibrationMathError(
            "trim_out_of_range",
            f"Residual trim ({roll_deg:.2f}, {pitch_deg:.2f}, {yaw_deg:.2f}) deg exceeds "
            f"+/-{max_trim_deg:.1f} deg; fix physical mounting or SENS_BOARD_ROT",
        )

    return BoardAlignmentResult(
        trim_roll_deg=roll_deg,
        trim_pitch_deg=pitch_deg,
        trim_yaw_deg=yaw_deg,
        nose_down_pitch_deg=pitch_tilt_deg,
        matched_board_rot=current_board_rot,
        matched_board_rot_name=best_name,
        level_only=False,
    )
