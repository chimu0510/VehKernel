# SPDX-License-Identifier: GPL-3.0-or-later
"""Pure-Python 3D magnetometer ellipsoid solver and octant tracker (ADR-0030, spec 0019).

Standard library only (zero ROS2 or numpy imports).
Matches tools/log/mag_cal.py's axis-aligned 3D ellipsoid math:
  (m - b)^T diag(s)^2 (m - b) = R^2
  y_cal = S * (y_raw - b)
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

Vector3 = tuple[float, float, float]

# Default acceptance gates (spec 0019 / issue #243)
DEFAULT_MIN_OCTANTS = 6
DEFAULT_MIN_SAMPLES_PER_OCTANT = 5
DEFAULT_MAX_RMS_FRACTION = 0.05  # < 5% of mean radius
DEFAULT_MIN_SCALE_HARD = 0.5
DEFAULT_MAX_SCALE_HARD = 2.0
DEFAULT_MIN_SCALE_PASS = 0.7
DEFAULT_MAX_SCALE_PASS = 1.4
DEFAULT_MIN_FIELD_UT = 20.0
DEFAULT_MAX_FIELD_UT = 70.0


class MagCalibrationError(ValueError):
    """Raised when magnetometer samples fail fitting or acceptance gates."""

    def __init__(self, code: str, message: str) -> None:
        self.code = code
        super().__init__(message)


@dataclass(frozen=True)
class OctantStatus:
    """Snapshot of 3D octant coverage around the running bounding-box midpoint."""

    counts: tuple[int, int, int, int, int, int, int, int]
    covered_count: int
    min_samples_per_octant: int
    total_samples: int
    midpoint: Vector3

    @property
    def progress(self) -> float:
        """Fraction of the 8 octants that meet min_samples_per_octant."""
        return self.covered_count / 8.0


class OctantCoverageTracker:
    """Tracks live 3D sample distribution across all 8 octants.

    Octant membership is evaluated relative to the current bounding-box
    midpoint (min + max) / 2 across all samples seen so far, so hard-iron
    offsets do not skew octant assignment.
    """

    def __init__(self, min_samples_per_octant: int = DEFAULT_MIN_SAMPLES_PER_OCTANT) -> None:
        if min_samples_per_octant < 1:
            raise ValueError("min_samples_per_octant must be >= 1")
        self.min_samples_per_octant = min_samples_per_octant
        self._samples: list[Vector3] = []
        self._min = [math.inf, math.inf, math.inf]
        self._max = [-math.inf, -math.inf, -math.inf]

    @property
    def samples(self) -> list[Vector3]:
        return list(self._samples)

    def add_sample(self, sample: Vector3) -> None:
        x, y, z = float(sample[0]), float(sample[1]), float(sample[2])
        self._samples.append((x, y, z))
        if x < self._min[0]:
            self._min[0] = x
        if y < self._min[1]:
            self._min[1] = y
        if z < self._min[2]:
            self._min[2] = z
        if x > self._max[0]:
            self._max[0] = x
        if y > self._max[1]:
            self._max[1] = y
        if z > self._max[2]:
            self._max[2] = z

    def add_samples(self, samples: Sequence[Vector3]) -> None:
        for s in samples:
            self.add_sample(s)

    def midpoint(self) -> Vector3:
        if not self._samples:
            return (0.0, 0.0, 0.0)
        return (
            0.5 * (self._min[0] + self._max[0]),
            0.5 * (self._min[1] + self._max[1]),
            0.5 * (self._min[2] + self._max[2]),
        )

    def status(self) -> OctantStatus:
        mid = self.midpoint()
        counts = [0] * 8
        for x, y, z in self._samples:
            idx = (1 if x >= mid[0] else 0) | (2 if y >= mid[1] else 0) | (4 if z >= mid[2] else 0)
            counts[idx] += 1
        covered = sum(1 for c in counts if c >= self.min_samples_per_octant)
        return OctantStatus(
            counts=(
                counts[0],
                counts[1],
                counts[2],
                counts[3],
                counts[4],
                counts[5],
                counts[6],
                counts[7],
            ),
            covered_count=covered,
            min_samples_per_octant=self.min_samples_per_octant,
            total_samples=len(self._samples),
            midpoint=mid,
        )


@dataclass(frozen=True)
class MagFitResult:
    """Result of a validated 3D axis-aligned ellipsoid fit."""

    offset: Vector3
    scale: Vector3
    semi_axes: Vector3
    mean_radius_ut: float
    rms_error_ut: float
    rms_error_fraction: float
    octant_status: OctantStatus

    def to_params(self) -> dict[str, float]:
        """Returns MCU CAL_MAG_* parameter dictionary."""
        return {
            "CAL_MAG_XOFF": self.offset[0],
            "CAL_MAG_YOFF": self.offset[1],
            "CAL_MAG_ZOFF": self.offset[2],
            "CAL_MAG_XSCALE": self.scale[0],
            "CAL_MAG_YSCALE": self.scale[1],
            "CAL_MAG_ZSCALE": self.scale[2],
        }


def _solve_linear_system(a_mat: list[list[float]], b_vec: list[float]) -> list[float]:
    """Solves A x = b using Gaussian elimination with partial pivoting."""
    n = len(b_vec)
    aug = [row[:] + [b_vec[i]] for i, row in enumerate(a_mat)]

    for col in range(n):
        max_row = max(range(col, n), key=lambda r: abs(aug[r][col]))
        if abs(aug[max_row][col]) < 1e-12:
            raise MagCalibrationError("singular_fit", "Singular matrix in 3D ellipsoid fit")
        aug[col], aug[max_row] = aug[max_row], aug[col]

        pivot = aug[col][col]
        for row in range(col + 1, n):
            factor = aug[row][col] / pivot
            for j in range(col, n + 1):
                aug[row][j] -= factor * aug[col][j]

    x = [0.0] * n
    for i in range(n - 1, -1, -1):
        s = sum(aug[i][j] * x[j] for j in range(i + 1, n))
        x[i] = (aug[i][n] - s) / aug[i][i]
    return x


def fit_ellipsoid_3d(
    raw_xyz: Sequence[Vector3],
) -> tuple[Vector3, Vector3, Vector3, float]:
    """Fits x^2 + A y^2 + B z^2 + C x + D y + E z + F = 0 by linear least squares.

    Returns:
        (offset, scale, semi_axes, mean_radius_ut)
    """
    if len(raw_xyz) < 9:
        raise MagCalibrationError(
            "insufficient_samples",
            f"Need at least 9 samples for 3D ellipsoid fit, got {len(raw_xyz)}",
        )

    p = [[0.0] * 6 for _ in range(6)]
    q = [0.0] * 6

    for x, y, z in raw_xyz:
        row = [y * y, z * z, x, y, z, 1.0]
        v = -(x * x)
        for r in range(6):
            q[r] += row[r] * v
            for c in range(6):
                p[r][c] += row[r] * row[c]

    u = _solve_linear_system(p, q)
    a_param, b_param, c_param, d_param, e_param, f_param = u

    if a_param <= 0.0 or b_param <= 0.0:
        raise MagCalibrationError(
            "non_ellipsoid",
            f"Fitted surface is not an ellipsoid (A={a_param:.4e}, B={b_param:.4e})",
        )

    k = (
        (c_param * c_param) / 4.0
        + (d_param * d_param) / (4.0 * a_param)
        + (e_param * e_param) / (4.0 * b_param)
        - f_param
    )
    if k <= 0.0:
        raise MagCalibrationError(
            "degenerate_ellipsoid",
            f"Fitted ellipsoid is degenerate (K={k:.4e} <= 0)",
        )

    x0 = -c_param / 2.0
    y0 = -d_param / (2.0 * a_param)
    z0 = -e_param / (2.0 * b_param)
    semi_a = math.sqrt(k)
    semi_b = math.sqrt(k / a_param)
    semi_c = math.sqrt(k / b_param)

    mean_r = (semi_a + semi_b + semi_c) / 3.0
    scale_x = mean_r / semi_a
    scale_y = mean_r / semi_b
    scale_z = mean_r / semi_c

    return (x0, y0, z0), (scale_x, scale_y, scale_z), (semi_a, semi_b, semi_c), mean_r


def solve_mag_3d(
    raw_samples: Sequence[Vector3],
    *,
    min_octants: int = DEFAULT_MIN_OCTANTS,
    min_samples_per_octant: int = DEFAULT_MIN_SAMPLES_PER_OCTANT,
    max_rms_fraction: float = DEFAULT_MAX_RMS_FRACTION,
    min_scale: float = DEFAULT_MIN_SCALE_PASS,
    max_scale: float = DEFAULT_MAX_SCALE_PASS,
    min_field_ut: float = DEFAULT_MIN_FIELD_UT,
    max_field_ut: float = DEFAULT_MAX_FIELD_UT,
) -> MagFitResult:
    """Fits a 3D axis-aligned ellipsoid to raw board-frame mag samples and enforces acceptance gates.

    Acceptance gates:
    - Octant coverage: >= min_octants (default 6/8) with >= min_samples_per_octant each.
    - Scale factors within [min_scale, max_scale] (default [0.7, 1.4], always within [0.5, 2.0]).
    - RMS radius fit error < max_rms_fraction (default 5% of mean radius).
    - Calibrated field magnitude within [min_field_ut, max_field_ut] (default [20, 70] uT).
    """
    tracker = OctantCoverageTracker(min_samples_per_octant=min_samples_per_octant)
    tracker.add_samples(raw_samples)
    oct_status = tracker.status()

    if oct_status.covered_count < min_octants:
        raise MagCalibrationError(
            "insufficient_octant_coverage",
            f"Covered {oct_status.covered_count}/8 octants (need >= {min_octants} with "
            f">= {min_samples_per_octant} samples each)",
        )

    offset, scale, semi_axes, mean_r = fit_ellipsoid_3d(raw_samples)

    for axis_name, s_val in zip(("X", "Y", "Z"), scale):
        if not (DEFAULT_MIN_SCALE_HARD <= s_val <= DEFAULT_MAX_SCALE_HARD):
            raise MagCalibrationError(
                "scale_out_of_hard_bounds",
                f"{axis_name} scale {s_val:.4f} is outside MCU parameter bounds "
                f"[{DEFAULT_MIN_SCALE_HARD}, {DEFAULT_MAX_SCALE_HARD}]",
            )
        if not (min_scale <= s_val <= max_scale):
            raise MagCalibrationError(
                "scale_out_of_range",
                f"{axis_name} scale {s_val:.4f} is outside acceptance range [{min_scale}, {max_scale}]",
            )

    if not (min_field_ut <= mean_r <= max_field_ut):
        raise MagCalibrationError(
            "field_magnitude_out_of_range",
            f"Calibrated field magnitude {mean_r:.2f} uT is outside expected Earth range "
            f"[{min_field_ut}, {max_field_ut}] uT",
        )

    sq_err_sum = 0.0
    for rx, ry, rz in raw_samples:
        cx = (rx - offset[0]) * scale[0]
        cy = (ry - offset[1]) * scale[1]
        cz = (rz - offset[2]) * scale[2]
        norm = math.sqrt(cx * cx + cy * cy + cz * cz)
        diff = norm - mean_r
        sq_err_sum += diff * diff
    rms_ut = math.sqrt(sq_err_sum / len(raw_samples))
    rms_frac = rms_ut / mean_r if mean_r > 0.0 else math.inf

    if rms_frac >= max_rms_fraction:
        raise MagCalibrationError(
            "fit_residual_too_high",
            f"RMS radius fit error {rms_frac * 100.0:.2f}% ({rms_ut:.2f} uT) exceeds "
            f"limit {max_rms_fraction * 100.0:.1f}%",
        )

    return MagFitResult(
        offset=offset,
        scale=scale,
        semi_axes=semi_axes,
        mean_radius_ut=mean_r,
        rms_error_ut=rms_ut,
        rms_error_fraction=rms_frac,
        octant_status=oct_status,
    )
