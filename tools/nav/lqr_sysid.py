#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""System identification and LQR path-tracking evaluation tool (Spec 0020, #247).

Pure Python 3.10+ standard-library tool for:
- Fitting first-order plus dead-time (FOPDT) actuator models from velocity or
  yaw-rate step-response logs.
- Evaluating closed-loop LQR path-tracking metrics from `/vehkernel/lqr_debug`
  CSV or JSONL records.
"""

from __future__ import annotations

import argparse
from bisect import bisect_right
from collections.abc import Mapping, Sequence
import csv
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import statistics
import sys
from typing import Any

LQR_DEBUG_FIELDS: tuple[str, ...] = (
    "t",
    "e_y",
    "e_theta",
    "kappa_ref",
    "v_cmd",
    "w_ff",
    "w_fb",
    "w_cmd",
    "segment_index",
    "segment_reverse",
)


@dataclass(frozen=True)
class StepSample:
    """Single timestamped setpoint and measurement sample for step identification."""

    t: float
    cmd: float
    meas: float


@dataclass(frozen=True)
class FirstOrderFitResult:
    """Identified first-order plus dead-time (FOPDT) step-response model.

    Model:
        y(t) = y0                                                for t <  t0 + L
        y(t) = y0 + K * du * (1 - exp(-(t - t0 - L) / tau))      for t >= t0 + L

    Attributes:
        tau: First-order time constant in seconds.
        dead_time: Transport/actuator dead time L in seconds.
        dc_gain: Steady-state gain K = (y_ss - y0) / du.
        rmse: Root-mean-square fit residual over post-step samples (t >= t0).
        steady_state_error: Signed steady-state error u_final - (y0 + K * du).
        sample_count: Total number of input samples provided.
        step_time: Detected or supplied step onset timestamp t0 in seconds.
        initial_output: Pre-step baseline measurement y0.
        step_amplitude: Step change du = u_post - u_pre in command units.
    """

    tau: float
    dead_time: float
    dc_gain: float
    rmse: float
    steady_state_error: float
    sample_count: int
    step_time: float
    initial_output: float
    step_amplitude: float


@dataclass(frozen=True)
class LqrDebugRecord:
    """Single `/vehkernel/lqr_debug` diagnostic sample."""

    t: float
    e_y: float
    e_theta: float
    kappa_ref: float
    v_cmd: float
    w_ff: float
    w_fb: float
    w_cmd: float
    segment_index: int
    segment_reverse: bool


@dataclass(frozen=True)
class TrackingMetrics:
    """Closed-loop LQR path-tracking performance metrics."""

    sample_count: int
    duration_s: float
    lateral_rms_m: float
    lateral_max_abs_m: float
    heading_rms_rad: float
    heading_max_abs_rad: float
    settling_time_s: float | None
    feedforward_ratio: float
    cusp_transitions: int


def _require_finite(value: Any, field: str, row_label: str = "") -> float:
    """Convert value to a finite float or raise ValueError."""
    try:
        result = float(value)
    except (TypeError, ValueError) as exc:
        prefix = f"{row_label}: " if row_label else ""
        raise ValueError(f"{prefix}invalid float for '{field}': {value!r}") from exc
    if not math.isfinite(result):
        prefix = f"{row_label}: " if row_label else ""
        raise ValueError(f"{prefix}non-finite float for '{field}': {value!r}")
    return result


def _parse_int(value: Any, field: str, row_label: str = "") -> int:
    """Convert value to an int (rejecting booleans and non-integer floats)."""
    prefix = f"{row_label}: " if row_label else ""
    if isinstance(value, bool):
        raise ValueError(f"{prefix}invalid integer for '{field}': {value!r}")
    if isinstance(value, int):
        return value
    if isinstance(value, float):
        if math.isfinite(value) and value.is_integer():
            return int(value)
        raise ValueError(f"{prefix}invalid integer for '{field}': {value!r}")
    if isinstance(value, str):
        text = value.strip()
        try:
            return int(text)
        except ValueError:
            try:
                as_float = float(text)
            except ValueError as exc:
                raise ValueError(f"{prefix}invalid integer for '{field}': {value!r}") from exc
            if math.isfinite(as_float) and as_float.is_integer():
                return int(as_float)
            raise ValueError(f"{prefix}invalid integer for '{field}': {value!r}") from None
    raise ValueError(f"{prefix}invalid integer for '{field}': {value!r}")


def _parse_bool(value: Any, field: str, row_label: str = "") -> bool:
    """Parse a boolean from bool, int (0/1), or standard string tokens."""
    prefix = f"{row_label}: " if row_label else ""
    if isinstance(value, bool):
        return value
    if isinstance(value, int) and value in (0, 1):
        return bool(value)
    if isinstance(value, str):
        token = value.strip().lower()
        if token in ("true", "1", "yes"):
            return True
        if token in ("false", "0", "no"):
            return False
    raise ValueError(f"{prefix}invalid boolean for '{field}': {value!r}")


def _detect_format(path: Path, text: str) -> str:
    """Determine input format ('csv', 'jsonl', or 'json') from extension or content."""
    suffix = path.suffix.lower()
    if suffix == ".csv":
        return "csv"
    if suffix in (".jsonl", ".ndjson"):
        return "jsonl"
    stripped = text.lstrip()
    if suffix == ".json":
        return "json" if stripped.startswith("[") else "jsonl"
    if stripped.startswith("{"):
        return "jsonl"
    if stripped.startswith("["):
        return "json"
    return "csv"


def _read_rows(path: Path | str) -> list[tuple[str, dict[str, Any]]]:
    """Read structured rows from a CSV, JSONL, or JSON-array file."""
    file_path = Path(path)
    text = file_path.read_text(encoding="utf-8")
    if not text.strip():
        raise ValueError(f"{file_path}: input file is empty")

    fmt = _detect_format(file_path, text)
    rows: list[tuple[str, dict[str, Any]]] = []

    if fmt == "csv":
        lines = [line for line in text.splitlines() if line.strip()]
        if not lines:
            raise ValueError(f"{file_path}: input file is empty")
        reader = csv.DictReader(lines)
        if not reader.fieldnames:
            raise ValueError(f"{file_path}: missing CSV header row")
        clean_fields = [f.strip() if f is not None else "" for f in reader.fieldnames]
        reader.fieldnames = clean_fields
        for idx, raw_row in enumerate(reader, start=2):
            if None in raw_row:
                raise ValueError(f"{file_path}:{idx}: extra columns beyond CSV header")
            cleaned = {k: (v.strip() if isinstance(v, str) else v) for k, v in raw_row.items() if k}
            rows.append((f"{file_path}:{idx}", cleaned))
    elif fmt == "jsonl":
        for line_no, line in enumerate(text.splitlines(), start=1):
            stripped = line.strip()
            if not stripped:
                continue
            try:
                obj = json.loads(stripped)
            except json.JSONDecodeError as exc:
                raise ValueError(f"{file_path}:{line_no}: malformed JSON: {exc.msg}") from exc
            if not isinstance(obj, dict):
                raise ValueError(f"{file_path}:{line_no}: expected a JSON object per line")
            rows.append((f"{file_path}:{line_no}", obj))
    else:
        try:
            payload = json.loads(text)
        except json.JSONDecodeError as exc:
            raise ValueError(f"{file_path}: malformed JSON: {exc.msg}") from exc
        if not isinstance(payload, list):
            raise ValueError(f"{file_path}: expected a JSON array of objects")
        for idx, obj in enumerate(payload, start=1):
            if not isinstance(obj, dict):
                raise ValueError(f"{file_path}[{idx}]: expected a JSON object")
            rows.append((f"{file_path}[{idx}]", obj))

    if not rows:
        raise ValueError(f"{file_path}: no data rows found")
    return rows


def load_step_samples(
    path: Path | str,
    *,
    t_col: str = "t",
    cmd_col: str = "cmd",
    meas_col: str = "meas",
) -> list[StepSample]:
    """Load `(t, cmd, meas)` step-response samples from a CSV or JSONL file."""
    rows = _read_rows(path)
    required = (t_col, cmd_col, meas_col)
    samples: list[StepSample] = []
    for label, row in rows:
        missing = [col for col in required if col not in row or row[col] in (None, "")]
        if missing:
            raise ValueError(f"{label}: missing required field(s): {', '.join(missing)}")
        samples.append(
            StepSample(
                t=_require_finite(row[t_col], t_col, label),
                cmd=_require_finite(row[cmd_col], cmd_col, label),
                meas=_require_finite(row[meas_col], meas_col, label),
            )
        )
    return samples


def load_tracking_records(path: Path | str) -> list[LqrDebugRecord]:
    """Load `/vehkernel/lqr_debug` records from a CSV or JSONL file."""
    rows = _read_rows(path)
    records: list[LqrDebugRecord] = []
    for label, row in rows:
        missing = [col for col in LQR_DEBUG_FIELDS if col not in row or row[col] in (None, "")]
        if missing:
            raise ValueError(f"{label}: missing required field(s): {', '.join(missing)}")
        records.append(_coerce_tracking_record(row, label))
    return records


def _coerce_tracking_record(item: LqrDebugRecord | Mapping[str, Any], label: str = "") -> LqrDebugRecord:
    """Convert an LqrDebugRecord or mapping into a validated LqrDebugRecord."""
    if isinstance(item, LqrDebugRecord):
        _require_finite(item.t, "t", label)
        _require_finite(item.e_y, "e_y", label)
        _require_finite(item.e_theta, "e_theta", label)
        _require_finite(item.kappa_ref, "kappa_ref", label)
        _require_finite(item.v_cmd, "v_cmd", label)
        _require_finite(item.w_ff, "w_ff", label)
        _require_finite(item.w_fb, "w_fb", label)
        _require_finite(item.w_cmd, "w_cmd", label)
        return item

    if not isinstance(item, Mapping):
        raise ValueError(f"{label}: expected LqrDebugRecord or mapping, got {type(item).__name__}")

    missing = [col for col in LQR_DEBUG_FIELDS if col not in item or item[col] in (None, "")]
    if missing:
        prefix = f"{label}: " if label else ""
        raise ValueError(f"{prefix}missing required field(s): {', '.join(missing)}")

    return LqrDebugRecord(
        t=_require_finite(item["t"], "t", label),
        e_y=_require_finite(item["e_y"], "e_y", label),
        e_theta=_require_finite(item["e_theta"], "e_theta", label),
        kappa_ref=_require_finite(item["kappa_ref"], "kappa_ref", label),
        v_cmd=_require_finite(item["v_cmd"], "v_cmd", label),
        w_ff=_require_finite(item["w_ff"], "w_ff", label),
        w_fb=_require_finite(item["w_fb"], "w_fb", label),
        w_cmd=_require_finite(item["w_cmd"], "w_cmd", label),
        segment_index=_parse_int(item["segment_index"], "segment_index", label),
        segment_reverse=_parse_bool(item["segment_reverse"], "segment_reverse", label),
    )


def _normalize_step_samples(
    samples: Sequence[StepSample | tuple[float, float, float]],
) -> list[StepSample]:
    """Validate and normalize raw `(t, cmd, meas)` tuples or StepSample objects."""
    if not samples:
        raise ValueError("Cannot fit step response: input samples are empty")

    normalized: list[StepSample] = []
    prev_t: float | None = None
    for idx, item in enumerate(samples):
        label = f"sample[{idx}]"
        if isinstance(item, StepSample):
            sample = StepSample(
                t=_require_finite(item.t, "t", label),
                cmd=_require_finite(item.cmd, "cmd", label),
                meas=_require_finite(item.meas, "meas", label),
            )
        else:
            if len(item) != 3:
                raise ValueError(f"{label}: expected (t, cmd, meas) 3-tuple, got length {len(item)}")
            sample = StepSample(
                t=_require_finite(item[0], "t", label),
                cmd=_require_finite(item[1], "cmd", label),
                meas=_require_finite(item[2], "meas", label),
            )
        if prev_t is not None and sample.t < prev_t:
            raise ValueError(f"{label}: timestamps must be non-decreasing ({sample.t} < {prev_t})")
        prev_t = sample.t
        normalized.append(sample)

    if len(normalized) < 3:
        raise ValueError(f"Cannot fit step response: need at least 3 samples, got {len(normalized)}")
    return normalized


def _detect_step(
    samples: list[StepSample],
    step_time: float | None,
    min_step_amplitude: float,
) -> tuple[float, float, float, float, list[StepSample]]:
    """Determine step onset t0, baseline y0, u_pre, u_post, and post-step samples."""
    cmds = [s.cmd for s in samples]
    if step_time is None:
        if max(cmds) - min(cmds) <= min_step_amplitude:
            raise ValueError("Command signal is constant; no step transition detected")

        max_jump = 0.0
        jump_idx = -1
        for i in range(1, len(samples)):
            jump = abs(samples[i].cmd - samples[i - 1].cmd)
            if jump > max_jump:
                max_jump = jump
                jump_idx = i

        if jump_idx < 1 or max_jump <= min_step_amplitude:
            raise ValueError("Command signal has no detectable step transition")

        # Pick the earliest sample that reaches at least half of the largest jump
        # so a 1-sample ramp still aligns to the onset of the transition.
        onset_idx = jump_idx
        threshold = 0.5 * max_jump
        for i in range(1, jump_idx + 1):
            if abs(samples[i].cmd - samples[i - 1].cmd) >= threshold:
                onset_idx = i
                break

        t0 = samples[onset_idx].t
        pre = samples[:onset_idx]
        post = samples[onset_idx:]
    else:
        t0 = _require_finite(step_time, "step_time")
        if t0 < samples[0].t or t0 >= samples[-1].t:
            raise ValueError(
                f"Explicit step_time ({t0}) must lie within [{samples[0].t}, {samples[-1].t})"
            )
        pre = [s for s in samples if s.t < t0]
        post = [s for s in samples if s.t >= t0]

    if len(post) < 3:
        raise ValueError(f"Insufficient post-step samples after t0={t0:.4f} s (got {len(post)}, need >= 3)")

    u_post = statistics.median(s.cmd for s in post)
    if pre:
        u_pre = statistics.median(s.cmd for s in pre)
        y0 = math.fsum(s.meas for s in pre) / len(pre)
    else:
        u_pre = 0.0
        y0 = post[0].meas

    du = u_post - u_pre
    if abs(du) <= min_step_amplitude:
        raise ValueError(
            f"Command signal shows no sustained step change (|du|={abs(du):.3e} <= {min_step_amplitude:.3e})"
        )

    return t0, y0, u_pre, u_post, post


def _eval_fopdt_fast(
    dt_list: list[float],
    dy_list: list[float],
    sum_yy: float,
    dead_time: float,
    tau: float,
) -> tuple[float, float]:
    """Evaluate analytical optimal step amplitude A = K*du and SSE using identity sum_yy - A*sum_fy."""
    start = bisect_right(dt_list, dead_time)
    if start >= len(dt_list):
        return 0.0, sum_yy

    inv_tau = 1.0 / tau
    exp = math.exp
    sum_ff = 0.0
    sum_fy = 0.0
    for i in range(start, len(dt_list)):
        f = 1.0 - exp(-(dt_list[i] - dead_time) * inv_tau)
        sum_ff += f * f
        sum_fy += f * dy_list[i]

    if sum_ff <= 1e-18:
        return 0.0, sum_yy

    amp = sum_fy / sum_ff
    sse = sum_yy - amp * sum_fy
    return amp, max(0.0, sse)


def _eval_fopdt_exact(
    dt_list: list[float],
    dy_list: list[float],
    dead_time: float,
    tau: float,
) -> tuple[float, float]:
    """Evaluate analytical optimal step amplitude A = K*du and exact residual SSE (no cancellation)."""
    n = len(dt_list)
    start = bisect_right(dt_list, dead_time)
    if start >= n:
        return 0.0, math.fsum(y * y for y in dy_list)

    inv_tau = 1.0 / tau
    exp = math.exp
    f_vals: list[float] = []
    sum_ff = 0.0
    sum_fy = 0.0
    for i in range(start, n):
        f = 1.0 - exp(-(dt_list[i] - dead_time) * inv_tau)
        f_vals.append(f)
        sum_ff += f * f
        sum_fy += f * dy_list[i]

    if sum_ff <= 1e-18:
        return 0.0, math.fsum(y * y for y in dy_list)

    amp = sum_fy / sum_ff
    sse_pre = math.fsum(dy_list[i] * dy_list[i] for i in range(start))
    sse_post = math.fsum((dy_list[start + j] - amp * f_vals[j]) ** 2 for j in range(len(f_vals)))
    return amp, sse_pre + sse_post


def _build_dead_time_grid(l_max: float) -> list[float]:
    """Build a deterministic dead-time grid with finer spacing near zero."""
    if l_max <= 0.0:
        return [0.0]

    near_limit = min(l_max, 0.5)
    grid: list[float] = []
    n_near = 30
    for i in range(n_near + 1):
        grid.append(near_limit * i / n_near)

    if l_max > near_limit:
        n_far = 15
        span = l_max - near_limit
        for i in range(1, n_far + 1):
            grid.append(near_limit + span * i / n_far)

    return sorted(set(grid))


def _build_log_tau_grid(tau_min: float, tau_max: float, count: int = 44) -> list[float]:
    """Build a deterministic log-spaced grid of time constants."""
    log_min = math.log(tau_min)
    log_max = math.log(tau_max)
    return [math.exp(log_min + (log_max - log_min) * i / (count - 1)) for i in range(count)]


def fit_first_order_step(
    samples: Sequence[StepSample | tuple[float, float, float]],
    *,
    step_time: float | None = None,
    min_step_amplitude: float = 1e-6,
) -> FirstOrderFitResult:
    """Fit a first-order plus dead-time (FOPDT) model to a velocity or yaw-rate step response.

    Uses variable projection (closed-form optimal DC gain `K` for each `(L, tau)`)
    with a deterministic 2D coarse grid search followed by multi-direction
    coordinate refinement (including diagonal moves along the correlated `(L, tau)`
    valley).
    """
    normalized = _normalize_step_samples(samples)
    t0, y0, u_pre, u_post, post = _detect_step(normalized, step_time, min_step_amplitude)
    du = u_post - u_pre

    dt_list = [s.t - t0 for s in post]
    dy_list = [s.meas - y0 for s in post]
    t_span = dt_list[-1]
    if t_span <= 0.0:
        raise ValueError("Post-step samples must span a strictly positive duration")

    dt_diffs = [dt_list[i] - dt_list[i - 1] for i in range(1, len(dt_list)) if dt_list[i] > dt_list[i - 1]]
    if not dt_diffs:
        raise ValueError("Post-step timestamps contain no positive intervals")
    dt_med = statistics.median(dt_diffs)

    # Leave at least 3 post-step samples beyond dead time when available.
    if len(dt_list) >= 4:
        l_max = max(0.0, min(0.5 * t_span, dt_list[-3]))
    else:
        l_max = 0.5 * t_span

    tau_min = max(1e-4, min(1e-3, 0.1 * dt_med))
    tau_max = max(5.0 * t_span, 5.0)
    log_tau_min = math.log(tau_min)
    log_tau_max = math.log(tau_max)

    # Subsample only the coarse grid for very long logs to stay fast in pure Python.
    if len(dt_list) > 500:
        stride = max(1, len(dt_list) // 400)
        coarse_dt = dt_list[::stride]
        coarse_dy = dy_list[::stride]
        if coarse_dt[-1] != dt_list[-1]:
            coarse_dt.append(dt_list[-1])
            coarse_dy.append(dy_list[-1])
    else:
        coarse_dt = dt_list
        coarse_dy = dy_list
    coarse_sum_yy = math.fsum(y * y for y in coarse_dy)

    l_grid = _build_dead_time_grid(l_max)
    tau_grid = _build_log_tau_grid(tau_min, tau_max)

    # Stage 1: Coarse 2D grid search with exact variable projection for K.
    candidates: list[tuple[float, float, float]] = []
    for dead_time in l_grid:
        for tau in tau_grid:
            _, sse = _eval_fopdt_fast(coarse_dt, coarse_dy, coarse_sum_yy, dead_time, tau)
            candidates.append((sse, dead_time, tau))
    candidates.sort(key=lambda item: item[0])

    # Keep the best grid point plus up to 2 well-separated runners-up to avoid
    # sample-kink local minima in dead_time.
    seeds: list[tuple[float, float]] = []
    for _, cand_l, cand_tau in candidates:
        if all(
            abs(cand_l - s_l) > max(0.5 * dt_med, 0.01) or abs(math.log(cand_tau / s_tau)) > 0.25
            for s_l, s_tau in seeds
        ):
            seeds.append((cand_l, cand_tau))
            if len(seeds) >= 3:
                break

    # Stage 2: Multi-direction coordinate refinement on the full post-step dataset.
    directions = (
        (1.0, 0.0),
        (-1.0, 0.0),
        (0.0, 1.0),
        (0.0, -1.0),
        (1.0, -1.0),
        (-1.0, 1.0),
        (1.0, 1.0),
        (-1.0, -1.0),
    )

    best_sse = math.inf
    best_l = seeds[0][0]
    best_tau = seeds[0][1]
    best_amp = 0.0

    init_step_l = max(dt_med, l_max / 30.0) if l_max > 0.0 else 0.0
    init_step_log_tau = 0.25

    for seed_l, seed_tau in seeds:
        cur_l = seed_l
        cur_log_tau = math.log(seed_tau)
        cur_amp, cur_sse = _eval_fopdt_exact(dt_list, dy_list, cur_l, math.exp(cur_log_tau))

        step_l = init_step_l
        step_log_tau = init_step_log_tau

        for _ in range(120):
            if step_l < 1e-5 and step_log_tau < 1e-5:
                break

            improved = False
            next_l = cur_l
            next_log_tau = cur_log_tau
            next_amp = cur_amp
            next_sse = cur_sse

            for dl, dlt in directions:
                if dl != 0.0 and step_l == 0.0:
                    continue
                cand_l = min(l_max, max(0.0, cur_l + dl * step_l))
                cand_log_tau = min(log_tau_max, max(log_tau_min, cur_log_tau + dlt * step_log_tau))
                if cand_l == cur_l and cand_log_tau == cur_log_tau:
                    continue
                cand_amp, cand_sse = _eval_fopdt_exact(dt_list, dy_list, cand_l, math.exp(cand_log_tau))
                if cand_sse < next_sse - 1e-15:
                    improved = True
                    next_l = cand_l
                    next_log_tau = cand_log_tau
                    next_amp = cand_amp
                    next_sse = cand_sse

            if improved:
                cur_l = next_l
                cur_log_tau = next_log_tau
                cur_amp = next_amp
                cur_sse = next_sse
            else:
                step_l *= 0.5
                step_log_tau *= 0.5

        if cur_sse < best_sse:
            best_sse = cur_sse
            best_l = cur_l
            best_tau = math.exp(cur_log_tau)
            best_amp = cur_amp

    dc_gain = best_amp / du
    rmse = math.sqrt(best_sse / len(post))
    steady_state_output = y0 + dc_gain * du
    steady_state_error = u_post - steady_state_output

    return FirstOrderFitResult(
        tau=best_tau,
        dead_time=best_l,
        dc_gain=dc_gain,
        rmse=rmse,
        steady_state_error=steady_state_error,
        sample_count=len(normalized),
        step_time=t0,
        initial_output=y0,
        step_amplitude=du,
    )


def evaluate_tracking(
    records: Sequence[LqrDebugRecord | Mapping[str, Any]],
    *,
    settle_band: float = 0.01,
    settle_fraction: float = 0.02,
) -> TrackingMetrics:
    """Compute closed-loop LQR tracking performance metrics from `/vehkernel/lqr_debug` records.

    Args:
        records: Sequence of `LqrDebugRecord` instances or dicts with the
            `/vehkernel/lqr_debug` fields.
        settle_band: Absolute floor (m) for the lateral-error settling band.
        settle_fraction: Fraction of peak `|e_y|` for the settling band. The
            effective settling threshold is `max(settle_fraction * peak, settle_band)`.
    """
    if settle_band < 0.0 or not math.isfinite(settle_band):
        raise ValueError(f"settle_band must be a finite non-negative number, got {settle_band!r}")
    if settle_fraction < 0.0 or not math.isfinite(settle_fraction):
        raise ValueError(f"settle_fraction must be a finite non-negative number, got {settle_fraction!r}")
    if not records:
        raise ValueError("Cannot evaluate tracking: input records are empty")

    parsed: list[LqrDebugRecord] = []
    prev_t: float | None = None
    for idx, item in enumerate(records):
        rec = _coerce_tracking_record(item, f"record[{idx}]")
        if prev_t is not None and rec.t < prev_t:
            raise ValueError(f"record[{idx}]: timestamps must be non-decreasing ({rec.t} < {prev_t})")
        prev_t = rec.t
        parsed.append(rec)

    n = len(parsed)
    duration_s = parsed[-1].t - parsed[0].t

    lateral_rms_m = math.sqrt(math.fsum(r.e_y * r.e_y for r in parsed) / n)
    lateral_max_abs_m = max(abs(r.e_y) for r in parsed)
    heading_rms_rad = math.sqrt(math.fsum(r.e_theta * r.e_theta for r in parsed) / n)
    heading_max_abs_rad = max(abs(r.e_theta) for r in parsed)

    threshold = max(settle_fraction * lateral_max_abs_m, settle_band)
    last_outside: int | None = None
    for idx, rec in enumerate(parsed):
        if abs(rec.e_y) > threshold:
            last_outside = idx

    if last_outside is None:
        settling_time_s: float | None = 0.0
    elif last_outside == n - 1:
        settling_time_s = None
    else:
        settling_time_s = parsed[last_outside + 1].t - parsed[0].t

    w_ff_rms = math.sqrt(math.fsum(r.w_ff * r.w_ff for r in parsed) / n)
    w_fb_rms = math.sqrt(math.fsum(r.w_fb * r.w_fb for r in parsed) / n)
    w_denom = w_ff_rms + w_fb_rms
    feedforward_ratio = (w_ff_rms / w_denom) if w_denom > 0.0 else 0.0

    cusp_transitions = 0
    for idx in range(1, n):
        prev = parsed[idx - 1]
        cur = parsed[idx]
        if cur.segment_reverse != prev.segment_reverse or cur.segment_index > prev.segment_index:
            cusp_transitions += 1

    return TrackingMetrics(
        sample_count=n,
        duration_s=duration_s,
        lateral_rms_m=lateral_rms_m,
        lateral_max_abs_m=lateral_max_abs_m,
        heading_rms_rad=heading_rms_rad,
        heading_max_abs_rad=heading_max_abs_rad,
        settling_time_s=settling_time_s,
        feedforward_ratio=feedforward_ratio,
        cusp_transitions=cusp_transitions,
    )


def _format_step_fit(result: FirstOrderFitResult) -> str:
    """Format a human-readable summary of a first-order step fit."""
    return "\n".join(
        [
            f"First-order step-response fit (samples={result.sample_count})",
            f"  step_time          : {result.step_time:.4f} s",
            f"  initial_output     : {result.initial_output:.4f}",
            f"  step_amplitude     : {result.step_amplitude:.4f}",
            f"  tau                : {result.tau:.4f} s",
            f"  dead_time          : {result.dead_time:.4f} s",
            f"  dc_gain            : {result.dc_gain:.4f}",
            f"  rmse               : {result.rmse:.6f}",
            f"  steady_state_error : {result.steady_state_error:.6f}",
        ]
    )


def _format_tracking(metrics: TrackingMetrics) -> str:
    """Format a human-readable summary of LQR tracking metrics."""
    settling_str = "unsettled" if metrics.settling_time_s is None else f"{metrics.settling_time_s:.3f} s"
    return "\n".join(
        [
            f"LQR tracking evaluation (samples={metrics.sample_count}, duration={metrics.duration_s:.3f} s)",
            f"  lateral_rms_m       : {metrics.lateral_rms_m:.4f} m",
            f"  lateral_max_abs_m   : {metrics.lateral_max_abs_m:.4f} m",
            f"  heading_rms_rad     : {metrics.heading_rms_rad:.4f} rad",
            f"  heading_max_abs_rad : {metrics.heading_max_abs_rad:.4f} rad",
            f"  settling_time_s     : {settling_str}",
            f"  feedforward_ratio   : {metrics.feedforward_ratio:.4f}",
            f"  cusp_transitions    : {metrics.cusp_transitions}",
        ]
    )


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="lqr_sysid.py",
        description="System identification and LQR path-tracking evaluation tool.",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    fit_p = sub.add_parser(
        "fit-step",
        help="Fit a first-order plus dead-time model to a step-response CSV or JSONL file.",
    )
    fit_p.add_argument("input", type=Path, help="Input CSV or JSONL file with (t, cmd, meas) samples.")
    fit_p.add_argument(
        "--step-time",
        type=float,
        default=None,
        help="Explicit step onset timestamp in seconds (auto-detected when omitted).",
    )
    fit_p.add_argument("--t-col", default="t", help="Timestamp column/field name (default: t).")
    fit_p.add_argument("--cmd-col", default="cmd", help="Command setpoint column/field name (default: cmd).")
    fit_p.add_argument("--meas-col", default="meas", help="Measured response column/field name (default: meas).")
    fit_p.add_argument("--json", action="store_true", dest="as_json", help="Emit JSON output.")

    eval_p = sub.add_parser(
        "eval-tracking",
        help="Evaluate closed-loop LQR tracking metrics from /vehkernel/lqr_debug CSV or JSONL.",
    )
    eval_p.add_argument("input", type=Path, help="Input CSV or JSONL file with /vehkernel/lqr_debug records.")
    eval_p.add_argument(
        "--settle-band",
        type=float,
        default=0.01,
        help="Minimum lateral-error settling band in meters (default: 0.01).",
    )
    eval_p.add_argument(
        "--settle-fraction",
        type=float,
        default=0.02,
        help="Peak-error fraction for settling band (default: 0.02).",
    )
    eval_p.add_argument("--json", action="store_true", dest="as_json", help="Emit JSON output.")

    return parser


def main(argv: Sequence[str] | None = None) -> int:
    """CLI entry point returning process exit code."""
    parser = _build_parser()
    args = parser.parse_args(argv)

    try:
        if args.command == "fit-step":
            samples = load_step_samples(
                args.input,
                t_col=args.t_col,
                cmd_col=args.cmd_col,
                meas_col=args.meas_col,
            )
            result = fit_first_order_step(samples, step_time=args.step_time)
            if args.as_json:
                print(json.dumps(asdict(result), indent=2, sort_keys=True))
            else:
                print(_format_step_fit(result))
            return 0

        if args.command == "eval-tracking":
            records = load_tracking_records(args.input)
            metrics = evaluate_tracking(
                records,
                settle_band=args.settle_band,
                settle_fraction=args.settle_fraction,
            )
            if args.as_json:
                print(json.dumps(asdict(metrics), indent=2, sort_keys=True))
            else:
                print(_format_tracking(metrics))
            return 0
    except (OSError, ValueError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2

    parser.error(f"unknown command: {args.command}")
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
