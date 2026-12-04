# SPDX-License-Identifier: GPL-3.0-or-later
"""Unit and CLI tests for tools/nav/lqr_sysid.py (Spec 0020, #247)."""

from __future__ import annotations

import csv
import json
import math
import os
from pathlib import Path
import random
import subprocess
import sys

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools" / "nav"))

import lqr_sysid  # noqa: E402
from lqr_sysid import (  # noqa: E402
    LQR_DEBUG_FIELDS,
    LqrDebugRecord,
    StepSample,
    evaluate_tracking,
    fit_first_order_step,
    load_step_samples,
    load_tracking_records,
    main,
)


def make_fopdt_samples(
    *,
    tau: float = 0.15,
    dead_time: float = 0.05,
    dc_gain: float = 0.98,
    t_step: float = 0.4,
    duration_s: float = 2.4,
    rate_hz: float = 100.0,
    u_pre: float = 0.0,
    du: float = 1.0,
    y0: float | None = None,
    noise_std: float = 0.0,
    seed: int = 42,
) -> list[StepSample]:
    """Generate synthetic FOPDT step-response samples."""
    rng = random.Random(seed)
    base_y0 = u_pre if y0 is None else y0
    n = int(round(duration_s * rate_hz)) + 1
    dt = 1.0 / rate_hz

    samples: list[StepSample] = []
    for i in range(n):
        t = i * dt
        cmd = u_pre if t < t_step - 1e-12 else (u_pre + du)
        if t < t_step + dead_time:
            meas = base_y0
        else:
            meas = base_y0 + dc_gain * du * (1.0 - math.exp(-(t - t_step - dead_time) / tau))
        if noise_std > 0.0:
            meas += rng.gauss(0.0, noise_std)
        samples.append(StepSample(t=t, cmd=cmd, meas=meas))
    return samples


def write_step_csv(
    path: Path,
    samples: list[StepSample],
    *,
    t_col: str = "t",
    cmd_col: str = "cmd",
    meas_col: str = "meas",
) -> Path:
    with path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.writer(f)
        writer.writerow([t_col, cmd_col, meas_col])
        for s in samples:
            writer.writerow([f"{s.t:.6f}", f"{s.cmd:.6f}", f"{s.meas:.6f}"])
    return path


def write_step_jsonl(path: Path, samples: list[StepSample]) -> Path:
    lines = [json.dumps({"t": s.t, "cmd": s.cmd, "meas": s.meas}) for s in samples]
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return path


def make_tracking_records() -> list[LqrDebugRecord]:
    """Build a deterministic tracking sequence with settling and two cusp transitions."""
    records: list[LqrDebugRecord] = []
    # 21 samples at 10 Hz (t = 0.0 .. 2.0 s)
    # Exponentially decaying lateral error starting at 0.20 m, crossing below 0.01 m at t = 1.0 s.
    # Segment 0 (forward): indices 0..6
    # Segment 1 (reverse): indices 7..13 (cusp #1 at index 7)
    # Segment 2 (forward): indices 14..20 (cusp #2 at index 14)
    for i in range(21):
        t = i * 0.1
        e_y = 0.20 * math.exp(-3.1 * t)
        e_theta = -0.15 * math.exp(-2.5 * t)
        if i < 7:
            seg_idx, seg_rev, v_cmd = 0, False, 0.4
        elif i < 14:
            seg_idx, seg_rev, v_cmd = 1, True, -0.3
        else:
            seg_idx, seg_rev, v_cmd = 2, False, 0.4
        kappa_ref = 0.5
        w_ff = v_cmd * kappa_ref
        w_fb = -0.8 * e_y - 0.5 * e_theta
        w_cmd = w_ff + w_fb
        records.append(
            LqrDebugRecord(
                t=t,
                e_y=e_y,
                e_theta=e_theta,
                kappa_ref=kappa_ref,
                v_cmd=v_cmd,
                w_ff=w_ff,
                w_fb=w_fb,
                w_cmd=w_cmd,
                segment_index=seg_idx,
                segment_reverse=seg_rev,
            )
        )
    return records


def write_tracking_csv(path: Path, records: list[LqrDebugRecord]) -> Path:
    with path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(LQR_DEBUG_FIELDS)
        for r in records:
            writer.writerow(
                [
                    f"{r.t:.12g}",
                    f"{r.e_y:.12g}",
                    f"{r.e_theta:.12g}",
                    f"{r.kappa_ref:.12g}",
                    f"{r.v_cmd:.12g}",
                    f"{r.w_ff:.12g}",
                    f"{r.w_fb:.12g}",
                    f"{r.w_cmd:.12g}",
                    str(r.segment_index),
                    "true" if r.segment_reverse else "false",
                ]
            )
    return path


def write_tracking_jsonl(path: Path, records: list[LqrDebugRecord]) -> Path:
    lines = [
        json.dumps(
            {
                "t": r.t,
                "e_y": r.e_y,
                "e_theta": r.e_theta,
                "kappa_ref": r.kappa_ref,
                "v_cmd": r.v_cmd,
                "w_ff": r.w_ff,
                "w_fb": r.w_fb,
                "w_cmd": r.w_cmd,
                "segment_index": r.segment_index,
                "segment_reverse": r.segment_reverse,
            }
        )
        for r in records
    ]
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return path


# ---------------------------------------------------------------------------
# First-order step-response identification tests
# ---------------------------------------------------------------------------


def test_fit_noiseless_step_recovers_exact_parameters():
    """Noiseless FOPDT step response recovers tau, dead_time, and dc_gain tightly."""
    samples = make_fopdt_samples(tau=0.15, dead_time=0.05, dc_gain=0.98, rate_hz=100.0)
    # Pass raw 3-tuples to verify tuple acceptance as well as StepSample.
    tuples = [(s.t, s.cmd, s.meas) for s in samples]
    res = fit_first_order_step(tuples)

    assert res.sample_count == len(samples)
    assert res.step_time == pytest.approx(0.4, abs=1e-6)
    assert res.tau == pytest.approx(0.15, rel=0.01)
    assert res.dead_time == pytest.approx(0.05, abs=0.002)
    assert res.dc_gain == pytest.approx(0.98, rel=0.005)
    assert res.rmse < 1e-4
    assert res.steady_state_error == pytest.approx(0.02, abs=1e-3)


@pytest.mark.parametrize("rate_hz", [20.0, 50.0, 100.0])
def test_fit_noiseless_step_across_sample_rates(rate_hz: float):
    """Sub-sample dead time and time constant are recovered at 20, 50, and 100 Hz."""
    samples = make_fopdt_samples(tau=0.15, dead_time=0.05, dc_gain=0.98, rate_hz=rate_hz)
    res = fit_first_order_step(samples)

    assert res.tau == pytest.approx(0.15, rel=0.05)
    assert res.dead_time == pytest.approx(0.05, abs=0.005)
    assert res.dc_gain == pytest.approx(0.98, rel=0.01)
    assert res.rmse < 1e-3


@pytest.mark.parametrize("seed", [1, 7, 42, 99])
def test_fit_noisy_step_within_spec_tolerances(seed: int):
    """Noisy FOPDT step recovers tau within 10%, dead_time within 20 ms, dc_gain within 2%."""
    noise_std = 0.015
    samples = make_fopdt_samples(
        tau=0.15,
        dead_time=0.05,
        dc_gain=0.98,
        rate_hz=100.0,
        noise_std=noise_std,
        seed=seed,
    )
    res = fit_first_order_step(samples)

    assert res.sample_count == len(samples)
    assert res.tau == pytest.approx(0.15, rel=0.10)
    assert abs(res.dead_time - 0.05) <= 0.020
    assert res.dc_gain == pytest.approx(0.98, rel=0.02)
    assert res.rmse == pytest.approx(noise_std, rel=0.35)


def test_fit_negative_step_and_nonzero_baseline():
    """Negative velocity/yaw-rate step from a non-zero cruise baseline fits accurately."""
    samples = make_fopdt_samples(
        tau=0.15,
        dead_time=0.05,
        dc_gain=0.98,
        u_pre=0.3,
        du=-0.8,
        rate_hz=100.0,
        noise_std=0.008,
        seed=123,
    )
    res = fit_first_order_step(samples)

    assert res.step_amplitude == pytest.approx(-0.8, abs=1e-6)
    assert res.tau == pytest.approx(0.15, rel=0.10)
    assert abs(res.dead_time - 0.05) <= 0.020
    assert res.dc_gain == pytest.approx(0.98, rel=0.02)
    # u_post = -0.5, y_ss = 0.3 + 0.98 * (-0.8) = -0.484 -> e_ss = -0.016
    assert res.steady_state_error == pytest.approx(-0.016, abs=0.015)


def test_fit_zero_dead_time_and_explicit_step_time():
    """Zero dead time and explicit step_time work cleanly."""
    samples = make_fopdt_samples(tau=0.20, dead_time=0.0, dc_gain=1.0, t_step=0.5, rate_hz=50.0)
    res = fit_first_order_step(samples, step_time=0.5)

    assert res.step_time == pytest.approx(0.5)
    assert res.dead_time == pytest.approx(0.0, abs=0.005)
    assert res.tau == pytest.approx(0.20, rel=0.02)
    assert res.dc_gain == pytest.approx(1.0, rel=0.01)


def test_fit_long_log_uses_subsampled_coarse_grid_and_full_refinement():
    """Logs longer than 500 samples still recover parameters accurately."""
    samples = make_fopdt_samples(
        tau=0.15,
        dead_time=0.05,
        dc_gain=0.98,
        duration_s=8.0,
        rate_hz=200.0,
    )
    assert len(samples) > 1000
    res = fit_first_order_step(samples)

    assert res.tau == pytest.approx(0.15, rel=0.02)
    assert res.dead_time == pytest.approx(0.05, abs=0.003)
    assert res.dc_gain == pytest.approx(0.98, rel=0.005)


# ---------------------------------------------------------------------------
# Tracking evaluator tests
# ---------------------------------------------------------------------------


def test_evaluate_tracking_matches_analytical_metrics(tmp_path: Path):
    """CSV and JSONL tracking logs produce identical, exact metrics."""
    records = make_tracking_records()
    csv_path = write_tracking_csv(tmp_path / "lqr_debug.csv", records)
    jsonl_path = write_tracking_jsonl(tmp_path / "lqr_debug.jsonl", records)

    m_direct = evaluate_tracking(records, settle_band=0.01)
    m_csv = evaluate_tracking(load_tracking_records(csv_path), settle_band=0.01)
    m_jsonl = evaluate_tracking(load_tracking_records(jsonl_path), settle_band=0.01)

    for metrics in (m_direct, m_csv, m_jsonl):
        assert metrics.sample_count == 21
        assert metrics.duration_s == pytest.approx(2.0, abs=1e-9)

        expected_ey_rms = math.sqrt(sum(r.e_y**2 for r in records) / len(records))
        expected_et_rms = math.sqrt(sum(r.e_theta**2 for r in records) / len(records))
        w_ff_rms = math.sqrt(sum(r.w_ff**2 for r in records) / len(records))
        w_fb_rms = math.sqrt(sum(r.w_fb**2 for r in records) / len(records))

        assert metrics.lateral_rms_m == pytest.approx(expected_ey_rms, rel=1e-9)
        assert metrics.lateral_max_abs_m == pytest.approx(0.20, rel=1e-9)
        assert metrics.heading_rms_rad == pytest.approx(expected_et_rms, rel=1e-9)
        assert metrics.heading_max_abs_rad == pytest.approx(0.15, rel=1e-9)
        assert metrics.feedforward_ratio == pytest.approx(w_ff_rms / (w_ff_rms + w_fb_rms), rel=1e-9)
        assert metrics.cusp_transitions == 2
        # peak = 0.20 -> threshold = max(0.02 * 0.20, 0.01) = 0.01
        # At t=0.9: 0.20 * exp(-2.79) = 0.01228 > 0.01; at t=1.0: 0.20 * exp(-3.1) = 0.00901 <= 0.01
        assert metrics.settling_time_s == pytest.approx(1.0, abs=1e-9)


def test_evaluate_tracking_unsettled_and_custom_settle_band():
    """Unsettled trajectories report settling_time_s=None; wider settle_band settles earlier."""
    records = make_tracking_records()
    # Tight band (0.0001 m) with settle_fraction=0 -> final e_y ~ 0.000405 > 0.0001 -> unsettled.
    unsettled = evaluate_tracking(records, settle_band=0.0001, settle_fraction=0.0)
    assert unsettled.settling_time_s is None

    # Wider band (0.05 m): 0.20 * exp(-3.1 * 0.4) = 0.0579 > 0.05; at t=0.5: 0.0424 <= 0.05.
    wider = evaluate_tracking(records, settle_band=0.05, settle_fraction=0.0)
    assert wider.settling_time_s == pytest.approx(0.5, abs=1e-9)


def test_evaluate_tracking_zero_yaw_straight_segment():
    """Zero-yaw straight segment handles zero w_ff and w_fb without division by zero."""
    records = [
        LqrDebugRecord(
            t=i * 0.05,
            e_y=0.0,
            e_theta=0.0,
            kappa_ref=0.0,
            v_cmd=0.4,
            w_ff=0.0,
            w_fb=0.0,
            w_cmd=0.0,
            segment_index=0,
            segment_reverse=False,
        )
        for i in range(41)
    ]
    metrics = evaluate_tracking(records)

    assert metrics.sample_count == 41
    assert metrics.duration_s == pytest.approx(2.0, abs=1e-9)
    assert metrics.lateral_rms_m == 0.0
    assert metrics.lateral_max_abs_m == 0.0
    assert metrics.heading_rms_rad == 0.0
    assert metrics.heading_max_abs_rad == 0.0
    assert metrics.settling_time_s == 0.0
    assert metrics.feedforward_ratio == 0.0
    assert metrics.cusp_transitions == 0


def test_evaluate_tracking_replan_reset_does_not_count_as_cusp():
    """Resetting segment_index back to 0 in the same direction (replan) is not a cusp."""
    records = [
        {
            "t": 0.0,
            "e_y": 0.0,
            "e_theta": 0.0,
            "kappa_ref": 0.0,
            "v_cmd": 0.3,
            "w_ff": 0.0,
            "w_fb": 0.0,
            "w_cmd": 0.0,
            "segment_index": 2,
            "segment_reverse": False,
        },
        {
            "t": 0.1,
            "e_y": 0.0,
            "e_theta": 0.0,
            "kappa_ref": 0.0,
            "v_cmd": 0.3,
            "w_ff": 0.0,
            "w_fb": 0.0,
            "w_cmd": 0.0,
            "segment_index": 0,
            "segment_reverse": False,
        },
    ]
    metrics = evaluate_tracking(records)
    assert metrics.cusp_transitions == 0


# ---------------------------------------------------------------------------
# Edge cases and error handling
# ---------------------------------------------------------------------------


def test_edge_cases_empty_and_constant_command():
    """Empty inputs and constant commands raise clear ValueError exceptions."""
    with pytest.raises(ValueError, match="empty"):
        fit_first_order_step([])

    with pytest.raises(ValueError, match="empty"):
        evaluate_tracking([])

    constant = [(i * 0.05, 0.5, 0.5) for i in range(40)]
    with pytest.raises(ValueError, match="constant"):
        fit_first_order_step(constant)

    all_zero = [(i * 0.05, 0.0, 0.0) for i in range(40)]
    with pytest.raises(ValueError, match="constant"):
        fit_first_order_step(all_zero)


def test_invalid_inputs_rejected(tmp_path: Path):
    """Non-monotonic timestamps, NaNs, empty files, and missing fields raise ValueError."""
    with pytest.raises(ValueError, match="non-decreasing"):
        fit_first_order_step([(0.0, 0.0, 0.0), (0.2, 1.0, 0.2), (0.1, 1.0, 0.4), (0.3, 1.0, 0.6)])

    with pytest.raises(ValueError, match="non-finite"):
        fit_first_order_step([(0.0, 0.0, 0.0), (0.1, 1.0, float("nan")), (0.2, 1.0, 0.5)])

    empty_csv = tmp_path / "empty.csv"
    empty_csv.write_text("", encoding="utf-8")
    with pytest.raises(ValueError, match="empty"):
        load_step_samples(empty_csv)

    header_only = tmp_path / "header_only.csv"
    header_only.write_text("t,cmd,meas\n", encoding="utf-8")
    with pytest.raises(ValueError, match="no data rows"):
        load_step_samples(header_only)

    bad_jsonl = tmp_path / "bad.jsonl"
    bad_jsonl.write_text("{not valid json\n", encoding="utf-8")
    with pytest.raises(ValueError, match="malformed JSON"):
        load_tracking_records(bad_jsonl)

    missing_col = tmp_path / "missing.csv"
    missing_col.write_text("t,e_y\n0.0,0.01\n", encoding="utf-8")
    with pytest.raises(ValueError, match="missing required field"):
        load_tracking_records(missing_col)


# ---------------------------------------------------------------------------
# CLI tests
# ---------------------------------------------------------------------------


def test_cli_fit_step_csv_and_jsonl_json_output(tmp_path: Path, capsys):
    """CLI `fit-step` supports CSV/JSONL, custom columns, human output, and `--json`."""
    samples = make_fopdt_samples(tau=0.15, dead_time=0.05, dc_gain=0.98, rate_hz=100.0)
    csv_path = write_step_csv(tmp_path / "step.csv", samples, cmd_col="v_cmd", meas_col="v_meas")
    jsonl_path = write_step_jsonl(tmp_path / "step.jsonl", samples)

    rc = main(["fit-step", str(csv_path), "--cmd-col", "v_cmd", "--meas-col", "v_meas"])
    out = capsys.readouterr()
    assert rc == 0, out.err
    assert "First-order step-response fit" in out.out
    assert "tau" in out.out
    assert "dead_time" in out.out
    assert "dc_gain" in out.out

    rc = main(["fit-step", str(jsonl_path), "--json"])
    out = capsys.readouterr()
    assert rc == 0, out.err
    payload = json.loads(out.out)
    assert payload["sample_count"] == len(samples)
    assert payload["tau"] == pytest.approx(0.15, rel=0.02)
    assert payload["dead_time"] == pytest.approx(0.05, abs=0.005)
    assert payload["dc_gain"] == pytest.approx(0.98, rel=0.01)
    assert "rmse" in payload
    assert "steady_state_error" in payload


def test_cli_eval_tracking_csv_and_jsonl_json_output(tmp_path: Path, capsys):
    """CLI `eval-tracking` supports CSV/JSONL, `--settle-band`, human output, and `--json`."""
    records = make_tracking_records()
    csv_path = write_tracking_csv(tmp_path / "track.csv", records)
    jsonl_path = write_tracking_jsonl(tmp_path / "track.jsonl", records)

    rc = main(["eval-tracking", str(csv_path), "--settle-band", "0.01"])
    out = capsys.readouterr()
    assert rc == 0, out.err
    assert "LQR tracking evaluation" in out.out
    assert "lateral_rms_m" in out.out
    assert "cusp_transitions" in out.out

    rc = main(["eval-tracking", str(jsonl_path), "--settle-band", "0.01", "--json"])
    out = capsys.readouterr()
    assert rc == 0, out.err
    payload = json.loads(out.out)
    assert payload["sample_count"] == 21
    assert payload["duration_s"] == pytest.approx(2.0)
    assert payload["lateral_max_abs_m"] == pytest.approx(0.20)
    assert payload["heading_max_abs_rad"] == pytest.approx(0.15)
    assert payload["settling_time_s"] == pytest.approx(1.0)
    assert payload["cusp_transitions"] == 2
    assert 0.0 < payload["feedforward_ratio"] < 1.0


def test_cli_error_exit_codes(tmp_path: Path, capsys):
    """CLI returns exit code 2 with clear stderr on missing files or constant commands."""
    rc = main(["fit-step", str(tmp_path / "missing.csv")])
    out = capsys.readouterr()
    assert rc == 2
    assert "error:" in out.err

    const_csv = write_step_csv(
        tmp_path / "const.csv",
        [StepSample(t=i * 0.05, cmd=0.5, meas=0.5) for i in range(20)],
    )
    rc = main(["fit-step", str(const_csv)])
    out = capsys.readouterr()
    assert rc == 2
    assert "constant" in out.err


def test_tool_is_executable_and_runs_as_script(tmp_path: Path):
    """`tools/nav/lqr_sysid.py` has executable permissions and works directly via Python."""
    tool = Path(lqr_sysid.__file__).resolve()
    assert os.access(tool, os.X_OK)

    records = make_tracking_records()
    jsonl_path = write_tracking_jsonl(tmp_path / "run.jsonl", records)
    proc = subprocess.run(
        [sys.executable, str(tool), "eval-tracking", str(jsonl_path), "--json"],
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 0, proc.stderr
    payload = json.loads(proc.stdout)
    assert payload["cusp_transitions"] == 2
