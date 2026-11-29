# SPDX-License-Identifier: GPL-3.0-or-later
"""Seam A pure-Python tests for ADR-0030 fingerprints against canonical vectors."""

from __future__ import annotations

import tomllib
from pathlib import Path

from vehkernel_calibrate.core.fingerprint import (
    compute_all_mcu_fingerprints,
    compute_fingerprint,
    compute_step_fingerprint,
)

REPO_ROOT = Path(__file__).resolve().parents[3]
VECTORS_PATH = REPO_ROOT / "drivers" / "cal" / "fingerprint_vectors.toml"


def _load_vectors() -> list[dict]:
    with VECTORS_PATH.open("rb") as fh:
        data = tomllib.load(fh)
    return data["vector"]


def test_all_canonical_fingerprint_vectors() -> None:
    vectors = _load_vectors()
    assert len(vectors) >= 14
    for vec in vectors:
        int_params = vec.get("int_params", {})
        float_params = vec.get("float_params", {})
        upstream = vec.get("upstream", [])
        got = compute_fingerprint(
            int_params=int_params,
            float_params=float_params,
            upstream_fps=upstream,
        )
        assert got == vec["expected"], f"Mismatch on vector {vec['name']}: got {got}, expected {vec['expected']}"
        if "differs_from" in vec:
            assert got != vec["differs_from"], f"Vector {vec['name']} should differ from {vec['differs_from']}"

        combined = {**int_params, **float_params}
        got_step = compute_step_fingerprint(vec["step"], combined, upstream_fps=upstream)
        assert got_step == vec["expected"]


def test_compute_all_mcu_fingerprints_matches_defaults_and_calibrated() -> None:
    vectors = {v["name"]: v for v in _load_vectors()}

    defaults_params = {}
    for name in ("gyr_defaults", "acc_defaults", "mag_defaults", "trim_defaults", "mot_defaults", "rc_defaults"):
        defaults_params.update(vectors[name].get("int_params", {}))
        defaults_params.update(vectors[name].get("float_params", {}))
    all_fps = compute_all_mcu_fingerprints(defaults_params)
    assert all_fps["CAL_GYR_FP"] == vectors["gyr_defaults"]["expected"]
    assert all_fps["CAL_ACC_FP"] == vectors["acc_defaults"]["expected"]
    assert all_fps["CAL_MAG_FP"] == vectors["mag_defaults"]["expected"]
    assert all_fps["CAL_TRIM_FP"] == vectors["trim_defaults"]["expected"]
    assert all_fps["CAL_MOT_FP"] == vectors["mot_defaults"]["expected"]
    assert all_fps["CAL_RC_FP"] == vectors["rc_defaults"]["expected"]
