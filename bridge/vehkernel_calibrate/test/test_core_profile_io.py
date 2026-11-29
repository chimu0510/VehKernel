# SPDX-License-Identifier: GPL-3.0-or-later
"""Seam A pure-Python unit tests for byte-preserving profile_io and calibration reports."""

from __future__ import annotations

from pathlib import Path

import pytest

from vehkernel_calibrate.core.profile_io import (
    ProfileWriteError,
    compute_extrinsic_fingerprint,
    load_calibration_report,
    replace_sensor_pose_in_text,
    save_calibration_report,
    write_sensor_pose,
)


def test_replace_sensor_pose_preserves_every_other_byte() -> None:
    original = (
        "# Top comment\r\n"
        'name = "test-bot"\r\n'
        "\r\n"
        "[[sensor]]\r\n"
        'name = "front_lidar"\r\n'
        'model = "lslidar-n10p"\r\n'
        'roles = ["slam"]\r\n'
        "pose = { xyz = [0.15, 0.0, 0.18], rpy_deg = [0.0, 0.0, 0.0] } # keep comment\r\n"
        "\r\n"
        "[[sensor]]\r\n"
        'name = "front_camera"\r\n'
        'model = "orbbec-astra-s"\r\n'
        'roles = ["obstacle"]\r\n'
        "  pose = { xyz = [0.18, 0.0, 0.14], rpy_deg = [0.0, 0.0, 0.0] }\r\n"
    )
    updated = replace_sensor_pose_in_text(
        original, "front_camera", (0.18, 0.0, 0.152), (1.25, 5.5, -2.0)
    )
    orig_lines = original.splitlines(keepends=True)
    upd_lines = updated.splitlines(keepends=True)
    assert len(orig_lines) == len(upd_lines)
    for idx, (a, b) in enumerate(zip(orig_lines, upd_lines)):
        if idx != len(orig_lines) - 1:
            assert a == b
    assert upd_lines[-1] == "  pose = { xyz = [0.1800, 0.0000, 0.1520], rpy_deg = [1.250, 5.500, -2.000] }\r\n"


def test_refuses_multiline_pose_table() -> None:
    multiline_inline = (
        "[[sensor]]\n"
        'name = "front_camera"\n'
        "pose = {\n"
        "  xyz = [0.1, 0.0, 0.2],\n"
        "  rpy_deg = [0.0, 0.0, 0.0]\n"
        "}\n"
    )
    with pytest.raises(ProfileWriteError, match="multi-line"):
        replace_sensor_pose_in_text(multiline_inline, "front_camera", (0.1, 0.0, 0.2), (0.0, 0.0, 0.0))

    subtable = (
        "[[sensor]]\n"
        'name = "front_camera"\n'
        "[sensor.pose]\n"
        "xyz = [0.1, 0.0, 0.2]\n"
        "rpy_deg = [0.0, 0.0, 0.0]\n"
    )
    with pytest.raises(ProfileWriteError, match="multi-line"):
        replace_sensor_pose_in_text(subtable, "front_camera", (0.1, 0.0, 0.2), (0.0, 0.0, 0.0))


def test_write_sensor_pose_copies_shipped_profile_and_creates_backup(tmp_path: Path) -> None:
    bringup_root = Path(__file__).resolve().parents[2] / "vehkernel_bringup"
    shipped_profile = bringup_root / "vehicles" / "wheeltec-4wd-diff.toml"
    shipped_before = shipped_profile.read_bytes()

    user_dir = tmp_path / "config" / "vehkernel" / "vehicles"
    result = write_sensor_pose(
        shipped_profile,
        "front_camera",
        (0.18, 0.0, 0.165),
        (-1.0, 4.5, 2.0),
        user_dir=user_dir,
        shipped_dir=shipped_profile.parent,
        sensors_dir=bringup_root / "sensors",
        localization_dir=bringup_root / "localization",
    )

    assert result.copied_from_shipped is True
    assert result.profile_path == user_dir / "wheeltec-4wd-diff.toml"
    assert result.backup_path == user_dir / "wheeltec-4wd-diff.toml.bak"
    assert result.backup_path.read_bytes() == shipped_before
    assert shipped_profile.read_bytes() == shipped_before
    assert "0.1650" in result.profile_path.read_text(encoding="utf-8")


def test_companion_calibration_report_round_trip(tmp_path: Path) -> None:
    report_dir = tmp_path / "share" / "vehkernel" / "calibration"
    fp = compute_extrinsic_fingerprint("rgbd_tilt_height", (0.18, 0.0, 0.14), (0.5, 4.0, 0.0), [111, 222])
    assert fp != 0

    path = save_calibration_report(
        "wheeltec-4wd-diff",
        profile_path=tmp_path / "wheeltec-4wd-diff.toml",
        mcu_fingerprints={"CAL_GYR_FP": 111, "CAL_TRIM_FP": 222},
        steps={
            "rgbd_tilt_height": {
                "fingerprint": fp,
                "sensor_name": "front_camera",
                "pose_xyz": [0.18, 0.0, 0.14],
                "pose_rpy_deg": [0.5, 4.0, 0.0],
                "inlier_ratio": 0.88,
                "rms_error_m": 0.004,
            }
        },
        report_dir=report_dir,
    )
    assert path == report_dir / "wheeltec-4wd-diff.toml"
    loaded = load_calibration_report("wheeltec-4wd-diff", report_dir=report_dir)
    assert loaded is not None
    assert loaded["vehicle"] == "wheeltec-4wd-diff"
    assert loaded["mcu_fingerprints"]["CAL_GYR_FP"] == 111
    assert loaded["steps"]["rgbd_tilt_height"]["fingerprint"] == fp
    assert loaded["steps"]["rgbd_tilt_height"]["inlier_ratio"] == pytest.approx(0.88)
