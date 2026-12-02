# SPDX-License-Identifier: GPL-3.0-or-later
"""Unit tests for live calibration preview, accuracy verification, HTTP API, and CLI dashboard."""

from __future__ import annotations

import json
import math
import random
import threading
import tomllib
import urllib.request
from typing import Any

import pytest

from vehkernel_calibrate.cli.vk_verify import format_cli_dashboard
from vehkernel_calibrate.core.live_verify import (
    LidarSpinCalibrator,
    MotionTracker,
    TemporalAlignFilter,
    TemporalFloorFilter,
    analyze_floor_frame,
    analyze_lidar_camera_alignment,
    format_verification_report_md,
    format_verification_report_toml,
    quaternion_to_rpy_deg,
)
from vehkernel_calibrate.core.math_extrinsics import LaserScan2D, _rotate_rpy_deg
from vehkernel_calibrate.web.live_monitor import create_http_server


def _link_to_optical(pt: tuple[float, float, float]) -> tuple[float, float, float]:
    """Inverse of optical_to_camera_link: (x_fwd, y_left, z_up) -> (x_right, y_down, z_fwd)."""
    return (-pt[1], -pt[2], pt[0])


def _make_floor_cloud(
    *,
    roll_deg: float,
    pitch_deg: float,
    cam_height_above_floor_m: float,
    clutter_fraction: float = 0.0,
    seed: int = 7,
) -> list[tuple[float, float, float]]:
    rng = random.Random(seed)
    pts: list[tuple[float, float, float]] = []
    # Inverse rotation from level to camera_link: R_x(-roll) * R_y(-pitch)
    r = math.radians(-roll_deg)
    p = math.radians(-pitch_deg)
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)

    n_total = 1200
    n_clutter = int(n_total * clutter_fraction)
    for i in range(n_total):
        if i < n_clutter:
            # Steep vertical clutter / wall blocking most of the lower view
            xw = rng.uniform(0.65, 0.72)
            yw = rng.uniform(-0.5, 0.5)
            zw = rng.uniform(-0.28, -0.02)
        else:
            xw = rng.uniform(0.6, 2.2)
            yw = rng.uniform(-0.7, 0.7)
            zw = -cam_height_above_floor_m
        # R_y(-p)
        x1 = xw * cp + zw * sp
        y1 = yw
        z1 = -xw * sp + zw * cp
        # R_x(-r)
        xl = x1
        yl = y1 * cr - z1 * sr
        zl = y1 * sr + z1 * cr
        pts.append(_link_to_optical((xl, yl, zl)))
    return pts


def _make_room_scan(
    *,
    robot_x: float = 0.0,
    robot_y: float = 0.0,
    robot_yaw_rad: float = 0.0,
    lidar_yaw_deg: float = 0.0,
    lidar_xy: tuple[float, float] = (-0.085, 0.0),
) -> LaserScan2D:
    # Rectangular box walls: x in [-2.0, +1.5], y in [-1.5, +1.5]
    n = 360
    angle_min = -math.pi
    angle_inc = 2.0 * math.pi / n
    ranges: list[float] = []
    c_r, s_r = math.cos(robot_yaw_rad), math.sin(robot_yaw_rad)
    lx_w = robot_x + c_r * lidar_xy[0] - s_r * lidar_xy[1]
    ly_w = robot_y + s_r * lidar_xy[0] + c_r * lidar_xy[1]
    yaw_total = robot_yaw_rad + math.radians(lidar_yaw_deg)

    for i in range(n):
        ang = angle_min + i * angle_inc + yaw_total
        dx = math.cos(ang)
        dy = math.sin(ang)
        best = 12.0
        for wx in (-2.0, 1.5):
            if abs(dx) > 1e-6:
                t = (wx - lx_w) / dx
                if t > 0.05:
                    y_hit = ly_w + t * dy
                    if -1.5 <= y_hit <= 1.5:
                        best = min(best, t)
        for wy in (-1.5, 1.5):
            if abs(dy) > 1e-6:
                t = (wy - ly_w) / dy
                if t > 0.05:
                    x_hit = lx_w + t * dx
                    if -2.0 <= x_hit <= 1.5:
                        best = min(best, t)
        ranges.append(best)
    return LaserScan2D(ranges=tuple(ranges), angle_min=angle_min, angle_increment=angle_inc)


def test_analyze_floor_frame_clean_and_cluttered() -> None:
    empty = analyze_floor_frame(
        [],
        camera_xyz=(0.135, 0.0375, 0.058),
        camera_rpy_deg=(0.0, 0.0, 0.0),
        base_height_m=0.2426,
    )
    assert not empty.has_data
    assert not empty.ready

    base_h = 0.2426
    cam_z = 0.058
    cloud = _make_floor_cloud(roll_deg=-0.8, pitch_deg=3.5, cam_height_above_floor_m=base_h + cam_z)
    res = analyze_floor_frame(
        cloud,
        camera_xyz=(0.135, 0.0375, cam_z),
        camera_rpy_deg=(-0.8, 3.5, 0.0),
        base_height_m=base_h,
    )
    assert res.has_data
    assert res.ready
    assert res.pitch_zone == "OPTIMAL"
    assert res.current_pass
    assert res.solved_pitch_deg == pytest.approx(3.5, abs=0.2)
    assert res.solved_roll_deg == pytest.approx(-0.8, abs=0.2)
    assert res.solved_camera_z_m == pytest.approx(cam_z, abs=0.005)
    assert res.rms_mm is not None and res.rms_mm < 5.0
    assert len(res.side_points_current) > 20
    assert len(res.side_points_solved) > 20

    # Heavy clutter should NOT raise; it should report ready=False and hide unstable solved estimates.
    cluttered = _make_floor_cloud(
        roll_deg=0.0,
        pitch_deg=3.5,
        cam_height_above_floor_m=base_h + cam_z,
        clutter_fraction=0.85,
    )
    res_bad = analyze_floor_frame(
        cluttered,
        camera_xyz=(0.135, 0.0375, cam_z),
        camera_rpy_deg=(0.0, 3.5, 0.0),
        base_height_m=base_h,
        fast_preview=True,
    )
    assert res_bad.has_data
    assert not res_bad.ready
    assert res_bad.solved_pitch_deg is None
    assert res_bad.side_points_solved == []
    assert res_bad.status_reason

    # TemporalFloorFilter rejects single-frame outliers via rolling median.
    flt = TemporalFloorFilter(window=5)
    for pitch_val in (3.4, 3.5, 18.0, 3.6, 3.5):
        f_cloud = _make_floor_cloud(roll_deg=-0.5, pitch_deg=pitch_val, cam_height_above_floor_m=base_h + cam_z)
        smoothed = flt.update(
            analyze_floor_frame(
                f_cloud,
                camera_xyz=(0.135, 0.0375, cam_z),
                camera_rpy_deg=(-0.5, 3.5, 0.0),
                base_height_m=base_h,
                fast_preview=True,
            )
        )
    assert smoothed.solved_pitch_deg == pytest.approx(3.5, abs=0.3)


def test_analyze_lidar_camera_alignment_and_footprint_clearances() -> None:
    lidar_xyz = (-0.085, 0.0, 0.155)
    cam_xyz = (0.135, 0.0375, 0.058)
    fp = [(0.150, 0.315), (0.150, -0.315), (-0.480, -0.315), (-0.480, 0.315)]
    scan = _make_room_scan(lidar_xy=(-0.085, 0.0))

    # Build RGB-D points on the front wall (x=1.5) and side walls (y=+-1.5) rotated by true yaw = +8.0 deg.
    true_yaw = 8.0
    rng = random.Random(19)
    cam_pts: list[tuple[float, float, float]] = []
    for _ in range(600):
        bx = 1.5
        by = rng.uniform(-1.5, 1.5)
        bz = rng.uniform(0.10, 0.22)
        dx, dy, dz = bx - cam_xyz[0], by - cam_xyz[1], bz - cam_xyz[2]
        lx, ly, lz = _rotate_rpy_deg((dx, dy, dz), 0.0, 0.0, -true_yaw)
        cam_pts.append(_link_to_optical((lx, ly, lz)))
    for side_y in (-1.5, 1.5):
        for _ in range(300):
            bx = rng.uniform(0.5, 1.5)
            by = side_y
            bz = rng.uniform(0.10, 0.22)
            dx, dy, dz = bx - cam_xyz[0], by - cam_xyz[1], bz - cam_xyz[2]
            lx, ly, lz = _rotate_rpy_deg((dx, dy, dz), 0.0, 0.0, -true_yaw)
            cam_pts.append(_link_to_optical((lx, ly, lz)))

    align = analyze_lidar_camera_alignment(
        scan,
        cam_pts,
        lidar_xyz=lidar_xyz,
        lidar_rpy_deg=(0.0, 0.0, 0.0),
        camera_xyz=cam_xyz,
        camera_rpy_deg=(0.0, 0.0, true_yaw),
        footprint_polygon=fp,
    )
    assert align.has_lidar and align.has_camera
    assert align.lidar_front_x_m == pytest.approx(1.5, abs=0.02)
    assert align.cam_front_x_m == pytest.approx(1.5, abs=0.02)
    assert align.front_pass
    assert align.yaw_ready
    assert align.solved_yaw_deg == pytest.approx(true_yaw, abs=1.0)
    # Fast preview mode + TemporalAlignFilter should also recover yaw accurately.
    fast_align = analyze_lidar_camera_alignment(
        scan,
        cam_pts,
        lidar_xyz=lidar_xyz,
        lidar_rpy_deg=(0.0, 0.0, 0.0),
        camera_xyz=cam_xyz,
        camera_rpy_deg=(0.0, 0.0, true_yaw),
        footprint_polygon=fp,
        fast_preview=True,
    )
    af = TemporalAlignFilter(window=3)
    sm_align = af.update(fast_align)
    assert sm_align.yaw_ready
    assert sm_align.solved_yaw_deg == pytest.approx(true_yaw, abs=1.0)
    # Front wall is at x=1.5, footprint front is 0.15 -> clearance ~ 1350 mm
    assert align.footprint_clearance_mm["front"] == pytest.approx(1350.0, abs=25.0)
    assert align.footprint_clearance_mm["rear"] == pytest.approx(1520.0, abs=25.0)


def test_motion_tracker_unwrapping_and_wheel_eval() -> None:
    mt = MotionTracker()
    mt.update_odom(1.0, 2.0, 0.0)
    mt.update_imu(0.2, -0.3, 0.0, 0.0)
    mt.reset_zero()

    # Drive 2.04 m forward (2% too long vs 2.00 m tape).
    mt.update_odom(3.04, 2.02, 0.0)
    ev = mt.evaluate_straight_line(measured_dist_m=2.0, current_wheel_radius_m=0.106)
    assert ev["error_pct"] == pytest.approx(2.0, abs=0.1)
    assert not ev["pass"]
    assert ev["suggested_wheel_radius_m"] == pytest.approx(0.106 * (2.0 / 2.04), abs=0.0002)

    # Rotate 3 full turns counterclockwise across +-pi wrap boundaries.
    mt.reset_zero()
    for step in range(1, 37):
        ang = math.radians(step * 30.0)
        wrapped = math.atan2(math.sin(ang), math.cos(ang))
        mt.update_odom(3.04, 2.02, wrapped)
    mt.update_imu(1.0, 1.2, 0.32, 1.0)
    snap = mt.snapshot()
    assert snap["unwrapped_yaw_deg"] == pytest.approx(1080.0, abs=0.5)
    assert snap["turns"] == pytest.approx(3.0, abs=0.01)
    assert snap["imu_spin_tilt_pass"]
    assert snap["max_abs_accel_x_mps2"] == pytest.approx(0.32, abs=0.01)


def test_lidar_spin_calibrator_state_machine() -> None:
    cal = LidarSpinCalibrator()
    true_yaw = 8.0
    s0 = _make_room_scan(robot_yaw_rad=0.0, lidar_yaw_deg=true_yaw)
    s1 = _make_room_scan(robot_yaw_rad=math.radians(25.0), lidar_yaw_deg=true_yaw)
    s2 = _make_room_scan(
        robot_x=0.5 * math.cos(math.radians(25.0)),
        robot_y=0.5 * math.sin(math.radians(25.0)),
        robot_yaw_rad=math.radians(25.0),
        lidar_yaw_deg=true_yaw,
    )
    st = cal.start_spin(s0)
    assert st["stage"] == "spinning"
    # Integrate 25 deg over 1.0 s
    rate = math.radians(25.0)
    for k in range(21):
        cal.feed_gyro(k * 0.05, rate)
    st = cal.finish_spin(s1)
    assert st["stage"] == "driving_forward"
    st = cal.finish_forward(s2)
    assert st["stage"] == "ready"
    assert st["result"] is not None
    assert st["result"]["yaw_deg"] == pytest.approx(true_yaw, abs=1.5)


def test_reports_http_server_and_cli_dashboard() -> None:
    roll, pitch, yaw = quaternion_to_rpy_deg(0.0, 0.0, 0.0, 1.0)
    assert (roll, pitch, yaw) == (0.0, 0.0, 0.0)

    floor = analyze_floor_frame(
        _make_floor_cloud(roll_deg=0.0, pitch_deg=3.0, cam_height_above_floor_m=0.3006),
        camera_xyz=(0.135, 0.0375, 0.058),
        camera_rpy_deg=(0.0, 3.0, 0.0),
        base_height_m=0.2426,
    )
    align = analyze_lidar_camera_alignment(
        _make_room_scan(),
        [],
        lidar_xyz=(-0.085, 0.0, 0.155),
        lidar_rpy_deg=(0.0, 0.0, 0.0),
        camera_xyz=(0.135, 0.0375, 0.058),
        camera_rpy_deg=(0.0, 3.0, 0.0),
        footprint_polygon=[(0.15, 0.315), (0.15, -0.315), (-0.48, -0.315), (-0.48, 0.315)],
        run_yaw_solver=False,
    )
    motion = MotionTracker().snapshot()
    toml_str = format_verification_report_toml(
        vehicle_name="wheeltec-4wd-diff",
        profile_path="/tmp/wheeltec-4wd-diff.toml",
        base_height_m=0.2426,
        lidar_pose={"xyz": [-0.085, 0.0, 0.155], "rpy_deg": [0.0, 0.0, 1.71]},
        camera_pose={"xyz": [0.135, 0.0375, 0.058], "rpy_deg": [0.0, 3.0, 0.0]},
        floor=floor,
        align=align,
        motion=motion,
    )
    parsed = tomllib.loads(toml_str)
    assert parsed["vehicle"] == "wheeltec-4wd-diff"
    assert parsed["floor"]["ready"] is True

    md_str = format_verification_report_md(
        vehicle_name="wheeltec-4wd-diff",
        profile_path="/tmp/wheeltec-4wd-diff.toml",
        base_height_m=0.2426,
        lidar_pose={"xyz": [-0.085, 0.0, 0.155], "rpy_deg": [0.0, 0.0, 1.71]},
        camera_pose={"xyz": [0.135, 0.0375, 0.058], "rpy_deg": [0.0, 3.0, 0.0]},
        floor=floor,
        align=align,
        motion=motion,
    )
    assert "# Verification Report: `wheeltec-4wd-diff`" in md_str

    state_payload: dict[str, Any] = {
        "profile": {
            "vehicle": "wheeltec-4wd-diff",
            "profile_path": "/tmp/wheeltec-4wd-diff.toml",
            "base_height_m": 0.2426,
            "wheel_radius_m": 0.106,
            "front_lidar": {"name": "front_lidar", "xyz": [-0.085, 0.0, 0.155], "rpy_deg": [0.0, 0.0, 1.71]},
            "front_camera": {"name": "front_camera", "xyz": [0.135, 0.0375, 0.058], "rpy_deg": [0.0, 3.0, 0.0]},
        },
        "ages_s": {"camera": 0.1, "lidar": 0.1, "odom": 0.1, "imu": 0.1},
        "floor": floor.to_dict(),
        "align": align.to_dict(),
        "motion": motion,
        "wheel_eval": None,
        "lidar_cal": LidarSpinCalibrator().status(),
        "last_commit_note": "",
    }
    dash = format_cli_dashboard(state_payload)
    assert "RGB-D FLOOR" in dash
    assert "LIDAR <-> CAM" in dash

    class _DummyMonitor:
        def get_snapshot(self) -> dict[str, Any]:
            return state_payload

        def zero_motion(self) -> dict[str, Any]:
            return motion

    server = create_http_server(_DummyMonitor(), host="127.0.0.1", port=0)
    port = server.server_address[1]
    t = threading.Thread(target=server.serve_forever, daemon=True)
    t.start()
    try:
        with urllib.request.urlopen(f"http://127.0.0.1:{port}/", timeout=3) as resp:
            assert resp.status == 200
            html = resp.read().decode("utf-8")
            assert "Vehkernel Live Calibration" in html

        with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/state", timeout=3) as resp:
            assert resp.status == 200
            got = json.loads(resp.read().decode("utf-8"))
            assert got["profile"]["vehicle"] == "wheeltec-4wd-diff"

        req = urllib.request.Request(
            f"http://127.0.0.1:{port}/api/motion/zero",
            data=b"{}",
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with urllib.request.urlopen(req, timeout=3) as resp:
            assert resp.status == 200
    finally:
        server.shutdown()
        server.server_close()
