# SPDX-License-Identifier: GPL-3.0-or-later
"""Seam A pure-Python unit tests for extrinsic calibration solvers and routines (zero ROS2)."""

from __future__ import annotations

import math
import random
import time
from pathlib import Path
from typing import Any

import pytest

from vehkernel_calibrate.core.dag import CalibrationDag, StepState
from vehkernel_calibrate.core.math_extrinsics import (
    LaserScan2D,
    solve_lidar_orientation,
    solve_rgbd_tilt_height,
    solve_rgbd_yaw,
)
from vehkernel_calibrate.core.math_imu import CalibrationMathError
from vehkernel_calibrate.core.session import (
    CalibrationSession,
    CancelStep,
    CommitResult,
    ConfirmPrompt,
    PreviewResult,
    StartStep,
)
from vehkernel_calibrate.routines.extrinsics import register_extrinsic_routines


def _camera_link_to_optical(pt: tuple[float, float, float]) -> tuple[float, float, float]:
    """Inverse of optical_to_camera_link: (x_fwd, y_left, z_up) -> (x_right, y_down, z_fwd)."""
    return (-pt[1], -pt[2], pt[0])


def _inv_rotate_rpy_deg(
    pt: tuple[float, float, float], roll_deg: float, pitch_deg: float, yaw_deg: float
) -> tuple[float, float, float]:
    """Applies (R_z(yaw) * R_y(pitch) * R_x(roll))^T to pt."""
    r = math.radians(roll_deg)
    p = math.radians(pitch_deg)
    y = math.radians(yaw_deg)
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)

    # R_z(-y)
    x1 = pt[0] * cy + pt[1] * sy
    y1 = -pt[0] * sy + pt[1] * cy
    z1 = pt[2]
    # R_y(-p)
    x2 = x1 * cp - z1 * sp
    y2 = y1
    z2 = x1 * sp + z1 * cp
    # R_x(-r)
    return (
        x2,
        y2 * cr + z2 * sr,
        -y2 * sr + z2 * cr,
    )


def _make_synthetic_floor_cloud(
    *,
    roll_deg: float,
    pitch_deg: float,
    cam_z_above_footprint: float,
    n_floor: int = 3000,
    n_outliers: int = 300,
    noise_m: float = 0.002,
    seed: int = 1,
) -> list[tuple[float, float, float]]:
    rng = random.Random(seed)
    pts: list[tuple[float, float, float]] = []
    for _ in range(n_floor):
        # Floor in world/footprint frame: z_world = 0, camera at (0, 0, cam_z_above_footprint).
        x_w = rng.uniform(0.6, 2.8)
        y_w = rng.uniform(-1.0, 1.0)
        z_w = rng.gauss(0.0, noise_m)
        rel = (x_w, y_w, z_w - cam_z_above_footprint)
        cam_link = _inv_rotate_rpy_deg(rel, roll_deg, pitch_deg, 0.0)
        pts.append(_camera_link_to_optical(cam_link))

    for _ in range(n_outliers):
        # Wall / obstacle points above floor
        x_w = rng.uniform(1.0, 2.5)
        y_w = rng.uniform(-0.8, 0.8)
        z_w = rng.uniform(0.2, 0.8)
        rel = (x_w, y_w, z_w - cam_z_above_footprint)
        cam_link = _inv_rotate_rpy_deg(rel, roll_deg, pitch_deg, 0.0)
        pts.append(_camera_link_to_optical(cam_link))
    return pts


def _make_box_scan(
    *,
    robot_x: float = 0.0,
    robot_y: float = 0.0,
    robot_yaw_rad: float = 0.0,
    lidar_roll_deg: float = 0.0,
    lidar_yaw_deg: float = 0.0,
    num_beams: int = 360,
) -> LaserScan2D:
    """Ray-casts an asymmetric rectangular room [-3, 4] x [-2.5, 3.5] with a pillar."""
    angle_min = -math.pi
    angle_inc = (2.0 * math.pi) / num_beams
    ranges: list[float] = []
    walls = [
        (-3.0, -2.5, 4.0, -2.5),
        (4.0, -2.5, 4.0, 3.5),
        (4.0, 3.5, -3.0, 3.5),
        (-3.0, 3.5, -3.0, -2.5),
        (1.5, 1.0, 2.2, 1.0),
        (2.2, 1.0, 2.2, 1.8),
        (2.2, 1.8, 1.5, 1.8),
        (1.5, 1.8, 1.5, 1.0),
    ]
    lidar_yaw_rad = math.radians(lidar_yaw_deg)
    inverted = abs(abs(lidar_roll_deg) - 180.0) < 1.0

    for i in range(num_beams):
        ang_local = angle_min + i * angle_inc
        # Ray angle in base_link
        ang_base = -ang_local + lidar_yaw_rad if inverted else ang_local + lidar_yaw_rad
        ang_world = robot_yaw_rad + ang_base
        dx = math.cos(ang_world)
        dy = math.sin(ang_world)

        best_t = 12.0
        for x1, y1, x2, y2 in walls:
            sx, sy = x2 - x1, y2 - y1
            denom = dx * sy - dy * sx
            if abs(denom) < 1e-9:
                continue
            qx, qy = x1 - robot_x, y1 - robot_y
            t = (qx * sy - qy * sx) / denom
            u = (qx * dy - qy * dx) / denom
            if t > 0.05 and 0.0 <= u <= 1.0 and t < best_t:
                best_t = t
        ranges.append(best_t)

    return LaserScan2D(ranges=tuple(ranges), angle_min=angle_min, angle_increment=angle_inc)


def test_rgbd_tilt_height_recovers_pose_and_is_fast() -> None:
    # 76,800 points (320x240) to verify striding + pure-Python RANSAC < 50 ms.
    big_cloud = _make_synthetic_floor_cloud(
        roll_deg=-2.5,
        pitch_deg=8.0,
        cam_z_above_footprint=0.25,
        n_floor=70000,
        n_outliers=6800,
        seed=7,
    )
    cloud2 = _make_synthetic_floor_cloud(
        roll_deg=-2.5,
        pitch_deg=8.0,
        cam_z_above_footprint=0.25,
        n_floor=4000,
        n_outliers=300,
        seed=8,
    )
    t0 = time.perf_counter()
    res = solve_rgbd_tilt_height([big_cloud, cloud2], base_height_m=0.106, seed=42)
    elapsed_ms = (time.perf_counter() - t0) * 1000.0

    assert elapsed_ms < 250.0  # comfortably fast in pure Python
    assert abs(res.roll_deg - (-2.5)) < 0.3
    assert abs(res.pitch_deg - 8.0) < 0.3
    assert abs(res.height_above_footprint_m - 0.25) < 0.01
    assert abs(res.height_above_base_link_m - (0.25 - 0.106)) < 0.01
    assert res.inlier_ratio >= 0.30
    assert res.rms_error_m < 0.015
    assert res.frame_consistency_deg < 0.5


def test_rgbd_tilt_height_rejects_low_inliers_and_inconsistent_frames() -> None:
    bad_cloud = _make_synthetic_floor_cloud(
        roll_deg=0.0, pitch_deg=0.0, cam_z_above_footprint=1.0, n_floor=200, n_outliers=2000
    )
    with pytest.raises(CalibrationMathError) as exc_info:
        solve_rgbd_tilt_height([bad_cloud])
    assert exc_info.value.code in ("low_floor_inlier_ratio", "floor_plane_not_found")

    c1 = _make_synthetic_floor_cloud(roll_deg=0.0, pitch_deg=5.0, cam_z_above_footprint=0.3, seed=1)
    c2 = _make_synthetic_floor_cloud(roll_deg=0.0, pitch_deg=8.0, cam_z_above_footprint=0.3, seed=2)
    with pytest.raises(CalibrationMathError) as exc_info2:
        solve_rgbd_tilt_height([c1, c2])
    assert exc_info2.value.code == "inconsistent_frames"


@pytest.mark.parametrize("roll_deg,yaw_deg", [(0.0, 0.0), (0.0, 90.0), (180.0, -45.0)])
def test_lidar_orientation_detects_roll_and_yaw(roll_deg: float, yaw_deg: float) -> None:
    dpsi_rad = math.radians(35.0)
    spin0 = _make_box_scan(robot_yaw_rad=0.0, lidar_roll_deg=roll_deg, lidar_yaw_deg=yaw_deg)
    spin1 = _make_box_scan(robot_yaw_rad=dpsi_rad, lidar_roll_deg=roll_deg, lidar_yaw_deg=yaw_deg)

    fwd0 = spin1
    fwd1 = _make_box_scan(
        robot_x=0.5 * math.cos(dpsi_rad),
        robot_y=0.5 * math.sin(dpsi_rad),
        robot_yaw_rad=dpsi_rad,
        lidar_roll_deg=roll_deg,
        lidar_yaw_deg=yaw_deg,
    )
    ret0 = fwd1
    ret1 = spin1

    res = solve_lidar_orientation(
        spin0,
        spin1,
        dpsi_rad,
        fwd0,
        fwd1,
        return_scan_before=ret0,
        return_scan_after=ret1,
    )
    assert res.roll_deg == pytest.approx(roll_deg, abs=0.1)
    assert res.inverted == (roll_deg == 180.0)
    assert abs(((res.yaw_deg - yaw_deg + 180.0) % 360.0) - 180.0) < 3.0
    assert res.yaw_consistency_deg < 2.0


def test_rgbd_yaw_aligns_camera_slice_to_lidar() -> None:
    true_cam_yaw = 14.0
    lidar_scan = _make_box_scan(lidar_roll_deg=0.0, lidar_yaw_deg=0.0)

    # Project LiDAR walls into 3D points at z_base = 0.18 +/- 0.05 m, then rotate into camera optical frame.
    cam_pts: list[tuple[float, float, float]] = []
    for i, r in enumerate(lidar_scan.ranges):
        if r >= 10.0:
            continue
        ang = lidar_scan.angle_min + i * lidar_scan.angle_increment
        bx = r * math.cos(ang)
        by = r * math.sin(ang)
        for dz in (-0.04, 0.0, 0.04):
            rel = (bx - 0.18, by, 0.18 + dz - 0.14)
            cam_link = _inv_rotate_rpy_deg(rel, 0.0, 0.0, true_cam_yaw)
            cam_pts.append(_camera_link_to_optical(cam_link))

    res = solve_rgbd_yaw(
        cam_pts,
        lidar_scan,
        camera_roll_deg=0.0,
        camera_pitch_deg=0.0,
        camera_z_m=0.14,
        camera_xy_m=(0.18, 0.0),
        lidar_xyz_m=(0.0, 0.0, 0.18),
        lidar_rpy_deg=(0.0, 0.0, 0.0),
    )
    assert abs(res.yaw_deg - true_cam_yaw) < 1.5
    assert res.after_residual_deg <= res.before_residual_deg


class _FakeExtrinsicTransport:
    def __init__(self) -> None:
        self.params: dict[str, int | float] = {}
        self.callbacks: dict[str, list[Any]] = {"imu": [], "pointcloud": [], "laserscan": []}
        self._script: list[tuple[str, Any]] = []

    def list_params(self) -> dict[str, int | float]:
        return dict(self.params)

    def get_param(self, name: str) -> int | float:
        return self.params[name]

    def set_param(self, name: str, value: int | float) -> None:
        self.params[name] = value

    def subscribe_telemetry(self, topic: str, callback: Any) -> None:
        self.callbacks.setdefault(topic, []).append(callback)

    def queue_message(self, topic: str, msg: Any) -> None:
        self._script.append((topic, msg))

    def poll(self, timeout_s: float = 0.05) -> None:
        if self._script:
            topic, msg = self._script.pop(0)
            for cb in self.callbacks.get(topic, []):
                cb(msg)

    def wait_flash_saved(self, timeout_s: float = 5.0) -> bool:
        return True


class _DummyCloud:
    def __init__(self, points: list[tuple[float, float, float]]) -> None:
        self.points = points


def test_extrinsic_session_lifecycle_and_cancel_safety(tmp_path: Path) -> None:
    bringup_root = Path(__file__).resolve().parents[2] / "vehkernel_bringup"
    shipped_profile = bringup_root / "vehicles" / "wheeltec-4wd-diff.toml"
    user_dir = tmp_path / "user_vehicles"
    report_dir = tmp_path / "cal_reports"

    dag = CalibrationDag()
    for sid in ("board_orientation", "frame_geometry", "gyro_bias", "accel_6face", "board_alignment", "motor_id"):
        dag.mark_valid(sid, fingerprint=12345)

    transport = _FakeExtrinsicTransport()
    session = CalibrationSession(transport, dag=dag)
    register_extrinsic_routines(session, transport)

    # Queue floor clouds and cancel before CommitResult -> user_dir must remain empty.
    floor_cloud = _make_synthetic_floor_cloud(roll_deg=0.0, pitch_deg=6.0, cam_z_above_footprint=0.246)
    for _ in range(3):
        transport.queue_message("pointcloud", _DummyCloud(floor_cloud))

    opts = {
        "profile_path": str(shipped_profile),
        "user_dir": user_dir,
        "shipped_dir": shipped_profile.parent,
        "sensors_dir": bringup_root / "sensors",
        "localization_dir": bringup_root / "localization",
        "report_dir": report_dir,
        "imu_samples": 0,
        "frame_count": 2,
    }
    events = session.dispatch(StartStep(step_id="rgbd_tilt_height", options=opts))
    assert any(isinstance(e, PreviewResult) for e in events)
    session.dispatch(CancelStep(step_id="rgbd_tilt_height"))
    assert not (user_dir / "wheeltec-4wd-diff.toml").exists()

    # Now run and commit rgbd_tilt_height.
    for _ in range(2):
        transport.queue_message("pointcloud", _DummyCloud(floor_cloud))
    session.dispatch(StartStep(step_id="rgbd_tilt_height", options=opts))
    commit_events = session.dispatch(CommitResult(step_id="rgbd_tilt_height"))
    assert any(e.new_state == StepState.VALID.value for e in commit_events if hasattr(e, "new_state"))
    user_profile = user_dir / "wheeltec-4wd-diff.toml"
    assert user_profile.is_file()
    assert (report_dir / "wheeltec-4wd-diff.toml").is_file()

    # Run and commit lidar_orientation.
    spin0 = _make_box_scan(robot_yaw_rad=0.0, lidar_yaw_deg=15.0)
    spin1 = _make_box_scan(robot_yaw_rad=math.radians(30.0), lidar_yaw_deg=15.0)
    fwd1 = _make_box_scan(
        robot_x=0.5 * math.cos(math.radians(30.0)),
        robot_y=0.5 * math.sin(math.radians(30.0)),
        robot_yaw_rad=math.radians(30.0),
        lidar_yaw_deg=15.0,
    )
    lidar_opts = {**opts, "profile_path": str(user_profile), "delta_psi_imu_rad": math.radians(30.0)}
    transport.queue_message("laserscan", spin0)
    session.dispatch(StartStep(step_id="lidar_orientation", options=lidar_opts))
    transport.queue_message("laserscan", spin1)
    session.dispatch(ConfirmPrompt(step_id="lidar_orientation", prompt_id="spin_complete", response="ok"))
    transport.queue_message("laserscan", fwd1)
    ev_fwd = session.dispatch(ConfirmPrompt(step_id="lidar_orientation", prompt_id="forward_complete", response="ok"))
    assert any(isinstance(e, PreviewResult) for e in ev_fwd)
    session.dispatch(CommitResult(step_id="lidar_orientation"))
    assert dag.state("lidar_orientation") == StepState.VALID
