# SPDX-License-Identifier: GPL-3.0-or-later
"""L5 ROS2 Jazzy integration test for extrinsic calibration over PointCloud2 and LaserScan."""

from __future__ import annotations

import math
import random
import struct
from pathlib import Path
from typing import Any

import pytest

rclpy = pytest.importorskip("rclpy")
sensor_msgs = pytest.importorskip("sensor_msgs.msg")

from sensor_msgs.msg import LaserScan, PointCloud2, PointField  # noqa: E402

from vehkernel_calibrate.core.dag import CalibrationDag, StepState  # noqa: E402
from vehkernel_calibrate.core.session import (  # noqa: E402
    CalibrationSession,
    CommitResult,
    ConfirmPrompt,
    PreviewResult,
    StartStep,
)
from vehkernel_calibrate.routines.extrinsics import (  # noqa: E402
    parse_laserscan_2d,
    parse_pointcloud2_xyz,
    register_extrinsic_routines,
)


def _pack_pointcloud2(points: list[tuple[float, float, float]]) -> PointCloud2:
    msg = PointCloud2()
    msg.height = 1
    msg.width = len(points)
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = 12 * len(points)
    msg.is_dense = True
    msg.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    buf = bytearray(12 * len(points))
    for i, (x, y, z) in enumerate(points):
        struct.pack_into("<fff", buf, i * 12, x, y, z)
    msg.data = bytes(buf)
    return msg


def _make_ros_laserscan(
    *,
    robot_x: float = 0.0,
    robot_y: float = 0.0,
    robot_yaw_rad: float = 0.0,
    lidar_yaw_deg: float = 0.0,
) -> LaserScan:
    num_beams = 360
    angle_min = -math.pi
    angle_inc = (2.0 * math.pi) / num_beams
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
    ranges: list[float] = []
    yaw_rad = math.radians(lidar_yaw_deg)
    for i in range(num_beams):
        ang_w = robot_yaw_rad + angle_min + i * angle_inc + yaw_rad
        dx, dy = math.cos(ang_w), math.sin(ang_w)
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

    msg = LaserScan()
    msg.angle_min = angle_min
    msg.angle_increment = angle_inc
    msg.range_min = 0.05
    msg.range_max = 12.0
    msg.ranges = ranges
    return msg


class _Ros2StubTransport:
    def __init__(self) -> None:
        self.callbacks: dict[str, list[Any]] = {}
        self.queue: list[tuple[str, Any]] = []

    def list_params(self) -> dict[str, int | float]:
        return {}

    def get_param(self, name: str) -> int | float:
        raise KeyError(name)

    def set_param(self, name: str, value: int | float) -> None:
        pass

    def subscribe_telemetry(self, topic: str, callback: Any) -> None:
        self.callbacks.setdefault(topic, []).append(callback)

    def push(self, topic: str, msg: Any) -> None:
        self.queue.append((topic, msg))

    def poll(self, timeout_s: float = 0.05) -> None:
        if self.queue:
            topic, msg = self.queue.pop(0)
            for cb in self.callbacks.get(topic, []):
                cb(msg)

    def wait_flash_saved(self, timeout_s: float = 5.0) -> bool:
        return True


def test_l5_ros2_extrinsics_pipeline(tmp_path: Path) -> None:
    bringup_root = Path(__file__).resolve().parents[2] / "vehkernel_bringup"
    shipped_profile = bringup_root / "vehicles" / "wheeltec-4wd-diff.toml"

    # Build a synthetic PointCloud2 floor at pitch=5.0 deg, cam_z_above_footprint=0.25 m.
    rng = random.Random(11)
    p_rad = math.radians(5.0)
    cp, sp = math.cos(p_rad), math.sin(p_rad)
    opt_pts: list[tuple[float, float, float]] = []
    for _ in range(1500):
        xw = rng.uniform(0.6, 2.5)
        yw = rng.uniform(-0.8, 0.8)
        zw = -0.25
        # Inverse pitch R_y(-p) in camera_link:
        xl = xw * cp - zw * sp
        yl = yw
        zl = xw * sp + zw * cp
        opt_pts.append((-yl, -zl, xl))
    pc2 = _pack_pointcloud2(opt_pts)
    assert len(parse_pointcloud2_xyz(pc2)) == 1500

    scan0 = _make_ros_laserscan(robot_yaw_rad=0.0, lidar_yaw_deg=10.0)
    scan1 = _make_ros_laserscan(robot_yaw_rad=math.radians(30.0), lidar_yaw_deg=10.0)
    scan2 = _make_ros_laserscan(
        robot_x=0.5 * math.cos(math.radians(30.0)),
        robot_y=0.5 * math.sin(math.radians(30.0)),
        robot_yaw_rad=math.radians(30.0),
        lidar_yaw_deg=10.0,
    )
    assert len(parse_laserscan_2d(scan0).ranges) == 360

    dag = CalibrationDag()
    for sid in ("board_orientation", "frame_geometry", "gyro_bias", "accel_6face", "board_alignment", "motor_id"):
        dag.mark_valid(sid, fingerprint=999)

    transport = _Ros2StubTransport()
    session = CalibrationSession(transport, dag=dag)
    register_extrinsic_routines(session, transport)

    user_dir = tmp_path / "user_vehicles"
    report_dir = tmp_path / "reports"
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
    transport.push("pointcloud", pc2)
    transport.push("pointcloud", pc2)
    ev1 = session.dispatch(StartStep(step_id="rgbd_tilt_height", options=opts))
    assert any(isinstance(e, PreviewResult) for e in ev1)
    session.dispatch(CommitResult(step_id="rgbd_tilt_height"))
    assert dag.state("rgbd_tilt_height") == StepState.VALID

    user_profile = user_dir / "wheeltec-4wd-diff.toml"
    lidar_opts = {**opts, "profile_path": str(user_profile), "delta_psi_imu_rad": math.radians(30.0)}
    transport.push("laserscan", scan0)
    session.dispatch(StartStep(step_id="lidar_orientation", options=lidar_opts))
    transport.push("laserscan", scan1)
    session.dispatch(ConfirmPrompt(step_id="lidar_orientation", prompt_id="spin_complete", response="ok"))
    transport.push("laserscan", scan2)
    ev2 = session.dispatch(ConfirmPrompt(step_id="lidar_orientation", prompt_id="forward_complete", response="ok"))
    assert any(isinstance(e, PreviewResult) for e in ev2)
    session.dispatch(CommitResult(step_id="lidar_orientation"))
    assert dag.state("lidar_orientation") == StepState.VALID
