# SPDX-License-Identifier: GPL-3.0-or-later
"""Unit tests for vehkernel_bringup.icp_odom_tf_broadcaster."""

from __future__ import annotations

import math
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import pytest

_PKG_ROOT = Path(__file__).resolve().parent.parent
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from vehkernel_bringup.icp_odom_tf_broadcaster import (  # noqa: E402
    Pose3D,
    compose_transforms,
    compute_future_stamp_ns,
    compute_parent_to_child_transform,
    is_lookup_skew_acceptable,
)


def _quat_from_euler(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    """Convert ZYX Euler angles (rad) to quaternion (x, y, z, w)."""
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def _assert_poses_close(actual: Pose3D, expected: Pose3D, tol: float = 1e-9) -> None:
    assert actual.tx == pytest.approx(expected.tx, abs=tol)
    assert actual.ty == pytest.approx(expected.ty, abs=tol)
    assert actual.tz == pytest.approx(expected.tz, abs=tol)

    # Quaternions q and -q represent the same 3D rotation.
    dot = (
        actual.qx * expected.qx
        + actual.qy * expected.qy
        + actual.qz * expected.qz
        + actual.qw * expected.qw
    )
    sign = -1.0 if dot < 0.0 else 1.0
    assert actual.qx == pytest.approx(sign * expected.qx, abs=tol)
    assert actual.qy == pytest.approx(sign * expected.qy, abs=tol)
    assert actual.qz == pytest.approx(sign * expected.qz, abs=tol)
    assert actual.qw == pytest.approx(sign * expected.qw, abs=tol)


def test_identity_transform() -> None:
    identity = Pose3D()
    result = compute_parent_to_child_transform(identity, identity)
    _assert_poses_close(result, identity)


def test_pure_translation() -> None:
    icp_to_base = Pose3D(tx=5.0, ty=-2.0, tz=1.25)
    odom_to_base = Pose3D(tx=1.5, ty=0.5, tz=-0.25)
    result = compute_parent_to_child_transform(icp_to_base, odom_to_base)
    _assert_poses_close(result, Pose3D(tx=3.5, ty=-2.5, tz=1.5))
    _assert_poses_close(compose_transforms(result, odom_to_base), icp_to_base)


def test_pure_2d_yaw() -> None:
    # Robot moved +1 m along X in odom, rotated by +90 deg in odom.
    # In icp_odom, robot is at (2, 3, 0) rotated by +180 deg.
    # Expected icp_odom -> odom: rotated by +90 deg, so odom +X points along icp_odom +Y.
    q_icp = _quat_from_euler(0.0, 0.0, math.pi)
    q_odom = _quat_from_euler(0.0, 0.0, math.pi / 2.0)
    icp_to_base = Pose3D(tx=2.0, ty=3.0, tz=0.0, qx=q_icp[0], qy=q_icp[1], qz=q_icp[2], qw=q_icp[3])
    odom_to_base = Pose3D(tx=1.0, ty=0.0, tz=0.0, qx=q_odom[0], qy=q_odom[1], qz=q_odom[2], qw=q_odom[3])

    result = compute_parent_to_child_transform(icp_to_base, odom_to_base)
    q_expected = _quat_from_euler(0.0, 0.0, math.pi / 2.0)
    expected = Pose3D(
        tx=2.0,
        ty=2.0,
        tz=0.0,
        qx=q_expected[0],
        qy=q_expected[1],
        qz=q_expected[2],
        qw=q_expected[3],
    )
    _assert_poses_close(result, expected)
    _assert_poses_close(compose_transforms(result, odom_to_base), icp_to_base)


def test_full_3d_roll_pitch_yaw_composition() -> None:
    q_icp = _quat_from_euler(0.21, -0.37, 1.15)
    q_odom = _quat_from_euler(-0.14, 0.28, -0.73)
    icp_to_base = Pose3D(
        tx=4.2,
        ty=-1.8,
        tz=0.65,
        qx=q_icp[0],
        qy=q_icp[1],
        qz=q_icp[2],
        qw=q_icp[3],
    )
    odom_to_base = Pose3D(
        tx=-0.9,
        ty=2.4,
        tz=-0.3,
        qx=q_odom[0],
        qy=q_odom[1],
        qz=q_odom[2],
        qw=q_odom[3],
    )

    icp_to_odom = compute_parent_to_child_transform(icp_to_base, odom_to_base)
    reconstructed = compose_transforms(icp_to_odom, odom_to_base)
    _assert_poses_close(reconstructed, icp_to_base, tol=1e-9)


def test_non_unit_quaternion_normalization() -> None:
    q_icp = _quat_from_euler(0.1, -0.2, 0.5)
    q_odom = _quat_from_euler(-0.05, 0.15, -0.3)

    icp_unscaled = Pose3D(1.0, 2.0, 3.0, *(3.5 * c for c in q_icp))
    odom_unscaled = Pose3D(-0.5, 0.25, 0.75, *(0.2 * c for c in q_odom))

    icp_unit = Pose3D(1.0, 2.0, 3.0, *q_icp)
    odom_unit = Pose3D(-0.5, 0.25, 0.75, *q_odom)

    result_unscaled = compute_parent_to_child_transform(icp_unscaled, odom_unscaled)
    result_unit = compute_parent_to_child_transform(icp_unit, odom_unit)
    _assert_poses_close(result_unscaled, result_unit, tol=1e-9)


@pytest.mark.parametrize(
    "bad_pose",
    [
        Pose3D(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
        Pose3D(0.0, 0.0, 0.0, 1e-15, 0.0, 0.0, 0.0),
        Pose3D(0.0, 0.0, 0.0, float("nan"), 0.0, 0.0, 1.0),
        Pose3D(float("inf"), 0.0, 0.0, 0.0, 0.0, 0.0, 1.0),
    ],
)
def test_degenerate_quaternion_or_translation_rejected(bad_pose: Pose3D) -> None:
    with pytest.raises(ValueError):
        compute_parent_to_child_transform(bad_pose, Pose3D())
    with pytest.raises(ValueError):
        compute_parent_to_child_transform(Pose3D(), bad_pose)


def test_compute_future_stamp_ns_monotonic_clamping() -> None:
    # Normal forward progress: now + 0.15 s
    stamp_1 = compute_future_stamp_ns(now_ns=1_000_000_000, tf_tolerance_sec=0.15, last_stamp_ns=0)
    assert stamp_1 == 1_150_000_000

    # Clock jitter backward: clamped to last_stamp_ns
    stamp_2 = compute_future_stamp_ns(now_ns=900_000_000, tf_tolerance_sec=0.15, last_stamp_ns=stamp_1)
    assert stamp_2 == stamp_1

    # Next tick advances normally
    stamp_3 = compute_future_stamp_ns(now_ns=1_050_000_000, tf_tolerance_sec=0.15, last_stamp_ns=stamp_2)
    assert stamp_3 == 1_200_000_000


def test_is_lookup_skew_acceptable() -> None:
    # Exact match
    assert is_lookup_skew_acceptable(1_000_000_000, 1_000_000_000, 0.025)
    # Within skew (25 ms boundary, both directions)
    assert is_lookup_skew_acceptable(1_000_000_000, 1_025_000_000, 0.025)
    assert is_lookup_skew_acceptable(1_000_000_000, 975_000_000, 0.025)
    # Exceeding skew (25.000001 ms)
    assert not is_lookup_skew_acceptable(1_000_000_000, 1_025_000_001, 0.025)
    assert not is_lookup_skew_acceptable(1_000_000_000, 974_999_999, 0.025)
    # Zero or non-positive timestamps bypass skew check
    assert is_lookup_skew_acceptable(0, 1_000_000_000, 0.025)
    assert is_lookup_skew_acceptable(1_000_000_000, 0, 0.025)
    assert is_lookup_skew_acceptable(0, 0, 0.0)
    # Negative or non-finite max_skew_sec rejected
    with pytest.raises(ValueError):
        is_lookup_skew_acceptable(1_000_000_000, 1_000_000_000, -0.001)
    with pytest.raises(ValueError):
        is_lookup_skew_acceptable(1_000_000_000, 1_000_000_000, float("nan"))


def test_broadcaster_node_fallback_and_future_stamp() -> None:
    rclpy = pytest.importorskip("rclpy")
    from nav_msgs.msg import Odometry
    from tf2_ros import TransformException

    from vehkernel_bringup.icp_odom_tf_broadcaster import IcpOdomTfBroadcaster

    rclpy.init()
    try:
        node = IcpOdomTfBroadcaster()
        try:
            odom_tf = SimpleNamespace(
                transform=SimpleNamespace(
                    translation=SimpleNamespace(x=1.0, y=0.0, z=0.0),
                    rotation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
                )
            )
            # First lookup (exact stamp) raises TransformException; fallback (latest) succeeds.
            mock_lookup = mock.Mock(side_effect=[TransformException("jitter"), odom_tf])
            mock_send = mock.Mock()
            mock_clock = mock.Mock()
            mock_clock.now.return_value = SimpleNamespace(nanoseconds=2_000_000_000)

            with (
                mock.patch.object(node._tf_buffer, "lookup_transform", mock_lookup),
                mock.patch.object(node._tf_broadcaster, "sendTransform", mock_send),
                mock.patch.object(node, "get_clock", return_value=mock_clock),
            ):
                msg = Odometry()
                msg.header.frame_id = "icp_odom"
                msg.header.stamp.sec = 1
                msg.header.stamp.nanosec = 950_000_000
                msg.pose.pose.position.x = 3.0
                msg.pose.pose.position.y = -1.0
                msg.pose.pose.position.z = 0.0
                msg.pose.pose.orientation.w = 1.0

                node._on_odom(msg)
                assert mock_lookup.call_count == 2
                assert mock_send.call_count == 1
                sent = mock_send.call_args.args[0]
                assert sent.header.frame_id == "icp_odom"
                assert sent.child_frame_id == "odom"
                assert sent.header.stamp.sec == 2
                assert sent.header.stamp.nanosec == 50_000_000
                assert sent.transform.translation.x == pytest.approx(2.0)
                assert sent.transform.translation.y == pytest.approx(-1.0)

                # Timer tick republishes with updated monotonic future stamp.
                mock_clock.now.return_value = SimpleNamespace(nanoseconds=2_050_000_000)
                node._on_timer()
                assert mock_send.call_count == 2
                sent_timer = mock_send.call_args.args[0]
                assert sent_timer.header.stamp.sec == 2
                assert sent_timer.header.stamp.nanosec == 100_000_000

                # Fallback TF with excessive skew (> 25 ms) is rejected and does not overwrite latest transform.
                stale_tf = SimpleNamespace(
                    header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=800_000_000)),
                    transform=SimpleNamespace(
                        translation=SimpleNamespace(x=99.0, y=0.0, z=0.0),
                        rotation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
                    ),
                )
                mock_lookup.side_effect = [TransformException("jitter"), stale_tf]
                node._on_odom(msg)
                assert mock_send.call_count == 2
                assert node._latest_transform.tx == pytest.approx(2.0)
        finally:
            node.destroy_node()
    finally:
        if rclpy.ok():
            rclpy.shutdown()
