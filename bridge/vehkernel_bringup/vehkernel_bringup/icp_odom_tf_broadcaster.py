# SPDX-License-Identifier: GPL-3.0-or-later
"""Broadcast a future-dated icp_odom -> odom TF from ICP odometry and odom -> base_link."""

from __future__ import annotations

import math
from dataclasses import dataclass

try:
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from rclpy.duration import Duration
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener
except ImportError:  # pragma: no cover - allows pure-Python math tests without ROS2
    rclpy = None  # type: ignore[assignment]
    TransformStamped = None  # type: ignore[assignment,misc]
    Odometry = None  # type: ignore[assignment,misc]
    Duration = None  # type: ignore[assignment,misc]
    MultiThreadedExecutor = None  # type: ignore[assignment,misc]
    Node = object  # type: ignore[assignment,misc]
    qos_profile_sensor_data = None  # type: ignore[assignment]
    Time = None  # type: ignore[assignment,misc]
    Buffer = None  # type: ignore[assignment,misc]
    TransformBroadcaster = None  # type: ignore[assignment,misc]
    TransformException = Exception  # type: ignore[assignment,misc]
    TransformListener = None  # type: ignore[assignment,misc]

_NS_PER_SEC = 1_000_000_000
_QUAT_NORM_EPS = 1e-12


@dataclass(frozen=True)
class Pose3D:
    """Rigid 3D transform represented as translation (m) and quaternion (x, y, z, w)."""

    tx: float = 0.0
    ty: float = 0.0
    tz: float = 0.0
    qx: float = 0.0
    qy: float = 0.0
    qz: float = 0.0
    qw: float = 1.0


def _normalize_quaternion(qx: float, qy: float, qz: float, qw: float) -> tuple[float, float, float, float]:
    """Return a unit quaternion (x, y, z, w) or raise ValueError on degenerate input."""
    if not (math.isfinite(qx) and math.isfinite(qy) and math.isfinite(qz) and math.isfinite(qw)):
        raise ValueError("Quaternion components must be finite")
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm <= _QUAT_NORM_EPS:
        raise ValueError("Quaternion must have non-zero norm")
    inv_norm = 1.0 / norm
    return (qx * inv_norm, qy * inv_norm, qz * inv_norm, qw * inv_norm)


def _validate_translation(tx: float, ty: float, tz: float) -> None:
    """Ensure translation components are finite."""
    if not (math.isfinite(tx) and math.isfinite(ty) and math.isfinite(tz)):
        raise ValueError("Translation components must be finite")


def _quat_multiply(
    q1: tuple[float, float, float, float],
    q2: tuple[float, float, float, float],
) -> tuple[float, float, float, float]:
    """Multiply two quaternions (x, y, z, w)."""
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return (
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    )


def _rotate_vector(
    q: tuple[float, float, float, float],
    v: tuple[float, float, float],
) -> tuple[float, float, float]:
    """Rotate 3D vector v by unit quaternion q = (x, y, z, w)."""
    qx, qy, qz, qw = q
    vx, vy, vz = v
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return (
        vx + qw * tx + (qy * tz - qz * ty),
        vy + qw * ty + (qz * tx - qx * tz),
        vz + qw * tz + (qx * ty - qy * tx),
    )


def compose_transforms(first: Pose3D, second: Pose3D) -> Pose3D:
    """Return the SE(3) composition ``first * second``."""
    _validate_translation(first.tx, first.ty, first.tz)
    _validate_translation(second.tx, second.ty, second.tz)
    q1 = _normalize_quaternion(first.qx, first.qy, first.qz, first.qw)
    q2 = _normalize_quaternion(second.qx, second.qy, second.qz, second.qw)

    rx, ry, rz = _rotate_vector(q1, (second.tx, second.ty, second.tz))
    qx, qy, qz, qw = _normalize_quaternion(*_quat_multiply(q1, q2))
    return Pose3D(
        tx=first.tx + rx,
        ty=first.ty + ry,
        tz=first.tz + rz,
        qx=qx,
        qy=qy,
        qz=qz,
        qw=qw,
    )


def invert_transform(transform: Pose3D) -> Pose3D:
    """Return the SE(3) inverse of ``transform``."""
    _validate_translation(transform.tx, transform.ty, transform.tz)
    qx, qy, qz, qw = _normalize_quaternion(transform.qx, transform.qy, transform.qz, transform.qw)
    q_inv = (-qx, -qy, -qz, qw)
    rx, ry, rz = _rotate_vector(q_inv, (transform.tx, transform.ty, transform.tz))
    return Pose3D(
        tx=-rx,
        ty=-ry,
        tz=-rz,
        qx=q_inv[0],
        qy=q_inv[1],
        qz=q_inv[2],
        qw=q_inv[3],
    )


def compute_parent_to_child_transform(icp_to_base: Pose3D, odom_to_base: Pose3D) -> Pose3D:
    """Compute ``T_{icp_odom -> odom} = T_{icp_odom -> base_link} * inv(T_{odom -> base_link})``."""
    return compose_transforms(icp_to_base, invert_transform(odom_to_base))


def compute_future_stamp_ns(now_ns: int, tf_tolerance_sec: float, last_stamp_ns: int) -> int:
    """Return a monotonic future-dated nanosecond timestamp for TF broadcasting."""
    return max(now_ns + int(round(tf_tolerance_sec * _NS_PER_SEC)), last_stamp_ns)


def is_lookup_skew_acceptable(target_stamp_ns: int, actual_stamp_ns: int, max_skew_sec: float) -> bool:
    """Return True if ``actual_stamp_ns`` is within ``max_skew_sec`` of ``target_stamp_ns``."""
    if not math.isfinite(max_skew_sec) or max_skew_sec < 0.0:
        raise ValueError(f"max_skew_sec must be finite and non-negative, got {max_skew_sec}")
    if target_stamp_ns <= 0 or actual_stamp_ns <= 0:
        return True
    return abs(actual_stamp_ns - target_stamp_ns) <= int(round(max_skew_sec * _NS_PER_SEC))


def _stamp_to_ns(stamp_msg: object) -> int:
    """Convert a ROS2 Time message with ``sec`` and ``nanosec`` fields to nanoseconds."""
    return int(stamp_msg.sec) * _NS_PER_SEC + int(stamp_msg.nanosec)  # type: ignore[attr-defined]


class IcpOdomTfBroadcaster(Node):
    """Republish ``icp_odom -> odom`` at a fixed rate with future-dated timestamps for Nav2."""

    def __init__(self) -> None:
        if rclpy is None:
            raise RuntimeError("rclpy is required to instantiate IcpOdomTfBroadcaster")
        super().__init__("icp_odom_tf_broadcaster")

        self._odom_frame_id = str(self.declare_parameter("odom_frame_id", "icp_odom").value)
        self._child_frame_id = str(self.declare_parameter("child_frame_id", "odom").value)
        self._base_frame_id = str(self.declare_parameter("base_frame_id", "base_link").value)
        publish_rate_hz = float(self.declare_parameter("publish_rate_hz", 20.0).value)
        if publish_rate_hz <= 0.0:
            raise ValueError(f"publish_rate_hz must be positive, got {publish_rate_hz}")
        self._tf_tolerance = float(self.declare_parameter("tf_tolerance", 0.05).value)
        self._wait_for_transform = float(self.declare_parameter("wait_for_transform", 0.05).value)
        self._max_lookup_skew_sec = float(self.declare_parameter("max_lookup_skew_sec", 0.025).value)
        if not math.isfinite(self._max_lookup_skew_sec) or self._max_lookup_skew_sec < 0.0:
            raise ValueError(
                f"max_lookup_skew_sec must be finite and non-negative, got {self._max_lookup_skew_sec}"
            )

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._tf_broadcaster = TransformBroadcaster(self)

        self._latest_parent_frame: str = self._odom_frame_id
        self._latest_transform: Pose3D | None = None
        self._last_stamp_ns: int = 0

        self._sub = self.create_subscription(
            Odometry,
            "odom",
            self._on_odom,
            qos_profile_sensor_data,
        )
        self._timer = self.create_timer(1.0 / publish_rate_hz, self._on_timer)

    def _lookup_odom_to_base(self, stamp_msg: object) -> TransformStamped | None:
        """Look up ``child_frame_id -> base_frame_id`` at ``stamp_msg``, falling back to latest."""
        try:
            return self._tf_buffer.lookup_transform(
                self._child_frame_id,
                self._base_frame_id,
                Time.from_msg(stamp_msg),
                timeout=Duration(seconds=self._wait_for_transform),
            )
        except TransformException:
            try:
                tf_msg = self._tf_buffer.lookup_transform(
                    self._child_frame_id,
                    self._base_frame_id,
                    Time(seconds=0),
                )
            except TransformException as exc:
                self.get_logger().warning(
                    f"Unable to look up {self._child_frame_id} -> {self._base_frame_id}: {exc}",
                    throttle_duration_sec=2.0,
                )
                return None

            msg_stamp_ns = _stamp_to_ns(stamp_msg)
            tf_stamp = getattr(getattr(tf_msg, "header", None), "stamp", None)
            tf_stamp_ns = _stamp_to_ns(tf_stamp) if tf_stamp is not None else 0
            if not is_lookup_skew_acceptable(msg_stamp_ns, tf_stamp_ns, self._max_lookup_skew_sec):
                skew_ms = abs(tf_stamp_ns - msg_stamp_ns) / 1_000_000.0
                self.get_logger().warning(
                    f"Rejecting fallback {self._child_frame_id} -> {self._base_frame_id} TF with "
                    f"{skew_ms:.1f} ms skew (max {self._max_lookup_skew_sec * 1000.0:.1f} ms)",
                    throttle_duration_sec=2.0,
                )
                return None
            return tf_msg

    def _on_odom(self, msg: Odometry) -> None:
        odom_tf = self._lookup_odom_to_base(msg.header.stamp)
        if odom_tf is None:
            return

        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        icp_to_base = Pose3D(p.x, p.y, p.z, q.x, q.y, q.z, q.w)

        t = odom_tf.transform.translation
        r = odom_tf.transform.rotation
        odom_to_base = Pose3D(t.x, t.y, t.z, r.x, r.y, r.z, r.w)

        try:
            icp_to_odom = compute_parent_to_child_transform(icp_to_base, odom_to_base)
        except ValueError as exc:
            self.get_logger().warning(
                f"Skipping invalid transform in {self._odom_frame_id} -> {self._child_frame_id}: {exc}",
                throttle_duration_sec=2.0,
            )
            return

        self._latest_parent_frame = msg.header.frame_id or self._odom_frame_id
        self._latest_transform = icp_to_odom
        self._broadcast_latest()

    def _on_timer(self) -> None:
        if self._latest_transform is not None:
            self._broadcast_latest()

    def _broadcast_latest(self) -> None:
        if self._latest_transform is None:
            return
        now_ns = self.get_clock().now().nanoseconds
        stamp_ns = compute_future_stamp_ns(now_ns, self._tf_tolerance, self._last_stamp_ns)
        self._last_stamp_ns = stamp_ns
        sec, nanosec = divmod(stamp_ns, _NS_PER_SEC)

        tf_msg = TransformStamped()
        tf_msg.header.stamp.sec = int(sec)
        tf_msg.header.stamp.nanosec = int(nanosec)
        tf_msg.header.frame_id = self._latest_parent_frame
        tf_msg.child_frame_id = self._child_frame_id
        tf_msg.transform.translation.x = self._latest_transform.tx
        tf_msg.transform.translation.y = self._latest_transform.ty
        tf_msg.transform.translation.z = self._latest_transform.tz
        tf_msg.transform.rotation.x = self._latest_transform.qx
        tf_msg.transform.rotation.y = self._latest_transform.qy
        tf_msg.transform.rotation.z = self._latest_transform.qz
        tf_msg.transform.rotation.w = self._latest_transform.qw
        self._tf_broadcaster.sendTransform(tf_msg)


def main(args: list[str] | None = None) -> None:
    """Run the icp_odom_tf_broadcaster node."""
    if rclpy is None:
        raise RuntimeError("rclpy is required to run icp_odom_tf_broadcaster")
    rclpy.init(args=args)
    node = IcpOdomTfBroadcaster()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
