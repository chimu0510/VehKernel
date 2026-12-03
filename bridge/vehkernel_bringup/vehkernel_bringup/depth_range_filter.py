# SPDX-License-Identifier: GPL-3.0-or-later
"""Filter depth images to a valid metric range and rate-limit downstream RGB-D sync."""

from __future__ import annotations

import array
import math
import sys
import time

try:
    import numpy as np
except ImportError:  # pragma: no cover - stdlib array fallback is tested explicitly
    np = None  # type: ignore[assignment]

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
except ImportError:  # pragma: no cover - allows pure-Python tests without ROS2
    rclpy = None  # type: ignore[assignment]
    Node = object  # type: ignore[assignment,misc]
    qos_profile_sensor_data = None  # type: ignore[assignment]
    Image = None  # type: ignore[assignment,misc]

_NS_PER_SEC = 1_000_000_000
_SUPPORTED_ENCODINGS = ("16UC1", "32FC1")


def _validate_bounds(min_depth_m: float, max_depth_m: float) -> None:
    """Validate metric depth bounds."""
    if not (math.isfinite(min_depth_m) and math.isfinite(max_depth_m)):
        raise ValueError("Depth bounds must be finite")
    if min_depth_m < 0.0:
        raise ValueError(f"min_depth_m must be non-negative, got {min_depth_m}")
    if max_depth_m <= min_depth_m:
        raise ValueError(f"max_depth_m ({max_depth_m}) must be greater than min_depth_m ({min_depth_m})")


def _clip_16uc1_numpy(data: bytes, min_mm: int, max_mm: int) -> bytes:
    """Clip little-endian 16UC1 depth bytes (mm) using numpy."""
    arr = np.frombuffer(data, dtype=np.dtype("<u2")).copy()
    arr[(arr < min_mm) | (arr > max_mm)] = 0
    return arr.tobytes()


def _clip_16uc1_array(data: bytes, min_mm: int, max_mm: int) -> bytes:
    """Clip little-endian 16UC1 depth bytes (mm) using stdlib array."""
    arr = array.array("H")
    arr.frombytes(data)
    if sys.byteorder == "big":
        arr.byteswap()
    for idx, val in enumerate(arr):
        if val < min_mm or val > max_mm:
            arr[idx] = 0
    if sys.byteorder == "big":
        arr.byteswap()
    return arr.tobytes()


def _clip_32fc1_numpy(data: bytes, min_depth_m: float, max_depth_m: float) -> bytes:
    """Clip little-endian 32FC1 depth bytes (m) using numpy."""
    arr = np.frombuffer(data, dtype=np.dtype("<f4")).copy()
    invalid = (~np.isfinite(arr)) | (arr < min_depth_m) | (arr > max_depth_m)
    arr[invalid] = np.nan
    return arr.tobytes()


def _clip_32fc1_array(data: bytes, min_depth_m: float, max_depth_m: float) -> bytes:
    """Clip little-endian 32FC1 depth bytes (m) using stdlib array."""
    bounds = array.array("f", [min_depth_m, max_depth_m])
    min_f32, max_f32 = bounds[0], bounds[1]
    arr = array.array("f")
    arr.frombytes(data)
    if sys.byteorder == "big":
        arr.byteswap()
    nan_val = float("nan")
    for idx, val in enumerate(arr):
        if not math.isfinite(val) or val < min_f32 or val > max_f32:
            arr[idx] = nan_val
    if sys.byteorder == "big":
        arr.byteswap()
    return arr.tobytes()


def clip_depth_bytes(data: bytes, encoding: str, min_depth_m: float, max_depth_m: float) -> bytes:
    """Clip raw depth image bytes to ``[min_depth_m, max_depth_m]``.

    For ``"16UC1"`` (millimeters), out-of-range pixels are set to ``0``.
    For ``"32FC1"`` (meters), non-finite or out-of-range pixels are set to ``NaN``.
    """
    _validate_bounds(min_depth_m, max_depth_m)
    if encoding not in _SUPPORTED_ENCODINGS:
        raise ValueError(f"Unsupported depth encoding {encoding!r}; expected one of {_SUPPORTED_ENCODINGS}")

    if encoding == "16UC1":
        if len(data) % 2 != 0:
            raise ValueError(f"16UC1 buffer length must be a multiple of 2, got {len(data)}")
        min_mm = int(round(min_depth_m * 1000.0))
        max_mm = int(round(max_depth_m * 1000.0))
        if np is not None:
            return _clip_16uc1_numpy(data, min_mm, max_mm)
        return _clip_16uc1_array(data, min_mm, max_mm)

    if len(data) % 4 != 0:
        raise ValueError(f"32FC1 buffer length must be a multiple of 4, got {len(data)}")
    if np is not None:
        return _clip_32fc1_numpy(data, min_depth_m, max_depth_m)
    return _clip_32fc1_array(data, min_depth_m, max_depth_m)


def should_process_frame(now_ns: int, last_processed_ns: int | None, max_rate_hz: float) -> bool:
    """Return True when a frame at ``now_ns`` should be processed under ``max_rate_hz``."""
    if max_rate_hz <= 0.0 or last_processed_ns is None:
        return True
    min_interval_ns = int(round(_NS_PER_SEC / max_rate_hz))
    return (now_ns - last_processed_ns) >= min_interval_ns


def filter_depth_image(msg: Image, min_depth_m: float, max_depth_m: float) -> Image:
    """Return a new ``sensor_msgs/Image`` with depth pixels clipped to ``[min_depth_m, max_depth_m]``."""
    if Image is None:
        raise RuntimeError("sensor_msgs is required to filter Image messages")
    filtered = Image()
    filtered.header = msg.header
    filtered.height = msg.height
    filtered.width = msg.width
    filtered.encoding = msg.encoding
    filtered.is_bigendian = msg.is_bigendian
    filtered.step = msg.step
    filtered.data = clip_depth_bytes(bytes(msg.data), msg.encoding, min_depth_m, max_depth_m)
    return filtered


class DepthRangeFilterNode(Node):
    """Filter depth images to a valid range and throttle frame rate for ``rgbd_sync``."""

    def __init__(self) -> None:
        if rclpy is None:
            raise RuntimeError("rclpy is required to instantiate DepthRangeFilterNode")
        super().__init__("depth_range_filter")

        self._min_depth = float(self.declare_parameter("min_depth", 0.45).value)
        self._max_depth = float(self.declare_parameter("max_depth", 2.0).value)
        _validate_bounds(self._min_depth, self._max_depth)
        self._max_rate_hz = float(self.declare_parameter("max_rate_hz", 10.0).value)

        self._last_processed_ns: int | None = None

        self._pub = self.create_publisher(Image, "depth/image_filtered", qos_profile_sensor_data)
        self._sub = self.create_subscription(
            Image,
            "depth/image_raw",
            self._on_depth,
            qos_profile_sensor_data,
        )

    def _on_depth(self, msg: Image) -> None:
        now_ns = time.monotonic_ns()
        if not should_process_frame(now_ns, self._last_processed_ns, self._max_rate_hz):
            return

        try:
            filtered = filter_depth_image(msg, self._min_depth, self._max_depth)
        except ValueError as exc:
            self.get_logger().warning(
                f"Skipping invalid depth image: {exc}",
                throttle_duration_sec=2.0,
            )
            return

        self._last_processed_ns = now_ns
        self._pub.publish(filtered)


def main(args: list[str] | None = None) -> None:
    """Run the depth_range_filter node."""
    if rclpy is None:
        raise RuntimeError("rclpy is required to run depth_range_filter")
    rclpy.init(args=args)
    node = DepthRangeFilterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
