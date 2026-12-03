# SPDX-License-Identifier: GPL-3.0-or-later
"""Unit tests for vehkernel_bringup.depth_range_filter."""

from __future__ import annotations

import math
import struct
import sys
from pathlib import Path
from unittest import mock

import pytest

_PKG_ROOT = Path(__file__).resolve().parent.parent
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from vehkernel_bringup import depth_range_filter as drf  # noqa: E402
from vehkernel_bringup.depth_range_filter import (  # noqa: E402
    clip_depth_bytes,
    filter_depth_image,
    should_process_frame,
)


def _pack_16uc1(values: list[int]) -> bytes:
    return struct.pack(f"<{len(values)}H", *values)


def _unpack_16uc1(data: bytes) -> list[int]:
    return list(struct.unpack(f"<{len(data) // 2}H", data))


def _pack_32fc1(values: list[float]) -> bytes:
    return struct.pack(f"<{len(values)}f", *values)


def _unpack_32fc1(data: bytes) -> list[float]:
    return list(struct.unpack(f"<{len(data) // 4}f", data))


def test_clip_16uc1_bounds_zero_and_passthrough() -> None:
    # 0 (already invalid), 449 (below min 450), 450 (min), 1200 (mid), 2000 (max), 2001 (above max), 5000
    raw = _pack_16uc1([0, 449, 450, 1200, 2000, 2001, 5000])
    out = clip_depth_bytes(raw, "16UC1", 0.45, 2.0)
    assert _unpack_16uc1(out) == [0, 0, 450, 1200, 2000, 0, 0]


def test_clip_16uc1_array_fallback() -> None:
    raw = _pack_16uc1([0, 449, 450, 1200, 2000, 2001])
    with mock.patch.object(drf, "np", None):
        out = clip_depth_bytes(raw, "16UC1", 0.45, 2.0)
    assert _unpack_16uc1(out) == [0, 0, 450, 1200, 2000, 0]


def test_clip_32fc1_bounds_nan_and_inf() -> None:
    raw = _pack_32fc1([0.2, 0.45, 1.25, 2.0, 2.01, float("nan"), float("inf"), float("-inf")])
    out = clip_depth_bytes(raw, "32FC1", 0.45, 2.0)
    vals = _unpack_32fc1(out)
    assert math.isnan(vals[0])
    assert vals[1] == pytest.approx(0.45)
    assert vals[2] == pytest.approx(1.25)
    assert vals[3] == pytest.approx(2.0)
    assert math.isnan(vals[4])
    assert math.isnan(vals[5])
    assert math.isnan(vals[6])
    assert math.isnan(vals[7])


def test_clip_32fc1_array_fallback() -> None:
    raw = _pack_32fc1([0.2, 0.45, 1.5, 2.0, 2.5, float("nan"), float("inf")])
    with mock.patch.object(drf, "np", None):
        out = clip_depth_bytes(raw, "32FC1", 0.45, 2.0)
    vals = _unpack_32fc1(out)
    assert math.isnan(vals[0])
    assert vals[1] == pytest.approx(0.45)
    assert vals[2] == pytest.approx(1.5)
    assert vals[3] == pytest.approx(2.0)
    assert math.isnan(vals[4])
    assert math.isnan(vals[5])
    assert math.isnan(vals[6])


@pytest.mark.parametrize(
    ("encoding", "min_d", "max_d", "data"),
    [
        ("8UC1", 0.45, 2.0, b"\x00\x01"),
        ("mono16", 0.45, 2.0, b"\x00\x01"),
        ("16UC1", -0.1, 2.0, b"\x00\x00"),
        ("16UC1", 2.0, 2.0, b"\x00\x00"),
        ("16UC1", 2.5, 2.0, b"\x00\x00"),
        ("16UC1", float("nan"), 2.0, b"\x00\x00"),
        ("32FC1", 0.45, float("inf"), b"\x00\x00\x00\x00"),
        ("16UC1", 0.45, 2.0, b"\x00\x01\x02"),
        ("32FC1", 0.45, 2.0, b"\x00\x01\x02"),
    ],
)
def test_clip_depth_bytes_invalid_inputs(encoding: str, min_d: float, max_d: float, data: bytes) -> None:
    with pytest.raises(ValueError):
        clip_depth_bytes(data, encoding, min_d, max_d)


def test_should_process_frame_rate_throttling() -> None:
    # First frame always processed
    assert should_process_frame(now_ns=1_000_000_000, last_processed_ns=None, max_rate_hz=10.0)
    # 50 ms later (< 100 ms for 10 Hz) -> throttled
    assert not should_process_frame(now_ns=1_050_000_000, last_processed_ns=1_000_000_000, max_rate_hz=10.0)
    # 99.9 ms later -> throttled
    assert not should_process_frame(now_ns=1_099_999_999, last_processed_ns=1_000_000_000, max_rate_hz=10.0)
    # 100 ms later -> allowed
    assert should_process_frame(now_ns=1_100_000_000, last_processed_ns=1_000_000_000, max_rate_hz=10.0)
    # max_rate_hz <= 0 disables throttling regardless of elapsed time
    assert should_process_frame(now_ns=1_000_000_001, last_processed_ns=1_000_000_000, max_rate_hz=0.0)
    assert should_process_frame(now_ns=1_000_000_001, last_processed_ns=1_000_000_000, max_rate_hz=-5.0)


def test_filter_depth_image_preserves_metadata() -> None:
    pytest.importorskip("sensor_msgs.msg")
    from sensor_msgs.msg import Image

    msg = Image()
    msg.header.frame_id = "camera_depth_optical_frame"
    msg.header.stamp.sec = 12
    msg.header.stamp.nanosec = 345_000_000
    msg.height = 1
    msg.width = 4
    msg.encoding = "16UC1"
    msg.is_bigendian = 0
    msg.step = 8
    msg.data = _pack_16uc1([300, 500, 1800, 2500])

    out = filter_depth_image(msg, 0.45, 2.0)
    assert out is not msg
    assert out.header.frame_id == "camera_depth_optical_frame"
    assert out.header.stamp.sec == 12
    assert out.header.stamp.nanosec == 345_000_000
    assert out.height == 1
    assert out.width == 4
    assert out.encoding == "16UC1"
    assert out.is_bigendian == 0
    assert out.step == 8
    assert _unpack_16uc1(bytes(out.data)) == [0, 500, 1800, 0]
