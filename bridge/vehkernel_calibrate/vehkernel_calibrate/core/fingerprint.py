# SPDX-License-Identifier: GPL-3.0-or-later
"""ADR-0030 / Spec 0019 calibration fingerprint computation.

Pure Python, standard library only. Matches core/include/vk/core/calibration_fingerprint.hpp
byte-for-byte.
"""

from __future__ import annotations

import struct
from collections.abc import Mapping, Sequence

_FNV_OFFSET_BASIS = 0x811C9DC5
_FNV_PRIME = 0x01000193
_MASK_32 = 0xFFFFFFFF
_MASK_31 = 0x7FFFFFFF


def param_hash(name: str) -> int:
    """32-bit FNV-1a hash over a parameter name (ADR-0012)."""
    h = _FNV_OFFSET_BASIS
    for byte in name.encode("ascii"):
        h = ((h ^ byte) * _FNV_PRIME) & _MASK_32
    return h


def encode_int32(value: int) -> int:
    """Encodes a signed 32-bit integer as unsigned 32-bit little-endian bits."""
    return struct.unpack("<I", struct.pack("<i", int(value)))[0]


def encode_float32(value: float) -> int:
    """Encodes a Python float as IEEE 754 float32 unsigned 32-bit bits."""
    return struct.unpack("<I", struct.pack("<f", float(value)))[0]


def _fnv1a_u32_le(h: int, value: int) -> int:
    for shift in (0, 8, 16, 24):
        h = ((h ^ ((value >> shift) & 0xFF)) * _FNV_PRIME) & _MASK_32
    return h


def compute_fingerprint(
    int_params: Mapping[str, int] | None = None,
    float_params: Mapping[str, float] | None = None,
    upstream_fps: Sequence[int] = (),
) -> int:
    """Computes the 31-bit non-zero ADR-0030 calibration fingerprint.

    Parameters are sorted ascending by their 32-bit FNV-1a name hash, each
    encoded as uint32 name_hash LE + uint32 value_bits LE, followed by upstream
    fingerprints in listed order (uint32 LE). 32-bit FNV-1a is masked to 31 bits
    and 0 is mapped to 1 so 0 keeps meaning uncalibrated.
    """
    items: list[tuple[int, int]] = []
    if int_params:
        for name, val in int_params.items():
            items.append((param_hash(name), encode_int32(val)))
    if float_params:
        for name, val in float_params.items():
            items.append((param_hash(name), encode_float32(val)))
    items.sort(key=lambda pair: pair[0])

    h = _FNV_OFFSET_BASIS
    for name_hash, value_bits in items:
        h = _fnv1a_u32_le(h, name_hash)
        h = _fnv1a_u32_le(h, value_bits)
    for fp in upstream_fps:
        h = _fnv1a_u32_le(h, encode_int32(fp))

    masked = h & _MASK_31
    return 1 if masked == 0 else masked


# Per-step fingerprint input definitions (ADR-0030):
# (int_param_names, float_param_names, upstream_fp_names)
FINGERPRINT_STEPS: dict[str, tuple[tuple[str, ...], tuple[str, ...], tuple[str, ...]]] = {
    "CAL_GYR_FP": (
        ("SENS_BOARD_ROT",),
        ("CAL_GYR_XOFF", "CAL_GYR_YOFF", "CAL_GYR_ZOFF"),
        (),
    ),
    "CAL_ACC_FP": (
        ("SENS_BOARD_ROT",),
        (
            "CAL_ACC_XOFF",
            "CAL_ACC_YOFF",
            "CAL_ACC_ZOFF",
            "CAL_ACC_XSCALE",
            "CAL_ACC_YSCALE",
            "CAL_ACC_ZSCALE",
        ),
        (),
    ),
    "CAL_MAG_FP": (
        ("SENS_BOARD_ROT",),
        (
            "CAL_MAG_XOFF",
            "CAL_MAG_YOFF",
            "CAL_MAG_ZOFF",
            "CAL_MAG_XSCALE",
            "CAL_MAG_YSCALE",
            "CAL_MAG_ZSCALE",
        ),
        (),
    ),
    "CAL_TRIM_FP": (
        (),
        ("SENS_TRIM_ROLL", "SENS_TRIM_PITCH", "SENS_TRIM_YAW"),
        ("CAL_ACC_FP",),
    ),
    "CAL_MOT_FP": (
        (
            "FRAME_TYPE",
            "WHL_LEFT_OUT",
            "WHL_RIGHT_OUT",
            "WHL_REAR_L_OUT",
            "WHL_REAR_R_OUT",
            "MOT1_REV",
            "MOT2_REV",
            "MOT3_REV",
            "MOT4_REV",
            "MOT1_ENC_REV",
            "MOT2_ENC_REV",
            "MOT3_ENC_REV",
            "MOT4_ENC_REV",
            "MOT1_ENC_CH",
            "MOT2_ENC_CH",
            "MOT3_ENC_CH",
            "MOT4_ENC_CH",
        ),
        (),
        ("CAL_GYR_FP", "CAL_ACC_FP", "CAL_TRIM_FP"),
    ),
    "CAL_RC_FP": (
        ("RC1_REV", "RC2_REV", "RC3_REV", "RC4_REV", "RC_MAP_VX", "RC_MAP_YAW"),
        (
            "RC1_MIN",
            "RC1_TRIM",
            "RC1_MAX",
            "RC2_MIN",
            "RC2_TRIM",
            "RC2_MAX",
            "RC3_MIN",
            "RC3_TRIM",
            "RC3_MAX",
            "RC4_MIN",
            "RC4_TRIM",
            "RC4_MAX",
        ),
        (),
    ),
}


def compute_step_fingerprint(
    fp_name: str,
    params: Mapping[str, int | float],
    upstream_fps: Sequence[int] | None = None,
) -> int:
    """Computes the fingerprint for one named MCU fingerprint parameter."""
    if fp_name not in FINGERPRINT_STEPS:
        raise KeyError(f"Unknown fingerprint step: {fp_name}")
    int_names, float_names, upstream_names = FINGERPRINT_STEPS[fp_name]
    int_params = {name: int(params[name]) for name in int_names}
    float_params = {name: float(params[name]) for name in float_names}
    if upstream_fps is None:
        upstream = [int(params[name]) for name in upstream_names]
    else:
        upstream = list(upstream_fps)
    return compute_fingerprint(int_params=int_params, float_params=float_params, upstream_fps=upstream)


def compute_all_mcu_fingerprints(params: Mapping[str, int | float]) -> dict[str, int]:
    """Computes all six MCU calibration fingerprints in dependency order."""
    result: dict[str, int] = {}
    for fp_name in ("CAL_GYR_FP", "CAL_ACC_FP", "CAL_MAG_FP", "CAL_TRIM_FP", "CAL_MOT_FP", "CAL_RC_FP"):
        _, _, upstream_names = FINGERPRINT_STEPS[fp_name]
        upstream = [result[name] for name in upstream_names]
        result[fp_name] = compute_step_fingerprint(fp_name, params, upstream_fps=upstream)
    return result
