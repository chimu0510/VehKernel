# SPDX-License-Identifier: GPL-3.0-or-later
"""Byte-preserving vehicle profile pose writer and companion calibration report persistence.

Pure Python, standard library only (ADR-0029, ADR-0030, spec 0019).
Zero external TOML writer dependencies and zero ROS2 imports.
"""

from __future__ import annotations

import datetime
import os
import re
import shutil
import tempfile
import tomllib
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from .fingerprint import compute_fingerprint

_SENSOR_HEADER_RE = re.compile(r"^\s*\[\[sensor\]\]\s*(?:#.*)?$")
_TABLE_HEADER_RE = re.compile(r"^\s*\[.+\]\s*(?:#.*)?$")
_NAME_LINE_RE = re.compile(r'^\s*name\s*=\s*"([^"]+)"\s*(?:#.*)?$')
_POSE_INLINE_RE = re.compile(r"^(\s*)pose\s*=\s*(\{[^\n]*\})(\s*(?:#.*)?)$")
_POSE_MULTILINE_OPEN_RE = re.compile(r"^\s*pose\s*=\s*\{(?![^\n]*\})")
_POSE_SUBTABLE_RE = re.compile(r"^\s*\[(?:\[)?\s*sensor\.pose\s*\](?:\])?\s*(?:#.*)?$")


class ProfileWriteError(ValueError):
    """Raised when a vehicle profile cannot be safely updated or validated."""


@dataclass(frozen=True)
class PoseWriteResult:
    """Metadata returned after updating a sensor pose in a vehicle profile."""

    profile_path: Path
    backup_path: Path
    copied_from_shipped: bool
    sensor_name: str
    xyz: tuple[float, float, float]
    rpy_deg: tuple[float, float, float]


def user_vehicles_dir() -> Path:
    """Returns ~/.config/vehkernel/vehicles."""
    return Path.home() / ".config" / "vehkernel" / "vehicles"


def companion_calibration_dir() -> Path:
    """Returns ~/.local/share/vehkernel/calibration."""
    return Path.home() / ".local" / "share" / "vehkernel" / "calibration"


def _default_bringup_root() -> Path | None:
    """Finds vehkernel_bringup data root in either a source checkout or a colcon install."""
    here = Path(__file__).resolve()
    for parent in here.parents:
        for candidate in (
            parent / "vehkernel_bringup",
            parent / "bridge" / "vehkernel_bringup",
            parent / "share" / "vehkernel_bringup",
        ):
            if (candidate / "sensors").is_dir() and (candidate / "localization").is_dir():
                return candidate
    for prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep):
        if not prefix:
            continue
        candidate = Path(prefix) / "share" / "vehkernel_bringup"
        if (candidate / "sensors").is_dir() and (candidate / "localization").is_dir():
            return candidate
    return None


def _is_inside_dir(path: Path, directory: Path) -> bool:
    try:
        path.resolve().relative_to(directory.resolve())
        return True
    except ValueError:
        return False


def ensure_user_profile(
    active_profile_path: Path,
    *,
    user_dir: Path | None = None,
    shipped_dir: Path | None = None,
) -> tuple[Path, bool]:
    """Ensures a writable user-owned profile path under ~/.config/vehkernel/vehicles/.

    If ``active_profile_path`` is inside the shipped ``vehicles/`` directory, copies it
    to ``user_dir / active_profile_path.name`` (unless already present there) and
    returns ``(target_path, True)``. Otherwise returns ``(active_profile_path, False)``.
    """
    resolved_active = active_profile_path.expanduser().resolve()
    if not resolved_active.is_file():
        raise ProfileWriteError(f"Vehicle profile does not exist: {resolved_active}")

    bringup_root = _default_bringup_root()
    resolved_shipped = (
        shipped_dir.resolve()
        if shipped_dir is not None
        else (bringup_root / "vehicles").resolve()
        if bringup_root is not None
        else None
    )
    resolved_user_dir = (user_dir if user_dir is not None else user_vehicles_dir()).expanduser()

    is_shipped = resolved_shipped is not None and _is_inside_dir(resolved_active, resolved_shipped)
    if not is_shipped:
        return resolved_active, False

    resolved_user_dir.mkdir(parents=True, exist_ok=True)
    target = resolved_user_dir / resolved_active.name
    if not target.exists():
        shutil.copy2(resolved_active, target)
    return target, True


def format_inline_pose(xyz: Sequence[float], rpy_deg: Sequence[float]) -> str:
    """Formats a deterministic one-line TOML inline pose table."""
    if len(xyz) != 3 or len(rpy_deg) != 3:
        raise ProfileWriteError("Pose requires exactly 3 xyz and 3 rpy_deg values")
    xyz_str = ", ".join(f"{float(v):.4f}" for v in xyz)
    rpy_str = ", ".join(f"{float(v):.3f}" for v in rpy_deg)
    return f"pose = {{ xyz = [{xyz_str}], rpy_deg = [{rpy_str}] }}"


def replace_sensor_pose_in_text(text: str, sensor_name: str, xyz: Sequence[float], rpy_deg: Sequence[float]) -> str:
    """Replaces ONLY the named sensor's one-line inline pose in TOML text.

    Preserves every other byte, comment, whitespace, and line ending.
    Refuses multi-line pose tables with a clear ProfileWriteError.
    """
    lines = text.splitlines(keepends=True)
    in_sensor = False
    current_name: str | None = None
    pose_line_idx: int | None = None

    for idx, raw_line in enumerate(lines):
        line_no_eol = raw_line.rstrip("\r\n")
        if _SENSOR_HEADER_RE.match(line_no_eol):
            in_sensor = True
            current_name = None
            continue
        if _POSE_SUBTABLE_RE.match(line_no_eol):
            if in_sensor and current_name == sensor_name:
                raise ProfileWriteError(
                    f"Sensor '{sensor_name}' uses a multi-line [sensor.pose] table; "
                    "only one-line inline `pose = { xyz = [...], rpy_deg = [...] }` is supported."
                )
            continue
        if _TABLE_HEADER_RE.match(line_no_eol):
            in_sensor = False
            current_name = None
            continue

        if not in_sensor:
            continue

        name_match = _NAME_LINE_RE.match(line_no_eol)
        if name_match:
            current_name = name_match.group(1)
            continue

        if current_name == sensor_name:
            if _POSE_MULTILINE_OPEN_RE.match(line_no_eol):
                raise ProfileWriteError(
                    f"Sensor '{sensor_name}' uses a multi-line `pose = {{ ... }}` table; "
                    "only one-line inline `pose = { xyz = [...], rpy_deg = [...] }` is supported."
                )
            if _POSE_INLINE_RE.match(line_no_eol):
                pose_line_idx = idx
                break

    if pose_line_idx is None:
        raise ProfileWriteError(
            f"Could not find a one-line `pose = {{ ... }}` entry for sensor '{sensor_name}'"
        )

    orig_line = lines[pose_line_idx]
    eol = ""
    if orig_line.endswith("\r\n"):
        eol = "\r\n"
    elif orig_line.endswith("\n"):
        eol = "\n"
    line_no_eol = orig_line[: len(orig_line) - len(eol)] if eol else orig_line

    match = _POSE_INLINE_RE.match(line_no_eol)
    assert match is not None
    indent, _, trailing = match.groups()
    new_pose = format_inline_pose(xyz, rpy_deg)
    lines[pose_line_idx] = f"{indent}{new_pose}{trailing}{eol}"
    return "".join(lines)


def _validate_profile_file(
    path: Path,
    *,
    sensors_dir: Path | None = None,
    localization_dir: Path | None = None,
) -> None:
    """Validates a rewritten profile with vehkernel_bringup.profile.load_profile."""
    from vehkernel_bringup.profile import ProfileError, load_profile

    bringup_root = _default_bringup_root()
    s_dir = sensors_dir if sensors_dir is not None else (bringup_root / "sensors" if bringup_root else None)
    l_dir = (
        localization_dir
        if localization_dir is not None
        else (bringup_root / "localization" if bringup_root else None)
    )
    if s_dir is None or l_dir is None:
        # Fallback to basic TOML parse if descriptors directory cannot be located.
        with path.open("rb") as fh:
            tomllib.load(fh)
        return
    try:
        load_profile(path, sensors_dir=s_dir, localization_dir=l_dir)
    except ProfileError as exc:
        raise ProfileWriteError(f"Rewritten profile failed validation: {exc}") from exc


def write_sensor_pose(
    active_profile_path: Path,
    sensor_name: str,
    xyz: Sequence[float],
    rpy_deg: Sequence[float],
    *,
    user_dir: Path | None = None,
    shipped_dir: Path | None = None,
    sensors_dir: Path | None = None,
    localization_dir: Path | None = None,
) -> PoseWriteResult:
    """Updates a sensor's inline pose in the user's vehicle profile safely.

    1. Copies shipped profiles to ~/.config/vehkernel/vehicles/<name>.toml first.
    2. Replaces only the named sensor's one-line inline pose (byte-preserving).
    3. Writes <name>.toml.bak backup.
    4. Validates the rewritten file via vehkernel_bringup.profile.load_profile().
    5. Atomically renames the validated temp file into place.
    """
    target_path, copied = ensure_user_profile(
        active_profile_path,
        user_dir=user_dir,
        shipped_dir=shipped_dir,
    )
    orig_bytes = target_path.read_bytes()
    orig_text = orig_bytes.decode("utf-8")
    updated_text = replace_sensor_pose_in_text(orig_text, sensor_name, xyz, rpy_deg)

    backup_path = target_path.with_name(f"{target_path.name}.bak")
    backup_path.write_bytes(orig_bytes)

    fd, tmp_name = tempfile.mkstemp(
        prefix=f".{target_path.stem}_",
        suffix=".toml.tmp",
        dir=str(target_path.parent),
    )
    tmp_path = Path(tmp_name)
    try:
        with os.fdopen(fd, "wb") as fh:
            fh.write(updated_text.encode("utf-8"))
        _validate_profile_file(
            tmp_path,
            sensors_dir=sensors_dir,
            localization_dir=localization_dir,
        )
        os.replace(tmp_path, target_path)
    except Exception:
        tmp_path.unlink(missing_ok=True)
        raise

    return PoseWriteResult(
        profile_path=target_path,
        backup_path=backup_path,
        copied_from_shipped=copied,
        sensor_name=sensor_name,
        xyz=(float(xyz[0]), float(xyz[1]), float(xyz[2])),
        rpy_deg=(float(rpy_deg[0]), float(rpy_deg[1]), float(rpy_deg[2])),
    )


def compute_extrinsic_fingerprint(
    step_id: str,
    pose_xyz: Sequence[float],
    pose_rpy_deg: Sequence[float],
    upstream_fps: Sequence[int] = (),
) -> int:
    """Computes a deterministic 31-bit fingerprint for an L3 extrinsic step."""
    float_params: dict[str, float] = {
        f"{step_id}.x": float(pose_xyz[0]),
        f"{step_id}.y": float(pose_xyz[1]),
        f"{step_id}.z": float(pose_xyz[2]),
        f"{step_id}.roll": float(pose_rpy_deg[0]),
        f"{step_id}.pitch": float(pose_rpy_deg[1]),
        f"{step_id}.yaw": float(pose_rpy_deg[2]),
    }
    return compute_fingerprint(float_params=float_params, upstream_fps=upstream_fps)


def _toml_value(val: Any) -> str:
    if isinstance(val, bool):
        return "true" if val else "false"
    if isinstance(val, int):
        return str(val)
    if isinstance(val, float):
        return f"{val:.6g}"
    if isinstance(val, str):
        escaped = val.replace("\\", "\\\\").replace('"', '\\"')
        return f'"{escaped}"'
    if isinstance(val, (list, tuple)):
        return "[" + ", ".join(_toml_value(v) for v in val) + "]"
    raise TypeError(f"Unsupported TOML report value type: {type(val).__name__}")


def save_calibration_report(
    vehicle_name: str,
    *,
    profile_path: Path,
    mcu_fingerprints: Mapping[str, int],
    steps: Mapping[str, Mapping[str, Any]],
    report_dir: Path | None = None,
) -> Path:
    """Persists companion calibration fingerprints & quality report as TOML."""
    out_dir = (report_dir if report_dir is not None else companion_calibration_dir()).expanduser()
    out_dir.mkdir(parents=True, exist_ok=True)
    target = out_dir / f"{vehicle_name}.toml"

    lines: list[str] = [
        "# Companion-side L3 calibration fingerprints and quality report (ADR-0030, spec 0019).",
        f"vehicle = {_toml_value(vehicle_name)}",
        f"profile_path = {_toml_value(str(profile_path))}",
        f"updated_at = {_toml_value(datetime.datetime.now(datetime.timezone.utc).isoformat())}",
        "",
        "[mcu_fingerprints]",
    ]
    for k in sorted(mcu_fingerprints):
        lines.append(f"{k} = {int(mcu_fingerprints[k])}")

    for step_id in sorted(steps):
        step_data = steps[step_id]
        lines.append("")
        lines.append(f"[steps.{step_id}]")
        for k in sorted(step_data):
            lines.append(f"{k} = {_toml_value(step_data[k])}")

    content = "\n".join(lines) + "\n"
    fd, tmp_name = tempfile.mkstemp(prefix=f".{vehicle_name}_", suffix=".toml.tmp", dir=str(out_dir))
    tmp_path = Path(tmp_name)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as fh:
            fh.write(content)
        os.replace(tmp_path, target)
    except Exception:
        tmp_path.unlink(missing_ok=True)
        raise
    return target


def load_calibration_report(
    vehicle_name: str,
    *,
    report_dir: Path | None = None,
) -> dict[str, Any] | None:
    """Loads a saved companion calibration report TOML, or None if absent."""
    out_dir = (report_dir if report_dir is not None else companion_calibration_dir()).expanduser()
    target = out_dir / f"{vehicle_name}.toml"
    if not target.is_file():
        return None
    with target.open("rb") as fh:
        return tomllib.load(fh)
