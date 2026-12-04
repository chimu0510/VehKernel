# SPDX-License-Identifier: GPL-3.0-or-later
"""ROS2 launch helpers for vehkernel_bringup (ADR-0029, spec 0018)."""

from __future__ import annotations

import tempfile
from dataclasses import replace
from pathlib import Path
from typing import Any

import yaml
from ament_index_python.packages import get_package_share_directory

from vehkernel_bringup.profile import (
    DEFAULT_NAV2_CONTROLLER,
    LocalizationConfig,
    ProfileError,
    VehicleProfile,
    _deep_merge,
    generate_nav2_overlay,
    load_localization_descriptor,
    load_profile,
    normalize_nav2_controller,
    resolve_vehicle_profile_path as _resolve_profile_path,
)


def package_share_dir() -> Path:
    """Return the installed share directory for vehkernel_bringup."""
    return Path(get_package_share_directory("vehkernel_bringup"))


def parse_bool_arg(value: str) -> bool:
    """Convert a ROS2 string launch argument to bool."""
    return value.strip().lower() in ("true", "1", "yes", "on")


def resolve_vehicle_profile_path(vehicle: str) -> Path:
    """Resolve a vehicle name (e.g. 'sitl') or explicit .toml path."""
    return _resolve_profile_path(vehicle, shipped_dir=package_share_dir() / "vehicles")


def load_vehicle_profile(
    vehicle: str,
    *,
    localization_override: str = "",
    mode_override: str = "",
    map_override: str = "",
) -> VehicleProfile:
    """Load a vehicle profile and apply optional launch-time localization overrides."""
    share_dir = package_share_dir()
    profile = load_profile(
        resolve_vehicle_profile_path(vehicle),
        sensors_dir=share_dir / "sensors",
        localization_dir=share_dir / "localization",
    )

    backend = localization_override.strip() or profile.localization.backend
    if backend != profile.localization.backend:
        desc_path = share_dir / "localization" / f"{backend}.toml"
        descriptor = load_localization_descriptor(desc_path)
        mode = mode_override.strip() or descriptor.default_mode
    else:
        descriptor = profile.localization.descriptor
        mode = mode_override.strip() or profile.localization.mode

    if mode not in descriptor.modes:
        raise ValueError(f"invalid mode {mode!r} for localization backend {backend!r}: {descriptor.modes}")

    for rule in descriptor.required_sensors:
        matched = [
            s for s in profile.sensors
            if s.descriptor.sensor_class == rule.sensor_class and rule.role in s.roles
        ]
        if len(matched) < rule.min_count:
            raise ValueError(
                f"localization backend {backend!r} requires at least {rule.min_count} "
                f"{rule.sensor_class!r} sensor(s) with role {rule.role!r}"
            )
        if rule.max_count is not None and len(matched) > rule.max_count:
            raise ValueError(
                f"localization backend {backend!r} accepts at most {rule.max_count} "
                f"{rule.sensor_class!r} sensor(s) with role {rule.role!r}"
            )

    map_value = map_override.strip() if map_override.strip() else profile.localization.map
    if mode in descriptor.requires_map and not map_value.strip():
        raise ValueError(f"localization backend {backend!r} in mode {mode!r} requires a non-empty map")

    new_loc = LocalizationConfig(
        backend=backend,
        mode=mode,
        map=map_value,
        descriptor=descriptor,
    )
    return replace(profile, localization=new_loc)


def resolve_map_yaml(map_arg: str) -> Path:
    """Resolve a map name or path to a .yaml occupancy grid file."""
    share_dir = package_share_dir()
    raw = map_arg.strip()
    if not raw:
        return share_dir / "maps" / "empty.yaml"

    candidate = Path(raw).expanduser()
    if candidate.is_file():
        return candidate.resolve()

    if "/" not in raw and not raw.endswith(".yaml"):
        shipped = share_dir / "maps" / f"{raw}.yaml"
        if shipped.is_file():
            return shipped
        saved = Path.home() / ".local" / "share" / "vehkernel" / "maps" / raw / "map.yaml"
        return saved

    shipped_rel = share_dir / "maps" / raw
    if shipped_rel.is_file():
        return shipped_rel
    return candidate.resolve()


class NoAliasDumper(yaml.SafeDumper):
    """SafeDumper that never emits YAML anchors or aliases (forbidden by rcl)."""

    def ignore_aliases(self, data: Any) -> bool:
        return True


def merge_params_file_override(base: dict[str, Any], params_file: str) -> dict[str, Any]:
    """Deep-merge an optional user YAML parameter file onto ``base``."""
    stripped = params_file.strip()
    if not stripped:
        return base
    user_path = Path(stripped).expanduser().resolve()
    with user_path.open("r", encoding="utf-8") as fh:
        user_cfg = yaml.safe_load(fh)
    if isinstance(user_cfg, dict):
        return _deep_merge(base, user_cfg)
    return base


def write_temp_yaml(data: dict[str, Any], *, prefix: str = "vehkernel_") -> str:
    """Write a parameter dict to a temporary YAML file and return its path."""
    with tempfile.NamedTemporaryFile(
        mode="w",
        encoding="utf-8",
        prefix=prefix,
        suffix=".yaml",
        delete=False,
    ) as fh:
        yaml.dump(data, fh, Dumper=NoAliasDumper, sort_keys=False)
        return fh.name


def build_merged_nav2_params_file(
    profile: VehicleProfile,
    *,
    controller: str = DEFAULT_NAV2_CONTROLLER,
    user_params_file: str = "",
    use_sim_time: bool = False,
) -> str:
    """Deep-merge nav2_base.yaml + controller preset + generated overlay + optional user YAML."""
    ctrl = normalize_nav2_controller(controller)
    share_dir = package_share_dir()
    base_path = share_dir / "params" / "nav2_base.yaml"
    with base_path.open("r", encoding="utf-8") as fh:
        base_params = yaml.safe_load(fh) or {}

    controller_path = share_dir / "params" / "controllers" / f"{ctrl}.yaml"
    with controller_path.open("r", encoding="utf-8") as fh:
        controller_params = yaml.safe_load(fh) or {}
    base_params = _deep_merge(base_params, controller_params)

    bt_xml = share_dir / "params" / "navigate_to_pose.xml"
    if bt_xml.is_file():
        bt_params = base_params.setdefault("bt_navigator", {}).setdefault("ros__parameters", {})
        bt_params.setdefault("default_nav_to_pose_bt_xml", str(bt_xml))

    user_overrides: dict[str, Any] | None = None
    if user_params_file.strip():
        user_path = Path(user_params_file).expanduser().resolve()
        with user_path.open("r", encoding="utf-8") as fh:
            loaded = yaml.safe_load(fh)
            if isinstance(loaded, dict):
                user_overrides = loaded

    overlay = generate_nav2_overlay(profile, user_overrides=user_overrides, controller=ctrl)
    merged = _deep_merge(base_params, overlay)

    if use_sim_time:
        sim_override = {"use_sim_time": True}
        for key, section in merged.items():
            if isinstance(section, dict):
                if "ros__parameters" in section and isinstance(section["ros__parameters"], dict):
                    section["ros__parameters"] = _deep_merge(section["ros__parameters"], sim_override)
                elif key in section and isinstance(section[key], dict) and "ros__parameters" in section[key]:
                    section[key]["ros__parameters"] = _deep_merge(section[key]["ros__parameters"], sim_override)

    return write_temp_yaml(merged, prefix="vehkernel_nav2_")


__all__ = [
    "NoAliasDumper",
    "ProfileError",
    "build_merged_nav2_params_file",
    "load_vehicle_profile",
    "merge_params_file_override",
    "package_share_dir",
    "parse_bool_arg",
    "resolve_map_yaml",
    "resolve_vehicle_profile_path",
    "write_temp_yaml",
]
