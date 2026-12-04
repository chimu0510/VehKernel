# SPDX-License-Identifier: GPL-3.0-or-later
"""Pure-Python vehicle profile, sensor/localization descriptor loader, and generators (ADR-0029, spec 0018).

Zero external dependencies: uses only Python 3.11+ stdlib (``tomllib``, ``xml.etree``).
No ROS2 or ``jsonschema`` imports are permitted in this module.
"""

from __future__ import annotations

import copy
import math
import os
import re
import tomllib
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

_IDENT_RE = re.compile(r"^[a-z0-9][a-z0-9_-]*$")

IMPLEMENTED_SENSOR_CLASSES = frozenset({"lidar_2d", "depth_camera"})
RESERVED_SENSOR_CLASSES = frozenset({"lidar_3d", "radar", "dvl"})
ALL_SENSOR_CLASSES = IMPLEMENTED_SENSOR_CLASSES | RESERVED_SENSOR_CLASSES

SENSOR_ROLES = frozenset({"slam", "localization", "obstacle"})
INTERFACE_KINDS = frozenset({"serial", "usb", "network"})
DEFAULT_NAV2_CONTROLLER = "rpp"
SUPPORTED_NAV2_CONTROLLERS = frozenset({"rpp", "mppi", "lqr"})

_PROFILE_TOP_KEYS = frozenset({"name", "footprint", "limits", "localization", "sensor"})
_FOOTPRINT_KEYS = frozenset({"radius", "polygon", "base_height"})
_LIMITS_KEYS = frozenset({
    "max_vel_x",
    "min_vel_x",
    "max_vel_y",
    "max_vel_theta",
    "acc_lim_x",
    "decel_lim_x",
    "acc_lim_y",
    "acc_lim_theta",
    "decel_lim_theta",
})
_LOCALIZATION_KEYS = frozenset({"backend", "mode", "map"})
_SENSOR_KEYS = frozenset({"name", "model", "roles", "pose", "interface"})
_POSE_KEYS = frozenset({"xyz", "rpy_deg"})

_INTERFACE_REQUIRED_KEYS: dict[str, frozenset[str]] = {
    "serial": frozenset({"kind", "device"}),
    "usb": frozenset({"kind"}),
    "network": frozenset({"kind", "host", "port"}),
}
_INTERFACE_ALLOWED_KEYS: dict[str, frozenset[str]] = {
    "serial": frozenset({"kind", "device", "baud", "vendor", "product", "serial", "port_path"}),
    "usb": frozenset({"kind", "vendor", "product", "serial", "port", "port_path"}),
    "network": frozenset({"kind", "host", "ip", "port"}),
}

_SENSOR_DESCRIPTOR_TOP_KEYS = frozenset({"sensor", "params", "remappings"})
_SENSOR_DESCRIPTOR_KEYS = frozenset({
    "model",
    "class",
    "interfaces",
    "package",
    "launch",
    "executable",
    "namespace",
    "apt_deps",
    "udev_group",
    "source_repo",
})

_LOCALIZATION_DESCRIPTOR_TOP_KEYS = frozenset({"localization"})
_LOCALIZATION_DESCRIPTOR_KEYS = frozenset({
    "backend",
    "modes",
    "default_mode",
    "requires_map",
    "required_sensors",
    "package",
    "launch",
    "python_launch",
    "params_file",
})


@dataclass(frozen=True)
class Diagnostic:
    """Single validation error with file path and key."""

    path: str
    key: str | None
    message: str

    def __str__(self) -> str:
        loc = f"{self.path} [{self.key}]" if self.key else self.path
        return f"{loc}: error: {self.message}"


class ProfileError(Exception):
    """Raised when a vehicle profile or descriptor fails validation."""

    def __init__(self, diagnostics: list[Diagnostic]):
        super().__init__("\n".join(map(str, diagnostics)))
        self.diagnostics = diagnostics


class _Diagnostics:
    def __init__(self, path: str) -> None:
        self.path = path
        self.errors: list[Diagnostic] = []

    def error(self, key: str | None, message: str) -> None:
        self.errors.append(Diagnostic(self.path, key, message))

    def __bool__(self) -> bool:
        return bool(self.errors)


@dataclass(frozen=True)
class Footprint:
    radius: float | None = None
    polygon: tuple[tuple[float, float], ...] | None = None
    base_height: float = 0.0


@dataclass(frozen=True)
class Limits:
    max_vel_x: float
    min_vel_x: float
    max_vel_y: float
    max_vel_theta: float
    acc_lim_x: float
    decel_lim_x: float
    acc_lim_y: float
    acc_lim_theta: float
    decel_lim_theta: float


@dataclass(frozen=True)
class Pose:
    xyz: tuple[float, float, float]
    rpy_deg: tuple[float, float, float]


@dataclass(frozen=True)
class SensorDescriptor:
    model: str
    sensor_class: str
    interfaces: tuple[str, ...]
    package: str
    launch: str | None
    executable: str | None
    namespace: str | None = None
    apt_deps: tuple[str, ...] = ()
    udev_group: str | None = None
    source_repo: str | None = None
    params: dict[str, Any] = field(default_factory=dict)
    remappings: dict[str, str] = field(default_factory=dict)
    source: str = ""


@dataclass(frozen=True)
class SensorSpec:
    name: str
    model: str
    roles: tuple[str, ...]
    pose: Pose
    interface: dict[str, Any]
    descriptor: SensorDescriptor
    resolved_params: dict[str, Any] = field(default_factory=dict)
    resolved_remappings: dict[str, str] = field(default_factory=dict)
    resolved_namespace: str | None = None


@dataclass(frozen=True)
class RequiredSensorRule:
    sensor_class: str
    role: str
    min_count: int = 1
    max_count: int | None = None


@dataclass(frozen=True)
class LocalizationDescriptor:
    backend: str
    modes: tuple[str, ...]
    default_mode: str
    requires_map: tuple[str, ...]  # mode names requiring a non-empty map
    required_sensors: tuple[RequiredSensorRule, ...]
    package: str | None = None
    launch: str | None = None
    python_launch: str | None = None
    params_file: str | None = None
    source: str = ""


@dataclass(frozen=True)
class LocalizationConfig:
    backend: str
    mode: str
    map: str
    descriptor: LocalizationDescriptor


@dataclass(frozen=True)
class VehicleProfile:
    name: str
    footprint: Footprint
    limits: Limits
    sensors: tuple[SensorSpec, ...]
    localization: LocalizationConfig
    source: str


def _is_number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _read_toml(path: Path) -> dict[str, Any]:
    try:
        with path.open("rb") as fh:
            return tomllib.load(fh)
    except OSError as exc:
        raise ProfileError([Diagnostic(str(path), None, f"cannot read file: {exc}")]) from exc
    except tomllib.TOMLDecodeError as exc:
        raise ProfileError([Diagnostic(str(path), None, f"invalid TOML: {exc}")]) from exc


def _check_unknown_keys(
    diags: _Diagnostics,
    table: dict[str, Any],
    allowed: frozenset[str],
    prefix: str,
) -> None:
    for key in sorted(table):
        if key not in allowed:
            full_key = f"{prefix}.{key}" if prefix else key
            diags.error(full_key, f"unknown key '{key}'")


def load_sensor_descriptor(path: Path) -> SensorDescriptor:
    """Load and validate a sensor model descriptor TOML."""
    data = _read_toml(path)
    diags = _Diagnostics(str(path))

    _check_unknown_keys(diags, data, _SENSOR_DESCRIPTOR_TOP_KEYS, "")
    sensor_tbl = data.get("sensor")
    if not isinstance(sensor_tbl, dict):
        diags.error("sensor", "missing or invalid [sensor] table")
        raise ProfileError(diags.errors)

    _check_unknown_keys(diags, sensor_tbl, _SENSOR_DESCRIPTOR_KEYS, "sensor")

    model = sensor_tbl.get("model")
    if not isinstance(model, str) or not _IDENT_RE.match(model):
        diags.error("sensor.model", "must be a non-empty lowercase identifier")
        model = ""

    sensor_class = sensor_tbl.get("class")
    if not isinstance(sensor_class, str) or sensor_class not in ALL_SENSOR_CLASSES:
        diags.error(
            "sensor.class",
            f"must be one of {sorted(ALL_SENSOR_CLASSES)}, got {sensor_class!r}",
        )
        sensor_class = ""

    interfaces = sensor_tbl.get("interfaces")
    if (
        not isinstance(interfaces, list)
        or not interfaces
        or not all(isinstance(i, str) and i in INTERFACE_KINDS for i in interfaces)
    ):
        diags.error(
            "sensor.interfaces",
            f"must be a non-empty list of {sorted(INTERFACE_KINDS)}",
        )
        interfaces = []

    package = sensor_tbl.get("package")
    if not isinstance(package, str) or not package.strip():
        diags.error("sensor.package", "must be a non-empty ROS2 package name")
        package = ""

    launch = sensor_tbl.get("launch")
    executable = sensor_tbl.get("executable")
    if launch is not None and (not isinstance(launch, str) or not launch.strip()):
        diags.error("sensor.launch", "must be a non-empty string when set")
    if executable is not None and (not isinstance(executable, str) or not executable.strip()):
        diags.error("sensor.executable", "must be a non-empty string when set")
    if launch is None and executable is None:
        diags.error("sensor", "must specify at least one of 'launch' or 'executable'")

    namespace = sensor_tbl.get("namespace")
    if namespace is not None and (not isinstance(namespace, str) or not namespace.strip()):
        diags.error("sensor.namespace", "must be a non-empty string when set")

    apt_deps_raw = sensor_tbl.get("apt_deps", [])
    if not isinstance(apt_deps_raw, list) or not all(isinstance(d, str) and d.strip() for d in apt_deps_raw):
        diags.error("sensor.apt_deps", "must be a list of non-empty strings")
        apt_deps: tuple[str, ...] = ()
    else:
        apt_deps = tuple(apt_deps_raw)

    udev_group = sensor_tbl.get("udev_group")
    if udev_group is not None and (not isinstance(udev_group, str) or not udev_group.strip()):
        diags.error("sensor.udev_group", "must be a non-empty string when set")

    source_repo = sensor_tbl.get("source_repo")
    if source_repo is not None and (not isinstance(source_repo, str) or not source_repo.strip()):
        diags.error("sensor.source_repo", "must be a non-empty string when set")

    params = data.get("params", {})
    if not isinstance(params, dict):
        diags.error("params", "must be a table")
        params = {}

    remappings = data.get("remappings", {})
    if not isinstance(remappings, dict) or not all(
        isinstance(k, str) and isinstance(v, str) for k, v in remappings.items()
    ):
        diags.error("remappings", "must be a table mapping strings to strings")
        remappings = {}

    if diags:
        raise ProfileError(diags.errors)

    return SensorDescriptor(
        model=model,
        sensor_class=sensor_class,
        interfaces=tuple(interfaces),
        package=package,
        launch=launch,
        executable=executable,
        namespace=namespace,
        apt_deps=apt_deps,
        udev_group=udev_group,
        source_repo=source_repo,
        params=dict(params),
        remappings=dict(remappings),
        source=str(path),
    )


def load_localization_descriptor(path: Path) -> LocalizationDescriptor:
    """Load and validate a localization backend descriptor TOML."""
    data = _read_toml(path)
    diags = _Diagnostics(str(path))

    _check_unknown_keys(diags, data, _LOCALIZATION_DESCRIPTOR_TOP_KEYS, "")
    loc_tbl = data.get("localization")
    if not isinstance(loc_tbl, dict):
        diags.error("localization", "missing or invalid [localization] table")
        raise ProfileError(diags.errors)

    _check_unknown_keys(diags, loc_tbl, _LOCALIZATION_DESCRIPTOR_KEYS, "localization")

    backend = loc_tbl.get("backend")
    if not isinstance(backend, str) or not _IDENT_RE.match(backend):
        diags.error("localization.backend", "must be a non-empty lowercase identifier")
        backend = ""

    modes = loc_tbl.get("modes")
    if not isinstance(modes, list) or not modes or not all(isinstance(m, str) and m.strip() for m in modes):
        diags.error("localization.modes", "must be a non-empty list of mode names")
        modes = []

    default_mode = loc_tbl.get("default_mode", modes[0] if modes else "")
    if modes and (not isinstance(default_mode, str) or default_mode not in modes):
        diags.error("localization.default_mode", f"must be one of {modes}")

    raw_requires_map = loc_tbl.get("requires_map", False)
    requires_map: tuple[str, ...] = ()
    if isinstance(raw_requires_map, bool):
        requires_map = tuple(modes) if raw_requires_map else ()
    elif isinstance(raw_requires_map, list) and all(isinstance(m, str) and m in modes for m in raw_requires_map):
        requires_map = tuple(raw_requires_map)
    else:
        diags.error("localization.requires_map", "must be a boolean or list of valid mode names")

    rules: list[RequiredSensorRule] = []
    raw_rules = loc_tbl.get("required_sensors", [])
    if not isinstance(raw_rules, list):
        diags.error("localization.required_sensors", "must be a list of tables")
    else:
        for idx, item in enumerate(raw_rules):
            key_prefix = f"localization.required_sensors[{idx}]"
            if not isinstance(item, dict):
                diags.error(key_prefix, "must be a table")
                continue
            s_class = item.get("class")
            role = item.get("role")
            min_count = item.get("min", 1)
            max_count = item.get("max")
            if not isinstance(s_class, str) or s_class not in ALL_SENSOR_CLASSES:
                diags.error(f"{key_prefix}.class", f"must be one of {sorted(ALL_SENSOR_CLASSES)}")
            if not isinstance(role, str) or role not in SENSOR_ROLES:
                diags.error(f"{key_prefix}.role", f"must be one of {sorted(SENSOR_ROLES)}")
            if not isinstance(min_count, int) or isinstance(min_count, bool) or min_count < 0:
                diags.error(f"{key_prefix}.min", "must be a non-negative integer")
            if max_count is not None and (
                not isinstance(max_count, int) or isinstance(max_count, bool) or max_count < min_count
            ):
                diags.error(f"{key_prefix}.max", "must be an integer >= min")
            if isinstance(s_class, str) and isinstance(role, str) and isinstance(min_count, int):
                rules.append(RequiredSensorRule(s_class, role, min_count, max_count))

    if diags:
        raise ProfileError(diags.errors)

    return LocalizationDescriptor(
        backend=backend,
        modes=tuple(modes),
        default_mode=str(default_mode),
        requires_map=requires_map,
        required_sensors=tuple(rules),
        package=loc_tbl.get("package"),
        launch=loc_tbl.get("launch"),
        python_launch=loc_tbl.get("python_launch"),
        params_file=loc_tbl.get("params_file"),
        source=str(path),
    )


def _builtin_none_localization() -> LocalizationDescriptor:
    return LocalizationDescriptor(
        backend="none",
        modes=("default",),
        default_mode="default",
        requires_map=(),
        required_sensors=(),
        source="<builtin:none>",
    )


def _validate_footprint(diags: _Diagnostics, raw: Any) -> Footprint | None:
    if not isinstance(raw, dict):
        diags.error("footprint", "missing or invalid [footprint] table")
        return None
    _check_unknown_keys(diags, raw, _FOOTPRINT_KEYS, "footprint")

    radius = raw.get("radius")
    polygon = raw.get("polygon")
    base_height = raw.get("base_height", 0.0)

    if not _is_number(base_height) or float(base_height) < 0.0:
        diags.error("footprint.base_height", "must be a finite number >= 0")

    if radius is not None and polygon is not None:
        diags.error("footprint", "specify either 'radius' or 'polygon', not both")
        return None
    if radius is None and polygon is None:
        diags.error("footprint", "must specify either 'radius' or 'polygon'")
        return None

    if radius is not None:
        if not _is_number(radius) or float(radius) <= 0.0:
            diags.error("footprint.radius", "must be a finite number > 0")
            return None
        return Footprint(radius=float(radius), base_height=float(base_height))

    if not isinstance(polygon, list) or len(polygon) < 3:
        diags.error("footprint.polygon", "must be a list of at least 3 [x, y] points")
        return None

    pts: list[tuple[float, float]] = []
    for idx, pt in enumerate(polygon):
        if not isinstance(pt, list) or len(pt) != 2 or not all(_is_number(v) for v in pt):
            diags.error(f"footprint.polygon[{idx}]", "must be a [x, y] pair of finite numbers")
        else:
            pts.append((float(pt[0]), float(pt[1])))
    if len(pts) != len(polygon):
        return None
    return Footprint(polygon=tuple(pts), base_height=float(base_height))


def _validate_limits(diags: _Diagnostics, raw: Any) -> Limits | None:
    if not isinstance(raw, dict):
        diags.error("limits", "missing or invalid [limits] table")
        return None
    _check_unknown_keys(diags, raw, _LIMITS_KEYS, "limits")

    def _req_pos(key: str) -> float | None:
        val = raw.get(key)
        if not _is_number(val) or float(val) <= 0.0:
            diags.error(f"limits.{key}", "must be a finite number > 0")
            return None
        return float(val)

    max_vel_x = _req_pos("max_vel_x")
    max_vel_theta = _req_pos("max_vel_theta")
    acc_lim_x = _req_pos("acc_lim_x")
    acc_lim_theta = _req_pos("acc_lim_theta")

    min_vel_x = raw.get("min_vel_x", 0.0)
    if not _is_number(min_vel_x) or float(min_vel_x) > 0.0:
        diags.error("limits.min_vel_x", "must be a finite number <= 0")

    max_vel_y = raw.get("max_vel_y", 0.0)
    if not _is_number(max_vel_y) or float(max_vel_y) < 0.0:
        diags.error("limits.max_vel_y", "must be a finite number >= 0")

    acc_lim_y = raw.get("acc_lim_y", 0.0)
    if not _is_number(acc_lim_y) or float(acc_lim_y) < 0.0:
        diags.error("limits.acc_lim_y", "must be a finite number >= 0")

    decel_lim_x = raw.get("decel_lim_x", -acc_lim_x if acc_lim_x is not None else -1.0)
    if not _is_number(decel_lim_x) or float(decel_lim_x) >= 0.0:
        diags.error("limits.decel_lim_x", "must be a finite number < 0")

    decel_lim_theta = raw.get("decel_lim_theta", -acc_lim_theta if acc_lim_theta is not None else -1.0)
    if not _is_number(decel_lim_theta) or float(decel_lim_theta) >= 0.0:
        diags.error("limits.decel_lim_theta", "must be a finite number < 0")

    if None in (max_vel_x, max_vel_theta, acc_lim_x, acc_lim_theta) or diags:
        return None

    return Limits(
        max_vel_x=max_vel_x,
        min_vel_x=float(min_vel_x),
        max_vel_y=float(max_vel_y),
        max_vel_theta=max_vel_theta,
        acc_lim_x=acc_lim_x,
        decel_lim_x=float(decel_lim_x),
        acc_lim_y=float(acc_lim_y),
        acc_lim_theta=acc_lim_theta,
        decel_lim_theta=float(decel_lim_theta),
    )


def _format_template(value: Any, subs: dict[str, Any]) -> Any:
    if isinstance(value, str):
        try:
            return value.format(**subs)
        except KeyError:
            return value
    return value


def _validate_sensor_entry(
    diags: _Diagnostics,
    idx: int,
    raw: Any,
    seen_names: set[str],
    sensors_dir: Path,
) -> SensorSpec | None:
    prefix = f"sensor[{idx}]"
    if not isinstance(raw, dict):
        diags.error(prefix, "must be a table")
        return None
    _check_unknown_keys(diags, raw, _SENSOR_KEYS, prefix)

    name = raw.get("name")
    if not isinstance(name, str) or not _IDENT_RE.match(name):
        diags.error(f"{prefix}.name", "must be a non-empty lowercase identifier")
        name = ""
    elif name in seen_names:
        diags.error(f"{prefix}.name", f"duplicate sensor name '{name}'")
    else:
        seen_names.add(name)

    model = raw.get("model")
    if not isinstance(model, str) or not _IDENT_RE.match(model):
        diags.error(f"{prefix}.model", "must be a non-empty lowercase identifier")
        return None

    desc_path = sensors_dir / f"{model}.toml"
    if not desc_path.is_file():
        diags.error(f"{prefix}.model", f"unknown sensor model '{model}' (expected {desc_path})")
        return None

    descriptor = load_sensor_descriptor(desc_path)
    if descriptor.sensor_class in RESERVED_SENSOR_CLASSES:
        diags.error(
            f"{prefix}.model",
            f"sensor class '{descriptor.sensor_class}' is reserved and not yet implemented",
        )
        return None

    roles_raw = raw.get("roles")
    if (
        not isinstance(roles_raw, list)
        or not roles_raw
        or not all(isinstance(r, str) and r in SENSOR_ROLES for r in roles_raw)
    ):
        diags.error(f"{prefix}.roles", f"must be a non-empty list of {sorted(SENSOR_ROLES)}")
        roles: tuple[str, ...] = ()
    else:
        roles = tuple(dict.fromkeys(roles_raw))

    pose_raw = raw.get("pose")
    pose: Pose | None = None
    if not isinstance(pose_raw, dict):
        diags.error(f"{prefix}.pose", "missing or invalid pose table")
    else:
        _check_unknown_keys(diags, pose_raw, _POSE_KEYS, f"{prefix}.pose")
        xyz = pose_raw.get("xyz")
        rpy_deg = pose_raw.get("rpy_deg")
        if not isinstance(xyz, list) or len(xyz) != 3 or not all(_is_number(v) for v in xyz):
            diags.error(f"{prefix}.pose.xyz", "must be a 3-element list [x, y, z] of finite numbers")
        if not isinstance(rpy_deg, list) or len(rpy_deg) != 3 or not all(_is_number(v) for v in rpy_deg):
            diags.error(f"{prefix}.pose.rpy_deg", "must be a 3-element list [roll, pitch, yaw] of finite numbers")
        if (
            isinstance(xyz, list)
            and len(xyz) == 3
            and all(_is_number(v) for v in xyz)
            and isinstance(rpy_deg, list)
            and len(rpy_deg) == 3
            and all(_is_number(v) for v in rpy_deg)
        ):
            pose = Pose(
                xyz=(float(xyz[0]), float(xyz[1]), float(xyz[2])),
                rpy_deg=(float(rpy_deg[0]), float(rpy_deg[1]), float(rpy_deg[2])),
            )

    iface_raw = raw.get("interface")
    if not isinstance(iface_raw, dict):
        diags.error(f"{prefix}.interface", "missing or invalid interface table")
        return None

    kind = iface_raw.get("kind")
    if not isinstance(kind, str) or kind not in INTERFACE_KINDS:
        diags.error(f"{prefix}.interface.kind", f"must be one of {sorted(INTERFACE_KINDS)}")
        return None
    if kind not in descriptor.interfaces:
        diags.error(
            f"{prefix}.interface.kind",
            f"model '{model}' accepts {list(descriptor.interfaces)}, not '{kind}'",
        )
        return None

    _check_unknown_keys(diags, iface_raw, _INTERFACE_ALLOWED_KEYS[kind], f"{prefix}.interface")
    for req_key in _INTERFACE_REQUIRED_KEYS[kind]:
        if req_key not in iface_raw:
            diags.error(f"{prefix}.interface.{req_key}", f"missing required field '{req_key}' for {kind}")

    if kind == "serial":
        dev = iface_raw.get("device")
        if dev is not None and (not isinstance(dev, str) or not dev.strip()):
            diags.error(f"{prefix}.interface.device", "must be a non-empty string")
        baud = iface_raw.get("baud")
        if baud is not None and (not isinstance(baud, int) or isinstance(baud, bool) or baud <= 0):
            diags.error(f"{prefix}.interface.baud", "must be a positive integer")
    elif kind == "network":
        host = iface_raw.get("host")
        if host is not None and (not isinstance(host, str) or not host.strip()):
            diags.error(f"{prefix}.interface.host", "must be a non-empty string")
        port = iface_raw.get("port")
        if port is not None and (not isinstance(port, int) or isinstance(port, bool) or not (1 <= port <= 65535)):
            diags.error(f"{prefix}.interface.port", "must be an integer in 1..65535")

    for opt_str_key in ("vendor", "product", "serial", "port_path"):
        opt_val = iface_raw.get(opt_str_key)
        if opt_val is not None and (not isinstance(opt_val, str) or not opt_val.strip()):
            diags.error(f"{prefix}.interface.{opt_str_key}", "must be a non-empty string")

    if pose is None or not name or not roles:
        return None

    subs = {
        "name": name,
        "frame_id": f"{name}_link",
        **{k: v for k, v in iface_raw.items() if k != "kind"},
    }
    resolved_params = {k: _format_template(v, subs) for k, v in descriptor.params.items()}
    resolved_remappings = {
        str(_format_template(k, subs)): str(_format_template(v, subs))
        for k, v in descriptor.remappings.items()
    }
    resolved_namespace = (
        str(_format_template(descriptor.namespace, subs))
        if descriptor.namespace is not None
        else None
    )

    return SensorSpec(
        name=name,
        model=model,
        roles=roles,
        pose=pose,
        interface=dict(iface_raw),
        descriptor=descriptor,
        resolved_params=resolved_params,
        resolved_remappings=resolved_remappings,
        resolved_namespace=resolved_namespace,
    )


def load_profile(
    profile_path: Path | str,
    *,
    sensors_dir: Path | None = None,
    localization_dir: Path | None = None,
) -> VehicleProfile:
    """Load, validate, and resolve a vehicle profile TOML file."""
    path = Path(profile_path)
    pkg_root = Path(__file__).resolve().parent.parent
    s_dir = sensors_dir if sensors_dir is not None else pkg_root / "sensors"
    l_dir = localization_dir if localization_dir is not None else pkg_root / "localization"

    data = _read_toml(path)
    diags = _Diagnostics(str(path))
    _check_unknown_keys(diags, data, _PROFILE_TOP_KEYS, "")

    name = data.get("name")
    if not isinstance(name, str) or not _IDENT_RE.match(name):
        diags.error("name", "must be a non-empty lowercase identifier")
        name = ""

    footprint = _validate_footprint(diags, data.get("footprint"))
    limits = _validate_limits(diags, data.get("limits"))

    raw_sensors = data.get("sensor", [])
    if not isinstance(raw_sensors, list):
        diags.error("sensor", "must be an array of [[sensor]] tables")
        raw_sensors = []

    seen_names: set[str] = set()
    sensors: list[SensorSpec] = []
    for idx, entry in enumerate(raw_sensors):
        spec = _validate_sensor_entry(diags, idx, entry, seen_names, s_dir)
        if spec is not None:
            sensors.append(spec)

    loc_raw = data.get("localization")
    loc_cfg: LocalizationConfig | None = None
    if not isinstance(loc_raw, dict):
        diags.error("localization", "missing or invalid [localization] table")
    else:
        _check_unknown_keys(diags, loc_raw, _LOCALIZATION_KEYS, "localization")
        backend = loc_raw.get("backend")
        if not isinstance(backend, str) or not _IDENT_RE.match(backend):
            diags.error("localization.backend", "must be a non-empty lowercase identifier")
        else:
            loc_path = l_dir / f"{backend}.toml"
            loc_desc: LocalizationDescriptor | None = None
            if loc_path.is_file():
                loc_desc = load_localization_descriptor(loc_path)
            elif backend == "none":
                loc_desc = _builtin_none_localization()
            else:
                diags.error(
                    "localization.backend",
                    f"unknown localization backend '{backend}' (expected {loc_path})",
                )

            if loc_desc is not None:
                mode = loc_raw.get("mode", loc_desc.default_mode)
                if not isinstance(mode, str) or mode not in loc_desc.modes:
                    diags.error(
                        "localization.mode",
                        f"must be one of {list(loc_desc.modes)} for backend '{backend}'",
                    )
                map_name = loc_raw.get("map", "")
                if not isinstance(map_name, str):
                    diags.error("localization.map", "must be a string")
                    map_name = ""
                if isinstance(mode, str) and mode in loc_desc.requires_map and not map_name.strip():
                    diags.error(
                        "localization.map",
                        f"backend '{backend}' in mode '{mode}' requires a non-empty map",
                    )

                for rule in loc_desc.required_sensors:
                    matched = [
                        s for s in sensors
                        if s.descriptor.sensor_class == rule.sensor_class and rule.role in s.roles
                    ]
                    if len(matched) < rule.min_count:
                        diags.error(
                            "localization.backend",
                            f"backend '{backend}' requires at least {rule.min_count} "
                            f"'{rule.sensor_class}' sensor(s) with role '{rule.role}'",
                        )
                    if rule.max_count is not None and len(matched) > rule.max_count:
                        diags.error(
                            "localization.backend",
                            f"backend '{backend}' accepts at most {rule.max_count} "
                            f"'{rule.sensor_class}' sensor(s) with role '{rule.role}'",
                        )

                if not diags:
                    loc_cfg = LocalizationConfig(
                        backend=backend,
                        mode=str(mode),
                        map=map_name,
                        descriptor=loc_desc,
                    )

    if diags or footprint is None or limits is None or loc_cfg is None:
        raise ProfileError(diags.errors)

    return VehicleProfile(
        name=name,
        footprint=footprint,
        limits=limits,
        sensors=tuple(sensors),
        localization=loc_cfg,
        source=str(path),
    )


def generate_urdf(profile: VehicleProfile) -> str:
    """Generate a URDF XML string with ``base_link`` as the root link."""
    robot = ET.Element("robot", name=profile.name)
    ET.SubElement(robot, "link", name="base_link")
    ET.SubElement(robot, "link", name="base_footprint")

    base_joint = ET.SubElement(robot, "joint", name="base_footprint_joint", type="fixed")
    ET.SubElement(base_joint, "parent", link="base_link")
    ET.SubElement(base_joint, "child", link="base_footprint")
    z_foot = -profile.footprint.base_height
    ET.SubElement(base_joint, "origin", xyz=f"0 0 {z_foot:.9g}", rpy="0 0 0")

    for sensor in profile.sensors:
        link_name = f"{sensor.name}_link"
        ET.SubElement(robot, "link", name=link_name)
        joint = ET.SubElement(robot, "joint", name=f"{sensor.name}_joint", type="fixed")
        ET.SubElement(joint, "parent", link="base_link")
        ET.SubElement(joint, "child", link=link_name)
        x, y, z = sensor.pose.xyz
        r_deg, p_deg, y_deg = sensor.pose.rpy_deg
        r_rad = math.radians(r_deg)
        p_rad = math.radians(p_deg)
        y_rad = math.radians(y_deg)
        ET.SubElement(
            joint,
            "origin",
            xyz=f"{x:.9g} {y:.9g} {z:.9g}",
            rpy=f"{r_rad:.9g} {p_rad:.9g} {y_rad:.9g}",
        )

    ET.indent(robot, space="  ")
    return ET.tostring(robot, encoding="unicode", xml_declaration=True) + "\n"


def _deep_merge(base: dict[str, Any], override: dict[str, Any]) -> dict[str, Any]:
    merged = dict(base)
    for key, val in override.items():
        if key in merged and isinstance(merged[key], dict) and isinstance(val, dict):
            merged[key] = _deep_merge(merged[key], val)
        else:
            merged[key] = val
    return merged


def _voxel_z_bounds(base_height: float) -> tuple[float, float]:
    # base_link sits at z = 0 in odom/map, so the floor is at z = -base_height.
    # Start the 3D obstacle band 10 cm above the floor (z_resolution = 0.05 m, mark_threshold = 1
    # requires >= 2 occupied vertical voxels, i.e. obstacles reaching >= 15 cm above the floor)
    # and cap depth marking at 2.0 m so suspension pitch or depth noise never marks the floor
    # while low obstacles (~20 cm stools/boxes) are still reliably detected.
    voxel_min_z = round(-base_height + 0.10, 3)
    voxel_max_z = round(voxel_min_z + 0.80, 3)
    return voxel_min_z, voxel_max_z


def _format_polygon(points: list[tuple[float, float]] | tuple[tuple[float, float], ...]) -> str:
    pts_str = ", ".join(f"[{x:g}, {y:g}]" for x, y in points)
    return f"[{pts_str}]"


def _expand_polygon(
    polygon: tuple[tuple[float, float], ...],
    *,
    front: float,
    rear: float,
    side: float,
) -> str:
    """Expand a base_link footprint polygon outward along +x (front), -x (rear), and +/-y (sides)."""
    xs = [x for x, _ in polygon]
    ys = [y for _, y in polygon]
    cx = 0.5 * (min(xs) + max(xs))
    cy = 0.5 * (min(ys) + max(ys))
    expanded: list[tuple[float, float]] = []
    for x, y in polygon:
        if x > cx:
            nx = round(x + front, 6)
        elif x < cx:
            nx = round(x - rear, 6)
        else:
            nx = round(x, 6)
        if y > cy:
            ny = round(y + side, 6)
        elif y < cy:
            ny = round(y - side, 6)
        else:
            ny = round(y, 6)
        expanded.append((nx, ny))
    return _format_polygon(expanded)


def _build_lqr_collision_monitor_params(profile: VehicleProfile) -> dict[str, Any]:
    """Build nav2_collision_monitor polygon/circle and sensor source params for controller='lqr'."""
    if profile.footprint.polygon is not None:
        stop_zone: dict[str, Any] = {
            "type": "polygon",
            "points": _expand_polygon(profile.footprint.polygon, front=0.02, rear=0.02, side=0.02),
            "action_type": "stop",
            "min_points": 4,
            "visualize": True,
            "enabled": True,
        }
        slowdown_zone: dict[str, Any] = {
            "type": "polygon",
            "points": _expand_polygon(profile.footprint.polygon, front=0.25, rear=0.08, side=0.08),
            "action_type": "slowdown",
            "slowdown_ratio": 0.4,
            "min_points": 4,
            "visualize": True,
            "enabled": True,
        }
    else:
        assert profile.footprint.radius is not None
        radius = profile.footprint.radius
        stop_zone = {
            "type": "circle",
            "radius": round(radius + 0.02, 6),
            "action_type": "stop",
            "min_points": 4,
            "visualize": True,
            "enabled": True,
        }
        slowdown_zone = {
            "type": "circle",
            "radius": round(radius + 0.20, 6),
            "action_type": "slowdown",
            "slowdown_ratio": 0.4,
            "min_points": 4,
            "visualize": True,
            "enabled": True,
        }

    voxel_min_z, voxel_max_z = _voxel_z_bounds(profile.footprint.base_height)
    source_names: list[str] = []
    sources: dict[str, Any] = {}
    for sensor in profile.sensors:
        if "obstacle" not in sensor.roles:
            continue
        s_class = sensor.descriptor.sensor_class
        if s_class == "lidar_2d":
            source_names.append(sensor.name)
            sources[sensor.name] = {
                "type": "scan",
                "topic": f"/{sensor.name}/scan",
                "enabled": True,
            }
        elif s_class in ("depth_camera", "lidar_3d", "radar"):
            source_names.append(sensor.name)
            sources[sensor.name] = {
                "type": "pointcloud",
                "topic": f"/{sensor.name}/points",
                "min_height": voxel_min_z,
                "max_height": voxel_max_z,
                "enabled": True,
            }

    cm_params: dict[str, Any] = {
        "polygons": ["FootprintStop", "FootprintSlowdown"],
        "FootprintStop": stop_zone,
        "FootprintSlowdown": slowdown_zone,
    }
    if source_names:
        cm_params["observation_sources"] = source_names
        cm_params.update(sources)
    else:
        # rcl_yaml_param_parser rejects an untyped empty list []; keep the base scan source disabled.
        cm_params["observation_sources"] = ["scan"]
        cm_params["scan"] = {
            "type": "scan",
            "topic": "scan",
            "enabled": False,
        }
    return cm_params


def _build_observation_layers(
    sensors: tuple[SensorSpec, ...],
    base_height: float,
) -> tuple[dict[str, Any], dict[str, Any]]:
    obstacle_sources: dict[str, Any] = {}
    obstacle_names: list[str] = []
    voxel_sources: dict[str, Any] = {}
    voxel_names: list[str] = []

    voxel_min_z, voxel_max_z = _voxel_z_bounds(base_height)

    for sensor in sensors:
        if "obstacle" not in sensor.roles:
            continue
        s_class = sensor.descriptor.sensor_class
        if s_class == "lidar_2d":
            obstacle_names.append(sensor.name)
            obstacle_sources[sensor.name] = {
                "topic": f"/{sensor.name}/scan",
                "data_type": "LaserScan",
                "clearing": True,
                "marking": True,
                "min_obstacle_height": -0.5,
                "max_obstacle_height": 2.0,
                "obstacle_max_range": 4.0,
                "raytrace_max_range": 5.0,
                "qos_profile": "sensor_data",
                "reliability": "best_effort",
            }
        elif s_class in ("depth_camera", "lidar_3d", "radar"):
            voxel_names.append(sensor.name)
            voxel_sources[sensor.name] = {
                "topic": f"/{sensor.name}/points",
                "data_type": "PointCloud2",
                "clearing": True,
                "marking": True,
                "min_obstacle_height": voxel_min_z,
                "max_obstacle_height": voxel_max_z,
                "obstacle_min_range": 0.40,
                "obstacle_max_range": 2.0,
                "raytrace_min_range": 0.40,
                "raytrace_max_range": 3.5,
                "qos_profile": "sensor_data",
                "reliability": "best_effort",
            }

    obstacle_layer: dict[str, Any] = {
        "enabled": bool(obstacle_names),
        "observation_sources": " ".join(obstacle_names),
        **obstacle_sources,
    }
    voxel_layer: dict[str, Any] = {
        "enabled": bool(voxel_names),
        "origin_z": voxel_min_z,
        "max_obstacle_height": voxel_max_z,
        "observation_sources": " ".join(voxel_names),
        **voxel_sources,
    }
    return obstacle_layer, voxel_layer


def normalize_nav2_controller(controller: str) -> str:
    """Validate and normalize a Nav2 controller preset name (defaults to 'rpp')."""
    normalized = controller.strip().lower() or DEFAULT_NAV2_CONTROLLER
    if normalized not in SUPPORTED_NAV2_CONTROLLERS:
        allowed = ", ".join(sorted(SUPPORTED_NAV2_CONTROLLERS))
        raise ValueError(f"unknown Nav2 controller {controller!r} (supported: {allowed})")
    return normalized


def generate_nav2_overlay(
    profile: VehicleProfile,
    user_overrides: dict[str, Any] | None = None,
    *,
    controller: str = DEFAULT_NAV2_CONTROLLER,
) -> dict[str, Any]:
    """Generate the Nav2 parameter overlay dictionary from a validated profile."""
    ctrl = normalize_nav2_controller(controller)
    if profile.footprint.polygon is not None:
        polygon_str = _format_polygon(profile.footprint.polygon)
        # FootprintCollisionChecker evaluates the full polygon boundary against
        # >= INSCRIBED_INFLATED_OBSTACLE (253). Keeping inflation_layer enabled on
        # local_costmap paints 253 out to inscribed_radius around every lethal cell,
        # which double-counts inscribed_radius on every edge of the polygon (inflating
        # effective width by +2 * inscribed_radius) and stalls RPP / recovery behaviors
        # in corridors wider than the vehicle. Keep local inflation disabled on the 2.5 cm
        # local_costmap: use 0.0 padding for RPP and LQR and 0.025 m (1 cell) safety margin
        # for MPPI so its binary CostCritic never cuts inside corners down to 0 cm clearance.
        local_footprint_params: dict[str, Any] = {
            "footprint": polygon_str,
            "footprint_padding": 0.025 if ctrl == "mppi" else 0.0,
            "inflation_layer": {"enabled": False},
        }
        # SmacPlannerHybrid checks the rotated polygon footprint at every (x, y, theta) pose
        # against lethal obstacles while global_costmap inflation_layer centers paths down
        # narrow corridors. Use -0.04 m padding (~0.8 cell on the coarse 5 cm global grid)
        # to offset Bresenham edge rasterization and 5 cm static-map quantization so 90 cm
        # corridors stay passable while local_costmap (2.5 cm) keeps zero-padded checks.
        global_footprint_params: dict[str, Any] = {
            "footprint": polygon_str,
            "footprint_padding": -0.04,
        }
    else:
        local_footprint_params = {"robot_radius": profile.footprint.radius}
        global_footprint_params = {"robot_radius": profile.footprint.radius}

    obstacle_layer, voxel_layer = _build_observation_layers(profile.sensors, profile.footprint.base_height)
    local_costmap_params: dict[str, Any] = {
        **local_footprint_params,
        "obstacle_layer": obstacle_layer,
        "voxel_layer": voxel_layer,
    }
    # Static 3D obstacles live in static_layer (/map); disabling voxel_layer on
    # global_costmap prevents Astra S NaN-ray ghosts from corrupting the global plan.
    global_costmap_params: dict[str, Any] = {
        **global_footprint_params,
        "obstacle_layer": copy.deepcopy(obstacle_layer),
        "voxel_layer": {"enabled": False},
    }
    is_rtabmap = profile.localization.backend == "rtabmap"
    if is_rtabmap:
        local_costmap_params["global_frame"] = "icp_odom"

    lim = profile.limits
    is_polygon = profile.footprint.polygon is not None
    if ctrl == "mppi":
        controller_server_params: dict[str, Any] = {
            "controller_frequency": 10.0,
            "enable_stamped_cmd_vel": True,
            "FollowPath": {
                "vx_max": lim.max_vel_x,
                "vx_min": lim.min_vel_x,
                "wz_max": lim.max_vel_theta,
                "ax_max": lim.acc_lim_x,
                "ax_min": lim.decel_lim_x,
                "az_max": lim.acc_lim_theta,
                "CostCritic": {
                    "consider_footprint": is_polygon,
                },
            },
        }
    elif ctrl == "lqr":
        controller_server_params = {
            "controller_frequency": 20.0,
            "enable_stamped_cmd_vel": True,
            "FollowPath": {
                "vx_max": lim.max_vel_x,
                "vx_min": lim.min_vel_x,
                "wz_max": lim.max_vel_theta,
                "ax_max": lim.acc_lim_x,
                "ax_min": lim.decel_lim_x,
                "az_max": lim.acc_lim_theta,
                "rotate_to_heading_angular_vel": lim.max_vel_theta,
                "max_angular_accel": lim.acc_lim_theta,
            },
        }
    else:
        controller_server_params = {
            "controller_frequency": 20.0,
            "enable_stamped_cmd_vel": True,
            "FollowPath": {
                "desired_linear_vel": lim.max_vel_x,
                "rotate_to_heading_angular_vel": lim.max_vel_theta,
                "max_angular_accel": lim.acc_lim_theta,
            },
        }
    overlay: dict[str, Any] = {
        "controller_server": {
            "ros__parameters": controller_server_params,
        },
        "behavior_server": {
            "ros__parameters": {
                "enable_stamped_cmd_vel": True,
                **({"local_frame": "icp_odom"} if is_rtabmap else {}),
            }
        },
        "velocity_smoother": {
            "ros__parameters": {
                "smoothing_frequency": 20.0,
                "enable_stamped_cmd_vel": True,
                "max_velocity": [lim.max_vel_x, lim.max_vel_y, lim.max_vel_theta],
                "min_velocity": [lim.min_vel_x, -lim.max_vel_y, -lim.max_vel_theta],
                "max_accel": [lim.acc_lim_x, lim.acc_lim_y, lim.acc_lim_theta],
                "max_decel": [lim.decel_lim_x, -lim.acc_lim_y, lim.decel_lim_theta],
            }
        },
        "local_costmap": {
            "local_costmap": {
                "ros__parameters": local_costmap_params,
            }
        },
        "global_costmap": {
            "global_costmap": {
                "ros__parameters": global_costmap_params,
            }
        },
    }
    collision_monitor_params: dict[str, Any] = {}
    if ctrl == "lqr":
        collision_monitor_params.update(_build_lqr_collision_monitor_params(profile))
    if is_rtabmap:
        collision_monitor_params["odom_frame_id"] = "icp_odom"
    if collision_monitor_params:
        overlay["collision_monitor"] = {
            "ros__parameters": collision_monitor_params,
        }

    if user_overrides:
        overlay = _deep_merge(overlay, user_overrides)
    return overlay


def user_vehicles_dir() -> Path:
    """Return the user-owned vehicle profile directory (~/.config/vehkernel/vehicles)."""
    return Path.home() / ".config" / "vehkernel" / "vehicles"


def _default_shipped_vehicles_dir() -> Path:
    """Return shipped vehicles/ dir in either a source checkout or a colcon install."""
    here = Path(__file__).resolve()
    for parent in here.parents:
        direct = parent / "vehicles"
        if direct.is_dir():
            return direct
        installed = parent / "share" / "vehkernel_bringup" / "vehicles"
        if installed.is_dir():
            return installed
    for prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep):
        if not prefix:
            continue
        installed = Path(prefix) / "share" / "vehkernel_bringup" / "vehicles"
        if installed.is_dir():
            return installed
    return here.parent.parent / "vehicles"


def resolve_vehicle_profile_path(
    vehicle: str,
    *,
    user_dir: Path | None = None,
    shipped_dir: Path | None = None,
) -> Path:
    """Resolve a vehicle name (e.g. 'sitl') or explicit .toml path.

    For a bare vehicle name, checks ~/.config/vehkernel/vehicles/<name>.toml
    before the shipped vehicles/<name>.toml directory (ADR-0029, ADR-0030).
    """
    candidate = Path(vehicle).expanduser()
    if candidate.is_file() or "/" in vehicle or vehicle.endswith(".toml"):
        return candidate.resolve()

    resolved_user_dir = user_dir if user_dir is not None else user_vehicles_dir()
    user_candidate = resolved_user_dir / f"{vehicle}.toml"
    if user_candidate.is_file():
        return user_candidate

    resolved_shipped_dir = shipped_dir if shipped_dir is not None else _default_shipped_vehicles_dir()
    return resolved_shipped_dir / f"{vehicle}.toml"
