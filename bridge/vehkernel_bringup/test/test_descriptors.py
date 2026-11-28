# SPDX-License-Identifier: GPL-3.0-or-later
"""Seam B descriptor, vehicle profile, and vehkernel.repos validation tests (zero ROS2 imports)."""

from __future__ import annotations

import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

import pytest

_PKG_ROOT = Path(__file__).resolve().parent.parent
_BRIDGE_ROOT = _PKG_ROOT.parent
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from vehkernel_bringup.profile import (  # noqa: E402
    ALL_SENSOR_CLASSES,
    generate_nav2_overlay,
    generate_urdf,
    load_localization_descriptor,
    load_profile,
    load_sensor_descriptor,
)

_SHA40_RE = re.compile(r"^[0-9a-f]{40}$")


def _parse_repos_yaml(path: Path) -> dict[str, Any]:
    """Parse vcstool .repos YAML using PyYAML when available, or a strict stdlib fallback."""
    text = path.read_text(encoding="utf-8")
    try:
        import yaml  # type: ignore[import-untyped]

        data = yaml.safe_load(text)
        assert isinstance(data, dict), f"{path}: top-level YAML must be a mapping"
        return data
    except ModuleNotFoundError:
        pass

    # Minimal strict parser for vcstool .repos (repositories -> repo -> key: value).
    root: dict[str, Any] = {}
    current_repo: dict[str, str] | None = None
    in_repos = False
    for lineno, raw in enumerate(text.splitlines(), start=1):
        stripped = raw.strip()
        if not stripped or stripped.startswith("#"):
            continue
        indent = len(raw) - len(raw.lstrip(" "))
        if indent == 0:
            assert stripped == "repositories:", f"{path}:{lineno}: expected 'repositories:'"
            root["repositories"] = {}
            in_repos = True
            current_repo = None
        elif indent == 2 and in_repos:
            assert stripped.endswith(":"), f"{path}:{lineno}: expected '<repo>:'"
            repo_name = stripped[:-1].strip()
            current_repo = {}
            root["repositories"][repo_name] = current_repo
        elif indent == 4 and current_repo is not None:
            assert ":" in stripped, f"{path}:{lineno}: expected 'key: value'"
            k, v = stripped.split(":", 1)
            current_repo[k.strip()] = v.strip().strip("'\"")
        else:
            pytest.fail(f"{path}:{lineno}: unexpected YAML structure: {raw!r}")
    return root


def test_all_shipped_sensor_descriptors_load_cleanly() -> None:
    sensors_dir = _PKG_ROOT / "sensors"
    files = sorted(sensors_dir.glob("*.toml"))
    assert {f.stem for f in files} >= {"lslidar-n10p", "orbbec-astra-s"}
    for path in files:
        desc = load_sensor_descriptor(path)
        assert desc.model == path.stem
        assert desc.sensor_class in ALL_SENSOR_CLASSES


def test_all_shipped_localization_descriptors_load_cleanly() -> None:
    loc_dir = _PKG_ROOT / "localization"
    files = sorted(loc_dir.glob("*.toml"))
    assert {f.stem for f in files} >= {"amcl", "none", "slam_toolbox"}
    for path in files:
        desc = load_localization_descriptor(path)
        assert desc.backend == path.stem
        assert desc.default_mode in desc.modes


def test_all_shipped_vehicle_profiles_load_cleanly() -> None:
    vehicles_dir = _PKG_ROOT / "vehicles"
    files = sorted(vehicles_dir.glob("*.toml"))
    assert {f.stem for f in files} >= {"sitl", "wheeltec-4wd-diff"}
    for path in files:
        profile = load_profile(path)
        assert profile.name == path.stem


def test_wheeltec_4wd_diff_profile_urdf_and_nav2_overlay() -> None:
    profile = load_profile(_PKG_ROOT / "vehicles" / "wheeltec-4wd-diff.toml")
    assert profile.name == "wheeltec-4wd-diff"
    assert profile.localization.backend == "slam_toolbox"
    assert profile.localization.mode == "mapping"
    assert len(profile.sensors) == 2

    by_name = {s.name: s for s in profile.sensors}
    lidar = by_name["front_lidar"]
    assert lidar.model == "lslidar-n10p"
    assert lidar.interface["baud"] == 460800
    assert lidar.interface["device"] == "/dev/vk-front_lidar"
    assert lidar.resolved_namespace is None
    assert lidar.resolved_params["lidar_name"] == "N10_P"
    assert lidar.resolved_params["interface_selection"] == "serial"
    assert lidar.resolved_params["serial_port_"] == "/dev/vk-front_lidar"
    assert lidar.resolved_params["frame_id"] == "front_lidar_link"
    assert lidar.resolved_params["scan_topic"] == "/front_lidar/scan"
    assert lidar.resolved_params["pubScan"] is True
    assert lidar.resolved_params["pubPointCloud2"] is False

    cam = by_name["front_camera"]
    assert cam.model == "orbbec-astra-s"
    assert cam.interface["vendor"] == "2bc5"
    assert cam.interface["product"] == "0402"
    assert cam.resolved_namespace == "/front_camera"
    assert cam.resolved_params["camera_name"] == "front_camera"
    assert cam.resolved_params["camera_link_frame_id"] == "front_camera_link"
    assert cam.resolved_params["enable_point_cloud"] is True
    assert cam.resolved_params["enable_color"] is False
    assert cam.resolved_params["enable_depth"] is True
    assert cam.resolved_params["enable_ir"] is False
    assert cam.resolved_params["publish_tf"] is True
    assert cam.resolved_remappings == {"/front_camera/depth/points": "/front_camera/points"}

    urdf = generate_urdf(profile)
    root = ET.fromstring(urdf)
    assert root.tag == "robot"
    links = {el.attrib["name"] for el in root.findall("link")}
    assert links >= {"base_link", "base_footprint", "front_lidar_link", "front_camera_link"}
    joints = {j.attrib["name"]: j for j in root.findall("joint")}
    assert all(j.find("child").attrib["link"] != "base_link" for j in joints.values())
    assert joints["base_footprint_joint"].find("parent").attrib["link"] == "base_link"
    assert joints["front_lidar_joint"].find("parent").attrib["link"] == "base_link"
    assert joints["front_lidar_joint"].find("child").attrib["link"] == "front_lidar_link"
    assert joints["front_camera_joint"].find("parent").attrib["link"] == "base_link"
    assert joints["front_camera_joint"].find("child").attrib["link"] == "front_camera_link"

    overlay = generate_nav2_overlay(profile)
    for costmap_key in ("local_costmap", "global_costmap"):
        cm = overlay[costmap_key][costmap_key]["ros__parameters"]
        obs = cm["obstacle_layer"]
        assert obs["enabled"] is True
        assert obs["observation_sources"] == "front_lidar"
        assert obs["front_lidar"]["topic"] == "/front_lidar/scan"
        assert obs["front_lidar"]["data_type"] == "LaserScan"
        assert obs["front_lidar"]["qos_profile"] == "sensor_data"
        assert obs["front_lidar"]["reliability"] == "best_effort"

        vox = cm["voxel_layer"]
        assert vox["enabled"] is True
        assert vox["observation_sources"] == "front_camera"
        assert vox["front_camera"]["topic"] == "/front_camera/points"
        assert vox["front_camera"]["data_type"] == "PointCloud2"
        assert vox["front_camera"]["qos_profile"] == "sensor_data"
        assert vox["front_camera"]["reliability"] == "best_effort"


def test_vehkernel_repos_is_valid_and_commit_pinned() -> None:
    repos_path = _BRIDGE_ROOT / "vehkernel.repos"
    assert repos_path.is_file(), f"missing {repos_path}"
    data = _parse_repos_yaml(repos_path)
    repos = data.get("repositories")
    assert isinstance(repos, dict) and repos, "repositories must be a non-empty mapping"

    for repo_name, entry in repos.items():
        assert isinstance(entry, dict), f"{repo_name}: entry must be a mapping"
        assert entry.get("type") == "git", f"{repo_name}: type must be 'git'"
        url = entry.get("url", "")
        assert isinstance(url, str) and url.startswith("https://"), f"{repo_name}: url must use https://"
        version = entry.get("version", "")
        assert isinstance(version, str) and _SHA40_RE.match(version), (
            f"{repo_name}: version {version!r} must be a full 40-hex-character commit SHA"
        )

    for desc_path in sorted((_PKG_ROOT / "sensors").glob("*.toml")):
        desc = load_sensor_descriptor(desc_path)
        if desc.source_repo is not None:
            assert desc.source_repo in repos, (
                f"{desc_path.name}: source_repo {desc.source_repo!r} missing from {repos_path}"
            )


def test_nav2_overlay_does_not_share_costmap_objects() -> None:
    profile = load_profile(_PKG_ROOT / "vehicles" / "wheeltec-4wd-diff.toml")
    overlay = generate_nav2_overlay(profile)
    local_cm = overlay["local_costmap"]["local_costmap"]["ros__parameters"]
    global_cm = overlay["global_costmap"]["global_costmap"]["ros__parameters"]

    assert local_cm is not global_cm
    assert local_cm["obstacle_layer"] is not global_cm["obstacle_layer"]
    assert local_cm["voxel_layer"] is not global_cm["voxel_layer"]
    assert local_cm["obstacle_layer"]["front_lidar"] is not global_cm["obstacle_layer"]["front_lidar"]
    assert local_cm["voxel_layer"]["front_camera"] is not global_cm["voxel_layer"]["front_camera"]


def test_merged_nav2_params_and_write_temp_yaml_emit_no_aliases(monkeypatch: pytest.MonkeyPatch) -> None:
    yaml = pytest.importorskip("yaml")
    pytest.importorskip("ament_index_python")
    from vehkernel_bringup import launch_helpers

    monkeypatch.setattr(launch_helpers, "package_share_dir", lambda: _PKG_ROOT)
    profile = load_profile(_PKG_ROOT / "vehicles" / "wheeltec-4wd-diff.toml")
    merged_path = Path(launch_helpers.build_merged_nav2_params_file(profile))
    try:
        merged_text = merged_path.read_text(encoding="utf-8")
    finally:
        merged_path.unlink(missing_ok=True)

    tokens = list(yaml.scan(merged_text))
    assert not any(isinstance(tok, (yaml.AnchorToken, yaml.AliasToken)) for tok in tokens)

    loaded = yaml.safe_load(merged_text)
    assert isinstance(loaded, dict)
    for costmap_key in ("local_costmap", "global_costmap"):
        cm = loaded[costmap_key][costmap_key]["ros__parameters"]
        assert cm["obstacle_layer"]["front_lidar"]["topic"] == "/front_lidar/scan"
        assert cm["voxel_layer"]["front_camera"]["topic"] == "/front_camera/points"

    shared_dict = {"topic": "/scan", "data_type": "LaserScan"}
    shared_list = [0.1, 0.2]
    alias_payload = {"first": shared_dict, "second": shared_dict, "a": shared_list, "b": shared_list}
    alias_path = Path(launch_helpers.write_temp_yaml(alias_payload))
    try:
        alias_text = alias_path.read_text(encoding="utf-8")
    finally:
        alias_path.unlink(missing_ok=True)

    alias_tokens = list(yaml.scan(alias_text))
    assert not any(isinstance(tok, (yaml.AnchorToken, yaml.AliasToken)) for tok in alias_tokens)
    assert yaml.safe_load(alias_text) == {
        "first": {"topic": "/scan", "data_type": "LaserScan"},
        "second": {"topic": "/scan", "data_type": "LaserScan"},
        "a": [0.1, 0.2],
        "b": [0.1, 0.2],
    }
