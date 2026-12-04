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
    assert {f.stem for f in files} >= {"amcl", "none", "rtabmap", "slam_toolbox"}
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
    assert cam.resolved_params["enable_color"] is True
    assert cam.resolved_params["enable_depth"] is True
    assert cam.resolved_params["enable_ir"] is False
    assert cam.resolved_params["depth_registration"] is True
    assert cam.resolved_params["color_depth_synchronization"] is True
    assert cam.resolved_params["color_width"] == 320
    assert cam.resolved_params["color_height"] == 240
    assert cam.resolved_params["color_fps"] == 30
    assert cam.resolved_params["color_qos"] == "sensor_data"
    assert cam.resolved_params["color_camera_info_qos"] == "sensor_data"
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
        if costmap_key == "local_costmap":
            assert vox["enabled"] is True
            assert vox["observation_sources"] == "front_camera"
            assert vox["front_camera"]["topic"] == "/front_camera/points"
            assert vox["front_camera"]["data_type"] == "PointCloud2"
            assert vox["front_camera"]["obstacle_min_range"] == 0.40
            assert vox["front_camera"]["raytrace_min_range"] == 0.40
            assert vox["front_camera"]["qos_profile"] == "sensor_data"
            assert vox["front_camera"]["reliability"] == "best_effort"
        else:
            assert vox == {"enabled": False}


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
    assert global_cm["voxel_layer"] == {"enabled": False}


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
    assert loaded["controller_server"]["ros__parameters"]["controller_frequency"] == 20.0
    assert (
        loaded["controller_server"]["ros__parameters"]["FollowPath"]["plugin"]
        == "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
    )
    assert "batch_size" not in loaded["controller_server"]["ros__parameters"]["FollowPath"]

    mppi_path = Path(launch_helpers.build_merged_nav2_params_file(profile, controller="mppi"))
    try:
        mppi_loaded = yaml.safe_load(mppi_path.read_text(encoding="utf-8"))
    finally:
        mppi_path.unlink(missing_ok=True)
    assert mppi_loaded["controller_server"]["ros__parameters"]["controller_frequency"] == 10.0
    assert mppi_loaded["controller_server"]["ros__parameters"]["FollowPath"]["plugin"] == (
        "nav2_mppi_controller::MPPIController"
    )
    assert mppi_loaded["controller_server"]["ros__parameters"]["FollowPath"]["CostCritic"]["consider_footprint"] is True
    assert "lookahead_dist" not in mppi_loaded["controller_server"]["ros__parameters"]["FollowPath"]
    assert mppi_loaded["collision_monitor"]["ros__parameters"]["FootprintApproach"]["enabled"] is False
    assert mppi_loaded["collision_monitor"]["ros__parameters"]["scan"]["enabled"] is False
    assert loaded["collision_monitor"]["ros__parameters"]["FootprintApproach"]["enabled"] is False
    assert loaded["collision_monitor"]["ros__parameters"]["scan"]["enabled"] is False

    lqr_path = Path(launch_helpers.build_merged_nav2_params_file(profile, controller="lqr"))
    try:
        lqr_text = lqr_path.read_text(encoding="utf-8")
    finally:
        lqr_path.unlink(missing_ok=True)
    assert not any(isinstance(tok, (yaml.AnchorToken, yaml.AliasToken)) for tok in yaml.scan(lqr_text))
    lqr_loaded = yaml.safe_load(lqr_text)
    lqr_cs = lqr_loaded["controller_server"]["ros__parameters"]
    assert lqr_cs["controller_frequency"] == 20.0
    lqr_fp = lqr_cs["FollowPath"]
    assert lqr_fp["plugin"] == "nav2_rotation_shim_controller::RotationShimController"
    assert lqr_fp["primary_controller"] == "vehkernel_lqr_controller::LqrController"
    assert lqr_fp["vx_max"] == pytest.approx(0.35)
    assert lqr_fp["vx_min"] == pytest.approx(-0.20)
    assert lqr_fp["wz_max"] == pytest.approx(1.0)
    assert lqr_fp["ax_max"] == pytest.approx(0.6)
    assert lqr_fp["ax_min"] == pytest.approx(-0.6)
    assert lqr_fp["az_max"] == pytest.approx(1.2)
    assert lqr_fp["rotate_to_heading_angular_vel"] == pytest.approx(1.0)
    assert lqr_fp["max_angular_accel"] == pytest.approx(1.2)
    assert "lookahead_dist" not in lqr_fp
    assert "desired_linear_vel" not in lqr_fp
    assert "batch_size" not in lqr_fp
    assert "CostCritic" not in lqr_fp
    assert lqr_loaded["local_costmap"]["local_costmap"]["ros__parameters"]["footprint_padding"] == pytest.approx(0.0)
    lqr_cm = lqr_loaded["collision_monitor"]["ros__parameters"]
    assert lqr_cm["polygons"] == ["FootprintStop", "FootprintSlowdown"]
    assert lqr_cm["FootprintStop"]["type"] == "polygon"
    assert lqr_cm["FootprintStop"]["points"] == "[[0.175, 0.36], [0.175, -0.36], [-0.5, -0.36], [-0.5, 0.36]]"
    assert lqr_cm["FootprintStop"]["enabled"] is True
    assert lqr_cm["FootprintSlowdown"]["type"] == "polygon"
    assert lqr_cm["FootprintSlowdown"]["points"] == "[[0.405, 0.42], [0.405, -0.42], [-0.56, -0.42], [-0.56, 0.42]]"
    assert lqr_cm["FootprintSlowdown"]["slowdown_ratio"] == pytest.approx(0.4)
    assert lqr_cm["FootprintSlowdown"]["enabled"] is True
    assert lqr_cm["observation_sources"] == ["front_lidar", "front_camera"]
    assert lqr_cm["front_lidar"] == {"type": "scan", "topic": "/front_lidar/scan", "enabled": True}
    assert lqr_cm["front_camera"] == {
        "type": "pointcloud",
        "topic": "/front_camera/points",
        "min_height": -0.143,
        "max_height": 0.657,
        "enabled": True,
    }

    sitl_profile = load_profile(_PKG_ROOT / "vehicles" / "sitl.toml")
    sitl_lqr_path = Path(launch_helpers.build_merged_nav2_params_file(sitl_profile, controller="lqr"))
    try:
        sitl_lqr_text = sitl_lqr_path.read_text(encoding="utf-8")
    finally:
        sitl_lqr_path.unlink(missing_ok=True)
    assert not any(isinstance(tok, (yaml.AnchorToken, yaml.AliasToken)) for tok in yaml.scan(sitl_lqr_text))
    sitl_lqr_loaded = yaml.safe_load(sitl_lqr_text)
    sitl_cm = sitl_lqr_loaded["collision_monitor"]["ros__parameters"]
    assert sitl_cm["polygons"] == ["FootprintStop", "FootprintSlowdown"]
    assert sitl_cm["FootprintStop"]["type"] == "circle"
    assert sitl_cm["FootprintStop"]["radius"] == pytest.approx(0.20)
    assert "points" not in sitl_cm["FootprintStop"]
    assert sitl_cm["FootprintSlowdown"]["type"] == "circle"
    assert sitl_cm["FootprintSlowdown"]["radius"] == pytest.approx(0.38)
    assert "points" not in sitl_cm["FootprintSlowdown"]
    assert sitl_cm["observation_sources"] == ["scan"]
    assert sitl_cm["scan"]["enabled"] is False

    for costmap_key in ("local_costmap", "global_costmap"):
        cm = loaded[costmap_key][costmap_key]["ros__parameters"]
        assert cm["obstacle_layer"]["front_lidar"]["topic"] == "/front_lidar/scan"
        if costmap_key == "local_costmap":
            assert cm["voxel_layer"]["front_camera"]["topic"] == "/front_camera/points"
        else:
            assert cm["voxel_layer"]["enabled"] is False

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


def test_rtabmap_descriptor_and_params_yaml() -> None:
    yaml = pytest.importorskip("yaml")
    desc = load_localization_descriptor(_PKG_ROOT / "localization" / "rtabmap.toml")
    assert desc.backend == "rtabmap"
    assert desc.modes == ("mapping", "localization")
    assert desc.default_mode == "mapping"
    assert desc.requires_map == ("localization",)
    assert desc.package == "rtabmap_slam"
    assert desc.python_launch == "rtabmap"
    assert desc.params_file == "rtabmap.yaml"

    by_class = {rule.sensor_class: rule for rule in desc.required_sensors}
    assert by_class["lidar_2d"].role == "slam"
    assert by_class["lidar_2d"].min_count == 1
    assert by_class["lidar_2d"].max_count == 1
    assert by_class["depth_camera"].role == "obstacle"
    assert by_class["depth_camera"].min_count == 0
    assert by_class["depth_camera"].max_count == 1

    params_path = _PKG_ROOT / "localization" / "rtabmap.yaml"
    assert params_path.is_file()
    data = yaml.safe_load(params_path.read_text(encoding="utf-8"))

    icp = data["icp_odometry"]["ros__parameters"]
    assert icp["frame_id"] == "base_link"
    assert icp["odom_frame_id"] == "icp_odom"
    assert icp["guess_frame_id"] == "odom"
    assert icp["guess_min_translation"] == 0.005
    assert icp["guess_min_rotation"] == 0.005
    assert icp["publish_tf"] is False
    assert icp["publish_null_when_lost"] is False
    assert icp["deskewing"] is True
    assert icp["deskewing_slerp"] is True
    assert icp["scan_range_min"] == 0.25
    assert icp["scan_voxel_size"] == 0.05
    assert icp["scan_normal_k"] == 10
    assert icp["Odom/Strategy"] == "0"
    assert icp["Odom/ResetCountdown"] == "5"
    assert icp["Odom/ScanKeyFrameThr"] == "0.60"
    assert icp["OdomF2M/ScanMaxSize"] == "3000"
    assert icp["Reg/Strategy"] == "1"
    assert icp["Reg/Force3DoF"] == "true"
    assert icp["Icp/PointToPlane"] == "true"
    assert icp["Icp/PointToPlaneK"] == "10"
    assert icp["Icp/PointToPlaneMinComplexity"] == "0.02"
    assert icp["Icp/MaxCorrespondenceDistance"] == "0.20"
    assert icp["Icp/CorrespondenceRatio"] == "0.30"
    assert icp["Icp/OutlierRatio"] == "0.85"
    assert icp["Icp/Iterations"] == "30"
    assert icp["Icp/MaxTranslation"] == "0.4"
    assert not any(
        k.startswith(("RGBD/", "Grid/", "Mem/", "Optimizer/", "Kp/", "Vis/"))
        for k in icp
    )

    rt = data["rtabmap"]["ros__parameters"]
    assert rt["Reg/Force3DoF"] == "true"
    assert rt["Optimizer/Strategy"] == "1"
    assert rt["Optimizer/Robust"] == "true"
    assert rt["Optimizer/GravitySigma"] == "0"
    assert rt["RGBD/NeighborLinkRefining"] == "false"
    assert rt["RGBD/ProximityBySpace"] == "true"
    assert rt["RGBD/ProximityAngle"] == "180"
    assert rt["RGBD/ProximityMaxGraphDepth"] == "0"
    assert rt["RGBD/ProximityPathMaxNeighbors"] == "10"
    assert rt["RGBD/ProximityMergedScanCovFactor"] == "100.0"
    assert rt["RGBD/OptimizeMaxError"] == "0"
    assert rt["Rtabmap/DetectionRate"] == "2.0"
    assert rt["Icp/RangeMin"] == "0.25"
    assert rt["Icp/MaxTranslation"] == "0.4"
    assert rt["Icp/CorrespondenceRatio"] == "0.40"
    assert rt["Icp/OutlierRatio"] == "0.70"
    assert rt["Icp/Iterations"] == "30"
    assert rt["Icp/PointToPlane"] == "true"
    assert rt["Mem/NotLinkedNodesKept"] == "false"
    assert rt["Grid/CellSize"] == "0.05"
    assert rt["Grid/3D"] == "false"
    assert rt["Grid/RangeMin"] == "0.25"
    assert rt["Grid/RangeMax"] == "8.0"
    assert rt["Grid/NormalsSegmentation"] == "false"
    assert rt["Grid/NoiseFilteringRadius"] == "0.10"
    assert rt["Grid/NoiseFilteringMinNeighbors"] == "5"
    assert rt["Grid/MaxObstacleHeight"] == "1.5"
    assert rt["publish_tf"] is True
    assert rt["odom_frame_id"] == ""
    assert rt["subscribe_odom"] is True
    assert rt["odom_sensor_sync"] is True
    assert rt["qos_odom"] == 2
    assert rt["qos_image"] == 2
    assert "qos_rgbd" not in rt
    assert rt["map_frame_id"] == "map"
    assert rt["frame_id"] == "base_link"
    assert rt["subscribe_depth"] is False
    assert rt["subscribe_rgb"] is False
    assert rt["subscribe_rgbd"] is True
    assert rt["subscribe_scan"] is True
    assert rt["subscribe_scan_cloud"] is False
    assert rt["Grid/Sensor"] == "2"
    assert rt["Reg/Strategy"] == "1"
    assert rt["Kp/MaxFeatures"] == "400"
    assert rt["Vis/MaxDepth"] == "2.2"

    assert "point_cloud_xyz" not in data
    assert "point_cloud_aggregator" not in data
    assert "depth_range_filter" in data
    assert data["depth_range_filter"]["ros__parameters"]["max_depth"] == 2.2
    assert "rgbd_sync" in data

    tf_bc = data["icp_odom_tf_broadcaster"]["ros__parameters"]
    assert tf_bc["use_sim_time"] is False
    assert tf_bc["odom_frame_id"] == "icp_odom"
    assert tf_bc["child_frame_id"] == "odom"
    assert tf_bc["base_frame_id"] == "base_link"
    assert tf_bc["publish_rate_hz"] == 20.0
    assert tf_bc["tf_tolerance"] == 0.05
    assert tf_bc["wait_for_transform"] == 0.05
    assert tf_bc["max_lookup_skew_sec"] == 0.025


def test_rtabmap_launch_override_with_wheeltec_profile(monkeypatch: pytest.MonkeyPatch) -> None:
    pytest.importorskip("ament_index_python")
    from vehkernel_bringup import launch_helpers

    monkeypatch.setattr(launch_helpers, "package_share_dir", lambda: _PKG_ROOT)
    mapping = launch_helpers.load_vehicle_profile(
        "wheeltec-4wd-diff",
        localization_override="rtabmap",
        mode_override="mapping",
    )
    assert mapping.localization.backend == "rtabmap"
    assert mapping.localization.mode == "mapping"

    loc = launch_helpers.load_vehicle_profile(
        "wheeltec-4wd-diff",
        localization_override="rtabmap",
        mode_override="localization",
        map_override="lab_floor",
    )
    assert loc.localization.backend == "rtabmap"
    assert loc.localization.mode == "localization"
    assert loc.localization.map == "lab_floor"

    with pytest.raises(ValueError, match="requires a non-empty map"):
        launch_helpers.load_vehicle_profile(
            "wheeltec-4wd-diff",
            localization_override="rtabmap",
            mode_override="localization",
            map_override="",
        )


def test_rtabmap_launch_3dof_rgbd_and_lidar_only(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    import importlib.util

    yaml = pytest.importorskip("yaml")
    pytest.importorskip("launch")
    pytest.importorskip("launch_ros")
    pytest.importorskip("ament_index_python")
    from launch.actions import DeclareLaunchArgument
    from vehkernel_bringup import launch_helpers

    monkeypatch.setattr(launch_helpers, "package_share_dir", lambda: _PKG_ROOT)
    spec = importlib.util.spec_from_file_location(
        "localization_launch_mod",
        _PKG_ROOT / "launch" / "localization.launch.py",
    )
    assert spec is not None and spec.loader is not None
    launch_mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch_mod)
    monkeypatch.setattr(launch_mod, "package_share_dir", lambda: _PKG_ROOT)

    loc_ld = launch_mod.generate_launch_description()
    loc_declared = {
        entity.name: entity.default_value[0].text
        for entity in loc_ld.entities
        if isinstance(entity, DeclareLaunchArgument)
    }
    assert "rtabmap_6dof" not in loc_declared

    class _MockContext:
        def __init__(self, args: dict[str, str]) -> None:
            self.launch_configurations = args

        def perform_substitution(self, sub: Any) -> str:
            return sub.perform(self)

    def _remaps(node: Any) -> dict[str, str]:
        return {src[0].text: dst[0].text for src, dst in node._Node__remappings}

    for sim_time, elev_mon in ((False, False), (True, True)):
        ctx = _MockContext({
            "vehicle": "wheeltec-4wd-diff",
            "localization": "rtabmap",
            "mode": "mapping",
            "map": "",
            "use_sim_time": "true" if sim_time else "false",
            "elevator_monitor": "true" if elev_mon else "false",
            "elevator_monitor_dry_run": "true",
            "params_file": "",
        })
        actions = launch_mod._launch_setup(ctx)
        names = [a._Node__node_name for a in actions]
        by_name = {a._Node__node_name: a for a in actions}
        expected_nodes = {
            "depth_range_filter",
            "rgbd_sync",
            "icp_odometry",
            "icp_odom_tf_broadcaster",
            "rtabmap",
        }
        if elev_mon:
            expected_nodes.add("elevator_monitor")
        assert set(by_name) == expected_nodes
        assert names.index("icp_odom_tf_broadcaster") == names.index("icp_odometry") + 1

        drf_remaps = _remaps(by_name["depth_range_filter"])
        assert drf_remaps["depth/image_raw"] == "/front_camera/depth/image_raw"
        assert drf_remaps["depth/image_filtered"] == "/rtabmap/depth_filtered"

        sync_remaps = _remaps(by_name["rgbd_sync"])
        assert sync_remaps["rgb/image"] == "/front_camera/color/image_raw"
        assert sync_remaps["depth/image"] == "/rtabmap/depth_filtered"
        assert sync_remaps["rgb/camera_info"] == "/front_camera/color/camera_info"
        assert sync_remaps["rgbd_image"] == "/rtabmap/rgbd_image"

        icp_remaps = _remaps(by_name["icp_odometry"])
        assert icp_remaps["odom"] == "/rtabmap/icp_odom"
        assert icp_remaps["imu"] == "/imu/data"
        assert icp_remaps["scan"] == "/front_lidar/scan"

        tf_bc_node = by_name["icp_odom_tf_broadcaster"]
        assert tf_bc_node._Node__package == "vehkernel_bringup"
        assert tf_bc_node._Node__node_executable == "icp_odom_tf_broadcaster"
        assert _remaps(tf_bc_node)["odom"] == "/rtabmap/icp_odom"

        rt_node = by_name["rtabmap"]
        rt_remaps = _remaps(rt_node)
        assert rt_remaps["odom"] == "/rtabmap/icp_odom"
        assert rt_remaps["scan"] == "/front_lidar/scan"
        assert rt_remaps["rgbd_image"] == "/rtabmap/rgbd_image"

        param_entry = rt_node._Node__parameters[0].param_file
        params_file = Path(param_entry[0].text if isinstance(param_entry, list) else param_entry)
        try:
            merged = yaml.safe_load(params_file.read_text(encoding="utf-8"))
        finally:
            params_file.unlink(missing_ok=True)
        assert merged["icp_odometry"]["ros__parameters"]["publish_tf"] is False
        assert merged["icp_odometry"]["ros__parameters"]["Reg/Force3DoF"] == "true"
        assert merged["icp_odometry"]["ros__parameters"]["Icp/PointToPlane"] == "true"
        assert merged["icp_odometry"]["ros__parameters"]["deskewing"] is True
        assert merged["icp_odometry"]["ros__parameters"]["use_sim_time"] is sim_time
        assert merged["depth_range_filter"]["ros__parameters"]["use_sim_time"] is sim_time
        assert merged["rgbd_sync"]["ros__parameters"]["use_sim_time"] is sim_time
        tf_bc_params = merged["icp_odom_tf_broadcaster"]["ros__parameters"]
        assert tf_bc_params["publish_rate_hz"] == 20.0
        assert tf_bc_params["tf_tolerance"] == 0.05
        assert tf_bc_params["use_sim_time"] is sim_time
        rt_params = merged["rtabmap"]["ros__parameters"]
        assert rt_params["Optimizer/GravitySigma"] == "0"
        assert rt_params["Reg/Force3DoF"] == "true"
        assert rt_params["RGBD/ForceOdom3DoF"] == "true"
        assert rt_params["Icp/PointToPlane"] == "true"
        assert rt_params["RGBD/NeighborLinkRefining"] == "false"
        assert rt_params["subscribe_scan"] is True
        assert rt_params["subscribe_rgbd"] is True
        assert rt_params["subscribe_scan_cloud"] is False
        assert rt_params["Grid/Sensor"] == "2"
        assert rt_params["Reg/Strategy"] == "1"
        assert rt_params["Kp/MaxFeatures"] == "400"
        assert rt_params["Grid/MaxGroundHeight"] == "-0.103"
        assert rt_params["odom_frame_id"] == ""
        assert rt_params["subscribe_odom"] is True

    # LiDAR-only fallback (no depth_camera in profile)
    lidar_only_profile = tmp_path / "lidar_only.toml"
    lidar_only_profile.write_text(
        """
name = "lidar-only"

[footprint]
radius = 0.2
base_height = 0.05

[limits]
max_vel_x = 0.5
min_vel_x = -0.2
max_vel_theta = 1.5
acc_lim_x = 1.0
decel_lim_x = -1.0
acc_lim_theta = 2.0
decel_lim_theta = -2.0

[localization]
backend = "rtabmap"
mode = "mapping"
map = ""

[[sensor]]
name = "front_lidar"
model = "lslidar-n10p"
roles = ["slam", "obstacle"]
pose = { xyz = [0.1, 0.0, 0.1], rpy_deg = [0.0, 0.0, 0.0] }
interface = { kind = "serial", device = "/dev/vk-front_lidar", baud = 460800 }
""",
        encoding="utf-8",
    )
    ctx_lidar = _MockContext({
        "vehicle": str(lidar_only_profile),
        "localization": "rtabmap",
        "mode": "mapping",
        "map": "",
        "use_sim_time": "false",
        "elevator_monitor": "false",
        "elevator_monitor_dry_run": "true",
        "params_file": "",
    })
    actions_lidar = launch_mod._launch_setup(ctx_lidar)
    by_name_lidar = {a._Node__node_name: a for a in actions_lidar}
    assert set(by_name_lidar) == {"icp_odometry", "icp_odom_tf_broadcaster", "rtabmap"}
    rt_lidar_remaps = _remaps(by_name_lidar["rtabmap"])
    assert set(rt_lidar_remaps) == {"imu", "odom", "scan"}
    param_entry = by_name_lidar["rtabmap"]._Node__parameters[0].param_file
    params_file = Path(param_entry[0].text if isinstance(param_entry, list) else param_entry)
    try:
        merged_lidar = yaml.safe_load(params_file.read_text(encoding="utf-8"))
    finally:
        params_file.unlink(missing_ok=True)
    rt_lidar = merged_lidar["rtabmap"]["ros__parameters"]
    assert rt_lidar["subscribe_scan"] is True
    assert rt_lidar["subscribe_rgbd"] is False
    assert rt_lidar["subscribe_scan_cloud"] is False
    assert rt_lidar["Grid/Sensor"] == "0"
    assert rt_lidar["Reg/Strategy"] == "1"
    assert rt_lidar["Kp/MaxFeatures"] == "-1"

    # Localization mode uses local multi-neighbor merged scan matching with wider capture basins.
    fake_db = tmp_path / "office.db"
    fake_db.write_bytes(b"")
    ctx_loc = _MockContext({
        "vehicle": "wheeltec-4wd-diff",
        "localization": "rtabmap",
        "mode": "localization",
        "map": str(fake_db),
        "use_sim_time": "false",
        "elevator_monitor": "false",
        "elevator_monitor_dry_run": "true",
        "params_file": "",
    })
    actions_loc = launch_mod._launch_setup(ctx_loc)
    by_name_loc = {a._Node__node_name: a for a in actions_loc}
    loc_param_entry = by_name_loc["rtabmap"]._Node__parameters[0].param_file
    loc_params_file = Path(loc_param_entry[0].text if isinstance(loc_param_entry, list) else loc_param_entry)
    try:
        merged_loc = yaml.safe_load(loc_params_file.read_text(encoding="utf-8"))
    finally:
        loc_params_file.unlink(missing_ok=True)
    rt_loc = merged_loc["rtabmap"]["ros__parameters"]
    assert rt_loc["Mem/IncrementalMemory"] == "false"
    assert rt_loc["Mem/InitWMWithAllNodes"] == "true"
    assert rt_loc["RGBD/ProximityGlobalScanMap"] == "false"
    assert rt_loc["RGBD/ProximityMergedScanCovFactor"] == "10.0"
    assert rt_loc["RGBD/MaxOdomCacheSize"] == "0"
    assert rt_loc["Optimizer/Robust"] == "false"
    assert rt_loc["RGBD/LinearUpdate"] == "0.1"
    assert rt_loc["RGBD/AngularUpdate"] == "0.1"
    assert rt_loc["Icp/PointToPlane"] == "false"
    assert rt_loc["Icp/MaxCorrespondenceDistance"] == "0.50"
    assert rt_loc["Icp/MaxTranslation"] == "1.5"
    assert rt_loc["Icp/CorrespondenceRatio"] == "0.20"
    assert rt_loc["Icp/OutlierRatio"] == "0.90"
    assert rt_loc["Icp/Iterations"] == "30"
    assert merged_loc["icp_odometry"]["ros__parameters"]["Icp/PointToPlane"] == "true"


def test_nav2_base_transform_tolerances() -> None:
    yaml = pytest.importorskip("yaml")
    params_path = _PKG_ROOT / "params" / "nav2_base.yaml"
    data = yaml.safe_load(params_path.read_text(encoding="utf-8"))
    assert "FollowPath" not in data["controller_server"]["ros__parameters"]

    rpp_data = yaml.safe_load((_PKG_ROOT / "params" / "controllers" / "rpp.yaml").read_text(encoding="utf-8"))
    rpp_cs = rpp_data["controller_server"]["ros__parameters"]
    assert rpp_cs["controller_frequency"] == 20.0
    rpp_follow = rpp_cs["FollowPath"]
    assert rpp_follow["plugin"] == "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
    assert rpp_follow["transform_tolerance"] == 0.25
    assert rpp_follow["allow_reversing"] is True
    assert rpp_follow["use_rotate_to_heading"] is False
    assert rpp_follow["use_velocity_scaled_lookahead_dist"] is True
    assert rpp_follow["max_allowed_time_to_collision_up_to_carrot"] == 0.50

    mppi_data = yaml.safe_load((_PKG_ROOT / "params" / "controllers" / "mppi.yaml").read_text(encoding="utf-8"))
    mppi_cs = mppi_data["controller_server"]["ros__parameters"]
    assert mppi_cs["controller_frequency"] == 10.0
    mppi_follow = mppi_cs["FollowPath"]
    assert mppi_follow["plugin"] == "nav2_mppi_controller::MPPIController"
    assert mppi_follow["transform_tolerance"] == 0.25
    assert mppi_follow["motion_model"] == "DiffDrive"
    assert mppi_follow["model_dt"] == 0.1
    assert mppi_follow["time_steps"] == 25
    assert mppi_follow["batch_size"] == 600
    assert mppi_follow["vx_std"] == 0.20
    assert mppi_follow["visualize"] is False
    assert mppi_follow["PreferForwardCritic"]["cost_weight"] == 1.0
    assert mppi_follow["PathAlignCritic"]["offset_from_furthest"] == 4
    assert mppi_follow["PathAlignCritic"]["use_path_orientations"] is True
    assert mppi_follow["PathAngleCritic"]["mode"] == 2
    assert "CostCritic" in mppi_follow["critics"]

    lqr_data = yaml.safe_load((_PKG_ROOT / "params" / "controllers" / "lqr.yaml").read_text(encoding="utf-8"))
    lqr_cs = lqr_data["controller_server"]["ros__parameters"]
    assert lqr_cs["controller_frequency"] == 20.0
    assert lqr_cs["failure_tolerance"] == 0.3
    lqr_follow = lqr_cs["FollowPath"]
    assert lqr_follow["plugin"] == "nav2_rotation_shim_controller::RotationShimController"
    assert lqr_follow["primary_controller"] == "vehkernel_lqr_controller::LqrController"
    assert lqr_follow["angular_dist_threshold"] == 0.45
    assert lqr_follow["forward_sampling_distance"] == 0.40
    assert lqr_follow["rotate_to_heading_angular_vel"] == 1.0
    assert lqr_follow["max_angular_accel"] == 1.2
    assert lqr_follow["simulate_ahead_time"] == 0.8
    assert lqr_follow["rotate_to_goal_heading"] is False
    assert lqr_follow["closed_loop"] is True
    assert lqr_follow["q_lateral"] == 12.0
    assert lqr_follow["q_heading"] == 4.0
    assert lqr_follow["r_angular"] == 1.0
    assert lqr_follow["v_min_lqr"] == 0.08
    assert lqr_follow["min_approach_linear_velocity"] == 0.05
    assert lqr_follow["max_lateral_accel"] == 0.4
    assert lqr_follow["min_turning_radius"] == 0.30
    assert lqr_follow["cusp_tolerance"] == 0.08
    assert lqr_follow["slowdown_heading_error"] == 0.35
    assert lqr_follow["slowdown_lateral_error"] == 0.20
    assert lqr_follow["goal_heading_kp"] == 1.5
    assert lqr_follow["gain_table_bins"] == 32
    assert lqr_follow["curvature_window"] == 3
    assert lqr_follow["transform_tolerance"] == 0.25
    assert lqr_follow["publish_debug"] is True
    lqr_cm = lqr_data["collision_monitor"]["ros__parameters"]
    assert lqr_cm["polygons"] == ["FootprintStop", "FootprintSlowdown"]
    assert lqr_cm["FootprintStop"]["action_type"] == "stop"
    assert lqr_cm["FootprintStop"]["enabled"] is True
    assert lqr_cm["FootprintSlowdown"]["action_type"] == "slowdown"
    assert lqr_cm["FootprintSlowdown"]["slowdown_ratio"] == 0.4
    assert lqr_cm["FootprintSlowdown"]["enabled"] is True

    bt_root = ET.fromstring((_PKG_ROOT / "params" / "navigate_to_pose.xml").read_text(encoding="utf-8"))
    dist_ctrl = bt_root.find(".//DistanceController")
    assert dist_ctrl is not None and dist_ctrl.attrib["distance"] == "2.0"
    assert dist_ctrl.find("./ComputePathToPose") is not None
    assert bt_root.find(".//IsPathValid") is None
    assert bt_root.find(".//ClearEntireCostmap[@name='ClearGlobalCostmap-Context']") is None
    nav_recovery = bt_root.find(".//RecoveryNode[@name='NavigateRecovery']")
    assert nav_recovery is not None
    assert nav_recovery.find("./ReactiveFallback[@name='RecoveryFallback']") is not None

    planner = data["planner_server"]["ros__parameters"]["GridBased"]
    assert planner["plugin"] == "nav2_smac_planner::SmacPlannerHybrid"
    assert planner["motion_model_for_search"] == "REEDS_SHEPP"
    assert planner["minimum_turning_radius"] == 0.30
    assert planner["cost_penalty"] == 5.0
    assert planner["use_quadratic_cost_penalty"] is True
    assert planner["smoother"]["w_smooth"] == 0.15
    assert planner["smoother"]["w_data"] == 0.5
    assert planner["cache_obstacle_heuristic"] is True

    behaviors = data["behavior_server"]["ros__parameters"]
    assert behaviors["transform_tolerance"] == 0.25
    escape = behaviors["escape_obstacle"]
    assert escape["max_grace_dist"] == 0.20
    assert escape["max_arc_dist"] == 0.40
    assert escape["arc_angular_speed"] == 0.30


def test_foxglove_bridge_params_and_layout() -> None:
    import json

    yaml = pytest.importorskip("yaml")
    params_path = _PKG_ROOT / "params" / "foxglove_bridge.yaml"
    assert params_path.is_file()
    data = yaml.safe_load(params_path.read_text(encoding="utf-8"))
    fg = data["foxglove_bridge"]["ros__parameters"]
    assert fg["use_sim_time"] is False
    assert fg["port"] == 8765
    assert fg["address"] == "0.0.0.0"
    assert fg["send_buffer_limit"] == 10000000
    assert fg["num_threads"] == 2
    assert fg["min_qos_depth"] == 1
    assert fg["max_qos_depth"] == 10
    assert fg["ignore_unresponsive_param_nodes"] is True
    assert fg["remote_access"] is False
    assert fg["sysinfo"] is False
    assert "use_compression" not in fg
    assert set(fg["capabilities"]) == {
        "clientPublish",
        "parameters",
        "parametersSubscribe",
        "services",
        "connectionGraph",
        "assets",
    }

    layout_path = _PKG_ROOT / "foxglove" / "navigation.json"
    assert layout_path.is_file()
    layout = json.loads(layout_path.read_text(encoding="utf-8"))
    assert isinstance(layout["playbackConfig"]["speed"], (int, float))
    assert layout["layout"]["first"] == "3D!vehkernel_3d"
    assert layout["layout"]["splitPercentage"] == 75
    panel_3d = layout["configById"]["3D!vehkernel_3d"]
    assert panel_3d["followTf"] == "base_link"
    assert panel_3d["scene"]["transforms"]["showLabel"] is False
    assert panel_3d["scene"]["transforms"]["lineWidth"] == 0
    assert panel_3d["layers"]["vehkernel-grid"]["layerId"] == "foxglove.Grid"
    assert panel_3d["topics"]["/map"]["visible"] is True
    assert panel_3d["topics"]["/local_costmap/published_footprint"]["visible"] is True
    assert panel_3d["topics"]["/local_costmap/published_footprint"]["color"] == "#ffc34bff"
    assert panel_3d["topics"]["/cloud_map"]["visible"] is False
    assert panel_3d["publish"]["poseTopic"] == "/goal_pose"
    assert panel_3d["publish"]["poseEstimateTopic"] == "/initialpose"
    assert layout["configById"]["RawMessages!vehkernel_status"]["topicPath"] == "/vehkernel/vehicle_status"
    assert layout["configById"]["CallService!vehkernel_mode"]["serviceName"] == "/vehkernel/set_mode"
    assert layout["configById"]["CallService!vehkernel_arm"]["serviceName"] == "/vehkernel/arm"


def test_foxglove_launch_and_navigation_args(monkeypatch: pytest.MonkeyPatch) -> None:
    import importlib.util

    yaml = pytest.importorskip("yaml")
    pytest.importorskip("launch")
    pytest.importorskip("launch_ros")
    pytest.importorskip("ament_index_python")
    from launch.actions import DeclareLaunchArgument
    from vehkernel_bringup import launch_helpers

    monkeypatch.setattr(launch_helpers, "package_share_dir", lambda: _PKG_ROOT)

    fg_spec = importlib.util.spec_from_file_location(
        "foxglove_launch_mod",
        _PKG_ROOT / "launch" / "foxglove.launch.py",
    )
    assert fg_spec is not None and fg_spec.loader is not None
    fg_mod = importlib.util.module_from_spec(fg_spec)
    fg_spec.loader.exec_module(fg_mod)

    class _MockContext:
        def __init__(self, args: dict[str, str]) -> None:
            self.launch_configurations = args

        def perform_substitution(self, sub: Any) -> str:
            return sub.perform(self)

    ctx = _MockContext({
        "port": "9090",
        "address": "127.0.0.1",
        "use_sim_time": "true",
        "params_file": "",
    })
    nodes = fg_mod._launch_setup(ctx)
    assert len(nodes) == 1
    fg_node = nodes[0]
    assert fg_node._Node__package == "foxglove_bridge"
    assert fg_node._Node__node_executable == "foxglove_bridge"
    assert fg_node._Node__node_name == "foxglove_bridge"
    param_entry = fg_node._Node__parameters[0].param_file
    params_file = Path(param_entry[0].text if isinstance(param_entry, list) else param_entry)
    try:
        merged = yaml.safe_load(params_file.read_text(encoding="utf-8"))
    finally:
        params_file.unlink(missing_ok=True)
    fg_params = merged["foxglove_bridge"]["ros__parameters"]
    assert fg_params["port"] == 9090
    assert fg_params["address"] == "127.0.0.1"
    assert fg_params["use_sim_time"] is True

    nav_spec = importlib.util.spec_from_file_location(
        "navigation_launch_mod",
        _PKG_ROOT / "launch" / "navigation.launch.py",
    )
    assert nav_spec is not None and nav_spec.loader is not None
    nav_mod = importlib.util.module_from_spec(nav_spec)
    nav_spec.loader.exec_module(nav_mod)
    monkeypatch.setattr(nav_mod, "package_share_dir", lambda: _PKG_ROOT)
    monkeypatch.setattr(nav_mod, "get_package_share_directory", lambda pkg: str(_BRIDGE_ROOT / pkg))
    nav_ld = nav_mod.generate_launch_description()
    declared = {
        entity.name: entity.default_value[0].text
        for entity in nav_ld.entities
        if isinstance(entity, DeclareLaunchArgument)
    }
    declared_desc = {
        entity.name: entity.description
        for entity in nav_ld.entities
        if isinstance(entity, DeclareLaunchArgument)
    }
    assert declared["controller"] == "rpp"
    assert "lqr" in declared_desc["controller"]
    assert declared["foxglove"] == "false"
    assert declared["foxglove_port"] == "8765"
    assert declared["elevator_monitor"] == "false"
    assert declared["elevator_monitor_dry_run"] == "true"
    assert declared["localization_params_file"] == ""
    assert "rtabmap_6dof" not in declared

    from launch.actions import GroupAction

    scoped_groups = [
        entity for entity in nav_ld.entities if isinstance(entity, GroupAction) and entity._GroupAction__scoped
    ]
    assert len(scoped_groups) >= 2, "localization and foxglove includes must be scoped so params_file does not leak"


def test_slam_toolbox_launch_selects_localization_launch_for_localization_mode(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    import importlib.util

    yaml = pytest.importorskip("yaml")
    pytest.importorskip("launch")
    pytest.importorskip("launch_ros")
    pytest.importorskip("ament_index_python")
    from vehkernel_bringup import launch_helpers

    fake_map = tmp_path / "map.yaml"
    fake_map.write_text("image: map.pgm\nresolution: 0.05\n", encoding="utf-8")
    (tmp_path / "map.posegraph").write_text("", encoding="utf-8")
    (tmp_path / "map.data").write_text("", encoding="utf-8")
    fake_slam_share = tmp_path / "slam_toolbox"
    (fake_slam_share / "launch").mkdir(parents=True)
    for name in ("online_async_launch.py", "localization_launch.py"):
        (fake_slam_share / "launch" / name).write_text("", encoding="utf-8")

    monkeypatch.setattr(launch_helpers, "package_share_dir", lambda: _PKG_ROOT)
    spec = importlib.util.spec_from_file_location(
        "localization_launch_slam_mod",
        _PKG_ROOT / "launch" / "localization.launch.py",
    )
    assert spec is not None and spec.loader is not None
    launch_mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch_mod)
    monkeypatch.setattr(launch_mod, "package_share_dir", lambda: _PKG_ROOT)
    monkeypatch.setattr(launch_mod, "get_package_share_directory", lambda _pkg: str(fake_slam_share))

    class _MockContext:
        def __init__(self, args: dict[str, str]) -> None:
            self.launch_configurations = args

        def perform_substitution(self, sub: Any) -> str:
            return sub.perform(self)

    for mode, expected_launch in (
        ("mapping", "online_async_launch.py"),
        ("localization", "localization_launch.py"),
    ):
        ctx = _MockContext({
            "vehicle": "wheeltec-4wd-diff",
            "localization": "slam_toolbox",
            "mode": mode,
            "map": str(fake_map) if mode == "localization" else "",
            "use_sim_time": "false",
            "elevator_monitor": "false",
            "elevator_monitor_dry_run": "true",
            "params_file": "",
        })
        actions = launch_mod._launch_setup(ctx)
        assert len(actions) == 1
        inc = actions[0]
        raw_loc = inc.launch_description_source._LaunchDescriptionSource__location
        loc_str = "".join(sub.perform(ctx) for sub in raw_loc)
        assert Path(loc_str).name == expected_launch

        arg_map = {
            (k if isinstance(k, str) else k[0].text): (v if isinstance(v, str) else v[0].text)
            for k, v in inc.launch_arguments
        }
        params_path = Path(arg_map["slam_params_file"])
        try:
            merged = yaml.safe_load(params_path.read_text(encoding="utf-8"))
        finally:
            params_path.unlink(missing_ok=True)
        slam_params = merged["slam_toolbox"]["ros__parameters"]
        assert slam_params["mode"] == mode
        if mode == "localization":
            assert slam_params["map_file_name"] == str(fake_map.with_suffix(""))
            assert slam_params["map_start_at_dock"] is True
            assert slam_params["scan_buffer_size"] == 3
            assert slam_params["loop_match_minimum_chain_size"] == 3
        else:
            assert slam_params["scan_buffer_size"] == 15
            assert slam_params["loop_match_minimum_chain_size"] == 10


def test_localization_launch_fail_fast_and_params_file_overrides(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    import importlib.util

    yaml = pytest.importorskip("yaml")
    pytest.importorskip("launch")
    pytest.importorskip("launch_ros")
    pytest.importorskip("ament_index_python")
    from vehkernel_bringup import launch_helpers

    monkeypatch.setattr(launch_helpers, "package_share_dir", lambda: _PKG_ROOT)
    spec = importlib.util.spec_from_file_location(
        "localization_launch_ff_mod",
        _PKG_ROOT / "launch" / "localization.launch.py",
    )
    assert spec is not None and spec.loader is not None
    launch_mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch_mod)
    monkeypatch.setattr(launch_mod, "package_share_dir", lambda: _PKG_ROOT)

    fake_slam_share = tmp_path / "slam_toolbox"
    (fake_slam_share / "launch").mkdir(parents=True)
    for name in ("online_async_launch.py", "localization_launch.py"):
        (fake_slam_share / "launch" / name).write_text("", encoding="utf-8")
    monkeypatch.setattr(launch_mod, "get_package_share_directory", lambda _pkg: str(fake_slam_share))

    class _MockContext:
        def __init__(self, args: dict[str, str]) -> None:
            self.launch_configurations = args

        def perform_substitution(self, sub: Any) -> str:
            return sub.perform(self)

    # 1. Fail-fast: missing AMCL map.yaml
    with pytest.raises(FileNotFoundError):
        launch_mod._launch_setup(_MockContext({
            "vehicle": "wheeltec-4wd-diff",
            "localization": "amcl",
            "mode": "localization",
            "map": str(tmp_path / "missing_amcl.yaml"),
            "use_sim_time": "false",
            "elevator_monitor": "false",
            "elevator_monitor_dry_run": "true",
            "params_file": "",
        }))

    # 2. Fail-fast: missing slam_toolbox .posegraph / .data
    slam_yaml = tmp_path / "missing_slam.yaml"
    slam_yaml.write_text("image: m.pgm\n", encoding="utf-8")
    with pytest.raises(FileNotFoundError):
        launch_mod._launch_setup(_MockContext({
            "vehicle": "wheeltec-4wd-diff",
            "localization": "slam_toolbox",
            "mode": "localization",
            "map": str(slam_yaml),
            "use_sim_time": "false",
            "elevator_monitor": "false",
            "elevator_monitor_dry_run": "true",
            "params_file": "",
        }))

    # 3. Fail-fast: missing rtabmap .db (must NOT create parent dir)
    missing_db_dir = tmp_path / "uncreated_rtabmap_dir"
    with pytest.raises(FileNotFoundError):
        launch_mod._launch_setup(_MockContext({
            "vehicle": "wheeltec-4wd-diff",
            "localization": "rtabmap",
            "mode": "localization",
            "map": str(missing_db_dir / "rtabmap.db"),
            "use_sim_time": "false",
            "elevator_monitor": "false",
            "elevator_monitor_dry_run": "true",
            "params_file": "",
        }))
    assert not missing_db_dir.exists()

    # 4. params_file override on AMCL
    amcl_map = tmp_path / "amcl_map.yaml"
    amcl_map.write_text("image: map.pgm\nresolution: 0.05\n", encoding="utf-8")
    amcl_override = tmp_path / "amcl_override.yaml"
    amcl_override.write_text("amcl:\n  ros__parameters:\n    max_particles: 999\n", encoding="utf-8")
    amcl_nodes = launch_mod._launch_setup(_MockContext({
        "vehicle": "wheeltec-4wd-diff",
        "localization": "amcl",
        "mode": "localization",
        "map": str(amcl_map),
        "use_sim_time": "false",
        "elevator_monitor": "false",
        "elevator_monitor_dry_run": "true",
        "params_file": str(amcl_override),
    }))
    amcl_node = next(n for n in amcl_nodes if n._Node__node_name == "amcl")
    amcl_param_entry = amcl_node._Node__parameters[0].param_file
    amcl_params_path = Path(amcl_param_entry[0].text if isinstance(amcl_param_entry, list) else amcl_param_entry)
    try:
        amcl_merged = yaml.safe_load(amcl_params_path.read_text(encoding="utf-8"))
    finally:
        amcl_params_path.unlink(missing_ok=True)
    assert amcl_merged["amcl"]["ros__parameters"]["max_particles"] == 999
    assert amcl_merged["amcl"]["ros__parameters"]["alpha1"] == 0.15

    # 5. params_file override on slam_toolbox
    slam_override = tmp_path / "slam_override.yaml"
    slam_override.write_text(
        "slam_toolbox:\n  ros__parameters:\n    loop_search_maximum_distance: 8.5\n",
        encoding="utf-8",
    )
    slam_actions = launch_mod._launch_setup(_MockContext({
        "vehicle": "wheeltec-4wd-diff",
        "localization": "slam_toolbox",
        "mode": "mapping",
        "map": "",
        "use_sim_time": "false",
        "elevator_monitor": "false",
        "elevator_monitor_dry_run": "true",
        "params_file": str(slam_override),
    }))
    arg_map = {
        (k if isinstance(k, str) else k[0].text): (v if isinstance(v, str) else v[0].text)
        for k, v in slam_actions[0].launch_arguments
    }
    slam_params_path = Path(arg_map["slam_params_file"])
    try:
        slam_merged = yaml.safe_load(slam_params_path.read_text(encoding="utf-8"))
    finally:
        slam_params_path.unlink(missing_ok=True)
    assert slam_merged["slam_toolbox"]["ros__parameters"]["loop_search_maximum_distance"] == 8.5
    assert slam_merged["slam_toolbox"]["ros__parameters"]["ceres_loss_function"] == "HuberLoss"


