# SPDX-License-Identifier: GPL-3.0-or-later
"""Seam A unit tests for vehkernel_bringup.profile (zero ROS2 imports)."""

from __future__ import annotations

import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

_PKG_ROOT = Path(__file__).resolve().parent.parent
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from vehkernel_bringup.profile import (  # noqa: E402
    ProfileError,
    generate_nav2_overlay,
    generate_urdf,
    load_localization_descriptor,
    load_profile,
    resolve_vehicle_profile_path,
)

_SITL_PROFILE = _PKG_ROOT / "vehicles" / "sitl.toml"


def _write(path: Path, text: str) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8")
    return path


def _seed_descriptors(root: Path) -> tuple[Path, Path]:
    sensors = root / "sensors"
    localization = root / "localization"

    _write(
        sensors / "lslidar-n10p.toml",
        """
[sensor]
model = "lslidar-n10p"
class = "lidar_2d"
interfaces = ["serial"]
package = "lslidar_driver"
launch = "lslidar_n10p_launch.py"

[params]
serial_port = "{device}"
baud_rate = "{baud}"
frame_id = "{frame_id}"

[remappings]
scan = "/{name}/scan"
""",
    )
    _write(
        sensors / "orbbec-astra-s.toml",
        """
[sensor]
model = "orbbec-astra-s"
class = "depth_camera"
interfaces = ["usb"]
package = "orbbec_camera"
launch = "astra.launch.py"

[params]
camera_name = "{name}"
frame_id = "{frame_id}"

[remappings]
depth_points = "/{name}/points"
""",
    )
    _write(
        sensors / "reserved-lidar3d.toml",
        """
[sensor]
model = "reserved-lidar3d"
class = "lidar_3d"
interfaces = ["network"]
package = "velodyne_driver"
executable = "velodyne_node"
""",
    )
    _write(
        localization / "slam_toolbox.toml",
        """
[localization]
backend = "slam_toolbox"
modes = ["mapping", "localization"]
default_mode = "mapping"
requires_map = ["localization"]
required_sensors = [{ class = "lidar_2d", role = "slam", min = 1, max = 1 }]
package = "slam_toolbox"
launch = "online_async_launch.py"
""",
    )
    _write(
        localization / "amcl.toml",
        """
[localization]
backend = "amcl"
modes = ["localization"]
default_mode = "localization"
requires_map = true
required_sensors = [{ class = "lidar_2d", role = "localization", min = 1, max = 1 }]
package = "nav2_amcl"
launch = "amcl_launch.py"
""",
    )
    _write(
        localization / "none.toml",
        """
[localization]
backend = "none"
modes = ["default"]
default_mode = "default"
requires_map = false
required_sensors = []
""",
    )
    return sensors, localization


def _base_profile_text(extra: str = "", loc: str = 'backend = "none"\nmode = "default"\nmap = ""') -> str:
    return f"""
name = "test-bot"

[footprint]
polygon = [[0.2, 0.15], [0.2, -0.15], [-0.2, -0.15], [-0.2, 0.15]]
base_height = 0.06

[limits]
max_vel_x = 0.6
min_vel_x = -0.3
max_vel_theta = 1.8
acc_lim_x = 1.2
decel_lim_x = -1.2
acc_lim_theta = 2.5
decel_lim_theta = -2.5

[localization]
{loc}

{extra}
"""


def test_sitl_profile_loads_and_generates_cleanly() -> None:
    profile = load_profile(_SITL_PROFILE)
    assert profile.name == "sitl"
    assert profile.footprint.radius == pytest.approx(0.18)
    assert profile.footprint.base_height == pytest.approx(0.05)
    assert profile.sensors == ()
    assert profile.localization.backend == "none"

    urdf = generate_urdf(profile)
    root = ET.fromstring(urdf)
    assert root.tag == "robot"
    joints = {j.attrib["name"]: j for j in root.findall("joint")}
    assert "base_footprint_joint" in joints
    assert joints["base_footprint_joint"].find("parent").attrib["link"] == "base_link"
    assert joints["base_footprint_joint"].find("child").attrib["link"] == "base_footprint"
    assert joints["base_footprint_joint"].find("origin").attrib["xyz"] == "0 0 -0.05"
    # base_link is root: never a child of any joint
    assert all(j.find("child").attrib["link"] != "base_link" for j in joints.values())

    overlay = generate_nav2_overlay(profile)
    assert overlay["controller_server"]["ros__parameters"]["controller_frequency"] == 20.0
    assert overlay["controller_server"]["ros__parameters"]["enable_stamped_cmd_vel"] is True
    assert overlay["behavior_server"]["ros__parameters"]["enable_stamped_cmd_vel"] is True
    assert overlay["velocity_smoother"]["ros__parameters"]["enable_stamped_cmd_vel"] is True
    local_cm = overlay["local_costmap"]["local_costmap"]["ros__parameters"]
    assert local_cm["robot_radius"] == pytest.approx(0.18)
    assert local_cm["obstacle_layer"]["enabled"] is False
    assert local_cm["obstacle_layer"]["observation_sources"] == ""
    assert local_cm["voxel_layer"]["enabled"] is False
    assert local_cm["voxel_layer"]["observation_sources"] == ""


def test_valid_multi_sensor_profile_urdf_and_overlay(tmp_path: Path) -> None:
    s_dir, l_dir = _seed_descriptors(tmp_path)
    p_file = _write(
        tmp_path / "bot.toml",
        _base_profile_text(
            loc='backend = "slam_toolbox"\nmode = "mapping"\nmap = ""',
            extra="""
[[sensor]]
name = "front_lidar"
model = "lslidar-n10p"
roles = ["slam", "obstacle"]
pose = { xyz = [0.15, 0.0, 0.12], rpy_deg = [0.0, 0.0, 90.0] }
interface = { kind = "serial", device = "/dev/vk-front_lidar", baud = 230400 }

[[sensor]]
name = "front_cam"
model = "orbbec-astra-s"
roles = ["obstacle"]
pose = { xyz = [0.18, 0.0, 0.2], rpy_deg = [0.0, 15.0, 0.0] }
interface = { kind = "usb", serial = "ABC123" }
""",
        ),
    )

    profile = load_profile(p_file, sensors_dir=s_dir, localization_dir=l_dir)
    assert len(profile.sensors) == 2
    lidar = profile.sensors[0]
    assert lidar.resolved_params["serial_port"] == "/dev/vk-front_lidar"
    assert lidar.resolved_params["frame_id"] == "front_lidar_link"
    assert lidar.resolved_remappings["scan"] == "/front_lidar/scan"

    urdf = generate_urdf(profile)
    root = ET.fromstring(urdf)
    joints = {j.attrib["name"]: j for j in root.findall("joint")}
    assert joints["front_lidar_joint"].find("parent").attrib["link"] == "base_link"
    assert joints["front_lidar_joint"].find("child").attrib["link"] == "front_lidar_link"
    assert joints["front_lidar_joint"].find("origin").attrib["xyz"] == "0.15 0 0.12"
    rpy = [float(x) for x in joints["front_lidar_joint"].find("origin").attrib["rpy"].split()]
    assert rpy == pytest.approx([0.0, 0.0, math.radians(90.0)])

    cam_rpy = [float(x) for x in joints["front_cam_joint"].find("origin").attrib["rpy"].split()]
    assert cam_rpy == pytest.approx([0.0, math.radians(15.0), 0.0])

    overlay = generate_nav2_overlay(
        profile,
        user_overrides={"controller_server": {"ros__parameters": {"controller_frequency": 30.0}}},
    )
    assert overlay["controller_server"]["ros__parameters"]["controller_frequency"] == 30.0
    local_cm = overlay["local_costmap"]["local_costmap"]["ros__parameters"]
    assert local_cm["footprint"] == "[[0.2, 0.15], [0.2, -0.15], [-0.2, -0.15], [-0.2, 0.15]]"
    obs = local_cm["obstacle_layer"]
    assert obs["enabled"] is True
    assert obs["observation_sources"] == "front_lidar"
    assert obs["front_lidar"]["topic"] == "/front_lidar/scan"
    assert obs["front_lidar"]["data_type"] == "LaserScan"
    assert obs["front_lidar"]["qos_profile"] == "sensor_data"
    assert obs["front_lidar"]["reliability"] == "best_effort"

    vox = local_cm["voxel_layer"]
    assert vox["enabled"] is True
    assert vox["observation_sources"] == "front_cam"
    assert vox["front_cam"]["topic"] == "/front_cam/points"
    assert vox["front_cam"]["data_type"] == "PointCloud2"
    assert vox["front_cam"]["obstacle_min_range"] == pytest.approx(0.40)
    assert vox["front_cam"]["raytrace_min_range"] == pytest.approx(0.40)
    assert vox["front_cam"]["qos_profile"] == "sensor_data"
    assert vox["front_cam"]["reliability"] == "best_effort"

    global_cm = overlay["global_costmap"]["global_costmap"]["ros__parameters"]
    assert global_cm["voxel_layer"] == {"enabled": False}
    assert "global_frame" not in local_cm
    assert "local_frame" not in overlay["behavior_server"]["ros__parameters"]
    assert "collision_monitor" not in overlay


@pytest.mark.parametrize(
    ("name", "toml_text", "expected_substr"),
    [
        ("invalid_toml", "name = [", "invalid TOML"),
        ("missing_sections", 'name = "bad"', "footprint"),
        ("unknown_top_key", _base_profile_text() + '\nextra_key = "nope"\n', "extra_key"),
        (
            "negative_radius",
            _base_profile_text().replace(
                "polygon = [[0.2, 0.15], [0.2, -0.15], [-0.2, -0.15], [-0.2, 0.15]]",
                "radius = -0.1",
            ),
            "footprint.radius",
        ),
        (
            "negative_max_vel",
            _base_profile_text().replace("max_vel_x = 0.6", "max_vel_x = -0.5"),
            "limits.max_vel_x",
        ),
        (
            "positive_min_vel",
            _base_profile_text().replace("min_vel_x = -0.3", "min_vel_x = 0.1"),
            "limits.min_vel_x",
        ),
        (
            "unknown_model",
            _base_profile_text(
                extra="""
[[sensor]]
name = "s1"
model = "no-such-model"
roles = ["obstacle"]
pose = { xyz = [0, 0, 0], rpy_deg = [0, 0, 0] }
interface = { kind = "serial", device = "/dev/ttyUSB0" }
"""
            ),
            "sensor[0].model",
        ),
        (
            "reserved_class",
            _base_profile_text(
                extra="""
[[sensor]]
name = "s1"
model = "reserved-lidar3d"
roles = ["obstacle"]
pose = { xyz = [0, 0, 0], rpy_deg = [0, 0, 0] }
interface = { kind = "network", host = "192.168.1.201", port = 2368 }
"""
            ),
            "reserved",
        ),
        (
            "mismatched_interface",
            _base_profile_text(
                extra="""
[[sensor]]
name = "s1"
model = "lslidar-n10p"
roles = ["obstacle"]
pose = { xyz = [0, 0, 0], rpy_deg = [0, 0, 0] }
interface = { kind = "usb" }
"""
            ),
            "sensor[0].interface.kind",
        ),
        (
            "missing_serial_device",
            _base_profile_text(
                extra="""
[[sensor]]
name = "s1"
model = "lslidar-n10p"
roles = ["obstacle"]
pose = { xyz = [0, 0, 0], rpy_deg = [0, 0, 0] }
interface = { kind = "serial" }
"""
            ),
            "sensor[0].interface.device",
        ),
        (
            "duplicate_sensor_name",
            _base_profile_text(
                extra="""
[[sensor]]
name = "dup"
model = "lslidar-n10p"
roles = ["obstacle"]
pose = { xyz = [0, 0, 0], rpy_deg = [0, 0, 0] }
interface = { kind = "serial", device = "/dev/vk-a" }

[[sensor]]
name = "dup"
model = "orbbec-astra-s"
roles = ["obstacle"]
pose = { xyz = [0, 0, 0], rpy_deg = [0, 0, 0] }
interface = { kind = "usb" }
"""
            ),
            "duplicate sensor name",
        ),
        (
            "invalid_role",
            _base_profile_text(
                extra="""
[[sensor]]
name = "s1"
model = "lslidar-n10p"
roles = ["magic"]
pose = { xyz = [0, 0, 0], rpy_deg = [0, 0, 0] }
interface = { kind = "serial", device = "/dev/vk-a" }
"""
            ),
            "sensor[0].roles",
        ),
        (
            "bad_pose_length",
            _base_profile_text(
                extra="""
[[sensor]]
name = "s1"
model = "lslidar-n10p"
roles = ["obstacle"]
pose = { xyz = [0, 0], rpy_deg = [0, 0, 0] }
interface = { kind = "serial", device = "/dev/vk-a" }
"""
            ),
            "sensor[0].pose.xyz",
        ),
        (
            "slam_toolbox_missing_sensor",
            _base_profile_text(loc='backend = "slam_toolbox"\nmode = "mapping"\nmap = ""'),
            "localization.backend",
        ),
        (
            "amcl_missing_map_and_sensor",
            _base_profile_text(loc='backend = "amcl"\nmode = "localization"\nmap = ""'),
            "localization.map",
        ),
    ],
)
def test_validation_errors_report_file_and_key(
    tmp_path: Path,
    name: str,
    toml_text: str,
    expected_substr: str,
) -> None:
    s_dir, l_dir = _seed_descriptors(tmp_path)
    p_file = _write(tmp_path / f"{name}.toml", toml_text)
    with pytest.raises(ProfileError) as exc_info:
        load_profile(p_file, sensors_dir=s_dir, localization_dir=l_dir)
    msg = str(exc_info.value)
    assert str(p_file) in msg
    assert expected_substr in msg


def test_shipped_localization_descriptors_load_cleanly() -> None:
    loc_dir = _PKG_ROOT / "localization"
    files = sorted(loc_dir.glob("*.toml"))
    assert {f.stem for f in files} >= {"amcl", "none", "slam_toolbox"}
    for path in files:
        desc = load_localization_descriptor(path)
        assert desc.backend == path.stem
        assert desc.default_mode in desc.modes


def test_resolve_vehicle_profile_prefers_user_dir_over_shipped(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    fake_home = tmp_path / "home"
    user_dir = fake_home / ".config" / "vehkernel" / "vehicles"
    shipped_dir = tmp_path / "shipped" / "vehicles"
    shipped_file = _write(shipped_dir / "wheeltec-4wd-diff.toml", _base_profile_text())

    monkeypatch.setattr(Path, "home", classmethod(lambda cls: fake_home))

    # Falls back to shipped when user override does not exist.
    assert resolve_vehicle_profile_path("wheeltec-4wd-diff", shipped_dir=shipped_dir) == shipped_file

    # Prefers ~/.config/vehkernel/vehicles/<name>.toml once present.
    user_file = _write(user_dir / "wheeltec-4wd-diff.toml", _base_profile_text())
    assert resolve_vehicle_profile_path("wheeltec-4wd-diff", shipped_dir=shipped_dir) == user_file

    # Explicit path bypasses bare-name lookup.
    explicit = _write(tmp_path / "custom.toml", _base_profile_text())
    assert resolve_vehicle_profile_path(str(explicit), shipped_dir=shipped_dir) == explicit.resolve()


def test_rpp_and_mppi_overlays_configure_limits_and_footprint_flags(tmp_path: Path) -> None:
    s_dir, l_dir = _seed_descriptors(tmp_path)
    poly_file = _write(tmp_path / "poly.toml", _base_profile_text())
    poly_profile = load_profile(poly_file, sensors_dir=s_dir, localization_dir=l_dir)

    # Default controller is RPP (20 Hz).
    rpp_overlay = generate_nav2_overlay(poly_profile)
    rpp_cs = rpp_overlay["controller_server"]["ros__parameters"]
    assert rpp_cs["controller_frequency"] == 20.0
    rpp_fp = rpp_cs["FollowPath"]
    assert rpp_fp["desired_linear_vel"] == pytest.approx(0.6)
    assert rpp_fp["rotate_to_heading_angular_vel"] == pytest.approx(1.8)
    assert rpp_fp["max_angular_accel"] == pytest.approx(2.5)
    assert "vx_max" not in rpp_fp

    local_p = rpp_overlay["local_costmap"]["local_costmap"]["ros__parameters"]
    global_p = rpp_overlay["global_costmap"]["global_costmap"]["ros__parameters"]
    assert local_p["inflation_layer"]["enabled"] is False
    assert local_p["footprint_padding"] == pytest.approx(0.0)
    assert global_p["footprint"] == local_p["footprint"]
    assert global_p["footprint_padding"] == pytest.approx(-0.04)
    assert "robot_radius" not in global_p

    # Explicit MPPI controller (10 Hz) overlays kinematic limits and enables polygon CostCritic.
    mppi_overlay = generate_nav2_overlay(poly_profile, controller="mppi")
    mppi_cs = mppi_overlay["controller_server"]["ros__parameters"]
    assert mppi_cs["controller_frequency"] == 10.0
    mppi_fp = mppi_cs["FollowPath"]
    assert mppi_fp["vx_max"] == pytest.approx(0.6)
    assert mppi_fp["vx_min"] == pytest.approx(-0.3)
    assert mppi_fp["wz_max"] == pytest.approx(1.8)
    assert mppi_fp["ax_max"] == pytest.approx(1.2)
    assert mppi_fp["ax_min"] == pytest.approx(-1.2)
    assert mppi_fp["az_max"] == pytest.approx(2.5)
    assert mppi_fp["CostCritic"]["consider_footprint"] is True
    assert "desired_linear_vel" not in mppi_fp
    mppi_local = mppi_overlay["local_costmap"]["local_costmap"]["ros__parameters"]
    assert mppi_local["footprint_padding"] == pytest.approx(0.025)

    circ_text = _base_profile_text().replace(
        "polygon = [[0.2, 0.15], [0.2, -0.15], [-0.2, -0.15], [-0.2, 0.15]]",
        "radius = 0.22",
    )
    circ_file = _write(tmp_path / "circ.toml", circ_text)
    circ_profile = load_profile(circ_file, sensors_dir=s_dir, localization_dir=l_dir)
    circ_overlay = generate_nav2_overlay(circ_profile, controller="mppi")
    circ_fp = circ_overlay["controller_server"]["ros__parameters"]["FollowPath"]
    circ_local = circ_overlay["local_costmap"]["local_costmap"]["ros__parameters"]
    assert circ_fp["CostCritic"]["consider_footprint"] is False
    assert circ_local["robot_radius"] == pytest.approx(0.22)
    assert "inflation_layer" not in circ_local

    with pytest.raises(ValueError, match="unknown Nav2 controller"):
        generate_nav2_overlay(poly_profile, controller="bogus")


def test_rtabmap_overlay_switches_local_frames_to_icp_odom(tmp_path: Path) -> None:
    s_dir, l_dir = _seed_descriptors(tmp_path)
    _write(
        l_dir / "rtabmap.toml",
        """
[localization]
backend = "rtabmap"
modes = ["mapping", "localization"]
default_mode = "mapping"
requires_map = ["localization"]
required_sensors = [{ class = "lidar_2d", role = "slam", min = 1, max = 1 }]
package = "rtabmap_slam"
python_launch = "rtabmap"
""",
    )
    p_file = _write(
        tmp_path / "rtabmap_bot.toml",
        _base_profile_text(
            loc='backend = "rtabmap"\nmode = "mapping"\nmap = ""',
            extra="""
[[sensor]]
name = "front_lidar"
model = "lslidar-n10p"
roles = ["slam", "obstacle"]
pose = { xyz = [0.15, 0.0, 0.12], rpy_deg = [0.0, 0.0, 0.0] }
interface = { kind = "serial", device = "/dev/vk-front_lidar", baud = 230400 }
""",
        ),
    )
    overlay = generate_nav2_overlay(load_profile(p_file, sensors_dir=s_dir, localization_dir=l_dir))
    assert overlay["local_costmap"]["local_costmap"]["ros__parameters"]["global_frame"] == "icp_odom"
    assert overlay["behavior_server"]["ros__parameters"]["local_frame"] == "icp_odom"
    assert overlay["collision_monitor"]["ros__parameters"]["odom_frame_id"] == "icp_odom"
    assert overlay["global_costmap"]["global_costmap"]["ros__parameters"]["voxel_layer"] == {"enabled": False}

    # Combining rtabmap + controller="lqr" preserves odom_frame_id alongside LQR safety zones.
    lqr_overlay = generate_nav2_overlay(
        load_profile(p_file, sensors_dir=s_dir, localization_dir=l_dir),
        controller="lqr",
    )
    lqr_cm = lqr_overlay["collision_monitor"]["ros__parameters"]
    assert lqr_cm["odom_frame_id"] == "icp_odom"
    assert lqr_cm["polygons"] == ["FootprintStop", "FootprintSlowdown"]
    assert lqr_cm["observation_sources"] == ["front_lidar"]


def test_lqr_overlay_configures_limits_and_collision_monitor(tmp_path: Path) -> None:
    s_dir, l_dir = _seed_descriptors(tmp_path)
    poly_file = _write(
        tmp_path / "lqr_poly.toml",
        _base_profile_text(
            loc='backend = "slam_toolbox"\nmode = "mapping"\nmap = ""',
            extra="""
[[sensor]]
name = "front_lidar"
model = "lslidar-n10p"
roles = ["slam", "obstacle"]
pose = { xyz = [0.15, 0.0, 0.12], rpy_deg = [0.0, 0.0, 0.0] }
interface = { kind = "serial", device = "/dev/vk-front_lidar", baud = 230400 }

[[sensor]]
name = "front_cam"
model = "orbbec-astra-s"
roles = ["obstacle"]
pose = { xyz = [0.18, 0.0, 0.2], rpy_deg = [0.0, 0.0, 0.0] }
interface = { kind = "usb", serial = "ABC123" }

[[sensor]]
name = "loc_only_lidar"
model = "lslidar-n10p"
roles = ["localization"]
pose = { xyz = [-0.1, 0.0, 0.12], rpy_deg = [0.0, 0.0, 180.0] }
interface = { kind = "serial", device = "/dev/vk-loc_lidar", baud = 230400 }
""",
        ),
    )
    poly_profile = load_profile(poly_file, sensors_dir=s_dir, localization_dir=l_dir)

    # RPP and MPPI leave collision_monitor untouched on non-rtabmap profiles.
    assert "collision_monitor" not in generate_nav2_overlay(poly_profile, controller="rpp")
    assert "collision_monitor" not in generate_nav2_overlay(poly_profile, controller="mppi")

    lqr_overlay = generate_nav2_overlay(poly_profile, controller="lqr")
    lqr_cs = lqr_overlay["controller_server"]["ros__parameters"]
    assert lqr_cs["controller_frequency"] == 20.0
    assert lqr_cs["enable_stamped_cmd_vel"] is True
    lqr_fp = lqr_cs["FollowPath"]
    assert lqr_fp["vx_max"] == pytest.approx(0.6)
    assert lqr_fp["vx_min"] == pytest.approx(-0.3)
    assert lqr_fp["wz_max"] == pytest.approx(1.8)
    assert lqr_fp["ax_max"] == pytest.approx(1.2)
    assert lqr_fp["ax_min"] == pytest.approx(-1.2)
    assert lqr_fp["az_max"] == pytest.approx(2.5)
    assert lqr_fp["rotate_to_heading_angular_vel"] == pytest.approx(1.8)
    assert lqr_fp["max_angular_accel"] == pytest.approx(2.5)
    assert "desired_linear_vel" not in lqr_fp
    assert "CostCritic" not in lqr_fp

    local_p = lqr_overlay["local_costmap"]["local_costmap"]["ros__parameters"]
    assert local_p["footprint_padding"] == pytest.approx(0.0)

    cm = lqr_overlay["collision_monitor"]["ros__parameters"]
    assert cm["polygons"] == ["FootprintStop", "FootprintSlowdown"]
    assert cm["FootprintStop"] == {
        "type": "polygon",
        "points": "[[0.22, 0.17], [0.22, -0.17], [-0.22, -0.17], [-0.22, 0.17]]",
        "action_type": "stop",
        "min_points": 4,
        "visualize": True,
        "enabled": True,
    }
    assert cm["FootprintSlowdown"] == {
        "type": "polygon",
        "points": "[[0.45, 0.23], [0.45, -0.23], [-0.28, -0.23], [-0.28, 0.23]]",
        "action_type": "slowdown",
        "slowdown_ratio": 0.4,
        "min_points": 4,
        "visualize": True,
        "enabled": True,
    }
    assert cm["observation_sources"] == ["front_lidar", "front_cam"]
    assert cm["front_lidar"] == {"type": "scan", "topic": "/front_lidar/scan", "enabled": True}
    assert cm["front_cam"] == {
        "type": "pointcloud",
        "topic": "/front_cam/points",
        "min_height": 0.04,
        "max_height": 0.84,
        "enabled": True,
    }
    assert "loc_only_lidar" not in cm

    # Circular zero-sensor SITL profile uses circle zones and disabled default scan source.
    sitl_profile = load_profile(_SITL_PROFILE)
    sitl_lqr = generate_nav2_overlay(sitl_profile, controller="lqr")
    sitl_cm = sitl_lqr["collision_monitor"]["ros__parameters"]
    assert sitl_cm["polygons"] == ["FootprintStop", "FootprintSlowdown"]
    assert sitl_cm["FootprintStop"]["type"] == "circle"
    assert sitl_cm["FootprintStop"]["radius"] == pytest.approx(0.20)
    assert sitl_cm["FootprintStop"]["action_type"] == "stop"
    assert sitl_cm["FootprintStop"]["enabled"] is True
    assert "points" not in sitl_cm["FootprintStop"]
    assert sitl_cm["FootprintSlowdown"]["type"] == "circle"
    assert sitl_cm["FootprintSlowdown"]["radius"] == pytest.approx(0.38)
    assert sitl_cm["FootprintSlowdown"]["action_type"] == "slowdown"
    assert sitl_cm["FootprintSlowdown"]["slowdown_ratio"] == pytest.approx(0.4)
    assert sitl_cm["FootprintSlowdown"]["enabled"] is True
    assert "points" not in sitl_cm["FootprintSlowdown"]
    assert sitl_cm["observation_sources"] == ["scan"]
    assert sitl_cm["scan"]["enabled"] is False


