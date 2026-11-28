# SPDX-License-Identifier: GPL-3.0-or-later
"""Launch localization backend (slam_toolbox, amcl, or none) from a vehicle profile (ADR-0029, spec 0018)."""

from __future__ import annotations

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from vehkernel_bringup.launch_helpers import (
    load_vehicle_profile,
    package_share_dir,
    parse_bool_arg,
    resolve_map_yaml,
    write_temp_yaml,
)
from vehkernel_bringup.profile import _deep_merge


def _find_sensor_topic(profile, sensor_class: str, role: str, suffix: str) -> str:
    for sensor in profile.sensors:
        if sensor.descriptor.sensor_class == sensor_class and role in sensor.roles:
            return f"/{sensor.name}/{suffix}"
    raise RuntimeError(f"no {sensor_class} sensor with role {role!r} in profile {profile.name!r}")


def _launch_setup(context, *_args, **_kwargs):
    vehicle = LaunchConfiguration("vehicle").perform(context)
    loc_override = LaunchConfiguration("localization").perform(context)
    mode_override = LaunchConfiguration("mode").perform(context)
    map_override = LaunchConfiguration("map").perform(context)
    use_sim_time_str = LaunchConfiguration("use_sim_time").perform(context)
    use_sim_time = parse_bool_arg(use_sim_time_str)

    profile = load_vehicle_profile(
        vehicle,
        localization_override=loc_override,
        mode_override=mode_override,
        map_override=map_override,
    )
    loc = profile.localization
    share_dir = package_share_dir()

    if loc.backend == "none":
        map_yaml = resolve_map_yaml(loc.map)
        return [
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="map_to_odom_broadcaster",
                output="screen",
                arguments=[
                    "--x", "0", "--y", "0", "--z", "0",
                    "--roll", "0", "--pitch", "0", "--yaw", "0",
                    "--frame-id", "map", "--child-frame-id", "odom",
                ],
                parameters=[{"use_sim_time": use_sim_time}],
            ),
            Node(
                package="nav2_map_server",
                executable="map_server",
                name="map_server",
                output="screen",
                parameters=[{"yaml_filename": str(map_yaml), "use_sim_time": use_sim_time}],
            ),
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_localization",
                output="screen",
                parameters=[{
                    "use_sim_time": use_sim_time,
                    "autostart": True,
                    "node_names": ["map_server"],
                }],
            ),
        ]

    if loc.backend == "amcl":
        map_yaml = resolve_map_yaml(loc.map)
        scan_topic = _find_sensor_topic(profile, "lidar_2d", "localization", "scan")
        params_name = loc.descriptor.params_file or "amcl.yaml"
        params_path = share_dir / "localization" / params_name
        with params_path.open("r", encoding="utf-8") as fh:
            amcl_cfg = yaml.safe_load(fh) or {}
        amcl_cfg = _deep_merge(amcl_cfg, {
            "amcl": {"ros__parameters": {"use_sim_time": use_sim_time, "scan_topic": scan_topic}},
            "map_server": {"ros__parameters": {"use_sim_time": use_sim_time}},
        })
        merged_amcl = write_temp_yaml(amcl_cfg, prefix="vehkernel_amcl_")
        return [
            Node(
                package="nav2_map_server",
                executable="map_server",
                name="map_server",
                output="screen",
                parameters=[merged_amcl, {"yaml_filename": str(map_yaml), "use_sim_time": use_sim_time}],
            ),
            Node(
                package="nav2_amcl",
                executable="amcl",
                name="amcl",
                output="screen",
                parameters=[merged_amcl],
            ),
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_localization",
                output="screen",
                parameters=[{
                    "use_sim_time": use_sim_time,
                    "autostart": True,
                    "node_names": ["map_server", "amcl"],
                }],
            ),
        ]

    if loc.backend == "slam_toolbox":
        scan_topic = _find_sensor_topic(profile, "lidar_2d", "slam", "scan")
        params_name = loc.descriptor.params_file or "slam_toolbox.yaml"
        params_path = share_dir / "localization" / params_name
        with params_path.open("r", encoding="utf-8") as fh:
            slam_cfg = yaml.safe_load(fh) or {}
        overrides: dict = {
            "use_sim_time": use_sim_time,
            "scan_topic": scan_topic,
            "mode": loc.mode,
        }
        if loc.mode == "localization":
            map_yaml = resolve_map_yaml(loc.map)
            overrides["map_file_name"] = str(map_yaml.with_suffix(""))
            overrides["map_start_at_dock"] = True
        slam_cfg = _deep_merge(slam_cfg, {"slam_toolbox": {"ros__parameters": overrides}})
        merged_slam = write_temp_yaml(slam_cfg, prefix="vehkernel_slam_")

        slam_pkg_share = Path(get_package_share_directory(loc.descriptor.package or "slam_toolbox"))
        launch_name = loc.descriptor.launch or "online_async_launch.py"
        return [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(slam_pkg_share / "launch" / launch_name)),
                launch_arguments={
                    "slam_params_file": merged_slam,
                    "use_sim_time": "true" if use_sim_time else "false",
                }.items(),
            )
        ]

    raise RuntimeError(f"unsupported localization backend: {loc.backend!r}")


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("vehicle", default_value="sitl", description="Vehicle profile name or path"),
        DeclareLaunchArgument("localization", default_value="", description="Override localization backend"),
        DeclareLaunchArgument("mode", default_value="", description="Override localization mode"),
        DeclareLaunchArgument("map", default_value="", description="Override map name or YAML path"),
        DeclareLaunchArgument("use_sim_time", default_value="false", description="Use /clock simulation time"),
        OpaqueFunction(function=_launch_setup),
    ])
