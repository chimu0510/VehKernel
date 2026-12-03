# SPDX-License-Identifier: GPL-3.0-or-later
"""Launch localization backend (slam_toolbox, amcl, rtabmap, or none) from a vehicle profile (ADR-0029, spec 0018)."""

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


def _find_optional_sensor_name(profile, sensor_class: str, roles: tuple[str, ...]) -> str | None:
    for role in roles:
        for sensor in profile.sensors:
            if sensor.descriptor.sensor_class == sensor_class and role in sensor.roles:
                return sensor.name
    return None


def _resolve_rtabmap_db(map_arg: str, mode: str) -> Path:
    """Resolve an RTAB-Map database path from a map name, map.yaml, directory, or .db path."""
    raw = map_arg.strip()
    if mode == "mapping" and not raw:
        return Path.home() / ".local" / "share" / "vehkernel" / "rtabmap_active.db"

    candidate = Path(raw).expanduser()
    if candidate.suffix == ".db":
        return candidate.resolve()
    if candidate.is_dir():
        return (candidate / "rtabmap.db").resolve()
    if candidate.suffix in (".yaml", ".yml") or candidate.is_file():
        return (candidate.parent / "rtabmap.db").resolve()
    if "/" not in raw:
        return (Path.home() / ".local" / "share" / "vehkernel" / "maps" / raw / "rtabmap.db").resolve()
    return (candidate / "rtabmap.db").resolve()


def _launch_setup(context, *_args, **_kwargs):
    vehicle = LaunchConfiguration("vehicle").perform(context)
    loc_override = LaunchConfiguration("localization").perform(context)
    mode_override = LaunchConfiguration("mode").perform(context)
    map_override = LaunchConfiguration("map").perform(context)
    use_sim_time_str = LaunchConfiguration("use_sim_time").perform(context)
    use_sim_time = parse_bool_arg(use_sim_time_str)
    rtabmap_6dof = parse_bool_arg(LaunchConfiguration("rtabmap_6dof").perform(context))
    elevator_monitor = parse_bool_arg(LaunchConfiguration("elevator_monitor").perform(context))
    elevator_monitor_dry_run = parse_bool_arg(LaunchConfiguration("elevator_monitor_dry_run").perform(context))
    params_file_override = LaunchConfiguration("params_file").perform(context).strip()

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
            overrides["scan_buffer_size"] = 3
            overrides["loop_match_minimum_chain_size"] = 3
        slam_cfg = _deep_merge(slam_cfg, {"slam_toolbox": {"ros__parameters": overrides}})
        merged_slam = write_temp_yaml(slam_cfg, prefix="vehkernel_slam_")

        slam_pkg_share = Path(get_package_share_directory(loc.descriptor.package or "slam_toolbox"))
        if loc.mode == "localization":
            launch_name = "localization_launch.py"
        else:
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

    if loc.backend == "rtabmap":
        scan_topic = _find_sensor_topic(profile, "lidar_2d", "slam", "scan")
        cam_name = _find_optional_sensor_name(profile, "depth_camera", ("slam", "obstacle"))
        has_depth_cam = cam_name is not None
        use_3d_cloud = rtabmap_6dof and has_depth_cam

        db_path = _resolve_rtabmap_db(loc.map, loc.mode)
        db_path.parent.mkdir(parents=True, exist_ok=True)
        rtabmap_args = ["--delete_db_on_start"] if (loc.mode == "mapping" and not loc.map.strip()) else []

        params_name = loc.descriptor.params_file or "rtabmap.yaml"
        params_path = share_dir / "localization" / params_name
        with params_path.open("r", encoding="utf-8") as fh:
            rtabmap_cfg = yaml.safe_load(fh) or {}

        floor_z = -profile.footprint.base_height
        rtabmap_overrides: dict = {
            "use_sim_time": use_sim_time,
            "database_path": str(db_path),
            "Mem/IncrementalMemory": "false" if loc.mode == "localization" else "true",
            "Mem/InitWMWithAllNodes": "true" if loc.mode == "localization" else "false",
            "Optimizer/GravitySigma": "0.3" if rtabmap_6dof else "0",
            "Reg/Force3DoF": "false" if rtabmap_6dof else "true",
            "RGBD/ForceOdom3DoF": "false" if rtabmap_6dof else "true",
            "RGBD/NeighborLinkRefining": "false" if use_3d_cloud else "true",
            "Icp/PointToPlane": "false" if use_3d_cloud else "true",
            "Grid/MaxGroundHeight": f"{floor_z + 0.08:.3f}",
            "Grid/MinGroundHeight": f"{floor_z - 0.10:.3f}",
            "subscribe_scan": not use_3d_cloud,
            "subscribe_scan_cloud": use_3d_cloud,
        }
        icp_odom_overrides: dict = {
            "use_sim_time": use_sim_time,
            "deskewing": not use_3d_cloud,
            "Reg/Force3DoF": "false" if rtabmap_6dof else "true",
            "Icp/PointToPlane": "false" if use_3d_cloud else "true",
        }
        rtabmap_cfg = _deep_merge(
            rtabmap_cfg,
            {
                "icp_odometry": {"ros__parameters": icp_odom_overrides},
                "icp_odom_tf_broadcaster": {"ros__parameters": {"use_sim_time": use_sim_time}},
                "rtabmap": {"ros__parameters": rtabmap_overrides},
                "point_cloud_xyz": {"ros__parameters": {"use_sim_time": use_sim_time}},
                "point_cloud_aggregator": {"ros__parameters": {"use_sim_time": use_sim_time}},
            },
        )
        if params_file_override:
            user_path = Path(params_file_override).expanduser().resolve()
            with user_path.open("r", encoding="utf-8") as fh:
                user_cfg = yaml.safe_load(fh)
                if isinstance(user_cfg, dict):
                    rtabmap_cfg = _deep_merge(rtabmap_cfg, user_cfg)

        merged_rtabmap = write_temp_yaml(rtabmap_cfg, prefix="vehkernel_rtabmap_")
        nodes: list[Node] = []

        if use_3d_cloud:
            nodes.extend([
                Node(
                    package="vehkernel_bringup",
                    executable="scan_to_cloud",
                    name="scan_to_cloud",
                    output="screen",
                    parameters=[{"use_sim_time": use_sim_time}],
                    remappings=[
                        ("scan", scan_topic),
                        ("scan_cloud", "/rtabmap/lidar_cloud"),
                    ],
                ),
                Node(
                    package="rtabmap_util",
                    executable="point_cloud_xyz",
                    name="point_cloud_xyz",
                    output="screen",
                    parameters=[merged_rtabmap],
                    remappings=[
                        ("depth/image", f"/{cam_name}/depth/image_raw"),
                        ("depth/camera_info", f"/{cam_name}/depth/camera_info"),
                        ("cloud", "/rtabmap/depth_cloud"),
                    ],
                ),
                Node(
                    package="rtabmap_util",
                    executable="point_cloud_aggregator",
                    name="point_cloud_aggregator",
                    output="screen",
                    parameters=[merged_rtabmap],
                    remappings=[
                        ("cloud1", "/rtabmap/lidar_cloud"),
                        ("cloud2", "/rtabmap/depth_cloud"),
                        ("combined_cloud", "/rtabmap/scan_cloud"),
                    ],
                ),
            ])

        icp_odom_remappings = [
            ("scan_cloud" if use_3d_cloud else "scan",
             "/rtabmap/scan_cloud" if use_3d_cloud else scan_topic),
            ("odom", "/rtabmap/icp_odom"),
            ("imu", "/imu/data"),
        ]
        nodes.append(
            Node(
                package="rtabmap_odom",
                executable="icp_odometry",
                name="icp_odometry",
                output="screen",
                parameters=[merged_rtabmap],
                remappings=icp_odom_remappings,
            )
        )
        nodes.append(
            Node(
                package="vehkernel_bringup",
                executable="icp_odom_tf_broadcaster",
                name="icp_odom_tf_broadcaster",
                output="screen",
                parameters=[merged_rtabmap],
                remappings=[("odom", "/rtabmap/icp_odom")],
            )
        )

        rtabmap_remappings = [("imu", "/imu/data"), ("odom", "/rtabmap/icp_odom")]
        if use_3d_cloud:
            rtabmap_remappings.append(("scan_cloud", "/rtabmap/scan_cloud"))
        else:
            rtabmap_remappings.append(("scan", scan_topic))

        nodes.append(
            Node(
                package=loc.descriptor.package or "rtabmap_slam",
                executable="rtabmap",
                name="rtabmap",
                output="screen",
                parameters=[merged_rtabmap],
                remappings=rtabmap_remappings,
                arguments=rtabmap_args,
            )
        )
        if elevator_monitor:
            nodes.append(
                Node(
                    package="vehkernel_bringup",
                    executable="elevator_monitor",
                    name="elevator_monitor",
                    output="screen",
                    parameters=[
                        {
                            "use_sim_time": use_sim_time,
                            "dry_run": elevator_monitor_dry_run,
                        }
                    ],
                )
            )
        return nodes

    raise RuntimeError(f"unsupported localization backend: {loc.backend!r}")


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("vehicle", default_value="sitl", description="Vehicle profile name or path"),
        DeclareLaunchArgument("localization", default_value="", description="Override localization backend"),
        DeclareLaunchArgument("mode", default_value="", description="Override localization mode"),
        DeclareLaunchArgument("map", default_value="", description="Override map name or YAML path"),
        DeclareLaunchArgument("use_sim_time", default_value="false", description="Use /clock simulation time"),
        DeclareLaunchArgument(
            "rtabmap_6dof",
            default_value="false",
            description="Disable 3-DoF constraint in RTAB-Map (Reg/Force3DoF=false)",
        ),
        DeclareLaunchArgument(
            "elevator_monitor",
            default_value="false",
            description="Launch elevator_monitor node alongside rtabmap",
        ),
        DeclareLaunchArgument(
            "elevator_monitor_dry_run",
            default_value="true",
            description="Run elevator_monitor in dry-run mode without mutating RTAB-Map",
        ),
        DeclareLaunchArgument(
            "params_file",
            default_value="",
            description="Optional YAML parameter overrides for localization",
        ),
        OpaqueFunction(function=_launch_setup),
    ])
