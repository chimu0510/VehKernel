# SPDX-License-Identifier: GPL-3.0-or-later
"""Top-level navigation bringup: description, sensors, localization, Nav2, and optional Bridge (spec 0018)."""

from __future__ import annotations

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from vehkernel_bringup.launch_helpers import (
    build_merged_nav2_params_file,
    load_vehicle_profile,
    package_share_dir,
    parse_bool_arg,
)


def _nav2_setup(context, *_args, **_kwargs):
    vehicle = LaunchConfiguration("vehicle").perform(context)
    loc_override = LaunchConfiguration("localization").perform(context)
    mode_override = LaunchConfiguration("mode").perform(context)
    map_override = LaunchConfiguration("map").perform(context)
    controller = LaunchConfiguration("controller").perform(context)
    user_params = LaunchConfiguration("params_file").perform(context)
    use_sim_time_str = LaunchConfiguration("use_sim_time").perform(context)
    autostart_str = LaunchConfiguration("autostart").perform(context)
    use_sim_time = parse_bool_arg(use_sim_time_str)

    profile = load_vehicle_profile(
        vehicle,
        localization_override=loc_override,
        mode_override=mode_override,
        map_override=map_override,
    )
    merged_params = build_merged_nav2_params_file(
        profile,
        controller=controller,
        user_params_file=user_params,
        use_sim_time=use_sim_time,
    )

    nav2_share = Path(get_package_share_directory("nav2_bringup"))
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(nav2_share / "launch" / "navigation_launch.py")),
            launch_arguments={
                "use_sim_time": "true" if use_sim_time else "false",
                "autostart": autostart_str,
                "params_file": merged_params,
            }.items(),
        )
    ]


def generate_launch_description() -> LaunchDescription:
    bringup_launch = package_share_dir() / "launch"
    bridge_launch = Path(get_package_share_directory("vehkernel_bridge")) / "launch" / "bridge.launch.py"

    vehicle = LaunchConfiguration("vehicle")
    localization = LaunchConfiguration("localization")
    mode = LaunchConfiguration("mode")
    map_arg = LaunchConfiguration("map")
    use_sim_time = LaunchConfiguration("use_sim_time")

    return LaunchDescription([
        DeclareLaunchArgument("vehicle", default_value="sitl", description="Vehicle profile name or path"),
        DeclareLaunchArgument("localization", default_value="", description="Override localization backend"),
        DeclareLaunchArgument("mode", default_value="", description="Override localization mode"),
        DeclareLaunchArgument("map", default_value="", description="Override map name or YAML path"),
        DeclareLaunchArgument(
            "controller",
            default_value="rpp",
            description="Nav2 path controller preset (rpp, mppi, or lqr)",
        ),
        DeclareLaunchArgument("params_file", default_value="", description="Optional user Nav2 YAML overrides"),
        DeclareLaunchArgument(
            "localization_params_file",
            default_value="",
            description="Optional user localization YAML overrides",
        ),
        DeclareLaunchArgument("use_sim_time", default_value="false", description="Use /clock simulation time"),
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
        DeclareLaunchArgument("autostart", default_value="true", description="Autostart Nav2 lifecycle nodes"),
        DeclareLaunchArgument("bridge", default_value="false", description="Also launch vehkernel_bridge"),
        DeclareLaunchArgument("bridge_transport", default_value="udp", description="Bridge Link transport"),
        DeclareLaunchArgument("bridge_serial_device", default_value="/dev/ttyACM0", description="Bridge serial device"),
        DeclareLaunchArgument("bridge_udp_port", default_value="15600", description="Bridge UDP port"),
        DeclareLaunchArgument(
            "foxglove",
            default_value="false",
            description="Also launch foxglove_bridge WebSocket server for remote visualization",
        ),
        DeclareLaunchArgument(
            "foxglove_port",
            default_value="8765",
            description="WebSocket port for foxglove_bridge",
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(bringup_launch / "description.launch.py")),
            launch_arguments={"vehicle": vehicle, "use_sim_time": use_sim_time}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(bringup_launch / "sensors.launch.py")),
            launch_arguments={"vehicle": vehicle}.items(),
        ),
        GroupAction(
            scoped=True,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(str(bringup_launch / "localization.launch.py")),
                    launch_arguments={
                        "vehicle": vehicle,
                        "localization": localization,
                        "mode": mode,
                        "map": map_arg,
                        "use_sim_time": use_sim_time,
                        "elevator_monitor": LaunchConfiguration("elevator_monitor"),
                        "elevator_monitor_dry_run": LaunchConfiguration("elevator_monitor_dry_run"),
                        "params_file": LaunchConfiguration("localization_params_file"),
                    }.items(),
                ),
            ],
        ),
        OpaqueFunction(function=_nav2_setup),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(bridge_launch)),
            condition=IfCondition(LaunchConfiguration("bridge")),
            launch_arguments={
                "transport": LaunchConfiguration("bridge_transport"),
                "serial_device": LaunchConfiguration("bridge_serial_device"),
                "udp_port": LaunchConfiguration("bridge_udp_port"),
            }.items(),
        ),
        GroupAction(
            scoped=True,
            condition=IfCondition(LaunchConfiguration("foxglove")),
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(str(bringup_launch / "foxglove.launch.py")),
                    launch_arguments={
                        "port": LaunchConfiguration("foxglove_port"),
                        "use_sim_time": use_sim_time,
                    }.items(),
                ),
            ],
        ),
    ])
