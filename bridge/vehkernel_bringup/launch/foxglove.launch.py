# SPDX-License-Identifier: GPL-3.0-or-later
"""Standalone launch for foxglove_bridge WebSocket server (ADR-0029)."""

from __future__ import annotations

from pathlib import Path

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from vehkernel_bringup.launch_helpers import package_share_dir, parse_bool_arg, write_temp_yaml
from vehkernel_bringup.profile import _deep_merge


def _launch_setup(context, *_args, **_kwargs):
    port = int(LaunchConfiguration("port").perform(context))
    address = LaunchConfiguration("address").perform(context).strip() or "0.0.0.0"
    use_sim_time = parse_bool_arg(LaunchConfiguration("use_sim_time").perform(context))
    params_file_override = LaunchConfiguration("params_file").perform(context).strip()

    base_path = package_share_dir() / "params" / "foxglove_bridge.yaml"
    with base_path.open("r", encoding="utf-8") as fh:
        cfg = yaml.safe_load(fh) or {}

    cfg = _deep_merge(
        cfg,
        {
            "foxglove_bridge": {
                "ros__parameters": {
                    "port": port,
                    "address": address,
                    "use_sim_time": use_sim_time,
                }
            }
        },
    )

    if params_file_override:
        user_path = Path(params_file_override).expanduser().resolve()
        with user_path.open("r", encoding="utf-8") as fh:
            user_cfg = yaml.safe_load(fh)
            if isinstance(user_cfg, dict):
                cfg = _deep_merge(cfg, user_cfg)

    merged_yaml = write_temp_yaml(cfg, prefix="vehkernel_foxglove_")
    return [
        Node(
            package="foxglove_bridge",
            executable="foxglove_bridge",
            name="foxglove_bridge",
            output="screen",
            parameters=[merged_yaml],
        )
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="8765", description="WebSocket port for foxglove_bridge"),
        DeclareLaunchArgument("address", default_value="0.0.0.0", description="Bind address for foxglove_bridge"),
        DeclareLaunchArgument("use_sim_time", default_value="false", description="Use /clock simulation time"),
        DeclareLaunchArgument(
            "params_file",
            default_value="",
            description="Optional YAML parameter overrides for foxglove_bridge",
        ),
        OpaqueFunction(function=_launch_setup),
    ])
