# SPDX-License-Identifier: GPL-3.0-or-later
"""Launch robot_state_publisher from a vehicle profile URDF (ADR-0029, spec 0018)."""

from __future__ import annotations

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from vehkernel_bringup.launch_helpers import load_vehicle_profile, parse_bool_arg
from vehkernel_bringup.profile import generate_urdf


def _launch_setup(context, *_args, **_kwargs):
    vehicle = LaunchConfiguration("vehicle").perform(context)
    use_sim_time = parse_bool_arg(LaunchConfiguration("use_sim_time").perform(context))

    profile = load_vehicle_profile(vehicle)
    urdf_xml = generate_urdf(profile)

    return [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": urdf_xml, "use_sim_time": use_sim_time}],
        )
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("vehicle", default_value="sitl", description="Vehicle profile name or path"),
        DeclareLaunchArgument("use_sim_time", default_value="false", description="Use /clock simulation time"),
        OpaqueFunction(function=_launch_setup),
    ])
