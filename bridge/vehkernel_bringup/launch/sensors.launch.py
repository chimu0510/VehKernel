# SPDX-License-Identifier: GPL-3.0-or-later
"""Launch sensor drivers declared in a vehicle profile (ADR-0029, spec 0018)."""

from __future__ import annotations

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetRemap

from vehkernel_bringup.launch_helpers import load_vehicle_profile


def _launch_setup(context, *_args, **_kwargs):
    vehicle = LaunchConfiguration("vehicle").perform(context)
    profile = load_vehicle_profile(vehicle)

    actions = []
    for sensor in profile.sensors:
        remappings = list(sensor.resolved_remappings.items())
        if sensor.descriptor.launch:
            pkg_share = Path(get_package_share_directory(sensor.descriptor.package))
            launch_path = pkg_share / "launch" / sensor.descriptor.launch
            launch_args = [(k, str(v)) for k, v in sensor.resolved_params.items()]
            ns_actions = [PushRosNamespace(sensor.resolved_namespace)] if sensor.resolved_namespace else []
            remap_actions = [SetRemap(src=src, dst=dst) for src, dst in remappings]
            actions.append(
                GroupAction([
                    *ns_actions,
                    *remap_actions,
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(str(launch_path)),
                        launch_arguments=launch_args,
                    ),
                ])
            )
        elif sensor.descriptor.executable:
            actions.append(
                Node(
                    package=sensor.descriptor.package,
                    executable=sensor.descriptor.executable,
                    name=sensor.name,
                    namespace=sensor.resolved_namespace,
                    output="screen",
                    parameters=[sensor.resolved_params],
                    remappings=remappings,
                )
            )
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("vehicle", default_value="sitl", description="Vehicle profile name or path"),
        OpaqueFunction(function=_launch_setup),
    ])
