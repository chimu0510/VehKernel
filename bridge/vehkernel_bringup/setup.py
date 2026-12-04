# SPDX-License-Identifier: GPL-3.0-or-later
"""Package setup for vehkernel_bringup."""

from glob import glob
from setuptools import find_packages, setup

package_name = "vehkernel_bringup"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/foxglove", glob("foxglove/*.json")),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/localization", glob("localization/*.toml") + glob("localization/*.yaml")),
        ("share/" + package_name + "/maps", glob("maps/*.yaml") + glob("maps/*.pgm")),
        ("share/" + package_name + "/params", glob("params/*.yaml") + glob("params/*.xml")),
        ("share/" + package_name + "/params/controllers", glob("params/controllers/*.yaml")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
        ("share/" + package_name + "/sensors", glob("sensors/*.toml")),
        ("share/" + package_name + "/vehicles", glob("vehicles/*.toml")),
    ],
    install_requires=["setuptools", "pyyaml"],
    zip_safe=True,
    maintainer="Vehkernel contributors",
    maintainer_email="vehkernel@users.noreply.github.com",
    description="ROS2 navigation bringup and vehicle profile configuration for Vehkernel",
    license="GPL-3.0-or-later",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "depth_range_filter = vehkernel_bringup.depth_range_filter:main",
            "elevator_monitor = vehkernel_bringup.elevator_monitor:main",
            "icp_odom_tf_broadcaster = vehkernel_bringup.icp_odom_tf_broadcaster:main",
            "save_map = vehkernel_bringup.save_map:main",
        ],
    },
)
