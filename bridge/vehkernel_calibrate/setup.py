# SPDX-License-Identifier: GPL-3.0-or-later
"""Package setup for vehkernel_calibrate."""

from setuptools import find_packages, setup

package_name = "vehkernel_calibrate"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    package_data={
        "vehkernel_calibrate.web": ["index.html"],
    },
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    maintainer="Vehkernel contributors",
    maintainer_email="vehkernel@users.noreply.github.com",
    description="Guided dependency-locked calibration engine, transports, and CLI for Vehkernel",
    license="GPL-3.0-or-later",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "vk_calibrate = vehkernel_calibrate.cli.vk_calibrate:main",
            "vk_verify = vehkernel_calibrate.cli.vk_verify:main",
        ],
    },
)
