# SPDX-License-Identifier: GPL-3.0-or-later
"""Seam C launch tests for vehkernel_bringup with sitl.toml on ROS2 Jazzy (spec 0018)."""

from __future__ import annotations

import time
import unittest
from pathlib import Path

import launch
import launch.actions
import launch.launch_description_sources
import launch_testing.actions
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage


@pytest.mark.launch_test
def generate_test_description():
    bringup_share = Path(get_package_share_directory("vehkernel_bringup"))
    nav_launch = bringup_share / "launch" / "navigation.launch.py"

    return launch.LaunchDescription([
        launch.actions.IncludeLaunchDescription(
            launch.launch_description_sources.PythonLaunchDescriptionSource(str(nav_launch)),
            launch_arguments={
                "vehicle": "sitl",
                "use_sim_time": "false",
                "autostart": "true",
                "bridge": "false",
            }.items(),
        ),
        launch_testing.actions.ReadyToTest(),
    ])


class TestBringupLaunch(unittest.TestCase):
    """Verify description, localization (none), and Nav2 activation with sitl.toml."""

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node("bringup_launch_test")
        cls.executor = SingleThreadedExecutor()
        cls.executor.add_node(cls.node)

        cls.static_transforms: list = []
        cls.maps: list[OccupancyGrid] = []

        latched_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        cls.node.create_subscription(
            TFMessage,
            "/tf_static",
            lambda msg: cls.static_transforms.extend(msg.transforms),
            latched_qos,
        )
        cls.node.create_subscription(
            OccupancyGrid,
            "/map",
            cls.maps.append,
            latched_qos,
        )
        cls.nav_client = ActionClient(cls.node, NavigateToPose, "navigate_to_pose")

    @classmethod
    def tearDownClass(cls) -> None:
        cls.nav_client.destroy()
        cls.executor.shutdown()
        cls.node.destroy_node()
        rclpy.shutdown()

    def _spin_until(self, predicate, timeout_sec: float = 30.0) -> bool:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.1)
            if predicate():
                return True
        return predicate()

    def test_static_tfs_map_and_nav2_active(self) -> None:
        def _has_tf(parent: str, child: str) -> bool:
            return any(
                t.header.frame_id == parent and t.child_frame_id == child
                for t in self.static_transforms
            )

        def _seen_tfs() -> list[tuple[str, str]]:
            return [(t.header.frame_id, t.child_frame_id) for t in self.static_transforms]

        self.assertTrue(
            self._spin_until(lambda: _has_tf("base_link", "base_footprint"), timeout_sec=20.0),
            f"missing base_link -> base_footprint TF; saw: {_seen_tfs()}",
        )
        self.assertTrue(
            self._spin_until(lambda: _has_tf("map", "odom"), timeout_sec=20.0),
            f"missing map -> odom TF; saw: {_seen_tfs()}",
        )
        self.assertTrue(
            self._spin_until(lambda: len(self.maps) > 0, timeout_sec=25.0),
            "did not receive /map OccupancyGrid from map_server",
        )
        self.assertEqual(self.maps[0].info.width, 200)
        self.assertEqual(self.maps[0].info.height, 200)

        self.assertTrue(
            self.nav_client.wait_for_server(timeout_sec=30.0),
            "navigate_to_pose action server did not become available",
        )

        # Verify /cmd_vel publishers use TwistStamped (ADR-0027, spec 0018).
        def _cmd_vel_is_stamped() -> bool:
            infos = self.node.get_publishers_info_by_topic("/cmd_vel")
            return bool(infos) and all(
                info.topic_type == "geometry_msgs/msg/TwistStamped" for info in infos
            )

        self.assertTrue(
            self._spin_until(_cmd_vel_is_stamped, timeout_sec=15.0),
            f"/cmd_vel publisher types: {[i.topic_type for i in self.node.get_publishers_info_by_topic('/cmd_vel')]}",
        )
