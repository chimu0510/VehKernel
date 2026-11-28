# SPDX-License-Identifier: GPL-3.0-or-later
"""Seam D L5 closed-loop test: SITL + Bridge + Nav2 NavigateToPose (ADR-0018, spec 0018)."""

from __future__ import annotations

import math
import os
import socket
import time
import unittest
from pathlib import Path

import launch
import launch.actions
import launch.launch_description_sources
import launch_testing.actions
import pytest
import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_srvs.srv import SetBool, Trigger
from vehkernel_msgs.msg import VehicleStatus
from vehkernel_msgs.srv import SetMode

SITL = os.environ.get("VK_SITL_EXECUTABLE", "")
SKIP_REASON = "VK_SITL_EXECUTABLE does not name a SITL executable: build the sitl preset and set it"

GOAL_1_X = 1.0
GOAL_1_Y = 0.3
GOAL_TOLERANCE_M = 0.25
GOAL_2_X = 3.5
GOAL_2_Y = 0.0
MOVING_SPEED_MPS = 0.05
STOPPED_SPEED_MPS = 0.05


def free_udp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


@pytest.mark.launch_test
def generate_test_description():
    actions = []
    if SITL and os.access(SITL, os.X_OK):
        udp_port = free_udp_port()
        bringup_share = Path(get_package_share_directory("vehkernel_bringup"))
        nav_launch = bringup_share / "launch" / "navigation.launch.py"
        actions.append(
            launch.actions.ExecuteProcess(
                cmd=[SITL, "--duration", "0", "--udp", f"127.0.0.1:{udp_port}"],
                name="sitl",
                output="screen",
            )
        )
        actions.append(
            launch.actions.IncludeLaunchDescription(
                launch.launch_description_sources.PythonLaunchDescriptionSource(str(nav_launch)),
                launch_arguments={
                    "vehicle": "sitl",
                    "use_sim_time": "false",
                    "autostart": "true",
                    "bridge": "true",
                    "bridge_transport": "udp",
                    "bridge_udp_port": str(udp_port),
                }.items(),
            )
        )
    else:
        # launch_testing counts the skipped tests as failed when the launch ends before they are
        # reported, and with no process to wait for it ends at once. Keep it open until they are.
        actions.append(launch.actions.ExecuteProcess(cmd=["sleep", "600"], name="no_sitl", output="screen"))
    actions.append(launch_testing.actions.ReadyToTest())
    return launch.LaunchDescription(actions)


@unittest.skipUnless(SITL and os.access(SITL, os.X_OK), SKIP_REASON)
class TestSitlNav2(unittest.TestCase):
    """Verify closed-loop NavigateToPose reach and cancellation across SITL, Bridge, and Nav2."""

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node("sitl_nav2_test")
        cls.executor = SingleThreadedExecutor()
        cls.executor.add_node(cls.node)

        cls.odometry: list[Odometry] = []
        cls.status: list[VehicleStatus] = []

        reliable = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
        cls.node.create_subscription(Odometry, "odom", cls.odometry.append, reliable)
        cls.node.create_subscription(VehicleStatus, "vehkernel/vehicle_status", cls.status.append, reliable)
        cls.set_mode = cls.node.create_client(SetMode, "vehkernel/set_mode")
        cls.arm = cls.node.create_client(SetBool, "vehkernel/arm")
        cls.loc_active = cls.node.create_client(Trigger, "lifecycle_manager_localization/is_active")
        cls.nav_active = cls.node.create_client(Trigger, "lifecycle_manager_navigation/is_active")
        cls.nav_client = ActionClient(cls.node, NavigateToPose, "navigate_to_pose")

    @classmethod
    def tearDownClass(cls) -> None:
        cls.nav_client.destroy()
        cls.executor.shutdown()
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def spin_for(cls, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            cls.executor.spin_once(timeout_sec=0.02)

    @classmethod
    def spin_until(cls, condition, timeout_s: float) -> bool:
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            cls.executor.spin_once(timeout_sec=0.02)
            if condition():
                return True
        return condition()

    @classmethod
    def call(cls, client, request, timeout_s: float = 10.0):
        assert client.wait_for_service(timeout_sec=timeout_s), f"{client.srv_name} is not offered"
        future = client.call_async(request)
        assert cls.spin_until(future.done, timeout_s), f"{client.srv_name} did not answer in {timeout_s} s"
        return future.result()

    def _make_goal(self, x: float, y: float) -> NavigateToPose.Goal:
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.w = 1.0
        return goal

    def _wait_lifecycle_active(self, client, timeout_s: float = 45.0) -> bool:
        if not client.wait_for_service(timeout_sec=timeout_s):
            return False
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            future = client.call_async(Trigger.Request())
            if self.spin_until(future.done, 2.0):
                res = future.result()
                if res is not None and res.success:
                    return True
            self.spin_for(0.2)
        return False

    def test_01_ready_and_arm(self) -> None:
        self.assertTrue(
            self.spin_until(lambda: bool(self.status) and bool(self.odometry), 30.0),
            "did not receive /vehkernel/vehicle_status and /odom from Bridge",
        )
        self.assertTrue(
            self._wait_lifecycle_active(self.loc_active, 45.0),
            "lifecycle_manager_localization did not become active",
        )
        self.assertTrue(
            self._wait_lifecycle_active(self.nav_active, 45.0),
            "lifecycle_manager_navigation did not become active",
        )
        self.assertTrue(
            self.nav_client.wait_for_server(timeout_sec=10.0),
            "navigate_to_pose action server did not become available",
        )

        mode = self.call(self.set_mode, SetMode.Request(mode_name="COMPANION"))
        self.assertTrue(mode.accepted, f"COMPANION refused: {mode.reason}")
        arm = self.call(self.arm, SetBool.Request(data=True))
        self.assertTrue(arm.success, f"arming refused: {arm.message}")
        self.assertTrue(self.spin_until(lambda: self.status[-1].armed, 5.0), "status did not report armed")
        self.assertEqual(self.status[-1].mode, VehicleStatus.MODE_COMPANION)
        # Allow the Bridge to learn its Link instance from the first COMPANION status.
        self.spin_for(0.5)

    def test_02_navigate_to_pose_reaches_goal(self) -> None:
        send_future = self.nav_client.send_goal_async(self._make_goal(GOAL_1_X, GOAL_1_Y))
        self.assertTrue(self.spin_until(send_future.done, 10.0), "send_goal timed out")
        goal_handle = send_future.result()
        self.assertIsNotNone(goal_handle)
        self.assertTrue(goal_handle.accepted, "NavigateToPose goal 1 was rejected")

        result_future = goal_handle.get_result_async()
        self.assertTrue(self.spin_until(result_future.done, 30.0), "NavigateToPose goal 1 did not finish in 30 s")
        result = result_future.result()
        self.assertEqual(result.status, GoalStatus.STATUS_SUCCEEDED, f"unexpected goal 1 status: {result.status}")

        final_odom = self.odometry[-1]
        dist = math.hypot(final_odom.pose.pose.position.x - GOAL_1_X, final_odom.pose.pose.position.y - GOAL_1_Y)
        print(
            f"[Seam D Goal 1] final /odom=({final_odom.pose.pose.position.x:.3f}, "
            f"{final_odom.pose.pose.position.y:.3f}), dist={dist:.3f} m, "
            f"setpoints_rejected={self.status[-1].setpoints_rejected}",
            flush=True,
        )
        self.assertLess(
            dist,
            GOAL_TOLERANCE_M,
            f"final /odom ({final_odom.pose.pose.position.x:.3f}, {final_odom.pose.pose.position.y:.3f}) "
            f"is {dist:.3f} m from goal ({GOAL_1_X}, {GOAL_1_Y})",
        )
        self.assertTrue(self.status[-1].armed, "vehicle disarmed during goal 1")
        self.assertEqual(self.status[-1].mode, VehicleStatus.MODE_COMPANION)
        self.assertEqual(self.status[-1].setpoints_rejected, 0, "setpoints were rejected during goal 1")

    def test_03_cancel_goal_stops_and_stays_armed(self) -> None:
        send_future = self.nav_client.send_goal_async(self._make_goal(GOAL_2_X, GOAL_2_Y))
        self.assertTrue(self.spin_until(send_future.done, 10.0), "send_goal 2 timed out")
        goal_handle = send_future.result()
        self.assertIsNotNone(goal_handle)
        self.assertTrue(goal_handle.accepted, "NavigateToPose goal 2 was rejected")

        result_future = goal_handle.get_result_async()
        self.assertTrue(
            self.spin_until(lambda: self.odometry[-1].twist.twist.linear.x > MOVING_SPEED_MPS, 10.0),
            f"vehicle never started moving (vx={self.odometry[-1].twist.twist.linear.x:.3f})",
        )

        cancel_future = goal_handle.cancel_goal_async()
        self.assertTrue(self.spin_until(cancel_future.done, 10.0), "cancel_goal timed out")
        self.assertTrue(self.spin_until(result_future.done, 10.0), "canceled goal result timed out")
        result = result_future.result()
        self.assertEqual(result.status, GoalStatus.STATUS_CANCELED, f"unexpected goal 2 status: {result.status}")

        self.assertTrue(
            self.spin_until(
                lambda: (
                    abs(self.odometry[-1].twist.twist.linear.x) < STOPPED_SPEED_MPS
                    and abs(self.odometry[-1].twist.twist.angular.z) < STOPPED_SPEED_MPS
                ),
                5.0,
            ),
            f"vehicle did not stop after cancel (vx={self.odometry[-1].twist.twist.linear.x:.3f}, "
            f"wz={self.odometry[-1].twist.twist.angular.z:.3f})",
        )
        self.spin_for(1.0)
        stopped_odom = self.odometry[-1]
        print(
            f"[Seam D Goal 2] canceled & stopped: vx={stopped_odom.twist.twist.linear.x:.4f} m/s, "
            f"wz={stopped_odom.twist.twist.angular.z:.4f} rad/s, armed={self.status[-1].armed}, "
            f"mode={self.status[-1].mode}, setpoints_rejected={self.status[-1].setpoints_rejected}",
            flush=True,
        )
        self.assertTrue(self.status[-1].armed, "vehicle disarmed after goal cancellation")
        self.assertEqual(self.status[-1].mode, VehicleStatus.MODE_COMPANION)
        self.assertEqual(self.status[-1].setpoints_rejected, 0, "setpoints were rejected during goal 2")
