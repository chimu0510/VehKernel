# SPDX-License-Identifier: GPL-3.0-or-later
"""Seam C L5 closed-loop test: SITL + Bridge + Nav2 with controller:=lqr (ADR-0029, spec 0020)."""

from __future__ import annotations

import importlib.util
import math
import os
import socket
import sys
import tempfile
import time
import unittest
from pathlib import Path
from typing import Any

import launch
import launch.actions
import launch.launch_description_sources
import launch_testing.actions
import pytest
import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TwistStamped
from lifecycle_msgs.msg import State as LifecycleState
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import CollisionMonitorState
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import SetBool, Trigger
from vehkernel_msgs.msg import VehicleStatus
from vehkernel_msgs.srv import SetMode

SITL = os.environ.get("VK_SITL_EXECUTABLE", "")
SKIP_REASON = "VK_SITL_EXECUTABLE does not name a SITL executable: build the sitl preset and set it"

GOAL_FWD_ALONG_M = 2.0
GOAL_FWD_LATERAL_M = 0.3
GOAL_REAR_X = 0.0
GOAL_REAR_Y = 0.0
GOAL_TOLERANCE_M = 0.25
LATERAL_RMS_LIMIT_M = 0.03
STOPPED_SPEED_MPS = 0.05
GOAL_SETTLE_DRIFT_M = 0.03
LQR_DEBUG_LEN = 9
STEADY_TRACKING_MIN_V_MPS = 0.08
ROTATION_SHIM_MAX_VX_MPS = 0.05
ROTATION_SHIM_MIN_WZ_RADPS = 0.25
COLLISION_STOP_LATENCY_S = 0.15
COLLISION_ZERO_TOL = 1e-3
CLEAR_SCAN_RANGE_M = 5.0
OBSTACLE_SCAN_RANGE_M = 0.12
SCAN_BEAM_COUNT = 36


def free_udp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


def _write_collision_monitor_override() -> str:
    """Create a temporary Nav2 YAML override enabling collision_monitor scan on /sim_scan."""
    override = {
        "collision_monitor": {
            "ros__parameters": {
                "scan": {
                    "type": "scan",
                    "topic": "/sim_scan",
                    "min_height": -0.5,
                    "max_height": 2.0,
                    "enabled": True,
                },
            }
        }
    }
    with tempfile.NamedTemporaryFile(
        mode="w",
        encoding="utf-8",
        prefix="vehkernel_sitl_lqr_cm_",
        suffix=".yaml",
        delete=False,
    ) as fh:
        yaml.safe_dump(override, fh, sort_keys=False)
        return fh.name


def _yaw_from_quaternion(z: float, w: float) -> float:
    return 2.0 * math.atan2(z, w)


def _load_lqr_sysid():
    """Load tools/nav/lqr_sysid.py when running inside a source checkout."""
    for parent in Path(__file__).resolve().parents:
        candidate = parent / "tools" / "nav" / "lqr_sysid.py"
        if candidate.is_file():
            spec = importlib.util.spec_from_file_location("vehkernel_lqr_sysid", candidate)
            if spec is not None and spec.loader is not None:
                module = importlib.util.module_from_spec(spec)
                sys.modules[spec.name] = module
                spec.loader.exec_module(module)
                return module
    return None


def _evaluate_lqr_samples(samples: list[tuple[float, list[float]]]) -> dict[str, Any]:
    """Compute tracking metrics via tools/nav/lqr_sysid.py (with pure-Python fallback)."""
    records = [
        {
            "t": t,
            "e_y": data[0],
            "e_theta": data[1],
            "kappa_ref": data[2],
            "v_cmd": data[3],
            "w_ff": data[4],
            "w_fb": data[5],
            "w_cmd": data[6],
            "segment_index": int(round(data[7])),
            "segment_reverse": bool(round(data[8])),
        }
        for t, data in samples
    ]
    sysid = _load_lqr_sysid()
    if sysid is not None:
        metrics = sysid.evaluate_tracking(records)
        return {
            "sample_count": metrics.sample_count,
            "duration_s": metrics.duration_s,
            "lateral_rms_m": metrics.lateral_rms_m,
            "lateral_max_abs_m": metrics.lateral_max_abs_m,
            "heading_rms_rad": metrics.heading_rms_rad,
            "heading_max_abs_rad": metrics.heading_max_abs_rad,
            "settling_time_s": metrics.settling_time_s,
            "feedforward_ratio": metrics.feedforward_ratio,
            "cusp_transitions": metrics.cusp_transitions,
        }

    n = len(records)
    lateral_rms = math.sqrt(math.fsum(r["e_y"] ** 2 for r in records) / n)
    heading_rms = math.sqrt(math.fsum(r["e_theta"] ** 2 for r in records) / n)
    return {
        "sample_count": n,
        "duration_s": records[-1]["t"] - records[0]["t"],
        "lateral_rms_m": lateral_rms,
        "lateral_max_abs_m": max(abs(r["e_y"]) for r in records),
        "heading_rms_rad": heading_rms,
        "heading_max_abs_rad": max(abs(r["e_theta"]) for r in records),
        "settling_time_s": None,
        "feedforward_ratio": 0.0,
        "cusp_transitions": 0,
    }


@pytest.mark.launch_test
def generate_test_description():
    actions = []
    if SITL and os.access(SITL, os.X_OK):
        udp_port = free_udp_port()
        cm_override_path = _write_collision_monitor_override()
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
                    "controller": "lqr",
                    "use_sim_time": "false",
                    "autostart": "true",
                    "bridge": "true",
                    "bridge_transport": "udp",
                    "bridge_udp_port": str(udp_port),
                    "params_file": cm_override_path,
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
class TestSitlLqr(unittest.TestCase):
    """Verify closed-loop LQR tracking, RotationShimController, and collision_monitor in SITL."""

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node("sitl_lqr_test")
        cls.executor = SingleThreadedExecutor()
        cls.executor.add_node(cls.node)

        cls.odometry: list[Odometry] = []
        cls.status: list[VehicleStatus] = []
        cls.lqr_debug: list[tuple[float, list[float]]] = []
        cls.cmd_vel: list[tuple[float, float, float]] = []
        cls.cm_states: list[tuple[float, int, str]] = []
        cls.scan_range_m = CLEAR_SCAN_RANGE_M

        reliable = QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE)
        cls.node.create_subscription(Odometry, "odom", cls.odometry.append, reliable)
        cls.node.create_subscription(VehicleStatus, "vehkernel/vehicle_status", cls.status.append, reliable)
        cls.node.create_subscription(
            Float64MultiArray,
            "/vehkernel/lqr_debug",
            lambda msg: cls.lqr_debug.append((time.monotonic(), list(msg.data))),
            reliable,
        )
        cls.node.create_subscription(
            TwistStamped,
            "/cmd_vel",
            lambda msg: cls.cmd_vel.append((time.monotonic(), msg.twist.linear.x, msg.twist.angular.z)),
            reliable,
        )
        cls.node.create_subscription(
            CollisionMonitorState,
            "/collision_monitor_state",
            lambda msg: cls.cm_states.append((time.monotonic(), int(msg.action_type), msg.polygon_name)),
            reliable,
        )

        cls.scan_pub = cls.node.create_publisher(
            LaserScan,
            "/sim_scan",
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE),
        )
        cls.scan_timer = cls.node.create_timer(0.05, cls._publish_sim_scan)

        cls.set_mode = cls.node.create_client(SetMode, "vehkernel/set_mode")
        cls.arm = cls.node.create_client(SetBool, "vehkernel/arm")
        cls.loc_active = cls.node.create_client(Trigger, "lifecycle_manager_localization/is_active")
        cls.nav_active = cls.node.create_client(Trigger, "lifecycle_manager_navigation/is_active")
        cls.cm_state = cls.node.create_client(GetState, "collision_monitor/get_state")
        cls.nav_client = ActionClient(cls.node, NavigateToPose, "navigate_to_pose")

    @classmethod
    def tearDownClass(cls) -> None:
        cls.scan_timer.cancel()
        cls.nav_client.destroy()
        cls.executor.shutdown()
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _publish_sim_scan(cls) -> None:
        scan = LaserScan()
        scan.header.stamp = cls.node.get_clock().now().to_msg()
        scan.header.frame_id = "base_link"
        scan.angle_min = -math.pi / 4.0
        scan.angle_max = math.pi / 4.0
        scan.angle_increment = (scan.angle_max - scan.angle_min) / float(SCAN_BEAM_COUNT - 1)
        scan.time_increment = 0.0
        scan.scan_time = 0.05
        scan.range_min = 0.05
        scan.range_max = 10.0
        scan.ranges = [cls.scan_range_m] * SCAN_BEAM_COUNT
        cls.scan_pub.publish(scan)

    @classmethod
    def spin_for(cls, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            cls.executor.spin_once(timeout_sec=0.01)

    @classmethod
    def spin_until(cls, condition, timeout_s: float) -> bool:
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            cls.executor.spin_once(timeout_sec=0.01)
            if condition():
                return True
        return condition()

    @classmethod
    def call(cls, client, request, timeout_s: float = 10.0):
        assert client.wait_for_service(timeout_sec=timeout_s), f"{client.srv_name} is not offered"
        future = client.call_async(request)
        assert cls.spin_until(future.done, timeout_s), f"{client.srv_name} did not answer in {timeout_s} s"
        return future.result()

    def _make_goal(self, x: float, y: float, yaw: float = 0.0) -> NavigateToPose.Goal:
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(0.5 * yaw)
        goal.pose.pose.orientation.w = math.cos(0.5 * yaw)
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
        cm_res = self.call(self.cm_state, GetState.Request(), timeout_s=10.0)
        self.assertEqual(
            cm_res.current_state.id,
            LifecycleState.PRIMARY_STATE_ACTIVE,
            f"collision_monitor is not active (state={cm_res.current_state.label})",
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
        # Allow the Bridge to learn its Link instance and collision_monitor to receive clear scans.
        self.spin_for(0.5)

    def test_02_forward_offset_goal_lqr_tracking(self) -> None:
        self.__class__.scan_range_m = CLEAR_SCAN_RANGE_M
        start_pose = self.odometry[-1].pose.pose
        start_yaw = _yaw_from_quaternion(start_pose.orientation.z, start_pose.orientation.w)
        # Express the forward-offset goal in the vehicle's initial heading frame (SITL starts
        # facing North / +Y in ENU, yaw ~= +pi/2), so the path is genuinely forward with a 0.3 m offset.
        goal_x = (
            start_pose.position.x
            + GOAL_FWD_ALONG_M * math.cos(start_yaw)
            - GOAL_FWD_LATERAL_M * math.sin(start_yaw)
        )
        goal_y = (
            start_pose.position.y
            + GOAL_FWD_ALONG_M * math.sin(start_yaw)
            + GOAL_FWD_LATERAL_M * math.cos(start_yaw)
        )
        debug_start = len(self.lqr_debug)

        send_future = self.nav_client.send_goal_async(self._make_goal(goal_x, goal_y, yaw=start_yaw))
        self.assertTrue(self.spin_until(send_future.done, 10.0), "send_goal (forward) timed out")
        goal_handle = send_future.result()
        self.assertIsNotNone(goal_handle)
        self.assertTrue(goal_handle.accepted, "forward NavigateToPose goal was rejected")

        result_future = goal_handle.get_result_async()
        self.assertTrue(self.spin_until(result_future.done, 45.0), "forward goal did not finish in 45 s")
        result = result_future.result()
        self.assertEqual(result.status, GoalStatus.STATUS_SUCCEEDED, f"unexpected forward goal status: {result.status}")

        final_odom = self.odometry[-1]
        dist = math.hypot(final_odom.pose.pose.position.x - goal_x, final_odom.pose.pose.position.y - goal_y)
        self.assertLess(
            dist,
            GOAL_TOLERANCE_M,
            f"final /odom ({final_odom.pose.pose.position.x:.3f}, {final_odom.pose.pose.position.y:.3f}) "
            f"is {dist:.3f} m from goal ({goal_x:.3f}, {goal_y:.3f})",
        )

        # Allow velocity_smoother to ramp the vehicle cleanly to rest, then verify zero oscillation at goal.
        self.assertTrue(
            self.spin_until(
                lambda: (
                    abs(self.odometry[-1].twist.twist.linear.x) < STOPPED_SPEED_MPS
                    and abs(self.odometry[-1].twist.twist.angular.z) < STOPPED_SPEED_MPS
                ),
                3.0,
            ),
            f"vehicle did not come to rest after goal (vx={self.odometry[-1].twist.twist.linear.x:.4f}, "
            f"wz={self.odometry[-1].twist.twist.angular.z:.4f})",
        )
        odom_at_rest = self.odometry[-1].pose.pose.position
        self.spin_for(1.0)
        settled_odom = self.odometry[-1]
        drift = math.hypot(
            settled_odom.pose.pose.position.x - odom_at_rest.x,
            settled_odom.pose.pose.position.y - odom_at_rest.y,
        )
        final_dist = math.hypot(
            settled_odom.pose.pose.position.x - goal_x,
            settled_odom.pose.pose.position.y - goal_y,
        )
        self.assertLess(
            final_dist,
            GOAL_TOLERANCE_M,
            f"settled /odom ({settled_odom.pose.pose.position.x:.3f}, {settled_odom.pose.pose.position.y:.3f}) "
            f"is {final_dist:.3f} m from goal ({goal_x:.3f}, {goal_y:.3f})",
        )
        self.assertLess(
            abs(settled_odom.twist.twist.linear.x),
            STOPPED_SPEED_MPS,
            f"vehicle still moving linearly after goal (vx={settled_odom.twist.twist.linear.x:.4f})",
        )
        self.assertLess(
            abs(settled_odom.twist.twist.angular.z),
            STOPPED_SPEED_MPS,
            f"vehicle oscillating angularly after goal (wz={settled_odom.twist.twist.angular.z:.4f})",
        )
        self.assertLess(drift, GOAL_SETTLE_DRIFT_M, f"vehicle drifted {drift:.4f} m after coming to rest at goal")

        run_samples = self.lqr_debug[debug_start:]
        self.assertGreater(len(run_samples), 10, f"expected /vehkernel/lqr_debug samples, got {len(run_samples)}")
        for idx, (_, data) in enumerate(run_samples):
            self.assertEqual(len(data), LQR_DEBUG_LEN, f"lqr_debug[{idx}] length {len(data)} != {LQR_DEBUG_LEN}")
            self.assertTrue(all(math.isfinite(v) for v in data), f"non-finite value in lqr_debug[{idx}]: {data}")

        all_metrics = _evaluate_lqr_samples(run_samples)
        tracking_samples = [s for s in run_samples if abs(s[1][3]) >= STEADY_TRACKING_MIN_V_MPS]
        self.assertGreater(
            len(tracking_samples),
            10,
            f"expected steady tracking samples with |v_cmd| >= {STEADY_TRACKING_MIN_V_MPS}, "
            f"got {len(tracking_samples)}",
        )
        tracking_metrics = _evaluate_lqr_samples(tracking_samples)
        print(
            f"[Seam C LQR Forward] final=({final_odom.pose.pose.position.x:.3f}, "
            f"{final_odom.pose.pose.position.y:.3f}), dist={dist:.3f} m, drift={drift:.4f} m, "
            f"samples={all_metrics['sample_count']} (tracking={tracking_metrics['sample_count']}), "
            f"all_lat_rms={all_metrics['lateral_rms_m']:.4f} m, "
            f"track_lat_rms={tracking_metrics['lateral_rms_m']:.4f} m, "
            f"max_lat={tracking_metrics['lateral_max_abs_m']:.4f} m, "
            f"heading_rms={tracking_metrics['heading_rms_rad']:.4f} rad, "
            f"settling_s={tracking_metrics['settling_time_s']}, "
            f"ff_ratio={tracking_metrics['feedforward_ratio']:.3f}",
            flush=True,
        )
        self.assertLess(
            tracking_metrics["lateral_rms_m"],
            LATERAL_RMS_LIMIT_M,
            f"lateral tracking RMS {tracking_metrics['lateral_rms_m']:.4f} m >= {LATERAL_RMS_LIMIT_M:.3f} m",
        )
        self.assertTrue(self.status[-1].armed, "vehicle disarmed during forward goal")
        self.assertEqual(self.status[-1].mode, VehicleStatus.MODE_COMPANION)
        self.assertEqual(self.status[-1].setpoints_rejected, 0, "setpoints were rejected during forward goal")

    def test_03_rear_facing_goal_rotation_shim(self) -> None:
        self.__class__.scan_range_m = CLEAR_SCAN_RANGE_M
        cur_pose = self.odometry[-1].pose.pose
        rear_yaw = math.atan2(GOAL_REAR_Y - cur_pose.position.y, GOAL_REAR_X - cur_pose.position.x)
        cmd_start = len(self.cmd_vel)
        debug_start = len(self.lqr_debug)

        send_future = self.nav_client.send_goal_async(self._make_goal(GOAL_REAR_X, GOAL_REAR_Y, yaw=rear_yaw))
        self.assertTrue(self.spin_until(send_future.done, 10.0), "send_goal (rear) timed out")
        goal_handle = send_future.result()
        self.assertIsNotNone(goal_handle)
        self.assertTrue(goal_handle.accepted, "rear NavigateToPose goal was rejected")

        result_future = goal_handle.get_result_async()
        self.assertTrue(self.spin_until(result_future.done, 45.0), "rear goal did not finish in 45 s")
        result = result_future.result()
        self.assertEqual(result.status, GoalStatus.STATUS_SUCCEEDED, f"unexpected rear goal status: {result.status}")

        final_odom = self.odometry[-1]
        dist = math.hypot(final_odom.pose.pose.position.x - GOAL_REAR_X, final_odom.pose.pose.position.y - GOAL_REAR_Y)
        self.assertLess(
            dist,
            GOAL_TOLERANCE_M,
            f"final /odom ({final_odom.pose.pose.position.x:.3f}, {final_odom.pose.pose.position.y:.3f}) "
            f"is {dist:.3f} m from rear goal ({GOAL_REAR_X}, {GOAL_REAR_Y})",
        )

        # RotationShimController commands in-place rotation (|vx| ~ 0, |wz| > 0) before LqrController
        # emits its first /vehkernel/lqr_debug sample for the rear-facing path.
        run_cmds = self.cmd_vel[cmd_start:]
        run_debug = self.lqr_debug[debug_start:]
        first_lqr_t = run_debug[0][0] if run_debug else math.inf
        shim_cmds = [
            (t, vx, wz)
            for (t, vx, wz) in run_cmds
            if t < first_lqr_t
            and abs(vx) < ROTATION_SHIM_MAX_VX_MPS
            and abs(wz) > ROTATION_SHIM_MIN_WZ_RADPS
        ]
        rear_metrics = _evaluate_lqr_samples(run_debug) if run_debug else None
        print(
            f"[Seam C LQR Rear] final=({final_odom.pose.pose.position.x:.3f}, "
            f"{final_odom.pose.pose.position.y:.3f}), dist={dist:.3f} m, "
            f"shim_cmds={len(shim_cmds)}, lqr_samples={len(run_debug)}, "
            f"lat_rms={rear_metrics['lateral_rms_m']:.4f} m"
            if rear_metrics
            else f"[Seam C LQR Rear] dist={dist:.3f} m, shim_cmds={len(shim_cmds)}",
            flush=True,
        )
        self.assertGreater(
            len(shim_cmds),
            0,
            f"expected RotationShimController in-place rotation before LqrController engaged "
            f"(total cmds={len(run_cmds)}, first_lqr_t={first_lqr_t})",
        )
        self.assertGreater(len(run_debug), 5, "expected LqrController debug samples after rotation shim handoff")
        self.assertTrue(self.status[-1].armed, "vehicle disarmed during rear goal")
        self.assertEqual(self.status[-1].mode, VehicleStatus.MODE_COMPANION)
        self.assertEqual(self.status[-1].setpoints_rejected, 0, "setpoints were rejected during rear goal")

    def test_04_collision_monitor_stops_cmd_vel(self) -> None:
        self.__class__.scan_range_m = CLEAR_SCAN_RANGE_M
        self.spin_for(0.2)

        cur_pose = self.odometry[-1].pose.pose
        cur_yaw = _yaw_from_quaternion(cur_pose.orientation.z, cur_pose.orientation.w)
        ahead_x = cur_pose.position.x + 3.0 * math.cos(cur_yaw)
        ahead_y = cur_pose.position.y + 3.0 * math.sin(cur_yaw)

        send_future = self.nav_client.send_goal_async(self._make_goal(ahead_x, ahead_y, yaw=cur_yaw))
        self.assertTrue(self.spin_until(send_future.done, 10.0), "send_goal (collision test) timed out")
        goal_handle = send_future.result()
        self.assertIsNotNone(goal_handle)
        self.assertTrue(goal_handle.accepted, "collision-test NavigateToPose goal was rejected")

        result_future = goal_handle.get_result_async()
        # Wait until the vehicle is actively driving forward with non-zero /cmd_vel.
        self.assertTrue(
            self.spin_until(
                lambda: bool(self.cmd_vel)
                and abs(self.cmd_vel[-1][1]) > 0.10
                and abs(self.odometry[-1].twist.twist.linear.x) > 0.08,
                15.0,
            ),
            f"vehicle never reached cruise speed before obstacle injection "
            f"(cmd={self.cmd_vel[-1] if self.cmd_vel else None}, vx={self.odometry[-1].twist.twist.linear.x:.3f})",
        )

        # Inject synthetic LaserScan obstacle inside FootprintStop (radius = 0.20 m).
        cmd_idx_before = len(self.cmd_vel)
        self.__class__.scan_range_m = OBSTACLE_SCAN_RANGE_M
        t_inject = time.monotonic()
        self._publish_sim_scan()

        stop_time: float | None = None

        def _is_cmd_vel_halted() -> bool:
            nonlocal stop_time
            for t_msg, vx, wz in self.cmd_vel[cmd_idx_before:]:
                if t_msg >= t_inject and abs(vx) < COLLISION_ZERO_TOL and abs(wz) < COLLISION_ZERO_TOL:
                    stop_time = t_msg
                    return True
            return False

        halted = self.spin_until(_is_cmd_vel_halted, 1.0)
        self.assertTrue(
            halted and stop_time is not None,
            f"collision_monitor did not zero /cmd_vel after obstacle injection "
            f"(scan_subs={self.scan_pub.get_subscription_count()}, "
            f"cm_states={self.cm_states[-5:]}, recent cmds={self.cmd_vel[-5:]})",
        )
        stop_latency_s = stop_time - t_inject

        # Confirm /cmd_vel stays zero while the obstacle remains inside FootprintStop.
        hold_idx = len(self.cmd_vel)
        self.spin_for(0.3)
        hold_cmds = self.cmd_vel[hold_idx:]
        self.assertTrue(bool(hold_cmds), "expected continued zero /cmd_vel messages while obstacle persists")
        for _, vx, wz in hold_cmds:
            self.assertLess(abs(vx), COLLISION_ZERO_TOL, f"non-zero vx={vx} while obstacle in FootprintStop")
            self.assertLess(abs(wz), COLLISION_ZERO_TOL, f"non-zero wz={wz} while obstacle in FootprintStop")

        print(
            f"[Seam C CollisionMonitor] stop_latency={stop_latency_s * 1000.0:.1f} ms "
            f"(limit={COLLISION_STOP_LATENCY_S * 1000.0:.0f} ms), hold_zero_cmds={len(hold_cmds)}",
            flush=True,
        )
        self.assertLessEqual(
            stop_latency_s,
            COLLISION_STOP_LATENCY_S,
            f"collision_monitor stop latency {stop_latency_s:.4f} s exceeded {COLLISION_STOP_LATENCY_S:.2f} s",
        )

        # Clean up: cancel the goal and restore clear scan.
        cancel_future = goal_handle.cancel_goal_async()
        self.spin_until(cancel_future.done, 5.0)
        self.spin_until(result_future.done, 5.0)
        self.__class__.scan_range_m = CLEAR_SCAN_RANGE_M
        self.spin_for(0.2)
