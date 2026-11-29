# SPDX-License-Identifier: GPL-3.0-or-later
# L5 test of MCU parameter exposure over ROS2 against SITL (ADR-0012, spec 0019).
#
# SITL and the Bridge on UDP:
# - MCU parameters are listed and declared on ROS2 after handshake, with type,
#   range, and description from params.json.
# - Reading an MCU parameter returns its current value.
# - Setting a valid value succeeds and persists on the MCU (verified by killing
#   the first Bridge and reading it back through a second Bridge).
# - Setting an out-of-range value is refused with a clear reason through ROS2.
import os
import signal
import socket
import subprocess
import time
import unittest

import launch
import launch.actions
import launch_testing.actions
import rclpy
from rcl_interfaces.msg import ParameterType, ParameterValue
from rcl_interfaces.srv import DescribeParameters, GetParameters, ListParameters, SetParameters
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from vehkernel_msgs.msg import VehicleStatus

SITL = os.environ.get("VK_SITL_EXECUTABLE", "")
SKIP_REASON = "VK_SITL_EXECUTABLE does not name a SITL executable: build the sitl preset and set it"


def free_udp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


UDP_PORT = free_udp_port()


def generate_test_description():
    actions = []
    if SITL and os.access(SITL, os.X_OK):
        actions.append(launch.actions.ExecuteProcess(
            cmd=[SITL, "--duration", "0", "--udp", f"127.0.0.1:{UDP_PORT}"], name="sitl", output="screen"))
    else:
        actions.append(launch.actions.ExecuteProcess(cmd=["sleep", "600"], name="no_sitl", output="screen"))
    actions.append(launch_testing.actions.ReadyToTest())
    return launch.LaunchDescription(actions)


def stop(process: subprocess.Popen) -> None:
    if process.poll() is not None:
        return
    for sig, wait_s in ((signal.SIGINT, 5.0), (signal.SIGKILL, 5.0)):
        try:
            os.killpg(process.pid, sig)
            process.wait(timeout=wait_s)
            return
        except ProcessLookupError:
            return
        except subprocess.TimeoutExpired:
            continue


@unittest.skipUnless(SITL and os.access(SITL, os.X_OK), SKIP_REASON)
class TestSitlParams(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from ament_index_python.packages import get_package_prefix
        rclpy.init()
        cls.node = rclpy.create_node("sitl_params_test")
        cls.executor = SingleThreadedExecutor()
        cls.executor.add_node(cls.node)
        cls.status: list[VehicleStatus] = []
        cls.processes: list[subprocess.Popen] = []
        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        cls.node.create_subscription(VehicleStatus, "vehkernel/vehicle_status", cls.status.append, reliable)
        cls.list_params = cls.node.create_client(ListParameters, "/bridge/list_parameters")
        cls.get_params = cls.node.create_client(GetParameters, "/bridge/get_parameters")
        cls.set_params = cls.node.create_client(SetParameters, "/bridge/set_parameters")
        cls.describe_params = cls.node.create_client(DescribeParameters, "/bridge/describe_parameters")
        cls.bridge_exe = os.path.join(get_package_prefix("vehkernel_bridge"), "lib", "vehkernel_bridge", "bridge")

    @classmethod
    def tearDownClass(cls):
        for process in cls.processes:
            stop(process)
        cls.executor.remove_node(cls.node)
        cls.node.destroy_node()
        rclpy.shutdown()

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

    @classmethod
    def start_bridge(cls) -> subprocess.Popen:
        process = subprocess.Popen(
            [cls.bridge_exe, "--ros-args", "-p", "transport:=udp", "-p", f"udp_port:={UDP_PORT}"],
            start_new_session=True,
        )
        cls.processes.append(process)
        return process

    def wait_for_mcu_params(self) -> list[str]:
        self.assertTrue(self.spin_until(lambda: self.status, 30.0), "no /vehkernel/vehicle_status: no handshake")
        names: list[str] = []

        def listed() -> bool:
            nonlocal names
            res = self.call(self.list_params, ListParameters.Request())
            names = list(res.result.names)
            return "COM_SP_TIMEOUT" in names and "COM_ARM_CHECK" in names

        self.assertTrue(self.spin_until(listed, 15.0), f"MCU parameters not declared; saw: {names}")
        return names

    def test_01_read_describe_set_and_persist(self):
        bridge1 = self.start_bridge()
        self.wait_for_mcu_params()

        # Describe COM_SP_TIMEOUT and COM_ARM_CHECK to verify metadata from params.json.
        desc = self.call(self.describe_params, DescribeParameters.Request(names=["COM_SP_TIMEOUT", "COM_ARM_CHECK"]))
        self.assertEqual(len(desc.descriptors), 2)
        self.assertEqual(desc.descriptors[0].type, ParameterType.PARAMETER_DOUBLE)
        self.assertTrue(desc.descriptors[0].description)
        self.assertTrue(desc.descriptors[0].floating_point_range)
        self.assertEqual(desc.descriptors[1].type, ParameterType.PARAMETER_INTEGER)
        self.assertTrue(desc.descriptors[1].description)
        self.assertTrue(desc.descriptors[1].integer_range)

        # Read COM_SP_TIMEOUT.
        got = self.call(self.get_params, GetParameters.Request(names=["COM_SP_TIMEOUT"]))
        self.assertEqual(got.values[0].type, ParameterType.PARAMETER_DOUBLE)
        self.assertGreater(got.values[0].double_value, 0.0)

        # Set a valid value on COM_SP_TIMEOUT.
        from rcl_interfaces.msg import Parameter
        new_val = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=1.25)
        set_res = self.call(self.set_params, SetParameters.Request(parameters=[
            Parameter(name="COM_SP_TIMEOUT", value=new_val),
        ]))
        self.assertTrue(set_res.results[0].successful, f"valid set failed: {set_res.results[0].reason}")

        # Out-of-range set must be refused with a clear reason.
        bad_val = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=999.0)
        bad_res = self.call(self.set_params, SetParameters.Request(parameters=[
            Parameter(name="COM_SP_TIMEOUT", value=bad_val),
        ]))
        self.assertFalse(bad_res.results[0].successful)
        self.assertTrue(bad_res.results[0].reason, "rejection reason must not be empty")

        # Kill the first Bridge and start a second one to verify persistence on the MCU.
        os.killpg(bridge1.pid, signal.SIGKILL)
        bridge1.wait(timeout=10)
        self.status.clear()
        self.start_bridge()
        self.wait_for_mcu_params()

        got_after = self.call(self.get_params, GetParameters.Request(names=["COM_SP_TIMEOUT"]))
        self.assertAlmostEqual(got_after.values[0].double_value, 1.25, places=3)
