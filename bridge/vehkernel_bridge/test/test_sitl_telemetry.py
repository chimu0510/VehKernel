# SPDX-License-Identifier: GPL-3.0-or-later
# L5 test of the Bridge's raw calibration telemetry topics against SITL (ADR-0027, spec 0019).
#
# Verifies that /vehkernel/parameter_status, /vehkernel/mag, /vehkernel/wheel_encoders,
# and /vehkernel/manual_control_input (triggered via sim_gamepad) arrive from SITL with
# expected frames, units, and fields.
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time
import unittest

import launch
import launch.actions
import launch_testing.actions
import rclpy
from ament_index_python.packages import get_package_prefix
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import JointState, MagneticField
from vehkernel_msgs.msg import ManualControlInput, ParameterStatus, VehicleStatus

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


def send_sim_gamepad(udp_port: int) -> None:
    tools_link = Path(__file__).resolve().parents[3] / "tools" / "link"
    sys.path.insert(0, str(tools_link))
    from vklink.session import HostSession  # noqa: PLC0415

    session = HostSession()
    hello = session.make_hello()
    wire = session.make_sim_gamepad(
        True, sticks=(0.25, -0.5, 0.0, 0.75), triggers=(0.5, 0.0), buttons=0x1000
    )
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.settimeout(0.2)
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            sock.sendto(hello, ("127.0.0.1", udp_port))
            try:
                sock.recvfrom(4096)
                break
            except TimeoutError:
                continue
        sock.sendto(wire, ("127.0.0.1", udp_port))


@unittest.skipUnless(SITL and os.access(SITL, os.X_OK), SKIP_REASON)
class TestSitlTelemetry(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("sitl_telemetry_test")
        cls.executor = SingleThreadedExecutor()
        cls.executor.add_node(cls.node)
        cls.status: list[VehicleStatus] = []
        cls.param_status: list[ParameterStatus] = []
        cls.mag: list[MagneticField] = []
        cls.encoders: list[JointState] = []
        cls.manual_control: list[ManualControlInput] = []
        cls.processes: list[subprocess.Popen] = []

        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        cls.node.create_subscription(VehicleStatus, "vehkernel/vehicle_status", cls.status.append, reliable)
        cls.node.create_subscription(ParameterStatus, "vehkernel/parameter_status", cls.param_status.append, reliable)
        cls.node.create_subscription(MagneticField, "vehkernel/mag", cls.mag.append, qos_profile_sensor_data)
        cls.node.create_subscription(JointState, "vehkernel/wheel_encoders", cls.encoders.append,
                                     qos_profile_sensor_data)
        cls.node.create_subscription(ManualControlInput, "vehkernel/manual_control_input",
                                     cls.manual_control.append, qos_profile_sensor_data)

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

    def test_01_calibration_telemetry_arrives(self):
        # Trigger SITL's simulated gamepad before the Bridge takes the single UDP peer slot.
        send_sim_gamepad(UDP_PORT)
        bridge = os.path.join(get_package_prefix("vehkernel_bridge"), "lib", "vehkernel_bridge", "bridge")
        process = subprocess.Popen(
            [bridge, "--ros-args", "-p", "transport:=udp", "-p", f"udp_port:={UDP_PORT}"],
            start_new_session=True,
        )
        self.processes.append(process)

        self.assertTrue(self.spin_until(lambda: self.status, 30.0), "no /vehkernel/vehicle_status: no handshake")
        self.assertTrue(self.spin_until(lambda: self.param_status, 5.0), "no /vehkernel/parameter_status")
        self.assertTrue(self.spin_until(lambda: self.mag, 5.0), "no /vehkernel/mag")
        self.assertTrue(self.spin_until(lambda: self.encoders, 5.0), "no /vehkernel/wheel_encoders")
        self.assertTrue(self.spin_until(lambda: self.manual_control, 5.0), "no /vehkernel/manual_control_input")

        ps = self.param_status[-1]
        self.assertGreater(ps.parameter_count, 0)
        self.assertGreater(ps.sector_size, 0)
        self.assertFalse(ps.failed)

        mag = self.mag[-1]
        self.assertEqual(mag.header.frame_id, "base_link")
        field_norm = (mag.magnetic_field.x ** 2 + mag.magnetic_field.y ** 2 + mag.magnetic_field.z ** 2) ** 0.5
        # Earth's field in Tesla is roughly 20-70 uT (2e-5 to 7e-5 T); verify SI unit scaling.
        self.assertGreater(field_norm, 1.0e-6)
        self.assertLess(field_norm, 1.0e-3)

        enc = self.encoders[-1]
        self.assertEqual(enc.header.frame_id, "base_link")
        self.assertGreater(len(enc.name), 0)
        self.assertEqual(len(enc.name), len(enc.position))
        self.assertEqual(len(enc.name), len(enc.velocity))

        rc = self.manual_control[-1]
        self.assertEqual(rc.source, ManualControlInput.SOURCE_SIMULATED)
        self.assertTrue(rc.connected)
        self.assertAlmostEqual(rc.sticks[0], 0.25, places=3)
        self.assertAlmostEqual(rc.sticks[1], -0.5, places=3)
        self.assertAlmostEqual(rc.sticks[3], 0.75, places=3)
        self.assertAlmostEqual(rc.triggers[0], 0.5, places=2)
        self.assertEqual(rc.buttons, 0x1000)
