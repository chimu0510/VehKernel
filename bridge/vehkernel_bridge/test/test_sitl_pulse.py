# SPDX-License-Identifier: GPL-3.0-or-later
# L5 test of the Bridge's /vehkernel/actuator_pulse service against SITL (ADR-0027, ADR-0030, spec 0019).
#
# Verifies:
# - Refused while disarmed or outside TEST mode or with invalid args.
# - Accepted in TEST mode while armed, and moves ONLY the requested wheel on /vehkernel/wheel_encoders.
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
from ament_index_python.packages import get_package_prefix
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool
from vehkernel_msgs.msg import VehicleStatus
from vehkernel_msgs.srv import ActuatorPulse, SetMode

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
class TestSitlPulse(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("sitl_pulse_test")
        cls.executor = SingleThreadedExecutor()
        cls.executor.add_node(cls.node)
        cls.status: list[VehicleStatus] = []
        cls.encoders: list[JointState] = []
        cls.processes: list[subprocess.Popen] = []

        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        cls.node.create_subscription(VehicleStatus, "vehkernel/vehicle_status", cls.status.append, reliable)
        cls.node.create_subscription(JointState, "vehkernel/wheel_encoders", cls.encoders.append,
                                     qos_profile_sensor_data)
        cls.set_mode = cls.node.create_client(SetMode, "vehkernel/set_mode")
        cls.arm = cls.node.create_client(SetBool, "vehkernel/arm")
        cls.estop = cls.node.create_client(SetBool, "vehkernel/emergency_stop")
        cls.pulse = cls.node.create_client(ActuatorPulse, "vehkernel/actuator_pulse")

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
        return False

    @classmethod
    def call(cls, client, request, timeout_s: float = 5.0):
        assert client.wait_for_service(timeout_sec=timeout_s)
        future = client.call_async(request)
        assert cls.spin_until(future.done, timeout_s)
        return future.result()

    def test_actuator_pulse_service(self):
        bridge_exe = os.path.join(get_package_prefix("vehkernel_bridge"), "lib", "vehkernel_bridge", "bridge")
        bridge = subprocess.Popen(
            [bridge_exe, "--ros-args", "-p", "transport:=udp", "-p", f"udp_port:={UDP_PORT}"],
            start_new_session=True,
        )
        self.processes.append(bridge)

        # Wait until connected and vehicle_status + wheel_encoders arrive and power settles.
        self.assertTrue(
            self.spin_until(
                lambda: len(self.status) > 0 and len(self.encoders) > 0
                and self.status[-1].actuator_power == VehicleStatus.ACTUATOR_POWER_POWERED,
                15.0,
            ),
            "Bridge did not connect or SITL did not settle",
        )

        # 1. Refused when not in TEST mode (STANDBY).
        res = self.call(self.pulse, ActuatorPulse.Request(output_index=1, duty=0.2, duration_ms=200))
        self.assertFalse(res.accepted)

        # 2. Switch to TEST mode, still disarmed -> refused.
        mode_res = self.call(self.set_mode, SetMode.Request(mode_name="TEST"))
        self.assertTrue(mode_res.accepted, mode_res.reason)
        self.assertTrue(self.spin_until(lambda: self.status[-1].mode == VehicleStatus.MODE_TEST, 5.0))
        res = self.call(self.pulse, ActuatorPulse.Request(output_index=1, duty=0.2, duration_ms=200))
        self.assertFalse(res.accepted)

        # 3. Arm -> invalid args refused, valid pulse accepted and moves only wheel 1.
        arm_res = self.call(self.arm, SetBool.Request(data=True))
        self.assertTrue(arm_res.success, arm_res.message)
        self.assertTrue(self.spin_until(lambda: self.status[-1].armed, 5.0))

        bad_idx = self.call(self.pulse, ActuatorPulse.Request(output_index=0, duty=0.2, duration_ms=200))
        self.assertFalse(bad_idx.accepted)
        bad_duty = self.call(self.pulse, ActuatorPulse.Request(output_index=1, duty=float("nan"), duration_ms=200))
        self.assertFalse(bad_duty.accepted)

        start_pos = list(self.encoders[-1].position)
        ok = self.call(self.pulse, ActuatorPulse.Request(output_index=1, duty=0.2, duration_ms=200))
        self.assertTrue(ok.accepted, ok.message)

        # Spin 0.35 s for the 200 ms pulse to finish.
        self.spin_until(lambda: False, 0.35)
        end_pos = list(self.encoders[-1].position)
        deltas = [abs(end_pos[i] - start_pos[i]) for i in range(4)]
        self.assertGreater(deltas[0], 0.05)
        for i in range(1, 4):
            self.assertLess(deltas[i], 1e-3, f"wheel {i + 1} moved unexpectedly: {deltas}")

        # 4. E-stop engaged -> refused.
        estop_res = self.call(self.estop, SetBool.Request(data=True))
        self.assertTrue(estop_res.success, estop_res.message)
        self.assertTrue(self.spin_until(lambda: self.status[-1].emergency_stop, 5.0))
        res = self.call(self.pulse, ActuatorPulse.Request(output_index=1, duty=0.2, duration_ms=200))
        self.assertFalse(res.accepted)
