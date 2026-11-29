# SPDX-License-Identifier: GPL-3.0-or-later
"""L5 SITL + Bridge check for Ros2BridgeTransport and CalibrationSession."""

from __future__ import annotations

import os
import socket
import unittest

import launch
import launch.actions
import launch_ros.actions
import launch_testing.actions
import pytest

from vehkernel_calibrate.core.dag import StepState
from vehkernel_calibrate.core.session import (
    NOOP_TEST_STEP_ID,
    CalibrationSession,
    CancelStep,
    CommitResult,
    ConfirmPrompt,
    PreviewResult,
    PromptUser,
    StartStep,
    StepContext,
    StepStateChanged,
)
from vehkernel_calibrate.transport.ros2_bridge import Ros2BridgeTransport

SITL = os.environ.get("VK_SITL_EXECUTABLE", "")
SKIP_REASON = "VK_SITL_EXECUTABLE does not name a SITL executable: build the sitl preset and set it"


def _free_udp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


UDP_PORT = _free_udp_port()


@pytest.mark.launch_test
def generate_test_description():
    actions = []
    if SITL and os.access(SITL, os.X_OK):
        actions.append(
            launch.actions.ExecuteProcess(
                cmd=[SITL, "--duration", "0", "--udp", f"127.0.0.1:{UDP_PORT}"],
                name="sitl",
                output="screen",
            )
        )
        actions.append(
            launch_ros.actions.Node(
                package="vehkernel_bridge",
                executable="bridge",
                name="bridge",
                parameters=[{"transport": "udp", "udp_port": UDP_PORT}],
                output="screen",
            )
        )
    else:
        actions.append(launch.actions.ExecuteProcess(cmd=["sleep", "600"], name="no_sitl", output="screen"))
    actions.append(launch_testing.actions.ReadyToTest())
    return launch.LaunchDescription(actions)


class _PreviewOnlyGyroRunner:
    def on_start(self, ctx: StepContext, options) -> list:
        ctx.proposed_params = {"CAL_GYR_XOFF": 0.123, "CAL_GYR_YOFF": -0.045, "CAL_GYR_ZOFF": 0.067}
        ctx.ready_to_commit = True
        return [
            PreviewResult(step_id=ctx.step_id, proposed_params=dict(ctx.proposed_params), summary="Preview"),
        ]

    def on_prompt(self, ctx: StepContext, prompt_id: str, response: str) -> list:
        return []


@unittest.skipUnless(SITL and os.access(SITL, os.X_OK), SKIP_REASON)
class TestSitlRos2Bridge(unittest.TestCase):
    def test_param_read_flash_check_and_abort(self) -> None:
        transport = Ros2BridgeTransport()
        try:
            transport.connect(timeout_s=20.0)
            session = CalibrationSession(transport, flash_timeout_s=10.0)
            session.sync()

            before_params = transport.list_params()
            cal_before = {k: v for k, v in before_params.items() if k.startswith("CAL_")}
            self.assertIn("CAL_GYR_FP", cal_before)

            # 1. Full no-op lifecycle verifying parameter_status.unsaved == 0
            e1 = session.dispatch(StartStep(NOOP_TEST_STEP_ID))
            self.assertIsInstance(e1[0], PromptUser)
            e2 = session.dispatch(ConfirmPrompt(NOOP_TEST_STEP_ID, e1[0].prompt_id, "ok"))
            self.assertTrue(any(isinstance(e, PreviewResult) for e in e2))
            e3 = session.dispatch(CommitResult(NOOP_TEST_STEP_ID))
            self.assertIsInstance(e3[0], StepStateChanged)
            self.assertEqual(e3[0].new_state, StepState.VALID.value)

            # 2. Abort mid-step leaves every CAL_* unchanged
            session.register_runner("gyro_bias", _PreviewOnlyGyroRunner())
            e4 = session.dispatch(StartStep("gyro_bias"))
            self.assertTrue(any(isinstance(e, PreviewResult) for e in e4))
            session.dispatch(CancelStep("gyro_bias"))

            after_params = transport.list_params()
            cal_after = {k: v for k, v in after_params.items() if k.startswith("CAL_")}
            self.assertEqual(cal_before, cal_after)
        finally:
            transport.close()
