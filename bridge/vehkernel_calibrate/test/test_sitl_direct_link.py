# SPDX-License-Identifier: GPL-3.0-or-later
"""L3 SITL check for DirectLinkTransport and CalibrationSession."""

from __future__ import annotations

import os
import signal
import socket
import subprocess
import time
import unittest
from pathlib import Path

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
from vehkernel_calibrate.transport.direct_link import DirectLinkTransport

SITL = os.environ.get("VK_SITL_EXECUTABLE", "")
SKIP_REASON = "VK_SITL_EXECUTABLE does not name a SITL executable: build the sitl preset and set it"


def _free_udp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


def _stop(process: subprocess.Popen) -> None:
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
class TestSitlDirectLink(unittest.TestCase):
    def test_noop_commit_and_abort_leave_cal_unchanged(self) -> None:
        port = _free_udp_port()
        msg_dir = (
            Path(os.environ["VK_MSG_PYTHON_DIR"])
            if os.environ.get("VK_MSG_PYTHON_DIR")
            else Path(SITL).resolve().parents[1] / "generated" / "schema" / "python"
        )
        sitl_proc = subprocess.Popen(
            [SITL, "--duration", "0", "--udp", f"127.0.0.1:{port}"],
            start_new_session=True,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        transport = DirectLinkTransport(udp_host="127.0.0.1", udp_port=port, msg_dir=msg_dir)
        try:
            time.sleep(0.2)
            transport.connect(timeout_s=10.0)
            session = CalibrationSession(transport, flash_timeout_s=5.0)
            session.sync()

            before_params = transport.list_params()
            cal_before = {k: v for k, v in before_params.items() if k.startswith("CAL_")}
            self.assertIn("CAL_GYR_FP", cal_before)

            # 1. Full no-op lifecycle including parameter_status.unsaved == 0 check
            e1 = session.dispatch(StartStep(NOOP_TEST_STEP_ID))
            self.assertIsInstance(e1[0], PromptUser)
            e2 = session.dispatch(ConfirmPrompt(NOOP_TEST_STEP_ID, e1[0].prompt_id, "ok"))
            self.assertTrue(any(isinstance(e, PreviewResult) for e in e2))
            e3 = session.dispatch(CommitResult(NOOP_TEST_STEP_ID))
            self.assertIsInstance(e3[0], StepStateChanged)
            self.assertEqual(e3[0].new_state, StepState.VALID.value)

            # 2. Start a step that proposes CAL_GYR_* changes, then abort via CancelStep
            session.register_runner("gyro_bias", _PreviewOnlyGyroRunner())
            e4 = session.dispatch(StartStep("gyro_bias"))
            self.assertTrue(any(isinstance(e, PreviewResult) for e in e4))
            session.dispatch(CancelStep("gyro_bias"))

            after_params = transport.list_params()
            cal_after = {k: v for k, v in after_params.items() if k.startswith("CAL_")}
            self.assertEqual(cal_before, cal_after)
        finally:
            transport.close()
            _stop(sitl_proc)
