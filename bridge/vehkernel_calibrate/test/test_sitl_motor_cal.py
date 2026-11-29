# SPDX-License-Identifier: GPL-3.0-or-later
"""Seam C SITL end-to-end test for motor_id calibration routine (spec 0019)."""

from __future__ import annotations

import os
import signal
import socket
import subprocess
import time
import unittest
from pathlib import Path

from vehkernel_calibrate.core.dag import StepState
from vehkernel_calibrate.core.fingerprint import compute_all_mcu_fingerprints
from vehkernel_calibrate.core.session import (
    CalibrationSession,
    CommitResult,
    ConfirmPrompt,
    Error,
    PreviewResult,
    PromptUser,
    StartStep,
)
from vehkernel_calibrate.routines.motor import register_motor_routines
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


@unittest.skipUnless(SITL and os.access(SITL, os.X_OK), SKIP_REASON)
class TestSitlMotorCalibration(unittest.TestCase):
    def test_floor_auto_id_swapped_outputs_reversed_motor_and_encoder(self) -> None:
        port = _free_udp_port()
        msg_dir = (
            Path(os.environ["VK_MSG_PYTHON_DIR"])
            if os.environ.get("VK_MSG_PYTHON_DIR")
            else Path(SITL).resolve().parents[1] / "generated" / "schema" / "python"
        )
        sitl_proc = subprocess.Popen(
            [
                SITL,
                "--duration",
                "0",
                "--udp",
                f"127.0.0.1:{port}",
                "--swapped-outputs",
                "1:2",
                "--reversed-motor",
                "2",
                "--reversed-encoder",
                "1",
            ],
            start_new_session=True,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        transport = DirectLinkTransport(udp_host="127.0.0.1", udp_port=port, msg_dir=msg_dir)
        try:
            time.sleep(0.25)
            transport.connect(timeout_s=10.0)

            # Wait for board verification & actuator power settle.
            deadline = time.monotonic() + 5.0
            while time.monotonic() < deadline:
                try:
                    transport.set_mode("TEST")
                    break
                except (TimeoutError, RuntimeError):
                    time.sleep(0.1)
            else:
                self.fail("Could not switch SITL to TEST mode")

            # Pre-validate upstream IMU/trim fingerprints so motor_id is READY in the DAG.
            params = transport.list_params()
            fps = compute_all_mcu_fingerprints(params)
            for fp_name in ("CAL_GYR_FP", "CAL_ACC_FP", "CAL_TRIM_FP"):
                transport.set_param(fp_name, fps[fp_name])
            self.assertTrue(transport.wait_flash_saved(timeout_s=5.0))

            session = CalibrationSession(transport, flash_timeout_s=5.0)
            register_motor_routines(session)
            session.sync()
            self.assertEqual(session.dag.state("motor_id"), StepState.READY)

            events = session.dispatch(
                StartStep(
                    "motor_id",
                    options={"mode": "floor", "duty": 0.22, "duration_ms": 250},
                )
            )
            self.assertFalse(any(isinstance(e, Error) for e in events), f"motor_id failed: {events}")

            # 4WD prompts for front_left_front_right confirmation; outputs 1 and 2 were swapped.
            prompts = [e for e in events if isinstance(e, PromptUser)]
            if prompts:
                self.assertEqual(prompts[0].prompt_id, "confirm_front_rear")
                events = session.dispatch(ConfirmPrompt("motor_id", prompts[0].prompt_id, "2_1"))
                self.assertFalse(any(isinstance(e, Error) for e in events), f"confirm_front_rear failed: {events}")

            previews = [e for e in events if isinstance(e, PreviewResult)]
            self.assertEqual(len(previews), 1)
            proposed = previews[0].proposed_params
            # --swapped-outputs 1:2 routes MCU output 1 -> motor 2 and MCU output 2 -> motor 1.
            # With --reversed-motor 2 and --reversed-encoder 1, MCU output 1 sees the reversed motor
            # (MOT1_REV=1) and MCU output 2 sees the reversed encoder (MOT2_ENC_REV=1).
            self.assertEqual(proposed["WHL_LEFT_OUT"], 2)
            self.assertEqual(proposed["WHL_RIGHT_OUT"], 1)
            self.assertEqual(proposed["MOT1_REV"], 1)
            self.assertEqual(proposed["MOT2_REV"], 0)
            self.assertEqual(proposed["MOT1_ENC_REV"], 0)
            self.assertEqual(proposed["MOT2_ENC_REV"], 1)

            # Verify zero MCU mutations before CommitResult.
            mid_params = transport.list_params()
            self.assertEqual(mid_params["CAL_MOT_FP"], 0)
            self.assertEqual(mid_params["MOT1_REV"], 0)

            commit_events = session.dispatch(CommitResult("motor_id"))
            self.assertFalse(any(isinstance(e, Error) for e in commit_events), f"commit failed: {commit_events}")
            self.assertEqual(session.dag.state("motor_id"), StepState.VALID)

            after = transport.list_params()
            self.assertEqual(after["WHL_LEFT_OUT"], 2)
            self.assertEqual(after["WHL_RIGHT_OUT"], 1)
            self.assertEqual(after["MOT1_REV"], 1)
            self.assertEqual(after["MOT2_ENC_REV"], 1)
            self.assertNotEqual(after["CAL_MOT_FP"], 0)
        finally:
            transport.close()
            _stop(sitl_proc)
