# SPDX-License-Identifier: GPL-3.0-or-later
"""Seam C SITL end-to-end tests for IMU calibration routines (spec 0019)."""

from __future__ import annotations

import os
import signal
import socket
import subprocess
import sys
import time
import unittest
from pathlib import Path

_REPO = Path(__file__).resolve().parents[3]
for _extra in (_REPO / "test" / "sitl", _REPO / "tools" / "link"):
    if _extra.is_dir() and str(_extra) not in sys.path:
        sys.path.insert(0, str(_extra))

from still_poses import StillPoseClient  # noqa: E402
from vehkernel_calibrate.core.dag import StepState  # noqa: E402
from vehkernel_calibrate.core.session import (  # noqa: E402
    CalibrationSession,
    CommitResult,
    ConfirmPrompt,
    Error,
    PreviewResult,
    PromptUser,
    StartStep,
)
from vehkernel_calibrate.routines.imu import register_imu_routines  # noqa: E402
from vehkernel_calibrate.transport.direct_link import DirectLinkTransport  # noqa: E402
from vklink.enums import Mode  # noqa: E402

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
class TestSitlImuCalibration(unittest.TestCase):
    def test_end_to_end_imu_calibration_and_arm_check(self) -> None:
        link_port = _free_udp_port()
        sim_ctrl_port = _free_udp_port()
        msg_dir = (
            Path(os.environ["VK_MSG_PYTHON_DIR"])
            if os.environ.get("VK_MSG_PYTHON_DIR")
            else Path(SITL).resolve().parents[1] / "generated" / "schema" / "python"
        )

        gyro_offset = (0.04, -0.025, 0.03)
        accel_offset = (0.25, -0.18, 0.35)
        accel_scale = (1.02, 0.98, 1.01)
        board_tilt = (2.0, -2.5, 3.5)

        sitl_proc = subprocess.Popen(
            [
                SITL,
                "--duration",
                "0",
                "--udp",
                f"127.0.0.1:{link_port}",
                "--motion",
                "still_poses",
                "--sim-ctrl-port",
                str(sim_ctrl_port),
                "--gyro-offset",
                ",".join(str(v) for v in gyro_offset),
                "--accel-offset",
                ",".join(str(v) for v in accel_offset),
                "--accel-scale",
                ",".join(str(v) for v in accel_scale),
                "--board-tilt",
                ",".join(str(v) for v in board_tilt),
            ],
            start_new_session=True,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        transport = DirectLinkTransport(udp_host="127.0.0.1", udp_port=link_port, msg_dir=msg_dir)
        try:
            time.sleep(0.2)
            transport.connect(timeout_s=10.0)
            assert transport._monitor is not None

            # Wait for IMU verification / startup settle, then enter TEST mode and enable CAL_IMU arm check (bit 1 = 2).
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline:
                mode_reply = transport._monitor.request_mode(Mode.TEST, 1.0)
                if mode_reply is not None and not mode_reply.refused:
                    break
                time.sleep(0.1)
            else:
                self.fail("Could not switch SITL to TEST mode")

            transport.set_param("COM_ARM_CHECK", 2)
            self.assertTrue(transport.wait_flash_saved(timeout_s=5.0))

            # Before calibration: arming must be refused for CAL_IMU.
            arm_before = transport._monitor.request_arming(True, 2.0)
            self.assertIsNotNone(arm_before)
            assert arm_before is not None
            self.assertTrue(arm_before.refused)

            session = CalibrationSession(transport, flash_timeout_s=5.0)
            register_imu_routines(session)
            session.sync()

            with StillPoseClient(port=sim_ctrl_port) as pose_client:
                pose_client.set_pose(0.0, 0.0, 0.0)

                # 1. gyro_bias
                e_gyr = session.dispatch(StartStep("gyro_bias", options={"sample_count": 40, "settle_s": 0.1}))
                self.assertFalse(any(isinstance(e, Error) for e in e_gyr), f"gyro_bias failed: {e_gyr}")
                self.assertTrue(any(isinstance(e, PreviewResult) for e in e_gyr))
                e_gyr_commit = session.dispatch(CommitResult("gyro_bias"))
                self.assertFalse(any(isinstance(e, Error) for e in e_gyr_commit))
                self.assertEqual(session.dag.state("gyro_bias"), StepState.VALID)

                # 2. accel_6face through still_poses
                six_faces = (
                    ("level", (0.0, 0.0, 0.0)),
                    ("back", (180.0, 0.0, 0.0)),
                    ("nose_down", (0.0, -90.0, 0.0)),
                    ("nose_up", (0.0, 90.0, 0.0)),
                    ("right", (90.0, 0.0, 0.0)),
                    ("left", (-90.0, 0.0, 0.0)),
                )
                e_acc = session.dispatch(StartStep("accel_6face", options={"samples_per_pose": 25, "settle_s": 0.1}))
                prompts = [e for e in e_acc if isinstance(e, PromptUser)]
                self.assertEqual(len(prompts), 1)
                prompt = prompts[0]
                for _name, (r, p, y) in six_faces:
                    pose_client.set_pose(r, p, y)
                    evs = session.dispatch(ConfirmPrompt("accel_6face", prompt.prompt_id, "ok"))
                    self.assertFalse(any(isinstance(e, Error) for e in evs), f"accel_6face error: {evs}")
                    next_prompts = [e for e in evs if isinstance(e, PromptUser)]
                    if next_prompts:
                        prompt = next_prompts[0]
                    else:
                        self.assertTrue(any(isinstance(e, PreviewResult) for e in evs))
                e_acc_commit = session.dispatch(CommitResult("accel_6face"))
                self.assertFalse(any(isinstance(e, Error) for e in e_acc_commit))
                self.assertEqual(session.dag.state("accel_6face"), StepState.VALID)

                # 3. board_alignment (level + nose_down >= 30 deg)
                pose_client.set_pose(0.0, 0.0, 0.0)
                e_ba1 = session.dispatch(
                    StartStep("board_alignment", options={"samples_per_pose": 25, "settle_s": 0.1})
                )
                p_lvl = [e for e in e_ba1 if isinstance(e, PromptUser)][0]
                e_ba2 = session.dispatch(ConfirmPrompt("board_alignment", p_lvl.prompt_id, "ok"))
                self.assertFalse(any(isinstance(e, Error) for e in e_ba2), f"board_alignment level error: {e_ba2}")
                p_nd = [e for e in e_ba2 if isinstance(e, PromptUser)][0]

                pose_client.set_pose(0.0, -45.0, 0.0)
                e_ba3 = session.dispatch(ConfirmPrompt("board_alignment", p_nd.prompt_id, "ok"))
                self.assertFalse(any(isinstance(e, Error) for e in e_ba3), f"board_alignment TRIAD error: {e_ba3}")
                self.assertTrue(any(isinstance(e, PreviewResult) for e in e_ba3))
                e_ba_commit = session.dispatch(CommitResult("board_alignment"))
                self.assertFalse(any(isinstance(e, Error) for e in e_ba_commit))
                self.assertEqual(session.dag.state("board_alignment"), StepState.VALID)

            # Verify recovered parameters on MCU
            params = transport.list_params()
            self.assertAlmostEqual(float(params["CAL_GYR_XOFF"]), gyro_offset[0], delta=0.008)
            self.assertAlmostEqual(float(params["CAL_GYR_YOFF"]), gyro_offset[1], delta=0.008)
            self.assertAlmostEqual(float(params["CAL_GYR_ZOFF"]), gyro_offset[2], delta=0.008)

            self.assertAlmostEqual(float(params["CAL_ACC_XOFF"]), accel_offset[0], delta=0.06)
            self.assertAlmostEqual(float(params["CAL_ACC_YOFF"]), accel_offset[1], delta=0.06)
            self.assertAlmostEqual(float(params["CAL_ACC_ZOFF"]), accel_offset[2], delta=0.06)
            self.assertAlmostEqual(float(params["CAL_ACC_XSCALE"]), 1.0 / accel_scale[0], delta=0.01)
            self.assertAlmostEqual(float(params["CAL_ACC_YSCALE"]), 1.0 / accel_scale[1], delta=0.01)
            self.assertAlmostEqual(float(params["CAL_ACC_ZSCALE"]), 1.0 / accel_scale[2], delta=0.01)

            self.assertAlmostEqual(float(params["SENS_TRIM_ROLL"]), board_tilt[0], delta=0.6)
            self.assertAlmostEqual(float(params["SENS_TRIM_PITCH"]), board_tilt[1], delta=0.6)
            self.assertAlmostEqual(float(params["SENS_TRIM_YAW"]), board_tilt[2], delta=0.8)

            # After calibration: arming must pass!
            arm_after = transport._monitor.request_arming(True, 2.0)
            self.assertIsNotNone(arm_after)
            assert arm_after is not None
            self.assertFalse(arm_after.refused, f"Expected arming to pass after IMU cal, got {arm_after.reason_text}")
            disarm_reply = transport._monitor.request_arming(False, 2.0)
            self.assertIsNotNone(disarm_reply)

            # Changing SENS_BOARD_ROT must invalidate CAL_*_FP and reject arming again!
            transport.set_param("SENS_BOARD_ROT", 2)
            time.sleep(0.2)
            arm_stale = transport._monitor.request_arming(True, 2.0)
            self.assertIsNotNone(arm_stale)
            assert arm_stale is not None
            self.assertTrue(arm_stale.refused)
        finally:
            transport.close()
            _stop(sitl_proc)
