# SPDX-License-Identifier: GPL-3.0-or-later
"""Seam C SITL end-to-end tests for mag_3d and radio_rc over DirectLinkTransport."""

from __future__ import annotations

import os
import signal
import subprocess
import sys
import time
import unittest
from pathlib import Path

_REPO = Path(__file__).resolve().parents[3]
for _extra in (_REPO / "test" / "sitl", _REPO / "tools" / "link"):
    if _extra.is_dir() and str(_extra) not in sys.path:
        sys.path.insert(0, str(_extra))

from sitl_support import free_udp_port  # noqa: E402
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
from vehkernel_calibrate.routines.mag_rc import register_mag_rc_routines  # noqa: E402
from vehkernel_calibrate.transport.direct_link import DirectLinkTransport  # noqa: E402
from vklink.enums import ArmingResult  # noqa: E402

SITL = os.environ.get("VK_SITL_EXECUTABLE", "")
SKIP_REASON = "VK_SITL_EXECUTABLE does not name a SITL executable: build the sitl preset and set it"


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


def _wait_arming_check(
    transport: DirectLinkTransport,
    bit_index: int,
    expected_failing: bool,
    timeout_s: float = 3.0,
) -> bool:
    mask = 1 << bit_index
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        transport.poll(0.05)
        stats = transport._monitor.topics.get(("arming_checks", 0))
        if stats is not None and stats.latest is not None:
            is_failing = bool(stats.latest.failing & mask)
            is_skipped = bool(stats.latest.skipped & mask)
            if not is_skipped and is_failing == expected_failing:
                return True
    return False


@unittest.skipUnless(SITL and os.access(SITL, os.X_OK), SKIP_REASON)
class TestSitlMagRcCalibration(unittest.TestCase):
    def test_mag_3d_recovers_sitl_offset_scale_and_passes_arm_check(self) -> None:
        link_port = free_udp_port()
        ctrl_port = free_udp_port()
        msg_dir = (
            Path(os.environ["VK_MSG_PYTHON_DIR"])
            if os.environ.get("VK_MSG_PYTHON_DIR")
            else Path(SITL).resolve().parents[1] / "generated" / "schema" / "python"
        )

        mag_offset = (12.0, -8.0, 5.0)
        mag_scale = (1.12, 0.90, 1.02)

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
                str(ctrl_port),
                "--mag-offset",
                ",".join(str(v) for v in mag_offset),
                "--mag-scale",
                ",".join(str(v) for v in mag_scale),
            ],
            start_new_session=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )
        transport = DirectLinkTransport(udp_host="127.0.0.1", udp_port=link_port, msg_dir=msg_dir)
        try:
            sitl_proc.stdout.readline()
            sitl_proc.stdout.readline()
            transport.connect(timeout_s=10.0)

            # Enable COM_ARM_CHECK CAL_MAG (bit 2 = 4)
            transport.set_param("COM_ARM_CHECK", 1 | 4)
            self.assertTrue(
                _wait_arming_check(transport, int(ArmingResult.MAG_NOT_CALIBRATED), expected_failing=True),
                "Expected MAG_NOT_CALIBRATED to fail before mag_3d calibration",
            )

            session = CalibrationSession(transport, flash_timeout_s=5.0)
            register_mag_rc_routines(session)
            session.sync()

            e1 = session.dispatch(StartStep("mag_3d", options={"collect_duration_s": 0.1}))
            self.assertIsInstance(e1[0], PromptUser)

            poses = [
                (roll, pitch, yaw)
                for yaw in (0.0, 90.0, 180.0, 270.0)
                for roll, pitch in ((0.0, 0.0), (180.0, 0.0), (90.0, 45.0), (-90.0, -45.0))
            ]
            with StillPoseClient("127.0.0.1", ctrl_port) as client:
                for roll, pitch, yaw in poses:
                    client.set_pose(roll, pitch, yaw)
                    # Drain stale samples from previous pose then collect at new pose
                    for _ in range(3):
                        transport.poll(0.02)
                    deadline = time.monotonic() + 0.12
                    while time.monotonic() < deadline:
                        transport.poll(0.02)

            e2 = session.dispatch(ConfirmPrompt("mag_3d", e1[0].prompt_id, "ok"))
            self.assertFalse(any(isinstance(e, Error) for e in e2), f"mag_3d failed: {e2}")
            self.assertTrue(any(isinstance(e, PreviewResult) for e in e2))

            e3 = session.dispatch(CommitResult("mag_3d"))
            self.assertFalse(any(isinstance(e, Error) for e in e3), f"mag_3d commit failed: {e3}")
            self.assertEqual(session.dag.state("mag_3d"), StepState.VALID)

            params = transport.list_params()
            self.assertAlmostEqual(params["CAL_MAG_XOFF"], mag_offset[0], delta=2.0)
            self.assertAlmostEqual(params["CAL_MAG_YOFF"], mag_offset[1], delta=2.0)
            self.assertAlmostEqual(params["CAL_MAG_ZOFF"], mag_offset[2], delta=2.0)

            mean_s = sum(mag_scale) / 3.0
            self.assertAlmostEqual(params["CAL_MAG_XSCALE"], mean_s / mag_scale[0], delta=0.05)
            self.assertAlmostEqual(params["CAL_MAG_YSCALE"], mean_s / mag_scale[1], delta=0.05)
            self.assertAlmostEqual(params["CAL_MAG_ZSCALE"], mean_s / mag_scale[2], delta=0.05)
            self.assertGreater(params["CAL_MAG_FP"], 0)

            self.assertTrue(
                _wait_arming_check(transport, int(ArmingResult.MAG_NOT_CALIBRATED), expected_failing=False),
                "Expected MAG_NOT_CALIBRATED to pass after mag_3d calibration",
            )
        finally:
            transport.close()
            _stop(sitl_proc)

    def test_radio_rc_calibrates_via_sim_gamepad_and_passes_arm_check(self) -> None:
        link_port = free_udp_port()
        msg_dir = (
            Path(os.environ["VK_MSG_PYTHON_DIR"])
            if os.environ.get("VK_MSG_PYTHON_DIR")
            else Path(SITL).resolve().parents[1] / "generated" / "schema" / "python"
        )

        sitl_proc = subprocess.Popen(
            [SITL, "--duration", "0", "--udp", f"127.0.0.1:{link_port}"],
            start_new_session=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )
        transport = DirectLinkTransport(udp_host="127.0.0.1", udp_port=link_port, msg_dir=msg_dir)
        try:
            sitl_proc.stdout.readline()
            transport.connect(timeout_s=10.0)

            # Enable COM_ARM_CHECK CAL_RC (bit 4 = 16)
            transport.set_param("COM_ARM_CHECK", 1 | 16)
            self.assertTrue(
                _wait_arming_check(transport, int(ArmingResult.RC_NOT_CALIBRATED), expected_failing=True),
                "Expected RC_NOT_CALIBRATED to fail before radio_rc calibration",
            )

            session = CalibrationSession(transport, flash_timeout_s=5.0)
            register_mag_rc_routines(session)
            session.sync()

            def send_sticks_for(sticks: tuple[float, float, float, float], duration_s: float) -> None:
                end = time.monotonic() + duration_s
                while time.monotonic() < end:
                    transport._monitor.sim_gamepad(True, sticks, buttons=0)
                    transport.poll(0.03)

            opts = {
                "centre_duration_s": 0.05,
                "sweep_duration_s": 0.05,
                "map_duration_s": 0.05,
            }
            e1 = session.dispatch(StartStep("radio_rc", options=opts))
            self.assertIsInstance(e1[0], PromptUser)
            self.assertEqual(e1[0].prompt_id, "rc_centre")

            # Stage 1: centred with small trim offsets
            trims = (0.03, -0.04, 0.02, -0.01)
            send_sticks_for(trims, 0.3)
            e2 = session.dispatch(ConfirmPrompt("radio_rc", "rc_centre", "ok"))
            self.assertFalse(any(isinstance(e, Error) for e in e2), f"rc_centre failed: {e2}")

            # Stage 2: sweep all 4 axes min/max
            send_sticks_for((-0.90, -0.95, -0.85, -0.88), 0.15)
            send_sticks_for((0.92, 0.85, 0.95, 0.86), 0.15)
            send_sticks_for(trims, 0.1)
            e3 = session.dispatch(ConfirmPrompt("radio_rc", "rc_sweep", "ok"))
            self.assertFalse(any(isinstance(e, Error) for e in e3), f"rc_sweep failed: {e3}")

            # Stage 3a: push forward on axis 2 (reversed)
            send_sticks_for((trims[0], -0.85, trims[2], trims[3]), 0.2)
            e4 = session.dispatch(ConfirmPrompt("radio_rc", "rc_forward", "ok"))
            self.assertFalse(any(isinstance(e, Error) for e in e4), f"rc_forward failed: {e4}")

            # Stage 3b: push right on axis 3 (normal)
            send_sticks_for((trims[0], trims[1], 0.88, trims[3]), 0.2)
            e5 = session.dispatch(ConfirmPrompt("radio_rc", "rc_right", "ok"))
            self.assertFalse(any(isinstance(e, Error) for e in e5), f"rc_right failed: {e5}")
            self.assertTrue(any(isinstance(e, PreviewResult) for e in e5))

            e6 = session.dispatch(CommitResult("radio_rc"))
            self.assertFalse(any(isinstance(e, Error) for e in e6), f"radio_rc commit failed: {e6}")
            self.assertEqual(session.dag.state("radio_rc"), StepState.VALID)

            params = transport.list_params()
            self.assertEqual(params["RC_MAP_VX"], 2)
            self.assertEqual(params["RC2_REV"], 1)
            self.assertEqual(params["RC_MAP_YAW"], 3)
            self.assertEqual(params["RC3_REV"], 0)
            self.assertAlmostEqual(params["RC2_TRIM"], trims[1], delta=0.02)
            self.assertAlmostEqual(params["RC2_MIN"], -0.95, delta=0.05)
            self.assertAlmostEqual(params["RC2_MAX"], 0.85, delta=0.05)
            self.assertGreater(params["CAL_RC_FP"], 0)

            self.assertTrue(
                _wait_arming_check(transport, int(ArmingResult.RC_NOT_CALIBRATED), expected_failing=False),
                "Expected RC_NOT_CALIBRATED to pass after radio_rc calibration",
            )
        finally:
            transport.close()
            _stop(sitl_proc)
