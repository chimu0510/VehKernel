#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""L3 SITL actuator_pulse test (ADR-0018, ADR-0030, spec 0019).

Connects to SITL over UDP, enters TEST mode, arms, and pulses each output
(1..4) in turn using actuator_pulse:
- Verifies that ONLY the requested output has non-zero duty and ONLY that wheel
  moves on wheel_encoders.
- Verifies that a 600 ms pulse completes without tripping the 0.5 s
  COM_SP_TIMEOUT, and that COM_SP_TIMEOUT disarms after the pulse ends.
"""

from __future__ import annotations

import argparse
import subprocess
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools" / "link"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from check_actuators import SETTLED_S, VERIFIED_S, Vehicle  # noqa: E402
from check_attitude import free_udp_port  # noqa: E402
from vklink.session import DISARM_REASONS, MODES  # noqa: E402

REPLY_S = 3.0
TEST = next(number for number, name in MODES.items() if name == "TEST")
REASON = {name: number for number, name in DISARM_REASONS.items()}


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sitl", type=Path, help="path to vehkernel-sitl")
    parser.add_argument("--msg-dir", type=Path, required=True, help="generated Python messages")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    port = free_udp_port()
    sitl = subprocess.Popen(
        [str(args.sitl), "--duration", "0", "--udp", f"127.0.0.1:{port}"],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.PIPE,
        text=True,
    )
    vehicle = Vehicle(args, port)
    try:
        if not vehicle.connect():
            raise RuntimeError("handshake failed")
        deadline = time.monotonic() + VERIFIED_S
        while time.monotonic() < deadline:
            st = vehicle.status()
            if st is not None and st.board_verified:
                break
            vehicle.monitor.run(0.2)
        else:
            raise RuntimeError("board did not verify in time")
        vehicle.monitor.run(SETTLED_S)

        mode_reply = vehicle.monitor.request_mode(TEST, REPLY_S)
        if mode_reply is None or mode_reply.refused:
            raise RuntimeError("TEST mode refused")
        arm_reply = vehicle.monitor.request_arming(True, REPLY_S)
        if arm_reply is None or arm_reply.refused:
            raise RuntimeError(f"arming in TEST refused: {arm_reply}")

        pulse_cls = vehicle.monitor.messages.BY_NAME["actuator_pulse"]
        seq = 1

        # Pulse each of the 4 outputs for 200 ms at duty 0.2 and verify isolation.
        for output_index in range(1, 5):
            if output_index > 1:
                # Let the previous wheel coast down while staying inside COM_SP_TIMEOUT (0.5 s).
                vehicle.monitor.run(0.25)
            vehicle.outputs.clear()
            vehicle.encoders.clear()
            vehicle.monitor.run(0.05)
            start_angles = list(vehicle.encoders[-1].angle)

            vehicle.monitor.send_topic(
                "actuator_pulse",
                pulse_cls(output_index=output_index, duty=0.2, duration_ms=200, sequence=seq),
            )
            seq += 1
            vehicle.monitor.run(0.30)

            end_angles = list(vehicle.encoders[-1].angle)
            deltas = [abs(end_angles[i] - start_angles[i]) for i in range(4)]

            # Check single-output isolation on actuator_outputs and wheel_encoders.
            peak_duties = [
                max(abs(msg.output[i]) for msg in vehicle.outputs) for i in range(4)
            ]
            target_idx = output_index - 1
            if peak_duties[target_idx] < 0.19:
                raise RuntimeError(f"output {output_index} did not reach expected pulse duty: {peak_duties}")
            for i in range(4):
                if i != target_idx and peak_duties[i] > 1e-4:
                    raise RuntimeError(f"output {i + 1} moved during output {output_index} pulse: {peak_duties}")

            if deltas[target_idx] < 0.05:
                raise RuntimeError(f"wheel {output_index} did not move: {deltas}")
            for i in range(4):
                if i != target_idx and deltas[i] > 0.05:
                    raise RuntimeError(f"wheel {i + 1} moved during output {output_index} pulse: {deltas}")

            # After 300 ms (pulse was 200 ms), outputs must be back to 0.0.
            latest_out = vehicle.outputs[-1].output
            if any(abs(d) > 1e-4 for d in latest_out):
                raise RuntimeError(f"outputs did not return to zero after pulse: {latest_out}")

        # Verify a 600 ms pulse is NOT cut by 0.5 s COM_SP_TIMEOUT, and disarms after it ends.
        vehicle.outputs.clear()
        vehicle.monitor.send_topic(
            "actuator_pulse",
            pulse_cls(output_index=1, duty=0.2, duration_ms=600, sequence=seq),
        )
        vehicle.monitor.run(0.55)
        status = vehicle.status()
        if not status.armed:
            raise RuntimeError(f"600 ms pulse disarmed prematurely: {status.disarm_reason}")

        # Wait past the remaining 50 ms + 0.5 s COM_SP_TIMEOUT + margin.
        vehicle.monitor.run(0.8)
        status = vehicle.status()
        if status.armed:
            raise RuntimeError("vehicle stayed armed after 600 ms pulse ended and COM_SP_TIMEOUT elapsed")
        if status.disarm_reason != REASON.get("setpoint timeout", 4):
            raise RuntimeError(f"expected SETPOINT_TIMEOUT disarm, got {status.disarm_reason}")
        return 0
    finally:
        vehicle.close()
        sitl.terminate()
        try:
            sitl.wait(timeout=5)
        except subprocess.TimeoutExpired:
            sitl.kill()
            sitl.wait()


if __name__ == "__main__":
    raise SystemExit(main())
