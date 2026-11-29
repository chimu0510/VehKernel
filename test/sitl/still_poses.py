# SPDX-License-Identifier: GPL-3.0-or-later
"""UDP client helper for commanding poses in SITL `--motion still_poses`."""

from __future__ import annotations

import socket
import time


class StillPoseClient:
    """Sends runtime attitude commands (roll, pitch, yaw in degrees) to SITL's sim_ctrl UDP port."""

    def __init__(self, host: str = "127.0.0.1", port: int = 15601) -> None:
        self._addr = (host, port)
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def __enter__(self) -> StillPoseClient:
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()

    def close(self) -> None:
        self._sock.close()

    def set_pose(self, roll_deg: float, pitch_deg: float, yaw_deg: float, timeout_s: float = 1.0) -> None:
        """Command SITL to hold the given Euler attitude [deg] and wait for acknowledgement."""
        payload = f"pose {roll_deg:.6f} {pitch_deg:.6f} {yaw_deg:.6f}\n".encode("ascii")
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            remaining = max(0.05, min(0.25, deadline - time.monotonic()))
            self._sock.settimeout(remaining)
            self._sock.sendto(payload, self._addr)
            try:
                data, _ = self._sock.recvfrom(64)
            except TimeoutError:
                continue
            reply = data.decode("ascii", errors="replace").strip()
            if reply == "ok":
                return
            raise RuntimeError(f"SITL sim_ctrl rejected pose command: {reply!r}")
        raise TimeoutError(f"No acknowledgement from SITL sim_ctrl at {self._addr[0]}:{self._addr[1]}")
