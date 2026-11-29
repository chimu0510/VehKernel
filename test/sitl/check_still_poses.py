#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""L3 SITL still_poses check (spec 0019, ADR-0018):
commands six faces plus a nose-down pose over the simulator-control UDP port and
verifies imu_sample and vehicle_attitude_groundtruth follow them with the
injected accelerometer offset/scale and gyroscope offset.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import subprocess
import sys
import time

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools" / "link"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from check_attitude import angle_between  # noqa: E402
from sitl_support import free_udp_port  # noqa: E402
from still_poses import StillPoseClient  # noqa: E402
from vklink.monitor import LinkMonitor, UdpConnection, load_messages  # noqa: E402

STANDARD_GRAVITY = 9.80665
ACCEL_OFFSET = (0.30, -0.20, 0.40)
ACCEL_SCALE = (1.02, 0.98, 1.01)
GYRO_OFFSET = (0.05, -0.03, 0.02)

# Tolerances account for SITL's default IMU noise (0.05 m/s^2, 0.005 rad/s) averaged over >=10 samples.
ACCEL_TOL_M_S2 = 0.08
GYRO_TOL_RAD_S = 0.008
ATTITUDE_TOL_DEG = 0.5


def euler_to_quat(roll_deg: float, pitch_deg: float, yaw_deg: float) -> tuple[float, float, float, float]:
    r = math.radians(roll_deg) * 0.5
    p = math.radians(pitch_deg) * 0.5
    y = math.radians(yaw_deg) * 0.5
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )


def expected_body_accel(roll_deg: float, pitch_deg: float) -> tuple[float, float, float]:
    r = math.radians(roll_deg)
    p = math.radians(pitch_deg)
    # AccelerometerModel::predict: specific force at rest = (sin(p), -sin(r)cos(p), -cos(r)cos(p)) * g
    return (
        STANDARD_GRAVITY * math.sin(p),
        -STANDARD_GRAVITY * math.sin(r) * math.cos(p),
        -STANDARD_GRAVITY * math.cos(r) * math.cos(p),
    )


def collect_samples(monitor: LinkMonitor, min_samples: int = 10, settle_s: float = 0.06, timeout_s: float = 2.0):
    samples: list[tuple[tuple[float, float, float], tuple[float, float, float]]] = []
    latest_truth: list = []

    def on_topic(name: str, instance: int, msg: object) -> None:
        if name == "imu_sample" and instance == 0:
            samples.append((tuple(msg.accel), tuple(msg.gyro)))
        elif name == "vehicle_attitude_groundtruth" and instance == 0:
            latest_truth.append(msg.q)

    # Drain any samples from before the pose change settled.
    monitor.run(settle_s)
    monitor.listeners.append(on_topic)
    try:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline and (len(samples) < min_samples or not latest_truth):
            monitor.poll(0.02)
    finally:
        monitor.listeners.remove(on_topic)
    return samples, latest_truth


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("sitl", help="Path to vehkernel-sitl")
    parser.add_argument("--msg-dir", required=True, help="Path to generated Python schema messages")
    args = parser.parse_args()

    link_port = free_udp_port()
    ctrl_port = free_udp_port()
    cmd = [
        args.sitl,
        "--duration",
        "0",
        "--udp",
        f"127.0.0.1:{link_port}",
        "--motion",
        "still_poses",
        "--sim-ctrl-port",
        str(ctrl_port),
        "--accel-offset",
        ",".join(str(v) for v in ACCEL_OFFSET),
        "--accel-scale",
        ",".join(str(v) for v in ACCEL_SCALE),
        "--gyro-offset",
        ",".join(str(v) for v in GYRO_OFFSET),
    ]

    poses = [
        ("level", 0.0, 0.0, 0.0),
        ("upside_down", 180.0, 0.0, 0.0),
        ("left_down", -90.0, 0.0, 0.0),
        ("right_down", 90.0, 0.0, 0.0),
        ("nose_up", 0.0, 90.0, 0.0),
        ("nose_down", 0.0, -90.0, 0.0),
        ("nose_down_45", 0.0, -45.0, 30.0),
    ]

    failures: list[str] = []
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    try:
        link_line = proc.stdout.readline()
        ctrl_line = proc.stdout.readline()
        print(link_line, end="")
        print(ctrl_line, end="")
        if not ctrl_line.startswith("sim_ctrl "):
            failures.append(f"expected sim_ctrl startup line, got: {ctrl_line!r}")

        conn = UdpConnection("127.0.0.1", link_port)
        try:
            with StillPoseClient("127.0.0.1", ctrl_port) as client:
                monitor = LinkMonitor(conn, load_messages(args.msg_dir))
                if not monitor.handshake(timeout_s=5.0):
                    failures.append("no handshake with SITL")
                    return 1

                for label, roll, pitch, yaw in poses:
                    client.set_pose(roll, pitch, yaw)
                    samples, truths = collect_samples(monitor)
                    if len(samples) < 10 or not truths:
                        failures.append(f"{label}: insufficient samples ({len(samples)} imu, {len(truths)} truth)")
                        continue

                    mean_accel = tuple(sum(s[0][i] for s in samples) / len(samples) for i in range(3))
                    mean_gyro = tuple(sum(s[1][i] for s in samples) / len(samples) for i in range(3))
                    true_accel = expected_body_accel(roll, pitch)
                    exp_accel = tuple(true_accel[i] * ACCEL_SCALE[i] + ACCEL_OFFSET[i] for i in range(3))

                    for i, axis in enumerate(("x", "y", "z")):
                        if abs(mean_accel[i] - exp_accel[i]) > ACCEL_TOL_M_S2:
                            failures.append(
                                f"{label}: accel.{axis} mean {mean_accel[i]:.3f} != expected {exp_accel[i]:.3f}"
                            )
                        if abs(mean_gyro[i] - GYRO_OFFSET[i]) > GYRO_TOL_RAD_S:
                            failures.append(
                                f"{label}: gyro.{axis} mean {mean_gyro[i]:.4f} != expected {GYRO_OFFSET[i]:.4f}"
                            )

                    att_err = angle_between(tuple(truths[-1]), euler_to_quat(roll, pitch, yaw))
                    if att_err > ATTITUDE_TOL_DEG:
                        failures.append(f"{label}: groundtruth attitude error {att_err:.2f} deg > {ATTITUDE_TOL_DEG}")
                    print(
                        f"{label}: accel=({mean_accel[0]:.2f},{mean_accel[1]:.2f},{mean_accel[2]:.2f}) "
                        f"gyro=({mean_gyro[0]:.3f},{mean_gyro[1]:.3f},{mean_gyro[2]:.3f}) att_err={att_err:.2f}deg"
                    )
        finally:
            conn.close()
    finally:
        proc.terminate()
        proc.communicate(timeout=30)

    if failures:
        for failure in failures:
            print(f"FAIL: {failure}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
