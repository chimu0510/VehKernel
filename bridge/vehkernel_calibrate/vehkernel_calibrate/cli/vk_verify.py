# SPDX-License-Identifier: GPL-3.0-or-later
"""Live calibration preview and accuracy verification CLI (`vk_verify`, ADR-0030).

Supports two modes sharing the same pure-Python core (`core/live_verify.py`):
  - `--web`: zero-dependency HTTP Web UI with live 2D/side-view canvases and one-click commit.
  - `--cli`: real-time refreshing terminal dashboard with single-key interactive shortcuts.
"""

from __future__ import annotations

import argparse
import select
import sys
import termios
import time
import tty
from typing import Any

from vehkernel_calibrate.web.live_monitor import LiveRos2Monitor, create_http_server, detect_lan_ips


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="vk_verify",
        description="Live RGB-D / LiDAR / Odometry calibration preview and accuracy verification",
    )
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        "--web",
        action="store_true",
        help="Serve the zero-dependency live Web UI (mobile/desktop browser)",
    )
    mode.add_argument(
        "--cli",
        action="store_true",
        help="Run the live refreshing terminal dashboard (default when --web is omitted)",
    )
    parser.add_argument(
        "--vehicle",
        default="wheeltec-4wd-diff",
        help="Vehicle profile name or path (default: wheeltec-4wd-diff)",
    )
    parser.add_argument(
        "--host",
        default="0.0.0.0",
        help="Bind address for --web mode (default: 0.0.0.0)",
    )
    parser.add_argument(
        "--port",
        type=int,
        default=8765,
        help="HTTP port for --web mode (default: 8765)",
    )
    parser.add_argument(
        "--keep-camera-z",
        action="store_true",
        help="In CLI mode, keep measured camera Z when pressing [f] to commit roll/pitch",
    )
    return parser


def format_cli_dashboard(state: dict[str, Any], message: str = "") -> str:
    """Formats a live verification snapshot into a compact terminal dashboard."""
    p = state["profile"]
    ages = state["ages_s"]
    f = state["floor"]
    a = state["align"]
    m = state["motion"]

    def _age(v: float | None) -> str:
        if v is None:
            return "NO DATA"
        return "OK" if v < 2.0 else f"STALE({v:.1f}s)"

    def _val(v: Any, suffix: str = "") -> str:
        return "--" if v is None else f"{v}{suffix}"

    fp = a["footprint_clearance_mm"]
    live_tf = state.get("live_tf") or {}
    pose_src = state.get("effective_pose_source") or state.get("pose_source") or "profile"
    lines = [
        f"=== Vehkernel Live Verify: {p['vehicle']} (base_height={p['base_height_m']:.4f} m, pose={pose_src}) ===",
        f"Profile: {p['profile_path']}",
        f"Streams: CAM={_age(ages['camera'])}  LIDAR={_age(ages['lidar'])}  "
        f"ODOM={_age(ages['odom'])}  IMU={_age(ages['imu'])}",
    ]
    if live_tf.get("available") and not live_tf.get("matches_profile", True):
        details = "; ".join(live_tf.get("mismatch_details") or [])
        lines.append(
            f"WARNING: /tf_static != disk profile ({details}) -> restart navigation.launch.py!"
        )
    if state.get("last_error"):
        lines.append(f"Analysis error: {state['last_error']}")
    lines.extend([
        "-" * 78,
        f"[1. RGB-D FLOOR]  {'READY' if f['ready'] else 'WAIT '} | {f['status_reason']}",
        f"  Solved: pitch={_val(f['solved_pitch_deg'], ' deg')} ({f['pitch_zone']})  "
        f"roll={_val(f['solved_roll_deg'], ' deg')}  cam_z={_val(f['solved_camera_z_m'], ' m')}  "
        f"inliers={f['inlier_ratio'] * 100:.1f}%  rms={_val(f['rms_mm'], ' mm')}",
        f"  Current TF floor Z: median={_val(f['current_floor_median_z_mm'], ' mm')}  "
        f"near={_val(f['current_near_z_mm'], ' mm')}  far={_val(f['current_far_z_mm'], ' mm')}  "
        f"({'PASS' if f['current_pass'] else 'CHECK'})",
        "-" * 78,
        f"[2. LIDAR <-> CAM] {'READY' if a['yaw_ready'] else 'WAIT '} | {a['yaw_reason']}",
        f"  Front X: lidar={_val(a['lidar_front_x_m'], ' m')}  cam={_val(a['cam_front_x_m'], ' m')}  "
        f"dX={_val(a['delta_x_mm'], ' mm')} ({'PASS' if a['front_pass'] else 'CHECK'})",
        f"  Target Y: dY={_val(a['delta_y_mm'], ' mm')} ({'PASS' if a['lateral_pass'] else 'CHECK'})  "
        f"solved_yaw={_val(a['solved_yaw_deg'], ' deg')}  conf={_val(a['yaw_confidence'])}",
        f"  Footprint clearance (mm): F={_val(fp.get('front'))}  R={_val(fp.get('rear'))}  "
        f"L={_val(fp.get('left'))}  Rgt={_val(fp.get('right'))}",
        "-" * 78,
        f"[3. ODOM & IMU]  dist={_val(m['straight_dist_m'], ' m')}  "
        f"lat={round((m['lateral_drift_m'] or 0.0) * 1000, 1)} mm  "
        f"yaw={_val(m['unwrapped_yaw_deg'], ' deg')} ({_val(m['turns'])} turns)",
        f"  IMU tilt: pitch={_val(m['imu_pitch_deg'], ' deg')} "
        f"(max drift {_val(m['max_abs_pitch_drift_deg'], ' deg')})  "
        f"roll={_val(m['imu_roll_deg'], ' deg')} "
        f"(max drift {_val(m['max_abs_roll_drift_deg'], ' deg')})  "
        f"ax={_val(m['accel_x_mps2'], ' m/s^2')}",
        "-" * 78,
        "Keys: [f] Commit RGB-D Floor  [y] Commit RGB-D Yaw  [z] Zero Odom  [r] Reload  [s] Save Report  [q] Quit",
    ])
    if message:
        lines.append(f"Status: {message}")
    return "\n".join(lines)


def _run_web(monitor: LiveRos2Monitor, host: str, port: int) -> int:
    server = create_http_server(monitor, host=host, port=port)
    ips = detect_lan_ips()
    print(f"[vk_verify] Live Web UI listening on http://{host}:{port}")
    for ip in ips:
        print(f"  -> Open in browser / phone: http://{ip}:{port}")
    print("  Press Ctrl+C to stop.")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n[vk_verify] Stopping Web UI...")
    finally:
        server.server_close()
    return 0


def _run_cli(monitor: LiveRos2Monitor, *, keep_camera_z: bool) -> int:
    is_tty = sys.stdin.isatty() and sys.stdout.isatty()
    old_settings = termios.tcgetattr(sys.stdin.fileno()) if is_tty else None
    message = ""
    try:
        if is_tty:
            tty.setcbreak(sys.stdin.fileno())
        while True:
            state = monitor.get_snapshot()
            screen = format_cli_dashboard(state, message=message)
            if is_tty:
                sys.stdout.write("\033[H\033[J" + screen + "\n")
            else:
                sys.stdout.write(screen + "\n\n")
            sys.stdout.flush()

            if not is_tty:
                time.sleep(0.5)
                continue

            ready, _, _ = select.select([sys.stdin], [], [], 0.35)
            if not ready:
                continue
            ch = sys.stdin.read(1).lower()
            if ch in ("q", "\x03"):
                return 0
            try:
                if ch == "f":
                    res = monitor.commit_rgbd_tilt_height(update_z=not keep_camera_z)
                    message = res["message"]
                elif ch == "y":
                    res = monitor.commit_rgbd_yaw()
                    message = res["message"]
                elif ch == "z":
                    monitor.zero_motion()
                    message = "Zeroed odometry and IMU drift reference."
                elif ch == "r":
                    monitor.reload_profile()
                    message = "Reloaded vehicle profile from disk."
                elif ch == "s":
                    res = monitor.save_verification_report()
                    message = f"Saved report: {res['markdown_path']}"
            except Exception as exc:  # noqa: BLE001
                message = f"Error: {exc}"
    except KeyboardInterrupt:
        return 0
    finally:
        if old_settings is not None:
            termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, old_settings)


def main(argv: list[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    monitor = LiveRos2Monitor(vehicle=args.vehicle)
    monitor.start()
    try:
        if args.web:
            return _run_web(monitor, host=args.host, port=args.port)
        return _run_cli(monitor, keep_camera_z=args.keep_camera_z)
    finally:
        monitor.stop()


if __name__ == "__main__":
    raise SystemExit(main())
