# SPDX-License-Identifier: GPL-3.0-or-later
"""CLI helper to save both slam_toolbox pose-graph and nav2 occupancy maps (spec 0018)."""

from __future__ import annotations

import argparse
import re
import shutil
import subprocess
import sys
from pathlib import Path

_MAP_NAME_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_-]*$")
DEFAULT_MAPS_ROOT = Path.home() / ".local" / "share" / "vehkernel" / "maps"


class SaveMapError(RuntimeError):
    """Raised when map validation or saving fails."""


def validate_map_name(name: str) -> str:
    """Validate that a map name is a safe single path segment."""
    if not name or not _MAP_NAME_RE.match(name):
        raise SaveMapError(
            f"invalid map name {name!r}: must match {_MAP_NAME_RE.pattern} (no slashes or '..')"
        )
    return name


def resolve_map_dir(name: str, output_dir: Path | None = None) -> Path:
    """Resolve and validate the target directory for a named map."""
    safe_name = validate_map_name(name)
    root = (output_dir if output_dir is not None else DEFAULT_MAPS_ROOT).expanduser().resolve()
    target = (root / safe_name).resolve()
    if target.parent != root:
        raise SaveMapError(f"resolved map directory {target} escapes root {root}")
    return target


def serialize_slam_toolbox_map(
    map_prefix: Path,
    *,
    service_name: str = "/slam_toolbox/serialize_map",
    timeout_sec: float = 10.0,
) -> None:
    """Call slam_toolbox's serialize_map service to write .posegraph and .data files."""
    try:
        import rclpy
        from rclpy.node import Node
        from slam_toolbox.srv import SerializePoseGraph
    except ImportError as exc:
        raise SaveMapError(f"ROS2 slam_toolbox service types unavailable: {exc}") from exc

    own_init = not rclpy.ok()
    if own_init:
        rclpy.init()

    node = Node("vehkernel_save_map")
    try:
        client = node.create_client(SerializePoseGraph, service_name)
        if not client.wait_for_service(timeout_sec=timeout_sec):
            raise SaveMapError(f"service {service_name} not available within {timeout_sec:.1f}s")

        req = SerializePoseGraph.Request()
        req.filename = str(map_prefix)
        future = client.call_async(req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout_sec)
        if not future.done():
            raise SaveMapError(f"service {service_name} timed out after {timeout_sec:.1f}s")

        resp = future.result()
        if resp is None:
            raise SaveMapError(f"service {service_name} returned no result")
        result_code = getattr(resp, "result", 0)
        if result_code != 0:
            raise SaveMapError(f"service {service_name} failed with result code {result_code}")
    finally:
        node.destroy_node()
        if own_init and rclpy.ok():
            rclpy.shutdown()


def save_occupancy_grid(map_prefix: Path, *, timeout_sec: float = 15.0) -> None:
    """Invoke nav2_map_server's map_saver_cli to write map.yaml and map.pgm."""
    cli = shutil.which("map_saver_cli")
    if cli is not None:
        cmd = [cli, "-f", str(map_prefix)]
    else:
        cmd = ["ros2", "run", "nav2_map_server", "map_saver_cli", "-f", str(map_prefix)]

    try:
        proc = subprocess.run(
            cmd,
            check=False,
            capture_output=True,
            text=True,
            timeout=timeout_sec,
        )
    except (OSError, subprocess.SubprocessError) as exc:
        raise SaveMapError(f"failed to run map_saver_cli: {exc}") from exc

    if proc.returncode != 0:
        detail = proc.stderr.strip() or proc.stdout.strip() or f"exit code {proc.returncode}"
        raise SaveMapError(f"map_saver_cli failed: {detail}")


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    """Parse CLI arguments for save_map."""
    parser = argparse.ArgumentParser(
        prog="save_map",
        description="Save slam_toolbox serialized map and Nav2 occupancy grid.",
    )
    parser.add_argument("name", help="Map name (saved under ~/.local/share/vehkernel/maps/<name>/)")
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=None,
        help="Override base maps directory (default: ~/.local/share/vehkernel/maps)",
    )
    parser.add_argument(
        "--slam-service",
        default="/slam_toolbox/serialize_map",
        help="slam_toolbox SerializePoseGraph service name",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=15.0,
        help="Timeout in seconds for service and map_saver_cli calls",
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    """Entry point for `ros2 run vehkernel_bringup save_map <name>`."""
    args = parse_args(argv)
    try:
        target_dir = resolve_map_dir(args.name, args.output_dir)
        target_dir.mkdir(parents=True, exist_ok=True)
        map_prefix = target_dir / "map"
        serialize_slam_toolbox_map(
            map_prefix,
            service_name=args.slam_service,
            timeout_sec=args.timeout,
        )
        save_occupancy_grid(map_prefix, timeout_sec=args.timeout)
    except SaveMapError as exc:
        print(f"save_map: error: {exc}", file=sys.stderr)
        return 1

    print(f"Saved map '{args.name}' to {target_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
