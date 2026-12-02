# SPDX-License-Identifier: GPL-3.0-or-later
"""CLI helper to save localization maps (slam_toolbox or rtabmap) and Nav2 occupancy grids (ADR-0029, spec 0018)."""

from __future__ import annotations

import argparse
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path
from typing import Any

_MAP_NAME_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_-]*$")
DEFAULT_MAPS_ROOT = Path.home() / ".local" / "share" / "vehkernel" / "maps"
DEFAULT_RTABMAP_ACTIVE_DB = Path.home() / ".local" / "share" / "vehkernel" / "rtabmap_active.db"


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


@contextmanager
def _ros_node(node_name: str) -> Iterator[tuple[Any, Any]]:
    """Initialize rclpy if needed, yield (rclpy, node), and clean up on exit."""
    import rclpy
    from rclpy.node import Node

    own_init = not rclpy.ok()
    if own_init:
        rclpy.init()

    node = Node(node_name)
    try:
        yield rclpy, node
    finally:
        node.destroy_node()
        if own_init and rclpy.ok():
            rclpy.shutdown()


def _call_service(rclpy: Any, node: Any, srv_type: Any, service_name: str, req: Any, timeout_sec: float) -> Any:
    """Wait for a ROS2 service, call it synchronously, and return its response."""
    client = node.create_client(srv_type, service_name)
    if not client.wait_for_service(timeout_sec=timeout_sec):
        raise SaveMapError(f"service {service_name} not available within {timeout_sec:.1f}s")

    future = client.call_async(req)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout_sec)
    if not future.done():
        raise SaveMapError(f"service {service_name} timed out after {timeout_sec:.1f}s")

    resp = future.result()
    if resp is None:
        raise SaveMapError(f"service {service_name} returned no result")
    return resp


def _atomic_copy_file(src: Path, dst: Path) -> None:
    """Copy src to dst atomically via a temporary file in dst.parent."""
    if not src.is_file():
        raise SaveMapError(f"source file not found: {src}")

    dst.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(prefix=f".{dst.name}.", suffix=".tmp", dir=dst.parent)
    tmp_path = Path(tmp_name)
    try:
        with os.fdopen(fd, "wb") as dst_fh, src.open("rb") as src_fh:
            shutil.copyfileobj(src_fh, dst_fh)
            dst_fh.flush()
            os.fsync(dst_fh.fileno())
        os.replace(tmp_path, dst)
    except OSError as exc:
        tmp_path.unlink(missing_ok=True)
        raise SaveMapError(f"failed to copy {src} to {dst}: {exc}") from exc


def detect_backend(
    *,
    slam_service: str = "/slam_toolbox/serialize_map",
    rtabmap_service: str = "/rtabmap/backup",
    probe_sec: float = 0.3,
) -> str:
    """Detect the active localization backend from live ROS2 services, defaulting to slam_toolbox."""
    try:
        with _ros_node("vehkernel_save_map_probe") as (rclpy, node):
            deadline = time.monotonic() + probe_sec
            while True:
                service_names = {name for name, _ in node.get_service_names_and_types()}
                if rtabmap_service in service_names:
                    return "rtabmap"
                if slam_service in service_names:
                    return "slam_toolbox"
                if time.monotonic() >= deadline:
                    break
                rclpy.spin_once(node, timeout_sec=0.05)
    except ImportError:
        pass
    return "slam_toolbox"


def serialize_slam_toolbox_map(
    map_prefix: Path,
    *,
    service_name: str = "/slam_toolbox/serialize_map",
    timeout_sec: float = 10.0,
) -> None:
    """Call slam_toolbox's serialize_map service to write .posegraph and .data files."""
    try:
        from slam_toolbox.srv import SerializePoseGraph

        with _ros_node("vehkernel_save_map") as (rclpy, node):
            req = SerializePoseGraph.Request()
            req.filename = str(map_prefix)
            resp = _call_service(rclpy, node, SerializePoseGraph, service_name, req, timeout_sec)
            result_code = getattr(resp, "result", 0)
            if result_code != 0:
                raise SaveMapError(f"service {service_name} failed with result code {result_code}")
    except ImportError as exc:
        raise SaveMapError(f"ROS2 slam_toolbox service types unavailable: {exc}") from exc


def _backup_and_resolve_rtabmap_db(
    *,
    backup_service: str,
    node_name: str,
    timeout_sec: float,
) -> Path:
    """Trigger RTAB-Map's backup service and resolve the active database path."""
    try:
        from rcl_interfaces.srv import GetParameters
        from std_srvs.srv import Empty
    except ImportError as exc:
        raise SaveMapError(f"ROS2 rtabmap service types unavailable: {exc}") from exc

    with _ros_node("vehkernel_save_map_rtabmap") as (rclpy, node):
        _call_service(rclpy, node, Empty, backup_service, Empty.Request(), timeout_sec)

        resolved_db = DEFAULT_RTABMAP_ACTIVE_DB
        param_service = f"{node_name.rstrip('/')}/get_parameters"
        param_client = node.create_client(GetParameters, param_service)
        if param_client.wait_for_service(timeout_sec=min(timeout_sec, 2.0)):
            param_req = GetParameters.Request()
            param_req.names = ["database_path"]
            future = param_client.call_async(param_req)
            rclpy.spin_until_future_complete(node, future, timeout_sec=min(timeout_sec, 2.0))
            resp = future.result() if future.done() else None
            if resp is not None and resp.values:
                db_path_str = getattr(resp.values[0], "string_value", "")
                if db_path_str:
                    resolved_db = Path(db_path_str).expanduser()

    backup_db = Path(f"{resolved_db}.back")
    return backup_db if backup_db.is_file() else resolved_db


def save_rtabmap_database(
    target_db: Path,
    *,
    source_db: Path | None = None,
    backup_service: str = "/rtabmap/backup",
    node_name: str = "/rtabmap",
    timeout_sec: float = 10.0,
) -> Path:
    """Flush/backup the active RTAB-Map database and atomically copy it to target_db."""
    if source_db is not None:
        copy_source = source_db.expanduser()
    else:
        copy_source = _backup_and_resolve_rtabmap_db(
            backup_service=backup_service,
            node_name=node_name,
            timeout_sec=timeout_sec,
        )

    _atomic_copy_file(copy_source, target_db)
    return target_db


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
        description="Save slam_toolbox or rtabmap map and Nav2 occupancy grid.",
    )
    parser.add_argument("name", help="Map name (saved under ~/.local/share/vehkernel/maps/<name>/)")
    parser.add_argument(
        "--backend",
        choices=("auto", "slam_toolbox", "rtabmap"),
        default="auto",
        help="Localization backend to save from (default: auto)",
    )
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
        "--rtabmap-db",
        type=Path,
        default=None,
        help="Override source RTAB-Map database path (skips /rtabmap/backup service call)",
    )
    parser.add_argument(
        "--rtabmap-service",
        default="/rtabmap/backup",
        help="rtabmap Empty backup service name",
    )
    parser.add_argument(
        "--rtabmap-node",
        default="/rtabmap",
        help="rtabmap node name used to query database_path parameter",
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
        if args.rtabmap_db is not None and args.backend == "slam_toolbox":
            raise SaveMapError("--rtabmap-db cannot be used with --backend slam_toolbox")

        target_dir = resolve_map_dir(args.name, args.output_dir)
        if args.rtabmap_db is not None:
            backend = "rtabmap"
        elif args.backend == "auto":
            backend = detect_backend(
                slam_service=args.slam_service,
                rtabmap_service=args.rtabmap_service,
            )
        else:
            backend = args.backend

        target_dir.mkdir(parents=True, exist_ok=True)
        map_prefix = target_dir / "map"
        if backend == "rtabmap":
            save_rtabmap_database(
                target_dir / "rtabmap.db",
                source_db=args.rtabmap_db,
                backup_service=args.rtabmap_service,
                node_name=args.rtabmap_node,
                timeout_sec=args.timeout,
            )
            save_occupancy_grid(map_prefix, timeout_sec=args.timeout)
        else:
            serialize_slam_toolbox_map(
                map_prefix,
                service_name=args.slam_service,
                timeout_sec=args.timeout,
            )
            save_occupancy_grid(map_prefix, timeout_sec=args.timeout)
    except SaveMapError as exc:
        print(f"save_map: error: {exc}", file=sys.stderr)
        return 1

    print(f"Saved map '{args.name}' ({backend}) to {target_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
