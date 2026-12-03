# SPDX-License-Identifier: GPL-3.0-or-later
"""Live ROS2 telemetry collector and zero-dependency HTTP server for `vk_verify` (ADR-0030).

Subscribes to 2D LiDAR, RGB-D PointCloud2, /odom, and /imu/data, runs pure-Python
real-time analysis from `core/live_verify.py` in a dedicated background worker
thread (with temporal median smoothing and pre-serialized JSON snapshots so
HTTP GET /api/state returns in < 2 ms without blocking), and serves a single-page
Canvas Web UI over Python's stdlib `ThreadingHTTPServer`.
"""

from __future__ import annotations

import datetime
import json
import math
import socket
import threading
import time
from collections import deque
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

from ..core.live_verify import (
    AlignmentPreview,
    FloorPreview,
    LidarSpinCalibrator,
    MotionTracker,
    TemporalAlignFilter,
    TemporalFloorFilter,
    analyze_floor_frame,
    analyze_lidar_camera_alignment,
    format_verification_report_md,
    format_verification_report_toml,
    quaternion_to_rpy_deg,
)
from ..core.math_extrinsics import LaserScan2D, _wrap_deg, solve_rgbd_tilt_height
from ..core.math_imu import Vector3
from ..core.profile_io import (
    _default_bringup_root,
    compute_extrinsic_fingerprint,
    load_calibration_report,
    save_calibration_report,
    write_sensor_pose,
)
from ..routines.extrinsics import parse_laserscan_2d, parse_pointcloud2_xyz

try:
    import numpy as _np  # type: ignore[import-not-found]
except ImportError:
    _np = None


def _fast_parse_pointcloud2_xyz(msg: Any, *, max_points: int = 8000) -> list[Vector3]:
    """Unpacks PointCloud2 xyz using vectorized numpy when present, else pure Python."""
    if _np is None or hasattr(msg, "points"):
        return parse_pointcloud2_xyz(msg, max_points=max_points)

    offsets: dict[str, tuple[int, int]] = {}
    for f in msg.fields:
        if f.name in ("x", "y", "z"):
            offsets[f.name] = (int(f.offset), int(f.datatype))
    if not {"x", "y", "z"}.issubset(offsets):
        return []
    if any(dt != 7 for _, dt in offsets.values()) or getattr(msg, "is_bigendian", False):
        return parse_pointcloud2_xyz(msg, max_points=max_points)

    point_step = int(msg.point_step)
    width = int(getattr(msg, "width", 0) or 0)
    height = int(getattr(msg, "height", 1) or 1)
    row_step = int(getattr(msg, "row_step", 0) or 0)
    total_pts = width * height
    if total_pts <= 0 or point_step < 12:
        return []

    raw = _np.frombuffer(msg.data, dtype=_np.uint8)
    usable = min(total_pts, raw.size // point_step)
    if usable <= 0:
        return []

    if height > 1 and width > 1 and usable >= total_pts:
        # Use a gentle 2D grid step first (step=1 for <=100k like 320x240, step=2 for 640x480)
        # so NaN/out-of-range pixels are filtered BEFORE final subsampling to max_points.
        step = max(1, int(math.sqrt(total_pts / 80_000)))
        if row_step > width * point_step and raw.size >= height * row_step:
            grid = raw[: height * row_step].reshape(height, row_step)[:, : width * point_step].reshape(
                height, width, point_step
            )
        else:
            grid = raw[: total_pts * point_step].reshape(height, width, point_step)
        rows = grid[::step, ::step].reshape(-1, point_step)
    else:
        pre_cap = max(max_points * 4, 80_000)
        stride = max(1, usable // pre_cap) if usable > pre_cap else 1
        rows = raw[: usable * point_step].reshape(usable, point_step)[::stride]

    ox = offsets["x"][0]
    oy = offsets["y"][0]
    oz = offsets["z"][0]
    xs = _np.ascontiguousarray(rows[:, ox : ox + 4]).view("<f4").ravel()
    ys = _np.ascontiguousarray(rows[:, oy : oy + 4]).view("<f4").ravel()
    zs = _np.ascontiguousarray(rows[:, oz : oz + 4]).view("<f4").ravel()

    valid = _np.isfinite(xs) & _np.isfinite(ys) & _np.isfinite(zs) & (zs >= 0.30) & (zs <= 4.0)
    if not _np.any(valid):
        return []
    xyz = _np.column_stack((xs[valid], ys[valid], zs[valid]))
    if xyz.shape[0] > max_points:
        idx = _np.linspace(0, xyz.shape[0] - 1, max_points, dtype=_np.intp)
        xyz = xyz[idx]
    return [(float(a), float(b), float(c)) for a, b, c in xyz.tolist()]


def default_reports_dir() -> Path:
    """Returns ~/.local/share/vehkernel/reports."""
    return Path.home() / ".local" / "share" / "vehkernel" / "reports"


def detect_lan_ips() -> list[str]:
    """Returns non-loopback IPv4 addresses reachable on the local network."""
    ips: list[str] = []
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.connect(("192.0.2.1", 80))
            ip = sock.getsockname()[0]
            if ip and not ip.startswith("127."):
                ips.append(ip)
    except OSError:
        pass
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ip = str(info[4][0])
            if ip and not ip.startswith("127.") and ip not in ips:
                ips.append(ip)
    except OSError:
        pass
    return ips


class LiveRos2Monitor:
    """Background ROS2 subscriber and decoupled analysis worker for live previews."""

    def __init__(
        self,
        vehicle: str = "wheeltec-4wd-diff",
        *,
        user_dir: Path | None = None,
        shipped_dir: Path | None = None,
        sensors_dir: Path | None = None,
        localization_dir: Path | None = None,
        report_dir: Path | None = None,
        analysis_interval_s: float = 0.16,
    ) -> None:
        self._vehicle = vehicle
        self._user_dir = user_dir
        self._shipped_dir = shipped_dir
        self._sensors_dir = sensors_dir
        self._localization_dir = localization_dir
        self._report_dir = report_dir
        self._analysis_interval_s = max(0.08, analysis_interval_s)

        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._spin_thread: threading.Thread | None = None
        self._analysis_thread: threading.Thread | None = None
        self._node: Any = None
        self._executor: Any = None
        self._owns_rclpy = False

        # Profile state
        self._profile_path = Path()
        self._vehicle_name = vehicle
        self._base_height_m = 0.0
        self._footprint_polygon: list[tuple[float, float]] = []
        self._lidar_name = "front_lidar"
        self._lidar_xyz: Vector3 = (0.0, 0.0, 0.0)
        self._lidar_rpy_deg: Vector3 = (0.0, 0.0, 0.0)
        self._camera_name = "front_camera"
        self._camera_xyz: Vector3 = (0.0, 0.0, 0.0)
        self._camera_rpy_deg: Vector3 = (0.0, 0.0, 0.0)
        self._wheel_radius_m = 0.1065
        self._pose_source: str = "live_tf"

        # Raw telemetry buffers (keep last 3 clouds for multi-frame high-precision commits)
        self._recent_clouds: deque[list[Vector3]] = deque(maxlen=3)
        self._latest_cloud: list[Vector3] = []
        self._latest_cloud_t = 0.0
        self._latest_scan: LaserScan2D | None = None
        self._latest_scan_t = 0.0
        self._latest_gravity_body: Vector3 = (0.0, 0.0, -9.80665)
        self._latest_imu_t = 0.0
        self._latest_odom_t = 0.0
        self._tf_static: dict[tuple[str, str], tuple[Vector3, Vector3]] = {}
        self._latest_tf_static_t = 0.0
        self._cloud_seq = 0
        self._scan_seq = 0
        self._config_seq = 0
        self._last_analyzed_seqs: tuple[int, int, int] = (-1, -1, -1)
        self._last_error: str = ""

        # Stateful analyzers & temporal smoothers
        self._motion = MotionTracker()
        self._lidar_cal = LidarSpinCalibrator()
        self._floor_filter = TemporalFloorFilter(window=5)
        self._align_filter = TemporalAlignFilter(window=5)
        self._last_wheel_eval: dict[str, Any] | None = None
        self._last_compute_ms = 0.0
        self._cached_floor: FloorPreview = analyze_floor_frame(
            [], camera_xyz=(0.0, 0.0, 0.0), camera_rpy_deg=(0.0, 0.0, 0.0), base_height_m=0.0
        )
        self._cached_align: AlignmentPreview = analyze_lidar_camera_alignment(
            None,
            [],
            lidar_xyz=(0.0, 0.0, 0.0),
            lidar_rpy_deg=(0.0, 0.0, 0.0),
            camera_xyz=(0.0, 0.0, 0.0),
            camera_rpy_deg=(0.0, 0.0, 0.0),
            footprint_polygon=[],
            run_yaw_solver=False,
        )
        self._cached_state_bytes: bytes = b"{}"
        self._last_commit_note = ""
        self._pinned_stages: dict[str, dict[str, Any]] = {}

        self.reload_profile()
        self._rebuild_cached_bytes()

    def reload_profile(self) -> dict[str, Any]:
        """Reloads the active vehicle profile from disk and resets temporal smoothers."""
        from vehkernel_bringup.profile import load_profile, resolve_vehicle_profile_path

        path = resolve_vehicle_profile_path(
            self._vehicle,
            user_dir=self._user_dir,
            shipped_dir=self._shipped_dir,
        )
        bringup_root = _default_bringup_root()
        s_dir = self._sensors_dir or (bringup_root / "sensors" if bringup_root else None)
        l_dir = self._localization_dir or (bringup_root / "localization" if bringup_root else None)
        profile = load_profile(path, sensors_dir=s_dir, localization_dir=l_dir)

        lidar_name, lidar_xyz, lidar_rpy = self._lidar_name, self._lidar_xyz, self._lidar_rpy_deg
        cam_name, cam_xyz, cam_rpy = self._camera_name, self._camera_xyz, self._camera_rpy_deg
        for sensor in profile.sensors:
            if sensor.descriptor.sensor_class == "lidar_2d":
                lidar_name = sensor.name
                lidar_xyz = sensor.pose.xyz
                lidar_rpy = sensor.pose.rpy_deg
            elif sensor.descriptor.sensor_class == "depth_camera":
                cam_name = sensor.name
                cam_xyz = sensor.pose.xyz
                cam_rpy = sensor.pose.rpy_deg

        if profile.footprint.polygon is not None:
            fp_poly = [(float(x), float(y)) for x, y in profile.footprint.polygon]
        elif profile.footprint.radius is not None:
            r = float(profile.footprint.radius)
            fp_poly = [(r, r), (r, -r), (-r, -r), (-r, r)]
        else:
            fp_poly = []

        with self._lock:
            self._profile_path = path
            self._vehicle_name = profile.name
            self._base_height_m = float(profile.footprint.base_height)
            self._footprint_polygon = fp_poly
            self._lidar_name = lidar_name
            self._lidar_xyz = lidar_xyz
            self._lidar_rpy_deg = lidar_rpy
            self._camera_name = cam_name
            self._camera_xyz = cam_xyz
            self._camera_rpy_deg = cam_rpy
            self._floor_filter.reset()
            self._align_filter.reset()
            self._config_seq += 1

        self._rebuild_cached_bytes()
        return self.profile_info()

    def profile_info(self) -> dict[str, Any]:
        with self._lock:
            return {
                "vehicle": self._vehicle_name,
                "profile_path": str(self._profile_path),
                "base_height_m": self._base_height_m,
                "wheel_radius_m": self._wheel_radius_m,
                "footprint_polygon": [[x, y] for x, y in self._footprint_polygon],
                "front_lidar": {
                    "name": self._lidar_name,
                    "xyz": list(self._lidar_xyz),
                    "rpy_deg": list(self._lidar_rpy_deg),
                },
                "front_camera": {
                    "name": self._camera_name,
                    "xyz": list(self._camera_xyz),
                    "rpy_deg": list(self._camera_rpy_deg),
                },
            }

    def start(self) -> None:
        """Starts the ROS2 spin thread and background analysis worker."""
        import rclpy
        from nav_msgs.msg import Odometry
        from rcl_interfaces.srv import GetParameters
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
        from sensor_msgs.msg import Imu, LaserScan, PointCloud2
        from tf2_msgs.msg import TFMessage

        if not rclpy.ok():
            rclpy.init()
            self._owns_rclpy = True

        self._node = rclpy.create_node("vk_verify_monitor")
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)

        cam_topic = f"/{self._camera_name}/points"
        lidar_topic = f"/{self._lidar_name}/scan"
        self._node.create_subscription(PointCloud2, cam_topic, self._on_cloud, qos_profile_sensor_data)
        self._node.create_subscription(LaserScan, lidar_topic, self._on_scan, qos_profile_sensor_data)
        self._node.create_subscription(Odometry, "/odom", self._on_odom, qos_profile_sensor_data)
        self._node.create_subscription(Imu, "/imu/data", self._on_imu, qos_profile_sensor_data)
        tf_static_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._node.create_subscription(TFMessage, "/tf_static", self._on_tf_static, tf_static_qos)

        # Best-effort read of current WHL_RADIUS from /bridge without blocking startup.
        try:
            client = self._node.create_client(GetParameters, "/bridge/get_parameters")
            if client.wait_for_service(timeout_sec=0.8):
                req = GetParameters.Request(names=["WHL_RADIUS"])
                fut = client.call_async(req)
                t_end = time.monotonic() + 1.0
                while time.monotonic() < t_end and not fut.done():
                    self._executor.spin_once(timeout_sec=0.05)
                if fut.done() and fut.result() and fut.result().values:
                    val = float(fut.result().values[0].double_value)
                    if val > 0.01:
                        with self._lock:
                            self._wheel_radius_m = val
        except Exception:  # noqa: BLE001
            pass

        self._stop_event.clear()
        self._spin_thread = threading.Thread(target=self._spin_loop, name="vk_verify_ros2", daemon=True)
        self._analysis_thread = threading.Thread(target=self._analysis_loop, name="vk_verify_worker", daemon=True)
        self._spin_thread.start()
        self._analysis_thread.start()

    def stop(self) -> None:
        """Stops background threads and destroys the ROS2 node cleanly."""
        self._stop_event.set()
        for t in (self._analysis_thread, self._spin_thread):
            if t is not None:
                t.join(timeout=2.0)
        self._analysis_thread = None
        self._spin_thread = None
        if self._executor is not None and self._node is not None:
            self._executor.remove_node(self._node)
        if self._node is not None:
            self._node.destroy_node()
            self._node = None
        self._executor = None
        if self._owns_rclpy:
            import rclpy

            if rclpy.ok():
                rclpy.shutdown()
            self._owns_rclpy = False

    def _spin_loop(self) -> None:
        while not self._stop_event.is_set() and self._executor is not None:
            self._executor.spin_once(timeout_sec=0.03)

    def _analysis_loop(self) -> None:
        while not self._stop_event.is_set():
            t0 = time.monotonic()
            try:
                with self._lock:
                    cur_seqs = (self._cloud_seq, self._scan_seq, self._config_seq)
                    changed = cur_seqs != self._last_analyzed_seqs
                if changed:
                    self._run_one_analysis(fast_preview=True)
                else:
                    self._rebuild_cached_bytes()
            except Exception as exc:  # noqa: BLE001
                with self._lock:
                    self._last_error = f"{type(exc).__name__}: {exc}"
                self._rebuild_cached_bytes()
            elapsed = time.monotonic() - t0
            sleep_s = max(0.04, self._analysis_interval_s - elapsed)
            self._stop_event.wait(sleep_s)

    def _on_cloud(self, msg: Any) -> None:
        pts = _fast_parse_pointcloud2_xyz(msg, max_points=8000)
        if len(pts) < 10:
            return
        with self._lock:
            self._latest_cloud = pts
            self._recent_clouds.append(pts)
            self._latest_cloud_t = time.monotonic()
            self._cloud_seq += 1

    def _on_tf_static(self, msg: Any) -> None:
        transforms = getattr(msg, "transforms", None) or []
        if not transforms:
            return
        now = time.monotonic()
        with self._lock:
            for t in transforms:
                parent = str(t.header.frame_id).lstrip("/")
                child = str(t.child_frame_id).lstrip("/")
                tr = t.transform.translation
                rot = t.transform.rotation
                xyz = (float(tr.x), float(tr.y), float(tr.z))
                rpy = quaternion_to_rpy_deg(float(rot.x), float(rot.y), float(rot.z), float(rot.w))
                self._tf_static[(parent, child)] = (xyz, rpy)
            self._latest_tf_static_t = now
            self._config_seq += 1

    def _on_scan(self, msg: Any) -> None:
        scan = parse_laserscan_2d(msg)
        with self._lock:
            self._latest_scan = scan
            self._latest_scan_t = time.monotonic()
            self._scan_seq += 1

    def _on_odom(self, msg: Any) -> None:
        pos = msg.pose.pose.position
        q = msg.pose.pose.orientation
        _, _, yaw_deg = quaternion_to_rpy_deg(float(q.x), float(q.y), float(q.z), float(q.w))
        with self._lock:
            self._motion.update_odom(float(pos.x), float(pos.y), math.radians(yaw_deg))
            self._latest_odom_t = time.monotonic()

    def _on_imu(self, msg: Any) -> None:
        q = msg.orientation
        a = msg.linear_acceleration
        g = msg.angular_velocity
        now = time.monotonic()
        roll_deg, pitch_deg = 0.0, 0.0
        if (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w) > 0.1:
            roll_deg, pitch_deg, _ = quaternion_to_rpy_deg(float(q.x), float(q.y), float(q.z), float(q.w))
        with self._lock:
            self._motion.update_imu(roll_deg, pitch_deg, float(a.x), float(g.z))
            self._lidar_cal.feed_gyro(now, float(g.z))
            g_mag = math.sqrt(a.x * a.x + a.y * a.y + a.z * a.z)
            if 8.5 <= g_mag <= 11.2 and abs(g.z) < 0.08:
                self._latest_gravity_body = (-float(a.x), -float(a.y), -float(a.z))
            self._latest_imu_t = now

    def set_pose_source(self, pose_source: str) -> dict[str, Any]:
        """Switches active evaluation pose source between 'live_tf' and 'profile'."""
        if pose_source not in ("live_tf", "profile"):
            raise ValueError(f"Invalid pose_source '{pose_source}'; expected 'live_tf' or 'profile'")
        with self._lock:
            self._pose_source = pose_source
            self._floor_filter.reset()
            self._align_filter.reset()
            self._config_seq += 1
        self._rebuild_cached_bytes()
        return {"ok": True, "pose_source": pose_source}

    def _resolve_live_tf_locked(
        self, now: float
    ) -> tuple[float | None, tuple[Vector3, Vector3] | None, tuple[Vector3, Vector3] | None, dict[str, Any]]:
        fp_tf = self._tf_static.get(("base_link", "base_footprint"))
        fp_rev = self._tf_static.get(("base_footprint", "base_link"))
        tf_base_h: float | None = None
        if fp_tf is not None:
            tf_base_h = -fp_tf[0][2]
        elif fp_rev is not None:
            tf_base_h = fp_rev[0][2]

        tf_lidar = self._tf_static.get(("base_link", f"{self._lidar_name}_link"))
        tf_cam = self._tf_static.get(("base_link", f"{self._camera_name}_link"))

        mismatches: list[str] = []
        if tf_base_h is not None and abs(tf_base_h - self._base_height_m) > 0.0005:
            mismatches.append(f"base_height: TF {tf_base_h:.4f}m != profile {self._base_height_m:.4f}m")
        if tf_lidar is not None:
            l_xyz, l_rpy = tf_lidar
            if any(abs(a - b) > 0.0005 for a, b in zip(l_xyz, self._lidar_xyz)):
                mismatches.append(
                    f"{self._lidar_name}.xyz: TF {[round(v, 4) for v in l_xyz]} "
                    f"!= {[round(v, 4) for v in self._lidar_xyz]}"
                )
            if any(abs(_wrap_deg(a - b)) > 0.05 for a, b in zip(l_rpy, self._lidar_rpy_deg)):
                mismatches.append(
                    f"{self._lidar_name}.rpy: TF {[round(v, 2) for v in l_rpy]} "
                    f"!= {[round(v, 2) for v in self._lidar_rpy_deg]}"
                )
        if tf_cam is not None:
            c_xyz, c_rpy = tf_cam
            if any(abs(a - b) > 0.0005 for a, b in zip(c_xyz, self._camera_xyz)):
                mismatches.append(
                    f"{self._camera_name}.xyz: TF {[round(v, 4) for v in c_xyz]} "
                    f"!= {[round(v, 4) for v in self._camera_xyz]}"
                )
            if any(abs(_wrap_deg(a - b)) > 0.05 for a, b in zip(c_rpy, self._camera_rpy_deg)):
                mismatches.append(
                    f"{self._camera_name}.rpy: TF {[round(v, 2) for v in c_rpy]} "
                    f"!= {[round(v, 2) for v in self._camera_rpy_deg]}"
                )

        has_any = any(x is not None for x in (tf_base_h, tf_lidar, tf_cam))
        tf_age = (now - self._latest_tf_static_t) if self._latest_tf_static_t > 0 else None
        info = {
            "available": has_any,
            "age_s": round(tf_age, 2) if tf_age is not None else None,
            "base_height_m": round(tf_base_h, 4) if tf_base_h is not None else None,
            "front_lidar": (
                {"xyz": [round(v, 4) for v in tf_lidar[0]], "rpy_deg": [round(v, 3) for v in tf_lidar[1]]}
                if tf_lidar is not None
                else None
            ),
            "front_camera": (
                {"xyz": [round(v, 4) for v in tf_cam[0]], "rpy_deg": [round(v, 3) for v in tf_cam[1]]}
                if tf_cam is not None
                else None
            ),
            "matches_profile": len(mismatches) == 0,
            "mismatch_details": mismatches,
        }
        return tf_base_h, tf_lidar, tf_cam, info

    def _run_one_analysis(self, *, fast_preview: bool = True) -> tuple[FloorPreview, AlignmentPreview]:
        t0 = time.monotonic()
        with self._lock:
            seq_snapshot = (self._cloud_seq, self._scan_seq, self._config_seq)
            cloud = list(self._latest_cloud)
            scan = self._latest_scan
            tf_base_h, tf_lidar, tf_cam, _ = self._resolve_live_tf_locked(t0)
            use_tf = self._pose_source == "live_tf"
            cam_xyz, cam_rpy = tf_cam if (use_tf and tf_cam is not None) else (self._camera_xyz, self._camera_rpy_deg)
            lidar_xyz, lidar_rpy = (
                tf_lidar if (use_tf and tf_lidar is not None) else (self._lidar_xyz, self._lidar_rpy_deg)
            )
            base_h = tf_base_h if (use_tf and tf_base_h is not None) else self._base_height_m
            fp_poly = list(self._footprint_polygon)
            grav = self._latest_gravity_body

        raw_floor = analyze_floor_frame(
            cloud,
            camera_xyz=cam_xyz,
            camera_rpy_deg=cam_rpy,
            base_height_m=base_h,
            gravity_body=grav,
            fast_preview=fast_preview,
        )
        raw_align = analyze_lidar_camera_alignment(
            scan,
            cloud,
            lidar_xyz=lidar_xyz,
            lidar_rpy_deg=lidar_rpy,
            camera_xyz=cam_xyz,
            camera_rpy_deg=cam_rpy,
            footprint_polygon=fp_poly,
            run_yaw_solver=True,
            fast_preview=fast_preview,
        )
        compute_ms = (time.monotonic() - t0) * 1000.0
        with self._lock:
            floor = self._floor_filter.update(raw_floor) if fast_preview else raw_floor
            align = self._align_filter.update(raw_align) if fast_preview else raw_align
            self._cached_floor = floor
            self._cached_align = align
            self._last_analyzed_seqs = seq_snapshot
            self._last_compute_ms = round(compute_ms, 1)
            self._last_error = ""
        self._rebuild_cached_bytes()
        return floor, align

    def _build_state_dict_locked(self, now: float) -> dict[str, Any]:
        cloud_age = (now - self._latest_cloud_t) if self._latest_cloud_t > 0 else None
        scan_age = (now - self._latest_scan_t) if self._latest_scan_t > 0 else None
        odom_age = (now - self._latest_odom_t) if self._latest_odom_t > 0 else None
        imu_age = (now - self._latest_imu_t) if self._latest_imu_t > 0 else None
        _, _, _, live_tf = self._resolve_live_tf_locked(now)
        effective_pose_source = "live_tf" if (self._pose_source == "live_tf" and live_tf["available"]) else "profile"
        return {
            "profile": {
                "vehicle": self._vehicle_name,
                "profile_path": str(self._profile_path),
                "base_height_m": self._base_height_m,
                "wheel_radius_m": self._wheel_radius_m,
                "front_lidar": {
                    "name": self._lidar_name,
                    "xyz": [round(v, 4) for v in self._lidar_xyz],
                    "rpy_deg": [round(v, 3) for v in self._lidar_rpy_deg],
                },
                "front_camera": {
                    "name": self._camera_name,
                    "xyz": [round(v, 4) for v in self._camera_xyz],
                    "rpy_deg": [round(v, 3) for v in self._camera_rpy_deg],
                },
            },
            "pose_source": self._pose_source,
            "effective_pose_source": effective_pose_source,
            "live_tf": live_tf,
            "ages_s": {
                "camera": round(cloud_age, 2) if cloud_age is not None else None,
                "lidar": round(scan_age, 2) if scan_age is not None else None,
                "odom": round(odom_age, 2) if odom_age is not None else None,
                "imu": round(imu_age, 2) if imu_age is not None else None,
            },
            "compute_ms": self._last_compute_ms,
            "last_error": self._last_error,
            "floor": self._cached_floor.to_dict(),
            "align": self._cached_align.to_dict(),
            "motion": self._motion.snapshot(),
            "wheel_eval": self._last_wheel_eval,
            "lidar_cal": self._lidar_cal.status(),
            "pinned_stages": dict(self._pinned_stages),
            "last_commit_note": self._last_commit_note,
        }

    def _rebuild_cached_bytes(self) -> None:
        now = time.monotonic()
        with self._lock:
            payload = self._build_state_dict_locked(now)
            self._cached_state_bytes = json.dumps(payload, separators=(",", ":")).encode("utf-8")

    def get_state_bytes(self) -> bytes:
        """Returns the latest pre-serialized JSON state immediately (< 1 ms, never blocks)."""
        with self._lock:
            return self._cached_state_bytes

    def get_snapshot(self, *, force: bool = False) -> dict[str, Any]:
        """Returns the latest live preview snapshot as a dict."""
        if force:
            self._run_one_analysis(fast_preview=False)
        with self._lock:
            return self._build_state_dict_locked(time.monotonic())

    def _save_step_report(
        self,
        step_id: str,
        sensor_name: str,
        xyz: Vector3,
        rpy_deg: Vector3,
        quality: dict[str, Any],
        profile_path: Path,
    ) -> None:
        existing = load_calibration_report(self._vehicle_name, report_dir=self._report_dir) or {}
        steps = dict(existing.get("steps", {}))
        mcu_fps = dict(existing.get("mcu_fingerprints", {}))
        fp = compute_extrinsic_fingerprint(step_id, xyz, rpy_deg, upstream_fps=list(mcu_fps.values()))
        steps[step_id] = {
            "fingerprint": fp,
            "sensor_name": sensor_name,
            "pose_xyz": list(xyz),
            "pose_rpy_deg": list(rpy_deg),
            **quality,
        }
        save_calibration_report(
            self._vehicle_name,
            profile_path=profile_path,
            mcu_fingerprints=mcu_fps,
            steps=steps,
            report_dir=self._report_dir,
        )

    def commit_rgbd_tilt_height(self, *, update_z: bool = True) -> dict[str, Any]:
        """Runs full multi-frame RANSAC floor solve and commits roll/pitch (and optionally z)."""
        with self._lock:
            frames = list(self._recent_clouds)
            base_h = self._base_height_m
            grav = self._latest_gravity_body
            cam_xyz = self._camera_xyz
            cam_rpy = self._camera_rpy_deg
            profile_path = self._profile_path
            sensor_name = self._camera_name

        if not frames:
            raise ValueError("No RGB-D frames available yet")

        solved = solve_rgbd_tilt_height(frames, base_height_m=base_h, gravity_body=grav, max_depth_m=2.2)
        new_z = solved.height_above_base_link_m if update_z else cam_xyz[2]
        new_xyz = (cam_xyz[0], cam_xyz[1], float(new_z))
        new_rpy = (float(solved.roll_deg), float(solved.pitch_deg), cam_rpy[2])

        res = write_sensor_pose(
            profile_path,
            sensor_name,
            new_xyz,
            new_rpy,
            user_dir=self._user_dir,
            shipped_dir=self._shipped_dir,
            sensors_dir=self._sensors_dir,
            localization_dir=self._localization_dir,
        )
        self._save_step_report(
            "rgbd_tilt_height",
            sensor_name,
            res.xyz,
            res.rpy_deg,
            {
                "inlier_ratio": solved.inlier_ratio,
                "rms_error_m": solved.rms_error_m,
                "frame_consistency_deg": solved.frame_consistency_deg,
            },
            res.profile_path,
        )
        self.reload_profile()
        note = (
            f"Committed {sensor_name} tilt/height ({len(frames)} frames, RMS {solved.rms_error_m * 1000:.1f} mm) -> "
            f"xyz={[round(v, 4) for v in res.xyz]}, rpy={[round(v, 3) for v in res.rpy_deg]} "
            "(restart navigation.launch.py to refresh /tf_static)"
        )
        with self._lock:
            self._last_commit_note = note
        self._rebuild_cached_bytes()
        return {"ok": True, "message": note, "profile_path": str(res.profile_path)}

    def commit_rgbd_yaw(self) -> dict[str, Any]:
        """Runs full-precision RGB-D yaw solve and writes it to the user vehicle profile."""
        _, align = self._run_one_analysis(fast_preview=False)
        if not align.yaw_ready or align.solved_yaw_deg is None:
            raise ValueError(f"RGB-D yaw calibration not ready: {align.yaw_reason}")
        with self._lock:
            new_xyz = self._camera_xyz
            new_rpy = (self._camera_rpy_deg[0], self._camera_rpy_deg[1], float(align.solved_yaw_deg))
            profile_path = self._profile_path
            sensor_name = self._camera_name

        res = write_sensor_pose(
            profile_path,
            sensor_name,
            new_xyz,
            new_rpy,
            user_dir=self._user_dir,
            shipped_dir=self._shipped_dir,
            sensors_dir=self._sensors_dir,
            localization_dir=self._localization_dir,
        )
        self._save_step_report(
            "rgbd_yaw",
            sensor_name,
            res.xyz,
            res.rpy_deg,
            {
                "confidence": align.yaw_confidence or 0.0,
                "before_residual_deg": align.yaw_before_residual_deg or 0.0,
                "after_residual_deg": align.yaw_after_residual_deg or 0.0,
            },
            res.profile_path,
        )
        self.reload_profile()
        note = (
            f"Committed {sensor_name} yaw -> {res.rpy_deg[2]:.3f} deg "
            "(restart navigation.launch.py to refresh /tf_static)"
        )
        with self._lock:
            self._last_commit_note = note
        self._rebuild_cached_bytes()
        return {"ok": True, "message": note, "profile_path": str(res.profile_path)}

    def lidar_cal_action(self, action: str) -> dict[str, Any]:
        """Advances or commits the interactive 3-stage LiDAR orientation calibration."""
        with self._lock:
            scan = self._latest_scan
        if action == "reset":
            with self._lock:
                self._lidar_cal.reset()
                st = self._lidar_cal.status()
            self._rebuild_cached_bytes()
            return st
        if action == "start_spin":
            if scan is None:
                raise ValueError("No 2D LiDAR scan received yet")
            with self._lock:
                st = self._lidar_cal.start_spin(scan)
            self._rebuild_cached_bytes()
            return st
        if action == "finish_spin":
            if scan is None:
                raise ValueError("No 2D LiDAR scan received yet")
            with self._lock:
                st = self._lidar_cal.finish_spin(scan)
            self._rebuild_cached_bytes()
            return st
        if action == "finish_forward":
            if scan is None:
                raise ValueError("No 2D LiDAR scan received yet")
            with self._lock:
                st = self._lidar_cal.finish_forward(scan)
            self._rebuild_cached_bytes()
            return st
        if action == "commit":
            with self._lock:
                result = self._lidar_cal.result
                if result is None:
                    raise ValueError("No ready LiDAR orientation result to commit")
                new_xyz = self._lidar_xyz
                new_rpy = (float(result.roll_deg), self._lidar_rpy_deg[1], float(result.yaw_deg))
                profile_path = self._profile_path
                sensor_name = self._lidar_name
            res = write_sensor_pose(
                profile_path,
                sensor_name,
                new_xyz,
                new_rpy,
                user_dir=self._user_dir,
                shipped_dir=self._shipped_dir,
                sensors_dir=self._sensors_dir,
                localization_dir=self._localization_dir,
            )
            self._save_step_report(
                "lidar_orientation",
                sensor_name,
                res.xyz,
                res.rpy_deg,
                {
                    "confidence": result.confidence,
                    "inverted": result.inverted,
                    "yaw_consistency_deg": result.yaw_consistency_deg,
                },
                res.profile_path,
            )
            self.reload_profile()
            note = (
                f"Committed {sensor_name} orientation -> roll={res.rpy_deg[0]:.1f}, "
                f"yaw={res.rpy_deg[2]:.3f} deg (restart navigation.launch.py to refresh /tf_static)"
            )
            with self._lock:
                self._last_commit_note = note
                self._lidar_cal.reset()
            self._rebuild_cached_bytes()
            return {"ok": True, "message": note, "profile_path": str(res.profile_path)}
        raise ValueError(f"Unknown lidar_cal action: {action}")

    def zero_motion(self) -> dict[str, Any]:
        with self._lock:
            self._motion.reset_zero()
            self._last_wheel_eval = None
            snap = self._motion.snapshot()
        self._rebuild_cached_bytes()
        return snap

    def evaluate_wheel_radius(self, measured_dist_m: float, wheel_radius_m: float | None = None) -> dict[str, Any]:
        with self._lock:
            r = wheel_radius_m if (wheel_radius_m is not None and wheel_radius_m > 0.0) else self._wheel_radius_m
            ev = self._motion.evaluate_straight_line(measured_dist_m, r)
            self._last_wheel_eval = ev
        self._rebuild_cached_bytes()
        return ev

    def pin_stage(self, stage: str, label: str = "") -> dict[str, Any]:
        """Pins the current smoothed reading for one verification stage into the report session."""
        now_iso = datetime.datetime.now(datetime.timezone.utc).strftime("%H:%M:%SZ")
        suffix = f" ({label.strip()})" if label.strip() else ""
        with self._lock:
            f = self._cached_floor
            a = self._cached_align
            m = self._motion.snapshot()
            w = self._last_wheel_eval

            if stage == "floor":
                if not f.has_data:
                    raise ValueError("No RGB-D floor data available to pin")
                entry: dict[str, Any] = {
                    "captured_at": now_iso,
                    "current_floor_median_z_mm": f.current_floor_median_z_mm,
                    "solved_pitch_deg": f.solved_pitch_deg,
                    "solved_roll_deg": f.solved_roll_deg,
                    "rms_mm": f.rms_mm,
                    "inlier_ratio": f.inlier_ratio,
                    "pass": bool(f.current_pass and f.ready),
                    "summary": (
                        f"median_z={f.current_floor_median_z_mm} mm, pitch={f.solved_pitch_deg} deg, "
                        f"roll={f.solved_roll_deg} deg, RMS={f.rms_mm} mm, inliers={f.inlier_ratio * 100:.1f}%{suffix}"
                    ),
                }
            elif stage == "front_plane":
                if a.delta_x_mm is None:
                    raise ValueError("Front plane not detected by both LiDAR and RGB-D")
                entry = {
                    "captured_at": now_iso,
                    "lidar_front_x_m": a.lidar_front_x_m,
                    "cam_front_x_m": a.cam_front_x_m,
                    "delta_x_mm": a.delta_x_mm,
                    "pass": bool(a.front_pass),
                    "summary": (
                        f"LiDAR={a.lidar_front_x_m} m, Cam={a.cam_front_x_m} m, dX={a.delta_x_mm} mm{suffix}"
                    ),
                }
            elif stage == "pole_target":
                if a.delta_y_mm is None:
                    raise ValueError("Foreground target not locked by both LiDAR and RGB-D")
                entry = {
                    "captured_at": now_iso,
                    "lidar_target_xy": a.lidar_target_xy,
                    "cam_target_xy": a.cam_target_xy,
                    "delta_y_mm": a.delta_y_mm,
                    "solved_yaw_deg": a.solved_yaw_deg,
                    "yaw_confidence": a.yaw_confidence,
                    "pass": bool(a.lateral_pass),
                    "summary": (
                        f"dY={a.delta_y_mm} mm (L={a.lidar_target_xy}, C={a.cam_target_xy}), "
                        f"yaw={a.solved_yaw_deg} deg{suffix}"
                    ),
                }
            elif stage in ("footprint_front", "footprint_rear", "footprint_left", "footprint_right"):
                side = stage.removeprefix("footprint_")
                clr = a.footprint_clearance_mm.get(side)
                if clr is None:
                    raise ValueError(f"No LiDAR points in footprint '{side}' corridor")
                # Flush box should sit inside the zero-padding footprint safety margin (-30..0 mm).
                ok = -30.0 <= float(clr) <= 0.0
                entry = {
                    "captured_at": now_iso,
                    "side": side,
                    "clearance_mm": clr,
                    "pass": ok,
                    "summary": f"{side} flush clearance={clr} mm (target -25..-10 mm, <= 0 mm){suffix}",
                }
            elif stage == "odom_line":
                entry = {
                    "captured_at": now_iso,
                    "straight_dist_m": m["straight_dist_m"],
                    "lateral_drift_m": m["lateral_drift_m"],
                    "pass": bool(w["pass"]) if w else True,
                    "summary": (
                        f"odom={m['straight_dist_m']} m, lat={round((m['lateral_drift_m'] or 0.0) * 1000, 1)} mm"
                        + (
                            f", tape={w['measured_dist_m']} m, err={w['error_pct']}%, "
                            f"suggested_R={w['suggested_wheel_radius_m']} m"
                            if w
                            else ""
                        )
                        + suffix
                    ),
                }
            elif stage == "spin_test":
                entry = {
                    "captured_at": now_iso,
                    "unwrapped_yaw_deg": m["unwrapped_yaw_deg"],
                    "turns": m["turns"],
                    "max_abs_pitch_drift_deg": m["max_abs_pitch_drift_deg"],
                    "max_abs_roll_drift_deg": m["max_abs_roll_drift_deg"],
                    "max_abs_accel_x_mps2": m["max_abs_accel_x_mps2"],
                    "pass": bool(m["imu_spin_tilt_pass"]),
                    "summary": (
                        f"yaw={m['unwrapped_yaw_deg']} deg ({m['turns']} turns), "
                        f"max pitch={m['max_abs_pitch_drift_deg']} deg, "
                        f"max roll={m['max_abs_roll_drift_deg']} deg, "
                        f"max |ax|={m['max_abs_accel_x_mps2']} m/s^2{suffix}"
                    ),
                }
            else:
                raise ValueError(f"Unknown pin stage: {stage}")

            key = f"{stage}_{label.strip()}" if label.strip() else stage
            self._pinned_stages[key] = entry

        self._rebuild_cached_bytes()
        return {"ok": True, "stage": key, "entry": entry, "message": f"Pinned {key}: {entry['summary']}"}

    def clear_pinned_stages(self) -> dict[str, Any]:
        with self._lock:
            self._pinned_stages.clear()
        self._rebuild_cached_bytes()
        return {"ok": True, "message": "Cleared all pinned stage readings."}

    def save_verification_report(self, out_dir: Path | None = None) -> dict[str, Any]:
        """Writes timestamped Markdown + TOML verification reports to disk."""
        floor, align = self._run_one_analysis(fast_preview=False)
        now = time.monotonic()
        with self._lock:
            motion = self._motion.snapshot()
            wheel_eval = self._last_wheel_eval
            state = self._build_state_dict_locked(now)
            profile = state["profile"]
            effective_pose_source = state["effective_pose_source"]
            live_tf = state["live_tf"]
            pinned = dict(self._pinned_stages)

            # Report the exact poses that were evaluated during analysis.
            if effective_pose_source == "live_tf" and live_tf.get("available"):
                rep_base_h = (
                    float(live_tf["base_height_m"])
                    if live_tf.get("base_height_m") is not None
                    else float(profile["base_height_m"])
                )
                rep_lidar = live_tf["front_lidar"] or profile["front_lidar"]
                rep_cam = live_tf["front_camera"] or profile["front_camera"]
            else:
                rep_base_h = float(profile["base_height_m"])
                rep_lidar = profile["front_lidar"]
                rep_cam = profile["front_camera"]

        target_dir = (out_dir if out_dir is not None else default_reports_dir()).expanduser()
        target_dir.mkdir(parents=True, exist_ok=True)
        ts = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%d-%H%M%SZ")
        stem = f"{profile['vehicle']}-{ts}"
        md_path = target_dir / f"{stem}.md"
        toml_path = target_dir / f"{stem}.toml"

        tf_matches = bool(live_tf.get("matches_profile", True)) if live_tf.get("available") else True
        tf_mismatches = list(live_tf.get("mismatch_details") or [])

        md_text = format_verification_report_md(
            vehicle_name=profile["vehicle"],
            profile_path=profile["profile_path"],
            base_height_m=rep_base_h,
            lidar_pose=rep_lidar,
            camera_pose=rep_cam,
            floor=floor,
            align=align,
            motion=motion,
            wheel_eval=wheel_eval,
            effective_pose_source=effective_pose_source,
            tf_matches_profile=tf_matches,
            tf_mismatch_details=tf_mismatches,
            pinned_stages=pinned,
        )
        toml_text = format_verification_report_toml(
            vehicle_name=profile["vehicle"],
            profile_path=profile["profile_path"],
            base_height_m=rep_base_h,
            lidar_pose=rep_lidar,
            camera_pose=rep_cam,
            floor=floor,
            align=align,
            motion=motion,
            wheel_eval=wheel_eval,
            effective_pose_source=effective_pose_source,
            tf_matches_profile=tf_matches,
            tf_mismatch_details=tf_mismatches,
            pinned_stages=pinned,
        )
        md_path.write_text(md_text, encoding="utf-8")
        toml_path.write_text(toml_text, encoding="utf-8")
        return {
            "ok": True,
            "markdown_path": str(md_path),
            "toml_path": str(toml_path),
            "markdown": md_text,
        }


def _load_index_html() -> bytes:
    html_path = Path(__file__).resolve().parent / "index.html"
    return html_path.read_bytes()


def create_http_server(monitor: Any, host: str = "0.0.0.0", port: int = 8765) -> ThreadingHTTPServer:
    """Creates a zero-dependency threaded HTTP server serving the Web UI and JSON API."""
    index_bytes = _load_index_html()

    class _Handler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
            return

        def _send_bytes(self, status: int, content_type: str, body: bytes) -> None:
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _send_json(self, status: int, payload: Any) -> None:
            body = json.dumps(payload, separators=(",", ":")).encode("utf-8")
            self._send_bytes(status, "application/json; charset=utf-8", body)

        def _read_json_body(self) -> dict[str, Any]:
            length = int(self.headers.get("Content-Length", "0") or "0")
            if length <= 0:
                return {}
            raw = self.rfile.read(min(length, 65536))
            data = json.loads(raw.decode("utf-8"))
            return data if isinstance(data, dict) else {}

        def do_GET(self) -> None:  # noqa: N802
            path = self.path.split("?", 1)[0]
            if path in ("/", "/index.html"):
                self._send_bytes(HTTPStatus.OK, "text/html; charset=utf-8", index_bytes)
                return
            if path == "/api/state":
                try:
                    if hasattr(monitor, "get_state_bytes"):
                        self._send_bytes(HTTPStatus.OK, "application/json; charset=utf-8", monitor.get_state_bytes())
                    else:
                        self._send_json(HTTPStatus.OK, monitor.get_snapshot())
                except Exception as exc:  # noqa: BLE001
                    self._send_json(HTTPStatus.INTERNAL_SERVER_ERROR, {"error": str(exc)})
                return
            self._send_json(HTTPStatus.NOT_FOUND, {"error": f"Not found: {path}"})

        def do_POST(self) -> None:  # noqa: N802
            path = self.path.split("?", 1)[0]
            try:
                body = self._read_json_body()
                if path == "/api/commit/rgbd_tilt_height":
                    update_z = bool(body.get("update_z", True))
                    self._send_json(HTTPStatus.OK, monitor.commit_rgbd_tilt_height(update_z=update_z))
                elif path == "/api/commit/rgbd_yaw":
                    self._send_json(HTTPStatus.OK, monitor.commit_rgbd_yaw())
                elif path == "/api/lidar_cal":
                    action = str(body.get("action", ""))
                    self._send_json(HTTPStatus.OK, monitor.lidar_cal_action(action))
                elif path == "/api/motion/zero":
                    self._send_json(HTTPStatus.OK, monitor.zero_motion())
                elif path == "/api/motion/wheel_radius_eval":
                    dist = float(body["measured_dist_m"])
                    rad = float(body["wheel_radius_m"]) if body.get("wheel_radius_m") else None
                    self._send_json(HTTPStatus.OK, monitor.evaluate_wheel_radius(dist, rad))
                elif path == "/api/profile/reload":
                    self._send_json(HTTPStatus.OK, monitor.reload_profile())
                elif path == "/api/pose_source":
                    pose_source = str(body.get("pose_source", ""))
                    self._send_json(HTTPStatus.OK, monitor.set_pose_source(pose_source))
                elif path == "/api/pin":
                    stage = str(body.get("stage", ""))
                    label = str(body.get("label", ""))
                    self._send_json(HTTPStatus.OK, monitor.pin_stage(stage, label=label))
                elif path == "/api/pin/clear":
                    self._send_json(HTTPStatus.OK, monitor.clear_pinned_stages())
                elif path == "/api/report/save":
                    self._send_json(HTTPStatus.OK, monitor.save_verification_report())
                else:
                    self._send_json(HTTPStatus.NOT_FOUND, {"error": f"Unknown endpoint: {path}"})
            except ValueError as exc:
                self._send_json(HTTPStatus.BAD_REQUEST, {"error": str(exc)})
            except Exception as exc:  # noqa: BLE001
                self._send_json(HTTPStatus.INTERNAL_SERVER_ERROR, {"error": str(exc)})

    class _ReusableThreadingHTTPServer(ThreadingHTTPServer):
        allow_reuse_address = True

    return _ReusableThreadingHTTPServer((host, port), _Handler)
