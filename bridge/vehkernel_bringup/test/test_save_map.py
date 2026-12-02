# SPDX-License-Identifier: GPL-3.0-or-later
"""Unit tests for vehkernel_bringup.save_map (no live ROS2 graph required)."""

from __future__ import annotations

import sys
from pathlib import Path
from unittest import mock

import pytest

_PKG_ROOT = Path(__file__).resolve().parent.parent
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from vehkernel_bringup import save_map  # noqa: E402


@pytest.mark.parametrize("bad_name", ["", "../escape", "a/b", "a\\b", ".hidden", "-dash"])
def test_validate_map_name_rejects_traversal_and_bad_names(bad_name: str) -> None:
    with pytest.raises(save_map.SaveMapError):
        save_map.validate_map_name(bad_name)


def test_resolve_map_dir_uses_output_dir(tmp_path: Path) -> None:
    target = save_map.resolve_map_dir("office_floor_1", tmp_path)
    assert target == (tmp_path / "office_floor_1").resolve()


def test_main_invokes_serialize_and_map_saver(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    with (
        mock.patch.object(save_map, "serialize_slam_toolbox_map") as mock_ser,
        mock.patch.object(save_map, "save_occupancy_grid") as mock_grid,
    ):
        rc = save_map.main(["lab", "--output-dir", str(tmp_path), "--timeout", "5.0"])

    assert rc == 0
    expected_dir = (tmp_path / "lab").resolve()
    assert expected_dir.is_dir()
    expected_prefix = expected_dir / "map"
    mock_ser.assert_called_once_with(
        expected_prefix,
        service_name="/slam_toolbox/serialize_map",
        timeout_sec=5.0,
    )
    mock_grid.assert_called_once_with(expected_prefix, timeout_sec=5.0)
    assert "Saved map 'lab'" in capsys.readouterr().out


def test_main_returns_nonzero_on_invalid_name(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    rc = save_map.main(["../bad", "--output-dir", str(tmp_path)])
    assert rc == 1
    assert "invalid map name" in capsys.readouterr().err


def test_save_occupancy_grid_prefers_map_saver_cli_when_on_path(tmp_path: Path) -> None:
    prefix = tmp_path / "map"
    with (
        mock.patch("shutil.which", return_value="/opt/ros/jazzy/lib/nav2_map_server/map_saver_cli"),
        mock.patch("subprocess.run") as mock_run,
    ):
        mock_run.return_value = mock.Mock(returncode=0, stdout="", stderr="")
        save_map.save_occupancy_grid(prefix, timeout_sec=7.0)

    mock_run.assert_called_once()
    cmd = mock_run.call_args.args[0]
    assert cmd == ["/opt/ros/jazzy/lib/nav2_map_server/map_saver_cli", "-f", str(prefix)]


def test_save_occupancy_grid_raises_on_nonzero_exit(tmp_path: Path) -> None:
    prefix = tmp_path / "map"
    with (
        mock.patch("shutil.which", return_value=None),
        mock.patch("subprocess.run") as mock_run,
    ):
        mock_run.return_value = mock.Mock(returncode=2, stdout="", stderr="no map received")
        with pytest.raises(save_map.SaveMapError, match="no map received"):
            save_map.save_occupancy_grid(prefix)


def test_main_rtabmap_with_db_override_copies_atomically_and_saves_grid(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    src_db = tmp_path / "active.db"
    src_db.write_bytes(b"SQLite format 3\x00rtabmap-data")
    maps_root = tmp_path / "maps"

    with mock.patch.object(save_map, "save_occupancy_grid") as mock_grid:
        rc = save_map.main(
            [
                "lab_3d",
                "--backend",
                "rtabmap",
                "--rtabmap-db",
                str(src_db),
                "--output-dir",
                str(maps_root),
                "--timeout",
                "8.0",
            ]
        )

    assert rc == 0
    expected_dir = (maps_root / "lab_3d").resolve()
    saved_db = expected_dir / "rtabmap.db"
    assert saved_db.is_file()
    assert saved_db.read_bytes() == b"SQLite format 3\x00rtabmap-data"
    assert list(expected_dir.glob("*.tmp")) == []
    mock_grid.assert_called_once_with(expected_dir / "map", timeout_sec=8.0)
    assert "Saved map 'lab_3d' (rtabmap)" in capsys.readouterr().out


def test_main_rtabmap_db_implies_rtabmap_under_auto(tmp_path: Path) -> None:
    src_db = tmp_path / "active.db"
    src_db.write_bytes(b"db-bytes")
    maps_root = tmp_path / "maps"

    with (
        mock.patch.object(save_map, "detect_backend") as mock_detect,
        mock.patch.object(save_map, "save_occupancy_grid") as mock_grid,
    ):
        rc = save_map.main(["lab_auto", "--rtabmap-db", str(src_db), "--output-dir", str(maps_root)])

    assert rc == 0
    mock_detect.assert_not_called()
    assert (maps_root / "lab_auto" / "rtabmap.db").read_bytes() == b"db-bytes"
    mock_grid.assert_called_once_with((maps_root / "lab_auto" / "map").resolve(), timeout_sec=15.0)


def test_main_rejects_rtabmap_db_with_slam_toolbox_backend(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    src_db = tmp_path / "active.db"
    src_db.write_bytes(b"db-bytes")
    rc = save_map.main(
        ["lab", "--backend", "slam_toolbox", "--rtabmap-db", str(src_db), "--output-dir", str(tmp_path)]
    )
    assert rc == 1
    assert "--rtabmap-db cannot be used with --backend slam_toolbox" in capsys.readouterr().err


def test_main_auto_detects_rtabmap_backend(tmp_path: Path) -> None:
    with (
        mock.patch.object(save_map, "detect_backend", return_value="rtabmap") as mock_detect,
        mock.patch.object(save_map, "save_rtabmap_database") as mock_rtab,
        mock.patch.object(save_map, "serialize_slam_toolbox_map") as mock_slam,
        mock.patch.object(save_map, "save_occupancy_grid") as mock_grid,
    ):
        rc = save_map.main(["floor1", "--output-dir", str(tmp_path), "--timeout", "6.0"])

    assert rc == 0
    mock_detect.assert_called_once()
    mock_slam.assert_not_called()
    expected_dir = (tmp_path / "floor1").resolve()
    mock_rtab.assert_called_once_with(
        expected_dir / "rtabmap.db",
        source_db=None,
        backup_service="/rtabmap/backup",
        node_name="/rtabmap",
        timeout_sec=6.0,
    )
    mock_grid.assert_called_once_with(expected_dir / "map", timeout_sec=6.0)


def test_save_rtabmap_database_raises_when_source_missing(tmp_path: Path) -> None:
    missing = tmp_path / "missing.db"
    target = tmp_path / "out" / "rtabmap.db"
    with pytest.raises(save_map.SaveMapError, match="source file not found"):
        save_map.save_rtabmap_database(target, source_db=missing)
    assert not target.exists()


def test_save_rtabmap_database_uses_backup_and_resolve(tmp_path: Path) -> None:
    backed_up = tmp_path / "rtabmap_active.db.back"
    backed_up.write_bytes(b"backup-snapshot")
    target = tmp_path / "maps" / "office" / "rtabmap.db"

    with mock.patch.object(save_map, "_backup_and_resolve_rtabmap_db", return_value=backed_up) as mock_backup:
        result = save_map.save_rtabmap_database(target, timeout_sec=4.0)

    assert result == target
    assert target.read_bytes() == b"backup-snapshot"
    mock_backup.assert_called_once_with(
        backup_service="/rtabmap/backup",
        node_name="/rtabmap",
        timeout_sec=4.0,
    )


def test_detect_backend_identifies_live_services() -> None:
    fake_node = mock.Mock()
    fake_node.get_service_names_and_types.return_value = [
        ("/rtabmap/backup", ["std_srvs/srv/Empty"]),
        ("/rosout/get_parameters", ["rcl_interfaces/srv/GetParameters"]),
    ]

    @save_map.contextmanager
    def _fake_ros_node(_name: str):
        yield mock.Mock(), fake_node

    with mock.patch.object(save_map, "_ros_node", side_effect=_fake_ros_node):
        assert save_map.detect_backend(probe_sec=0.05) == "rtabmap"

    fake_node.get_service_names_and_types.return_value = [
        ("/slam_toolbox/serialize_map", ["slam_toolbox/srv/SerializePoseGraph"]),
    ]
    with mock.patch.object(save_map, "_ros_node", side_effect=_fake_ros_node):
        assert save_map.detect_backend(probe_sec=0.05) == "slam_toolbox"

    fake_node.get_service_names_and_types.return_value = []
    with mock.patch.object(save_map, "_ros_node", side_effect=_fake_ros_node):
        assert save_map.detect_backend(probe_sec=0.0) == "slam_toolbox"
