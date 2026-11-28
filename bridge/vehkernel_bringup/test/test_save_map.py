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
