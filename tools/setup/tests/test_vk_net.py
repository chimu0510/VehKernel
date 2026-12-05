# SPDX-License-Identifier: GPL-3.0-or-later
"""Unit tests for tools/setup/vk_net.py."""

from __future__ import annotations

import importlib.util
import io
import os
import stat
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

SETUP_DIR = Path(__file__).resolve().parent.parent
TOOL = SETUP_DIR / "vk_net.py"
EXAMPLE_CONFIG = SETUP_DIR / "cyclonedds" / "networks.toml.example"


def load_module():
    spec = importlib.util.spec_from_file_location("vk_net", TOOL)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules["vk_net"] = module
    spec.loader.exec_module(module)
    return module


vk_net = load_module()


class FakeSystemOps:
    """In-memory fake SystemOps that records commands and supports scripted responses."""

    def __init__(
        self,
        *,
        environ: dict[str, str] | None = None,
        uid: int = 1000,
        bins: set[str] | None = None,
        handlers: dict[tuple[str, ...], object] | None = None,
    ) -> None:
        self._environ = dict(environ) if environ is not None else {}
        self._uid = uid
        self._bins = set(bins) if bins is not None else {"ip", "systemctl", "ros2", "ssh"}
        self._handlers = dict(handlers) if handlers is not None else {}
        self.calls: list[tuple[list[str], dict[str, str] | None, int | float | None]] = []
        self.detached: list[bool] = []

    @property
    def environ(self) -> dict[str, str]:
        return dict(self._environ)

    def getuid(self) -> int:
        return self._uid

    def which(self, cmd: str) -> str | None:
        return f"/usr/bin/{cmd}" if cmd in self._bins else None

    def run_cmd(
        self,
        argv: list[str],
        *,
        env_overrides: dict[str, str] | None = None,
        timeout: int | float | None = None,
        detach_stdio: bool = False,
    ) -> vk_net.CmdResult:
        self.calls.append((list(argv), dict(env_overrides) if env_overrides else None, timeout))
        self.detached.append(detach_stdio)
        key = tuple(argv)
        if key in self._handlers:
            outcome = self._handlers[key]
            if isinstance(outcome, BaseException):
                raise outcome
            if callable(outcome):
                return outcome(argv, env_overrides, timeout)
            assert isinstance(outcome, vk_net.CmdResult)
            return outcome
        return vk_net.CmdResult(returncode=0)


SAMPLE_TOML = """\
# Comment line
default_role = "desktop"

[profiles.lan]
description = "Router / LAN (192.168.0.0/24)"
desktop_interface = "enp8s0"
desktop_ip = "192.168.0.138"
companion_interface = "wlan0"
companion_ip = "192.168.0.172"
companion_ssh = "ubuntu@192.168.0.172"

[profiles.hotspot]
description = "Laptop Wi-Fi hotspot (10.42.0.0/24)"
desktop_interface = "wlp7s0"
desktop_ip = "10.42.0.1"
companion_interface = "wlan0"
companion_ip = "10.42.0.54"
companion_ssh = "ubuntu@10.42.0.54"
"""


def test_vk_net_is_executable() -> None:
    mode = TOOL.stat().st_mode
    assert mode & stat.S_IXUSR


def test_example_config_validates_with_tomllib_and_fallback() -> None:
    assert EXAMPLE_CONFIG.is_file()
    raw = EXAMPLE_CONFIG.read_text(encoding="utf-8")
    assert "ubuntu@" in raw

    cfg_stdlib = vk_net.load_config(EXAMPLE_CONFIG, force_fallback=False)
    cfg_fallback = vk_net.load_config(EXAMPLE_CONFIG, force_fallback=True)
    assert cfg_stdlib == cfg_fallback
    assert cfg_stdlib.default_role == "desktop"
    assert set(cfg_stdlib.profiles) == {"lan", "hotspot"}
    assert cfg_stdlib.profiles["lan"].companion_ssh == "ubuntu@192.168.0.172"
    assert cfg_stdlib.profiles["hotspot"].desktop_interface == "wlp7s0"


def test_toml_fallback_parser_handles_escapes_comments_and_errors() -> None:
    text = """\
    # leading comment
    default_role = "companion" # inline comment

    [profiles.test-net]
    description = "Quoted \\"hash #1\\"\\\\path"
    desktop_interface = 'eth0'
    desktop_ip = "192.168.1.10"
    companion_interface = "wlan0"
    companion_ip = "192.168.1.20"
    """
    parsed = vk_net.parse_toml(text, force_fallback=True)
    assert parsed["default_role"] == "companion"
    assert parsed["profiles"]["test-net"]["description"] == 'Quoted "hash #1"\\path'
    assert parsed["profiles"]["test-net"]["desktop_interface"] == "eth0"

    with pytest.raises(vk_net.TomlParseError):
        vk_net.parse_toml('[profiles.bad\nkey = "val"', force_fallback=True)
    with pytest.raises(vk_net.TomlParseError):
        vk_net.parse_toml('key = "unclosed', force_fallback=True)


def test_load_config_validation_errors(tmp_path: Path) -> None:
    missing = tmp_path / "missing.toml"
    with pytest.raises(vk_net.VkNetError, match="Config file not found"):
        vk_net.load_config(missing)

    bad_role = tmp_path / "bad_role.toml"
    bad_role.write_text('default_role = "robot"\n[profiles.lan]\n', encoding="utf-8")
    with pytest.raises(vk_net.VkNetError, match="Invalid default_role"):
        vk_net.load_config(bad_role)

    missing_field = tmp_path / "missing_field.toml"
    missing_field.write_text(
        '[profiles.lan]\ndesktop_interface = "enp8s0"\n',
        encoding="utf-8",
    )
    with pytest.raises(vk_net.VkNetError, match="desktop_ip"):
        vk_net.load_config(missing_field)


def test_render_cyclonedds_xml_for_desktop_and_companion() -> None:
    cfg = vk_net.load_config(EXAMPLE_CONFIG)
    lan = cfg.profiles["lan"]

    desktop_xml = vk_net.render_cyclonedds_xml(lan, "desktop")
    companion_xml = vk_net.render_cyclonedds_xml(lan, "companion")

    ns = {"c": "https://cdds.io/config"}
    d_root = ET.fromstring(desktop_xml)
    assert d_root.find(".//c:NetworkInterface", ns).attrib["name"] == "enp8s0"
    assert d_root.find(".//c:Peer", ns).attrib["address"] == "192.168.0.172"
    assert d_root.find(".//c:AllowMulticast", ns).text == "spdp"
    assert d_root.find(".//c:MaxMessageSize", ns).text == "1400B"
    assert d_root.find(".//c:FragmentSize", ns).text == "1400B"
    assert d_root.find(".//c:SocketReceiveBufferSize", ns).attrib["min"] == "8MB"
    assert d_root.find(".//c:AutoReschedNackDelay", ns).text == "200ms"
    assert d_root.find(".//c:RetransmitMerging", ns).text == "adaptive"
    assert d_root.find(".//c:MaxQueuedRexmitBytes", ns).text == "512kB"
    assert d_root.find(".//c:BurstSize/c:MaxRexmit", ns).text == "64kB"
    assert d_root.find(".//c:Watermarks/c:WhcHigh", ns).text == "500kB"

    c_root = ET.fromstring(companion_xml)
    assert c_root.find(".//c:NetworkInterface", ns).attrib["name"] == "wlan0"
    assert c_root.find(".//c:Peer", ns).attrib["address"] == "192.168.0.138"


def test_switch_symlink_replaces_regular_file_and_other_symlinks(tmp_path: Path) -> None:
    cfg_dir = tmp_path / "vehkernel"
    networks_dir = cfg_dir / "networks"
    networks_dir.mkdir(parents=True)
    lan_xml = networks_dir / "lan.xml"
    hotspot_xml = networks_dir / "hotspot.xml"
    lan_xml.write_text("<lan/>", encoding="utf-8")
    hotspot_xml.write_text("<hotspot/>", encoding="utf-8")

    link_path = cfg_dir / "cyclonedds.xml"
    link_path.write_text("legacy regular file", encoding="utf-8")
    assert not link_path.is_symlink()

    vk_net.switch_symlink(link_path, lan_xml)
    assert link_path.is_symlink()
    assert Path(os.readlink(link_path)) == lan_xml.resolve()
    assert link_path.read_text(encoding="utf-8") == "<lan/>"

    vk_net.switch_symlink(link_path, hotspot_xml)
    assert link_path.is_symlink()
    assert Path(os.readlink(link_path)) == hotspot_xml.resolve()
    assert link_path.read_text(encoding="utf-8") == "<hotspot/>"

    leftovers = [p for p in cfg_dir.iterdir() if p.name.startswith(".cyclonedds.xml.tmp")]
    assert leftovers == []


def test_auto_matching_exact_subnet_none_and_ambiguous(tmp_path: Path) -> None:
    cfg_file = tmp_path / "networks.toml"
    cfg_file.write_text(SAMPLE_TOML, encoding="utf-8")
    cfg = vk_net.load_config(cfg_file)

    # Exact match for desktop
    matched = vk_net.match_profile_by_ip(cfg, "desktop", [("enp8s0", "192.168.0.138")])
    assert matched.name == "lan"

    # Exact match for companion
    matched_comp = vk_net.match_profile_by_ip(cfg, "companion", [("wlan0", "10.42.0.54")])
    assert matched_comp.name == "hotspot"

    # /24 fallback when exact IP differs slightly
    matched_sub = vk_net.match_profile_by_ip(cfg, "desktop", [("wlp7s0", "10.42.0.99")])
    assert matched_sub.name == "hotspot"

    # No match
    with pytest.raises(vk_net.VkNetError, match="No profile matches"):
        vk_net.match_profile_by_ip(cfg, "desktop", [("eth0", "172.16.0.5")])

    # Ambiguous match (both interfaces up)
    with pytest.raises(vk_net.VkNetError, match="Ambiguous exact IP match"):
        vk_net.match_profile_by_ip(
            cfg,
            "desktop",
            [("enp8s0", "192.168.0.138"), ("wlp7s0", "10.42.0.1")],
        )


def test_use_no_restart_and_desktop_restart(tmp_path: Path) -> None:
    cfg_file = tmp_path / "networks.toml"
    cfg_file.write_text(SAMPLE_TOML, encoding="utf-8")
    cfg_dir = tmp_path / "cfg"

    ops_no_restart = FakeSystemOps()
    out = io.StringIO()
    err = io.StringIO()
    rc = vk_net.main(
        ["--config", str(cfg_file), "--config-dir", str(cfg_dir), "use", "lan", "--no-restart"],
        ops=ops_no_restart,
        out=out,
        err=err,
    )
    assert rc == 0, err.getvalue()
    assert ops_no_restart.calls == []
    assert (cfg_dir / "cyclonedds.xml").is_symlink()
    assert (cfg_dir / "networks" / "lan.xml").is_file()
    assert (cfg_dir / "networks" / "hotspot.xml").is_file()

    # Desktop restart when ros2 is NOT on PATH -> sources /opt/ros/jazzy/setup.bash in separate stop/start
    ops_desktop = FakeSystemOps(bins={"ip", "systemctl", "ssh"})
    out2 = io.StringIO()
    rc2 = vk_net.main(
        ["--config", str(cfg_file), "--config-dir", str(cfg_dir), "use", "hotspot"],
        ops=ops_desktop,
        out=out2,
        err=io.StringIO(),
    )
    assert rc2 == 0
    assert len(ops_desktop.calls) == 2
    stop_argv, _, _ = ops_desktop.calls[0]
    start_argv, _, _ = ops_desktop.calls[1]
    assert stop_argv[:2] == ["bash", "-lc"]
    assert "source /opt/ros/jazzy/setup.bash && ros2 daemon stop" == stop_argv[2]
    assert start_argv[:2] == ["bash", "-lc"]
    assert "source /opt/ros/jazzy/setup.bash && ros2 daemon start </dev/null >/dev/null 2>&1" == start_argv[2]


def test_use_companion_restart_and_timeout_kill_fallback(tmp_path: Path) -> None:
    cfg_file = tmp_path / "networks.toml"
    cfg_file.write_text(SAMPLE_TOML, encoding="utf-8")
    cfg_dir = tmp_path / "cfg"

    # Normal companion restart sets XDG_RUNTIME_DIR when unset
    ops_normal = FakeSystemOps(environ={}, uid=1001)
    out = io.StringIO()
    err = io.StringIO()
    rc = vk_net.main(
        ["--config", str(cfg_file), "--config-dir", str(cfg_dir), "use", "hotspot", "--role", "companion"],
        ops=ops_normal,
        out=out,
        err=err,
    )
    assert rc == 0, err.getvalue()
    assert ops_normal.calls[0][0] == ["systemctl", "--user", "restart", "vehkernel-bridge.service"]
    assert ops_normal.calls[0][1]["XDG_RUNTIME_DIR"] == "/run/user/1001"
    assert ops_normal.calls[0][2] == 10
    assert ops_normal.calls[1][0] == ["ros2", "daemon", "stop"]
    assert ops_normal.calls[2][0] == ["ros2", "daemon", "start"]

    # Timeout on restart -> kill -s KILL + start (never pkill)
    ops_timeout = FakeSystemOps(
        environ={"XDG_RUNTIME_DIR": "/run/user/1000"},
        handlers={
            ("systemctl", "--user", "restart", "vehkernel-bridge.service"): subprocess.TimeoutExpired(
                cmd="systemctl", timeout=10
            )
        },
    )
    out2 = io.StringIO()
    rc2 = vk_net.main(
        ["--config", str(cfg_file), "--config-dir", str(cfg_dir), "use", "lan", "--role", "companion"],
        ops=ops_timeout,
        out=out2,
        err=io.StringIO(),
    )
    assert rc2 == 0
    cmds = [c[0] for c in ops_timeout.calls]
    assert cmds == [
        ["systemctl", "--user", "restart", "vehkernel-bridge.service"],
        ["systemctl", "--user", "kill", "--kill-whom=main", "-s", "KILL", "vehkernel-bridge.service"],
        ["systemctl", "--user", "start", "vehkernel-bridge.service"],
        ["ros2", "daemon", "stop"],
        ["ros2", "daemon", "start"],
    ]
    assert all("pkill" not in " ".join(c) for c in cmds)


def test_use_sync_companion_runs_ssh(tmp_path: Path) -> None:
    cfg_file = tmp_path / "networks.toml"
    cfg_file.write_text(SAMPLE_TOML, encoding="utf-8")
    cfg_dir = tmp_path / "cfg"

    ops = FakeSystemOps()
    out = io.StringIO()
    err = io.StringIO()
    rc = vk_net.main(
        ["--config", str(cfg_file), "--config-dir", str(cfg_dir), "use", "hotspot", "--sync-companion"],
        ops=ops,
        out=out,
        err=err,
    )
    assert rc == 0, err.getvalue()
    ssh_calls = [c[0] for c in ops.calls if c[0][0] == "ssh"]
    assert len(ssh_calls) == 1
    assert ssh_calls[0][:6] == ["ssh", "-o", "ConnectTimeout=5", "-o", "BatchMode=yes", "ubuntu@10.42.0.54"]
    assert "vk-net use hotspot --role companion" in ssh_calls[0][6]
    assert "~/vk_ws/src/VehKernel/tools/setup/vk_net.py use hotspot --role companion" in ssh_calls[0][6]

    # --sync-companion from companion role is rejected
    err2 = io.StringIO()
    rc2 = vk_net.main(
        [
            "--config",
            str(cfg_file),
            "--config-dir",
            str(cfg_dir),
            "--role",
            "companion",
            "use",
            "hotspot",
            "--sync-companion",
        ],
        ops=FakeSystemOps(),
        out=io.StringIO(),
        err=err2,
    )
    assert rc2 == 1
    assert "desktop" in err2.getvalue()


def test_status_list_render_and_missing_ip_binary(tmp_path: Path) -> None:
    cfg_file = tmp_path / "networks.toml"
    cfg_file.write_text(SAMPLE_TOML, encoding="utf-8")
    cfg_dir = tmp_path / "cfg"

    # Render first
    out_render = io.StringIO()
    rc_r = vk_net.main(
        ["--config", str(cfg_file), "--config-dir", str(cfg_dir), "render"],
        ops=FakeSystemOps(),
        out=out_render,
        err=io.StringIO(),
    )
    assert rc_r == 0
    assert (cfg_dir / "networks" / "lan.xml").is_file()
    assert (cfg_dir / "networks" / "hotspot.xml").is_file()

    # Activate lan without restart, then check status with scripted ip output
    vk_net.main(
        ["--config", str(cfg_file), "--config-dir", str(cfg_dir), "use", "lan", "--no-restart"],
        ops=FakeSystemOps(),
        out=io.StringIO(),
        err=io.StringIO(),
    )
    ip_out = (
        "lo               UNKNOWN        127.0.0.1/8\n"
        "enp8s0           UP             192.168.0.138/24 metric 100\n"
    )
    ops_status = FakeSystemOps(
        handlers={("ip", "-4", "-brief", "addr"): vk_net.CmdResult(returncode=0, stdout=ip_out)}
    )
    out_status = io.StringIO()
    rc_s = vk_net.main(
        ["--config", str(cfg_file), "--config-dir", str(cfg_dir), "status"],
        ops=ops_status,
        out=out_status,
        err=io.StringIO(),
    )
    assert rc_s == 0
    text = out_status.getvalue()
    assert "profile: lan" in text
    assert "enp8s0=192.168.0.138" in text
    assert "127.0.0.1" not in text
    assert "* lan:" in text
    assert "  hotspot:" in text

    # `list` with missing `ip` binary degrades gracefully
    out_list = io.StringIO()
    rc_l = vk_net.main(
        ["--config", str(cfg_file), "--config-dir", str(cfg_dir), "list"],
        ops=FakeSystemOps(bins=set()),
        out=out_list,
        err=io.StringIO(),
    )
    assert rc_l == 0
    assert "(none detected)" in out_list.getvalue()


def test_ros2_daemon_uses_bridge_env_and_cyclonedds_defaults(tmp_path: Path) -> None:
    cfg_file = tmp_path / "networks.toml"
    cfg_file.write_text(SAMPLE_TOML, encoding="utf-8")
    cfg_dir = tmp_path / "cfg"
    cfg_dir.mkdir(parents=True)
    (cfg_dir / "bridge.env").write_text(
        "# Vehkernel bridge environment\n\nROS_DOMAIN_ID=42\nRMW_IMPLEMENTATION=rmw_cyclonedds_cpp\n",
        encoding="utf-8",
    )

    ops = FakeSystemOps(environ={}, uid=1000)
    err = io.StringIO()
    rc = vk_net.main(
        ["--config", str(cfg_file), "--config-dir", str(cfg_dir), "use", "hotspot", "--role", "companion"],
        ops=ops,
        out=io.StringIO(),
        err=err,
    )
    assert rc == 0, err.getvalue()

    ros_calls = [c for c in ops.calls if c[0][0] == "ros2"]
    assert len(ros_calls) == 2
    for argv, env_overrides, _ in ros_calls:
        assert argv in (["ros2", "daemon", "stop"], ["ros2", "daemon", "start"])
        assert env_overrides == {
            "ROS_DOMAIN_ID": "42",
            "RMW_IMPLEMENTATION": "rmw_cyclonedds_cpp",
            "CYCLONEDDS_URI": f"file://{cfg_dir.resolve()}/cyclonedds.xml",
        }

    # Existing ops.environ values are preserved and not overwritten by bridge.env
    ops_existing = FakeSystemOps(
        environ={
            "ROS_DOMAIN_ID": "7",
            "RMW_IMPLEMENTATION": "rmw_cyclonedds_cpp",
            "CYCLONEDDS_URI": "file:///custom/dds.xml",
        }
    )
    rc2 = vk_net.main(
        ["--config", str(cfg_file), "--config-dir", str(cfg_dir), "use", "lan"],
        ops=ops_existing,
        out=io.StringIO(),
        err=io.StringIO(),
    )
    assert rc2 == 0
    assert ops_existing.calls[0][1] is None


def test_ros2_daemon_stop_timeout_and_nonzero_fallback(tmp_path: Path) -> None:
    cfg_file = tmp_path / "networks.toml"
    cfg_file.write_text(SAMPLE_TOML, encoding="utf-8")
    cfg_dir = tmp_path / "cfg"

    # 1) ros2 on PATH: start detaches stdio; stop TimeoutExpired -> pkill (exit 1 ignored) -> start
    ops_timeout = FakeSystemOps(
        handlers={
            ("ros2", "daemon", "stop"): subprocess.TimeoutExpired(cmd="ros2 daemon stop", timeout=10),
            ("pkill", "-9", "-f", "_ros2_daemon"): vk_net.CmdResult(returncode=1),
        }
    )
    out1 = io.StringIO()
    err1 = io.StringIO()
    rc1 = vk_net.main(
        ["--config", str(cfg_file), "--config-dir", str(cfg_dir), "use", "hotspot"],
        ops=ops_timeout,
        out=out1,
        err=err1,
    )
    assert rc1 == 0, err1.getvalue()
    assert [c[0] for c in ops_timeout.calls] == [
        ["ros2", "daemon", "stop"],
        ["pkill", "-9", "-f", "_ros2_daemon"],
        ["ros2", "daemon", "start"],
    ]
    assert ops_timeout.detached == [False, False, True]
    assert "ros2 daemon stop timed out; killing wedged daemon" in out1.getvalue()
    assert "[ok] Restarted ros2 daemon" in out1.getvalue()

    # 2) ros2 NOT on PATH: bash-sourced stop TimeoutExpired -> pkill -> redirected start
    stop_bash = "source /opt/ros/jazzy/setup.bash && ros2 daemon stop"
    start_bash = "source /opt/ros/jazzy/setup.bash && ros2 daemon start </dev/null >/dev/null 2>&1"
    ops_bash_timeout = FakeSystemOps(
        bins={"ip", "systemctl", "ssh"},
        handlers={
            ("bash", "-lc", stop_bash): subprocess.TimeoutExpired(cmd=stop_bash, timeout=10),
            ("pkill", "-9", "-f", "_ros2_daemon"): vk_net.CmdResult(returncode=0),
        },
    )
    out2 = io.StringIO()
    rc2 = vk_net.main(
        ["--config", str(cfg_file), "--config-dir", str(cfg_dir), "use", "lan"],
        ops=ops_bash_timeout,
        out=out2,
        err=io.StringIO(),
    )
    assert rc2 == 0
    assert [c[0] for c in ops_bash_timeout.calls] == [
        ["bash", "-lc", stop_bash],
        ["pkill", "-9", "-f", "_ros2_daemon"],
        ["bash", "-lc", start_bash],
    ]
    assert "ros2 daemon stop timed out; killing wedged daemon" in out2.getvalue()

    # 3) ros2 daemon stop returns non-zero (e.g. wedged XML-RPC) -> pkill -> start
    ops_nonzero = FakeSystemOps(
        handlers={
            ("ros2", "daemon", "stop"): vk_net.CmdResult(returncode=1, stderr="XML-RPC connection failed"),
        }
    )
    out3 = io.StringIO()
    rc3 = vk_net.main(
        ["--config", str(cfg_file), "--config-dir", str(cfg_dir), "use", "hotspot"],
        ops=ops_nonzero,
        out=out3,
        err=io.StringIO(),
    )
    assert rc3 == 0
    assert [c[0] for c in ops_nonzero.calls] == [
        ["ros2", "daemon", "stop"],
        ["pkill", "-9", "-f", "_ros2_daemon"],
        ["ros2", "daemon", "start"],
    ]
    assert "ros2 daemon stop failed (XML-RPC connection failed); killing wedged daemon" in out3.getvalue()


def test_real_system_ops_detach_stdio_does_not_hang_on_background_child() -> None:
    ops = vk_net.RealSystemOps()
    res = ops.run_cmd(
        ["sh", "-c", "sleep 2 &"],
        timeout=0.5,
        detach_stdio=True,
    )
    assert res.returncode == 0


