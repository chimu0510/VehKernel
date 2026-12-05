#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""CycloneDDS network profile switcher CLI for Vehkernel."""

from __future__ import annotations

import argparse
import ipaddress
import os
import shlex
import shutil
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Protocol, TextIO
from xml.sax.saxutils import escape as xml_escape

DEFAULT_CONFIG_PATH = Path("~/.config/vehkernel/networks.toml")
DEFAULT_CONFIG_DIR = Path("~/.config/vehkernel")
VALID_ROLES = ("desktop", "companion")
SYSTEMCTL_RESTART_TIMEOUT_S = 10
ROS_DAEMON_TIMEOUT_S = 10
SSH_CONNECT_TIMEOUT_S = 5
ROS_SETUP_BASH = "/opt/ros/jazzy/setup.bash"
FALLBACK_REMOTE_SCRIPT = "~/vk_ws/src/VehKernel/tools/setup/vk_net.py"


class VkNetError(Exception):
    """Raised when configuration, network matching, or command execution fails."""


class TomlParseError(VkNetError, ValueError):
    """Raised when a TOML file cannot be parsed."""


@dataclass(frozen=True)
class CmdResult:
    """Result of running an external command."""

    returncode: int
    stdout: str = ""
    stderr: str = ""


class SystemOps(Protocol):
    """Injectable OS and process interface for unit testing."""

    @property
    def environ(self) -> dict[str, str]: ...

    def getuid(self) -> int: ...

    def which(self, cmd: str) -> str | None: ...

    def run_cmd(
        self,
        argv: list[str],
        *,
        env_overrides: dict[str, str] | None = None,
        timeout: int | float | None = None,
        detach_stdio: bool = False,
    ) -> CmdResult: ...


class RealSystemOps:
    """Production implementation of SystemOps backed by subprocess and os."""

    @property
    def environ(self) -> dict[str, str]:
        return dict(os.environ)

    def getuid(self) -> int:
        return os.getuid()

    def which(self, cmd: str) -> str | None:
        return shutil.which(cmd)

    def run_cmd(
        self,
        argv: list[str],
        *,
        env_overrides: dict[str, str] | None = None,
        timeout: int | float | None = None,
        detach_stdio: bool = False,
    ) -> CmdResult:
        run_env = dict(os.environ)
        if env_overrides:
            run_env.update(env_overrides)
        if detach_stdio:
            proc = subprocess.run(
                argv,
                env=run_env,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True,
                timeout=timeout,
                check=False,
            )
            return CmdResult(returncode=proc.returncode)
        proc = subprocess.run(
            argv,
            env=run_env,
            stdin=subprocess.DEVNULL,
            capture_output=True,
            text=True,
            timeout=timeout,
            check=False,
        )
        return CmdResult(returncode=proc.returncode, stdout=proc.stdout, stderr=proc.stderr)


@dataclass(frozen=True)
class NetworkProfile:
    """Single CycloneDDS network profile."""

    name: str
    description: str
    desktop_interface: str
    desktop_ip: str
    companion_interface: str
    companion_ip: str
    companion_ssh: str = ""


@dataclass(frozen=True)
class NetConfig:
    """Parsed networks.toml configuration."""

    default_role: str
    profiles: dict[str, NetworkProfile]


def _strip_toml_comment(line: str) -> str:
    """Strip an unquoted `#` comment from a single TOML line."""
    in_double = False
    in_single = False
    escaped = False
    for idx, ch in enumerate(line):
        if escaped:
            escaped = False
            continue
        if in_double:
            if ch == "\\":
                escaped = True
            elif ch == '"':
                in_double = False
        elif in_single:
            if ch == "'":
                in_single = False
        else:
            if ch == '"':
                in_double = True
            elif ch == "'":
                in_single = True
            elif ch == "#":
                return line[:idx]
    return line


def _unescape_double_quoted(raw: str, line_no: int) -> str:
    """Decode basic TOML double-quoted string escapes."""
    escapes = {
        '"': '"',
        "\\": "\\",
        "n": "\n",
        "r": "\r",
        "t": "\t",
        "b": "\b",
        "f": "\f",
    }
    out: list[str] = []
    idx = 0
    while idx < len(raw):
        ch = raw[idx]
        if ch != "\\":
            out.append(ch)
            idx += 1
            continue
        idx += 1
        if idx >= len(raw):
            raise TomlParseError(f"Line {line_no}: trailing backslash in string")
        esc = raw[idx]
        if esc not in escapes:
            raise TomlParseError(f"Line {line_no}: unsupported escape \\{esc}")
        out.append(escapes[esc])
        idx += 1
    return "".join(out)


def _parse_toml_string(raw_val: str, line_no: int) -> str:
    """Parse a single-line TOML basic or literal string."""
    val = raw_val.strip()
    if len(val) < 2:
        raise TomlParseError(f"Line {line_no}: expected quoted string, got {val!r}")
    quote = val[0]
    if quote not in ('"', "'") or val[-1] != quote:
        raise TomlParseError(f"Line {line_no}: expected quoted string, got {val!r}")
    inner = val[1:-1]
    if quote == "'":
        if "'" in inner:
            raise TomlParseError(f"Line {line_no}: unescaped single quote in literal string")
        return inner
    return _unescape_double_quoted(inner, line_no)


def _parse_section_parts(header: str, line_no: int) -> list[str]:
    """Parse `[a.b]` section header into key segments."""
    parts: list[str] = []
    for seg in header.split("."):
        seg = seg.strip()
        if not seg:
            raise TomlParseError(f"Line {line_no}: empty segment in section [{header}]")
        if (seg.startswith('"') and seg.endswith('"')) or (seg.startswith("'") and seg.endswith("'")):
            seg = _parse_toml_string(seg, line_no)
        elif not all(c.isalnum() or c in ("_", "-") for c in seg):
            raise TomlParseError(f"Line {line_no}: invalid section key {seg!r}")
        parts.append(seg)
    return parts


def _parse_simple_toml(text: str) -> dict[str, Any]:
    """Minimal stdlib TOML parser fallback for Python 3.10 (flat tables + string values)."""
    root: dict[str, Any] = {}
    current_table: dict[str, Any] = root
    defined_tables: set[tuple[str, ...]] = set()

    for line_no, raw_line in enumerate(text.splitlines(), start=1):
        cleaned = _strip_toml_comment(raw_line).strip()
        if not cleaned:
            continue

        if cleaned.startswith("["):
            if not cleaned.endswith("]") or cleaned.startswith("[["):
                raise TomlParseError(f"Line {line_no}: malformed section header {cleaned!r}")
            header = cleaned[1:-1].strip()
            if not header:
                raise TomlParseError(f"Line {line_no}: empty section header")
            parts = _parse_section_parts(header, line_no)
            table_key = tuple(parts)
            if table_key in defined_tables:
                raise TomlParseError(f"Line {line_no}: duplicate section [{header}]")
            defined_tables.add(table_key)

            target: dict[str, Any] = root
            for part in parts:
                existing = target.get(part)
                if existing is None:
                    new_dict: dict[str, Any] = {}
                    target[part] = new_dict
                    target = new_dict
                elif isinstance(existing, dict):
                    target = existing
                else:
                    raise TomlParseError(f"Line {line_no}: {part!r} conflicts with non-table value")
            current_table = target
            continue

        if "=" not in cleaned:
            raise TomlParseError(f"Line {line_no}: expected key = value, got {cleaned!r}")
        raw_key, raw_val = cleaned.split("=", 1)
        key = raw_key.strip()
        if (key.startswith('"') and key.endswith('"')) or (key.startswith("'") and key.endswith("'")):
            key = _parse_toml_string(key, line_no)
        elif not key or not all(c.isalnum() or c in ("_", "-") for c in key):
            raise TomlParseError(f"Line {line_no}: invalid key {key!r}")
        if key in current_table:
            raise TomlParseError(f"Line {line_no}: duplicate key {key!r}")
        current_table[key] = _parse_toml_string(raw_val, line_no)

    return root


def parse_toml(text: str, *, force_fallback: bool = False) -> dict[str, Any]:
    """Parse TOML text using stdlib tomllib (Python 3.11+) or the Python 3.10 fallback."""
    if not force_fallback:
        try:
            import tomllib  # type: ignore[import-not-found]
        except ModuleNotFoundError:
            return _parse_simple_toml(text)
        try:
            return tomllib.loads(text)
        except tomllib.TOMLDecodeError as exc:
            raise TomlParseError(str(exc)) from exc
    return _parse_simple_toml(text)


def _require_str(mapping: dict[str, Any], key: str, profile_name: str) -> str:
    val = mapping.get(key)
    if not isinstance(val, str) or not val.strip():
        raise VkNetError(f"Profile {profile_name!r} is missing required string field {key!r}")
    return val.strip()


def _validate_profile_name(name: str) -> None:
    if not name or name in (".", "..") or "/" in name or "\\" in name:
        raise VkNetError(f"Invalid profile name {name!r}")


def load_config(config_path: Path, *, force_fallback: bool = False) -> NetConfig:
    """Load and validate networks.toml from disk."""
    expanded = config_path.expanduser()
    if not expanded.is_file():
        raise VkNetError(
            f"Config file not found: {expanded}. "
            "Copy tools/setup/cyclonedds/networks.toml.example to ~/.config/vehkernel/networks.toml."
        )
    try:
        raw_text = expanded.read_text(encoding="utf-8")
    except (OSError, UnicodeDecodeError) as exc:
        raise VkNetError(f"Failed to read config {expanded}: {exc}") from exc

    data = parse_toml(raw_text, force_fallback=force_fallback)
    default_role = data.get("default_role", "desktop")
    if not isinstance(default_role, str) or default_role not in VALID_ROLES:
        raise VkNetError(f"Invalid default_role {default_role!r}; expected one of {VALID_ROLES}")

    raw_profiles = data.get("profiles")
    if not isinstance(raw_profiles, dict) or not raw_profiles:
        raise VkNetError(f"No [profiles.<name>] entries defined in {expanded}")

    profiles: dict[str, NetworkProfile] = {}
    for name, raw_entry in raw_profiles.items():
        if not isinstance(name, str) or not isinstance(raw_entry, dict):
            raise VkNetError(f"Invalid profile entry {name!r}")
        _validate_profile_name(name)
        desc = raw_entry.get("description", "")
        if not isinstance(desc, str):
            raise VkNetError(f"Profile {name!r} field 'description' must be a string")
        ssh_val = raw_entry.get("companion_ssh", "")
        if not isinstance(ssh_val, str):
            raise VkNetError(f"Profile {name!r} field 'companion_ssh' must be a string")
        profiles[name] = NetworkProfile(
            name=name,
            description=desc.strip(),
            desktop_interface=_require_str(raw_entry, "desktop_interface", name),
            desktop_ip=_require_str(raw_entry, "desktop_ip", name),
            companion_interface=_require_str(raw_entry, "companion_interface", name),
            companion_ip=_require_str(raw_entry, "companion_ip", name),
            companion_ssh=ssh_val.strip(),
        )

    return NetConfig(default_role=default_role, profiles=profiles)


def render_cyclonedds_xml(profile: NetworkProfile, role: str) -> str:
    """Render Vehkernel's tuned CycloneDDS XML for a given profile and host role."""
    if role not in VALID_ROLES:
        raise VkNetError(f"Invalid role {role!r}; expected one of {VALID_ROLES}")

    if role == "desktop":
        iface = profile.desktop_interface
        peer_ip = profile.companion_ip
    else:
        iface = profile.companion_interface
        peer_ip = profile.desktop_ip

    iface_attr = xml_escape(iface, {'"': "&quot;"})
    peer_attr = xml_escape(peer_ip, {'"': "&quot;"})

    return (
        '<?xml version="1.0" encoding="UTF-8" ?>\n'
        '<CycloneDDS xmlns="https://cdds.io/config">\n'
        '  <Domain Id="any">\n'
        "    <General>\n"
        "      <Interfaces>\n"
        f'        <NetworkInterface name="{iface_attr}"/>\n'
        "      </Interfaces>\n"
        "      <AllowMulticast>spdp</AllowMulticast>\n"
        "      <MaxMessageSize>1400B</MaxMessageSize>\n"
        "      <FragmentSize>1400B</FragmentSize>\n"
        "    </General>\n"
        "    <Discovery>\n"
        "      <Peers>\n"
        f'        <Peer address="{peer_attr}"/>\n'
        "      </Peers>\n"
        "    </Discovery>\n"
        "    <Internal>\n"
        '      <SocketReceiveBufferSize min="8MB"/>\n'
        "      <AutoReschedNackDelay>200ms</AutoReschedNackDelay>\n"
        "      <RetransmitMerging>adaptive</RetransmitMerging>\n"
        "      <MaxQueuedRexmitBytes>512kB</MaxQueuedRexmitBytes>\n"
        "      <BurstSize>\n"
        "        <MaxRexmit>64kB</MaxRexmit>\n"
        "      </BurstSize>\n"
        "      <Watermarks>\n"
        "        <WhcHigh>500kB</WhcHigh>\n"
        "      </Watermarks>\n"
        "    </Internal>\n"
        "  </Domain>\n"
        "</CycloneDDS>\n"
    )


def render_all_profiles(config: NetConfig, role: str, config_dir: Path) -> dict[str, Path]:
    """Render every profile in config into <config_dir>/networks/<name>.xml."""
    networks_dir = config_dir.expanduser() / "networks"
    networks_dir.mkdir(parents=True, exist_ok=True)
    rendered: dict[str, Path] = {}
    for name, profile in config.profiles.items():
        xml_path = networks_dir / f"{name}.xml"
        xml_path.write_text(render_cyclonedds_xml(profile, role), encoding="utf-8")
        rendered[name] = xml_path
    return rendered


def switch_symlink(link_path: Path, target_path: Path) -> None:
    """Atomically point link_path at resolved target_path, replacing files or symlinks."""
    link_expanded = link_path.expanduser()
    link_expanded.parent.mkdir(parents=True, exist_ok=True)
    resolved_target = target_path.expanduser().resolve()
    tmp_link = link_expanded.parent / f".{link_expanded.name}.tmp.{os.getpid()}"
    if tmp_link.exists() or tmp_link.is_symlink():
        tmp_link.unlink()
    try:
        os.symlink(resolved_target, tmp_link)
        os.replace(tmp_link, link_expanded)
    except OSError:
        if tmp_link.exists() or tmp_link.is_symlink():
            tmp_link.unlink()
        raise


def detect_local_ipv4s(ops: SystemOps) -> list[tuple[str, str]]:
    """Return non-loopback (interface, ipv4_address) pairs from `ip -4 -brief addr`."""
    if ops.which("ip") is None:
        return []
    try:
        res = ops.run_cmd(["ip", "-4", "-brief", "addr"], timeout=5)
    except (FileNotFoundError, subprocess.TimeoutExpired):
        return []
    if res.returncode != 0:
        return []

    found: list[tuple[str, str]] = []
    for line in res.stdout.splitlines():
        tokens = line.split()
        if len(tokens) < 3:
            continue
        iface = tokens[0]
        for token in tokens[2:]:
            ip_str = token.split("/", 1)[0]
            try:
                addr = ipaddress.IPv4Address(ip_str)
            except ValueError:
                continue
            if addr.is_loopback:
                continue
            found.append((iface, str(addr)))
    return found


def _subnet_24(ip_str: str) -> str | None:
    try:
        net = ipaddress.IPv4Network(f"{ip_str}/24", strict=False)
    except ValueError:
        return None
    return str(net.network_address)


def match_profile_by_ip(
    config: NetConfig,
    role: str,
    detected: list[tuple[str, str]],
) -> NetworkProfile:
    """Match detected local IPv4s against configured profiles (exact IP, then /24 subnet)."""
    if role not in VALID_ROLES:
        raise VkNetError(f"Invalid role {role!r}; expected one of {VALID_ROLES}")
    local_ips = [ip for _, ip in detected]
    if not local_ips:
        raise VkNetError("No non-loopback local IPv4 addresses detected.")

    def target_ip(profile: NetworkProfile) -> str:
        return profile.desktop_ip if role == "desktop" else profile.companion_ip

    exact_matches = [p for p in config.profiles.values() if target_ip(p) in local_ips]
    if len(exact_matches) == 1:
        return exact_matches[0]
    if len(exact_matches) > 1:
        names = ", ".join(p.name for p in exact_matches)
        raise VkNetError(f"Ambiguous exact IP match for {local_ips}: {names}")

    local_subnets = {sub for ip in local_ips if (sub := _subnet_24(ip)) is not None}
    subnet_matches = [
        p for p in config.profiles.values() if (sub := _subnet_24(target_ip(p))) is not None and sub in local_subnets
    ]
    if len(subnet_matches) == 1:
        return subnet_matches[0]
    if len(subnet_matches) > 1:
        names = ", ".join(p.name for p in subnet_matches)
        raise VkNetError(f"Ambiguous /24 subnet match for {local_ips}: {names}")

    configured = ", ".join(f"{p.name}={target_ip(p)}" for p in config.profiles.values())
    raise VkNetError(f"No profile matches local IPs {local_ips} for role {role!r} (configured: {configured})")


def _user_systemd_env(ops: SystemOps) -> dict[str, str]:
    """Ensure XDG_RUNTIME_DIR (and DBUS_SESSION_BUS_ADDRESS) are set for `systemctl --user`."""
    env = ops.environ
    overrides: dict[str, str] = {}
    xdg_runtime_dir = env.get("XDG_RUNTIME_DIR") or f"/run/user/{ops.getuid()}"
    if not env.get("XDG_RUNTIME_DIR"):
        overrides["XDG_RUNTIME_DIR"] = xdg_runtime_dir
    if not env.get("DBUS_SESSION_BUS_ADDRESS"):
        overrides["DBUS_SESSION_BUS_ADDRESS"] = f"unix:path={xdg_runtime_dir}/bus"
    return overrides


def _load_bridge_env(config_dir: Path) -> dict[str, str]:
    """Read simple KEY=VALUE entries from <config_dir>/bridge.env if present."""
    env_file = config_dir.expanduser() / "bridge.env"
    if not env_file.is_file():
        return {}
    try:
        raw_text = env_file.read_text(encoding="utf-8")
    except (OSError, UnicodeDecodeError):
        return {}
    parsed: dict[str, str] = {}
    for line in raw_text.splitlines():
        stripped = line.strip()
        if not stripped or stripped.startswith("#") or "=" not in stripped:
            continue
        key, val = stripped.split("=", 1)
        key = key.strip()
        if key.startswith("export "):
            key = key.removeprefix("export ").strip()
        val = val.strip()
        if len(val) >= 2 and val[0] == val[-1] and val[0] in ('"', "'"):
            val = val[1:-1]
        if key:
            parsed[key] = val
    return parsed


def _ros_daemon_env(ops: SystemOps, config_dir: Path) -> dict[str, str]:
    """Build ROS2 env overrides from bridge.env and CycloneDDS defaults when unset."""
    env = ops.environ
    bridge_env = _load_bridge_env(config_dir)
    overrides: dict[str, str] = {}
    for key in ("ROS_DOMAIN_ID", "RMW_IMPLEMENTATION", "CYCLONEDDS_URI"):
        if not env.get(key) and bridge_env.get(key):
            overrides[key] = bridge_env[key]
    if not env.get("RMW_IMPLEMENTATION") and "RMW_IMPLEMENTATION" not in overrides:
        overrides["RMW_IMPLEMENTATION"] = "rmw_cyclonedds_cpp"
    if not env.get("CYCLONEDDS_URI") and "CYCLONEDDS_URI" not in overrides:
        resolved_xml = config_dir.expanduser().resolve() / "cyclonedds.xml"
        overrides["CYCLONEDDS_URI"] = f"file://{resolved_xml}"
    return overrides


def _kill_wedged_ros2_daemon(ops: SystemOps) -> None:
    """Force-kill any wedged _ros2_daemon process, ignoring exit code 1 when absent."""
    kill_res = ops.run_cmd(["pkill", "-9", "-f", "_ros2_daemon"], timeout=5)
    if kill_res.returncode not in (0, 1):
        detail = kill_res.stderr.strip() or kill_res.stdout.strip() or f"exit code {kill_res.returncode}"
        raise VkNetError(f"pkill _ros2_daemon failed: {detail}")


def _restart_ros2_daemon(ops: SystemOps, config_dir: Path, out: TextIO) -> None:
    """Stop and start ros2 daemon, sourcing ROS_SETUP_BASH if ros2 is not on PATH."""
    ros_env = _ros_daemon_env(ops, config_dir) or None
    ros_on_path = ops.which("ros2") is not None
    if ros_on_path:
        stop_argv = ["ros2", "daemon", "stop"]
        start_argv = ["ros2", "daemon", "start"]
    else:
        setup_q = shlex.quote(ROS_SETUP_BASH)
        stop_argv = ["bash", "-lc", f"source {setup_q} && ros2 daemon stop"]
        # Redirect stdio on `ros2 daemon start` so the detached _ros2_daemon never
        # inherits subprocess.run's pipes (or an SSH session's pipes) and blocks EOF.
        start_argv = ["bash", "-lc", f"source {setup_q} && ros2 daemon start </dev/null >/dev/null 2>&1"]

    try:
        stop_res = ops.run_cmd(stop_argv, env_overrides=ros_env, timeout=ROS_DAEMON_TIMEOUT_S)
    except subprocess.TimeoutExpired:
        print("[warn] ros2 daemon stop timed out; killing wedged daemon", file=out)
        _kill_wedged_ros2_daemon(ops)
    else:
        if stop_res.returncode != 0:
            detail = stop_res.stderr.strip() or stop_res.stdout.strip() or f"exit code {stop_res.returncode}"
            print(f"[warn] ros2 daemon stop failed ({detail}); killing wedged daemon", file=out)
            _kill_wedged_ros2_daemon(ops)

    start_res = ops.run_cmd(
        start_argv,
        env_overrides=ros_env,
        timeout=ROS_DAEMON_TIMEOUT_S,
        detach_stdio=ros_on_path,
    )
    if start_res.returncode != 0:
        detail = start_res.stderr.strip() or start_res.stdout.strip() or f"exit code {start_res.returncode}"
        raise VkNetError(f"ros2 daemon start failed: {detail}")
    print("[ok] Restarted ros2 daemon", file=out)


def restart_services(role: str, ops: SystemOps, config_dir: Path, out: TextIO) -> None:
    """Restart local ROS2/bridge services for the active role."""
    if role == "companion":
        systemd_env = _user_systemd_env(ops) or None
        try:
            res = ops.run_cmd(
                ["systemctl", "--user", "restart", "vehkernel-bridge.service"],
                env_overrides=systemd_env,
                timeout=SYSTEMCTL_RESTART_TIMEOUT_S,
            )
            if res.returncode != 0:
                raise VkNetError(
                    f"systemctl --user restart vehkernel-bridge.service failed: "
                    f"{res.stderr.strip() or res.stdout.strip()}"
                )
            print("[ok] Restarted vehkernel-bridge.service", file=out)
        except subprocess.TimeoutExpired:
            print(
                "[warn] vehkernel-bridge.service restart timed out; sending SIGKILL and starting",
                file=out,
            )
            kill_res = ops.run_cmd(
                ["systemctl", "--user", "kill", "--kill-whom=main", "-s", "KILL", "vehkernel-bridge.service"],
                env_overrides=systemd_env,
                timeout=SYSTEMCTL_RESTART_TIMEOUT_S,
            )
            if kill_res.returncode != 0:
                raise VkNetError(
                    f"systemctl --user kill vehkernel-bridge.service failed: "
                    f"{kill_res.stderr.strip() or kill_res.stdout.strip()}"
                )
            start_res = ops.run_cmd(
                ["systemctl", "--user", "start", "vehkernel-bridge.service"],
                env_overrides=systemd_env,
                timeout=SYSTEMCTL_RESTART_TIMEOUT_S,
            )
            if start_res.returncode != 0:
                raise VkNetError(
                    f"systemctl --user start vehkernel-bridge.service failed: "
                    f"{start_res.stderr.strip() or start_res.stdout.strip()}"
                )
            print("[ok] Force-restarted vehkernel-bridge.service", file=out)

    _restart_ros2_daemon(ops, config_dir, out)


def sync_companion(profile: NetworkProfile, ops: SystemOps, out: TextIO) -> None:
    """Switch the companion computer to the same profile over SSH."""
    if not profile.companion_ssh:
        raise VkNetError(f"Profile {profile.name!r} has no companion_ssh configured for --sync-companion")

    quoted_profile = shlex.quote(profile.name)
    remote_cmd = (
        f"if command -v vk-net >/dev/null 2>&1; then "
        f"vk-net use {quoted_profile} --role companion </dev/null; "
        f"else {FALLBACK_REMOTE_SCRIPT} use {quoted_profile} --role companion </dev/null; fi"
    )
    res = ops.run_cmd(
        [
            "ssh",
            "-o",
            f"ConnectTimeout={SSH_CONNECT_TIMEOUT_S}",
            "-o",
            "BatchMode=yes",
            profile.companion_ssh,
            remote_cmd,
        ],
        timeout=30,
    )
    if res.returncode != 0:
        detail = res.stderr.strip() or res.stdout.strip() or f"exit code {res.returncode}"
        raise VkNetError(f"SSH sync to {profile.companion_ssh} failed: {detail}")
    print(f"[ok] Synced companion ({profile.companion_ssh}) to profile {profile.name!r}", file=out)


def apply_profile(
    config: NetConfig,
    profile_name: str,
    *,
    role: str,
    config_dir: Path,
    no_restart: bool,
    do_sync_companion: bool,
    ops: SystemOps,
    out: TextIO,
) -> None:
    """Render profiles, atomically switch cyclonedds.xml symlink, and restart/sync."""
    if profile_name not in config.profiles:
        available = ", ".join(config.profiles)
        raise VkNetError(f"Unknown profile {profile_name!r} (available: {available})")
    if do_sync_companion and role != "desktop":
        raise VkNetError("--sync-companion is only valid when --role is 'desktop'")

    rendered = render_all_profiles(config, role, config_dir)
    link_path = config_dir.expanduser() / "cyclonedds.xml"
    target_path = rendered[profile_name]
    switch_symlink(link_path, target_path)
    print(f"[ok] Active profile: {profile_name} (role={role})", file=out)
    print(f"[ok] {link_path} -> {target_path.resolve()}", file=out)

    if not no_restart:
        restart_services(role, ops, config_dir, out)
    if do_sync_companion:
        sync_companion(config.profiles[profile_name], ops, out)


def _active_symlink_info(config_dir: Path) -> tuple[str | None, str]:
    """Return (active_profile_name, human_readable_target) for <config_dir>/cyclonedds.xml."""
    link_path = config_dir.expanduser() / "cyclonedds.xml"
    if link_path.is_symlink():
        target = Path(os.readlink(link_path))
        profile_name = target.stem if target.suffix == ".xml" else None
        return profile_name, str(target)
    if link_path.exists():
        return None, f"{link_path} (regular file, not a symlink)"
    return None, "(not set)"


def cmd_status(config: NetConfig, role: str, config_dir: Path, ops: SystemOps, out: TextIO) -> None:
    """Print defined profiles, active symlink target, and detected local IPv4 addresses."""
    active_name, target_desc = _active_symlink_info(config_dir)
    print(f"Role: {role}", file=out)
    print(f"Active symlink: {target_desc}" + (f" (profile: {active_name})" if active_name else ""), file=out)

    detected = detect_local_ipv4s(ops)
    if detected:
        ip_summary = ", ".join(f"{iface}={ip}" for iface, ip in detected)
    else:
        ip_summary = "(none detected)"
    print(f"Local IPv4s: {ip_summary}", file=out)

    print("Profiles:", file=out)
    for name, profile in config.profiles.items():
        marker = "*" if name == active_name else " "
        if role == "desktop":
            local_desc = f"{profile.desktop_interface} ({profile.desktop_ip}) -> peer {profile.companion_ip}"
        else:
            local_desc = f"{profile.companion_interface} ({profile.companion_ip}) -> peer {profile.desktop_ip}"
        desc_suffix = f" - {profile.description}" if profile.description else ""
        print(f"  {marker} {name}: {local_desc}{desc_suffix}", file=out)


def _build_parser() -> argparse.ArgumentParser:
    shared = argparse.ArgumentParser(add_help=False)
    shared.add_argument(
        "--config",
        type=Path,
        default=argparse.SUPPRESS,
        help=f"Path to networks.toml (default: {DEFAULT_CONFIG_PATH})",
    )
    shared.add_argument(
        "--config-dir",
        type=Path,
        default=argparse.SUPPRESS,
        help=f"CycloneDDS config directory (default: {DEFAULT_CONFIG_DIR})",
    )
    shared.add_argument(
        "--role",
        choices=VALID_ROLES,
        default=argparse.SUPPRESS,
        help="Host role (defaults to default_role in networks.toml)",
    )

    parser = argparse.ArgumentParser(
        prog="vk_net.py",
        description="Switch Vehkernel CycloneDDS network profiles.",
        parents=[shared],
    )
    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser("list", parents=[shared], help="List defined profiles and active status.")
    sub.add_parser("status", parents=[shared], help="Show active profile, symlink, and local IPv4s.")
    sub.add_parser("render", parents=[shared], help="Render all profiles into <config-dir>/networks/<name>.xml.")

    use_p = sub.add_parser("use", parents=[shared], help="Activate a named network profile.")
    use_p.add_argument("profile", help="Profile name from networks.toml.")
    use_p.add_argument("--no-restart", action="store_true", help="Do not restart bridge/ros2 daemon.")
    use_p.add_argument(
        "--sync-companion",
        action="store_true",
        help="Also switch the companion computer over SSH (desktop role only).",
    )

    auto_p = sub.add_parser("auto", parents=[shared], help="Auto-detect and activate matching profile by local IP.")
    auto_p.add_argument("--no-restart", action="store_true", help="Do not restart bridge/ros2 daemon.")
    auto_p.add_argument(
        "--sync-companion",
        action="store_true",
        help="Also switch the companion computer over SSH (desktop role only).",
    )

    return parser


def main(
    argv: list[str] | None = None,
    *,
    ops: SystemOps | None = None,
    out: TextIO | None = None,
    err: TextIO | None = None,
) -> int:
    """CLI entry point."""
    stdout = out if out is not None else sys.stdout
    stderr = err if err is not None else sys.stderr
    sys_ops = ops if ops is not None else RealSystemOps()

    parser = _build_parser()
    args = parser.parse_args(argv)
    config_path: Path = getattr(args, "config", DEFAULT_CONFIG_PATH)
    config_dir: Path = getattr(args, "config_dir", DEFAULT_CONFIG_DIR)
    role_override: str | None = getattr(args, "role", None)

    try:
        config = load_config(config_path)
        role = role_override if role_override is not None else config.default_role

        if args.command in ("list", "status"):
            cmd_status(config, role, config_dir, sys_ops, stdout)
        elif args.command == "render":
            rendered = render_all_profiles(config, role, config_dir)
            for name, path in rendered.items():
                print(f"[ok] Rendered {name} (role={role}): {path}", file=stdout)
        elif args.command == "use":
            apply_profile(
                config,
                args.profile,
                role=role,
                config_dir=config_dir,
                no_restart=args.no_restart,
                do_sync_companion=args.sync_companion,
                ops=sys_ops,
                out=stdout,
            )
        elif args.command == "auto":
            detected = detect_local_ipv4s(sys_ops)
            matched = match_profile_by_ip(config, role, detected)
            print(f"[ok] Auto-detected profile: {matched.name}", file=stdout)
            apply_profile(
                config,
                matched.name,
                role=role,
                config_dir=config_dir,
                no_restart=args.no_restart,
                do_sync_companion=args.sync_companion,
                ops=sys_ops,
                out=stdout,
            )
    except VkNetError as exc:
        print(f"error: {exc}", file=stderr)
        return 1

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
