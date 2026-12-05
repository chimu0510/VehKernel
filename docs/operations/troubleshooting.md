# Troubleshooting

Start every diagnosis by running the built-in environment doctor on the affected machine for its role(s) ([Environment setup](../getting-started/setup.md)):

```bash
tools/setup/vk_setup.py --role <dev|flash|companion|desktop> --check
```

`--check` is read-only and prints `[PASS]`, `[WARN]`, and `[FAIL]` items with direct remediation commands. The index below maps common symptoms to causes, fixes, and canonical guides.

---

## Build, container, and CI

### `permission denied while trying to connect to the Docker daemon socket`
- **Cause:** Your user was added to `docker` (`vk_setup.py --role dev`) but the current login session has not picked up the group yet.
- **Fix:** Log out and log back in (or reboot), then verify `id -nG | grep -w docker` and `tools/setup/vk_setup.py --role dev --check`.
- **See:** [Environment setup](../getting-started/setup.md)

### CMake configure fails with path mismatch or `No module named 'kconfiglib'`
- **Cause:** `cmake` ran on the host instead of inside `vk`, or `build/<preset>/` was configured at a different mount path (such as CI's `/work`).
- **Fix:** Delete the stale build directory and reconfigure inside `vk`:
  ```bash
  rm -rf build/<preset>
  vk cmake --preset <preset>
  ```
- **See:** [Building](../dev/building.md#development-environment)

### `reuse_lint` fails with `The following files have no licensing information`
- **Cause:** An untracked, non-gitignored file (such as a flash backup or `.ulg` log) was saved in the repository root.
- **Fix:** Move dumps/logs to `/tmp/`, `~/`, `vendor/`, or `build/`. For new source files, add an `SPDX-License-Identifier` header or annotate `REUSE.toml`.
- **See:** [Testing](../dev/testing.md#host-tests-and-sitl-tests)

### File saved under host `/tmp/` is missing inside `vk`
- **Cause:** `vk` mounts only the repository (`-v "$PWD:$PWD"`), not host `/tmp/`.
- **Fix:** Store files shared between host tools and container tools (`vehkernel-replay`, SITL `--param-file`) under git-ignored `vendor/` or `build/`.
- **See:** [Environment setup](../getting-started/setup.md#the-vk-container-wrapper)

### GHCR pull fails or local `docker build` fails against `snapshot.ubuntu.com`
- **Cause:** Registry/proxy restrictions block `ghcr.io`, or `snapshot.ubuntu.com` is transiently unreachable.
- **Fix:** Build locally (`tools/setup/vk_setup.py --role dev --build-local`; `vk` falls back to `vehkernel-dev:latest` automatically), or retry `docker pull ghcr.io/chimu0510/vehkernel-dev:latest` later.
- **See:** [Building](../dev/building.md#development-environment)

### Build fails with missing files under `external/`
- **Cause:** Repository was cloned without `--recurse-submodules`.
- **Fix:** Run `git submodule update --init --recursive`.
- **See:** [Environment setup](../getting-started/setup.md#development-host-builds-sitl-tests-and-flashing)

---

## Serial, flashing, and hardware

### `PermissionError: [Errno 13] Permission denied: '/dev/ttyACM0'`
- **Cause:** User lacks `dialout` group membership in the active session or `99-vehkernel.rules` is missing.
- **Fix:** Run `tools/setup/vk_setup.py --role flash` (or `--role companion`), log out and back in, and verify with `--check`.
- **See:** [Environment setup](../getting-started/setup.md#udev-rules-99-vehkernelrules)

### Board resets unexpectedly on plug-in or enters STM32 system bootloader
- **Cause:** `ModemManager` or `brltty` probes `/dev/ttyACM*` and toggles DTR/RTS on `SERIAL2` (`BOOT0`/`NRST`). (Note: physically plugging USB into `SERIAL2` also pulses the download circuit once, reporting `reset_cause=PIN`—this is normal.)
- **Fix:** Install `99-vehkernel.rules` (`ID_MM_DEVICE_IGNORE="1"`), disable `ModemManager`, and purge `brltty` via `tools/setup/vk_setup.py --role flash`.
- **See:** [C50C V1.1 serial ports](../boards/c50c-v1_1.md#serial-ports), [Environment setup](../getting-started/setup.md#udev-rules-99-vehkernelrules)

### `/dev/ttyACM0` and `/dev/ttyACM1` swap across reboots; `/dev/serial/by-id/` shows one device
- **Cause:** Both CH9102F adapters on C50C V1.1 (`SERIAL1` and `SERIAL2`) share identical USB descriptors and collide on `/dev/serial/by-id/`.
- **Fix:** Identify ports with `link_monitor.py --check` (`mcu_link instance=0` is `SERIAL1`, `instance=1` is `SERIAL2`), then pin `/dev/vehkernel-link` and `/dev/vehkernel-download` by physical USB port in `/etc/udev/rules.d/99-vehkernel.rules` and reload udev (`sudo udevadm control --reload-rules && sudo udevadm trigger`).
- **See:** [C50C V1.1 serial ports](../boards/c50c-v1_1.md#serial-ports), [`99-vehkernel.rules`](../../tools/setup/udev/99-vehkernel.rules)

### OpenOCD fails with `LIBUSB_ERROR_ACCESS` on ST-Link
- **Cause:** Missing `plugdev` group or ST-Link udev rules (`0483`), or `openocd` was run inside `vk`.
- **Fix:** Run `tools/setup/vk_setup.py --role flash`, re-login, replug ST-Link, and run `openocd` / `tools/bringup/run_bringup.py` on the **host**.
- **See:** [Flashing over SWD](flashing.md#over-swd)

### `param_status` shows high `bytes_used`, `unsaved > 0`, or skipped entries
- **Cause:** Parameter Flash sectors (`S1`/`S2`) are never erased while armed ([ADR-0020](../adr/0020-internal-flash-layout-and-write-policy.md)); writes stay in RAM (`unsaved > 0`) until disarm. Skipped entries occur on removed/changed/corrupted parameters.
- **Fix:** Disarm to let `param_storage` compact/flush (`unsaved=0`). Reboot for `pending_reboot=1` parameters (`link_monitor.py reboot`).
- **See:** [Link monitor](link-monitor.md#parameters)

### `deploy.py ... new-board` fails or risks losing vendor backup
- **Cause:** Without `--backup`, `new-board` writes inside the bundle dir (wiped on re-deploy of the same commit), refuses to overwrite an existing file (exit 2), and unquoted `~/...` expands to the local host's home directory.
- **Fix:** Pass a remote-safe `--backup` path outside the bundle directory:
  ```bash
  tools/flash/deploy.py user@companion --port /dev/vehkernel-download new-board --backup ../c50c_v1_1_flash.bin
  ```
- **See:** [Flashing](flashing.md#from-the-development-host-in-one-command)

---

## Companion computer, `systemd`, and ROS2 Bridge

### `vk_setup.py` or `apt-get update` fails with `NO_PUBKEY` / `repository is not signed`
- **Cause:** An unrelated third-party apt source in `/etc/apt/sources.list.d/` has a missing/empty keyring or rotated GPG key.
- **Fix:** Inspect `grep -rn "<repo-host>" /etc/apt/sources.list /etc/apt/sources.list.d/` and `/usr/share/keyrings/`, re-import the vendor key or disable the broken entry, then re-run `sudo apt-get update` and `vk_setup.py`.

### `colcon build` fails on fresh Ubuntu 24.04 (`CMAKE_CXX_COMPILER not set` / missing `g++`)
- **Cause:** Minimal Ubuntu Server / Raspberry Pi images omit `build-essential`.
- **Fix:** Run `tools/setup/vk_setup.py --role companion --yes` (or `sudo apt install build-essential`).
- **See:** [Environment setup](../getting-started/setup.md#companion-computer-ubuntu-2404)

### `systemctl --user` fails with `Failed to connect to bus` or Bridge does not start at boot
- **Cause:** Missing `dbus-user-session`, lingering not enabled, or `XDG_RUNTIME_DIR`/`DBUS_SESSION_BUS_ADDRESS` unset in non-interactive SSH.
- **Fix:** Install `dbus-user-session`, run `sudo loginctl enable-linger "$USER"`, and export `XDG_RUNTIME_DIR="/run/user/$(id -u)"` + `DBUS_SESSION_BUS_ADDRESS="unix:path=${XDG_RUNTIME_DIR}/bus"` before running `systemctl --user` over SSH.
- **See:** [Environment setup](../getting-started/setup.md#optional-vehkernel-bridgeservice-user-unit)

### Desktop `ros2 topic list` is empty or misses `/odom` and `/vehkernel/vehicle_status`
- **Cause:** `ROS_DOMAIN_ID` mismatch (`~/.bashrc` vs `~/.config/vehkernel/bridge.env`), `ufw` blocking DDS UDP (`7400:7500/udp`), or Wi-Fi multicast/subnet isolation.
- **Fix:** Match `ROS_DOMAIN_ID` on both hosts (restart `vehkernel-bridge.service` after editing `bridge.env`), run `sudo ufw allow 7400:7500/udp` if `ufw` is active, and verify `vk_setup.py --role desktop --check`.
- **See:** [ROS2 Bridge](ros2-bridge.md#viewing-in-rviz), [Companion networking](companion-networking.md)

### RViz2 shows `TF` errors or drops `/odom` and `/imu/data` messages
- **Cause:** Clock skew between the companion computer and desktop machine (Raspberry Pi 5 without an RTC battery boots with a stale clock until NTP syncs).
- **Fix:** Compare clocks with [`tools/setup/ntp_offset.py`](../../tools/setup/ntp_offset.py) and configure `systemd-timesyncd` against the same NTP server on both hosts.
- **See:** [Clock synchronization](companion-computer.md#clock-synchronization)

### Bridge logs schema hash mismatch or refuses to connect
- **Cause:** MCU firmware and ROS2 Bridge were built from different schema commits ([ADR-0006](../adr/0006-schema-and-wire-encoding.md)). Non-required topics are disabled; `@required` topics (`vehicle_status`, `body_velocity_setpoint`, `vehicle_local_odometry`) refuse connection.
- **Fix:** Align both ends to the same git commit: rebuild `vehkernel_bridge` (`colcon build --base-paths src/VehKernel/bridge --packages-up-to vehkernel_bridge`) or deploy matching firmware via `tools/flash/deploy.py`.
- **See:** [ROS2 Bridge](ros2-bridge.md)

### Serial contention: `link_monitor.py` gets CRC errors or Bridge keeps reconnecting
- **Cause:** Two processes (`vehkernel-bridge.service` and `link_monitor.py` or `flash_serial.py`) opened the same serial device.
- **Fix:** Use `tools/flash/deploy.py` for updates (handles service stop/start automatically), stop `vehkernel-bridge.service` before manual `link_monitor.py` sessions, or connect `link_monitor.py` to `SERIAL2` (`/dev/vehkernel-download`) while the Bridge uses `SERIAL1` (`/dev/vehkernel-link`).
- **See:** [Flashing](flashing.md#from-the-development-host-in-one-command)

### USB `over-current change` on Raspberry Pi 5 with LiDAR and depth camera
- **Cause:** Concurrent high-draw USB peripherals exceed Raspberry Pi 5's unassisted USB port current limit.
- **Fix:** Connect LiDAR and depth camera via a **powered USB hub**, or add `usb_max_current_enable=1` to `/boot/firmware/config.txt` when using an official 27 W USB-PD supply.
- **See:** [Autonomous navigation](navigation.md)

### RViz2 stutters, freezes, and teleports over Wi-Fi
- **Cause:** Wi-Fi power-save buffers UDP frames into bursts, and subscribing to large `Reliable` topics (`/map`, costmaps, `/cloud_map`, `/front_camera/points`) triggers DDS `ACKNACK` retransmission storms.
- **Fix:** Disable Wi-Fi power save (`wifi.powersave = 2`), disable heavy costmap/point-cloud displays in RViz2 over Wi-Fi, raise Linux UDP buffers (`99-ros2-udp.conf`), and apply CycloneDDS XML anti-storm limits on both hosts.
- **See:** [Companion networking](companion-networking.md)

### ROS2 CLI hangs or RViz2 sees no topics after switching Wi-Fi or Ethernet
- **Cause:** CycloneDDS binds to the IP active at process start and does not re-bind on subnet changes; `vehkernel-bridge.service`, `ros2-daemon`, or `cyclonedds.xml` still reference the old IP.
- **Fix:** Update `<NetworkInterface>`/`<Peer>` in `~/.config/vehkernel/cyclonedds.xml` on both hosts, restart `vehkernel-bridge.service`, and run `ros2 daemon stop && ros2 daemon start` on both machines.
- **See:** [Companion networking](companion-networking.md)

### SLAM map warps rectangular rooms or robot heading looks tilted against walls
- **Cause:** Wheel geometry/CPR mismatch (`WHL_RADIUS`, `WHL_TRACK`, `MOTn_CPR`) fighting LiDAR scan matching, or uncalibrated LiDAR mount yaw / stale vehicle profile path.
- **Fix:** Verify `/odom` displacement over a 1.0 m straight drive, update wheel params and reboot the MCU if needed, then run `vk_calibrate` L3 (`lidar_orientation`) and restart `navigation.launch.py` with `vehicle:=<name>`.
- **See:** [Vehicle calibration](calibration.md), [Autonomous navigation](navigation.md)
